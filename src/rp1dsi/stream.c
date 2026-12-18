// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2026 David Young
/*
 * stream.c - consume a QNX Screen stream published by a panel app and copy its
 * newest frame into the rp1dsi framebuffer.
 *
 * Windows never reach the DSI panel under fullscreen-winmgr (it moves every
 * application window to HDMI), so panel apps render into a Screen *stream*
 * whose id_string names the panel (default "rpi5-dsi0"). Streams are not
 * windows, so the window manager never touches them. The producer grants
 * read/execute permission to others; this side gets SCREEN_EVENT_CREATE for
 * the stream, attaches with screen_consume_stream_buffers() and acquires the
 * newest front buffer (DONT_BLOCK | AND_RELEASE_OTHERS).
 */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <screen/screen.h>
#include "stream.h"
#include "osk.h"

static screen_context_t ctx;
static screen_event_t ev;
static screen_stream_t producer, local;
static char want[64];
static int connected, verbose_events = 20;
static volatile pid_t producer_pid;

int stream_open(const char *id, int ctx_type)
{
    snprintf(want, sizeof want, "%s", id);
    if (screen_create_context(&ctx, ctx_type)) { perror("screen_create_context"); return -1; }
    if (screen_create_event(&ev)) { perror("screen_create_event"); return -1; }
    printf("  stream: waiting for producer '%s' (context type 0x%x)\n", want, ctx_type);
    fflush(stdout);
    return 0;
}

static void disconnect(const char *why)
{
    if (local) { screen_destroy_stream(local); local = NULL; }
    producer = NULL;
    producer_pid = 0;
    connected = 0;
    printf("  stream: producer gone (%s)\n", why); fflush(stdout);
}

/* returns 1 if a frame was copied, 0 if none, -1 on error */
int stream_poll(uint32_t *fb, unsigned fb_stride, int w, int h)
{
    while (!screen_get_event(ctx, ev, 0)) {
        int type = SCREEN_EVENT_NONE, otype = -1;
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_TYPE, &type);
        if (type == SCREEN_EVENT_NONE) break;
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_OBJECT_TYPE, &otype);
        if (verbose_events > 0) {
            verbose_events--;
            printf("  stream: event type %d object type %d\n", type, otype); fflush(stdout);
        }
        if (otype != SCREEN_OBJECT_TYPE_STREAM) continue;
        screen_stream_t s = NULL;
        screen_get_event_property_pv(ev, SCREEN_PROPERTY_STREAM, (void **)&s);
        if (type == SCREEN_EVENT_CREATE && s && !connected) {
            char id[64] = "";
            screen_get_stream_property_cv(s, SCREEN_PROPERTY_ID_STRING, sizeof id, id);
            printf("  stream: producer stream '%s' appeared\n", id); fflush(stdout);
            if (strcmp(id, want)) continue;
            if (screen_create_stream(&local, ctx) || screen_consume_stream_buffers(local, 0, s)) {
                perror("  stream: consume"); if (local) screen_destroy_stream(local); local = NULL;
                continue;
            }
            producer = s; connected = 1;
            int pid = 0;
            if (screen_get_stream_property_iv(s, SCREEN_PROPERTY_OWNER_PID, &pid)) pid = 0;
            producer_pid = pid;
            printf("  stream: connected to '%s' (producer pid %d)\n", id, pid); fflush(stdout);
        } else if (type == SCREEN_EVENT_CLOSE && connected && s == producer) {
            disconnect("close event");
        }
    }
    if (!connected) return 0;

    screen_buffer_t buf = NULL;
    if (screen_acquire_buffer(&buf, local, NULL, NULL, NULL,
                              SCREEN_ACQUIRE_DONT_BLOCK | SCREEN_ACQUIRE_AND_RELEASE_OTHERS) || !buf)
        return errno == EAGAIN || !buf ? 0 : (disconnect("acquire failed"), -1);
    uint8_t *p = NULL; int stride = 0, sz[2] = { 0, 0 };
    screen_get_buffer_property_pv(buf, SCREEN_PROPERTY_POINTER, (void **)&p);
    screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_STRIDE, &stride);
    screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_BUFFER_SIZE, sz);
    if (p && stride) {
        int cw = sz[0] < w ? sz[0] : w, ch = sz[1] < h ? sz[1] : h;
        for (int y = 0; y < ch; y++)
            memcpy((uint8_t *)fb + (size_t)y * fb_stride, p + (size_t)y * stride, (size_t)osk_row_px(y, cw) * 4);
    }
    screen_release_buffer(buf);
    return 1;
}

int stream_connected(void) { return connected; }
pid_t stream_producer_pid(void) { return producer_pid; }

void stream_close(void)
{
    if (local) screen_destroy_stream(local);
    if (ev) screen_destroy_event(ev);
    if (ctx) screen_destroy_context(ctx);
}
