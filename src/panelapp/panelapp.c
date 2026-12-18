// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2026 David Young
/*
 * panelapp - minimal QNX Screen client for the DSI panel's virtual display.
 *
 * Creates an 800x480 window on the Screen display whose id_string is given
 * (default rpi5-dsi0), asks the window manager to leave its layout alone
 * (SCREEN_PROPERTY_SELF_LAYOUT), and animates a software-drawn pattern:
 * a sweeping bar over a gradient, so motion is visible on camera.
 *
 *   panelapp [id_string] [seconds]           window on that display (see below)
 *   panelapp --stream [id_string] [seconds]  publish a Screen stream instead
 *
 * Under fullscreen-winmgr every application window is moved to HDMI, so the
 * window mode never reaches the panel. In stream mode the app renders into a
 * Screen stream named id_string with read/execute granted to other users;
 * rp1dsi --stream=id_string consumes it and scans it out on the DSI panel.
 */
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <screen/screen.h>

static volatile sig_atomic_t quit;

static void draw(uint8_t *p, int stride, unsigned f)
{
    unsigned bar = (f * 8) % 800;
    for (int y = 0; y < 480; y++) {
        uint32_t *row = (uint32_t *)(p + (size_t)y * stride);
        for (int x = 0; x < 800; x++) {
            uint32_t r = x * 255 / 799, b = y * 255 / 479, g = 80;
            if ((unsigned)x >= bar && (unsigned)x < bar + 60) r = g = b = 255;
            row[x] = 0xff000000u | (r << 16) | (g << 8) | b;
        }
    }
}
/* touch: rp1dsi sends SCREEN_EVENT_MTOUCH_* to the stream producer in panel
 * coordinates; keep a short trail per contact and a crosshair on each. */
#define TRAIL 64
static struct { int down, n, x[TRAIL], y[TRAIL]; } tp[16];
static unsigned long ntouch;

static void touch_events(screen_context_t ctx, screen_event_t ev)
{
    while (!screen_get_event(ctx, ev, 0)) {
        int type = SCREEN_EVENT_NONE, id = 0, pos[2] = { 0, 0 };
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_TYPE, &type);
        if (type == SCREEN_EVENT_NONE) break;
        if (type != SCREEN_EVENT_MTOUCH_TOUCH && type != SCREEN_EVENT_MTOUCH_MOVE &&
            type != SCREEN_EVENT_MTOUCH_RELEASE) continue;
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_TOUCH_ID, &id);
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_SOURCE_POSITION, pos);
        id &= 15;
        if (type != SCREEN_EVENT_MTOUCH_MOVE) {
            printf("  touch %s id %d at %d,%d\n", type == SCREEN_EVENT_MTOUCH_TOUCH ? "down" : "up",
                   id, pos[0], pos[1]);
            fflush(stdout);
        }
        if (type == SCREEN_EVENT_MTOUCH_TOUCH) { tp[id].down = 1; tp[id].n = 0; }
        if (type == SCREEN_EVENT_MTOUCH_RELEASE) tp[id].down = 0;
        int k = tp[id].n++ % TRAIL;
        tp[id].x[k] = pos[0]; tp[id].y[k] = pos[1];
        ntouch++;
    }
}

static void dot(uint8_t *p, int stride, int cx, int cy, int r, uint32_t c)
{
    for (int y = cy - r; y <= cy + r; y++)
        for (int x = cx - r; x <= cx + r; x++)
            if (x >= 0 && x < 800 && y >= 0 && y < 480)
                ((uint32_t *)(p + (size_t)y * stride))[x] = c;
}

static void draw_touch(uint8_t *p, int stride)
{
    for (int id = 0; id < 16; id++) {
        if (!tp[id].n) continue;
        int m = tp[id].n < TRAIL ? tp[id].n : TRAIL;
        for (int i = 0; i < m; i++) dot(p, stride, tp[id].x[i], tp[id].y[i], 4, 0xffffff00u);
        if (!tp[id].down) continue;
        int k = (tp[id].n - 1) % TRAIL, cx = tp[id].x[k], cy = tp[id].y[k];
        for (int d = -40; d <= 40; d++) { dot(p, stride, cx + d, cy, 1, 0xff00ff00u); dot(p, stride, cx, cy + d, 1, 0xff00ff00u); }
    }
}

static void on_sig(int s) { (void)s; quit = 1; }

#define CHECK(x) do { if ((x)) { perror(#x); return 1; } } while (0)

static int run_stream(screen_context_t ctx, const char *id, int seconds)
{
    screen_stream_t st;
    CHECK(screen_create_stream(&st, ctx));
    int fmt = SCREEN_FORMAT_RGBA8888, usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
    int size[2] = { 800, 480 };
    CHECK(screen_set_stream_property_iv(st, SCREEN_PROPERTY_FORMAT, &fmt));
    CHECK(screen_set_stream_property_iv(st, SCREEN_PROPERTY_USAGE, &usage));
    CHECK(screen_set_stream_property_iv(st, SCREEN_PROPERTY_BUFFER_SIZE, size));
    CHECK(screen_set_stream_property_cv(st, SCREEN_PROPERTY_ID_STRING, strlen(id), id));
    int perm = 0;
    screen_get_stream_property_iv(st, SCREEN_PROPERTY_PERMISSIONS, &perm);
    perm |= SCREEN_PERMISSION_IRGRP | SCREEN_PERMISSION_IXGRP |
            SCREEN_PERMISSION_IROTH | SCREEN_PERMISSION_IXOTH;
    CHECK(screen_set_stream_property_iv(st, SCREEN_PROPERTY_PERMISSIONS, &perm));
    CHECK(screen_create_stream_buffers(st, 2));
    printf("panelapp: publishing stream '%s' (permissions 0x%x, pid %d)\n", id, perm, (int)getpid()); fflush(stdout);
    screen_event_t ev;
    CHECK(screen_create_event(&ev));
    for (unsigned f = 0; !quit && (!seconds || f < (unsigned)seconds * 30); f++) {
        screen_buffer_t buf;
        uint8_t *p; int stride;
        if (screen_dequeue_stream_render_buffer(&buf, st, 0)) { perror("dequeue"); break; }
        screen_get_buffer_property_pv(buf, SCREEN_PROPERTY_POINTER, (void **)&p);
        screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_STRIDE, &stride);
        touch_events(ctx, ev);
        draw(p, stride, f);
        draw_touch(p, stride);
        int rect[4] = { 0, 0, 800, 480 };
        if (screen_post_stream(st, buf, 1, rect, 0)) { perror("post"); break; }
        usleep(33000);
        if (f % 150 == 0) { printf("  frame %u, %lu touch events\n", f, ntouch); fflush(stdout); }
    }
    screen_destroy_event(ev);
    screen_destroy_stream(st);
    screen_destroy_context(ctx);
    return 0;
}

int main(int argc, char **argv)
{
    int stream_mode = argc > 1 && !strcmp(argv[1], "--stream");
    if (stream_mode) { argv++; argc--; }
    const char *want = argc > 1 ? argv[1] : "rpi5-dsi0";
    int seconds = argc > 2 ? atoi(argv[2]) : 0;
    screen_context_t ctx;
    screen_window_t win;
    CHECK(screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT));
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    if (stream_mode) return run_stream(ctx, want, seconds);

    int n = 0;
    screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &n);
    screen_display_t *d = calloc(n ? n : 1, sizeof *d), disp = NULL;
    screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS, (void **)d);
    for (int i = 0; i < n; i++) {
        char s[64] = "";
        screen_get_display_property_cv(d[i], SCREEN_PROPERTY_ID_STRING, sizeof s, s);
        if (!strcmp(s, want)) disp = d[i];
    }
    free(d);
    if (!disp) { fprintf(stderr, "no display '%s'\n", want); return 1; }

    CHECK(screen_create_window(&win, ctx));
    CHECK(screen_set_window_property_pv(win, SCREEN_PROPERTY_DISPLAY, (void **)&disp));
    int one = 1, fmt = SCREEN_FORMAT_RGBA8888, usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
    int size[2] = { 800, 480 }, pos[2] = { 0, 0 };
    screen_set_window_property_iv(win, SCREEN_PROPERTY_SELF_LAYOUT, &one);
    CHECK(screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt));
    CHECK(screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage));
    CHECK(screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, size));
    CHECK(screen_set_window_property_iv(win, SCREEN_PROPERTY_BUFFER_SIZE, size));
    CHECK(screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos));
    screen_set_window_property_cv(win, SCREEN_PROPERTY_ID_STRING, 9, "panelapp");
    CHECK(screen_create_window_buffers(win, 2));

    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    printf("panelapp: window on '%s'\n", want); fflush(stdout);
    for (unsigned f = 0; !quit && (!seconds || f < (unsigned)seconds * 30); f++) {
        screen_buffer_t bufs[2];
        uint8_t *p; int stride;
        screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS, (void **)bufs);
        screen_get_buffer_property_pv(bufs[0], SCREEN_PROPERTY_POINTER, (void **)&p);
        screen_get_buffer_property_iv(bufs[0], SCREEN_PROPERTY_STRIDE, &stride);
        draw(p, stride, f);
        int rect[4] = { 0, 0, 800, 480 };
        screen_post_window(win, bufs[0], 1, rect, 0);
        usleep(33000);
        if (f % 90 == 0) {
            screen_display_t on = NULL; char s[64] = "";
            screen_get_window_property_pv(win, SCREEN_PROPERTY_DISPLAY, (void **)&on);
            if (on) screen_get_display_property_cv(on, SCREEN_PROPERTY_ID_STRING, sizeof s, s);
            int sz[2] = {0, 0};
            screen_get_window_property_iv(win, SCREEN_PROPERTY_SIZE, sz);
            printf("  frame %u: window on '%s' size %dx%d\n", f, s, sz[0], sz[1]); fflush(stdout);
        }
    }
    screen_destroy_window(win);
    screen_destroy_context(ctx);
    return 0;
}
