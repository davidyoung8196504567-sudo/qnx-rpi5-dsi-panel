// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2026 David Young
/*
 * touch.c - FT5406 touch controller (0x38 on the panel's I2C, /dev/i2c6) for
 * the RP1 DSI panel, delivered as Screen multi-touch events.
 *
 * The 7" panel's touch IRQ isn't wired to the Pi, so this polls, as Linux
 * rpi-ft5406 / edt-ft5x06 (polling mode) do: register 0x02 = number of points,
 * then 6 bytes per point from 0x03:
 *   [0] event (bits 7:6: 0 down, 1 up, 2 contact) | X[11:8]
 *   [1] X[7:0]   [2] touch id (bits 7:4) | Y[11:8]   [3] Y[7:0]
 * Reads are split (write register, STOP, read), as on the panel MCU.
 *
 * Delivery (display manager + input provider context, flushed after every event):
 *   - a panel app is publishing the 'rpi5-dsi0' stream: screen_send_event()
 *     to that process, in panel coordinates (0..799, 0..479);
 *   - otherwise, while mirroring: screen_inject_event() into the mirrored
 *     display, scaled to its size, so the panel works as a touchscreen for it.
 */
#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <hw/i2c.h>
#include <screen/screen.h>
#include "touch.h"
#include "stream.h"
#include "osk.h"
#include <sys/keycodes.h>

#define TP_ADDR   0x38
#define MAXPTS    10

static int fd = -1, pw, ph, dw, dh;
static screen_context_t ctx;
static screen_display_t disp;
static screen_device_t ptrdev, kbddev;
static int mirror_ptr = 1, mirror_mt = 0;   /* --mirror-touch: pointer | mtouch | both */
static int use_osk;
static pthread_t thr;
static volatile int run;
static unsigned long nevents, nerr, npolls, npoints;
static volatile time_t last_poll;
static int log_raw = 12, flip_x = 1, flip_y = 1, pointer_id = -1;

static int tp_read(uint8_t reg, uint8_t *buf, unsigned n)
{
    struct { i2c_send_t h; uint8_t d[1]; } s;
    memset(&s, 0, sizeof s);
    s.h.slave.addr = TP_ADDR; s.h.slave.fmt = I2C_ADDRFMT_7BIT;
    s.h.len = 1; s.h.stop = 1; s.d[0] = reg;
    int r = devctl(fd, DCMD_I2C_SEND, &s, sizeof s.h + 1, NULL);
    if (r != EOK) return r;
    struct { i2c_recv_t h; uint8_t d[2 + 6 * MAXPTS]; } m;
    memset(&m, 0, sizeof m);
    m.h.slave.addr = TP_ADDR; m.h.slave.fmt = I2C_ADDRFMT_7BIT;
    m.h.len = n; m.h.stop = 1;
    r = devctl(fd, DCMD_I2C_RECV, &m, sizeof m.h + n, NULL);
    if (r == EOK) memcpy(buf, m.d, n);
    return r;
}

/* The mirrored HDMI desktop is mouse-driven (the launcher ignores MTOUCH), so the first
 * contact also acts as a left-button mouse. */
static int inject_pointer(screen_event_t e, int type, int x, int y)
{
    int p[2] = { x * dw / pw, y * dh / ph }, ptr = SCREEN_EVENT_POINTER;
    int buttons = type == SCREEN_EVENT_MTOUCH_RELEASE ? 0 : SCREEN_LEFT_MOUSE_BUTTON;
    screen_set_event_property_iv(e, SCREEN_PROPERTY_TYPE, &ptr);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_POSITION, p);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_SOURCE_POSITION, p);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_BUTTONS, &buttons);
    if (ptrdev) screen_set_event_property_pv(e, SCREEN_PROPERTY_DEVICE, (void **)&ptrdev);
    int flags = SCREEN_FLAG_POSITION_VALID;  /* else the position arrives as 0,0 */
    screen_set_event_property_iv(e, SCREEN_PROPERTY_FLAGS, &flags);
    int r = screen_inject_event(disp, e);
    static int logged;
    if (logged++ < 8) { printf("  touch: pointer %d,%d buttons %d -> %s\n", p[0], p[1], buttons, r ? strerror(errno) : "ok"); fflush(stdout); }
    return r;
}

static void deliver(int type, int id, int x, int y)
{
    screen_event_t e;
    if (screen_create_event(&e)) return;
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    long long t = (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
    int one = 1;
    screen_set_event_property_iv(e, SCREEN_PROPERTY_TYPE, &type);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_TOUCH_ID, &id);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_SEQUENCE_ID, &one);
    screen_set_event_property_llv(e, SCREEN_PROPERTY_TIMESTAMP, &t);

    pid_t pid = stream_producer_pid();
    int r = -1;
    if (pid > 0) {
        int p[2] = { x, y };
        screen_set_event_property_iv(e, SCREEN_PROPERTY_POSITION, p);
        screen_set_event_property_iv(e, SCREEN_PROPERTY_SOURCE_POSITION, p);
        r = screen_send_event(ctx, e, pid);
    } else if (disp && mirror_mt) {
        /* Every finger as a Screen touch event on the HDMI display. No SCREEN_PROPERTY_DEVICE:
         * screen_inject_event rejects touch events tied to a device made with
         * screen_create_device_type (EINVAL), while device-less ones reach the window. */
        int p[2] = { x * dw / pw, y * dh / ph }, flags = SCREEN_FLAG_POSITION_VALID;
        screen_set_event_property_iv(e, SCREEN_PROPERTY_POSITION, p);
        screen_set_event_property_iv(e, SCREEN_PROPERTY_SOURCE_POSITION, p);
        screen_set_event_property_iv(e, SCREEN_PROPERTY_FLAGS, &flags);
        r = screen_inject_event(disp, e);
        static int logged;
        if (logged++ < 8) { printf("  touch: mtouch %d id %d %d,%d -> %s\n", type, id, p[0], p[1], r ? strerror(errno) : "ok"); fflush(stdout); }
        if (mirror_ptr && id == pointer_id) {
            screen_flush_context(ctx, 0);
            if (r) nerr++; else nevents++;
            screen_destroy_event(e);
            if (screen_create_event(&e)) return;
            screen_set_event_property_iv(e, SCREEN_PROPERTY_TYPE, &type);
            r = inject_pointer(e, type, x, y);
        }
    } else if (disp && mirror_ptr && id == pointer_id) {
        r = inject_pointer(e, type, x, y);
    } else {
        screen_destroy_event(e);
        return;
    }
    screen_flush_context(ctx, 0);                 /* deliver now, not at the next flush */
    if (r) nerr++; else nevents++;
    if (r && nerr <= 5) { printf("  touch: deliver failed: %s\n", strerror(errno)); fflush(stdout); }
    screen_destroy_event(e);
}

/* keys from the on-screen keyboard: the same routing as touch */
static void send_key(int sym, int cap, int scan, int mods, int down, int repeat)
{
    screen_event_t e;
    if (screen_create_event(&e)) return;
    int type = SCREEN_EVENT_KEYBOARD;
    int flags = KEY_SYM_VALID | KEY_CAP_VALID | (down ? KEY_DOWN : 0) | (repeat ? KEY_REPEAT : 0) |
                (scan ? KEY_SCAN_VALID : 0);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_TYPE, &type);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_FLAGS, &flags);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_SYM, &sym);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_KEY_CAP, &cap);
    screen_set_event_property_iv(e, SCREEN_PROPERTY_MODIFIERS, &mods);
    if (scan) screen_set_event_property_iv(e, SCREEN_PROPERTY_SCAN, &scan);
    pid_t pid = stream_producer_pid();
    int r = -1;
    if (pid > 0) {
        r = screen_send_event(ctx, e, pid);
    } else if (disp) {
        if (!kbddev && screen_create_device_type(&kbddev, ctx, SCREEN_EVENT_KEYBOARD)) {
            perror("  touch: screen_create_device_type(KEYBOARD)"); kbddev = NULL;
        }
        if (kbddev) screen_set_event_property_pv(e, SCREEN_PROPERTY_DEVICE, (void **)&kbddev);
        r = screen_inject_event(disp, e);
    }
    screen_flush_context(ctx, 0);
    static int logged;
    if (logged++ < 40) {
        printf("  osk: key 0x%x cap 0x%x scan 0x%02x mods 0x%x %s%s -> %s\n", sym, cap, scan, mods,
               down ? "down" : "up", repeat ? " (repeat)" : "", r ? strerror(errno) : (pid > 0 ? "app" : "hdmi"));
        fflush(stdout);
    }
    if (r) nerr++; else nevents++;
    screen_destroy_event(e);
}

static void *loop(void *arg)
{
    (void)arg;
    int down[16] = { 0 }, lx[16], ly[16], kbd[16] = { 0 };   /* kbd: this contact belongs to the OSK */
    uint8_t b[1 + 6 * MAXPTS];
    while (run) {
        usleep(16000);
        int rr = tp_read(0x02, b, 1 + 6 * 5);
        npolls++; last_poll = time(NULL);
        if (rr) { nerr++; continue; }
        int n = b[0] & 0x0f, seen[16] = { 0 };
        if (n > 5) n = 0;                          /* 0xff etc: not ready */
        npoints += n;
        for (int i = 0; i < n; i++) {
            const uint8_t *q = b + 1 + 6 * i;
            int ev = q[0] >> 6, id = q[2] >> 4;
            int x = ((q[0] & 0x0f) << 8) | q[1], y = ((q[2] & 0x0f) << 8) | q[3];
            if (log_raw > 0) { log_raw--; printf("  touch: raw id %d ev %d x %d y %d\n", id, ev, x, y); fflush(stdout); }
            if (ev == 1 || x >= pw || y >= ph) continue;   /* lift handled below */
            if (flip_x) x = pw - 1 - x;                    /* edt-ft5406.dtsi: inverted x and y */
            if (flip_y) y = ph - 1 - y;
            seen[id] = 1;
            if (!down[id]) {
                down[id] = 1;
                kbd[id] = use_osk && osk_touch(OSK_DOWN, id, x, y);
                if (!kbd[id]) { if (pointer_id < 0) pointer_id = id; deliver(SCREEN_EVENT_MTOUCH_TOUCH, id, x, y); }
            } else if (x != lx[id] || y != ly[id]) {
                if (kbd[id]) osk_touch(OSK_MOVE, id, x, y);
                else deliver(SCREEN_EVENT_MTOUCH_MOVE, id, x, y);
            }
            lx[id] = x; ly[id] = y;
        }
        for (int id = 0; id < 16; id++)
            if (down[id] && !seen[id]) {
                down[id] = 0;
                if (kbd[id]) { osk_touch(OSK_UP, id, lx[id], ly[id]); kbd[id] = 0; continue; }
                deliver(SCREEN_EVENT_MTOUCH_RELEASE, id, lx[id], ly[id]);
                if (id == pointer_id) pointer_id = -1;
            }
        if (use_osk) osk_tick();
    }
    return NULL;
}

int touch_start(const char *bus, int panel_w, int panel_h, const char *mirror_id, const char *flip, int osk,
                const char *mirror_touch)
{
    mirror_ptr = strcmp(mirror_touch, "mtouch") != 0;
    mirror_mt = strcmp(mirror_touch, "pointer") != 0;
    printf("  touch: mirror touch as %s\n", mirror_ptr && mirror_mt ? "mouse + multi-touch" : mirror_mt ? "multi-touch" : "mouse");
    use_osk = osk;
    flip_x = strchr(flip, 'x') != NULL; flip_y = strchr(flip, 'y') != NULL;
    printf("  touch: flip x %d y %d\n", flip_x, flip_y);
    pw = panel_w; ph = panel_h;
    fd = open(bus, O_RDWR);
    if (fd < 0) { perror(bus); return -1; }
    uint8_t id[4] = { 0 };
    int r = tp_read(0xa3, id, 1);                 /* FT chip id; rpi-ft5406 doesn't need it */
    printf("  touch: FT5406 at 0x%02x: %s, chip id 0x%02x\n", TP_ADDR, r ? strerror(r) : "ok", id[0]);
    if (screen_create_context(&ctx, SCREEN_DISPLAY_MANAGER_CONTEXT | SCREEN_INPUT_PROVIDER_CONTEXT)) { perror("  touch: screen_create_context(INPUT_PROVIDER)"); return -1; }
    if (mirror_id) {
        int n = 0, want = mirror_id[0] == '#' ? atoi(mirror_id + 1) : -1;
        screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &n);
        screen_display_t *d = calloc(n ? n : 1, sizeof *d);
        screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS, (void **)d);
        for (int i = 0; i < n; i++) {
            char s[64] = "";
            screen_get_display_property_cv(d[i], SCREEN_PROPERTY_ID_STRING, sizeof s, s);
            if (i == want || !strcmp(s, mirror_id)) disp = d[i];
        }
        free(d);
        if (disp) {
            int sz[2] = { 0, 0 };
            screen_get_display_property_iv(disp, SCREEN_PROPERTY_SIZE, sz);
            dw = sz[0]; dh = sz[1];
            printf("  touch: mirror mode injects into display '%s' (%dx%d)\n", mirror_id, dw, dh);
            /* injected input needs a device of our own, attached to the display */
            if (screen_create_device_type(&ptrdev, ctx, SCREEN_EVENT_POINTER)) {
                perror("  touch: screen_create_device_type(POINTER)"); ptrdev = NULL;
            }
        }
    }
    if (use_osk) osk_init(pw, ph, send_key);
    fflush(stdout);
    run = 1;
    if (pthread_create(&thr, NULL, loop, NULL)) { run = 0; return -1; }
    return 0;
}

void touch_stats(unsigned long *events, unsigned long *errors) { *events = nevents; *errors = nerr; }
void touch_poll_stats(unsigned long *polls, unsigned long *points, long *idle_s)
{
    *polls = npolls; *points = npoints; *idle_s = last_poll ? (long)(time(NULL) - last_poll) : -1;
}

void touch_stop(void)
{
    if (run) { run = 0; pthread_join(thr, NULL); }
    if (ptrdev) screen_destroy_device(ptrdev);
    if (kbddev) screen_destroy_device(kbddev);
    if (ctx) screen_destroy_context(ctx);
    if (fd >= 0) close(fd);
}
