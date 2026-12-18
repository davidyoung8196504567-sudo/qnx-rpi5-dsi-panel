// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2026 David Young
/*
 * mirror.c - copy a QNX Screen display (normally a virtual display sized to
 * the panel) into the rp1dsi framebuffer.
 *
 * Screen composites windows on the virtual display; screen_read_display()
 * (display-manager context, GPU blit) grabs it into a native pixmap, and
 * the rows are copied into the DSI scanout buffer. Screen's RGBA8888 is
 * 0xAARRGGBB in memory, i.e. the XRGB8888 layout the DPI DMA is set up
 * for, so no conversion is needed.
 */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <screen/screen.h>
#include "mirror.h"
#include "osk.h"

static screen_context_t ctx;
static screen_display_t disp;
static screen_pixmap_t pix;
static screen_buffer_t pbuf;
static uint8_t *pptr;
static int pstride, mw, mh;

int mirror_open(const char *id, int w, int h)
{
    if (screen_create_context(&ctx, SCREEN_DISPLAY_MANAGER_CONTEXT)) {
        perror("screen_create_context(DISPLAY_MANAGER)");
        return -1;
    }
    int n = 0;
    screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &n);
    screen_display_t *d = calloc(n ? n : 1, sizeof *d);
    screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS, (void **)d);
    /* "#N" picks display index N (0 = first HDMI), so a boot script doesn't
     * depend on the attached monitor's EDID name. */
    int want = (id[0] == '#') ? atoi(id + 1) : -1;
    for (int i = 0; i < n; i++) {
        char s[64] = "";
        int sz[2] = { 0, 0 };
        screen_get_display_property_cv(d[i], SCREEN_PROPERTY_ID_STRING, sizeof s, s);
        screen_get_display_property_iv(d[i], SCREEN_PROPERTY_SIZE, sz);
        printf("  screen display %d: id_string '%s' %dx%d%s\n", i, s, sz[0], sz[1],
               (i == want || !strcmp(s, id)) ? "  <- mirrored to DSI" : "");
        if (i == want || !strcmp(s, id)) disp = d[i];
    }
    free(d);
    if (!disp) { fprintf(stderr, "no Screen display with id_string '%s'\n", id); return -1; }

    int fmt = SCREEN_FORMAT_RGBA8888, usage = SCREEN_USAGE_NATIVE | SCREEN_USAGE_READ;
    int size[2] = { w, h };
    if (screen_create_pixmap(&pix, ctx) ||
        screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_FORMAT, &fmt) ||
        screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_USAGE, &usage) ||
        screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_BUFFER_SIZE, size) ||
        screen_create_pixmap_buffer(pix) ||
        screen_get_pixmap_property_pv(pix, SCREEN_PROPERTY_RENDER_BUFFERS, (void **)&pbuf) ||
        screen_get_buffer_property_pv(pbuf, SCREEN_PROPERTY_POINTER, (void **)&pptr) ||
        screen_get_buffer_property_iv(pbuf, SCREEN_PROPERTY_STRIDE, &pstride)) {
        perror("screen pixmap");
        return -1;
    }
    mw = w; mh = h;
    return 0;
}

int mirror_frame(uint32_t *fb, unsigned fb_stride_bytes)
{
    if (screen_read_display(disp, pbuf, 0, NULL, 0)) return -1;
    for (int y = 0; y < mh; y++)
        memcpy((uint8_t *)fb + (size_t)y * fb_stride_bytes, pptr + (size_t)y * pstride, (size_t)osk_row_px(y, mw) * 4);
    return 0;
}

void mirror_close(void)
{
    if (pix) screen_destroy_pixmap(pix);
    if (ctx) screen_destroy_context(ctx);
}
