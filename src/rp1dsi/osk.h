/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (c) 2026 David Young */
#pragma once
#include <stdint.h>
enum { OSK_DOWN, OSK_MOVE, OSK_UP };
/* sym/cap: QNX keycodes or characters; scan: USB usage; mods: KEYMOD_*; repeat: KEY_REPEAT */
typedef void (*osk_sender_t)(int sym, int cap, int scan, int mods, int down, int repeat);
void osk_init(int panel_w, int panel_h, osk_sender_t sender);
int  osk_touch(int phase, int id, int x, int y);   /* 1 if the keyboard took this touch */
void osk_tick(void);                                /* key repeat; call every touch poll */
int  osk_dirty(void);
void osk_compose(uint32_t *fb, unsigned stride);    /* draw the keyboard or its tab over fb */
/* Frame copies leave the keyboard alone, so the panel never scans out a half-redrawn keyboard:
 * rows >= osk_clip_row get only their first osk_clip_col pixels copied. No keyboard: no clip. */
extern volatile int osk_clip_row, osk_clip_col;
static inline unsigned osk_row_px(int y, unsigned w)
{
    return y < osk_clip_row ? w : (unsigned)osk_clip_col < w ? (unsigned)osk_clip_col : w;
}
