/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (c) 2026 David Young */
#pragma once
/* mirror_touch: "pointer" (first finger as a mouse), "mtouch" (every finger as touch) or "both" */
int touch_start(const char *bus, int panel_w, int panel_h, const char *mirror_id, const char *flip, int osk,
                const char *mirror_touch);
void touch_stats(unsigned long *events, unsigned long *errors);
void touch_poll_stats(unsigned long *polls, unsigned long *points, long *idle_s);
void touch_stop(void);
