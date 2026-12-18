/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (c) 2026 David Young */
#pragma once
#include <stdint.h>
int mirror_open(const char *id_string, int w, int h);
int mirror_frame(uint32_t *fb, unsigned fb_stride_bytes);
void mirror_close(void);
