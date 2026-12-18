/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (c) 2026 David Young */
#pragma once
#include <stdint.h>
#include <sys/types.h>
int stream_open(const char *id_string, int ctx_type);
int stream_poll(uint32_t *fb, unsigned fb_stride, int w, int h);
int stream_connected(void);
void stream_close(void);
pid_t stream_producer_pid(void);   /* >0 while a producer is connected */
