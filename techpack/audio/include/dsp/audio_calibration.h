/* Copyright (c) 2014, 2017 The Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */
#ifndef _AUDIO_CALIBRATION_H
#define _AUDIO_CALIBRATION_H

#include <linux/msm_audio_calibration.h>

/* Used by driver in buffer_number field to notify client
 * To update all blocks, for example: freeing all memory
 */
#define ALL_CAL_BLOCKS		-1


struct audio_cal_callbacks {
	int (*alloc)(int32_t cal_type, size_t data_size, void *data);
	int (*dealloc)(int32_t cal_type, size_t data_size, void *data);
	int (*pre_cal)(int32_t cal_type, size_t data_size, void *data);
	int (*set_cal)(int32_t cal_type, size_t data_size, void *data);
	int (*get_cal)(int32_t cal_type, size_t data_size, void *data);
	int (*post_cal)(int32_t cal_type, size_t data_size, void *data);
};

struct audio_cal_reg {
	int32_t				cal_type;
	struct audio_cal_callbacks	callbacks;
};

int audio_cal_register(int num_cal_types, struct audio_cal_reg *reg_data);
int audio_cal_deregister(int num_cal_types, struct audio_cal_reg *reg_data);

/*
 * OpenUI (h4-3c2): which calibration types /dev/msm_audio_cal lets through
 * in this boot (the "cut"), to try the ACDB of MIUI piece by piece. The
 * texts are the values of the mixer control "OpenUI ACDB Cut"
 * (msm-pcm-routing-v2.c), in this order; index 0, "full", lets all through.
 * The first cut set, or "full" at the first calibration when none was set
 * before, stays until the phone reboots.
 */
#define AUDIO_CAL_OPENUI_CUT_NUM 8
extern const char * const audio_cal_openui_cut_texts[AUDIO_CAL_OPENUI_CUT_NUM];
int audio_cal_openui_set_cut(unsigned int cut);
unsigned int audio_cal_openui_get_cut(void);

#endif
