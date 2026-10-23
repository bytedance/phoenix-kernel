/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2012-2014, 2017-2018, The Linux Foundation. All rights reserved.
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#ifndef _DSP_ADSP_LOADER_H_
#define _DSP_ADSP_LOADER_H_

#include <sound/soc.h>

// Pico-Audio start: AUDIO_F0022: Adding adsp ssr interface
void snd_adsp_ssr_add_controls(struct snd_soc_component *component);
int adsp_subsystem_restart(int restart_level);
// Pico-Audio end: AUDIO_F0022

#endif