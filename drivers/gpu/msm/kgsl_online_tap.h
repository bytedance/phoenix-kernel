// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __KGSL_ONLINE_TAP_H__
#define __KGSL_ONLINE_TAP_H__

enum {
	TAP_EXEC_1NS = 1,
	TAP_EXEC_1US = 10,
	TAP_EXEC_512US = 19,
	TAP_EXEC_1MS = 20,
	TAP_EXEC_2MS = 21,
	TAP_EXEC_4MS = 22,
	TAP_EXEC_8MS = 23,
	TAP_EXEC_16MS = 24,
};

enum {
	TAP_PERIOD_1NS_1US = 0,
	TAP_PERIOD_1US_512US,
	TAP_PERIOD_512US_1MS,
	TAP_PERIOD_1MS_2MS,
	TAP_PERIOD_2MS_4MS,
	TAP_PERIOD_4MS_8MS,
	TAP_PERIOD_8MS_16MS,
	TAP_PERIOD_EXCEED,
	TAP_PERIOD_COUNT,
};

#if defined(CONFIG_KGSL_ONLINE_TAP) && defined(KGSL_ONLINE_TAP_ENABLED)
#include "kgsl_device.h"
extern struct static_key_false  kgsl_tap_key;

struct kgsl_device *kgsl_tap_get_device(void);
#define DEFINE_KGSL_TAP_DURATION \
	unsigned long kgsl_tap_duration; \
	struct kgsl_online_tap *kgsl_tap;

static inline bool kgsl_tap_enabled(void)
{
	return static_branch_likely(&kgsl_tap_key);
}

#define kgsl_online_tap_begin() \
	do { \
		if (!kgsl_tap_enabled()) \
			break; \
		kgsl_tap_duration = ktime_get_ns(); \
	} while(0)

#define kgsl_online_tap_end(T) \
	do { \
		if (!kgsl_tap_enabled()) \
			break; \
                kgsl_tap = (struct kgsl_online_tap*)(kgsl_tap_get_device()->kgsl_tap); \
		kgsl_tap_duration = ktime_get_ns() - kgsl_tap_duration; \
		caculate_and_inc_counter(kgsl_tap->T, kgsl_tap_duration); \
	} while(0)

#define kgsl_online_tap_accu(C) \
	do { \
		if (!kgsl_tap_enabled()) \
			break; \
		(((struct kgsl_online_tap*) \
			  (kgsl_tap_get_device()->kgsl_tap))->C)++; \
	} while(0)

static void __maybe_unused
caculate_and_inc_counter(unsigned int *counter,
				     unsigned long duration)
{
	unsigned int msb = 63 - __builtin_clzll(duration);

	switch (msb) {
	case TAP_EXEC_1NS ... TAP_EXEC_1US - 1:
		counter[TAP_PERIOD_1NS_1US]++;
		break;
	case TAP_EXEC_1US ... TAP_EXEC_512US - 1:
		counter[TAP_PERIOD_1US_512US]++;
		break;
	case TAP_EXEC_512US ... TAP_EXEC_1MS - 1:
		counter[TAP_PERIOD_512US_1MS]++;
		break;
	case TAP_EXEC_1MS ... TAP_EXEC_2MS - 1:
		counter[TAP_PERIOD_1MS_2MS]++;
		break;
	case TAP_EXEC_2MS ... TAP_EXEC_4MS - 1:
		counter[TAP_PERIOD_2MS_4MS]++;
		break;
	case TAP_EXEC_4MS ... TAP_EXEC_8MS - 1:
		counter[TAP_PERIOD_4MS_8MS]++;
		break;
	case TAP_EXEC_8MS ... TAP_EXEC_16MS - 1:
		counter[TAP_PERIOD_8MS_16MS]++;
		break;
	default:
		counter[TAP_PERIOD_EXCEED]++;
		break;
	}
}
#else
#define DEFINE_KGSL_TAP_DURATION
#define kgsl_online_tap_begin()
#define kgsl_online_tap_end(T)
#define kgsl_online_tap_accu(C)
#endif

const struct kgsl_online_tap *kgsl_online_tap_data(void);
void kgsl_online_tap_clear(void);

struct kgsl_sched_tap {
	/* Delay count of glFlush() */
	unsigned int p_flush[TAP_PERIOD_COUNT];
	unsigned int p_flush_composite[TAP_PERIOD_COUNT];
	/* Delay count of submitting drawcall by compositor */
	unsigned int p_submit[TAP_PERIOD_COUNT];
	unsigned int p_submit_composite[TAP_PERIOD_COUNT];
	/* Timeout count of preempt */
	unsigned int e_preempt_timeout;
};

struct kgsl_gmem_tap {
	/* Delay count of allocing or freeing gpu memory */
	unsigned int p_alloc[TAP_PERIOD_COUNT];
	unsigned int p_free[TAP_PERIOD_COUNT];
	/* Delay count of mapping or unmapping memory for GPU */
	unsigned int p_gmap[TAP_PERIOD_COUNT];
	unsigned int p_gumap[TAP_PERIOD_COUNT];
	/* Delay count of kgsl_get_unmapped_area for CPU */
	unsigned int p_get_area[TAP_PERIOD_COUNT];
	/* Delay count of mapping or unmapping memory for CPU */
	unsigned int p_cmap[TAP_PERIOD_COUNT];
	/* Delay count of gmem page fault for CPU */
	unsigned int p_cfault[TAP_PERIOD_COUNT];
	/* Count of smmu fault */
	unsigned int e_smmu_fault;
};

struct kgsl_bus_tap {
	/* Count of memory bandwidth */
	unsigned int e_ddr_pressure;
};

struct kgsl_stat_tap {
	/* Count of CP HW Error */
	unsigned int e_cp_error;
	/* Count of GPU HW Error */
	unsigned int e_hw_error;
	/* Count of GPU Hang */
	unsigned int e_hw_hang;
	/* Count of GPU Reset */
	unsigned int e_hw_reset;
};

struct kgsl_online_tap {
	struct kgsl_sched_tap sched;
	struct kgsl_gmem_tap gmem;
	struct kgsl_bus_tap bus;
	struct kgsl_stat_tap stat;
};

#endif