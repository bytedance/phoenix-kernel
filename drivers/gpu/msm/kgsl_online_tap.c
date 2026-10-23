// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/vmalloc.h>
#include <linux/ktime.h>
#include "kgsl_device.h"

#define KGSL_ONLINE_TAP_ENABLED
#include "kgsl_online_tap.h"

#ifdef CONFIG_KGSL_ONLINE_TAP
/* Show the period events */
#define KGSL_TAP_SHOW_PERIOD(ITEM) \
        "%-29s 0x%-8x 0x%-8x 0x%-8x 0x%-8x 0x%-8x 0x%-8x 0x%-8x 0x%-8x\n", \
	" " #ITEM, \
	tap->ITEM[TAP_PERIOD_1NS_1US], tap->ITEM[TAP_PERIOD_1US_512US], \
	tap->ITEM[TAP_PERIOD_512US_1MS], tap->ITEM[TAP_PERIOD_1MS_2MS], \
	tap->ITEM[TAP_PERIOD_2MS_4MS], tap->ITEM[TAP_PERIOD_4MS_8MS], \
	tap->ITEM[TAP_PERIOD_8MS_16MS], tap->ITEM[TAP_PERIOD_EXCEED]

#define KGSL_TAP_SHOW_PERIOD_WRAPPER(CUR, START, CNT, ITEM) \
	if (PAGE_SIZE - (CUR - START) > 0) { \
		CNT = scnprintf(p, PAGE_SIZE - (CUR - START), \
				KGSL_TAP_SHOW_PERIOD(ITEM)); \
		CUR += CNT; \
	}

/* Show the exception events */
#define KGSL_TAP_SHOW_CNT(ITEM) \
        "%-29s : 0x%x\n", \
	" " #ITEM, \
	tap->ITEM

#define KGSL_TAP_SHOW_CNT_WRAPPER(CUR, START, CNT, ITEM) \
	if (PAGE_SIZE - (CUR - START) > 0) { \
			CNT = scnprintf(p, PAGE_SIZE - (CUR - START), \
					KGSL_TAP_SHOW_CNT(ITEM)); \
			CUR += CNT; \
	}

/* Show the events title */
#define KGSL_TAP_SHOW_TITLE_WRAPPER(CUR, START, CNT, TITLE...) \
	if (PAGE_SIZE - (CUR - START) > 0) { \
		CNT = scnprintf(p, PAGE_SIZE - (CUR - START), ##TITLE); \
		CUR += CNT; \
	}

DEFINE_STATIC_KEY_FALSE(kgsl_tap_key);
static struct kgsl_device *kgsl_tap_device;

struct kgsl_device *kgsl_tap_get_device(void)
{
	return kgsl_tap_device;
}

int kgsl_tap_result_show(struct kgsl_device *device, char *buf)
{
	struct kgsl_online_tap *tap =
		(struct kgsl_online_tap*)device->kgsl_tap;
	char *p = buf;
	int n;

	if (!kgsl_tap_enabled()) {
		KGSL_TAP_SHOW_TITLE_WRAPPER(p, buf, n,
			"GPUTAP Not Enabled\n");
		goto skip;
	}

	/* kgsl tap period title */
	KGSL_TAP_SHOW_TITLE_WRAPPER(p, buf, n,
		"Period Events:\n");
	KGSL_TAP_SHOW_TITLE_WRAPPER(p, buf, n,
		"%29s %-10s %-10s %-10s %-10s %-10s %-10s %-10s %-10s\n",
		"",
		"1ns-1us", "1us-512us", "512us-1ms", "1ms-2ms",
		"2ms-4ms", "4ms-8ms", "8ms-16ms", ">16ms");

	/* kgsl tap period data */
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, sched.p_flush);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, sched.p_flush_composite);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, sched.p_submit);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, sched.p_submit_composite);

	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, gmem.p_alloc);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, gmem.p_free);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, gmem.p_gmap);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, gmem.p_gumap);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, gmem.p_get_area);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, gmem.p_cmap);
	KGSL_TAP_SHOW_PERIOD_WRAPPER(p, buf, n, gmem.p_cfault);

	/* kgsl tap exception title */
	KGSL_TAP_SHOW_TITLE_WRAPPER(p, buf, n,
		"\nException Events:\n");

	/* kgsl tap exception data */
	KGSL_TAP_SHOW_CNT_WRAPPER(p, buf, n, sched.e_preempt_timeout);

	KGSL_TAP_SHOW_CNT_WRAPPER(p, buf, n, gmem.e_smmu_fault);

	KGSL_TAP_SHOW_CNT_WRAPPER(p, buf, n, bus.e_ddr_pressure);

	KGSL_TAP_SHOW_CNT_WRAPPER(p, buf, n, stat.e_cp_error);
	KGSL_TAP_SHOW_CNT_WRAPPER(p, buf, n, stat.e_hw_error);
	KGSL_TAP_SHOW_CNT_WRAPPER(p, buf, n, stat.e_hw_hang);
	KGSL_TAP_SHOW_CNT_WRAPPER(p, buf, n, stat.e_hw_reset);

skip:
	return p - buf;
}

const struct kgsl_online_tap *kgsl_online_tap_data(void)
{
	if (!kgsl_tap_enabled())
		return NULL;

	return kgsl_tap_get_device()->kgsl_tap;
}

void kgsl_online_tap_clear(void)
{
	struct kgsl_online_tap *tap;

	if (!kgsl_tap_enabled())
		return;

	tap = kgsl_tap_get_device()->kgsl_tap;
	memset(tap, 0, sizeof(struct kgsl_online_tap));
}

int kgsl_online_tap_init(struct kgsl_device *device)
{
	if (kgsl_tap_enabled())
		goto done;

	device->kgsl_tap = (void*)vzalloc(sizeof(struct kgsl_online_tap));
	if (!device->kgsl_tap)
		return -ENOMEM;

	kgsl_tap_device = device;

	/* Make sure kgsl_tap_device set before enable kgsl tap */
	wmb();

	/* enable kgsl online tag */
	static_branch_enable(&kgsl_tap_key);

done:
	return 0;
}
#else
int kgsl_tap_result_show(struct kgsl_device *device, char *buf)
{
	return 0;
}

const struct kgsl_online_tap *kgsl_online_tap_data(void)
{
	return NULL;
}

void kgsl_online_tap_clear(void) {}

int kgsl_online_tap_init(struct kgsl_device *device)
{
	return 0;
}
#endif
