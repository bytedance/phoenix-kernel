// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __CPUSET_PROMOTION_H
#define __CPUSET_PROMOTION_H

#ifdef CONFIG_CPUSET_PROMOTION
#include <linux/sched.h>

#define CPUSET_PROMOTION_TASK_MAX					2

#define CPU_PROMOTION_MASK						\
        (cpumask_t) { {							\
                [0 ... BITS_TO_LONGS(NR_CPUS)-1] = 0xffUL		\
        } }

#define CPU_PERF_AVOIDANCE_MASK							\
        (cpumask_t) { {							\
                [0 ... BITS_TO_LONGS(NR_CPUS)-1] = 0xf0UL		\
        } }

#define CPU_SMALL_CORE_MASK						\
        (cpumask_t) { {							\
                [0 ... BITS_TO_LONGS(NR_CPUS)-1] = 0xfUL		\
        } }

#define CPUSET_PROMOTION_IDLE_SLICE 1
#define CPUSET_PROMOTION_PROCESS_IDLE_SLICE 2

#define CPUSET_PROMOTION_PERF_FIRST 4

static inline bool isTaskCpusetPromotion(struct task_struct *p) {
	if ((p->cpuset_promotion & 0xf) == CPUSET_PROMOTION_IDLE_SLICE || (p->group_leader->cpuset_promotion & 0xf) == CPUSET_PROMOTION_PROCESS_IDLE_SLICE) {
		return true;
	}
	return false;
}

static inline bool isTaskPerfFirst(struct task_struct *p) {
	if ((p->cpuset_promotion & CPUSET_PROMOTION_PERF_FIRST) != 0) {
		return true;
	}
	return false;
}
#endif
#endif
