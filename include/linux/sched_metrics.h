// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef _LINUX_SCHED_METRICS_H
#define _LINUX_SCHED_METRICS_H


#define RECORD_NUM          10

struct sched_metrics_array_t {
	unsigned long long  rt_nr_running;
	unsigned long long  rt_runtime;
	unsigned long long  rt_run_delay;
	unsigned long long  irqtime;
};

struct sched_metrics_t {
	struct sched_metrics_array_t  array[RECORD_NUM];
	unsigned long long  rt_runtime_sum;
	unsigned long long  rt_run_delay_sum;
};

struct sched_metrics_info {
	unsigned int  rt_runtime[RECORD_NUM];
	unsigned int  rt_runtime_sum[NR_CPUS+1];
	unsigned int  rt_nr_running[RECORD_NUM];

	unsigned int  rt_run_delay[RECORD_NUM];
	unsigned int  rt_run_delay_sum[NR_CPUS+1];

	unsigned int  irqtime[RECORD_NUM];
	unsigned int  all_irqtime_sum[NR_CPUS+1];
};

extern struct sched_metrics_info * sched_metrics_info_upload(void);
extern struct static_key_true  sched_metrics_enable;


extern __always_inline void runtime_histogram_data_store(struct sched_metrics_array_t array[],  unsigned long long runtime, struct task_struct *t);
extern __always_inline void runqueue_length_histogram_data_store(struct sched_metrics_array_t array[], unsigned int rt_nr_running);
extern __always_inline void rundelay_histogram_data_store(struct sched_metrics_array_t array[], unsigned long long delta);
extern __always_inline void irqtime_histogram_data_store(struct sched_metrics_array_t array[], unsigned long long delta);

#endif
