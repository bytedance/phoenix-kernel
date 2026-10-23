// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/fs.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/sched/task.h>
#include <linux/sched/rt.h>
#include <linux/seq_file.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/sched.h>
#include <linux/bitops.h>
#include "sched.h"
#include <linux/sched_metrics.h>

#define NR_RUNNING_ARRAY_LENGTH  RECORD_NUM
#define RUNTIME_ARRAY_LENGTH     RECORD_NUM
#define RUN_DELAY_ARRAY_LENGTH   RECORD_NUM
#define IRQTIME_ARRAY_LENGTH     RECORD_NUM

DEFINE_PER_CPU(struct sched_metrics_t, sched_metrics_data);
DECLARE_PER_CPU(struct irqtime, cpu_irqtime);

static struct sched_metrics_info sm_delta_info = { };

static struct sched_metrics_data_cal_t {
	struct sched_metrics_array_t array[RECORD_NUM];
	unsigned long long rt_run_delay_sum[NR_CPUS + 1];
	unsigned long long rt_runtime_sum[NR_CPUS + 1];
	unsigned long long all_irqtime_sum[NR_CPUS + 1];
} sched_metrics_data_cal[2];

__always_inline void runtime_histogram_data_store(struct sched_metrics_array_t array[],  unsigned long long runtime, struct task_struct *t)
{

	/*
	   index_us            count
	   0                   xxxx
	   128     1<<17       xxx
	   256     1<<18       xx
	   512     1<<19       xx
	   1024    1<<20       x
	   2048    1<<21       x
	   4096    1<<22       x
	   8192    1<<23       x
	   16384   1<<24       x
	   32768   1<<25       x
	 */

	if (runtime < 500000) {
		array[0].rt_runtime++;
		t->se.statistics.exec_time_histogram[0]++;

	} else if (runtime < 1000000) {
		array[1].rt_runtime++;
		t->se.statistics.exec_time_histogram[1]++;

	} else if (runtime < 3000000) {
		array[2].rt_runtime++;
		t->se.statistics.exec_time_histogram[2]++;

	} else if (runtime < 5000000) {
		array[3].rt_runtime++;
		t->se.statistics.exec_time_histogram[3]++;

	} else if (runtime < 8000000) {
		array[4].rt_runtime++;
		t->se.statistics.exec_time_histogram[4]++;

	} else if (runtime < 11000000) {
		array[5].rt_runtime++;
		t->se.statistics.exec_time_histogram[5]++;

	} else if (runtime < 13000000) {
		array[6].rt_runtime++;
		t->se.statistics.exec_time_histogram[6]++;

	} else if (runtime < 16000000) {
		array[7].rt_runtime++;
		t->se.statistics.exec_time_histogram[7]++;

	} else if (runtime < 20000000) {
		array[8].rt_runtime++;
		t->se.statistics.exec_time_histogram[8]++;

	} else {
		array[9].rt_runtime++;
		t->se.statistics.exec_time_histogram[9]++;
	}
}

__always_inline void runqueue_length_histogram_data_store(struct sched_metrics_array_t array[], unsigned int rt_nr_running)
{
	/*
	   index_us    count
	   0           xxxx
	   1           xxx
	   2           xx
	   3           xx
	   4           x
	   5           x
	   6           x
	   7           x
	   8           x
	 */


	if (rt_nr_running < 1) { //stop class is recognized as RT class, but runqueue length is 0.
		array[0].rt_nr_running++;

	} else if (rt_nr_running < 2) {
		array[1].rt_nr_running++;

	} else if (rt_nr_running < 3) {
		array[2].rt_nr_running++;

	} else if (rt_nr_running < 4) {
		array[3].rt_nr_running++;

	} else if (rt_nr_running < 5) {
		array[4].rt_nr_running++;

	} else if (rt_nr_running < 6) {
		array[5].rt_nr_running++;

	} else if (rt_nr_running < 7) {
		array[6].rt_nr_running++;

	} else if (rt_nr_running < 8) {
		array[7].rt_nr_running++;

	} else if (rt_nr_running < 9) {
		array[8].rt_nr_running++;

	} else {
		array[9].rt_nr_running++;
	}
}

__always_inline void rundelay_histogram_data_store(struct sched_metrics_array_t array[], unsigned long long delta)
{
	if (delta < 200000)
		array[0].rt_run_delay++;

	else if (delta < 500000)
		array[1].rt_run_delay++;

	else if (delta < 1000000)
		array[2].rt_run_delay++;

	else if (delta < 1500000)
		array[3].rt_run_delay++;

	else if (delta < 2000000)
		array[4].rt_run_delay++;

	else if (delta < 3000000)
		array[5].rt_run_delay++;

	else if (delta < 4000000)
		array[6].rt_run_delay++;

	else if (delta < 6000000)
		array[7].rt_run_delay++;

	else if (delta < 8000000)
		array[8].rt_run_delay++;
	else
		array[9].rt_run_delay++;
}


__always_inline void irqtime_histogram_data_store(struct sched_metrics_array_t array[], unsigned long long delta)
{
	if (delta < 100000)
		array[0].irqtime++;

	else if (delta < 200000)
		array[1].irqtime++;

	else if (delta < 300000)
		array[2].irqtime++;

	else if (delta < 500000)
		array[3].irqtime++;

	else if (delta < 1000000)
		array[4].irqtime++;

	else if (delta < 2000000)
		array[5].irqtime++;

	else if (delta < 4000000)
		array[6].irqtime++;

	else if (delta < 6000000)
		array[7].irqtime++;

	else if (delta < 8000000)
		array[8].irqtime++;
	else
		array[9].irqtime++;
}
struct sched_metrics_info *sched_metrics_info_upload(void)
{
	int i, k, last_index;

	static unsigned int index = 0;

	memset(&sched_metrics_data_cal[index], 0, sizeof(struct sched_metrics_data_cal_t));
	for_each_possible_cpu(i) {
		for (k = 0; k < RECORD_NUM; k++) {
			sched_metrics_data_cal[index].array[k].rt_runtime +=
				(per_cpu_ptr(&sched_metrics_data, i))->array[k].rt_runtime;
			sched_metrics_data_cal[index].array[k].rt_nr_running +=
				(per_cpu_ptr(&sched_metrics_data, i))->array[k].rt_nr_running;
			sched_metrics_data_cal[index].array[k].rt_run_delay +=
				(per_cpu_ptr(&sched_metrics_data, i))->array[k].rt_run_delay;
			sched_metrics_data_cal[index].array[k].irqtime +=
				(per_cpu_ptr(&sched_metrics_data, i))->array[k].irqtime;
		}

		sched_metrics_data_cal[index].rt_runtime_sum[i] = (per_cpu_ptr(&sched_metrics_data, i))->rt_runtime_sum;
		sched_metrics_data_cal[index].rt_run_delay_sum[i] = (per_cpu_ptr(&sched_metrics_data, i))->rt_run_delay_sum;
		sched_metrics_data_cal[index].all_irqtime_sum[i] = (per_cpu_ptr(&cpu_irqtime, i))->total;

		sched_metrics_data_cal[index].rt_runtime_sum[NR_CPUS] += sched_metrics_data_cal[index].rt_runtime_sum[i];
		sched_metrics_data_cal[index].rt_run_delay_sum[NR_CPUS] += sched_metrics_data_cal[index].rt_run_delay_sum[i];
		sched_metrics_data_cal[index].all_irqtime_sum[NR_CPUS] += sched_metrics_data_cal[index].all_irqtime_sum[i];
	}

	last_index = index ^ 0x01;

	for (i = 0; i < RECORD_NUM; i++) {
		sm_delta_info.rt_runtime[i] = (unsigned int)(
				sched_metrics_data_cal[index].array[i].rt_runtime -
				sched_metrics_data_cal[last_index].array[i].rt_runtime);
		sm_delta_info.rt_nr_running[i] = (unsigned int)(
				sched_metrics_data_cal[index].array[i].rt_nr_running -
				sched_metrics_data_cal[last_index].array[i].rt_nr_running);
		sm_delta_info.rt_run_delay[i] = (unsigned int)(
				sched_metrics_data_cal[index].array[i].rt_run_delay -
				sched_metrics_data_cal[last_index].array[i].rt_run_delay);
		sm_delta_info.irqtime[i] = (unsigned int)(
				sched_metrics_data_cal[index].array[i].irqtime -
				sched_metrics_data_cal[last_index].array[i].irqtime);
	}

	for (k = 0; k < NR_CPUS+1; k++) {
		sm_delta_info.rt_runtime_sum[k] = (unsigned int)((
				sched_metrics_data_cal[index].rt_runtime_sum[k] -
				sched_metrics_data_cal[last_index].rt_runtime_sum[k]) >> 10);
		sm_delta_info.rt_run_delay_sum[k] = (unsigned int)((
				sched_metrics_data_cal[index].rt_run_delay_sum[k] -
				sched_metrics_data_cal[last_index].rt_run_delay_sum[k]) >> 10);
		sm_delta_info.all_irqtime_sum[k] = (unsigned int)((
				sched_metrics_data_cal[index].all_irqtime_sum[k] -
				sched_metrics_data_cal[last_index].all_irqtime_sum[k]) >> 10);
	}

	index = last_index;
	return &sm_delta_info;
}

static int sched_metrics_runtime_total_show(struct seq_file *m, void *v)
{
	int i, k;
	unsigned long long  total[RUNTIME_ARRAY_LENGTH] = {0};
	struct sched_metrics_array_t *array;

	seq_printf(m, "%s" , "histogram rt_runtime total (us):\n");
	seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
			200, 500, 1000, 1500, 2000, 3000, 4000, 6000, 8000, "others");

	for (i = 0; i < NR_CPUS; i++)
	{
		seq_printf(m, "%7s %d:", "cpu", i);
		array = per_cpu_ptr(&sched_metrics_data, i)->array;
		for (k = 0; k < RUNTIME_ARRAY_LENGTH ; k++) {
			seq_printf(m, "%15llu ", array[k].rt_runtime);
			total[k] += array[k].rt_runtime;
		}
		seq_printf(m, "\n");
	}

	seq_printf(m, "%10s", "cpu:");
	for (k = 0; k < RUNTIME_ARRAY_LENGTH ; k++)
		seq_printf(m, "%15llu ", total[k]);
	seq_printf(m, "\n");
	return 0;
}

static int sched_metrics_runtime_show(struct seq_file *m, void *v)
{
	int i, k;

	static int index = 0;
	static unsigned long long (*last)[RUNTIME_ARRAY_LENGTH];

	if (index == 0) {
		last = kzalloc(sizeof(unsigned long long)*RUNTIME_ARRAY_LENGTH*(NR_CPUS+1),
				GFP_KERNEL);
		if (last == NULL) {
			seq_printf(m, "%s\n", "Memory kzalloc failed");
			return 0;
		}

		for_each_possible_cpu(i) {
			for (k = 0; k < RUNTIME_ARRAY_LENGTH; k++)
				last[i][k] = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).rt_runtime;
		}
		index = 1;
	} else {
		seq_printf(m, "%s" , "histogram rt_runtime interval (us):\n");
		seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
			200, 500, 1000, 1500, 2000, 3000, 4000, 6000, 8000, "others");

		for_each_possible_cpu(i) {
			seq_printf(m, "%7s %d:", "cpu", i);
			for (k = 0; k < RUNTIME_ARRAY_LENGTH; k++) {
				unsigned long long dif = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).rt_runtime - last[i][k];
				last[NR_CPUS][k] += dif;
				seq_printf(m, "%15u ", (unsigned)(dif));
			}
			seq_printf(m, "\n");
		}
		seq_printf(m, "%10s", "cpu:");
		for (k = 0; k < RUNTIME_ARRAY_LENGTH; k++)
			seq_printf(m, "%15u ", (unsigned)(last[NR_CPUS][k]));
		seq_printf(m, "\n");
		kfree(last);
		index = 0;
	}
	return 0;
}

static int sched_metrics_runtime_sum_total_show(struct seq_file *m, void *v)
{
	int i;
	unsigned long long total = 0;
	unsigned long long rt_runtime_sum = 0;

	seq_printf(m, "%s" , "rt_runtime_sum total (ms):\n");
	for (i = 0; i < NR_CPUS; i++)
		seq_printf(m, "%15s%d ", "cpu", i);
	seq_printf(m, "%16s", "cpu\n");

	for (i = 0; i < NR_CPUS; i++)
	{
		rt_runtime_sum = per_cpu_ptr(&sched_metrics_data, i)->rt_runtime_sum;
		total += rt_runtime_sum;
		seq_printf(m, "%16llu ", rt_runtime_sum/1000000);
	}

	seq_printf(m, "%15llu\n", total/1000000);
	return 0;
}

static int sched_metrics_runtime_sum_show(struct seq_file *m, void *v)
{
	int i;

	static int index = 0;
	static unsigned long long *last;
	unsigned long long total = 0;

	if (index == 0) {
		last = kzalloc(sizeof(unsigned long long)*(NR_CPUS), GFP_KERNEL);
		if (last == NULL) {
			seq_printf(m, "%s\n", "Memory kzalloc failed");
			return 0;
		}

		for_each_possible_cpu(i) {
			last[i] = (per_cpu_ptr(&sched_metrics_data, i))->rt_runtime_sum;
		}
		index = 1;
	} else {
		seq_printf(m, "%s" , "rt_runtime_sum interval (ms):\n");

		for (i = 0; i < NR_CPUS; i++)
			seq_printf(m, "%15s%d ", "cpu", i);
		seq_printf(m, "%16s", "cpu\n");

		for_each_possible_cpu(i) {
			unsigned long long dif = (per_cpu_ptr(&sched_metrics_data, i))->rt_runtime_sum - last[i];
			seq_printf(m, "%16u ", (unsigned)(dif/1000000));
			total += dif;
		}
		seq_printf(m, "%16u\n", total/1000000);
		kfree(last);
		index = 0;
	}
	return 0;

}

static int sched_metrics_nr_running_total_show(struct seq_file *m, void *v)
{
	int i, k;
	unsigned long long  total[NR_RUNNING_ARRAY_LENGTH] = {0};
	struct sched_metrics_array_t *array;

	seq_printf(m, "%s" , "histogram nr_running total:\n");
	seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
			0, 1, 2, 3, 4, 5, 6, 7, 8, "others");

	for (i = 0; i < NR_CPUS; i++)
	{
		seq_printf(m, "%7s %d:", "cpu", i);
		array = per_cpu_ptr(&sched_metrics_data, i)->array;
		for (k = 0; k < NR_RUNNING_ARRAY_LENGTH; k++) {
			seq_printf(m, "%15llu ", array[k].rt_nr_running);
			total[k] += array[k].rt_nr_running;
		}
		seq_printf(m, "\n");
	}

	seq_printf(m, "%10s", "cpu:");
	for (k = 0; k < NR_RUNNING_ARRAY_LENGTH; k++)
		seq_printf(m, "%15llu ", total[k]);
	seq_printf(m, "\n");
	return 0;
}

static int sched_metrics_nr_running_show(struct seq_file *m, void *v)
{
	int i, k;

	static int index = 0;
	static unsigned long long (*last)[NR_RUNNING_ARRAY_LENGTH];

	if (index == 0) {
		last = kzalloc(sizeof(unsigned long long)*NR_RUNNING_ARRAY_LENGTH*(NR_CPUS+1),
				GFP_KERNEL);
		if (last == NULL) {
			seq_printf(m, "%s\n", "Memory kzalloc failed");
			return 0;
		}

		for_each_possible_cpu(i) {
			for (k = 0; k < NR_RUNNING_ARRAY_LENGTH; k++)
				last[i][k] = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).rt_nr_running;
		}
		index = 1;
	} else {
		seq_printf(m, "%s" , "histogram rt_nr_running interval:\n");
		seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
			0, 1, 2, 3, 4, 5, 6, 7, 8, "others");

		for_each_possible_cpu(i) {
			seq_printf(m, "%7s %d:", "cpu", i);
			for (k = 0; k < NR_RUNNING_ARRAY_LENGTH; k++) {
				unsigned long long dif = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).rt_nr_running - last[i][k];
				last[NR_CPUS][k] += dif;
				seq_printf(m, "%15u ", (unsigned)(dif));
			}
			seq_printf(m, "\n");
		}
		seq_printf(m, "%10s", "cpu:");
		for (k = 0; k < NR_RUNNING_ARRAY_LENGTH; k++)
			seq_printf(m, "%15u ", (unsigned)(last[NR_CPUS][k]));
		seq_printf(m, "\n");
		kfree(last);
		index = 0;
	}
	return 0;
}


static int sched_metrics_rundelay_total_show(struct seq_file *m, void *v)
{
	int i, k;
	unsigned long long  total[RUN_DELAY_ARRAY_LENGTH] = {0};
	struct sched_metrics_array_t *array;

	seq_printf(m, "%s" , "histogram rt_run_delay total (us):\n");
	seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
			200, 500, 1000, 1500, 2000, 3000, 4000, 6000, 8000, "others");

	for (i = 0; i < NR_CPUS; i++)
	{
		seq_printf(m, "%7s %d:", "cpu", i);
		array = per_cpu_ptr(&sched_metrics_data, i)->array;
		for (k = 0; k < RUN_DELAY_ARRAY_LENGTH ; k++) {
			seq_printf(m, "%15llu ", array[k].rt_run_delay);
			total[k] += array[k].rt_run_delay;
		}
		seq_printf(m, "\n");
	}

	seq_printf(m, "%10s", "cpu:");
	for (k = 0; k < RUN_DELAY_ARRAY_LENGTH ; k++)
		seq_printf(m, "%15llu ", total[k]);
	seq_printf(m, "\n");
	return 0;
}

static int sched_metrics_rundelay_show(struct seq_file *m, void *v)
{
	int i, k;

	static int index = 0;
	static unsigned long long (*last)[RUN_DELAY_ARRAY_LENGTH];

	if (index == 0) {
		last = kzalloc(sizeof(unsigned long long)*RUN_DELAY_ARRAY_LENGTH*(NR_CPUS+1),
				GFP_KERNEL);
		if (last == NULL) {
			seq_printf(m, "%s\n", "Memory kzalloc failed");
			return 0;
		}

		for_each_possible_cpu(i) {
			for (k = 0; k < RUN_DELAY_ARRAY_LENGTH; k++)
				last[i][k] = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).rt_run_delay;
		}
		index = 1;
	} else {
		seq_printf(m, "%s" , "histogram rt_run_delay interval (us):\n");
		seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
			200, 500, 1000, 1500, 2000, 3000, 4000, 6000, 8000, "others");

		for_each_possible_cpu(i) {
			seq_printf(m, "%7s %d:", "cpu", i);
			for (k = 0; k < RUN_DELAY_ARRAY_LENGTH; k++) {
				unsigned long long dif = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).rt_run_delay - last[i][k];
				last[NR_CPUS][k] += dif;
				seq_printf(m, "%15u ", (unsigned)(dif));
			}
			seq_printf(m, "\n");
		}
		seq_printf(m, "%10s", "cpu:");
		for (k = 0; k < RUN_DELAY_ARRAY_LENGTH; k++)
			seq_printf(m, "%15u ", (unsigned)(last[NR_CPUS][k]));
		seq_printf(m, "\n");
		kfree(last);
		index = 0;
	}
	return 0;
}


static int sched_metrics_irqtime_total_show(struct seq_file *m, void *v)
{
	int i, k;
	unsigned long long *total;
	struct sched_metrics_array_t *array;

	total = kzalloc(sizeof(unsigned long long)*IRQTIME_ARRAY_LENGTH, GFP_KERNEL);
	if (total == NULL) {
		seq_printf(m, "%s\n", "Memory kzalloc failed");
		return 0;
	}

	seq_printf(m, "%s" , "histogram irqtime total (us):\n");
	seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
		100, 200, 300, 500, 1000, 2000, 4000, 6000, 8000, "others");

	for (i = 0; i < NR_CPUS; i++)
	{
		seq_printf(m, "%7s %d:", "cpu", i);
		array = per_cpu_ptr(&sched_metrics_data, i)->array;
		for (k = 0; k <  IRQTIME_ARRAY_LENGTH; k++) {
			seq_printf(m, "%15llu ", array[k].irqtime);
			total[k] += array[k].irqtime;
		}
		seq_printf(m, "\n");
	}

	seq_printf(m, "%10s", "cpu:");
	for (k = 0; k < IRQTIME_ARRAY_LENGTH; k++)
		seq_printf(m, "%15llu ", total[k]);
	kfree(total);
	seq_printf(m, "\n");
	return 0;
}

static int sched_metrics_irqtime_show(struct seq_file *m, void *v)
{
	int i, k;

	static int index = 0;
	static unsigned long long (*last)[IRQTIME_ARRAY_LENGTH];

	if (index == 0) {
		last = kzalloc(sizeof(unsigned long long)*IRQTIME_ARRAY_LENGTH*(NR_CPUS+1), GFP_KERNEL);
		if (last == NULL) {
			seq_printf(m, "%s\n", "Memory kzalloc failed");
			return 0;
		}

		for_each_possible_cpu(i) {
			for (k = 0; k < IRQTIME_ARRAY_LENGTH; k++)
				last[i][k] = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).irqtime;
		}
		index = 1;
	} else {
		seq_printf(m, "%s" , "histogram irqtime interval (us):\n");
		seq_printf(m, "%25d %15d %15d %15d %15d %15d %15d %15d %15d %15s\n\n",
			100, 200, 300, 500, 1000, 2000, 4000, 6000, 8000, "others");

		for_each_possible_cpu(i) {
			seq_printf(m, "%7s %d:", "cpu", i);
			for (k = 0; k < IRQTIME_ARRAY_LENGTH; k++) {
				unsigned long long dif = (per_cpu_ptr(&sched_metrics_data, i)->array[k]).irqtime - last[i][k];
				last[NR_CPUS][k] += dif;
				seq_printf(m, "%15u ", (unsigned)(dif));
			}
			seq_printf(m, "\n");
		}
		seq_printf(m, "%10s", "cpu:");
		for (k = 0; k < IRQTIME_ARRAY_LENGTH; k++)
			seq_printf(m, "%15u ", (unsigned)(last[NR_CPUS][k]));
		seq_printf(m, "\n");
		kfree(last);
		index = 0;
	}
	return 0;
}

static int sched_metrics_rundelay_sum_total_show(struct seq_file *m, void *v)
{
	int i;
	unsigned long long total = 0;
	unsigned long long rt_run_delay_sum = 0;

	seq_printf(m, "%s" , "rt_run_delay_sum total (ms):\n");
	for (i = 0; i < NR_CPUS; i++)
		seq_printf(m, "%15s%d ", "cpu", i);
	seq_printf(m, "%16s", "cpu\n");

	for (i = 0; i < NR_CPUS; i++)
	{
		rt_run_delay_sum = per_cpu_ptr(&sched_metrics_data, i)->rt_run_delay_sum;
		total += rt_run_delay_sum;
		seq_printf(m, "%16llu ", rt_run_delay_sum/1000000);
	}

	seq_printf(m, "%15llu\n", total/1000000);
	return 0;
}

static int sched_metrics_rundelay_sum_show(struct seq_file *m, void *v)
{
	int i;

	static int index = 0;
	static unsigned long long *last;
	unsigned long long total = 0;

	if (index == 0) {
		last = kzalloc(sizeof(unsigned long long)*(NR_CPUS), GFP_KERNEL);
		if (last == NULL) {
			seq_printf(m, "%s\n", "Memory kzalloc failed");
			return 0;
		}

		for_each_possible_cpu(i) {
			last[i] = (per_cpu_ptr(&sched_metrics_data, i))->rt_run_delay_sum;
		}
		index = 1;
	} else {
		seq_printf(m, "%s" , "rt_run_delay_sum interval (ms):\n");

		for (i = 0; i < NR_CPUS; i++)
			seq_printf(m, "%15s%d ", "cpu", i);
		seq_printf(m, "%16s", "cpu\n");

		for_each_possible_cpu(i) {
			unsigned long long dif = (per_cpu_ptr(&sched_metrics_data, i))->rt_run_delay_sum - last[i];
			seq_printf(m, "%16u ", (unsigned)(dif/1000000));
			total += dif;
		}
		seq_printf(m, "%16u\n", total/1000000);
		kfree(last);
		index = 0;
	}
	return 0;

}

static int sched_metrics_all_irqtime_sum_total_show(struct seq_file *m, void *v)
{
	int i;
	unsigned long long total = 0;
	unsigned long long irqtime_sum = 0;

	seq_printf(m, "%s" , "all irqtime_sum total (ms):\n");
	for (i = 0; i < NR_CPUS; i++)
		seq_printf(m, "%15s%d ", "cpu", i);
	seq_printf(m, "%16s", "cpu\n");

	for (i = 0; i < NR_CPUS; i++)
	{
		irqtime_sum = (per_cpu_ptr(&cpu_irqtime, i))->total;
		total += irqtime_sum;
		seq_printf(m, "%16llu ", irqtime_sum/1000000);
	}

	seq_printf(m, "%16llu\n", total/1000000);
	seq_printf(m, "\n");
	return 0;
}

static int sched_metrics_all_irqtime_sum_show(struct seq_file *m, void *v)
{
	int i;

	static int index = 0;
	static unsigned long long *last;
	unsigned long long total = 0;

	if (index == 0) {
		last = kzalloc(sizeof(unsigned long long)*(NR_CPUS), GFP_KERNEL);
		if (last == NULL) {
			seq_printf(m, "%s\n", "Memory kzalloc failed");
			return 0;
		}

		for_each_possible_cpu(i) {
			last[i] = (per_cpu_ptr(&cpu_irqtime, i))->total;
		}
		index = 1;
	} else {
		seq_printf(m, "%s" , "all irqtime_sum interval (ms):\n");

		for (i = 0; i < NR_CPUS; i++)
			seq_printf(m, "%15s%d ", "cpu", i);
		seq_printf(m, "%16s", "cpu\n");

		for_each_possible_cpu(i) {
			unsigned long long dif = (per_cpu_ptr(&cpu_irqtime, i))->total - last[i];
			seq_printf(m, "%16u ", (unsigned)(dif/1000000));
			total += dif;
		}
		seq_printf(m, "%16u\n", total/1000000);
		kfree(last);
		index = 0;
	}
#if 0
//chech the uploaded data
{

	sched_metrics_info_upload();
	seq_printf(m, "\nrt_runtime\n");
	for (i = 0; i < RECORD_NUM; i++)
	{
		seq_printf(m, "%16u ", sm_delta_info.rt_runtime[i]);
	}
	seq_printf(m, "\nrt_nr_running\n");
	for (i = 0; i < RECORD_NUM; i++)
	{
		seq_printf(m, "%16u ", sm_delta_info.rt_nr_running[i]);
	}
	seq_printf(m, "\nrt_run_delay\n");
	for (i = 0; i < RECORD_NUM; i++)
	{
		seq_printf(m, "%16u ", sm_delta_info.rt_run_delay[i]);
	}
	seq_printf(m, "\nirqtime\n");
	for (i = 0; i < RECORD_NUM; i++)
	{
		seq_printf(m, "%16u ", sm_delta_info.irqtime[i]);
	}
	seq_printf(m, "\nrt_runtime sum\n");
	for (i = 0; i < NR_CPUS+1; i++)
	{
		seq_printf(m, "%16u ", sm_delta_info.rt_runtime_sum[i]);
	}
	seq_printf(m, "\nrt_run_delay sum\n");
	for (i = 0; i < NR_CPUS+1; i++)
	{
		seq_printf(m, "%16u ", sm_delta_info.rt_run_delay_sum[i]);
	}seq_printf(m, "\nall_irqtime sum\n");
	for (i = 0; i < NR_CPUS+1; i++)
	{
		seq_printf(m, "%16u ", sm_delta_info.all_irqtime_sum[i]);
	}
	seq_printf(m, "\n\n");
}
#endif
	return 0;
}

static int __init proc_sched_metrics_init(void)
{
	struct proc_dir_entry *p = NULL;

	p = proc_mkdir("sched_metrics", NULL);
	if (p) {
		proc_create_single("sched_metrics_runtime_total", 0, p, sched_metrics_runtime_total_show);
		proc_create_single("sched_metrics_runtime", 0, p, sched_metrics_runtime_show);

		proc_create_single("sched_metrics_runtime_sum_total", 0, p, sched_metrics_runtime_sum_total_show);
		proc_create_single("sched_metrics_runtime_sum", 0, p, sched_metrics_runtime_sum_show);

		proc_create_single("sched_metrics_nr_running_total", 0, p, sched_metrics_nr_running_total_show);
		proc_create_single("sched_metrics_nr_running", 0, p, sched_metrics_nr_running_show);

		proc_create_single("sched_metrics_rundelay_total", 0, p, sched_metrics_rundelay_total_show);
		proc_create_single("sched_metrics_rundelay", 0, p, sched_metrics_rundelay_show);

		proc_create_single("sched_metrics_irqtime_total", 0, p, sched_metrics_irqtime_total_show);
		proc_create_single("sched_metrics_irqtime", 0, p, sched_metrics_irqtime_show);

		proc_create_single("sched_metrics_rundelay_sum_total", 0, p, sched_metrics_rundelay_sum_total_show);
		proc_create_single("sched_metrics_rundelay_sum", 0, p, sched_metrics_rundelay_sum_show);

		proc_create_single("sched_metrics_all_irqtime_sum_total", 0, p, sched_metrics_all_irqtime_sum_total_show);
		proc_create_single("sched_metrics_all_irqtime_sum", 0, p, sched_metrics_all_irqtime_sum_show);

	} else
		goto err;

	printk("proc_sched_metrics_init Success!\n");

	return 0;
err:
	printk("Error in proc_sched_metrics_init!\n");
	return ENOMEM;
}
fs_initcall(proc_sched_metrics_init);
