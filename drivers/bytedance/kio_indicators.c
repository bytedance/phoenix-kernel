// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/device.h>
#include <linux/timer.h>
#include <linux/err.h>
#include <linux/kobject.h>
#include <soc/qcom/socinfo.h>
#include <soc/qcom/boot_stats.h>
#include <asm-generic/bug.h>
#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/genhd.h>
#include <trace/events/kmem.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/types.h>
#include <linux/vmstat.h>
#include <linux/mm.h>
#include <linux/swap.h>
#ifdef CONFIG_CMA
#include <linux/cma.h>
#endif
#include <linux/dma-buf.h>
#include <../../drivers/gpu/msm/kgsl.h>
#include <linux/ion_kernel.h>
#include <linux/vmalloc.h>
#include <linux/sched/clock.h>
#include "kio_indicators.h"

struct kioind kioind;
int kioind_on = 1;
extern int kio_diskstats(void);
extern int kio_uid_io(void);
extern void kio_uid_io_init(void);

unsigned int b_q2c[KIOIND_SUPER][NR_STAT_GROUPS][B_SZ];

/* used for match {devname, major, minor, devt} */
struct kioind_dev kioind_dev[KIOIND_DEV_N] = {
	{"sda", 0, 0, 0, NULL},
	{"sde", 0, 0, 0, NULL},
	{"sdf", 0, 0, 0, NULL},
	{"sda7", 0, 0, 0, NULL}, //super
	{"sda16", 0, 0, 0, NULL}, //userdata
	{"zram0", 0, 0, 0, NULL},
};

static ssize_t show_diskstats(struct device *dev, struct device_attribute *attr, char *buf)
{
	ssize_t count = 0;
	int sz = sizeof(struct kioind);
	struct diskstats *p;
	int i;

	/* size */
	count = sprintf(&buf[count], "sizeof(struct kioind)=%d(Bytes), sizeof(u64)=%d, sizeof(unsigned long)=%d, sizeof(unsigned int)=%d, sizeof(unsigned short)=%d, sizeof(uid_t)=%d, sizeof(b_q2c)=%d\n\n", sz, sizeof(u64), sizeof(unsigned long), sizeof(unsigned int), sizeof(unsigned short), sizeof(uid_t), sizeof(b_q2c));

	/* match devname and major&minor number */
	count += sprintf(&buf[count], "dev(major, minor): ");
	for (i=0; i<KIOIND_DEV_N; i++) {
		count += sprintf(&buf[count], "%s(%d,%d,%x)%c", kioind_dev[i].devname, kioind_dev[i].major, kioind_dev[i].minor, kioind_dev[i].part, (KIOIND_DEV_N-1==i) ? ' ' : '|');
	}

	/* /proc/diskstats */
	kio_diskstats();
	count += sprintf(&buf[count], "\n\n/proc/diskstats: rd_ios       rd_merges    rd_sectors   rd_ticks     wr_ios       wr_merges    wr_sectors   wr_ticks     in_flight    io_ticks     time_in_queue\n");
	i = 0;
	while (i < KIOIND_DEV_N) {
		p = &kioind.disk[i];
		count += sprintf(&buf[count], "%15s: %-13u%-13u%-13u%-13u%-13u%-13u%-13u%-13u%-13u%-13u%-13u\n", kioind_dev[i].devname, p->rd_ios, p->rd_merges, p->rd_sectors, p->rd_ticks, p->wr_ios, p->wr_merges, p->wr_sectors, p->wr_ticks,p->in_flight, p->io_ticks, p->time_in_queue);
		i++;
	}

	return count;
}

static ssize_t show_uid_io(struct device *dev, struct device_attribute *attr, char *buf)
{
	ssize_t count = 0;
	struct uid_io *u;
	int i = 0;

	/* /proc/uid_io/stats */
	kio_uid_io();
	count += sprintf(&buf[count], "\n/proc/uid_io/stats: uid     delta           delta_frb       delta_fwb       delta_brb       delta_bwb       frb             fwb             brb             bwb\n");
	for (i=0; i<TOP_UID_IO; i++) {
		u = &kioind.top[i];
		count += sprintf(&buf[count], "%16s%2d: %-8d%-16llu%-16llu%-16llu%-16llu%-16llu%-16llu%-16llu%-16llu%-16llu\n", "Top", i+1, u->uid, u->delta, u->delta_frb, u->delta_fwb, u->delta_brb, u->delta_bwb, u->frb, u->fwb, u->brb, u->bwb);
	}

	return count;
}

static ssize_t show_bio_time(struct device *dev, struct device_attribute *attr, char *buf)
{
	ssize_t count = 0;
	struct bio_time *r, *w, *d;
	int i = 0;

	/* bio Q2C: */
	gather_bio_cnt();
	count += sprintf(&buf[count], "\nbio Q2C: [0,1)ms------------------- [1,16)ms------------------ [16,67)ms----------------- [67,134)ms---------------- [134,268)ms--------------- [268,536)ms--------------- [>=536ms)-----------------\n");
	count += sprintf(&buf[count], "         READ    |WRITE   |DISCARD  READ    |WRITE   |DISCARD  READ    |WRITE   |DISCARD  READ    |WRITE   |DISCARD  READ    |WRITE   |DISCARD  READ    |WRITE   |DISCARD  READ    |WRITE   |DISCARD  \n");
	i = 0;
	while (i <= KIOIND_SDF) {
		r = &kioind.disk[i].q2c[STAT_READ];
		w = &kioind.disk[i].q2c[STAT_WRITE];
		d = &kioind.disk[i].q2c[STAT_DISCARD];

		count += sprintf(&buf[count], "%7s: %-8u|%-8u|%-8u %-8u|%-8u|%-8u %-8u|%-8u|%-8u %-8u|%-8u|%-8u %-8u|%-8u|%-8u %-8u|%-8u|%-8u %-8u|%-8u|%-8u\n", kioind_dev[i].devname, r->cnt_1ms, w->cnt_1ms, d->cnt_1ms, r->cnt_16ms, w->cnt_16ms, d->cnt_16ms, r->cnt_67ms, w->cnt_67ms, d->cnt_67ms, r->cnt_134ms, w->cnt_134ms, d->cnt_134ms, r->cnt_268ms, w->cnt_268ms, d->cnt_268ms, r->cnt_536ms, w->cnt_536ms, d->cnt_536ms, r->cnt_other, w->cnt_other, d->cnt_other);

		i++;
	}

	return count;
}

static DEVICE_ATTR(show1_diskstats, S_IRUGO | S_IWUSR, show_diskstats, NULL);
static DEVICE_ATTR(show2_uid_io, S_IRUGO | S_IWUSR, show_uid_io, NULL);
static DEVICE_ATTR(show3_bio_time, S_IRUGO | S_IWUSR, show_bio_time, NULL);

static struct attribute *io_attributes[] = {
        &dev_attr_show1_diskstats.attr,
        &dev_attr_show2_uid_io.attr,
        &dev_attr_show3_bio_time.attr,
        NULL,
};

static struct attribute_group attr_group = {
	.attrs = io_attributes,
};

struct kioind *get_all_kioind(void)
{
	if (!kioind_on)
		return NULL;

	kio_diskstats();
	kio_uid_io();
	gather_bio_cnt();

	return &kioind;
}
EXPORT_SYMBOL(get_all_kioind);

static int __init kioind_init(void)
{
	struct kobject *kobj = NULL;

	kio_uid_io_init();

	kobj = kobject_create_and_add("kioind", NULL);
	if (!kobj) {
		printk(KERN_CRIT "%s(%d), kobject_create_and_add() failed.\n", __func__, __LINE__);
		return -1;
	}

	if (sysfs_create_group(kobj, &attr_group)) {
		printk(KERN_CRIT "%s(%d), sysfs_create_group() failed.\n", __func__, __LINE__);
		return -1;
	}

	return 0;
}

late_initcall_sync(kioind_init);
MODULE_AUTHOR("bsp-kernel");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Statistics of kernel io performance indicators");

