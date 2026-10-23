// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __KIOIND_H_
#define __KIOIND_H_

#include <linux/types.h>
#include <linux/sched.h>
#include <linux/blk_types.h>

#define TOP_UID_IO (10)

extern struct kioind  kioind;
extern int kioind_on;

struct kioind_dev {
	char	devname[BDEVNAME_SIZE];
	int	major;
	int	minor;
	dev_t	devt;
	struct hd_struct *part;
};

enum kioind_dev_part {
	KIOIND_SDA,
	KIOIND_SDE,
	KIOIND_SDF,
	KIOIND_SUPER,//sda7
	KIOIND_DATA,//sda16
	KIOIND_ZRAM0,
	KIOIND_DEV_N,
};

extern struct kioind_dev kioind_dev[KIOIND_DEV_N];

struct bio_time {
	unsigned int		cnt_1ms;	/* [0, 1048576ns), 2^20 */
	unsigned int		cnt_16ms;	/* [1048576ns, 16777216ns), 2^24 */
	unsigned int		cnt_67ms;	/* [16777216ns, 67108864ns), 2^26 */
	unsigned int		cnt_134ms;	/* [67108864ns, 134217728ns), 2^27 */
	unsigned int		cnt_268ms;	/* [134217728ns, 268435456ns), 2^28 */
	unsigned int		cnt_536ms;	/* [268435456ns, 536870912ns), 2^29 */
	unsigned int		cnt_other;	/* [>=536870912ns) */
};

struct diskstats {
	unsigned long		rd_ios;
	unsigned long		rd_merges;
	unsigned long		rd_sectors;
	unsigned long		rd_ticks;

	unsigned long		wr_ios;
	unsigned long		wr_merges;
	unsigned long		wr_sectors;
	unsigned long		wr_ticks;

	unsigned long		in_flight;
	unsigned long		io_ticks;
	unsigned long		time_in_queue;

	/* q2c[0]:READ; q2c[1]:WRITE; q2c[2]:DISCARD;*/
	struct bio_time		q2c[NR_STAT_GROUPS];
};

struct uid_io {
	uid_t 			uid;
	unsigned long		frb;
	unsigned long		fwb;
	unsigned long		brb;
	unsigned long		bwb;

	unsigned long		delta_frb; //diff of foreground read bytes
	unsigned long		delta_fwb; //diff of foreground write bytes
	unsigned long		delta_brb; //diff of background read bytes
	unsigned long		delta_bwb; //diff of background write bytes
	unsigned long		delta; //diff of total

	struct hlist_node 	hash;
};

/* kernel io performance indicators, which shown in Slardar. */
struct kioind {
	u64			timestamp;

	/* disk[0]:sda; disk[1]:sdb; disk[2]->sdc; disk[3]->sdd; disk[4]:sde;
	 * disk[5]:sdf; disk[6]->super(sda7); disk[7]->data(sda16); disk[8]:zram0; */
	struct diskstats	disk[KIOIND_DEV_N];

	/* TopN uid io, sort by descending order */
	struct uid_io		top[TOP_UID_IO];
};

/* 1. C_SZ=40, means: bit0 ~ bit39, bitN: N power of 2, unit is ns;
 * 2. For example: bit0 is 1ns; bit1 is 2ns; bit2 is 4ns; bit3 is 8ns;
 *    bit20 is 1048576ns, ≈ 1ms;
 *    bit24 is 16777216ns, ≈ 16ms;
 *    bit26 is 67108864ns, ≈ 67ms;
 *    bit27 is 134217728ns, ≈ 134ms;
 *    bit28 is 268435456ns, ≈ 268ms;
 *    bit29 is 536870912ns, ≈ 536ms;
 *    ...
 *    bit39 is 549755813888ns, ≈ 549s;
 * 3. 40 bits can cover 1099511627776ns, ≈ 1099s; enough to hold the time difference of (t2-t1);
*/
#define B_SZ	40

/* count array: store corresponding event; */
extern unsigned int b_q2c[KIOIND_SUPER][NR_STAT_GROUPS][B_SZ];

static inline void classify_part(enum kioind_dev_part part, int rwd, u64 q2c)
{
	unsigned int msb;

	/* If delta is 0, the result of __builtin_clzll is undefined */
	if (likely(q2c)) {
		msb = 63 - __builtin_clzll(q2c);
	} else {
		return;
	}

	if (unlikely(msb >= B_SZ) || unlikely(rwd > STAT_DISCARD))
		return;

	++b_q2c[part][rwd][msb];
}

static inline void gather_bio_cnt(void)
{
	struct bio_time *p;
	int part, op, i;

	/* stats of every partition q2c[read/write/discard]: */
	for (part=0; part<=KIOIND_SDF; part++) {
		for (op=0; op<NR_STAT_GROUPS; op++) {
			p = &kioind.disk[part].q2c[op];

			for (i = 0; i <= 19; i++)
				p->cnt_1ms += b_q2c[part][op][i];

			for (i = 20; i <= 23; i++)
				p->cnt_16ms += b_q2c[part][op][i];

			for (i = 24; i <= 25; i++)
				p->cnt_67ms += b_q2c[part][op][i];

			p->cnt_134ms  += b_q2c[part][op][27];
			p->cnt_268ms  += b_q2c[part][op][28];
			p->cnt_536ms  += b_q2c[part][op][29];

			for (i = 29; i < B_SZ; i++)
				p->cnt_other += b_q2c[part][op][i];
		}
	}

	memset(b_q2c, 0, sizeof(b_q2c));
}

/* filter the partitions for diskstats */
static inline int is_diskstats_part(dev_t devt, enum kioind_dev_part *part)
{
	if (!(kioind_dev[KIOIND_SDA].devt ^ devt))
		*part = KIOIND_SDA;
	else if (!(kioind_dev[KIOIND_SDE].devt ^ devt))
		*part = KIOIND_SDE;
	else if (!(kioind_dev[KIOIND_SDF].devt ^ devt))
		*part = KIOIND_SDF;
	else if (!(kioind_dev[KIOIND_SUPER].devt ^ devt))
		*part = KIOIND_SUPER;
	else if (!(kioind_dev[KIOIND_DATA].devt ^ devt))
		*part = KIOIND_DATA;
	else if (!(kioind_dev[KIOIND_ZRAM0].devt ^ devt))
		*part = KIOIND_ZRAM0;
	else
		return 0;

	return 1;
}

/* filter the partitions for bio Q2C */
static inline enum kioind_dev_part bio_time_part(dev_t devt)
{
	enum kioind_dev_part part;

	if (!(kioind_dev[KIOIND_SDA].devt ^ devt))
		part = KIOIND_SDA;
	else if (!(kioind_dev[KIOIND_SDE].devt ^ devt))
		part = KIOIND_SDE;
	else if (!(kioind_dev[KIOIND_SDF].devt ^ devt))
		part = KIOIND_SDF;
	else
		return KIOIND_DEV_N;

	return part;
}

struct kioind *get_all_kioind(void);

#endif
