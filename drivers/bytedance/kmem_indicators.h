// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __KMEMIND_H_
#define __KMEMIND_H_

#include <linux/types.h>
#include <linux/sched.h>

extern struct kmemind  kmemind;
extern int kmemind_on;

struct kswapd_sched {
	unsigned long		sum_exec_runtime;
	unsigned long		nr_wakeups;
	unsigned long		exec_max;
	unsigned long		nr_switches;
};

struct kcompactd_sched {
	unsigned long		sum_exec_runtime;
	unsigned long		nr_wakeups;
	unsigned long		exec_max;
	unsigned long		nr_switches;
};

struct meminfo {
	unsigned int		total;
	unsigned int		free;
	unsigned int		buffers;
	unsigned int		SwapCached;
	unsigned int		active_anon;
	unsigned int		inactive_anon;
	unsigned int		active_file;
	unsigned int		inactive_file;
	unsigned int		unevictable;
	unsigned int		mlocked;
	unsigned int		dirty;
	unsigned int		writeback;
	unsigned int		AnonPages;
	unsigned int		mapped;
	unsigned int		shmem;
	unsigned int		SReclaimable;
	unsigned int		SUnreclaim;
	unsigned int		KernelStack;
	unsigned int		PageTables;
	unsigned int		VmallocUsed;
	unsigned int		Percpu;
	unsigned int		CmaTotal;
	unsigned int		CmaFree;
	unsigned int		ZRAM_phy_used;
	unsigned int		ION_system;
	unsigned int		ION_cached;
	unsigned int		DMABUF;
	unsigned int		GFX;
	unsigned int		GFX_cached;
	unsigned int		LostMem;
};

struct vmstat {
	unsigned long		nr_isolated_anon;
	unsigned long		nr_isolated_file;

	unsigned long		workingset_refault;
	unsigned long		workingset_activate;
	unsigned long		workingset_restore;
	unsigned long		workingset_nodereclaim;

	unsigned long		pgpgin;
	unsigned long		pgpgout;
	unsigned long		pgpgoutclean;
	unsigned long		pswpin;
	unsigned long		pswpout;

	unsigned long		pgalloc_normal;
	unsigned long		pgalloc_movable;
	unsigned long		allocstall_normal;
	unsigned long		allocstall_movable;
	unsigned long		pgskip_normal;
	unsigned long		pgskip_movable;
	unsigned long		pgfree;
	unsigned long		pgactivate;
	unsigned long		pgdeactivate;
	unsigned long		pglazyfree;
	unsigned long		pgfault;
	unsigned long		pgmajfault;

	unsigned long		pglazyfreed;
	unsigned long		pgrefill;
	unsigned long		pgscan_kswapd;
	unsigned long		pgsteal_kswapd;
	unsigned long		pgscan_direct;
	unsigned long		pgsteal_direct;
	unsigned long		pgscan_direct_throttle;
	unsigned long		slabs_scanned;
	unsigned long		pginodesteal;
	unsigned long		kswapd_inodesteal;
	unsigned long		kswapd_low_wmark_hit_quickly;
	unsigned long		kswapd_high_wmark_hit_quickly;
	unsigned long		pageoutrun;
	unsigned long		pgrotated;
	unsigned long		drop_pagecache;
	unsigned long		drop_slab;
	unsigned long		oom_kill;

	unsigned long		pgmigrate_success;
	unsigned long		pgmigrate_fail;
	unsigned long		compact_migrate_scanned;
	unsigned long		compact_free_scanned;
	unsigned long		compact_isolated;
	unsigned long		compact_stall;
	unsigned long		compact_fail;
	unsigned long		compact_success;
	unsigned long		compact_daemon_wake;
	unsigned long		compact_daemon_migrate_scanned;
	unsigned long		compact_daemon_free_scanned;
	unsigned long		unevictable_pgs_culled;
	unsigned long		unevictable_pgs_scanned;
	unsigned long		unevictable_pgs_rescued;
	unsigned long		unevictable_pgs_mlocked;
	unsigned long		unevictable_pgs_munlocked;
	unsigned long		unevictable_pgs_cleared;
	unsigned long		unevictable_pgs_stranded;

	unsigned long		swap_ra;
	unsigned long		swap_ra_hit;
	unsigned long		speculative_pgfault_anon;
	unsigned long		speculative_pgfault_file;
	unsigned long		storage_swap_out;
#ifdef CONFIG_GRAPHIC_SWAP
	unsigned long		graphic_swap_out;
#endif
};

struct pgalloc_fail {
	unsigned int		cnt; /* count of 'page allocation failure' */
	unsigned int		order_bitmap; /* bitmap of failure order */
	unsigned int		last_fail_gpf; /* gpf flags of the last alloc failure. */
	char			last_fail_comm[TASK_COMM_LEN]; /* task name of the last alloc failure. */
};

struct statinfo {
	unsigned short		cnt_64ns;	/* [0, 64ns), minimum precision is 52ns. */
	unsigned short		cnt_512ns;	/* [64ns, 512ns) */
	unsigned short		cnt_1us;	/* [512ns, 1024ns) */
	unsigned short		cnt_524us;	/* [1024ns, 524288ns) */
	unsigned short		cnt_1ms;	/* [524288ns, 1048576ns) */
	unsigned short		cnt_8ms;	/* [1048576ns, 8388608ns) */
	unsigned short		cnt_16ms;	/* [8388608ns, 16777216ns) */
	unsigned short		cnt_33ms;	/* [16777216ns, 33554432ns) */
	unsigned short		cnt_67ms;	/* [33554432ns, 67108864ns) */
	unsigned short		cnt_134ms;	/* [67108864ns, 134217728ns) */
	unsigned short		cnt_other;	/* [>=134217728ns) */
};

enum {
	KMEMIND_ASYNC_RECLAIM,
	KMEMIND_ASYNC_COMPACT,
	KMEMIND_DIRECT_RECLAIM,
	KMEMIND_DIRECT_COMPACT,
	KMEMIND_PG_LOCK,
	KMEMIND_ENUM,
};

struct async_reclaim {
	struct statinfo	si;
};

struct async_compact {
	struct statinfo	si;
};

struct direct_reclaim {
	struct statinfo	si;
};

struct direct_compact {
	struct statinfo	si;
};

struct PG_locked {
	struct statinfo	si;
};

struct psi {
	unsigned short	csavg10;	/* cpu some avg10 */
	u64		cstotal;	/* cpu some total, unit is ms. */

	unsigned short	msavg10;	/* memory some avg10 */
	u64		mstotal;	/* memory some total, unit is ms. */
	unsigned short	mfavg10;	/* memory full avg10 */
	u64		mftotal;	/* memory full total, unit is ms. */

	unsigned short	iosavg10;	/* io some avg10 */
	u64		iostotal;	/* io some total, unit is ms. */
	unsigned short	iofavg10;	/* io full avg10 */
	u64		ioftotal;	/* io full total, unit is ms. */
} ;

/* kernel memory performance indicators, which shown in Slardar. */
struct kmemind {
	u64			timestamp;
	struct psi              psi;		/* cpu memory IO psi some & full total. */

	struct async_reclaim	areclaim;	/* time consuming of kswapd. */
	struct async_compact	acompact;	/* time consuming of kcompactd. */
	struct direct_reclaim	dreclaim;	/* time consuming of direct reclaim. */
	struct direct_compact	dcompact;	/* time consuming of direct compact*/
	struct PG_locked	pglock;		/* time consuming of waiting on PG_lock. */

	struct pgalloc_fail	pgallocfail;

	struct vmstat		vmstat;       /* /proc/vmstat */
	struct meminfo		meminfo;      /* /proc/meminfo */

	/* ToDo: */
	//struct kswapd_sched	kswapd;       /* /proc/<pidof kswapd>/sched */
	//struct kcompactd_sched	kcompactd;    /* /proc/<pidof kcompactd>/sched */
	/* struct extfrag	extfrag; */
	/* struct pmu_perf	perfevent; */
};

/* 1. C_SZ=40, means: bit0 ~ bit39, bitN: N power of 2, unit is ns;
 * 2. For example: bit0 is 1ns; bit1 is 2ns; bit2 is 4ns; bit3 is 8ns;
 *    bit6  is 64ns;
 *    bit9  is 512ns;
 *    bit10 is 1024ns, ≈ 1us;
 *    bit19 is 524288ns, ≈ 524us;
 *    bit20 is 1048576ns, ≈ 1ms;
 *    bit23 is 8388608ns, ≈ 8ms;
 *    bit24 is 16777216ns, ≈ 16ms;
 *    bit25 is 33554432ns, ≈ 33ms;
 *    bit26 is 67108864ns, ≈ 67ms;
 *    bit27 is 134217728ns, ≈ 134ms;
 *    ...
 *    bit39 is 549755813888ns, ≈ 549s;
 * 3. 40 bits can cover 1099511627776ns, ≈ 1099s; enough to hold the time difference of (t2-t1);
*/
#define C_SZ	40

/* count array: store corresponding event;
 * This code is ugly, and the more brief method is c_arr[][].
 * But the c_arrN[] can improve productiveness about 1ns.
*/
extern unsigned short c_arr0[C_SZ], c_arr1[C_SZ], c_arr2[C_SZ], c_arr3[C_SZ], c_arr4[C_SZ];

static inline void classify_type(int type, u64 delta)
{
	unsigned int msb;

	/* If delta is 0, the result of __builtin_clzll is undefined */
	if (likely(delta)) {
		msb = 63 - __builtin_clzll(delta);
	} else {
		return;
	}

	if (unlikely(msb >= C_SZ))
		return;

	switch (type) {
	case KMEMIND_ASYNC_RECLAIM:
		++c_arr0[msb];
		break;
	case KMEMIND_ASYNC_COMPACT:
		++c_arr1[msb];
		break;
	case KMEMIND_DIRECT_RECLAIM:
		++c_arr2[msb];
		break;
	case KMEMIND_DIRECT_COMPACT:
		++c_arr3[msb];
		break;
	case KMEMIND_PG_LOCK:
		++c_arr4[msb];
		break;
	default:
		break;
	}
}

static inline void gather_cnt(void)
{
	struct statinfo *p;
	int i;

	{
		p = &kmemind.areclaim.si;
		for (i = 0; i <= 5; i++)
			p->cnt_64ns += c_arr0[i];
		for (i = 6; i <= 8; i++)
			p->cnt_512ns += c_arr0[i];
		p->cnt_1us += c_arr0[9];
		for (i = 10; i <= 18; i++)
			p->cnt_524us += c_arr0[i];
		p->cnt_1ms += c_arr0[19];
		for (i = 20; i <= 22; i++)
			p->cnt_8ms += c_arr0[i];
		p->cnt_16ms  += c_arr0[23];
		p->cnt_33ms  += c_arr0[24];
		p->cnt_67ms  += c_arr0[25];
		p->cnt_134ms += c_arr0[26];
		for (i = 27; i < C_SZ; i++)
			p->cnt_other += c_arr0[i];
	}

	{
		p = &kmemind.acompact.si;
		for (i = 0; i <= 5; i++)
			p->cnt_64ns += c_arr1[i];
		for (i = 6; i <= 8; i++)
			p->cnt_512ns += c_arr1[i];
		p->cnt_1us += c_arr1[9];
		for (i = 10; i <= 18; i++)
			p->cnt_524us += c_arr1[i];
		p->cnt_1ms += c_arr1[19];
		for (i = 20; i <= 22; i++)
			p->cnt_8ms += c_arr1[i];
		p->cnt_16ms  += c_arr1[23];
		p->cnt_33ms  += c_arr1[24];
		p->cnt_67ms  += c_arr1[25];
		p->cnt_134ms += c_arr1[26];
		for (i = 27; i < C_SZ; i++)
			p->cnt_other += c_arr1[i];
	}

	{
		p = &kmemind.dreclaim.si;
		for (i = 0; i <= 5; i++)
			p->cnt_64ns += c_arr2[i];
		for (i = 6; i <= 8; i++)
			p->cnt_512ns += c_arr2[i];
		p->cnt_1us += c_arr2[9];
		for (i = 10; i <= 18; i++)
			p->cnt_524us += c_arr2[i];
		p->cnt_1ms += c_arr2[19];
		for (i = 20; i <= 22; i++)
			p->cnt_8ms += c_arr2[i];
		p->cnt_16ms  += c_arr2[23];
		p->cnt_33ms  += c_arr2[24];
		p->cnt_67ms  += c_arr2[25];
		p->cnt_134ms += c_arr2[26];
		for (i = 27; i < C_SZ; i++)
			p->cnt_other += c_arr2[i];
	}

	{
		p = &kmemind.dcompact.si;
		for (i = 0; i <= 5; i++)
			p->cnt_64ns += c_arr3[i];
		for (i = 6; i <= 8; i++)
			p->cnt_512ns += c_arr3[i];
		p->cnt_1us += c_arr3[9];
		for (i = 10; i <= 18; i++)
			p->cnt_524us += c_arr3[i];
		p->cnt_1ms += c_arr3[19];
		for (i = 20; i <= 22; i++)
			p->cnt_8ms += c_arr3[i];
		p->cnt_16ms  += c_arr3[23];
		p->cnt_33ms  += c_arr3[24];
		p->cnt_67ms  += c_arr3[25];
		p->cnt_134ms += c_arr3[26];
		for (i = 27; i < C_SZ; i++)
			p->cnt_other += c_arr3[i];
	}

	{
		p = &kmemind.pglock.si;
		for (i = 0; i <= 5; i++)
			p->cnt_64ns += c_arr4[i];
		for (i = 6; i <= 8; i++)
			p->cnt_512ns += c_arr4[i];
		p->cnt_1us += c_arr4[9];
		for (i = 10; i <= 18; i++)
			p->cnt_524us += c_arr4[i];
		p->cnt_1ms += c_arr4[19];
		for (i = 20; i <= 22; i++)
			p->cnt_8ms += c_arr4[i];
		p->cnt_16ms  += c_arr4[23];
		p->cnt_33ms  += c_arr4[24];
		p->cnt_67ms  += c_arr4[25];
		p->cnt_134ms += c_arr4[26];
		for (i = 27; i < C_SZ; i++)
			p->cnt_other += c_arr4[i];
	}

	memset(c_arr0, 0, sizeof(c_arr0));
	memset(c_arr1, 0, sizeof(c_arr1));
	memset(c_arr2, 0, sizeof(c_arr2));
	memset(c_arr3, 0, sizeof(c_arr3));
	memset(c_arr4, 0, sizeof(c_arr4));
}

struct kmemind *get_all_kmemind(void);

#endif
