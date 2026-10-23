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
#include "kmem_indicators.h"

struct kmemind	kmemind;
int kmemind_on = 1;
unsigned short c_arr0[C_SZ], c_arr1[C_SZ], c_arr2[C_SZ], c_arr3[C_SZ], c_arr4[C_SZ];

extern int kmemind_psi(void);
extern unsigned long zram_meminfo(void);
extern void ion_meminfo(struct ion_meminfo_data *d);

static void get_kmemind_meminfo(void)
{
	struct sysinfo i;
	struct ion_meminfo_data d = {0};
	unsigned long dma_buf_size = 0;
	unsigned long gfx_page_alloc = 0;
	unsigned long gfx_cached = 0;
	unsigned long used_mem;

	si_meminfo(&i);
	si_swapinfo(&i);

	kmemind.meminfo.total		= i.totalram << (PAGE_SHIFT - 10);
	kmemind.meminfo.free		= i.freeram << (PAGE_SHIFT - 10);
	kmemind.meminfo.buffers		= i.bufferram << (PAGE_SHIFT - 10);
	kmemind.meminfo.SwapCached	= total_swapcache_pages() << (PAGE_SHIFT - 10);
	kmemind.meminfo.active_anon	= global_node_page_state(LRU_ACTIVE_ANON + NR_LRU_BASE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.inactive_anon	= global_node_page_state(LRU_INACTIVE_ANON + NR_LRU_BASE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.active_file	= global_node_page_state(LRU_ACTIVE_FILE + NR_LRU_BASE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.inactive_file	= global_node_page_state(LRU_INACTIVE_FILE + NR_LRU_BASE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.unevictable	= global_node_page_state(LRU_UNEVICTABLE + NR_LRU_BASE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.mlocked		= global_zone_page_state(NR_MLOCK) << (PAGE_SHIFT - 10);
	kmemind.meminfo.dirty		= global_node_page_state(NR_FILE_DIRTY) << (PAGE_SHIFT - 10);
	kmemind.meminfo.writeback	= global_node_page_state(NR_WRITEBACK) << (PAGE_SHIFT - 10);
	kmemind.meminfo.AnonPages	= global_node_page_state(NR_ANON_MAPPED) << (PAGE_SHIFT - 10);
	kmemind.meminfo.mapped		= global_node_page_state(NR_FILE_MAPPED) << (PAGE_SHIFT - 10);
	kmemind.meminfo.shmem		= i.sharedram << (PAGE_SHIFT - 10);
	kmemind.meminfo.SReclaimable	= global_node_page_state(NR_SLAB_RECLAIMABLE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.SUnreclaim	= global_node_page_state(NR_SLAB_UNRECLAIMABLE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.KernelStack	= global_zone_page_state(NR_KERNEL_STACK_KB);
	kmemind.meminfo.PageTables	= global_zone_page_state(NR_PAGETABLE) << (PAGE_SHIFT - 10);
	kmemind.meminfo.VmallocUsed	= vmalloc_nr_pages() << (PAGE_SHIFT - 10);
	kmemind.meminfo.Percpu		= pcpu_nr_pages() << (PAGE_SHIFT - 10);
#ifdef CONFIG_CMA
	kmemind.meminfo.CmaTotal	= totalcma_pages << (PAGE_SHIFT - 10);
	kmemind.meminfo.CmaFree		= global_zone_page_state(NR_FREE_CMA_PAGES) << (PAGE_SHIFT - 10);
#endif
	kmemind.meminfo.ZRAM_phy_used	= zram_meminfo() << (PAGE_SHIFT - 10);

	ion_meminfo(&d);
	kmemind.meminfo.ION_system	= (unsigned long)(d.system_alloc>>PAGE_SHIFT) << (PAGE_SHIFT - 10);
	kmemind.meminfo.ION_cached	= (unsigned long)(d.cached>>PAGE_SHIFT) << (PAGE_SHIFT - 10);

	dma_buf_size = dma_buf_total_size();
	kmemind.meminfo.DMABUF		= (unsigned long)(dma_buf_size>>PAGE_SHIFT) << (PAGE_SHIFT - 10);

	gfx_page_alloc = (unsigned long)(atomic_long_read(&kgsl_driver.stats.page_alloc)>>PAGE_SHIFT);
	gfx_cached = (unsigned long)(kgsl_pool_size_total());
	kmemind.meminfo.GFX		= gfx_page_alloc << (PAGE_SHIFT - 10);
	kmemind.meminfo.GFX_cached	= gfx_cached << (PAGE_SHIFT - 10);

	used_mem = kmemind.meminfo.free + kmemind.meminfo.buffers + kmemind.meminfo.active_anon
		+ kmemind.meminfo.active_file + kmemind.meminfo.inactive_anon + kmemind.meminfo.inactive_file
		+ kmemind.meminfo.SReclaimable + kmemind.meminfo.SUnreclaim + kmemind.meminfo.shmem
		+ kmemind.meminfo.PageTables + kmemind.meminfo.DMABUF + kmemind.meminfo.ION_cached
		+ kmemind.meminfo.GFX + kmemind.meminfo.GFX_cached + kmemind.meminfo.ZRAM_phy_used
		+ (vmalloc_nr_pages() << (PAGE_SHIFT - 10));

#ifndef CONFIG_VMAP_STACK
	used_mem += kmemind.meminfo.KernelStack;
#endif

	if (kmemind.meminfo.total >= used_mem)
		kmemind.meminfo.LostMem = kmemind.meminfo.total - used_mem;
}

static void get_kmemind_vmstat(void)
{
#ifdef CONFIG_VM_EVENT_COUNTERS
	unsigned long *v;
#endif

	kmemind.vmstat.nr_isolated_anon		= global_node_page_state(NR_ISOLATED_ANON);
	kmemind.vmstat.nr_isolated_file		= global_node_page_state(NR_ISOLATED_FILE);

	kmemind.vmstat.workingset_refault	= global_node_page_state(WORKINGSET_REFAULT);
	kmemind.vmstat.workingset_activate	= global_node_page_state(WORKINGSET_ACTIVATE);
	kmemind.vmstat.workingset_restore	= global_node_page_state(WORKINGSET_RESTORE);
	kmemind.vmstat.workingset_nodereclaim	= global_node_page_state(WORKINGSET_NODERECLAIM);

#ifdef CONFIG_VM_EVENT_COUNTERS
	v = kmalloc(sizeof(struct vm_event_state), GFP_KERNEL);
	if (!v)
		return;

	all_vm_events(v);
	v[PGPGIN] /= 2; /* sectors -> kbytes */
	v[PGPGOUT] /= 2;

	kmemind.vmstat.pgpgin				= v[PGPGIN];
	kmemind.vmstat.pgpgout				= v[PGPGOUT];
	kmemind.vmstat.pgpgoutclean			= v[PGPGOUTCLEAN];
	kmemind.vmstat.pswpin				= v[PSWPIN];
	kmemind.vmstat.pswpout				= v[PSWPOUT];

	kmemind.vmstat.pgalloc_normal			= v[PGALLOC_NORMAL];
	kmemind.vmstat.pgalloc_movable			= v[PGALLOC_MOVABLE];
	kmemind.vmstat.allocstall_normal		= v[ALLOCSTALL_NORMAL];
	kmemind.vmstat.allocstall_movable		= v[ALLOCSTALL_MOVABLE];
	kmemind.vmstat.pgskip_normal			= v[PGSCAN_SKIP_NORMAL];
	kmemind.vmstat.pgskip_movable			= v[PGSCAN_SKIP_MOVABLE];
	kmemind.vmstat.pgfree				= v[PGFREE];
	kmemind.vmstat.pgactivate			= v[PGACTIVATE];
	kmemind.vmstat.pgdeactivate			= v[PGDEACTIVATE];
	kmemind.vmstat.pglazyfree			= v[PGLAZYFREE];
	kmemind.vmstat.pgfault				= v[PGFAULT];
	kmemind.vmstat.pgmajfault			= v[PGMAJFAULT];

	kmemind.vmstat.pglazyfreed			= v[PGLAZYFREED];
	kmemind.vmstat.pgrefill				= v[PGREFILL];
	kmemind.vmstat.pgsteal_kswapd			= v[PGSTEAL_KSWAPD];
	kmemind.vmstat.pgsteal_direct			= v[PGSTEAL_DIRECT];
	kmemind.vmstat.pgscan_kswapd			= v[PGSCAN_KSWAPD];
	kmemind.vmstat.pgscan_direct			= v[PGSCAN_DIRECT];
	kmemind.vmstat.pgscan_direct_throttle		= v[PGSCAN_DIRECT_THROTTLE];
	kmemind.vmstat.pginodesteal			= v[PGINODESTEAL];
	kmemind.vmstat.slabs_scanned			= v[SLABS_SCANNED];
	kmemind.vmstat.kswapd_inodesteal		= v[KSWAPD_INODESTEAL];
	kmemind.vmstat.kswapd_low_wmark_hit_quickly	= v[KSWAPD_LOW_WMARK_HIT_QUICKLY];
	kmemind.vmstat.kswapd_high_wmark_hit_quickly	= v[KSWAPD_HIGH_WMARK_HIT_QUICKLY];
	kmemind.vmstat.pageoutrun			= v[PAGEOUTRUN];
	kmemind.vmstat.pgrotated			= v[PGROTATED];
	kmemind.vmstat.drop_pagecache			= v[DROP_PAGECACHE];
	kmemind.vmstat.drop_slab			= v[DROP_SLAB];
	kmemind.vmstat.oom_kill				= v[OOM_KILL];

	kmemind.vmstat.pgmigrate_success		= v[PGMIGRATE_SUCCESS];
	kmemind.vmstat.pgmigrate_fail			= v[PGMIGRATE_FAIL];
	kmemind.vmstat.compact_migrate_scanned		= v[COMPACTMIGRATE_SCANNED];
	kmemind.vmstat.compact_free_scanned		= v[COMPACTFREE_SCANNED];
	kmemind.vmstat.compact_isolated			= v[COMPACTISOLATED];
	kmemind.vmstat.compact_stall			= v[COMPACTSTALL];
	kmemind.vmstat.compact_fail			= v[COMPACTFAIL];
	kmemind.vmstat.compact_success			= v[COMPACTSUCCESS];
	kmemind.vmstat.compact_daemon_wake		= v[KCOMPACTD_WAKE];
	kmemind.vmstat.compact_daemon_migrate_scanned	= v[KCOMPACTD_MIGRATE_SCANNED];
	kmemind.vmstat.compact_daemon_free_scanned	= v[KCOMPACTD_FREE_SCANNED];
	kmemind.vmstat.unevictable_pgs_culled		= v[UNEVICTABLE_PGCULLED];
	kmemind.vmstat.unevictable_pgs_scanned		= v[UNEVICTABLE_PGSCANNED];
	kmemind.vmstat.unevictable_pgs_rescued		= v[UNEVICTABLE_PGRESCUED];
	kmemind.vmstat.unevictable_pgs_mlocked		= v[UNEVICTABLE_PGMLOCKED];
	kmemind.vmstat.unevictable_pgs_munlocked	= v[UNEVICTABLE_PGMUNLOCKED];
	kmemind.vmstat.unevictable_pgs_cleared		= v[UNEVICTABLE_PGCLEARED];
	kmemind.vmstat.unevictable_pgs_stranded		= v[UNEVICTABLE_PGSTRANDED];

	kmemind.vmstat.swap_ra				= v[SWAP_RA];
	kmemind.vmstat.swap_ra_hit			= v[SWAP_RA_HIT];
	kmemind.vmstat.speculative_pgfault_anon		= v[SPECULATIVE_PGFAULT_ANON];
	kmemind.vmstat.speculative_pgfault_file		= v[SPECULATIVE_PGFAULT_FILE];
	kmemind.vmstat.storage_swap_out			= v[STORAGE_SWAP_OUT];
#ifdef CONFIG_GRAPHIC_SWAP
	kmemind.vmstat.graphic_swap_out			= v[GRAPHIC_SWAP_OUT];
#endif

	kfree(v);
#endif
}

static ssize_t show_kmemind(struct device *dev, struct device_attribute *attr, char *buf)
{
	ssize_t count = 0;
	int sz = sizeof(struct kmemind);
	struct psi *p;
	struct statinfo *s;
	struct vmstat *v;
	struct meminfo *m;

	/* size */
	count = sprintf(&buf[count], "sizeof(struct kmemind)=%d(Bytes), sizeof(u64)=%d, sizeof(unsigned long)=%d, sizeof(unsigned int)=%d, sizeof(unsigned short)=%d, sizeof(c_arr0)=%d\n\n", sz, sizeof(u64), sizeof(unsigned long), sizeof(unsigned int), sizeof(unsigned short), sizeof(c_arr0));

	/* psi */
	kmemind_psi();
	p = &kmemind.psi;
	count += sprintf(&buf[count], "psi: cpu    some avg10=%hu.%02hu total=%llu\n     memory some avg10=%hu.%02hu total=%llu\n            full avg10=%hu.%02hu total=%llu\n     io     some avg10=%hu.%02hu total=%llu\n            full avg10=%hu.%02hu total=%llu\n\n",
			p->csavg10/100, (p->csavg10 - p->csavg10/100*100), kmemind.psi.cstotal,
			p->msavg10/100, (p->msavg10 - p->msavg10/100*100), kmemind.psi.mstotal,
			p->mfavg10/100, (p->mfavg10 - p->mfavg10/100*100), kmemind.psi.mftotal,
			p->iosavg10/100, (p->iosavg10 - p->iosavg10/100*100), kmemind.psi.iostotal,
			p->iofavg10/100, (p->iofavg10 - p->iofavg10/100*100), kmemind.psi.ioftotal);

	gather_cnt();
	/* statistics of time consuming: */
	s = &kmemind.areclaim.si;
	count += sprintf(&buf[count], "type            [0,64)ns    [64,512)ns  [512ns,1us) [1,524)us   [524us,1ms) [1,8)ms     [8,16)ms    [16,33)ms   [33,67)ms   [67,134)ms  [>=134ms)\n");
	count += sprintf(&buf[count], "async_reclaim:  %-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d\n", s->cnt_64ns, s->cnt_512ns, s->cnt_1us, s->cnt_524us, s->cnt_1ms, s->cnt_8ms, s->cnt_16ms, s->cnt_33ms, s->cnt_67ms, s->cnt_134ms, s->cnt_other);
	s = &kmemind.acompact.si;
	count += sprintf(&buf[count], "async_compact:  %-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d\n", s->cnt_64ns, s->cnt_512ns, s->cnt_1us, s->cnt_524us, s->cnt_1ms, s->cnt_8ms, s->cnt_16ms, s->cnt_33ms, s->cnt_67ms, s->cnt_134ms, s->cnt_other);
	s = &kmemind.dreclaim.si;
	count += sprintf(&buf[count], "direct_reclaim: %-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d\n", s->cnt_64ns, s->cnt_512ns, s->cnt_1us, s->cnt_524us, s->cnt_1ms, s->cnt_8ms, s->cnt_16ms, s->cnt_33ms, s->cnt_67ms, s->cnt_134ms, s->cnt_other);
	s = &kmemind.dcompact.si;
	count += sprintf(&buf[count], "direct_compact: %-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d\n", s->cnt_64ns, s->cnt_512ns, s->cnt_1us, s->cnt_524us, s->cnt_1ms, s->cnt_8ms, s->cnt_16ms, s->cnt_33ms, s->cnt_67ms, s->cnt_134ms, s->cnt_other);
	s = &kmemind.pglock.si;
	count += sprintf(&buf[count], "PG_locked:      %-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d%-12d\n", s->cnt_64ns, s->cnt_512ns, s->cnt_1us, s->cnt_524us, s->cnt_1ms, s->cnt_8ms, s->cnt_16ms, s->cnt_33ms, s->cnt_67ms, s->cnt_134ms, s->cnt_other);

	/* page allocation failure: */
	count += sprintf(&buf[count], "\npage allocation failure: cnt=%lu, order_bitmap=0x%lx, gfp=0x%lx, comm=%s\n\n",
				kmemind.pgallocfail.cnt, kmemind.pgallocfail.order_bitmap,
					kmemind.pgallocfail.last_fail_gpf, kmemind.pgallocfail.last_fail_comm);

	/* /proc/vmstat */
	get_kmemind_vmstat();
	v = &kmemind.vmstat;
	count += sprintf(&buf[count], "/proc/vmstat:   nr_isolated_anon=%lu nr_isolated_file=%lu workingset_refault=%lu workingset_activate=%lu workingset_restore=%lu workingset_nodereclaim=%lu ", v->nr_isolated_anon, v->nr_isolated_file, v->workingset_refault, v->workingset_activate, v->workingset_restore, v->workingset_nodereclaim);

	count += sprintf(&buf[count], "pgpgin=%lu pgpgout=%lu pgpgoutclean=%lu pswpin=%lu pswpout=%lu ", v->pgpgin, v->pgpgout, v->pgpgoutclean, v->pswpin, v->pswpout);

	count += sprintf(&buf[count], "pgalloc_normal=%lu pgalloc_movable=%lu allocstall_normal=%lu allocstall_movable=%lu pgskip_normal=%lu pgskip_movable=%lu ", v->pgalloc_normal, v->pgalloc_movable, v->allocstall_normal, v->allocstall_movable, v->pgskip_normal, v->pgskip_movable);

	count += sprintf(&buf[count], "pgfree=%lu pgactivate=%lu pgdeactivate=%lu pglazyfree=%lu pgfault=%lu pgmajfault=%lu pglazyfreed=%lu pgrefill=%lu ", v->pgfree, v->pgactivate, v->pgdeactivate, v->pglazyfree, v->pgfault, v->pgmajfault, v->pglazyfreed, v->pgrefill);

	count += sprintf(&buf[count], "pgscan_kswapd=%lu pgsteal_kswapd=%lu pgscan_direct=%lu pgsteal_direct=%lu pgscan_direct_throttle=%lu ", v->pgscan_kswapd, v->pgsteal_kswapd, v->pgscan_direct, v->pgsteal_direct, v->pgscan_direct_throttle);

	count += sprintf(&buf[count], "slabs_scanned=%lu pginodesteal=%lu kswapd_inodesteal=%lu kswapd_low_wmark_hit_quickly=%lu kswapd_high_wmark_hit_quickly=%lu ", v->slabs_scanned, v->pginodesteal, v->kswapd_inodesteal, v->kswapd_low_wmark_hit_quickly, v->kswapd_high_wmark_hit_quickly);

	count += sprintf(&buf[count], "pageoutrun=%lu pgrotated=%lu drop_pagecache=%lu drop_slab=%lu oom_kill=%lu ", v->pageoutrun, v->pgrotated, v->drop_pagecache, v->drop_slab, v->oom_kill);

	count += sprintf(&buf[count], "pgmigrate_success=%lu pgmigrate_fail=%lu compact_migrate_scanned=%lu compact_free_scanned=%lu compact_isolated=%lu ", v->pgmigrate_success, v->pgmigrate_fail, v->compact_migrate_scanned, v->compact_free_scanned, v->compact_isolated);

	count += sprintf(&buf[count], "compact_stall=%lu compact_fail=%lu compact_success=%lu compact_daemon_wake=%lu compact_daemon_migrate_scanned=%lu compact_daemon_free_scanned=%lu ", v->compact_stall, v->compact_fail, v->compact_success, v->compact_daemon_wake, v->compact_daemon_migrate_scanned, v->compact_daemon_free_scanned);

	count += sprintf(&buf[count], "unevictable_pgs_culled=%lu unevictable_pgs_scanned=%lu unevictable_pgs_rescued=%lu ", v->unevictable_pgs_culled, v->unevictable_pgs_scanned, v->unevictable_pgs_rescued);

	count += sprintf(&buf[count], "unevictable_pgs_mlocked=%lu unevictable_pgs_munlocked=%lu unevictable_pgs_cleared=%lu unevictable_pgs_stranded=%lu ", v->unevictable_pgs_mlocked, v->unevictable_pgs_munlocked, v->unevictable_pgs_cleared, v->unevictable_pgs_stranded);
#ifdef CONFIG_GRAPHIC_SWAP
	count += sprintf(&buf[count], "swap_ra=%lu swap_ra_hit=%lu speculative_pgfault_anon=%lu speculative_pgfault_file=%lu storage_swap_out=%lu graphic_swap_out=%lu\n\n", v->swap_ra, v->swap_ra_hit, v->speculative_pgfault_anon, v->speculative_pgfault_file, v->storage_swap_out, v->graphic_swap_out);
#else
	count += sprintf(&buf[count], "swap_ra=%lu swap_ra_hit=%lu speculative_pgfault_anon=%lu speculative_pgfault_file=%lu storage_swap_out=%lu\n\n", v->swap_ra, v->swap_ra_hit, v->speculative_pgfault_anon, v->speculative_pgfault_file, v->storage_swap_out);
#endif

	/* /proc/meminfo */
	get_kmemind_meminfo();
	m = &kmemind.meminfo;

	count += sprintf(&buf[count], "/proc/meminfo(KB):   total=%u free=%u buffers=%u SwapCached=%u active_anon=%u inactive_anon=%u active_file=%u inactive_file=%u ", m->total, m->free, m->buffers, m->SwapCached, m->active_anon, m->inactive_anon, m->active_file, m->inactive_file);

	count += sprintf(&buf[count], "unevictable=%u mlocked=%u dirty=%u writeback=%u AnonPages=%u mapped=%u shmem=%u SReclaimable=%u SUnreclaim=%u KernelStack=%u PageTables=%u ", m->unevictable, m->mlocked, m->dirty, m->writeback, m->AnonPages, m->mapped, m->shmem, m->SReclaimable, m->SUnreclaim, m->KernelStack, m->PageTables);

	count += sprintf(&buf[count], "VmallocUsed=%u Percpu=%u CmaTotal=%u CmaFree=%u ZRAM_phy_used=%u ION_system=%u ION_cached=%u DMABUF=%u GFX=%u GFX_cached=%u LostMem=%u\n\n", m->VmallocUsed, m->Percpu, m->CmaTotal, m->CmaFree, m->ZRAM_phy_used, m->ION_system, m->ION_cached, m->DMABUF, m->GFX, m->GFX_cached, m->LostMem);

	return count;
}

static DEVICE_ATTR(show, S_IRUGO | S_IWUSR, show_kmemind, NULL);

static struct attribute *mem_attributes[] = {
        &dev_attr_show.attr,
        NULL,
};

static struct attribute_group attr_group = {
	.attrs = mem_attributes,
};

struct kmemind *get_all_kmemind(void)
{
	if (!kmemind_on)
		return NULL;

	kmemind_psi(); /* psi */
	gather_cnt(); /* struct statinfo {cnt_x} */
	get_kmemind_vmstat(); /* /proc/vmstat */
	get_kmemind_meminfo(); /* /proc/meminfo */

	return &kmemind;
}
EXPORT_SYMBOL(get_all_kmemind);

static int __init kmemind_init(void)
{
	struct kobject *kobj = NULL;

	kobj = kobject_create_and_add("kmemind", NULL);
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

late_initcall_sync(kmemind_init);
MODULE_AUTHOR("bsp-kernel");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Statistics of kernel memory performance indicators");

