// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

//Smt: [CONFIG_GRAPHIC_SWAP] {@
#include <linux/highmem.h>
#include <linux/swap.h>
#include <linux/swapops.h>
#include <linux/writeback.h>
#include <linux/scatterlist.h>

#include "kgsl_swap_shared_file.h"

extern void kgsl_pool_free_pages(struct page **pages, unsigned int page_count);
extern int kgsl_readpage(struct page *page, u64 offset);
extern struct page **alloc_pages_gpumem(struct kgsl_memdesc *memdesc);

struct kgsl_memdesc_swap_ops gpumem_memdesc_swap_shared_ops = {
	.release = gpumem_swap_release,
    .pageout_locked = gpumem_pageout_shared_locked,
	.unmap_iova_and_kern = gpumem_unmap_iova_and_kern_shared,
	.readpage_locked = gpumem_readpage_shared_locked,
};
EXPORT_SYMBOL(gpumem_memdesc_swap_shared_ops);

/*
 * write pages to swapfile and can be abortable.
 *
 * @return PAGE_KEEP, PAGE_SUCCESS
 */
int gpumem_pageout_shared_locked(struct kgsl_memdesc *memdesc,
		struct kgsl_process_swap *proc_swap, loff_t *offset)
{
	struct page **pages = memdesc->swap->abandoned;
	unsigned int page_count = memdesc->page_count;
	swp_entry_t swp_entry;
	struct address_space *mapping;
	int i;
	int ret = PAGE_SUCCESS;
    atomic_t *swap_state = &proc_swap->swap_state;

	struct writeback_control wbc = {
		.sync_mode = WB_SYNC_NONE,
		.nr_to_write = SWAP_CLUSTER_MAX,
		.range_start = 0,
		.range_end = LLONG_MAX,
		.for_reclaim = 1,
		.for_compound = 1, // marked as compound page
	};

	// write pages to swapfile
	for (i = 0; i < page_count; i++) {
		if (!proc_swapout(swap_state)
				|| !atomic_read(&memdesc->swap->swapped)) {
			ret = PAGE_KEEP;
			goto done;
		}

		swp_entry.val = (unsigned long)memdesc->pages[i];
		set_page_private(pages[i], swp_entry.val);
		mapping = swap_address_space(swp_entry);
		if (mapping && mapping->a_ops->writepage)
			mapping->a_ops->writepage(pages[i], &wbc);
	}

done:
	if (ret == PAGE_SUCCESS) {
		kgsl_pool_free_pages(memdesc->swap->abandoned, memdesc->page_count);
		kvfree(memdesc->swap->abandoned);
		memdesc->swap->abandoned = NULL;
	}

    return PAGE_SUCCESS;
}

int gpumem_unmap_iova_and_kern_shared(struct kgsl_memdesc *memdesc, struct kgsl_process_swap *swap)
{
	struct page **swp_pages;
	int page_count = 0;
	int i, contious_count = 0;
	int ret = -KGSL_SWAP_ERROR_ABORT;
	swp_entry_t swp_entry;
	swp_entry_t swp_entry_last = {.val = 0};
	atomic_t *swap_state = &swap->swap_state;
	void *swap_state_lock = &swap->swap_state_lock;


	if (!memdesc->swap) // swap point is null, return
		return -KGSL_SWAP_ERROR_ABORT;

	kgsl_log("entry_stats, starting");
	page_count = memdesc->page_count;
	swp_pages = kvcalloc(page_count, sizeof(*memdesc->pages), GFP_KERNEL);
	for(i = 0; i < page_count; i++) {
		if (proc_swapin(swap_state))
			goto abort_swapout;

		swp_entry = get_swap_page(memdesc->pages[i], true);
		contious_count++;
		if ((swp_entry_last.val + contious_count) != swp_entry.val) {
			if (swp_entry_last.val != 0)
				kgsl_log("entry_stats, start:%lu -> end:%lu, count:%lu, next:%lu",
						swp_entry_last.val,
						swp_entry_last.val + contious_count - 1,
						contious_count,
						swp_entry.val);
			swp_entry_last.val = swp_entry.val;
			contious_count = 0;
		}
		if (likely(swp_entry.val))
			swp_pages[i] = (struct page*)swp_entry.val;
		else
			goto abort_swapout;
	}

	SWAP_STATE_LOCK(swap_state_lock);
	if (proc_swapin(swap_state)) {
		SWAP_STATE_UNLOCK(swap_state_lock);
		goto abort_swapout;
	}

	// unmap iova
	kgsl_mmu_unmap(memdesc->pagetable, memdesc);

	// unmap kernel
	kgsl_memdesc_unmap(memdesc);

	memdesc->swap->abandoned = memdesc->pages;
	memdesc->pages = swp_pages;

	atomic_set(&memdesc->swap->swapped, 1);
	SWAP_STATE_UNLOCK(swap_state_lock);

	ret = page_count;

abort_swapout:
	if (ret < 0) {
		kgsl_log("abort swap: %d:%d", i, page_count);
		for(--i; i >= 0; i--) {
			swp_entry_t entry = { .val = (u64)swp_pages[i] };
			free_swap_and_cache_with_usage(entry, SWAP_HAS_CACHE);
		}
		kvfree(swp_pages);
	}
	kgsl_log("entry_stats, end");
	return ret;
}

void gpumem_swap_release(struct kgsl_memdesc *memdesc)
{
	int i;
	swp_entry_t entry;

	for (i = 0; i < memdesc->page_count; i++) {
		entry.val = (u64)memdesc->pages[i];
		free_swap_and_cache_with_usage(entry, SWAP_HAS_CACHE);
	}
}

long gpumem_readpage_shared_locked(struct kgsl_memdesc *memdesc,
        struct kgsl_process_swap *proc_swap)
{
	int i;
	long count = 0;
	struct page **pages;
	u64 offset;
	swp_entry_t swp_entry;

	if (memdesc->swap->abandoned) {
		// abandoned not NULL means pages has not been written to file
		// only need to release swap entries and exchange abandoned
		// with pages
		gpumem_swap_release(memdesc);
	} else {
		// pages has been written to swapfile, need read from swapfile
		pages = alloc_pages_gpumem(memdesc);

		for (i = 0; i < memdesc->page_count; i++) {
			offset = (u64)memdesc->pages[i];
			if (!kgsl_readpage(pages[i], offset))
				count++;
			swp_entry.val = offset;
			free_swap_and_cache_with_usage(swp_entry, SWAP_HAS_CACHE);
		}
	}

	kvfree(memdesc->pages);
	memdesc->pages = memdesc->swap->abandoned ?:pages;
	memdesc->swap->abandoned = NULL;

	// remap iova
	kgsl_mmu_map(memdesc->pagetable, memdesc);

	// remap kernel
	kgsl_memdesc_map(memdesc);

	return count;
}
