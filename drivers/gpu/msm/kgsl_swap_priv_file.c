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

#include "kgsl_swap_priv_file.h"
#include "kgsl_swap_trace.h"

#define PRIV_SWAP_FILE "/data/vendor/swap/priv/%d_swapfile"

extern struct page **alloc_pages_gpumem(struct kgsl_memdesc *memdesc);
extern void kgsl_pool_free_pages(struct page **pages, unsigned int pcount);

struct kgsl_memdesc_swap_ops gpumem_memdesc_swap_priv_ops = {
    .pageout_locked = gpumem_pageout_priv_locked,
	.unmap_iova_and_kern = gpumem_unmap_iova_and_kern_priv,
	.readpage_locked = gpumem_readpage_priv_locked,
};
EXPORT_SYMBOL(gpumem_memdesc_swap_priv_ops);

struct kgsl_process_swap_ops gpumem_proc_swap_priv_ops = {
	.open_file = kgsl_swap_open_swapfile,
	.unlink_file = kgsl_swap_unlink_swapfile,
};
EXPORT_SYMBOL(gpumem_proc_swap_priv_ops);

int kgsl_swap_open_swapfile(struct kgsl_process_swap *proc_swap, pid_t pid)
{
    char pid_swapfile[40] = {0};

	if (!proc_swap->swapfile) {
		// create swapfile related to process
		snprintf(pid_swapfile, sizeof(pid_swapfile), PRIV_SWAP_FILE, pid);
		proc_swap->swapfile = filp_open(pid_swapfile, O_RDWR, 0600);
		if (IS_ERR(proc_swap->swapfile)) {
			kgsl_log("open %d failed %ld", pid, PTR_ERR(proc_swap->swapfile));
			proc_swap->swapfile = NULL;
			return -1;
	    } else {
	        kgsl_log("%d swapfile opened", pid);
	    }
	}
	return 0;
}

int kgsl_swap_unlink_swapfile(struct kgsl_process_swap *proc_swap)
{
	int ret = 0;
	//struct inode *pinode = NULL;

	if (proc_swap->swapfile) {
		ret = filp_close(proc_swap->swapfile, 0);
	    kgsl_log("%d swapfile closed, ret %d", proc_swap->pid, ret);

        //no permission to access vendor_swap_file,
        //move delete file to userspace
		//pinode = proc_swap->swapfile->f_path.dentry->d_parent->d_inode;
		//inode_lock(pinode);
        //ret = vfs_unlink(pinode, proc_swap->swapfile->f_path.dentry, NULL);
		//inode_unlock(pinode);
	    //kgsl_log("remove swapfile, errno=%d", ret);
		proc_swap->swapfile = NULL;
    }
	return ret;
}

int gpumem_unmap_iova_and_kern_priv(struct kgsl_memdesc *memdesc,
		struct kgsl_process_swap *swap)
{
	struct kgsl_memdesc_swap *memdesc_swap = memdesc->swap;
	atomic_t *swap_state = &swap->swap_state;
	void *swap_state_lock = &swap->swap_state_lock;

	SWAP_STATE_LOCK(swap_state_lock);
	if (proc_swapin(swap_state)) {
		SWAP_STATE_UNLOCK(swap_state_lock);
		return -1;
	}

    memdesc_swap->start = swap->offset;
    swap->offset += memdesc->page_count;

    // unmap iova
	kgsl_mmu_unmap(memdesc->pagetable, memdesc);

	// unmap kernel
	kgsl_memdesc_unmap(memdesc);

	//unused abandoned //memdesc->swap->abandoned = memdesc->pages;

	atomic_set(&memdesc->swap->swapped, 1);
	SWAP_STATE_UNLOCK(swap_state_lock);

    return memdesc->page_count;
}

int gpumem_pageout_priv_locked(struct kgsl_memdesc *memdesc,
		struct kgsl_process_swap *proc_swap, loff_t *offset)
{
	int i = 0;
	struct page *cur = NULL;
	struct page **abandoned = memdesc->pages;
	ssize_t ret = 0;
	void *virt;
	loff_t orig_offset = *offset;


	trace_kgsl_pageout_enter(memdesc);

	for (i = 0; i < memdesc->page_count; i++) {
		cur = abandoned[i];
		if (!cur) {
			goto failed;
		}

		virt = page_to_virt(cur);
		ret = kernel_write(proc_swap->swapfile, virt, PAGE_SIZE, offset);
		if (ret > 0)
			count_vm_events(GRAPHIC_SWAP_OUT, hpage_nr_pages(cur));
		if (ret != PAGE_SIZE) {
			kgsl_log("write failed: %d", ret);
			goto failed;
		}
	}

	memdesc->swap->start = orig_offset;
	//unused abandoned //kgsl_pool_free_pages(memdesc->swap->abandoned, memdesc->page_count);
	kgsl_pool_free_pages(memdesc->pages, memdesc->page_count);
	//unused abandoned //kvfree(memdesc->swap->abandoned);
	kvfree(memdesc->pages);
	memdesc->pages = NULL;
	//unused abandoned //memdesc->swap->abandoned = NULL;

	trace_kgsl_pageout_exit(memdesc, PAGE_SUCCESS);

	return PAGE_SUCCESS;

failed:
	trace_kgsl_pageout_exit(memdesc, PAGE_KEEP);

	*offset = orig_offset;
	return PAGE_KEEP;
}

long gpumem_readpage_priv_locked(struct kgsl_memdesc *memdesc,
        struct kgsl_process_swap *proc_swap)
{
	int i;
	long count = 0;
	void *virt;
    ssize_t ret = 0;
	struct page *cur = NULL;
	struct page **pages;
    loff_t offset = memdesc->swap->start, *poffset = &offset;

	// pages is not null means has unmapped but not pageout
	if (!memdesc->pages) {
		// pages has been written to swapfile, need read from swapfile
		pages = alloc_pages_gpumem(memdesc);

		for (i = 0; i < memdesc->page_count; i++) {
			cur = pages[i];
			virt = page_to_virt(cur);
			ret = kernel_read(proc_swap->swapfile, virt, PAGE_SIZE, poffset);
			if (ret < 0) {
				goto failed;
			}
			count += ret;
		}
		memdesc->pages = pages;
	}

	//unused abandoned //memdesc->swap->abandoned = NULL;
    memdesc->swap->start = 0;

	// remap iova
	kgsl_mmu_map(memdesc->pagetable, memdesc);

	// remap kernel
	kgsl_memdesc_map(memdesc);

	return count;

failed:
	kvfree(pages);

	kgsl_log("memdesc: %p read failed:%d", memdesc, ret);

	return -KGSL_SWAP_ERROR_ABORT;
}
