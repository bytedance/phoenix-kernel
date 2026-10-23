// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

//Smt: [CONFIG_GRAPHIC_SWAP] {@
#include <linux/bio.h>
#include <linux/sched.h>
#include <linux/swap.h>
#include <linux/swapops-ext.h>
#include <linux/scatterlist.h>
#include <linux/writeback.h>
#include <linux/fs.h>
#include <linux/page-flags.h>
#include <linux/kgsl_swap.h>
#include <linux/swap.h>
#include <linux/delay.h>
#include <linux/completion.h>
#include <linux/blkdev.h>
#include <linux/dma-buf.h>
#include <linux/highmem.h>
#include <linux/rmap.h>
#include <linux/mm.h>
#include <linux/smart_sysopt.h>
#include <linux/freezer.h>
#include <linux/ktime.h>

#include <asm/pgtable.h>

#include "kgsl_device.h"
#include "kgsl_sharedmem.h"
#include "kgsl_pool.h"

#define CREATE_TRACE_POINTS
#include "kgsl_swap_trace.h"

#define MAX_ONCE_BIO	BIO_MAX_PAGES
#define IMPORTED_MEM_SWAP 0
#define SUBMIT_BATCH	0
#define USE_SWAP_FILE   1

extern struct kgsl_memdesc_swap_ops gpumem_memdesc_swap_shared_ops;
extern struct kgsl_memdesc_swap_ops gpumem_memdesc_swap_priv_ops;
extern struct kgsl_process_swap_ops gpumem_proc_swap_priv_ops;

extern int kgsl_swap_open_swapfile(struct kgsl_process_private *priv);
extern void unlock_page(struct page *page);
extern struct dma_buf *kgsl_get_dma_buf(struct kgsl_mem_entry *entry);
extern void unmap_mapping_range_vma(struct vm_area_struct *vma,
		unsigned long start_addr, unsigned long end_addr,
		struct zap_details *details);

#if !USE_SWAP_FILE
static u64 kgsl_page_offset = 0;
static u64 bio_count = 0;
#endif // USE_SWAP_FILE
int use_priv_swap_file = 1;

static struct mem_swap_ops swap_ops = {
	.swap_out = kgsl_swap_out,
	.swap_in = kgsl_swap_in,
	.swap_debug = kgsl_swap_debug,
};

static int freeze_killable_notify(struct notifier_block *nb,
	unsigned long cmd, void *v);
static struct notifier_block freeze_nb = {
	.notifier_call = freeze_killable_notify,
};

static int freeze_killable_notify(struct notifier_block *nb,
	unsigned long cmd, void *v)
{
	struct task_struct *task = (struct task_struct*)v;

    // kernel thread hasn't permission to access swapfile.
	// 1. when task exit, cgroup called by kthread, it's not
	// neccessary to swaping in, just return.
	// 2. when task resume, cgroup called by user thread.
    if (current->mm == NULL)
        return 0;

    switch (cmd) {
	case FREEZE_ACTION_PRE_THAW:
		kgsl_swap_in(task);
		break;
	case FREEZE_ACTION_POST_FREEZE:
		// TODO: auto swapout
		//kgsl_swap_out(task);
		break;
	default:
			break;
	}
	return 0;
}
/**
 * Call after the first page allocation
 **/
void kgsl_memdesc_swap_init(struct kgsl_memdesc *memdesc)
{
	struct kgsl_memdesc_swap *swap = kzalloc(sizeof(*swap), GFP_KERNEL);
	if (swap != NULL) {
		mutex_init(&swap->lock);

        swap->start = -1;
		memdesc->swap = swap;
		if(memdesc->page_count) {
			swap->ops = use_priv_swap_file ? &gpumem_memdesc_swap_priv_ops
				: &gpumem_memdesc_swap_shared_ops;
		} else {
			//TODO: imported mem init;
		}
	} else {
		kgsl_log("init memdesc swap failed");
	}
}
EXPORT_SYMBOL(kgsl_memdesc_swap_init);


void kgsl_swap_process_init(struct kgsl_process_private *priv,
		struct file *filp)
{
	struct kgsl_process_swap *swap = NULL;

    if (priv->swap)
        return ;

	swap = kzalloc(sizeof(struct kgsl_process_swap), GFP_KERNEL);
	swap->pid = pid_nr(priv->pid);
	swap->mapping = filp->f_mapping;

#if USE_SPINLOCK
	spin_lock_init(&swap->swap_state_lock);
#else
	mutex_init(&swap->swap_state_lock);
#endif

    if (use_priv_swap_file)
        swap->ops = &gpumem_proc_swap_priv_ops;

	priv->swap = swap;
}
EXPORT_SYMBOL(kgsl_swap_process_init);

void kgsl_swap_process_destroy(struct kgsl_process_private *priv)
{
	if (priv->swap) {
		if (priv->swap->ops && priv->swap->ops->unlink_file)
			priv->swap->ops->unlink_file(priv->swap);
		kfree(priv->swap);
        priv->swap = NULL;
	}
}
EXPORT_SYMBOL(kgsl_swap_process_destroy);

void kgsl_swap_init() {
	graphic_swap_ops = &swap_ops;
	register_smt_freeeze_notifier(&freeze_nb);
}

EXPORT_SYMBOL(kgsl_swap_init);

#ifdef DUMP_PAGE
static void kgsl_dump_page(struct page* page, u64 offset)
{
	char *vir;
	vir = kmap_atomic(page);
	kgsl_trace_printk("offset:%llu", offset);
	print_hex_dump(KERN_ALERT, "raw: ", DUMP_PREFIX_OFFSET, 32,
			sizeof(unsigned long), vir,
			64, false);
	kunmap_atomic(vir);
}
#endif
#if !USE_SWAP_FILE
static sector_t kgsl_map_swap_entry(swp_entry_t entry, unsigned int nr,
		struct block_device **bdev)
{
	struct swap_info_struct *sis;
	struct swap_extent *start_se;
	struct swap_extent *se;
	pgoff_t offset;

	sis = swp_swap_info(entry);
	*bdev = sis->bdev;

	offset = swp_offset(entry);
	start_se = sis->curr_swap_extent;
	se = start_se;

	for ( ; ; ) {
		if (se->start_page <= offset &&
				offset < (se->start_page + se->nr_pages)) {
			return se->start_block + (offset - se->start_page);
		}
		se = list_next_entry(se, list);
		sis->curr_swap_extent = se;
		if (se == start_se)
			kgsl_trace_printk("offset:%lu", offset);
		BUG_ON(se == start_se);		/* It *must* be present */
	}
}

/*
 * Returns the page offset into bdev for the specified page's swap entry.
 */
sector_t kgsl_map_swap_page(struct page *start,unsigned int nr,
		struct block_device **bdev)
{
	swp_entry_t entry;
	entry.val = page_private(start);
	return kgsl_map_swap_entry(entry, nr, bdev);
}

static void kgsl_end_swap_bio(struct bio *bio) {
	struct page *page = bio_first_page_all(bio);
	if (bio->bi_status != BLK_STS_OK) {
		kgsl_trace_printk("end bio, %s page:%p, status:%d",
			bio->bi_opf & REQ_OP_WRITE ? "write" : "read",
				page, blk_status_to_errno(bio->bi_status));
	}

	if (bio->bi_opf & REQ_OP_WRITE)
	end_swap_bio_write(bio);
	complete(bio->bi_private);
}

static int kgsl_get_bio(struct page *page, u64 offset,
		int nr, struct bio** out)
{
	struct bio *bio;
	struct block_device *bdev;
	swp_entry_t entry;
	int nr_pages = min(nr, MAX_ONCE_BIO);

	bio = bio_alloc(GFP_NOIO, nr_pages);

	if (bio == NULL) {
		kgsl_trace_printk("bio alloc failed, nr:%llu", nr);
		set_page_dirty(page);
		unlock_page(page);
		return -ENOMEM;
	}

	__SetPageLocked(page);
	entry = make_kgsl_entry(page, offset);
	set_page_private(page, entry.val);
	bio->bi_iter.bi_sector = kgsl_map_swap_page(page, nr_pages, &bdev);
	bio_set_dev(bio, bdev);
	bio->bi_iter.bi_sector <<= PAGE_SHIFT - 9;
	bio->bi_end_io = kgsl_end_swap_bio;

	*out = bio;

	return nr_pages;
}

static void kgsl_submit_bio_wait(struct page *page, struct bio *bio, int write)
{
	DECLARE_COMPLETION_ONSTACK(done);

	u64 submit_ret;
	struct writeback_control wbc = {
		.sync_mode = WB_SYNC_NONE,
	};

	if (write)
		bio->bi_opf = REQ_OP_WRITE | REQ_SWAP | wbc_to_write_flags(&wbc);
	else
		bio->bi_opf = REQ_OP_READ;
	bio->bi_private = &done;
	bio_associate_blkcg_from_page(bio, page);
	//count_swpout_vm_event(page);
	//count_vm_events(STORAGE_SWAP_OUT, hpage_nr_pages(page));
	if (write)
		set_page_writeback(page);
	else
	bio_get(bio);
	unlock_page(page);
	submit_ret = submit_bio(bio);
	bio_count++;
#if 0
	kgsl_trace_printk("submit_bio:%u, bi_size:%u, page:%p, head page:%p, result:%d",
			submit_ret, bio->bi_iter.bi_size, page, compound_head(page),
		blk_status_to_errno(bio->bi_status));
#endif
	wait_for_completion_io(&done);
	if (!write)
	bio_put(bio);
}

#if SUBMIT_BATCH
static int is_extent_tail(struct page* page, u64 offset)
{
	swp_entry_t entry;
	struct swap_extent *se;
	struct swap_info_struct *sis;

	__SetPageLocked(page);

	entry = make_kgsl_entry(page, 0);
	sis = swp_swap_info(entry);
	se = sis->curr_swap_extent;
#if 0
	kgsl_trace_printk("start_page:%llu, nr_pages:%llu, offset:%lu, ret:%d",
			se->start_page, se->nr_pages, offset,
			se->start_page + se->nr_pages < offset);
#endif
	return se->start_page + se->nr_pages < offset;
}

static int pageout(struct page *start, struct address_space *mapping,
		int nr, struct sg_table *sgt)
{
	int i, j;
	struct bio *bio;
	struct page *page, *pg;
	struct scatterlist *sg;
	u64 submitted_nr = 0, nr_pages;

	if (sgt) {
	kgsl_get_bio(start, kgsl_page_offset, nr, &bio);
		for_each_sg(sgt->sgl, sg, sgt->nents, i) {
			page = sg_page(sg);
			for (j = 0; j < sg->length >> PAGE_SHIFT; j++) {
				pg = nth_page(page, j);
			    if (is_extent_tail(start, kgsl_page_offset)
						|| !bio_add_page(bio, pg, PAGE_SIZE, 0)) {
					kgsl_trace_printk("bio full");
					kgsl_submit_bio_wait(start, bio, 1);
					kgsl_get_bio(pg, kgsl_page_offset, nr, &bio);
					// what to do when swapfile is full
					bio_add_page(bio, pg, PAGE_SIZE, 0);
					start = pg;
			    }
				submitted_nr++;
				kgsl_page_offset++;
			}
			kgsl_submit_bio_wait(start, bio, 1);
		}
	} else {
		unsigned int added_nr;
		page = start;
retry:
	nr_pages = kgsl_get_bio(page, kgsl_page_offset, nr, &bio);

		for (added_nr = 0, i = 0; i < nr_pages; i++) {
			if (is_extent_tail(start, kgsl_page_offset)
					|| !bio_add_page(bio, page + i, PAGE_SIZE, 0)) {
				kgsl_trace_printk("bio full");
				break;
			}
			submitted_nr++;
			kgsl_page_offset++;
			added_nr++;
		}
		//VM_BUG_ON(bio->bi_iter.bi_size != PAGE_SIZE * (i + 1));
		kgsl_submit_bio_wait(page, bio, 1);

		if (nr > added_nr) {
			nr -= added_nr;
			page += added_nr; // wrong addr
			goto retry;
		}
	}
	return submitted_nr;
}

#else // SUBMIT_BATCH

static u64 pageout_one(struct page *page)
{
	struct bio *bio;

#ifdef DUMP_PAGE
	kgsl_dump_page(page, kgsl_page_offset);
#endif
	kgsl_get_bio(page, kgsl_page_offset, 1, &bio);
	bio_add_page(bio, page, PAGE_SIZE, 0);
	kgsl_submit_bio_wait(page, bio, 1);
	return kgsl_page_offset++;
}
#endif // SUBMIT_BATCH
#endif // USE_SWAP_FILE

#define SKIP_SWAP_CACHE		1
/*static int
__add_to_swap(struct page *page, int nr, u64 *offset)
{
	int ret = 0;
	struct address_space *mapping;
	swp_entry_t entry;

	if (NULL == page) {
		kgsl_trace_printk("page is NULL!");
		return -1;
	}

	__SetPageLocked(page);
	__SetPageSwapBacked(page);

	// In this function, get the swap entry,
	// used to generate mapping next.
#if SKIP_SWAP_CACHE
	entry = get_swap_page(page, true);
	if (!entry.val) {
#else
	if (!add_to_swap(page, true)) {
#endif
		kgsl_trace_printk("add_to_swap FAILED!");
		show_swap_cache_info();
	ret = -1;
	goto out;
	}

	if (offset) {
#if USE_SWAP_FILE
		struct writeback_control wbc = {
			.sync_mode = WB_SYNC_NONE,
			.nr_to_write = SWAP_CLUSTER_MAX,
			.range_start = 0,
			.range_end = LLONG_MAX,
			.for_reclaim = 1,
			.for_compound = 1, // marked as compound page
		};
#if SKIP_SWAP_CACHE
	set_page_private(page, entry.val);
#else //SKIP_SWAP_CACHE
	entry.val = page_private(page);
#endif //SKIP_SWAP_CACHE
	mapping = swap_address_space(entry);
	if (mapping && mapping->a_ops->writepage) {
	ret = mapping->a_ops->writepage(page, &wbc);
		if (ret) {
			kgsl_trace_printk("pageout err:%d", ret);
		} else {
			*offset = entry.val;
		}
	} else {
		kgsl_trace_printk("mapping or ops is NULL");
		}
#else //USE_SWAP_FILE
	*offset = pageout_one(page);
#endif //USE_SWAP_FILE
	}

out:
	__ClearPageSwapBacked(page);
	__ClearPageLocked(page);

	return ret;
}*/


#if IMPORTED_MEM_SWAP
static int imported_add_to_swap(struct kgsl_mem_entry *entry)
{
	struct page *page;
	int i, j, submit_nr = 0;
	struct scatterlist *sg;
	u64 offset = 0;
	struct dma_buf *dmabuf = kgsl_get_dma_buf(entry);

	if (entry->memdesc.sgt == NULL)
		return -1;
	for_each_sg(entry->memdesc.sgt->sgl, sg, entry->memdesc.sgt->nents, i) {
	int success = 1, nr = 0;
	if (sg->offset)
			kgsl_trace_printk("catch non-zero offset of scatterlist, %u", sg->offset);
		page = nth_page(sg_page(sg), sg->offset);
	if (__add_to_swap(page, 1, &offset) < 0)
		continue;
		// save slot to page_link
		for (j = 1; j < sg->length >> PAGE_SHIFT; j++) {
			page = nth_page(page, j);
			if (__add_to_swap(page, 1, NULL) < 0) {
			success = 0;
				break;
		}
			nr++;
		}
	if (success) {
	sg->page_link = offset << 2;
	nr++;
		submit_nr += nr;
		atomic_set(&entry->memdesc.swap->swapped, 1);
	}
	}

	if (dmabuf->swap_ops && dmabuf->swap_ops->swap_available(dmabuf))
	dmabuf->swap_ops->swap_free(dmabuf);

	return submit_nr;
}
#endif // IMPORTED_MEM_SWAP

static void unmap_all_vmas(struct kgsl_process_private *priv)
{
	struct vm_area_struct *vma;
	struct kgsl_mem_entry *entry;
	struct kgsl_process_swap *proc_swap = priv->swap;

	i_mmap_lock_write(proc_swap->mapping);
	vma_interval_tree_foreach(vma, &proc_swap->mapping->i_mmap,
			0, ULONG_MAX) {
		entry = vma->vm_private_data;
	
		if (!entry || entry->priv != priv)
			continue;
	
		if (atomic_read(&entry->memdesc.swap->swapped)) {
			unmap_mapping_range_vma(vma, vma->vm_start,
				    vma->vm_end, NULL);
		}
	}
	i_mmap_unlock_write(proc_swap->mapping);
}

static inline bool is_allow_swap(struct kgsl_memdesc* memdesc)
{
	unsigned int type = MEMFLAGS(memdesc->flags,
			KGSL_MEMTYPE_MASK, KGSL_MEMTYPE_SHIFT);
	return type == KGSL_MEMTYPE_TEXTURE || type == KGSL_MEMTYPE_VK_DEVICEMEMORY;
}

int kgsl_readpage(struct page *page, u64 offset)
{
	int ret = 0;
#if USE_SWAP_FILE
	swp_entry_t entry;

	entry.val = offset;
	set_page_private(page, offset); // save offset to page private,
			                    // as page index for swap_readpage
	ret = swap_readpage(page, true);
	if (ret)
	kgsl_trace_printk("read page failed, %p");
#else //USE_SWAP_FILE
	struct bio *bio;

	kgsl_get_bio(page, offset, 1, &bio);
	if (bio == NULL) {
	unlock_page(page);
	kgsl_trace_printk("read page failed, %p", page);
		return -ENOMEM;
	}
	bio_add_page(bio, page, PAGE_SIZE, 0);
	kgsl_submit_bio_wait(page, bio, 0);
#endif //USE_SWAP_FILE
#ifdef DUMP_PAGE
	kgsl_dump_page(page, offset);
#endif
	return ret;
}
EXPORT_SYMBOL(kgsl_readpage);


#if IMPORTED_MEM_SWAP
static void sg_migrate(struct sg_table *sgt_src, struct sg_table *sgt_dst)
{
	struct sg_page_iter sg_iter_dst;
	struct page *page_src, *page_dst;
	struct scatterlist *sg;
	u64 offset;
	int i;

	__sg_page_iter_start(&sg_iter_dst, sgt_dst->sgl, sgt_dst->nents, 0);
	for_each_sg(sgt_src->sgl, sg, sgt_src->nents, i) {
	int sg_offset, end_offset = sg->length >> PAGE_SHIFT;
	page_src = sg_page(sg);
	offset = (unsigned long)page_src >> 2;
	for (sg_offset = 0; sg_offset < end_offset; sg_offset++, offset++) {
		page_dst = sg_page_iter_page(&sg_iter_dst);

		kgsl_readpage(page_dst, offset);

		__sg_page_iter_next(&sg_iter_dst);
	}
	}
}

static long imported_readpage(struct kgsl_mem_entry *entry)
{
	struct dma_buf *dmabuf = kgsl_get_dma_buf(entry);
	struct sg_table *sg_table;

	if (dmabuf->swap_ops && dmabuf->swap_ops->swap_available(dmabuf))
	sg_table = dmabuf->swap_ops->swap_realloc(dmabuf);

	if (sg_table == NULL)
	return -ENOMEM;

	sg_migrate(entry->memdesc.sgt, sg_table);

	entry->memdesc.sgt = sg_table;

	return 0;
}
#endif

struct page **alloc_pages_gpumem(struct kgsl_memdesc *memdesc)
{
	unsigned int align, pcount = 0, page_size, len_alloc;
	struct page **pages = kvcalloc(memdesc->page_count, sizeof(*pages), GFP_KERNEL);
	uint64_t size = memdesc->size;
	size_t len = size;

	align = (memdesc->flags & KGSL_MEMALIGN_MASK) >> KGSL_MEMALIGN_SHIFT;
	page_size = kgsl_get_page_size(size, align);
	len_alloc = PAGE_ALIGN(size) >> PAGE_SHIFT;

	while (len > 0) {
		int page_count;

retry:
		page_count = kgsl_pool_alloc_page(&page_size,
					pages + pcount,
					len_alloc - pcount,
					&align);
	if (page_count == -EAGAIN)
		goto retry;

		pcount += page_count;
		len -= page_size;

		/* Get the needed page size for the next iteration */
		page_size = kgsl_get_page_size(len, align);
	}
	// ignore secure

	return pages;
}
EXPORT_SYMBOL(alloc_pages_gpumem);

int kgsl_swap_out(struct task_struct* task)
{
	int ret = 0, id;
    unsigned long long pageout_duration = 0, entire_duration = 0;
	struct kgsl_mem_entry *entry = NULL;
	struct kgsl_memdesc *memdesc = NULL;
	struct kgsl_memdesc_swap *swap = NULL;
	struct kgsl_process_private *priv = kgsl_process_private_find(task->pid);
	struct kgsl_process_swap *proc_swap = NULL;
	loff_t offset = 0;
	u64 page_count = 0;
    ktime_t entire_start, entire_end, pageout_start, pageout_end;
	LIST_HEAD(swap_mem_entries);

	kgsl_log("%s[%d] swapping out", task->comm, task->pid);

	trace_kgsl_swap_out(task);

	if (!priv) {
		kgsl_log("%s[%d] priv is NULL", task->comm, task->pid);
		goto done;
	}

	proc_swap = priv->swap;
	if (!proc_swap || !proc_swap->ops->open_file
			|| proc_swap->ops->open_file(proc_swap, proc_swap->pid)) {
		kgsl_log("create priv swapfile failed");
		goto done;
	}

	SWAP_STATE_LOCK(&proc_swap->swap_state_lock);
	if (is_proc_swap_state(&proc_swap->swap_state) || !cgroup_freezing(task)) {
		kgsl_log("%s[%d] is swapping, state[%d], freeze[%d]", task->comm,
			task->pid, atomic_read(&proc_swap->swap_state), cgroup_freezing(task));
		SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);
		goto done;
	}
	atomic_set(&proc_swap->swap_state, PROCESS_SWAPSTATE_SWAPOUT);

	current->flags |= PF_SWAPWRITE;

	spin_lock(&priv->mem_lock);
	idr_for_each_entry(&priv->mem_idr, entry, id) {
		if (kgsl_mem_entry_get(entry) == 0)
			continue;

		if (entry->pending_free || kgsl_memdesc_is_secured(&entry->memdesc)
				|| kgsl_memdesc_is_global(&entry->memdesc)
				|| atomic_read(&entry->memdesc.swap->swapped)
				|| !is_allow_swap(&entry->memdesc)
				|| !(entry->memdesc.swap->ops
					&& entry->memdesc.swap->ops->unmap_iova_and_kern)) {
			kgsl_mem_entry_put_deferred(entry);
			continue;
		}

		list_add(&entry->swapout_node, &swap_mem_entries);
	}
	spin_unlock(&priv->mem_lock);

	if (proc_swapin(&proc_swap->swap_state) || !cgroup_freezing(task)) {
		kgsl_log("%s[%d] is swapping, state[%d], freeze[%d]", task->comm, task->pid,
				atomic_read(&proc_swap->swap_state), cgroup_freezing(task));
		SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);
		goto done;
	}
	SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);

	list_for_each_entry(entry, &swap_mem_entries, swapout_node) {
		ret = 0;
		memdesc = &entry->memdesc;
		if (memdesc->page_count) {
			ret = memdesc->swap->ops->unmap_iova_and_kern(memdesc, proc_swap);
		} else {
#if IMPORTED_MEM_SWAP
			ret = imported_add_to_swap(entry);
#endif
		}

		if (ret > KGSL_SWAP_OK) {
			page_count += ret;
		}
	}

	SWAP_STATE_LOCK(&proc_swap->swap_state_lock);
	if (proc_swapout(&proc_swap->swap_state)) {
		unmap_all_vmas(priv);
		SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);
	} else {
		SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);
		goto done;
	}

	kgsl_log("%s[%d] swapping pages: %luM", task->comm, task->pid,
            page_count * PAGE_SIZE / 1024 / 1024);

	//stat time
	entire_start = ktime_get();

	// swap out and release abandoned pages
    page_count = 0;
	list_for_each_entry(entry, &swap_mem_entries, swapout_node) {
		memdesc = &entry->memdesc;
		swap = memdesc->swap;

		SWAP_STATE_LOCK(&proc_swap->swap_state_lock);
		if (!proc_swapout(&proc_swap->swap_state)) {
			SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);
			kgsl_log("%s[%d] swapout aborted, memdesc->pages:%p, count:%u", task->comm, task->pid,
						memdesc->pages, memdesc->page_count);
			goto done;
		}
		SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);

		mutex_lock(&swap->lock);
		if (!atomic_read(&swap->swapped) || /*TODO: think about sgt*/ !memdesc->pages) {
			mutex_unlock(&swap->lock);
			continue;
		}

		// Two steps to finish swapout:
		// 1) write pages to swapfile;
		if (memdesc->page_count)
			page_count += memdesc->page_count;

		pageout_start = ktime_get();
		if (swap->ops->pageout_locked != NULL &&
				swap->ops->pageout_locked(memdesc, proc_swap, &offset)
				== PAGE_SUCCESS) {
			// stat time
			pageout_end = ktime_get();
			pageout_duration += (unsigned long long)ktime_ms_delta(
					pageout_end, pageout_start);
			mutex_unlock(&swap->lock);
		} else {
			// free swp_pages
			if (swap->ops->release)
				swap->ops->release(memdesc);

			//unused abandoned
			/*if (memdesc->page_count) {
				kvfree(memdesc->pages);
			    // recovery original pages
			    memdesc->pages = swap->abandoned;
			    swap->abandoned = NULL;
			}*/

			atomic_set(&swap->swapped, 0);
			mutex_unlock(&swap->lock);
			goto done;
		}
	}

done:
	list_for_each_entry(entry, &swap_mem_entries, swapout_node) {
		kgsl_mem_entry_put_deferred(entry);
	}
	kgsl_process_private_put(priv);

	// stat time
    entire_end = ktime_get();
    entire_duration = (unsigned long long)ktime_ms_delta(entire_end, entire_start);

	kgsl_log("%s[%d] swapped out, %lluM, t:%llums/%llums",
		task->comm, task->pid, offset / 1024 / 1024,
		pageout_duration, entire_duration);

	return ret;
}

int kgsl_swap_in(struct task_struct* task)
{
	int id;
	int abort_out = 0;
	long ret = 0;
	struct kgsl_mem_entry *entry = NULL;
	struct kgsl_memdesc *memdesc = NULL;
	struct kgsl_memdesc_swap *swap = NULL;
	struct kgsl_process_private *priv = kgsl_process_private_find(task->pid);
	struct kgsl_process_swap *proc_swap = NULL;
	u64 submitted_nr = 0;
	u64 page_count = 0;
	LIST_HEAD(swap_mem_entries);

	kgsl_log("%s[%d] swapping in", task->comm, task->pid);

	trace_kgsl_swap_in(task);
	if (!priv) {
		kgsl_log("%s[%d] priv is NULL", task->comm, task->pid);
		goto exit;
	}

	proc_swap = priv->swap;

	SWAP_STATE_LOCK(&proc_swap->swap_state_lock);
	if (proc_swapin(&proc_swap->swap_state)) {
		kgsl_log("%s %s[%d] has swapped in\n", __func__, task->comm, task->pid);
		goto done;
	}
	atomic_set(&proc_swap->swap_state, PROCESS_SWAPSTATE_SWAPIN);

	spin_lock(&priv->mem_lock);
	idr_for_each_entry(&priv->mem_idr, entry, id) {
		if (kgsl_mem_entry_get(entry) == 0)
			continue;

		swap = entry->memdesc.swap;
		if (!swap || !swap->ops || !swap->ops->readpage_locked
				|| !atomic_read(&swap->swapped)) {
			kgsl_mem_entry_put_deferred(entry);
			continue;
		}

		list_add(&entry->swapin_node, &swap_mem_entries);
		page_count += entry->memdesc.page_count;
	}
	spin_unlock(&priv->mem_lock);

	kgsl_log("%s[%d] swapping pages: %luM", task->comm, task->pid,
			page_count * PAGE_SIZE / 1024 / 1024);

	list_for_each_entry(entry, &swap_mem_entries, swapin_node) {
		memdesc = &entry->memdesc;
		swap = memdesc->swap;
		ret = 0;

		// find swap and read back
		mutex_lock(&swap->lock);
		if (!atomic_read(&swap->swapped)) {
			mutex_unlock(&swap->lock);
			continue;
		}

		if (memdesc->page_count) {
			ret = swap->ops->readpage_locked(memdesc, proc_swap);
			if (!ret && !abort_out) {
				kgsl_log("%s[%d] swapin abort out, memdesc->pages:%p, count:%u, swapped:%d",
						task->comm, task->pid,
						memdesc->pages, memdesc->page_count, atomic_read(&swap->swapped));
				abort_out = 1;
			}
		} else {
#if IMPORTED_MEM_SWAP
			ret = imported_readpage(entry);
#endif
		}

		if (ret >= KGSL_SWAP_OK) {
			submitted_nr += ret;
		    atomic_set(&swap->swapped, 0);
        }
		mutex_unlock(&swap->lock);

        if (ret < KGSL_SWAP_OK)
			goto done;
    }

	atomic_set(&proc_swap->swap_state, PROCESS_SWAPSTATE_NONE);

done:
	SWAP_STATE_UNLOCK(&proc_swap->swap_state_lock);

exit:
	list_for_each_entry(entry, &swap_mem_entries, swapin_node) {
		kgsl_mem_entry_put_deferred(entry);
	}
    kgsl_process_private_put(priv);

    if (ret < 0) {
        kgsl_log("%s[%d] swapped in failed, err:%d", task->comm, task->pid, ret);
	} else {
        kgsl_log("%s[%d] swapped in, %luM", task->comm, task->pid, submitted_nr / 1024 / 1024);
	}

	return ret;
}

int kgsl_swap_debug(struct task_struct* task)
{
	return 0;
}
//@}
