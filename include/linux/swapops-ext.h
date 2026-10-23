// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

//Smt: [CONFIG_GRAPHIC_SWAP] {@
#include <linux/mm_types.h>
#include <linux/page-flags.h>
#include <linux/swap.h>
#include <linux/swapops.h>

struct mem_swap_ops {
    int (*swap_out)(struct task_struct* task);
    int (*swap_in)(struct task_struct* task);
    int (*swap_debug)(struct task_struct* task);
};
extern struct mem_swap_ops *graphic_swap_ops;
//#ifdef CONFIG_KGSL_MEM_SWAP
static inline swp_entry_t make_kgsl_entry(struct page *page, unsigned int offset)
{
	BUG_ON(!PageLocked(compound_head(page)));

	return swp_entry(2, offset);
}
//#else
//#define make_kgsl_entry(page, write) swp_entry(0, 0);
//#endif
//@}
