// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

/* bytedance */
//Smt: [CONFIG_GRAPHIC_SWAP] {@
#ifndef _LINUX_KGSL_GRAPHIC_MEM_SWAP_H
#define _LINUX_KGSL_GRAPHIC_MEM_SWAP_H

#include <linux/types.h>
#include <linux/sched.h>

#define USE_SPINLOCK	0

#define kgsl_trace_printk(fmt, args...) \
		trace_printk("[%d] kgsl_swap: " fmt " \n", __LINE__,  ##args);

#define kgsl_log(fmt, args...) \
		printk("[%d] kgsl_swap: " fmt " \n", __LINE__,  ##args);

#if	USE_SPINLOCK
#define SWAP_STATE_LOCK(_lock)  \
	do {						\
		spin_lock((spinlock_t *)_lock);		\
	} while(0)

#define SWAP_STATE_UNLOCK(_lock)  \
	do {						\
		spin_unlock((spinlock_t *)_lock);		\
	} while(0)
#else
#define SWAP_STATE_LOCK(_lock)  \
	do {						\
		mutex_lock((struct mutex *)_lock);		\
	} while(0)
#define SWAP_STATE_UNLOCK(_lock)  \
	do {						\
		mutex_unlock((struct mutex *)_lock);		\
	} while(0)
#endif

#define PAGE_KEEP		0
#define PAGE_SUCCESS	1

/*
 * swap error code
 */
#define KGSL_SWAP_OK		0
#define KGSL_SWAP_ERROR_ABORT		1

/*
 * Indicate process current swapping state.
 */
#define PROCESS_SWAPSTATE_NONE		0
#define PROCESS_SWAPSTATE_SWAPOUT	1
#define PROCESS_SWAPSTATE_SWAPIN	2

struct kgsl_process_swap;

struct kgsl_process_swap_ops {
	int (*open_file)(struct kgsl_process_swap *proc_swap, pid_t pid);
	int (*unlink_file)(struct kgsl_process_swap *proc_swap);
};

/**
 * DON't use spinlock for swap_state_lock because cpu
 * stall happens when calling unmap_mapping_range_vma()
 */

struct kgsl_process_swap {
	struct address_space *mapping;

	pid_t pid;

	atomic_t swap_state;
#if USE_SPINLOCK
	spinlock_t swap_state_lock;
#else
	struct mutex swap_state_lock;
#endif

	struct kgsl_process_swap_ops *ops;

	struct file *swapfile;

    unsigned long offset;
};

static inline bool is_proc_swap_state(atomic_t *state)
{
	return atomic_read(state) != PROCESS_SWAPSTATE_NONE;
}

static inline bool proc_swapout(atomic_t *state)
{
	return atomic_read(state) == PROCESS_SWAPSTATE_SWAPOUT;
}

static inline bool proc_swapin(atomic_t *state)
{
	return atomic_read(state) == PROCESS_SWAPSTATE_SWAPIN;
}

extern void kgsl_swap_init(void);
extern int kgsl_swap_out(struct task_struct* target);
extern int kgsl_swap_in(struct task_struct* target);
extern int kgsl_swap_debug(struct task_struct* task);

#endif // _LINUX_KGSL_GRAPHIC_MEM_SWAP_H
//@}
