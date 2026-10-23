// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

//Smt: [CONFIG_GRAPHIC_SWAP] {@
#ifndef _LINUX_KGSL_SWAP_PRIV_FILE_H
#define _LINUX_KGSL_SWAP_PRIV_FILE_H

#include <linux/types.h>
#include <linux/kgsl_swap.h>

#include "kgsl.h"
#include "kgsl_device.h"

int kgsl_swap_open_swapfile(struct kgsl_process_swap *proc_swap, pid_t pid);
int kgsl_swap_unlink_swapfile(struct kgsl_process_swap *proc_swap);
int gpumem_unmap_iova_and_kern_priv(struct kgsl_memdesc *memdesc,
        struct kgsl_process_swap *proc_swap);
int gpumem_pageout_priv_locked(struct kgsl_memdesc *memdesc,
		struct kgsl_process_swap *proc_swap, loff_t *offset);
long gpumem_readpage_priv_locked(struct kgsl_memdesc *memdesc,
        struct kgsl_process_swap *proc_swap);

#endif // _LINUX_KGSL_SWAP_PRIV_FILE_H
//@}
