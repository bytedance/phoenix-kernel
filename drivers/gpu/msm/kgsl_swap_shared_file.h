// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

//Smt: [CONFIG_GRAPHIC_SWAP] {@
#ifndef _LINUX_KGSL_SWAP_SHARED_FILE_H
#define _LINUX_KGSL_SWAP_SHARED_FILE_H

#include <linux/types.h>
#include <linux/kgsl_swap.h>

#include "kgsl.h"
#include "kgsl_device.h"

int gpumem_pageout_shared_locked(struct kgsl_memdesc *memdesc,
		struct kgsl_process_swap *proc_swap, loff_t *offset);
int gpumem_unmap_iova_and_kern_shared(struct kgsl_memdesc *memdesc,
		struct kgsl_process_swap *swap);
long gpumem_readpage_shared_locked(struct kgsl_memdesc *memdesc,
		struct kgsl_process_swap *swap);
void gpumem_swap_release(struct kgsl_memdesc *memdesc);

#endif // _LINUX_KGSL_SWAP_SHARED_FILE_H
//@}
