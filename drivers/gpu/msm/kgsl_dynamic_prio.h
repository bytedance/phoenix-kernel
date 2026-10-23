// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __KGSL_DYNAMIC_PRIO_H
#define __KGSL_DYNAMIC_PRIO_H

int drawobj_add_sync_fence(struct kgsl_device *device,
			   struct kgsl_drawobj_sync *syncobj, void *priv);
int _check_context_state(struct kgsl_context *context);
int kgsl_syncsource_signal(struct kgsl_syncsource *syncsource,
			   struct dma_fence *fence);
int _check_context_queue(struct adreno_context *drawctxt);
int drawobj_add_sync_timestamp(struct kgsl_device *device,
			       struct kgsl_drawobj_sync *syncobj, void *priv);
void _set_context_priority(struct adreno_context *drawctxt);
int __close_fd(struct files_struct *files,
	       unsigned int fd);
struct kgsl_process_private *kgsl_process_private_find(pid_t pid);

extern const struct dma_fence_ops kgsl_syncsource_fence_ops;
extern unsigned int _context_queue_wait;

#endif /* __KGSL_DYNAMIC_PRIO_H */