// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/file.h>
#include <linux/sync_file.h>
#include <uapi/linux/sync_file.h>

#include "adreno.h"
#include "kgsl_device.h"
#include "kgsl_sync.h"
#include "adreno_trace.h"
#include "kgsl_dynamic_prio.h"

/*
 * dummy syncsource for dma-fences used internally
 * */
static struct kgsl_syncsource kgsl_barriers = {
	.refcount = KREF_INIT(1),
	.name = "kgsl-syncsource-barriers",
	.child_list_head = LIST_HEAD_INIT(kgsl_barriers.child_list_head),
	.lock = __SPIN_LOCK_UNLOCKED(kgsl_barriers.lock),
};

/*
 * fd represents 1:1 mapping (fd <==> file <==> fence)
 *  1) manually signal fd to trigger fence
 *  2) manually closes fd to release fence, no other reference to fence except this fd
 * */
int kgsl_ctx_barrier(struct kgsl_device *kgsl_dev)
{
	struct kgsl_syncsource_fence *sfence = NULL;
	struct sync_file *sync_file = NULL;
	int ret = -EINVAL;

	sfence = kzalloc(sizeof(*sfence), GFP_KERNEL);
	if (!sfence)
		return -ENOMEM;

	kref_get(&kgsl_barriers.refcount);
	sfence->parent = &kgsl_barriers;
	/* Use a new fence context for each fence */
	dma_fence_init(&sfence->fence, &kgsl_syncsource_fence_ops,
		       &sfence->parent->lock, dma_fence_context_alloc(1), 1);

	sync_file = sync_file_create(&sfence->fence);
	if (!sync_file) {
		dev_err(kgsl_dev->dev,  "Create sync_file failed\n");
		ret = -ENOMEM;
		goto out;
	}

	ret = get_unused_fd_flags(0);
	if (ret < 0) {
		ret = -EBADF;
		goto out;
	}
	fd_install(ret, sync_file->file);

	spin_lock(&sfence->parent->lock);
	list_add_tail(&sfence->child_list, &sfence->parent->child_list_head);
	spin_unlock(&sfence->parent->lock);

out:
	dma_fence_put(&sfence->fence);
	if (ret < 0 && sync_file)
		fput(sync_file->file);

	return ret;
}

/*
 * caller should acquire a extra reference to (ctx) before enter (kgsl_set_prio)
 * caller should release a extra reference to (ctx) after  exit  (kgsl_set_prio)
 * */
int kgsl_set_prio(struct adreno_context *ctx, uint32_t prio)
{
	struct kgsl_device *kgsl_dev = ctx->base.device;
	struct adreno_device *dev = ADRENO_DEVICE(kgsl_dev);
	struct adreno_dispatcher *dsp = &dev->dispatcher;
	struct dma_fence *fence;
	struct kgsl_drawobj_sync *obj;
	struct kgsl_cmd_syncpoint_timestamp trigger;
	struct kgsl_cmd_syncpoint_fence barrier = { .fd = -1, };
	int ret = -ENODEV;

	if ((!ctx) || (ret = _check_context_state(&ctx->base)))
		return ret;

	/*
	 *  would attach 2 fence to this syncobj :
	 *    1) barrier : signaled manually in this context, use this to prevent dispatcher
	 *    from issuing more drawobj to old rb0, to get a stable timestamp,
	 *    2) trigger : signaled automatically on timestamp, use this to prevent dispatcher
	 *    from issuing more drawobj to new rb0, to serialize execution inspite of preemotion,
	 * */
	obj = kgsl_drawobj_sync_create(kgsl_dev, &ctx->base);
	if (IS_ERR(obj))
		return PTR_ERR(obj);
	obj->synclist = kcalloc(2, sizeof(struct kgsl_drawobj_sync_event), GFP_KERNEL);
	if (!obj->synclist) {
		ret = -ENOMEM;
		goto out;
	}

	/*
	 * barrier would acquire a extra reference to syncobj, and release after being triggered
	 * */
	ret = kgsl_ctx_barrier(kgsl_dev);
	if (ret < 0)
		goto out;

	barrier.fd = ret;
	ret = drawobj_add_sync_fence(kgsl_dev, obj, &barrier);
	if (ret)
		goto out;

	/*
	 * wait until queue has space to insert the syncobj at head, to prevent dispatcher
	 * from issuing more drawobj to old rb0
	 * */
	rt_mutex_lock(&dsp->rt_mutex);
	spin_lock(&ctx->lock);
	while (ctx->queued >= ADRENO_CONTEXT_DRAWQUEUE_SIZE -1) {
		trace_adreno_drawctxt_sleep(ctx);

		spin_unlock(&ctx->lock);
		rt_mutex_unlock(&dsp->rt_mutex);
		ret = wait_event_interruptible_timeout(ctx->wq,
						       _check_context_queue(ctx),
						       msecs_to_jiffies(_context_queue_wait));
		if (ret <= 0)
			goto out;

		rt_mutex_lock(&dsp->rt_mutex);
		spin_lock(&ctx->lock);
	}

	ret = _check_context_state(&ctx->base);
	if (!ret){
		kref_get(&obj->base.refcount);
		ctx->queued++;
		ctx->drawqueue_head = ctx->drawqueue_head == 0 ?
					      (ADRENO_CONTEXT_DRAWQUEUE_SIZE - 1) :
					      (ctx->drawqueue_head - 1);
		ctx->drawqueue[ctx->drawqueue_head] = &obj->base;
	}

	spin_unlock(&ctx->lock);
	rt_mutex_unlock(&dsp->rt_mutex);

	/*
	 * now the timestamp is stable, since the just inserted syncobj would block dispatcher
	 * from issuing more drawobj to old rb0.
	 * */
	if (!ret){
		trigger.context_id = ctx->base.id;
		trigger.timestamp = ctx->submitted_timestamp;
		ret = drawobj_add_sync_timestamp(kgsl_dev, obj, &trigger);
		if (ret)
			goto out;
	}

	/*
	 * only requeue context when it has queued to the pending list :
	 *    1) ctx has no pending drawobj, except the just added syncobj : glFlush would queue
	 *    2) ctx has pending drawobj, but is concurrently dequeued by dispatcher : dispatcher would requeue
	 * */
	spin_lock(&dsp->plist_lock);
	ctx->base.flags &= (~KGSL_CONTEXT_PRIORITY_MASK);
	ctx->base.flags |= ((prio & (KGSL_CONTEXT_PRIORITY_MASK >> KGSL_CONTEXT_PRIORITY_SHIFT))
			    << KGSL_CONTEXT_PRIORITY_SHIFT);

	/* update prio now */
	_set_context_priority(ctx);
	ctx->rb = adreno_ctx_get_rb(dev, ctx);
	ctx->pending.prio = ctx->base.priority;

	/* update plist */
	if (!plist_node_empty(&ctx->pending)){
		plist_del(&ctx->pending, &dsp->pending);
		plist_add(&ctx->pending, &dsp->pending);
	}
	spin_unlock(&dsp->plist_lock);

out:
	if (barrier.fd >= 0) {
		fence = sync_file_get_fence(barrier.fd);
		kgsl_syncsource_signal(&kgsl_barriers, fence);
		dma_fence_put(fence);
		__close_fd(current->files, barrier.fd);
	}
	kgsl_drawobj_put(&obj->base);

	return ret;
}

long kgsl_ioctl_ctxprio_shift(struct kgsl_device_private *dev_priv, unsigned int cmd, void *data)
{
	struct kgsl_device *device = dev_priv->device;
	struct kgsl_gpu_prio_shift *param = data;
	struct kgsl_process_private *private;
	struct adreno_context *drawctxt;
	struct kgsl_context *context;
	int got_ctx = 0;
	int next = 0;
	int pid = param->pid;
	int prio = param->prio;
	long ret = 0;

	/* 0x4 ~ 0xF is available prio for apps */
	if (prio < KGSL_CONTEXT_PRIORITY_HIGH ||
	    prio > (KGSL_CONTEXT_PRIORITY_MASK >> KGSL_CONTEXT_PRIORITY_SHIFT)) {
		pr_err_ratelimited("kgsl: 0x%x is a illegal gpu prio\n", prio);
		return -EINVAL;
	}

	/* Get process_priv by pid */
	private = kgsl_process_private_find(pid);
	if (!private) {
		pr_err_ratelimited("kgsl: %d is a illegal gpu render pid\n", pid);
		return -ESRCH;
	}

	/* lock the dynamic_prio in case creating a new context in another thread */
	mutex_lock(&private->dprio_lock);

	/* Operate every context now */
	while (1) {
		read_lock(&device->context_lock);
		context = idr_get_next(&device->context_idr, &next);

		if (!context) {
			read_unlock(&device->context_lock);
			break;
		} else if (context->proc_priv == private) {
			/* not allowed to shift runtime's prio */
			if (unlikely(is_runtime_context(context))) {
				read_unlock(&device->context_lock);
				pr_err_ratelimited("kgsl: illegal gpu prio for runtime\n");
				ret = -EPERM;
				break;
			}
			/* get context ref */
			got_ctx = _kgsl_context_get(context);
		}
		read_unlock(&device->context_lock);

		if (got_ctx) {
			drawctxt = ADRENO_CONTEXT(context);
			/* shift core */
			kgsl_set_prio(drawctxt, prio);
			kgsl_context_put(context);
			got_ctx = 0;
		}
		next++;
	}

	if (likely(!ret)) {
		pr_info_ratelimited(
			"kgsl: shifted render process prio of %s(%d) to %d\n",
			private->comm, pid_nr(private->pid), prio);
		/* Set prio for the new context of process later */
		private->dynamic_prio = prio;
	}

	mutex_unlock(&private->dprio_lock);
	kgsl_process_private_put(private);

	return ret;
}