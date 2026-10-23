// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#if FEAT_ONEWAY_BINDER_STAT
typedef struct binder_oneway_stat {
	uint32_t from_pid;
	uint32_t from_tid;
	uint32_t size;
	int code;
	uint32_t count;
} ONEWAY_STAT;
#define STAT_BUFF_SIZE 4096
int binder_oneway_transact_stat(struct binder_proc *proc, int handle, uint32_t *ubuf)
{
	struct binder_proc *target_proc;
	struct binder_ref *ref;
	uint32_t ret = 0;
	struct rb_node *n;
	uint32_t r_count = 0;
	uint32_t r_exec_count = 0;
	uint32_t *uptr = (uint32_t *)ubuf;
	uint32_t *data = uptr+2;
	ONEWAY_STAT *stat_ptr = NULL;
	uint32_t buff_size = STAT_BUFF_SIZE - (1*sizeof(ONEWAY_STAT));
	uint32_t *un_exec_buff = kzalloc(STAT_BUFF_SIZE, GFP_KERNEL);
	if (!un_exec_buff) return -ENOMEM;
	stat_ptr = (ONEWAY_STAT *)(un_exec_buff);
	binder_proc_lock(proc);
	ref = binder_get_ref_olocked(proc, handle, false);
	if (!ref) goto error;
	binder_get_node_refs_for_txn(ref->node, &target_proc, &ret);
	binder_proc_unlock(proc);
	if (ret != 0) goto done;
	mutex_lock(&(target_proc->alloc.mutex));
	for (n = rb_first(&target_proc->alloc.allocated_buffers); n != NULL; n = rb_next(n)) {
		struct binder_buffer *buffer = rb_entry(n, struct binder_buffer, rb_node);
		if (buffer->async_transaction) {
			if (!buffer->transaction) {
				*data++ = buffer->from_pid;
				*data++ = buffer->from_tid;
				*data++ = buffer->exec_pid;
				*data++ = buffer->exec_tid;
				*data++ = buffer->code;
				*data++ = buffer->data_size;
				*data++ = (uint32_t) (get_jiffies_64() - buffer->begin_time) * 10;
				r_count++;
				r_exec_count++;
			} else {
				int i = 0;
				for (i = 0; ; i++) {
					ONEWAY_STAT *p = stat_ptr+i;
					int code = 0;
					if ((void *)p - (void *)un_exec_buff >= buff_size)
						break;
					code = buffer->transaction ? buffer->transaction->code :  -1;
					if (p->from_pid == 0 && p->from_tid == 0 && code >= 0) {
						p->from_pid = buffer->from_pid;
						p->from_tid = buffer->from_tid;
						p->size = buffer->data_size;
						p->code = code;
						p->count = 1;
						r_count++;
						break;
					} else if (p->from_pid == buffer->from_pid && p->from_tid == buffer->from_tid
						   && p->size == buffer->data_size && code == p->code) {
						p->count++;
						break;
					}
				}
			}
		}
	}
	{
		uint32_t i = 0;
		for (i = 0; i < (r_count - r_exec_count) * 5; i++) {
			if ((void *)data - (void *)uptr >= buff_size) {
				break;
			}
			*data++ = un_exec_buff[i];
		}
	}
	*uptr = r_count;
	*(uptr+1) = r_exec_count;
	mutex_unlock(&(target_proc->alloc.mutex));
	goto done;
error:
	ret = -EINVAL;
	binder_proc_unlock(proc);
done:
	kfree(un_exec_buff);
	return ret;
}
#endif
