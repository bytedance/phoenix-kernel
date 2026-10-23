/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2011-2021, The Linux Foundation. All rights reserved.
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

//Smt: [CONFIG_GRAPHIC_SWAP] {@
#if !defined(_KGSL_SWAP_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _KGSL_SWAP_TRACE_H

#undef TRACE_SYSTEM
#define TRACE_SYSTEM kgsl
#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE kgsl_swap_trace

#include <linux/tracepoint.h>
#include <linux/sched.h>


TRACE_EVENT(kgsl_swap_out,
	TP_PROTO(struct task_struct *task),
	TP_ARGS(task),
	TP_STRUCT__entry(
		__string(comm, task->comm)
		__field(pid_t, pid)
	),
	TP_fast_assign(
		__assign_str(comm, task->comm);
		__entry->pid = task->pid;
	),
	TP_printk(
		"task_name=%s task_id=%u",
		__get_str(comm),
		__entry->pid
	)
);

TRACE_EVENT(kgsl_swap_in,
	TP_PROTO(struct task_struct *task),
	TP_ARGS(task),
	TP_STRUCT__entry(
		__string(comm, task->comm)
		__field(pid_t, pid)
	),
	TP_fast_assign(
		__assign_str(comm, task->comm);
		__entry->pid = task->pid;
	),
	TP_printk(
		"task_name=%s task_id=%u",
		__get_str(comm),
		__entry->pid
	)
);

TRACE_EVENT(kgsl_pageout_enter,
	TP_PROTO(struct kgsl_memdesc *memdesc),
	TP_ARGS(memdesc),
	TP_STRUCT__entry(
		__field(uint64_t, gpuaddr)
		__field(unsigned int, page_count)
	),
	TP_fast_assign(
		__entry->gpuaddr = memdesc->gpuaddr;
		__entry->page_count = memdesc->page_count;
	),
	TP_printk(
		"gpuaddr=%lld page_count=%u",
		__entry->gpuaddr,
		__entry->page_count
	)
);

TRACE_EVENT(kgsl_pageout_exit,
	TP_PROTO(struct kgsl_memdesc *memdesc, int result),
	TP_ARGS(memdesc, result),
	TP_STRUCT__entry(
		__field(uint64_t, gpuaddr)
		__field(unsigned int, page_count)
		__field(int, result)
	),
	TP_fast_assign(
		__entry->gpuaddr = memdesc->gpuaddr;
		__entry->page_count = memdesc->page_count;
		__entry->result = result;
	),
	TP_printk(
		"gpuaddr=%lld page_count=%u, result=%d",
		__entry->gpuaddr,
		__entry->page_count,
        __entry->result
	)
);
#endif /* _KGSL_SWAP_TRACE_H */

/* This part must be outside protection */
#include <trace/define_trace.h>
//@}
