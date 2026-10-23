// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2013-2020, The Linux Foundation. All rights reserved.
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#include <linux/atomic.h>
#include <linux/export.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/jiffies.h>
#include <linux/dma-mapping.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/sched/clock.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/atomic.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/io.h>
#include <linux/of_platform.h>
#include <asm-generic/sizes.h>
#include <asm/timex.h>
#include <asm/cacheflush.h>
#include <asm/thread_info.h>
#include <linux/irq.h>
#include <soc/qcom/minidump.h>
#define RTT_MAX_REG_COUNT      (0x1000)
#define RTT_INDEX_MASK         (0xfff)
#define TASK_SCHE_MAGIC        (0)
#define PID_PPID_GET(taskTCB)  ((((struct task_struct *)taskTCB)->pid & 0xffff)| \
                                 ((((struct task_struct *)taskTCB)->real_parent->pid & 0xffff)<< 16))

struct rtt_layout_s {
    u64 timestamp;
    u32 logtype;
    u32 reserv;
};
struct rtt_ctrl_s {
    u32 core;
    u32 max;
    u32 index;
    u32 enable;
    phys_addr_t phys;
    struct rtt_layout_s * layout;
};

static struct rtt_ctrl_s g_rtt_ctrl[NR_CPUS];

static inline u64 rtt_sche_clock(void)
{
    return sched_clock();
}

void rtt_irq_switch_hook(u32 dir, u32 newVec)
{
    int cpu = smp_processor_id();
    struct rtt_layout_s * layout = &g_rtt_ctrl[cpu].layout[g_rtt_ctrl[cpu].index];


    layout->logtype = dir << 16 | newVec;
    layout->timestamp = rtt_sche_clock();
    g_rtt_ctrl[cpu].index = (g_rtt_ctrl[cpu].index + 1) & RTT_INDEX_MASK;
    return;
}


void rtt_task_switch_callback(struct task_struct *old_tcb, struct task_struct *new_tcb)
{
    int cpu = smp_processor_id();
    struct rtt_layout_s * layout = &g_rtt_ctrl[cpu].layout[g_rtt_ctrl[cpu].index];

    layout->logtype = (u32)PID_PPID_GET(new_tcb);
    layout->timestamp = rtt_sche_clock();
    g_rtt_ctrl[cpu].index = (g_rtt_ctrl[cpu].index + 1) & RTT_INDEX_MASK;
    return;
}

/*
 * stop dump task switch notifier on panic.
 */
static int rtt_panic_notifier(struct notifier_block *self,
                   unsigned long v, void *p)
{
    unsigned int cpu;
    size_t length = RTT_MAX_REG_COUNT * sizeof(struct rtt_layout_s);

    thread_unregister_notifier();
    irq_unregister_notifier();

    for_each_possible_cpu(cpu) {
        if (g_rtt_ctrl[cpu].layout) {
            __dma_flush_area(g_rtt_ctrl[cpu].layout, length);
        }
    }
    return 0;
}

static struct notifier_block rtt_notifier = {
    .notifier_call = rtt_panic_notifier,
};


static int rtt_probe(struct platform_device *pdev)
{
    struct device *dev = &pdev->dev;
    unsigned int cpu;
    size_t length = RTT_MAX_REG_COUNT * sizeof(struct rtt_layout_s);
    struct md_region md_entry;

    for_each_possible_cpu(cpu) {
        g_rtt_ctrl[cpu].core = cpu;
        g_rtt_ctrl[cpu].index = 0;
        g_rtt_ctrl[cpu].max = RTT_MAX_REG_COUNT;
        g_rtt_ctrl[cpu].layout = dma_alloc_coherent(dev, length,
            &g_rtt_ctrl[cpu].phys, GFP_KERNEL);
        if(g_rtt_ctrl[cpu].layout == NULL) {
            dev_err(dev,"dma alloc failed ,cpu%d length 0x%x\n",cpu, length);
            goto err;
        }
        g_rtt_ctrl[cpu].enable = true;
        memset(&md_entry, 0, sizeof(struct md_region));
        snprintf(md_entry.name, sizeof(md_entry.name), "rtt_%d", cpu);
        md_entry.virt_addr = (uintptr_t)g_rtt_ctrl[cpu].layout;
        md_entry.phys_addr = g_rtt_ctrl[cpu].phys;
        md_entry.size = length;
        md_entry.id = MINIDUMP_DEFAULT_ID;
        if (msm_minidump_add_region(&md_entry))
            dev_err(dev,"Failed to add rtt in Minidump %d\n", cpu);

    }
    thread_register_notifier(rtt_task_switch_callback);

    irq_register_notifier(rtt_irq_switch_hook);

    atomic_notifier_chain_register(&panic_notifier_list,
                     &rtt_notifier);
    dev_err(dev,"rtt probe finished !\n");
    return 0;

err:
    for_each_possible_cpu(cpu) {
        if (g_rtt_ctrl[cpu].layout != NULL) {
            dma_free_coherent(dev, length, g_rtt_ctrl[cpu].layout, g_rtt_ctrl[cpu].phys);
        }
        memset(&g_rtt_ctrl[cpu], 0, sizeof(struct rtt_layout_s));
    }
    return -1;
}

static struct of_device_id rtt_match[] = {
        {.compatible = "arm,pico_rtt"},
        {}
};

static struct platform_driver rtt_driver = {
        .probe          = rtt_probe,
        .driver         = {
                .name   = "pico_rtt",
                .owner  = THIS_MODULE,
                .of_match_table = rtt_match,
        },
};

int __init rtt_init(void)
{
        return platform_driver_register(&rtt_driver);
}
module_init(rtt_init);
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("pico sche info reg driver");
