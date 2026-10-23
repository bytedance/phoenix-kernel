// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2002,2008-2021, The Linux Foundation. All rights reserved.
 *
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/proc_fs.h>

#include "kgsl_debugfs.h"
#include "kgsl_device.h"
#include "kgsl_sharedmem.h"
#include "adreno_drawctxt.h"

/*default log levels is error for everything*/
#define KGSL_LOG_LEVEL_MAX     7
#define GPU_PROC_DIR    "gpu_procs"

/* For tearing self-sensing mechanism */
struct compositor_data {
	uint32_t latest_ts;
	uint64_t frame_flow[FRAME_FLOW_SIZE][DESC_CNT];
};

struct dentry *kgsl_debugfs_dir;
static struct dentry *proc_d_debugfs;
static struct proc_dir_entry *procfs;

static int _strict_set(void *data, u64 val)
{
	kgsl_sharedmem_set_noretry(val ? true : false);
	return 0;
}

static int _strict_get(void *data, u64 *val)
{
	*val = kgsl_sharedmem_get_noretry();
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(_strict_fops, _strict_get, _strict_set, "%llu\n");

static void kgsl_qdss_gfx_register_probe(struct kgsl_device *device)
{
	struct resource *res;

	res = platform_get_resource_byname(device->pdev, IORESOURCE_MEM,
							"qdss_gfx");

	if (res == NULL)
		return;

	device->qdss_gfx_virt = devm_ioremap(device->dev, res->start,
							resource_size(res));

	if (device->qdss_gfx_virt == NULL)
		dev_warn(device->dev, "qdss_gfx ioremap failed\n");
}

static int _isdb_set(void *data, u64 val)
{
	struct kgsl_device *device = data;

	if (device->qdss_gfx_virt == NULL)
		kgsl_qdss_gfx_register_probe(device);

	device->set_isdb_breakpoint = val ? true : false;
	return 0;
}

static int _isdb_get(void *data, u64 *val)
{
	struct kgsl_device *device = data;

	*val = device->set_isdb_breakpoint ? 1 : 0;
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(_isdb_fops, _isdb_get, _isdb_set, "%llu\n");

void kgsl_device_debugfs_init(struct kgsl_device *device)
{
	struct dentry *snapshot_dir;

	if (IS_ERR_OR_NULL(kgsl_debugfs_dir))
		return;

	device->d_debugfs = debugfs_create_dir(device->name,
						       kgsl_debugfs_dir);
	snapshot_dir = debugfs_create_dir("snapshot", kgsl_debugfs_dir);
	debugfs_create_file("break_isdb", 0644, snapshot_dir, device,
		&_isdb_fops);
}

void kgsl_device_debugfs_close(struct kgsl_device *device)
{
	debugfs_remove_recursive(device->d_debugfs);
}

struct type_entry {
	int type;
	const char *str;
};

static const struct type_entry memtypes[] = { KGSL_MEM_TYPES };

static const char *memtype_str(int memtype)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(memtypes); i++)
		if (memtypes[i].type == memtype)
			return memtypes[i].str;
	return "unknown";
}

static char get_alignflag(const struct kgsl_memdesc *m)
{
	int align = kgsl_memdesc_get_align(m);

	if (align >= ilog2(SZ_1M))
		return 'L';
	else if (align >= ilog2(SZ_64K))
		return 'l';
	return '-';
}

static char get_cacheflag(const struct kgsl_memdesc *m)
{
	static const char table[] = {
		[KGSL_CACHEMODE_WRITECOMBINE] = '-',
		[KGSL_CACHEMODE_UNCACHED] = 'u',
		[KGSL_CACHEMODE_WRITEBACK] = 'b',
		[KGSL_CACHEMODE_WRITETHROUGH] = 't',
	};

	return table[kgsl_memdesc_get_cachemode(m)];
}

char *get_dma_buf_name(struct kgsl_mem_entry *entry);
static int print_mem_entry(void *data, void *ptr)
{
	struct seq_file *s = data;
	struct kgsl_mem_entry *entry = ptr;
#ifdef CONFIG_GRAPHIC_SWAP
	char flags[11];
#else
	char flags[10];
#endif
	char usage[16];
	struct kgsl_memdesc *m = &entry->memdesc;
	unsigned int usermem_type = kgsl_memdesc_usermem_type(m);
	int egl_surface_count = 0, egl_image_count = 0, total_count = 0;
	char metadata[KGSL_GPUOBJ_ALLOC_METADATA_MAX+1] = {0};
#if FEAT_EGL_STATISTIC
	int client_count = 0;
#endif

	if (m->flags & KGSL_MEMFLAGS_SPARSE_VIRT)
		return 0;

	flags[0] = kgsl_memdesc_is_global(m) ?  'g' : '-';
	flags[1] = '-';
	flags[2] = !(m->flags & KGSL_MEMFLAGS_GPUREADONLY) ? 'w' : '-';
	flags[3] = get_alignflag(m);
	flags[4] = get_cacheflag(m);
	flags[5] = kgsl_memdesc_use_cpu_map(m) ? 'p' : '-';
	/*
	 * Show Y if at least one vma has this entry
	 * mapped (could be multiple)
	 */
	flags[6] = atomic_read(&entry->map_count) ? 'Y' : 'N';
	flags[7] = kgsl_memdesc_is_secured(m) ?  's' : '-';
	flags[8] = m->flags & KGSL_MEMFLAGS_SPARSE_PHYS ? 'P' : '-';
#ifdef CONFIG_GRAPHIC_SWAP
	flags[9] = atomic_read(&entry->memdesc.swap->swapped) ? 'S' : '-';
	flags[10] = '\0';
#else
	flags[9] = '\0';
#endif

	kgsl_get_memory_usage(usage, sizeof(usage), m->flags);

	if (usermem_type == KGSL_MEM_ENTRY_ION)
		kgsl_get_egl_counts(entry, &egl_surface_count,
#if FEAT_EGL_STATISTIC
						&egl_image_count, &total_count, &client_count);
#else
						&egl_image_count, &total_count);
#endif
#ifdef CONFIG_GRAPHIC_SWAP
	seq_printf(s, "%pK %pK %10llu %5d %10s %10s",
#else
	seq_printf(s, "%pK %pK %10llu %5d %9s %10s",
#endif
			(uint64_t *)(uintptr_t) m->gpuaddr,
			/*
			 * Show zero for the useraddr - we can't reliably track
			 * that value for multiple vmas anyway
			 */
			0, m->size, entry->id, flags,
			memtype_str(usermem_type));
//Smt: [CONFIG_GRAPHIC_SWAP] {@
#if FEAT_EGL_STATISTIC
	seq_printf(s, " %14s %5d %10d %6d %6d %6d %6d",
#else
	seq_printf(s, " %14s %5d %10d %6d %6d %6d",
#endif
//@}
			usage, (m->sgt ? m->sgt->nents : 0),
			atomic_read(&entry->map_count),

#if FEAT_EGL_STATISTIC
			egl_surface_count, egl_image_count, total_count, client_count);
#else
			egl_surface_count, egl_image_count, total_count);
#endif
	seq_printf(s, " %13lld %10lld %10lld %10s",
			atomic_long_read(&m->physsize), atomic_long_read(&m->mapsize),
			atomic_long_read(&m->physsize) - atomic_long_read(&m->mapsize),
			entry->priv_data ? get_dma_buf_name(entry) : "");

	memcpy(metadata, entry->metadata, sizeof(entry->metadata));
	if (metadata[0] != 0)
		seq_printf(s, " %s", metadata);

	seq_putc(s, '\n');

	return 0;
}

static struct kgsl_mem_entry *process_mem_seq_find(struct seq_file *s,
						void *ptr, loff_t pos)
{
	struct kgsl_mem_entry *entry = ptr;
	struct kgsl_process_private *private = s->private;
	int id = 0;

	loff_t temp_pos = 1;

	if (entry != SEQ_START_TOKEN)
		id = entry->id + 1;

	spin_lock(&private->mem_lock);
	for (entry = idr_get_next(&private->mem_idr, &id); entry;
		id++, entry = idr_get_next(&private->mem_idr, &id),
							temp_pos++) {
		if (temp_pos == pos && kgsl_mem_entry_get(entry)) {
			spin_unlock(&private->mem_lock);
			goto found;
		}
	}
	spin_unlock(&private->mem_lock);

	entry = NULL;
found:
	if (ptr != SEQ_START_TOKEN)
		kgsl_mem_entry_put(ptr);

	return entry;
}

static void *process_mem_seq_start(struct seq_file *s, loff_t *pos)
{
	loff_t seq_file_offset = *pos;

	if (seq_file_offset == 0)
		return SEQ_START_TOKEN;
	else
		return process_mem_seq_find(s, SEQ_START_TOKEN,
						seq_file_offset);
}

static void process_mem_seq_stop(struct seq_file *s, void *ptr)
{
	if (ptr && ptr != SEQ_START_TOKEN)
		kgsl_mem_entry_put(ptr);
}

static void *process_mem_seq_next(struct seq_file *s, void *ptr,
							loff_t *pos)
{
	++*pos;
	return process_mem_seq_find(s, ptr, 1);
}

static int process_mem_seq_show(struct seq_file *s, void *ptr)
{
	if (ptr == SEQ_START_TOKEN) {
		seq_printf(s, "%16s %16s %10s %5s %9s %10s",
			"gpuaddr", "useraddr", "size", "id", "flags", "type");
//Smt: [CONFIG_GRAPHIC_SWAP] {@
#if FEAT_EGL_STATISTIC
		seq_printf(s, " %14s %5s %10s %6s %6s %6s %6s",
			"usage", "sglen", "mapcount", "eglsrf", "eglimg", "totalcount", "client");
#else
		seq_printf(s, " %14s %5s %10s %6s %6s %6s",
//@}
			"usage", "sglen", "mapcount", "eglsrf", "eglimg", "totalcount");
#endif
		seq_printf(s, "%10s %10s %10s %10s\n", "physsize",
			"mapped", "unmapped", "dmaname");
		return 0;
	} else
		return print_mem_entry(s, ptr);
}

static const struct seq_operations process_mem_seq_fops = {
	.start = process_mem_seq_start,
	.stop = process_mem_seq_stop,
	.next = process_mem_seq_next,
	.show = process_mem_seq_show,
};

static int process_mem_open(struct inode *inode, struct file *file)
{
	int ret;
	pid_t pid = (pid_t) (unsigned long) inode->i_private;
	struct seq_file *s = NULL;
	struct kgsl_process_private *private = NULL;

	private = kgsl_process_private_find(pid);

	if (!private)
		return -ENODEV;

	ret = seq_open(file, &process_mem_seq_fops);
	if (ret)
		kgsl_process_private_put(private);
	else {
		s = file->private_data;
		s->private = private;
	}

	return ret;
}

static int process_mem_release(struct inode *inode, struct file *file)
{
	struct kgsl_process_private *private =
		((struct seq_file *)file->private_data)->private;

	if (private)
		kgsl_process_private_put(private);

	return seq_release(inode, file);
}

static const struct file_operations process_mem_fops = {
	.open = process_mem_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = process_mem_release,
};

static int print_sparse_mem_entry(int id, void *ptr, void *data)
{
	struct seq_file *s = data;
	struct kgsl_mem_entry *entry = ptr;
	struct kgsl_memdesc *m = &entry->memdesc;
	struct rb_node *node;

	if (!(m->flags & KGSL_MEMFLAGS_SPARSE_VIRT))
		return 0;

	spin_lock(&entry->bind_lock);
	node = rb_first(&entry->bind_tree);

	while (node != NULL) {
		struct sparse_bind_object *obj = rb_entry(node,
				struct sparse_bind_object, node);
		seq_printf(s, "%5d %16llx %16llx %16llx %16llx\n",
				entry->id, entry->memdesc.gpuaddr,
				obj->v_off, obj->size, obj->p_off);
		node = rb_next(node);
	}
	spin_unlock(&entry->bind_lock);

	seq_putc(s, '\n');

	return 0;
}

static int process_sparse_mem_print(struct seq_file *s, void *unused)
{
	struct kgsl_process_private *private = s->private;

	seq_printf(s, "%5s %16s %16s %16s %16s\n",
		   "v_id", "gpuaddr", "v_offset", "v_size", "p_offset");

	spin_lock(&private->mem_lock);
	idr_for_each(&private->mem_idr, print_sparse_mem_entry, s);
	spin_unlock(&private->mem_lock);

	return 0;
}

static int process_sparse_mem_open(struct inode *inode, struct file *file)
{
	int ret;
	pid_t pid = (pid_t) (unsigned long) inode->i_private;
	struct kgsl_process_private *private = NULL;

	private = kgsl_process_private_find(pid);

	if (!private)
		return -ENODEV;

	ret = single_open(file, process_sparse_mem_print, private);
	if (ret)
		kgsl_process_private_put(private);

	return ret;
}

static const struct file_operations process_sparse_mem_fops = {
	.open = process_sparse_mem_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = process_mem_release,
};

static int globals_print(struct seq_file *s, void *unused)
{
	kgsl_print_global_pt_entries(s);
	return 0;
}

static int globals_open(struct inode *inode, struct file *file)
{
	return single_open(file, globals_print, NULL);
}

static int globals_release(struct inode *inode, struct file *file)
{
	return single_release(inode, file);
}

static const struct file_operations global_fops = {
	.open = globals_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = globals_release,
};

static int proc_status_show(struct seq_file *m, void *v)
{
	struct kgsl_process_private *proc_priv;
	pid_t pid = (pid_t)(unsigned long)m->private;
	struct adreno_context *drawctxt;
	uint64_t us;

	proc_priv = kgsl_process_private_find(pid);
	if (!proc_priv)
		return -ENODEV;

	us = proc_priv->ticks_on_gpu * 10;
	do_div(us, GPU_CLK_FREQ);
	seq_printf(m, "us_on_gpu: %ld\n", us);
	seq_printf(m, "gmem_used: %ld\n",
		   atomic_long_read(&proc_priv->stats[KGSL_MEM_ENTRY_KERNEL].cur));

	read_lock(&proc_priv->ctxt_lock);
	seq_printf(m, "us_render:\n");

	list_for_each_entry(drawctxt, &proc_priv->ctxt_list, node) {
		if (!drawctxt->used_gpu)
			continue;

		seq_printf(m, "  context-%u:\n", drawctxt->base.id);
		us = drawctxt->ticks_render_fact * 10;
		do_div(us, GPU_CLK_FREQ);
		seq_printf(m, "  * %lu\n", us);
		us = drawctxt->ticks_render * 10;
		do_div(us, GPU_CLK_FREQ);
		seq_printf(m, "    %lu\n", us);
	}
	read_unlock(&proc_priv->ctxt_lock);

	kgsl_process_private_put(proc_priv);

	return 0;
}

static int total_status_show(struct seq_file *m, void *v)
{
	struct kgsl_device *device = (struct kgsl_device *)m->private;
	struct kgsl_clk_stats *stats = &device->pwrctrl.clk_stats;

	seq_printf(m, "busy_percent: %d\n", stats->busy_percent);
	seq_printf(m, "load_percent: %d\n", stats->load_percent);
	seq_printf(m, "cur_freq: %ld\n", stats->cur_freq);
	seq_printf(m, "max_freq: %ld\n", device->pwrscale.freq_table[0]);

	/*
	 *   reset stats when gpu stops
	 *  #define KGSL_PWRFLAGS_AXI_ON   2
	 */
	if (!test_bit(BIT(1), &device->pwrctrl.power_flags)) {
		stats->busy_percent = 0;
		stats->load_percent = 0;
		stats->cur_freq = 0;
	}

	return 0;
}

static int compositor_show(struct seq_file *m, void *v)
{
	struct compositor_data data = { 0 };
	int len, ret;

	data.latest_ts = latest_compositor_ts;
	ret = get_frame_flow(data.frame_flow,
			     FRAME_FLOW_SIZE);
	if (ret)
		return -EINVAL;

	len = sizeof(data);
	if (m->count + len < m->size) {
		memcpy(m->buf, &data, len);
		m->count += len;
	}

	return 0;
}

/**
 * kgsl_process_init_debugfs() - Initialize debugfs for a process
 * @private: Pointer to process private structure created for the process
 *
 * kgsl_process_init_debugfs() is called at the time of creating the
 * process struct when a process opens kgsl device for the first time.
 * This function is not fatal - all we do is print a warning message if
 * the files can't be created
 */
void kgsl_process_init_debugfs(struct kgsl_process_private *private)
{
	unsigned char name[16];
	struct dentry *dentry;

	snprintf(name, sizeof(name), "%d", pid_nr(private->pid));

	private->debug_root = debugfs_create_dir(name, proc_d_debugfs);
	/*
	 * Both debugfs_create_dir() and debugfs_create_file() return
	 * ERR_PTR(-ENODEV) if debugfs is disabled in the kernel but return
	 * NULL on error when it is enabled. For both usages we need to check
	 * for ERROR or NULL and only print a warning on an actual failure
	 * (i.e. - when the return value is NULL)
	 */
	if (IS_ERR_OR_NULL(private->debug_root)) {
		WARN((private->debug_root == NULL),
			"Unable to create debugfs dir for %s\n", name);
		private->debug_root = NULL;
		return;
	}

	dentry = debugfs_create_file("mem", 0444, private->debug_root,
		(void *) ((unsigned long) pid_nr(private->pid)),
		&process_mem_fops);
	if (IS_ERR_OR_NULL(dentry))
		WARN((dentry == NULL),
			"Unable to create 'mem' file for %s\n", name);

	dentry = debugfs_create_file("sparse_mem", 0444, private->debug_root,
		(void *) ((unsigned long) pid_nr(private->pid)),
		&process_sparse_mem_fops);
	if (IS_ERR_OR_NULL(dentry))
		WARN((dentry == NULL),
			"Unable to create 'sparse_mem' file for %s\n", name);

	private->proc_dir = proc_mkdir(name, procfs);
	if (!private->proc_dir)
		return;

	proc_create_single_data("status", 0444, private->proc_dir,
				proc_status_show,
				(void *) ((unsigned long) pid_nr(private->pid)));
}

void kgsl_core_debugfs_init(struct kgsl_device *device)
{
	struct dentry *debug_dir;

	kgsl_debugfs_dir = debugfs_create_dir("kgsl", NULL);
	if (IS_ERR_OR_NULL(kgsl_debugfs_dir))
		return;

	debugfs_create_file("globals", 0444, kgsl_debugfs_dir, NULL,
		&global_fops);

	debug_dir = debugfs_create_dir("debug", kgsl_debugfs_dir);

	debugfs_create_file("strict_memory", 0644, debug_dir, NULL,
		&_strict_fops);

	proc_d_debugfs = debugfs_create_dir("proc", kgsl_debugfs_dir);

	procfs = proc_mkdir(GPU_PROC_DIR, NULL);
	if (!procfs)
		return;

	proc_create_single_data("total_stats", 0444, procfs,
				total_status_show,
				(void *)device);

	proc_create_single_data("compositor", 0444, procfs,
				compositor_show,
				(void *)device);
}

void kgsl_core_debugfs_close(void)
{
	debugfs_remove_recursive(kgsl_debugfs_dir);
	remove_proc_subtree(GPU_PROC_DIR, NULL);
}
