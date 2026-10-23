// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/mutex.h>
#include <linux/errno.h>
#include <linux/moduleparam.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/string.h>
#include <linux/kernel.h>
#include <linux/kallsyms.h>
#include <linux/seq_file.h>
#include <linux/proc_fs.h>
#include <linux/mm.h>
#include <linux/ptrace.h>
#include <asm/div64.h>
#include <linux/list.h>
#include <linux/types.h>
#include <linux/spinlock.h>

#define STAB_DATA_STRUCT_COUNT_MAX 50
#define STAB_BLOCK_LOGO_STAGE_MAX_VALUE 15

struct stab_block_logo_struct {
    int block_stage;
    int timeOut;
    struct list_head list;
};

#define FILE_PATH_MAX_LEN 200
#define FILE_FLAG_CREATE 1
#define FILE_FLAG_DELETE 0
struct stab_core_file_path {
    int flag; // 1--create file, 0--delete file
    char path[FILE_PATH_MAX_LEN];
};

#define FILE_NAME_MAX_LEN 60
struct stab_core_file_name {
    char path[FILE_NAME_MAX_LEN];
};

struct stab_core_file_name_list {
    struct stab_core_file_name data;
    struct list_head list;
};

#define STABD_CORE_FILE_PATH _IOW('s', 1, struct stab_core_file_path)
#define STABD_CORE_FILE_NAME _IOW('s', 2, struct stab_core_file_name)
#define STABD_CORE_FILE_FINISH _IOW('s', 3, __s32)

static DEFINE_RWLOCK(rw_path_list_lock);
static LIST_HEAD(stabd_list);

static atomic_t stabd_list_num = ATOMIC_INIT(0);

static DECLARE_WAIT_QUEUE_HEAD(stabd_wq); //
static DECLARE_WAIT_QUEUE_HEAD(stabd_wq2); //
static DEFINE_MUTEX(stabd_list_lock);
static int debug_stabd = 0;
module_param(debug_stabd, int, 0644);

static LIST_HEAD(corefiles_list_head);
static bool core_file_name_set = 0;
bool is_core_file_name(char *buf, size_t len) {
    bool ret = false;
    struct stab_core_file_name_list *ptr;

    read_lock(&rw_path_list_lock);
    list_for_each_entry(ptr, &corefiles_list_head, list) {
        read_unlock(&rw_path_list_lock);

        if (0 == strcmp(ptr->data.path, buf)) {
            ret = true;
            if (debug_stabd) pr_info("stabd:is_core_file_path:param buf=%s,len=%zu\n", buf, len);
            read_lock(&rw_path_list_lock);
            break;
        }
        read_lock(&rw_path_list_lock);
    }
    read_unlock(&rw_path_list_lock);
    return ret;
}
EXPORT_SYMBOL_GPL(is_core_file_name);

static int stabd_open(struct inode *inode, struct file *fp)
{
    if (debug_stabd) pr_info("stabd_open\n");
    //fp->private_data = &stabd_wq2;
    return 0;
}

static int stabd_release(struct inode *inode, struct file *fp)
{
    if (debug_stabd) pr_info("stabd_release\n");
    return 0;
}

static ssize_t stabd_read(struct file *fp,  char __user *data, size_t count, loff_t *offset)
{
    int ret = 0;
    size_t count2;
    struct stab_block_logo_struct *ptr;
    struct task_struct *tsk;

    rcu_read_lock();
    tsk = pid_task(find_vpid(current->tgid), PIDTYPE_PID);
    if (tsk) get_task_struct(tsk);
    rcu_read_unlock();

    if (debug_stabd) pr_info("stab_read:current tid=%d, pid comm=%s\n", current->pid, (tsk ? tsk->comm : "unkown"));

    if (tsk && 0 != strcmp(tsk->comm, "stabd")) {
        put_task_struct(tsk);
        return -1;
    }

    if (tsk) put_task_struct(tsk);

    if (fp->f_flags & O_NONBLOCK) {
    } else {
        wait_event_interruptible(stabd_wq, (atomic_read(&stabd_list_num) > 0));
    }

    count2 = count <= sizeof(*ptr) ? count : sizeof(*ptr); 
    mutex_lock(&stabd_list_lock); 
    if (!list_empty(&stabd_list)) {
        ptr = list_first_entry(&stabd_list, struct stab_block_logo_struct, list);
        list_del(&ptr->list);
        mutex_unlock(&stabd_list_lock);

        if (copy_to_user(data, ptr, count2)) {
            pr_err("stabd_read:copy_to_user error:\n");
            ret = -EFAULT;
        }

        atomic_dec(&stabd_list_num);
        ret = count2;
        kfree(ptr);
        return ret;
    }
    mutex_unlock(&stabd_list_lock);
    return ret;
}

static ssize_t stabd_write(struct file *fp, const char __user *data, size_t count, loff_t *offset)
{
    int ret; 
    struct stab_block_logo_struct *ptr;

    if (debug_stabd) pr_info("stabd_write:current pid=%d, current comm=%s, tgid=%d\n", current->pid, current->comm, current->tgid);

    //check params
    if (count != (sizeof(struct stab_block_logo_struct) - sizeof(struct list_head))) {
        pr_err("stabd_write:write size isn't equal to block logo struct length\n");
        return -EFAULT;
    }

    ptr = kzalloc(sizeof(struct stab_block_logo_struct), GFP_KERNEL);
    if (!ptr) {
        pr_err("stabd_write:fail to allocate memory,count=%zu\n", sizeof(*ptr));
        return -ENOMEM;
    }

    ret = copy_from_user(ptr, data, count);
    if (ret) {
        pr_err("stabd_write:copy data from user failure\n");
        kfree(ptr);
        return -EFAULT;
    }

    INIT_LIST_HEAD(&ptr->list);
    if (ptr->block_stage < 0 || ptr->block_stage > STAB_BLOCK_LOGO_STAGE_MAX_VALUE) {
        pr_err("stabd_write: block stage isn't correct, value is %d\n", ptr->block_stage);
        kfree(ptr);
        return -EFAULT;
    }

    if (atomic_read(&stabd_list_num) >= STAB_DATA_STRUCT_COUNT_MAX) {
        pr_err("stabd_write:list num exceed max,drop current write request\n");
        kfree(ptr);
        return -1;
    }

    mutex_lock(&stabd_list_lock);
    list_add_tail(&ptr->list, &stabd_list);
    mutex_unlock(&stabd_list_lock);

    atomic_inc(&stabd_list_num);
 
    if (debug_stabd) pr_info("stabd_write:current count is %zu\n", atomic_read(&stabd_list_num));

    if (fp->f_flags & O_NONBLOCK) {
    } else {
        wake_up_interruptible(&stabd_wq);
    }

    wake_up_interruptible_poll(&stabd_wq2, POLLIN);
    return count;
}

static long stabd_ioctl(struct file *fp2, unsigned int cmd, unsigned long arg)
{
    bool ret = 0;
    void *ubuf;
    struct stab_core_file_path data;
    struct stab_core_file_name fileData;
    struct stab_core_file_name_list *flist;
    struct file *fp;
    struct inode *inod;

    switch (cmd) {
    case STABD_CORE_FILE_PATH: {
        fp = NULL;
        inod = NULL;
        ubuf = (void *)arg;

        if (copy_from_user(&data, ubuf, sizeof(data))) {
            ret = -EFAULT;
            goto out;
        }

        if (debug_stabd) pr_info("stabd_ioctl:file path=%s, for %s\n", data.path, (data.flag & FILE_FLAG_CREATE) ? "create" : "delete");
        if (data.flag & FILE_FLAG_CREATE) {
            fp = filp_open(data.path, O_RDONLY, 0);
        } else {
            //inotify file delete, need create empty file 
            fp = filp_open(data.path, O_CREAT | O_RDWR, 0);
        }

        if (!IS_ERR(fp)) {
            if (fp->f_inode) {
                fp->f_inode->i_opflags |= IOP_CORE_FILE;
                pr_info("stabd_ioctl:fp->f_inode->i_ino=%lu\n", fp->f_inode->i_ino);
            }
        } else {
            pr_info("stabd_ioctl:filp open failure\n");
            goto out;
        }

        filp_close(fp, NULL);
    }
        break;
    case STABD_CORE_FILE_NAME: {
        if (core_file_name_set)
            goto out;

        ubuf = (void *)arg;
        if (copy_from_user(&fileData, ubuf, sizeof(fileData))) {
            ret = -EFAULT;
            goto out;
        }

        flist = kmalloc(sizeof(struct stab_core_file_name_list), GFP_KERNEL);
        if (!flist) {
            ret = -ENOMEM;
            goto out;
        }

        INIT_LIST_HEAD(&flist->list);
        flist->data = fileData;
        //pr_info("add file name %s\n", flist->data.path);

        write_lock(&rw_path_list_lock);
        list_add(&flist->list, &corefiles_list_head);
        write_unlock(&rw_path_list_lock);
    }
        break;
    case STABD_CORE_FILE_FINISH: {
        core_file_name_set = true;
    }
    default:
        break;
    }
    ret = 0;
out:
    return ret;
}

static unsigned int stabd_poll(struct file *fp, struct poll_table_struct *table)
{
    unsigned int mask = 0;

    if (debug_stabd) pr_info("stabd_poll begin\n");
    poll_wait(fp, &stabd_wq2, table);

    if (fp->f_mode & FMODE_READ) {
        mask |= (POLLIN | POLLRDNORM);
    }
    if (debug_stabd) pr_info("stabd_poll end\n");
    return mask;
}

static const struct file_operations stabd_fops = {
        .owner   = THIS_MODULE,
        .open    = stabd_open,
        .release = stabd_release,
        .unlocked_ioctl   = stabd_ioctl,
        .compat_ioctl = stabd_ioctl,
        .write   = stabd_write,
        .read    = stabd_read,
        .poll    = stabd_poll
};

static struct miscdevice stab_misc_device = {
        .minor = MISC_DYNAMIC_MINOR,
        .name = "stabd",
        .fops = &stabd_fops,
};

static int __init stab_mod_init(void)
{
    int ret;
    ret = misc_register(&stab_misc_device);
    if (unlikely(ret)) {
        pr_err("stabd:failed to register misc device for stabd!\n");
        return ret;
    }
    return 0;
}

static void __exit stab_mod_exit(void)
{
    struct stab_block_logo_struct *ptr;
    struct stab_core_file_name_list *ptr2;

    mutex_lock(&stabd_list_lock);
    while (!list_empty(&stabd_list)) {
        ptr = list_first_entry(&stabd_list, struct stab_block_logo_struct, list);
        list_del(&ptr->list);
        kfree(ptr);
    }
    mutex_unlock(&stabd_list_lock);

    write_lock(&rw_path_list_lock);
    while (!list_empty(&corefiles_list_head)) {
        ptr2 = list_first_entry(&corefiles_list_head, struct stab_core_file_name_list, list);
        list_del(&ptr2->list);
        kfree(ptr2);
    }
    write_unlock(&rw_path_list_lock);

    misc_deregister(&stab_misc_device);
}

module_init(stab_mod_init);
module_exit(stab_mod_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("bytedance stab monitor driver");
MODULE_AUTHOR("bytedance");
