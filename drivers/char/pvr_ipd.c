// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/gpio.h>
#include <linux/kernel.h>
#include <linux/of_gpio.h>
#include <linux/of_device.h>
#include <linux/workqueue.h>
#include <linux/pinctrl/consumer.h>
#include <linux/delay.h>
#include <linux/poll.h>
#include <linux/iio/consumer.h>


#define DRIVER_NAME "ipd"
#define IPD_PW_ENABLE		1
#define IPD_PW_DISABLE		0

#define IPD_DISABLE		        48
#define IPD_ENABLE		        49
#define N_IPD_MINORS 32 /* ... up to 256 */
static int major = 0;
static LIST_HEAD(device_list);
static DECLARE_BITMAP(minors, N_IPD_MINORS);
DECLARE_WAIT_QUEUE_HEAD(ipd_list);

struct ipd_info {
	dev_t devt;
	struct device *dev;
	struct iio_channel *channel_ipd;
	struct list_head device_entry;
	struct delayed_work ipd_handler; /* work entry */
	struct mutex    ipd_lock;
	int ipd_pw_ctrl;
	int last_value;
	atomic_t ipd_status;
};

static struct class *ipd_class;

static void ipd_worker(struct work_struct *work)
{
    struct delayed_work *dwork = to_delayed_work(work);
    struct ipd_info *ipd_dev = container_of(dwork, struct ipd_info, ipd_handler);
    int value = 0;
    int rc = 0;
    mutex_lock(&ipd_dev->ipd_lock);
    rc = iio_read_channel_processed(ipd_dev->channel_ipd, &value);
    if (!rc){
        dev_err(ipd_dev->dev, "ipd iio read failed\n");
        value = ipd_dev->last_value;
    }
    mutex_unlock(&ipd_dev->ipd_lock);

    if((ipd_dev->last_value/10000) != (value/10000)){
        dev_dbg(ipd_dev->dev,"%s last:%d, cur=%d\n",__func__,ipd_dev->last_value,value);
        ipd_dev->last_value = value;
        wake_up_interruptible(&ipd_list);
        atomic_set(&ipd_dev->ipd_status, 1);
    }

    schedule_delayed_work(&ipd_dev->ipd_handler, HZ/10);
}
static ssize_t ipd_value_show(struct device *dev,
                struct device_attribute *attr, char *buf)
{
    struct ipd_info *ipd_dev = dev_get_drvdata(dev);
    int value = 0;
    int rc = 0;
    rc = iio_read_channel_processed(ipd_dev->channel_ipd, &value);
    if (!rc){
        dev_err(ipd_dev->dev, "ipd iio read failed\n");
    }
    dev_dbg(ipd_dev->dev,"rc=%d, value=%d\n",rc,value);
    return sprintf(buf, "%ld\n", value);
}
static ssize_t ipd_value_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
    struct ipd_info *ipd_dev = dev_get_drvdata(dev);
    if(buf[0] == IPD_DISABLE){
        dev_dbg(ipd_dev->dev,"ipd set value=%c,ipd disable\n",buf[0]);
        gpio_set_value(ipd_dev->ipd_pw_ctrl, IPD_PW_DISABLE);
    }else if(buf[0] == IPD_ENABLE){
        dev_dbg(ipd_dev->dev,"ipd set value=%c,ipd enable\n",buf[0]);
        gpio_set_value(ipd_dev->ipd_pw_ctrl, IPD_PW_ENABLE);
    }else{
        dev_dbg(ipd_dev->dev,"ipd set invaild value=%c\n",buf[0]);
    }
    return count;
}

static ssize_t ipd_read (struct file *filp, char __user *buf, size_t count, loff_t *offp)
{
    struct ipd_info *ipd_dev;
    unsigned char ipd_buf[4] = {0};
    unsigned long missing;
    ssize_t	 status = 0;
    int i = 0;
    ipd_dev = filp->private_data;
    dev_dbg(ipd_dev->dev," last_value: %d\n",ipd_dev->last_value);
    for(i = 0; i < 4; i++){
        ipd_buf[i] = (ipd_dev->last_value >> (3-i)*8) & 0xff;
        dev_dbg(ipd_dev->dev,"ipd_buf[%d]=%d\n",i,ipd_buf[i]);
    }
    missing = copy_to_user(buf, ipd_buf, sizeof(ipd_buf));
    if(missing > 0){
	dev_err(ipd_dev->dev,"copy_to_user miss!\n");
	status = -EFAULT;
    }

    return status;
}

static ssize_t ipd_write(struct file *filp, const char __user *buf, size_t count, loff_t *offp)
{
    return 0;
}

static int ipd_open (struct inode *pnode, struct file *filp)
{
    struct ipd_info *ipd_dev;
    int status = -ENXIO;
    list_for_each_entry (ipd_dev, &device_list, device_entry) {
        if (ipd_dev->devt == pnode->i_rdev) {
            status = 0;
            break;
        }
    }
    if (status) {
        pr_debug("ipd_dev: nothing for minor %d\n", iminor(pnode));
        goto err_find_dev;
    }

    filp->private_data = ipd_dev;
    nonseekable_open(pnode, filp);
    atomic_set(&ipd_dev->ipd_status, 0);
    ipd_dev->last_value = 0;
    schedule_delayed_work(&ipd_dev->ipd_handler, HZ/10);
    dev_info(ipd_dev->dev,"ipd open\n");
    return status;
err_find_dev:
    return status;
}

static int ipd_release (struct inode *pnode, struct file *filp)
{
    struct ipd_info *ipd_dev;
    ipd_dev = filp->private_data;
    cancel_delayed_work_sync(&ipd_dev->ipd_handler);
    filp->private_data = NULL;
    return 0;
}
static unsigned int ipd_poll(struct file *filp, poll_table * wait)
{
    struct ipd_info *ipd_dev = filp->private_data;
	int mask = 0;
	poll_wait(filp, &ipd_list, wait);
	if(atomic_read(&ipd_dev->ipd_status)){
		mask = POLLIN | POLLRDNORM;
		atomic_set(&ipd_dev->ipd_status, 0);
	}
	return mask;
}
static int ipd_pm_suspend(struct device *dev)
{
    struct ipd_info *ipd_dev  = dev_get_drvdata(dev);
    if (ipd_dev){
        gpio_set_value(ipd_dev->ipd_pw_ctrl, IPD_PW_DISABLE);
        dev_info(ipd_dev->dev, "ipd_pm_suspend\n");
    }
    return 0;
}

static int ipd_pm_resume(struct device *dev)
{
    struct ipd_info *ipd_dev  = dev_get_drvdata(dev);
	if (ipd_dev){
		gpio_set_value(ipd_dev->ipd_pw_ctrl, IPD_PW_ENABLE);
		dev_info(ipd_dev->dev, "ipd_pm_resume\n");
	}
	return 0;
}
static DEVICE_ATTR( ipd_value, 0664, ipd_value_show, ipd_value_store);

static struct attribute *ipd_value_attributes[] = {
        &dev_attr_ipd_value.attr,
        NULL
};

static struct attribute_group ipd_value_attribute_group = {
        .attrs = ipd_value_attributes
};
static const struct of_device_id ipd_match[] = {
	{
		.compatible = "pico,pvr-ipd",
	},
	{},
};
MODULE_DEVICE_TABLE(of, ipd_match);
static int ipd_probe(struct platform_device *pdev)
{
    struct ipd_info *ipd_dev;
	struct device_node *np = pdev->dev.of_node;
	unsigned long minor;
	int status;
	if (pdev->dev.of_node && !of_match_device(ipd_match, &pdev->dev)) {
		dev_err(&pdev->dev, "buggy DT: ipd listed directly in DT\n");
		WARN_ON(pdev->dev.of_node &&
			!of_match_device(ipd_match, &pdev->dev));
	}
	ipd_dev = devm_kzalloc(&pdev->dev, sizeof(struct ipd_info),
						GFP_KERNEL);
	if (!ipd_dev)
		return -ENOMEM;
    ipd_dev->dev = &pdev->dev;
	ipd_dev->channel_ipd = iio_channel_get(ipd_dev->dev, "gpio1C_voltage");
	if (IS_ERR(ipd_dev->channel_ipd)) {
		status = PTR_ERR(ipd_dev->channel_ipd);
		goto error;
	}

	if((ipd_dev->ipd_pw_ctrl = of_get_named_gpio(np, "ipd-control", 0)) < 0){
		dev_dbg(&pdev->dev,"of_get_named_gpio ipd-control error!\n");
		status = ipd_dev->ipd_pw_ctrl;
		goto get_ipd_control_err;
	}
	if (gpio_is_valid(ipd_dev->ipd_pw_ctrl)) {
		if (gpio_request(ipd_dev->ipd_pw_ctrl, "ipd-control")){
			dev_dbg(&pdev->dev, "ipd-control not available\n");
		}else{
			gpio_direction_output(ipd_dev->ipd_pw_ctrl, 0);
			gpio_set_value(ipd_dev->ipd_pw_ctrl, IPD_PW_ENABLE);
		}
	}
	INIT_LIST_HEAD(&ipd_dev->device_entry);
	platform_set_drvdata(pdev, ipd_dev);
    minor = find_first_zero_bit(minors, N_IPD_MINORS);
	if (minor < N_IPD_MINORS) {
		struct device *dev;

		ipd_dev->devt = MKDEV(major, minor);
		dev = device_create(ipd_class, NULL, MKDEV(major, minor), NULL, "ipd");
		status = PTR_ERR_OR_ZERO(dev);
	} else {
		dev_dbg(&pdev->dev, "no minor number available!\n");
		status = -ENODEV;
	}

	if(status == 0){
		set_bit(minor, minors);
		list_add(&ipd_dev->device_entry, &device_list);
	}
	mutex_init(&ipd_dev->ipd_lock);
	INIT_DELAYED_WORK(&ipd_dev->ipd_handler, ipd_worker);
	if (sysfs_create_group(&pdev->dev.kobj, &ipd_value_attribute_group) < 0) {
		dev_dbg(&pdev->dev, "create ipd_value_attribute_group node failure!\n");
	}
	dev_dbg(&pdev->dev,"ipd driver probe succeed\n");
	return status;
get_ipd_control_err:
        iio_channel_release(ipd_dev->channel_ipd);
error:
        return status;
}

static int ipd_remove(struct platform_device *pdev)
{
    struct ipd_info *ipd_dev = platform_get_drvdata(pdev);
	iio_channel_release(ipd_dev->channel_ipd);
	device_destroy(ipd_class, ipd_dev->devt);
	clear_bit(MINOR(ipd_dev->devt), minors);
	list_del(&ipd_dev->device_entry);
	atomic_set(&ipd_dev->ipd_status, 0);
	sysfs_remove_group(&pdev->dev.kobj,
			       &ipd_value_attribute_group);
	kfree(ipd_dev);
	return 0;
}

static const struct dev_pm_ops ipd_dev_pm_ops = {
	.suspend = ipd_pm_suspend,
	.resume = ipd_pm_resume,
};

static struct file_operations fops = {
      .owner = THIS_MODULE,
      .read = ipd_read,
      .write = ipd_write,
      .open = ipd_open,
      .poll = ipd_poll,
      .release = ipd_release,
};

static struct platform_driver ipd_driver = {
	.probe		= ipd_probe,
	.remove		= ipd_remove,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = ipd_match,
		.pm = &ipd_dev_pm_ops,
	},
};
static int __init ipd_init(void)
{
    int retval;
    int err;
    BUILD_BUG_ON(N_IPD_MINORS > 256);
    major = register_chrdev(0, "ipd_chrdev", &fops);
    if(major < 0){
            retval = major;
            goto chrdev_err;
    }

    ipd_class = class_create(THIS_MODULE,"ipd_class");
    if(IS_ERR(ipd_class)){
           retval =  PTR_ERR(ipd_class);
           goto class_err;
    }

    err = platform_driver_register(&ipd_driver);
    if (err)
	  goto device_err;

    return 0;
device_err:
         class_destroy(ipd_class);
class_err:
    unregister_chrdev(major, "ipd_chrdev");
chrdev_err:
    return retval;
}
static void __exit ipd_exit(void)
{
    unregister_chrdev(major, "ipd_chrdev");
    device_destroy(ipd_class,MKDEV(major, 0));
    class_destroy(ipd_class);
}
late_initcall(ipd_init);
module_exit(ipd_exit);

MODULE_AUTHOR("bsp-system");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Provide get ipd value method");
