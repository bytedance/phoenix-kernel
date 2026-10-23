// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/types.h>
#include <linux/err.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/slab.h>
#include <linux/pm.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_device.h>
#include <linux/gpio.h>
#include <linux/spi/spi.h>
#include <linux/module.h>
#include <asm/irq.h>
#include <linux/poll.h>

#define DRIVER_NAME "station"
#define N_STATION_MINORS 32 /* ... up to 256 */

static struct class *station_class = NULL;
static int major = 0;
static LIST_HEAD(device_list);
static DECLARE_BITMAP(minors, N_STATION_MINORS);
DECLARE_WAIT_QUEUE_HEAD(station_process_list);

struct station_info {
	dev_t devt;
	struct device *dev;
	struct list_head device_entry;
	int gpio_sync;
	int station_irq;
	atomic_t  cur_value;
	atomic_t  last_value;
};

static const struct of_device_id station_match[] = {
	{ .compatible = "bytedance,station" },
	{ }
};
MODULE_DEVICE_TABLE(of, station_match);

static irqreturn_t station_thread_wakeup(int irq, void *handle)
{
	struct station_info *station_dev = handle;
	atomic_inc(&station_dev->cur_value);
	wake_up_interruptible(&station_process_list);
	return IRQ_HANDLED;
}

static irqreturn_t station_primary_wakeup(int irq, void *handle)
{
	return IRQ_WAKE_THREAD;
}

static unsigned int station_poll(struct file *filp, poll_table * wait)
{
	struct station_info *station_dev = filp->private_data;
	int mask = 0;

	poll_wait(filp, &station_process_list, wait);
	if(atomic_read(&station_dev->last_value) != atomic_read(&station_dev->cur_value))
	{
		atomic_set(&station_dev->last_value,atomic_read(&station_dev->cur_value));
		mask = POLLIN | POLLRDNORM;
	}
	return mask;
}

static int station_open (struct inode *pnode, struct file *filp)
{
	struct station_info *station_dev;
	int status = -ENXIO;
	list_for_each_entry (station_dev, &device_list, device_entry) {
		if (station_dev->devt == pnode->i_rdev) {
			 status = 0;
			 break;
		 }
	}
	if (status) {
		 pr_debug("station_dev: nothing for minor %d\n", iminor(pnode));
		 goto err_find_dev;
	}
	nonseekable_open(pnode, filp);
	filp->private_data = station_dev;
	return status;
err_find_dev:
	return status;
}

static int station_release (struct inode *pnode, struct file *filp)
{
	struct station_info *station_dev;
	station_dev = filp->private_data;
	filp->private_data = NULL;
	return 0;
}

static struct file_operations station_fops = {
	.owner = THIS_MODULE,
	.open = station_open,
	.poll = station_poll,
	.release = station_release,
};

static int station_probe(struct platform_device *pdev)
{
	struct station_info *station_dev;
	struct device_node *np = pdev->dev.of_node;
	unsigned long irq_flags;
	unsigned long minor;
	int status;

	if (pdev->dev.of_node && !of_match_device(station_match, &pdev->dev)) {
		dev_err(&pdev->dev, "buggy DT: station listed directly in DT\n");
		WARN_ON(pdev->dev.of_node &&
			!of_match_device(station_match, &pdev->dev));
	}
	station_dev = devm_kzalloc(&pdev->dev, sizeof(struct station_info),
						GFP_KERNEL);
	if (!station_dev)
		return -ENOMEM;

	station_dev->dev = &pdev->dev;
	station_dev->cur_value = (atomic_t)ATOMIC_INIT(0);
	station_dev->last_value = (atomic_t)ATOMIC_INIT(0);;
	irq_flags = IRQF_TRIGGER_RISING;
	irq_flags |= IRQF_ONESHOT;

	if((station_dev->gpio_sync = of_get_named_gpio(np, "station-sync", 0)) < 0){
		dev_dbg(&pdev->dev,"of_get_named_gpio station-sync error!\n");
		status = station_dev->gpio_sync;
		goto get_station_sync_err;
	}

	station_dev->station_irq = gpio_to_irq(station_dev->gpio_sync);
	if (station_dev->station_irq < 0) {
		dev_err(&pdev->dev, "failed to map GPIO to IRQ: %d\n", station_dev->station_irq);
		status = -EINVAL;
		goto get_station_sync_err;
	}

	INIT_LIST_HEAD(&station_dev->device_entry);
	minor = find_first_zero_bit(minors, N_STATION_MINORS);
	if (minor < N_STATION_MINORS) {
		struct device *dev;

		station_dev->devt = MKDEV(major, minor);
		dev = device_create(station_class, NULL, MKDEV(major, minor), NULL, "stationdev");
		if (IS_ERR(dev)) {
			dev_err(&pdev->dev, "station device_create failed\n");
			status = PTR_ERR(dev);
			goto get_station_sync_err;
		}
		status = PTR_ERR_OR_ZERO(dev);
	} else {
		dev_dbg(&pdev->dev, "no minor number available!\n");
		status = -ENODEV;
	}
	if(status == 0){
		set_bit(minor, minors);
		list_add(&station_dev->device_entry, &device_list);
		platform_set_drvdata(pdev, station_dev);
	}else{
		dev_info(&pdev->dev,"station driver probe failed\n");
          	goto get_station_sync_err;
	}
	status = request_threaded_irq(station_dev->station_irq, station_primary_wakeup, station_thread_wakeup,
				   irq_flags, pdev->dev.driver->name, station_dev);
	if(status){
		dev_err(&pdev->dev, "irq %d busy?\n", station_dev->station_irq);
		goto get_station_sync_err;
	}

	dev_info(&pdev->dev,"station driver probe succeed\n");
	return status;
get_station_sync_err:
	devm_kfree(&pdev->dev, station_dev);
	return status;
}
static int station_remove(struct platform_device *pdev)
{
	struct station_info *station_dev = platform_get_drvdata(pdev);
	free_irq(station_dev->station_irq, station_dev);
	device_destroy(station_class, station_dev->devt);
	clear_bit(MINOR(station_dev->devt), minors);
	list_del(&station_dev->device_entry);
	kfree(station_dev);
	return 0;
}
static struct platform_driver station_driver = {
	.driver = {
		.name	= "stationdev",
		.of_match_table = of_match_ptr(station_match),
	},
	.probe		= station_probe,
	.remove		= station_remove,
};

static int __init station_init(void)
{
	int retval;
	int err;
	BUILD_BUG_ON(N_STATION_MINORS > 256);
	major = register_chrdev(0, "stationdev", &station_fops);
	if(major < 0){
	    retval = major;
        goto chrdev_err;
	}
	station_class = class_create(THIS_MODULE,"stationdev");
	if(IS_ERR(station_class)){
	    retval =  PTR_ERR(station_class);
        goto class_err;
	}
	err = platform_driver_register(&station_driver);
	if (err)
	  goto device_err;
	return 0;
device_err:
	class_destroy(station_class);
class_err:
	unregister_chrdev(major, "stationdev");
chrdev_err:
	return retval;
}

static void __exit station_exit(void)
{
	platform_driver_unregister(&station_driver);
	class_destroy(station_class);
	unregister_chrdev(major, "stationdev");
}
module_init(station_init);
module_exit(station_exit);

MODULE_AUTHOR("bsp-system");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Spi Station Driver");