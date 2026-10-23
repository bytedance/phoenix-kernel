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
#include <linux/workqueue.h>
#include <linux/pinctrl/consumer.h>
#include <linux/delay.h>
#include <linux/poll.h>
#include <linux/iio/consumer.h>

#define DRIVER_NAME "cam_temp"
#define N_CAM_MINORS 32 /* ... up to 256 */
#define CAM_TEMP_UPDATED 1
#define CAM_TEMP_DO_NOTHING 0
DECLARE_WAIT_QUEUE_HEAD(cam_temp_list);

static LIST_HEAD(device_list);
static DECLARE_BITMAP(minors, N_CAM_MINORS);
static struct class *cam_temp_class;
static int major = 0;

struct cam_device_info {
	dev_t devt;
	struct device *dev;
	struct iio_channel *channel_cam0;//PM8150L GPIO 5
	struct iio_channel *channel_cam1;//PM8150L GPIO 6
	struct iio_channel *channel_cam2;//PM8150L GPIO 7
	struct iio_channel *channel_cam3;//PM8150L AMUX1
	struct iio_channel *channel_cam4;//PM8150L AMUX3
	struct list_head device_entry;
	struct delayed_work cam_handler; /* work entry */
	int cam0_temp;      //last cam0 temperature
	int cam1_temp;      //last cam1 temperature
	int cam2_temp;      //last cam2 temperature
	int cam3_temp;      //last cam3 temperature
	int cam4_temp;      //last cam4 temperature
	struct mutex	cam_temp_lock;
	atomic_t cam_temp_status;   //value 0, do not report cam temp, value report cam temp
};

typedef struct {
	int temp0;
	int temp1;
	int temp2;
	int temp3;
	int temp4;
} __attribute__((packed)) cam_payload_t;

static ssize_t cam_temp_value_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct cam_device_info *cam_dev = dev_get_drvdata(dev);
	unsigned char cam_temp_buf[20] = { 0 };
	cam_payload_t *p = (cam_payload_t *)cam_temp_buf;
	int rc = 0;
        mutex_lock(&cam_dev->cam_temp_lock);
	rc = iio_read_channel_processed(cam_dev->channel_cam0,  &p->temp0);
	if (!rc)
		dev_err(cam_dev->dev, "cam0  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam1,  &p->temp1);
	if (!rc)
		dev_err(cam_dev->dev, "cam1  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam2,  &p->temp2);
	if (!rc)
		dev_err(cam_dev->dev, "cam2  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam3,  &p->temp3);
	if (!rc)
		dev_err(cam_dev->dev, "cam3  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam3,  &p->temp4);
	if (!rc)
		dev_err(cam_dev->dev, "cam4  iio_read_channel_processed err!!\n");
	mutex_unlock(&cam_dev->cam_temp_lock);
#ifdef CAM_TEMP_DEBUG
	dev_info(cam_dev->dev, "cam[0-4] = %d, %d, %d, %d, %d\n", p->temp0,
	    p->temp1, p->temp2, p->temp3,p->tem4);
#endif
	return sprintf(buf, "%d\n%d\n%d\n%d\n%d\n",  p->temp0, p->temp1, p->temp2,
		       p->temp3,p->temp4);
}
static ssize_t cam_temp_read(struct file *filp, char __user *buf, size_t count,
                             loff_t *offp)
{
	ssize_t status = 0;
	unsigned long missing = 0;
	struct cam_device_info *cam_dev;
	unsigned char cam_temp_buf[20] = { 0 };
	cam_payload_t *p = (cam_payload_t *)cam_temp_buf;
	cam_dev = filp->private_data;

	mutex_lock(&cam_dev->cam_temp_lock);
	p->temp0 = htonl(cam_dev->cam0_temp);
	p->temp1 = htonl(cam_dev->cam1_temp);
	p->temp2 = htonl(cam_dev->cam2_temp);
	p->temp3 = htonl(cam_dev->cam3_temp);
	p->temp4 = htonl(cam_dev->cam4_temp);
	mutex_unlock(&cam_dev->cam_temp_lock);
	missing = copy_to_user(buf, (void *)cam_temp_buf, sizeof(cam_temp_buf));
	if (missing > 0) {
		dev_err(cam_dev->dev, "copy_to_user miss!\n");
		status = -EFAULT;
	}
	#ifdef CAM_TEMP_DEBUG
	dev_info(cam_dev->dev, "cam[0-3] = %d, %d, %d, %d, %d\n", cam_dev->temp0,
	    cam_dev->temp1, cam_dev->temp2, cam_dev->temp3, cam_dev->temp4);
	#endif
	return status;
}

static int cam_temp_check(struct cam_device_info *cam_dev, unsigned char *data)
{
	cam_payload_t *p = (cam_payload_t *)data;
	int status = CAM_TEMP_DO_NOTHING;

	if ((cam_dev->cam0_temp != p->temp0) || (cam_dev->cam1_temp != p->temp1) ||
			(cam_dev->cam2_temp != p->temp2) || (cam_dev->cam3_temp != p->temp3) || (cam_dev->cam4_temp != p->temp4)) {
#ifdef CAM_TEMP_DEBUG
            dev_dbg(cam_dev->dev,"cam temp update\n");
#endif
            mutex_lock(&cam_dev->cam_temp_lock);
            cam_dev->cam0_temp = p->temp0;
            cam_dev->cam1_temp = p->temp1;
            cam_dev->cam2_temp = p->temp2;
            cam_dev->cam3_temp = p->temp3;
            cam_dev->cam4_temp = p->temp4;
            mutex_unlock(&cam_dev->cam_temp_lock);
#ifdef CAM_TEMP_DEBUG
	    dev_info(cam_dev->dev, "cam[0-3] = %d, %d, %d, %d, %d\n", cam_dev->temp0,
	    cam_dev->temp1, cam_dev->temp2, cam_dev->temp3, cam_dev->temp4);
#endif
            status =  CAM_TEMP_UPDATED;
	}
	return status;
}

static void cam_temp_worker(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct cam_device_info *cam_dev =
		container_of(dwork, struct cam_device_info, cam_handler);
	unsigned char cam_temp_buf[16] = { 0 };
	cam_payload_t *p = (cam_payload_t *)cam_temp_buf;
	int rc = 0;
        mutex_lock(&cam_dev->cam_temp_lock);
	rc = iio_read_channel_processed(cam_dev->channel_cam0,  &p->temp0);
	if (!rc)
		dev_dbg(cam_dev->dev, "cam0  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam1,  &p->temp1);
	if (!rc)
		dev_dbg(cam_dev->dev, "cam1  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam2,  &p->temp2);
	if (!rc)
		dev_dbg(cam_dev->dev, "cam2  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam3,  &p->temp3);
	if (!rc)
		dev_dbg(cam_dev->dev, "cam3  iio_read_channel_processed err!!\n");

	rc = iio_read_channel_processed(cam_dev->channel_cam4,  &p->temp4);
	if (!rc)
		dev_dbg(cam_dev->dev, "cam4  iio_read_channel_processed err!!\n");
	mutex_unlock(&cam_dev->cam_temp_lock);
#ifdef CAM_TEMP_DEBUG
	dev_info(cam_dev->dev, " cam[0-4] = %d, %d, %d, %d, %d\n", p->temp0,
	    p->temp1, p->temp2, p->temp3, p->temp4);
#endif

	if (cam_temp_check(cam_dev, cam_temp_buf )) {
		wake_up_interruptible(&cam_temp_list);
		atomic_set(&cam_dev->cam_temp_status, 1);
	}

	schedule_delayed_work(&cam_dev->cam_handler, HZ);
}

static int cam_temp_open(struct inode *inode, struct file *filp)
{
	struct cam_device_info *cam_dev;
	int status = -ENXIO;

	list_for_each_entry (cam_dev, &device_list, device_entry) {
		if (cam_dev->devt == inode->i_rdev) {
			status = 0;
			break;
		}
	}
	if (status) {
		pr_debug("cam_dev: nothing for minor %d\n", iminor(inode));
		return status;
	}

	filp->private_data = cam_dev;
	nonseekable_open(inode, filp);
	atomic_set(&cam_dev->cam_temp_status, 0);
	schedule_delayed_work(&cam_dev->cam_handler, HZ);
	return status;
}

static int cam_temp_release(struct inode *pnode, struct file *filp)
{
	struct cam_device_info *cam_dev;
	cam_dev = filp->private_data;
	cancel_delayed_work_sync(&cam_dev->cam_handler);
	filp->private_data = NULL;
	return 0;
}

static DEVICE_ATTR(cam_temp_value, 0664, cam_temp_value_show, NULL);

static struct attribute *cam_temp_value_attributes[] = {
	&dev_attr_cam_temp_value.attr, NULL
};

static struct attribute_group cam_temp_value_attribute_group = {
	.attrs = cam_temp_value_attributes
};

static unsigned int cam_temp_poll(struct file *filp, poll_table *wait)
{
	int mask = 0;
	struct cam_device_info *cam_dev;
	cam_dev = filp->private_data;
	poll_wait(filp, &cam_temp_list, wait);
	if (atomic_read(&cam_dev->cam_temp_status)) {
		mask = POLLIN | POLLRDNORM;
		atomic_set(&cam_dev->cam_temp_status, 0);
	}
	return mask;
}

static int cam_temp_probe(struct platform_device *pdev)
{
	struct cam_device_info *cam_dev;
	int	status;
	unsigned long minor;
	cam_dev = devm_kzalloc(&pdev->dev, sizeof(*cam_dev), GFP_KERNEL);
	if (!cam_dev)
		return -ENOMEM;

	cam_dev->dev = &pdev->dev;

	cam_dev->channel_cam0 = iio_channel_get(cam_dev->dev, "gpio5t_voltage");
	if (IS_ERR(cam_dev->channel_cam0)) {
		status = PTR_ERR(cam_dev->channel_cam0);
		goto error;
	}

	cam_dev->channel_cam1 = iio_channel_get(cam_dev->dev, "gpio6t_voltage");
	if (IS_ERR(cam_dev->channel_cam1)) {
		status = PTR_ERR(cam_dev->channel_cam1);
		goto error_channel_cam0;
	}

	cam_dev->channel_cam2 = iio_channel_get(cam_dev->dev, "gpio7t_voltage");
	if (IS_ERR(cam_dev->channel_cam2)) {
		status = PTR_ERR(cam_dev->channel_cam2);
		goto error_channel_cam1;
	}

	cam_dev->channel_cam3 = iio_channel_get(cam_dev->dev, "amux1t_voltage");
	if (IS_ERR(cam_dev->channel_cam3)) {
		status = PTR_ERR(cam_dev->channel_cam3);
		goto error_channel_cam2;
	}

	cam_dev->channel_cam4 = iio_channel_get(cam_dev->dev, "amux3t_voltage");
	if (IS_ERR(cam_dev->channel_cam4)) {
		status = PTR_ERR(cam_dev->channel_cam4);
		goto error_channel_cam3;
	}
	INIT_LIST_HEAD(&cam_dev->device_entry);
	platform_set_drvdata(pdev, cam_dev);

	minor = find_first_zero_bit(minors, N_CAM_MINORS);
	if (minor < N_CAM_MINORS) {
		struct device *dev;

		cam_dev->devt = MKDEV(major, minor);
		dev = device_create(cam_temp_class, NULL, MKDEV(major, minor), NULL,
				    "cam_temp");
		status = PTR_ERR_OR_ZERO(dev);
	} else {
		dev_dbg(&pdev->dev, "no minor number available!\n");
		status = -ENODEV;
	}

	if(status == 0){
		set_bit(minor, minors);
		list_add(&cam_dev->device_entry, &device_list);
	}
	mutex_init(&cam_dev->cam_temp_lock);
	INIT_DELAYED_WORK(&cam_dev->cam_handler, cam_temp_worker);
	if (sysfs_create_group(&pdev->dev.kobj,
			       &cam_temp_value_attribute_group) < 0) {
		dev_err(&pdev->dev, "create cam_temp_value_attribute_group node failure!\n");
	}
	return status;

error_channel_cam3:
	iio_channel_release(cam_dev->channel_cam3);
error_channel_cam2:
	iio_channel_release(cam_dev->channel_cam2);
error_channel_cam1:
	iio_channel_release(cam_dev->channel_cam1);
error_channel_cam0:
	iio_channel_release(cam_dev->channel_cam0);
error:

	return status;
}

static int cam_temp_remove(struct platform_device *pdev)
{
	struct cam_device_info *cam_dev = platform_get_drvdata(pdev);

	iio_channel_release(cam_dev->channel_cam0);
	iio_channel_release(cam_dev->channel_cam1);
	iio_channel_release(cam_dev->channel_cam2);
	iio_channel_release(cam_dev->channel_cam3);
	iio_channel_release(cam_dev->channel_cam4);
	device_destroy(cam_temp_class, cam_dev->devt);
	clear_bit(MINOR(cam_dev->devt), minors);
	list_del(&cam_dev->device_entry);
	atomic_set(&cam_dev->cam_temp_status, 0);
	sysfs_remove_group(&pdev->dev.kobj,
			       &cam_temp_value_attribute_group);
	kfree(cam_dev);
	return 0;
}

static struct file_operations fops = {
	.owner = THIS_MODULE,
	.read = cam_temp_read,
	.open = cam_temp_open,
	.poll = cam_temp_poll,
	.release = cam_temp_release,
};

static const struct of_device_id cam_temp_match[] = {
	{
		.compatible = "pico,pvr-cam_temp",
	},
	{},
};
MODULE_DEVICE_TABLE(of, cam_temp_match);

static struct platform_driver cam_temp_driver = {
	.probe = cam_temp_probe,
	.remove = cam_temp_remove,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = of_match_ptr(cam_temp_match),
	},
};
static int __init cam_temp_init(void)
{
	int retval;
	int err;
	BUILD_BUG_ON(N_CAM_MINORS > 256);
	major = register_chrdev(0, "cam_temp_chrdev", &fops);
	if (major < 0) {
		retval = major;
		goto chrdev_err;
	}

	cam_temp_class = class_create(THIS_MODULE, "cam_temp_class");
	if (IS_ERR(cam_temp_class)) {
		retval = PTR_ERR(cam_temp_class);
		goto class_err;
	}

	err = platform_driver_register(&cam_temp_driver);
	if (err)
		goto device_err;

	return 0;
device_err:
	class_destroy(cam_temp_class);
class_err:
	unregister_chrdev(major, "cam_temp_chrdev");
chrdev_err:
	return retval;
}
static void __exit cam_temp_exit(void)
{
	unregister_chrdev(major, "cam_temp_chrdev");
	device_destroy(cam_temp_class, MKDEV(major, 0));
	class_destroy(cam_temp_class);
}
late_initcall(cam_temp_init);
module_exit(cam_temp_exit);
MODULE_AUTHOR("bsp-system");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Provide get camera temperature method");
