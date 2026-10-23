// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/proc_fs.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/syscore_ops.h>
#include <linux/hardware_version.h>
#include <soc/qcom/boot_stats.h>
#define HW_VERSION_DEV_NAME "hw_version"

int hw_version_get(void)
{
        return get_hw_version();
}
EXPORT_SYMBOL_GPL(hw_version_get);
static ssize_t hw_version_show(struct device *dev,
                                     struct device_attribute *attr, char *buf)
{
        return sprintf(buf, "B%d\n", get_hw_version());
}
static ssize_t hw_version_store(struct device *dev,
				     struct device_attribute *attr, const char *buf, size_t count)
{
	return count;
}


static DEVICE_ATTR(version, 0664, hw_version_show,hw_version_store);

static struct attribute *hw_version_attrs[] = {
	&dev_attr_version.attr,
	NULL,
};

static struct attribute_group hw_version_attr_group = {
	.attrs = hw_version_attrs,
};

static int hw_version_probe(struct platform_device *pdev)
{
	int error;
	error = sysfs_create_group(&pdev->dev.kobj, &hw_version_attr_group);
	if (error)
	{
		printk("[%s]: Unable to export keys/switches, error: %d\n", __func__, error);
	}
	return 0;


}
static int hw_version_remove(struct platform_device *pdev)
{
	sysfs_remove_group(&pdev->dev.kobj, &hw_version_attr_group);
	return 0;
}


static const struct of_device_id hw_version_of_match[] = {
	{ .compatible = "hw_version", },
	{ },
};
MODULE_DEVICE_TABLE(of, hw_version_of_match);


static struct platform_driver hw_version_device_driver = {
	.probe		= hw_version_probe,
	.remove		= hw_version_remove,
	.driver		= {
		.name	= "hw_version",
		.owner	= THIS_MODULE,
		.of_match_table = of_match_ptr(hw_version_of_match),
	}
};

static int __init hw_version_init(void)
{
	return platform_driver_register(&hw_version_device_driver);
}

static void __exit hw_version_exit(void)
{
	platform_driver_unregister(&hw_version_device_driver);
}

arch_initcall(hw_version_init);
module_exit(hw_version_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Clark Tian <clark.tian@picovr.com>");
MODULE_DESCRIPTION("hw_version driver for hardware version");
MODULE_ALIAS("platform:hw_version");
