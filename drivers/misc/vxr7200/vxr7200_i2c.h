/*
 */

#ifndef VXR7200_I2C_H
#define VXR7200_I2C_H

#include <linux/platform_device.h>
#include <linux/input-polldev.h>
#include <linux/regulator/consumer.h>
#include <linux/miscdevice.h>
#include <linux/device.h>

struct vxr7200_i2c_data{
        struct i2c_client        *client;
	struct platform_device   *pdev;     /* platform device */
        unsigned int             slave_addr;
	int 			 gpio_mipi_switch;
        int                      gpio_rst;
        int                      gpio_3v3en;
        int                      gpio_1v8en;
        int                      gpio_1v0en;

	int                      vxr_plugin_status;
	int                      vxr_plugin_gpio;
	unsigned int             vxr_plugin_irq;
	struct delayed_work 	 vxr_plugin_work;

	struct input_dev        *dp_detect_input;

	int 			 vxr_power_status;
	bool                     display_auto_switch;
	int                      mipi_switch_set;
	int                      vxr7200_chipid;
	int                      update_percent;
	char                     rom_name[100];
};

#endif
