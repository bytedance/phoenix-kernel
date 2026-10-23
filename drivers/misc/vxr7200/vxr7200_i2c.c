/*
 * vxr7200_i2c.c
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/pm_runtime.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_device.h>

#include <linux/gpio.h>
#include <linux/slab.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/time.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/regulator/consumer.h>
#include <linux/input.h>
#include <linux/timer.h>
#include <linux/jiffies.h>

#include "syna_reg.h"
#include "syna_interface.h"
#include "app_vxr7200.h"
#include "syna_fw_update.h"
#define DRV_NAME	"vxr7200_i2c"
#define KEY_DP_DETECT    0x1E5

extern __IO_TIMINGS Syna_IOTimings;
extern struct dsi_panel *vxr7200_panel;
extern int dsi_panel_reset(struct dsi_panel *panel);
extern int dsi_panel_set_backlight(struct dsi_panel *panel, u32 bl_lvl);
extern int dsi_panel_pre_prepare(struct dsi_panel *panel);
extern int dsi_panel_prepare(struct dsi_panel *panel);
extern int dsi_panel_enable(struct dsi_panel *panel);
extern int dsi_panel_power_on(struct dsi_panel *panel);
extern int dsi_panel_power_off(struct dsi_panel *panel);

static int vxr7200_mipi_switch(struct vxr7200_i2c_data *data, int enable);
static int vxr7200_power_enable(struct vxr7200_i2c_data *data, bool enable);
static int vxr7200_rst(struct vxr7200_i2c_data *data, int enable);

static void vxr7200rst_delayed_work(int workqueu_timer);

extern u32 vxr7200_brightness;
extern u32 vxr7200_panel_off;
u32 vxr7200_panel_off_set = 0;

/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --start-- */
static u32 mipi_switch_status = 0;  // 0_qcom  1_7200
static u32 timer_cnt = 0;
struct timer_list timer_vxr7200;

struct vxr7200_i2c_data *g_vxr7200_data = NULL;
static struct delayed_work vxr7200_rst_work;
static struct workqueue_struct *vxr7200rst_workqueue;


static void vxr7200_timer_func(struct timer_list *t)
{
    vxr7200rst_delayed_work(1);
}

void mod_timer_vxr7200(u32 hznum)
{
    mod_timer(&timer_vxr7200, jiffies + HZ * hznum);
}

static void time_vxr7200_init(void)
{
    timer_setup(&timer_vxr7200,vxr7200_timer_func,0);
    add_timer(&timer_vxr7200);
    mod_timer_vxr7200(1);
}

static int vxr7200_lane_err_rd(void)
{
   uint32_t reg_tmp1;
   uint32_t reg_tmp2;
   uint32_t reg_tmp3;
   uint32_t reg_tmp4;

    reg_tmp1 = 0;
    reg_tmp2 = 0;
    reg_tmp3 = 0;
    reg_tmp4 = 0;

    if(mipi_switch_status){
        reg_tmp1 = syna_reg_read(g_vxr7200_data, 0x22011c);
    }

    if(mipi_switch_status){
        reg_tmp2 = syna_reg_read(g_vxr7200_data, 0x220120);
    }

    if(mipi_switch_status){
        reg_tmp3 = syna_reg_read(g_vxr7200_data, 0x220124);
    }

    if(mipi_switch_status){
        reg_tmp4 = syna_reg_read(g_vxr7200_data, 0x220128);
    }

    if( (reg_tmp1==0xffff) && (reg_tmp2==0xffff) && (reg_tmp3==0xffff) && (reg_tmp4==0xffff)){
        return 0;
    }

    return 1;
}

static void vxr7200rst_delayed_work(int workqueu_timer)
{
    queue_delayed_work(vxr7200rst_workqueue, &vxr7200_rst_work,msecs_to_jiffies(workqueu_timer));
}

static void vxr7200rst_work_func(struct work_struct *work)
{
    uint8_t regstatus;
    bool videostatus;

    if(g_vxr7200_data){
        if(mipi_switch_status){
            videostatus = SynaVxr_IsVideoIn(g_vxr7200_data);
            if(timer_cnt < 2){
                regstatus = SynaVxr_Get_Reg_Status(g_vxr7200_data);
                if( (videostatus == 0) || (regstatus != 0) ){
                    vxr7200_rst(g_vxr7200_data, 0);
                    mdelay(50);
                    vxr7200_rst(g_vxr7200_data, 1);
                    Syna_IOTimings.RC_CMD_Enable = 0;
                    printk("[vxr7200] rst xxxxxxxx timer_cnt:%d\n",timer_cnt);
                }
            } else {
                if(videostatus == 0){
                    if(vxr7200_lane_err_rd()){
                        vxr7200_rst(g_vxr7200_data, 0);
                        mdelay(50);
                        vxr7200_rst(g_vxr7200_data, 1);
                        Syna_IOTimings.RC_CMD_Enable = 0;
                        printk("[vxr7200] rst xxxxxxxx timer_cnt:%d\n",timer_cnt);
                    }
                }
            }
            timer_cnt++;
        }
	} else {
		printk("[vxr7200] err: g_vxr7200_datr == NULL \n");
	}

    mod_timer_vxr7200(3);
}
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --end-- */

static int dp_detect_report_status(struct vxr7200_i2c_data *dp_data)
{
        int dp_status;
        struct vxr7200_i2c_data *vxr7200_data= dp_data;

        dp_status = gpio_get_value(vxr7200_data->vxr_plugin_gpio);
        if(dp_status^vxr7200_data->vxr_plugin_status){
                vxr7200_data->vxr_plugin_status = dp_status;
                input_report_key(vxr7200_data->dp_detect_input, KEY_DP_DETECT, dp_status);
                input_sync(vxr7200_data->dp_detect_input);
                pr_err("Dp_detect input report status: %d\n",dp_status);
        }

        return dp_status;
}

static void dispaly_switch_to_vxr7200(struct vxr7200_i2c_data *vxr7200_data)
{
	if (vxr7200_panel) {
		vxr7200_rst(vxr7200_data, 0);
		if(vxr7200_data->vxr_power_status == 0){
			vxr7200_power_enable(vxr7200_data, 1);
			vxr7200_data->vxr_power_status = 1;
		}
		// set backligth off
		if(vxr7200_brightness > 0){
			dsi_panel_set_backlight(vxr7200_panel, 0);
		}
		if(vxr7200_panel_off == 0){
			dsi_panel_power_off(vxr7200_panel);
			vxr7200_panel_off_set = 1;
		}
		vxr7200_mipi_switch(vxr7200_data, 1);
		mdelay(80);
		if(vxr7200_panel_off_set == 1){
			dsi_panel_power_on(vxr7200_panel);
			//dsi_panel_reset(vxr7200_panel);
		}
        mdelay(20);
		vxr7200_panel_off_set = 0;
		vxr7200_rst(vxr7200_data, 1);
		//2.76s = 140ms(before 7200rst) +mipi start(2.3s)+320ms(lcd init->data)
		mdelay(2500);
		syna_reg_write(vxr7200_data, 0x2000fc,0xc6);
		printk("[vxr7200] Trigger HPD pulse \n");
		mdelay(2000);
		//set backlight on
		if(vxr7200_brightness > 0){
			dsi_panel_set_backlight(vxr7200_panel, vxr7200_brightness);
		}
		printk("vxr7200_mipi_switch_set switch to vxr7200\n");
        mod_timer_vxr7200(4);
        mipi_switch_status = 1;
	}
}

static void dispaly_switch_to_qcom(struct vxr7200_i2c_data *vxr7200_data)
{

	//lcd switch to qcom
	if (vxr7200_panel){
        mipi_switch_status = 0;
		// set backlight off
		if(vxr7200_brightness > 0){
			dsi_panel_set_backlight(vxr7200_panel, 0);
		}
		if(vxr7200_panel_off == 0){
			dsi_panel_power_off(vxr7200_panel);
			vxr7200_panel_off_set = 1;
		}
		vxr7200_mipi_switch(vxr7200_data, 0);
		mdelay(10);
		// qcom power on lcd
		if(vxr7200_panel_off_set == 1){
			dsi_panel_power_on(vxr7200_panel);
			//dsi_panel_reset(vxr7200_panel);
			dsi_panel_pre_prepare(vxr7200_panel);
			dsi_panel_prepare(vxr7200_panel);
			dsi_panel_enable(vxr7200_panel);
		}
		vxr7200_panel_off_set = 0;
		mdelay(100);
		if(vxr7200_brightness > 0){
			dsi_panel_set_backlight(vxr7200_panel, vxr7200_brightness);
		}
	}
	// power off vxr7200
	vxr7200_rst(vxr7200_data, 0);
	vxr7200_power_enable(vxr7200_data, 0);
	vxr7200_data->vxr_power_status = 0;
	Syna_IOTimings.RC_CMD_Enable = 0;
    timer_cnt = 0;
	printk("vxr7200_mipi_switch_set switch to qcom\n");
}


static void dispaly_auto_switch(struct vxr7200_i2c_data *vxr7200_data)
{
	int plugin_gpio_status = 0;

	plugin_gpio_status = gpio_get_value(vxr7200_data->vxr_plugin_gpio);
	pr_err("vxr7200 work gpio->plugin = %d\n", plugin_gpio_status);
	if(plugin_gpio_status){
		mdelay(1000);
		if (vxr7200_panel) {
			// vxr7200 power on
			if(vxr7200_data->vxr_power_status == 0){
				vxr7200_power_enable(vxr7200_data, 1);
				vxr7200_data->vxr_power_status = 1;
			}
			vxr7200_rst(vxr7200_data, 0);
			// set backlight off
			dsi_panel_set_backlight(vxr7200_panel, 0);
			dsi_panel_power_off(vxr7200_panel);
			vxr7200_mipi_switch(vxr7200_data, 1);
			mdelay(10);
			dsi_panel_power_on(vxr7200_panel);
			dsi_panel_reset(vxr7200_panel);
			vxr7200_rst(vxr7200_data, 1);
			mdelay(2000);
			//set backlight on
			dsi_panel_set_backlight(vxr7200_panel, vxr7200_brightness);
			printk("vxr7200_mipi_switch_set switch to vxr7200\n");
		}
	} else {
		//lcd switch to qcom
		if (vxr7200_panel){
			// set backlight off 
			dsi_panel_set_backlight(vxr7200_panel, 0);
			dsi_panel_power_off(vxr7200_panel);
			vxr7200_mipi_switch(vxr7200_data, 0);
			// qcom power on lcd
			dsi_panel_power_on(vxr7200_panel);
			dsi_panel_reset(vxr7200_panel);
			dsi_panel_pre_prepare(vxr7200_panel);
			dsi_panel_prepare(vxr7200_panel);
			dsi_panel_enable(vxr7200_panel);
			mdelay(100);
			// set backight on
			dsi_panel_set_backlight(vxr7200_panel, vxr7200_brightness);
		}
		// power off vxr7200
		vxr7200_rst(vxr7200_data, 0);
		vxr7200_power_enable(vxr7200_data, 0);
		vxr7200_data->vxr_power_status = 0;
		Syna_IOTimings.RC_CMD_Enable = 0;
		printk("vxr7200_mipi_switch_set switch to qcom\n");
	}
}

static void vxr7200_plugin_work_handler(struct work_struct *work)
{
        struct vxr7200_i2c_data *vxr7200_data = container_of(work,
                        struct vxr7200_i2c_data, vxr_plugin_work.work);

	if(vxr7200_data->display_auto_switch == 1){
		dispaly_auto_switch(vxr7200_data);
	} else {
		dp_detect_report_status(vxr7200_data);
	}

}

static irqreturn_t vxr7200_plugin_interrupt(int irq, void *data)
{
        struct vxr7200_i2c_data *vxr7200_data = data;

	//pm_stay_awake(chip->dev);
        schedule_delayed_work(&vxr7200_data->vxr_plugin_work, msecs_to_jiffies(500));

	return IRQ_HANDLED;
}

static int vxr7200_gpio_init(struct vxr7200_i2c_data *data)
{
	int error = 0;
	struct i2c_client *client = data->client;

    	data->gpio_1v8en = of_get_named_gpio(client->dev.of_node, "qcom,vxr7200-1v8en", 0); 
    	if (gpio_is_valid(data->gpio_1v8en)) {
                error = devm_gpio_request_one(&client->dev, data->gpio_1v8en,
                                              GPIOF_OUT_INIT_LOW, "qcom,vxr7200-1v8en");
                if (error < 0) {
                        return error;
                }   
        }   

    	data->gpio_1v0en = of_get_named_gpio(client->dev.of_node, "qcom,vxr7200-1v0en", 0); 
    	if (gpio_is_valid(data->gpio_1v0en)) {
                error = devm_gpio_request_one(&client->dev, data->gpio_1v0en,
                                              GPIOF_OUT_INIT_LOW, "qcom,vxr7200-1v0en");
                if (error < 0) {
                        return error;
                }   
        }
   
    	data->gpio_3v3en = of_get_named_gpio(client->dev.of_node, "qcom,vxr7200-3v3en", 0); 
    	if (gpio_is_valid(data->gpio_3v3en)) {
                error = devm_gpio_request_one(&client->dev, data->gpio_3v3en,
                                              GPIOF_OUT_INIT_LOW, "qcom,vxr7200-3v3en");
                if (error < 0) {
                        return error;
                }   
        }
   
    	data->gpio_rst = of_get_named_gpio(client->dev.of_node, "qcom,vxr7200-rst", 0); 
    	if (gpio_is_valid(data->gpio_rst)) {
                error = devm_gpio_request_one(&client->dev, data->gpio_rst,
                                              GPIOF_OUT_INIT_LOW, "qcom,vxr7200-rst");
                if (error < 0) {
                        return error;
                }   
        } 
  
    	data->gpio_mipi_switch = of_get_named_gpio(client->dev.of_node, "qcom,vxr7200-mipi_switch", 0); 
    	if (gpio_is_valid(data->gpio_mipi_switch)) {
                error = devm_gpio_request_one(&client->dev, data->gpio_mipi_switch,
                                              GPIOF_OUT_INIT_LOW, "qcom,vxr7200-mipi_switch");
                if (error < 0) {
                        return error;
                }   
        }

	data->vxr_plugin_gpio = of_get_named_gpio(client->dev.of_node, "qcom,vxr7200-plugin", 0);
	if (gpio_is_valid(data->vxr_plugin_gpio)) {
		gpio_request(data->vxr_plugin_gpio, "qcom,vxr7200-plugin");
		gpio_direction_input(data->vxr_plugin_gpio);

		data->vxr_plugin_irq = gpio_to_irq(data->vxr_plugin_gpio);
		if((error = request_irq(data->vxr_plugin_irq, vxr7200_plugin_interrupt,
				IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, "vxr_plugin irq", data)) < 0)
                {
                        pr_err("vxr7200 request plugin irq error\n");
                        return error;
                }
	}

	return error;   
}

static int vxr7200_1v8_en(struct vxr7200_i2c_data *data, int enable)
{
	int ret = 0;

        gpio_set_value(data->gpio_1v8en, enable);
        //pr_err("vxr7200 gpio->1v8en = %d\n",gpio_get_value(data->gpio_1v8en));

	return ret;
}


static int vxr7200_1v0_en(struct vxr7200_i2c_data *data, int enable)
{
	int ret = 0;

        gpio_set_value(data->gpio_1v0en, enable);
        //pr_err("vxr7200 gpio->1v0en = %d\n",gpio_get_value(data->gpio_1v0en));

	return ret;
}


static int vxr7200_3v3_en(struct vxr7200_i2c_data *data, int enable)
{
	int ret = 0;

        gpio_set_value(data->gpio_3v3en, enable);
       // pr_err("vxr7200 gpio->3v3en = %d\n",gpio_get_value(data->gpio_3v3en));

	return ret;
}

static int vxr7200_rst(struct vxr7200_i2c_data *data, int enable)
{
	int ret = 0;

        //gpio_set_value(data->gpio_rst, 0);
	//mdelay(100);
        gpio_set_value(data->gpio_rst, enable);
        //pr_err("vxr7200 gpio->rst = %d\n",gpio_get_value(data->gpio_rst));

	return ret;
}

/***************************************************************************************
 * @Function    : vxr7200_Power_Enable
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
static int vxr7200_power_enable(struct vxr7200_i2c_data *data, bool enable)
 {
	if(enable == 1){
		vxr7200_1v8_en(data, 1);
		vxr7200_1v0_en(data, 1);
		vxr7200_3v3_en(data, 1);
	//	pr_err("vxr7200 power on \n");
	} else {
		vxr7200_3v3_en(data, 0);
		vxr7200_1v0_en(data, 0);
		vxr7200_1v8_en(data, 0);
	//	pr_err("vxr7200 power off \n");
	}

	return 0;
 }

static int vxr7200_mipi_switch(struct vxr7200_i2c_data *data, int enable)
{
	int ret = 0;

        gpio_set_value(data->gpio_mipi_switch, enable);
       // pr_err("vxr7200 gpio_mipi_switch = %d\n",gpio_get_value(data->gpio_mipi_switch));

	return ret;
}
static ssize_t vxr7200_mipi_switch_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", data->mipi_switch_set);
}

static ssize_t vxr7200_mipi_switch_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
        struct vxr7200_i2c_data *vxr7200_data = dev_get_drvdata(dev);
        unsigned long set;
        int ret;

        ret = kstrtoul(buf, 0, &set);
        if (ret)
                return ret;

	if(set == 1){
		vxr7200_data->mipi_switch_set = 1;
		dispaly_switch_to_vxr7200(vxr7200_data);
	}else if(set ==2) {
		vxr7200_rst(vxr7200_data, 0);
		mdelay(100);
		vxr7200_rst(vxr7200_data, 1);
		printk("vxr7200_mipi_switch_set rst\n");
	}else {
		vxr7200_data->mipi_switch_set = 0;
		dispaly_switch_to_qcom(vxr7200_data);
	}

        return count;
}

static ssize_t vxr7200_mipi_signal_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
        struct vxr7200_i2c_data *vxr7200_data = dev_get_drvdata(dev);

	if(SynaVxr_IsVideoIn(vxr7200_data)){
		return sprintf(buf, "%d\n", 1);
	} else {
		return sprintf(buf, "%d\n", 0);
	}
}

static ssize_t vxr7200_mipi_signal_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
        struct vxr7200_i2c_data *vxr7200_data = dev_get_drvdata(dev);
        unsigned long set;
        int ret;
//	uint8_t hdcp22_status;
//	uint8_t hdcp14_status;
	uint32_t reg_temp;

        ret = kstrtoul(buf, 0, &set);
        if (ret)
                return ret;
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --start-- */
	if(set == 1){
		if(SynaVxr_IsVideoIn(vxr7200_data)){
			SynaVxr_Get_Fw_Version(vxr7200_data);
			SynaVxr_Get_IOTimings(vxr7200_data);
		}

		reg_temp = syna_reg_read(vxr7200_data, 0x20010c);
		printk("vxr7200_s bootloader status 0x20010c :0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x220704);
		printk("vxr7200_s hdcp_ctrl 0x220704 :0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x200160);
		printk("vxr7200_s fw_version 0x200160 :0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x2107C0);
		printk("vxr7200_s RX HPD status 0x2107C0 :0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x220080);
		printk("vxr7200_s RX MST mode 0x220080 :0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x220110);
		printk("vxr7200_s rx dp main link status 0x220110: 0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x220830);
		printk("vxr7200 TX1 RFRM0 0x220830 0x%x HT:%d VT:%d \n",reg_temp,(reg_temp & 0xffff),((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220c30);
		printk("vxr7200 TX1 RFRM1 0x220c30 0x%x HT:%d VT:%d \n",reg_temp,(reg_temp & 0xffff),((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220838);
		printk("vxr7200 TX0 RFRM0 0x220838 0x%x HA:%d VA:%d \n",reg_temp,(reg_temp & 0xffff),((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220c38);
		printk("vxr7200 TX1 RFRM1 0x220c38 0x%x ha:%d  va:%d\n",reg_temp,(reg_temp & 0xffff),((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220854);
		printk("vxr7200_s RFRM0 0x220854 bpc : 0x%x\n", (reg_temp & 0x1f));

		reg_temp = syna_reg_read(vxr7200_data, 0x220c54);
		printk("vxr7200_s RFRM1 0x220c54 bpc : 0x%x\n", (reg_temp & 0x1f));

		reg_temp = syna_reg_read(vxr7200_data, 0x220844);
		printk("vxr7200_s TX0 0x220844: 0x%x  HT:%d VT:%d \n", reg_temp ,reg_temp & 0xffff,((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220C44);
		printk("vxr7200_s TX1 0x220C44: 0x%x  HT:%d VT:%d \n", reg_temp ,reg_temp & 0xffff,((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x22084c);
		printk("vxr7200_s TX0 0x22084C: 0x%x  HA:%d VA:%d \n", reg_temp ,reg_temp & 0xffff,((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220c4c);
		printk("vxr7200_s TX1 0x220c4C: 0x%x  HA:%d VA:%d \n", reg_temp ,reg_temp & 0xffff,((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220848);
		printk("vxr7200_s TX0 0x220848: 0x%x  HS:%d VS:%d \n", reg_temp ,reg_temp & 0xffff,((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x220c48);
		printk("vxr7200_s TX1 0x220c48: 0x%x  HS:%d VS:%d \n", reg_temp ,reg_temp & 0xffff,((reg_temp>>16) & 0xffff));

		reg_temp = syna_reg_read(vxr7200_data, 0x22011c);
		printk("vxr7200_s ERRS_LN0_VALID(0x22011c): 0x%x\n",reg_temp & 0xffff);

		reg_temp = syna_reg_read(vxr7200_data, 0x220120);
		printk("vxr7200_s ERRS_LN1_VALID(0x220120): 0x%x\n",reg_temp & 0xffff);

		reg_temp = syna_reg_read(vxr7200_data, 0x220124);
		printk("vxr7200_s ERRS_LN2_VALID(0x220124): 0x%x\n",reg_temp & 0xffff);

		reg_temp = syna_reg_read(vxr7200_data, 0x220128);
		printk("vxr7200_s ERRS_LN3_VALID(0x220128): 0x%x\n",reg_temp & 0xffff);

		reg_temp = syna_reg_read(vxr7200_data, 0x220850);
		printk("vxr7200_s 0x220850 TX0 : 0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x220c50);
		printk("vxr7200_s 0x220c50 TX0 : 0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x220704);
		printk("vxr7200_s 0x220704 TX0 : 0x%x\n", reg_temp);

		reg_temp = syna_reg_read(vxr7200_data, 0x2000c4);
		printk("vxr7200_s 0x2000c4 GPIO value : 0x%x\n", (reg_temp & 0x0F));

		reg_temp = syna_reg_read(vxr7200_data, 0x2000FC);
		printk("vxr7200_s 0x2000fc Trigger HPD pulse: 0x%x\n", reg_temp);

	}
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --end-- */
    if(set == 2){
        syna_reg_write(vxr7200_data, 0x2000fc,0xc6);
        printk("[vxr7200] Trigger HPD pulse \n");
    }

        return count;
}

static ssize_t vxr7200_mipi_auto_switch_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", data->display_auto_switch);
}

static ssize_t vxr7200_mipi_auto_switch_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
        struct vxr7200_i2c_data *vxr7200_data = dev_get_drvdata(dev);
        unsigned long set;
        int ret;

        ret = kstrtoul(buf, 0, &set);
        if (ret)
                return ret;

	vxr7200_data->display_auto_switch = set;
	pr_err("vxr7200 mipi_auto_switch set = %d\n", set);

        return count;
}

static ssize_t vxr7200_chipid_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%x\n", data->vxr7200_chipid);
}

static ssize_t vxr7200_chipid_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
        return count;
}

static ssize_t vxr7200_version_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

	if(data->vxr_power_status == 1){
		SynaVxr_Get_Fw_Version(data);
	}

	return sprintf(buf, "%d.%02d.%03d\n", Syna_IOTimings.Major_Version,Syna_IOTimings.Minor_Version,Syna_IOTimings.Build_Version);
}

static ssize_t vxr7200_version_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
        return count;
}
/* Modified by PICO_Driver dean.ji for bug 66342 : 开机DP黑屏   --start-- */
static ssize_t vxr7200_plugin_status_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
    int dp_plugin_status = 0;
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

    dp_plugin_status = gpio_get_value(data->vxr_plugin_gpio);

	return sprintf(buf, "%x\n", dp_plugin_status);
}
/* Modified by PICO_Driver dean.ji for bug 66342 : 开机DP黑屏   --end-- */
static ssize_t vxr7200_plugin_status_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
        return count;
}

static ssize_t vxr7200_update_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);
        unsigned long set;
        int ret;
	int str_len = 0;

	pr_info("vxr7200 vxr7200_update_set buf =%s\n", buf);
	str_len = strlen(buf);
	//pr_info("vxr7200 vxr7200_update_set str_len =%d\n", str_len);

	if(str_len < 5){
        ret = kstrtoul(buf, 0, &set);
        if (ret)
                return ret;
	// 1. update 2. reset 3. power_off
	if(set == 1){
		pr_info("vxr7200 rom update set 1 \n");
		if(data->vxr_power_status == 0){
			vxr7200_power_enable(data, 1);
			data->vxr_power_status = 1;
		}
		vxr7200_rst(data, 0);
		mdelay(100);
		vxr7200_rst(data, 1);
		mdelay(200);

		SynaVxr_FW_Update(data);
	}
	if(set == 2){
		pr_info("vxr7200 rom update set 2 \n");
		// reset vxr7200
		if(data->vxr_power_status == 0){
			vxr7200_power_enable(data, 1);
			data->vxr_power_status = 1;
		}
		vxr7200_rst(data, 0);
		mdelay(100);
		vxr7200_rst(data, 1);
		mdelay(5000);
		Syna_IOTimings.RC_CMD_Enable = 0;
		SynaVxr_GetChipID(data);
		mdelay(100);
	}
	if(set == 3){
		pr_info("vxr7200 rom update set 3 \n");
		// power off vxr7200
		vxr7200_rst(data, 0);
		vxr7200_power_enable(data, 0);
		data->vxr_power_status = 0;
		Syna_IOTimings.RC_CMD_Enable = 0;
		mdelay(200);
	}
	}
        else {
		snprintf(&data->rom_name[0], str_len, "%s", buf);
		pr_info("vxr7200 vxr7200_update_set file name =%s\n", &data->rom_name[0]);
	}
        return count;
}
static ssize_t vxr7200_update_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", data->update_percent);
}

static ssize_t vxr7200_update_percent_set(struct device *dev,
                                struct device_attribute *attr, const char *buf,
                                size_t count)
{
        return count;
}
static ssize_t vxr7200_update_percent_show(struct device *dev,
                        struct device_attribute *attr, char *buf)
{
	struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", data->update_percent);
}

/*
	/sys/devices/platform/vxr7200_i2c/mipi_switch
	echo 1 > /sys/devices/platform/vxr7200_i2c/mipi_switch  //mipi to vxr7200
	echo 0 > /sys/devices/platform/vxr7200_i2c/mipi_switch  //mipi to qcom
*/

static DEVICE_ATTR(mipi_switch, S_IRUGO | S_IWUSR, vxr7200_mipi_switch_show,
                                            vxr7200_mipi_switch_set);
static DEVICE_ATTR(mipi_auto_switch, S_IRUGO | S_IWUSR, vxr7200_mipi_auto_switch_show,
                                            vxr7200_mipi_auto_switch_set);
static DEVICE_ATTR(mipi_signal, S_IRUGO | S_IWUSR, vxr7200_mipi_signal_show,
                                            vxr7200_mipi_signal_set);
static DEVICE_ATTR(vxr7200_chipid, S_IRUGO | S_IWUSR, vxr7200_chipid_show,
                                            vxr7200_chipid_set);
static DEVICE_ATTR(vxr7200_version, S_IRUGO | S_IWUSR, vxr7200_version_show,
                                            vxr7200_version_set);
static DEVICE_ATTR(plugin_status, S_IRUGO | S_IWUSR, vxr7200_plugin_status_show,
                                            vxr7200_plugin_status_set);
static DEVICE_ATTR(vxr7200_update, S_IRUGO | S_IWUSR, vxr7200_update_show,
                                            vxr7200_update_set);
static DEVICE_ATTR(update_percent, S_IRUGO | S_IWUSR, vxr7200_update_percent_show,
                                            vxr7200_update_percent_set);

static struct attribute *vxr7200_attributes[] = {
        &dev_attr_mipi_switch.attr,
        &dev_attr_mipi_signal.attr,
        &dev_attr_mipi_auto_switch.attr,
        &dev_attr_vxr7200_chipid.attr,
        &dev_attr_vxr7200_version.attr,
        &dev_attr_plugin_status.attr,
        &dev_attr_vxr7200_update.attr,
        &dev_attr_update_percent.attr,
        NULL
};

static const struct attribute_group vxr7200_attribute_group = {
        .attrs = vxr7200_attributes
};

static int vxr7200_add_fs(struct vxr7200_i2c_data *data)
{
    data->pdev = platform_device_register_simple(DRV_NAME, -1, NULL, 0);

   platform_set_drvdata(data->pdev, data);
   return sysfs_create_group(&data->pdev->dev.kobj, &vxr7200_attribute_group);

}

static int vxr7200_i2c_probe(struct i2c_client *client,
					const struct i2c_device_id *id)
{
	int ret = 0;
	struct vxr7200_i2c_data *vxr7200 = NULL;
	int dp_plugin_status = 0;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
                dev_err(&client->dev,
                        "i2c check functionality error (need I2C_FUNC_I2C)\n");
                return -ENXIO;
        }
  
	vxr7200 = devm_kzalloc(&client->dev, sizeof(*vxr7200), GFP_KERNEL);
	if (!vxr7200) {
                return -ENOMEM;
        }   

    	vxr7200->client = client;
    	i2c_set_clientdata(client, vxr7200);

    	of_property_read_u32(client->dev.of_node, "reg", &vxr7200->slave_addr);
	//pr_err("vxr7200->slave_addr = 0x%x\n",vxr7200->slave_addr);

	INIT_DELAYED_WORK(&vxr7200->vxr_plugin_work, vxr7200_plugin_work_handler);
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --start-- */
	INIT_DELAYED_WORK(&vxr7200_rst_work, vxr7200rst_work_func);
	vxr7200rst_workqueue =  create_singlethread_workqueue("vxr7200rst_workqueue");
	if (vxr7200rst_workqueue == NULL) {
		pr_err("%s: failed to create work queue\n", __func__);
		ret = -ENOMEM;
//		return ret;
	}

	g_vxr7200_data = vxr7200;
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --end-- */

	vxr7200_gpio_init(vxr7200);
	// vxr7200 power enable
	vxr7200_power_enable(vxr7200, 1);
	vxr7200->vxr_power_status = 1;
	// vxr7200 rst
	vxr7200_rst(vxr7200, 0);
	mdelay(100);
	vxr7200_rst(vxr7200, 1);

	//mipi default to qcom
	vxr7200_mipi_switch(vxr7200, 0);

	// dp detect input
	vxr7200->dp_detect_input = input_allocate_device();
        if (!vxr7200->dp_detect_input)
        {
              pr_err( "dp_detect_input allocate error \n");
        }

        vxr7200->dp_detect_input->name = "dp_detect";

        __set_bit(EV_KEY, vxr7200->dp_detect_input->evbit);
        __set_bit(KEY_DP_DETECT, vxr7200->dp_detect_input->keybit);

        ret = input_register_device(vxr7200->dp_detect_input);

	vxr7200_add_fs(vxr7200);
	//Must add delay for vxr7200; in mcu code, have other codes for delay
	msleep(500);
	vxr7200->vxr7200_chipid = SynaVxr_GetChipID(vxr7200);
	printk("vxr7200_i2c_probe chipid = %x \n", vxr7200->vxr7200_chipid);

	if(vxr7200->vxr7200_chipid == 0x7200){
		SynaVxr_Get_Fw_Version(vxr7200);
	}

	//power off
	vxr7200_rst(vxr7200, 0);
	vxr7200_power_enable(vxr7200, 0);
	vxr7200->vxr_power_status = 0;
	Syna_IOTimings.RC_CMD_Enable = 0;

	dp_plugin_status = gpio_get_value(vxr7200->vxr_plugin_gpio);
	pr_err("vxr7200 vxr_plugin_status = 0x%x\n", dp_plugin_status);

/* Modified by PICO_Driver dean.ji for bug 66342 : 开机DP黑屏   --start-- */
//	if(dp_plugin_status){
//		schedule_delayed_work(&vxr7200->vxr_plugin_work, msecs_to_jiffies(15000));
//	}
/* Modified by PICO_Driver dean.ji for bug 66342 : 开机DP黑屏   --end-- */

	vxr7200->update_percent = -1;

    mipi_switch_status = 0;
    timer_cnt = 0;
    time_vxr7200_init();
	return ret;
}

static int vxr7200_i2c_remove(struct i2c_client *client)
{
	return 0;
}

#ifdef CONFIG_PM_SLEEP
static int vxr7200_i2c_suspend(struct device *dev)
{
	//struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

	//vxr7200_power_off(data);
       // pr_err("Enter vxr7200_i2c_suspend \n");

        return 0;
}

static int vxr7200_i2c_resume(struct device *dev)
{
	// struct vxr7200_i2c_data *data = dev_get_drvdata(dev);

        //pr_err("Enter vxr7200_i2c_resume \n");

	return 0;
}
#endif

static SIMPLE_DEV_PM_OPS(vxr7200_i2c_pm, vxr7200_i2c_suspend, vxr7200_i2c_resume);

static const struct i2c_device_id vxr7200_id[] = {
        { "vxr7200" },       
        { }
};

static const struct of_device_id of_vxr7200_match[] = {
        { .compatible = "qcom,vxr7200", },
        {},
};

static struct i2c_driver vxr7200_i2c_driver = {
	.driver	 = {
		.name   = DRV_NAME,
		.pm             = &vxr7200_i2c_pm,
		.of_match_table = of_match_ptr(of_vxr7200_match),
	},
	.probe	= vxr7200_i2c_probe,
	.remove	= vxr7200_i2c_remove,
	.id_table = vxr7200_id,
};

module_i2c_driver(vxr7200_i2c_driver);

MODULE_AUTHOR(" Corporation pico");
MODULE_DESCRIPTION("vxr7200 I2C interface");
MODULE_LICENSE("GPL");
