/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : syna_fw_update.c
 *
 * Description : firmware update api for vxr7200
 *
 * Author : 
 *
 * Date :
 *
 * ***************************************************************************************/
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
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/unistd.h>
#include <asm/uaccess.h>
#include <asm/segment.h>
#include <linux/buffer_head.h>

#include "app_vxr7200.h"
#include "syna_remotectrl.h"
#include "syna_vmmAPI.h"
#include "syna_fw_update.h"

extern __IO_TIMINGS Syna_IOTimings;
#define VXR7200_UPDATE_FILE  "/data/7200/7200.FullRom"
/***************************************************************************************
 * @Function    : Is_SynaVxr_Update
 * @Description : Check Need to update Synaptics or not
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
 BOOL Is_SynaVxr_Update(struct vxr7200_i2c_data *data)
 {  
     #if 0
     Get_PrivateData();
     if(g_hmd_private.Syna_Update == 1)
         return TRUE;
     else
     #endif
         return FALSE;
 }

 void disable_hdcp(struct vxr7200_i2c_data *data)
{
     uint32_t reg_read;
     uint32_t reg_write;

     reg_read = syna_reg_read(data, 0x200fc0);
    // printk(KERN_INFO " disable_hdcp 0x200fc0= %x\n", reg_read);
     reg_write = reg_read & 0xffffff00;
     //printk(KERN_INFO " disable_hdcp write 0x200fc0 = %x\n", reg_write);
     syna_reg_write(data, 0x200fc0, reg_write);
     reg_read = syna_reg_read(data, 0x200fc0);
     printk(KERN_INFO " disable_hdcp 0x200fc0= %x\n", reg_read);

     reg_read = syna_reg_read(data, 0x200f90);
     //printk(KERN_INFO " disable_hdcp 0x200f90 = %x\n", reg_read);
     reg_write = reg_read & (~BIT(2));
     //printk(KERN_INFO " disable_hdcp write ~BIT(2) = %x\n", (~BIT(2)));
     //printk(KERN_INFO " disable_hdcp write 0x200f90 = %x\n", reg_write);
     syna_reg_write(data, 0x200f90, reg_write);
     reg_read = syna_reg_read(data, 0x200f90);
     printk(KERN_INFO " disable_hdcp 0x200f90 = %x\n", reg_read);

}

/***************************************************************************************
 * @Function    : SynaVxr_FW_Update_Transport(void)
 * @Description : Main Interface for Firmware of synaptics update
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
  int SynaVxr_FW_Update(struct vxr7200_i2c_data *data)
  {
        struct file* filp;
        long l;
        BYTE *dp;
	mm_segment_t old_fs;
	loff_t pos = 0;
	uint32_t i = 0;
	BOOL erase_ret;
	uint8_t  write_data[32];
	#if SYNA_UPDATE_CHECKSUM
	int j = 0;
	uint32_t Packet_checksum = 0;
	uint32_t FlashCheckSum = 0;
	#endif
	uint32_t update_packet = 0;

	data->update_percent = 0;
	pr_info("vxr7200 rom update begin file name :%s \n", &data->rom_name[0]);

	if(strlen(&data->rom_name[0]) < 5){
                printk(KERN_INFO "vxr7200 rom name size < 5\n" );
                return 1;
	}

	filp = filp_open(&data->rom_name[0], 0, 0);
        if (IS_ERR(filp))
        {
                printk(KERN_INFO "Unable open 7200_firmware\n" );
                return 1;
        }
        l = i_size_read(file_inode(filp));
        printk(KERN_INFO " 7200_firmware size = %ld\n", l);
        if (l <= 0 || l  > (512*1024))
        {
                printk(KERN_INFO "Invalid 7200_firmware \n");
                fput(filp);
                return 1;
        }
        dp = vmalloc(l);
        if (dp == NULL)
        {
                printk(KERN_INFO "Out of memory loading 7200_firmware\n");
                fput(filp);
                return 1;
        }

	old_fs = get_fs();
	set_fs(KERNEL_DS);

        if (kernel_read(filp, dp, l, &pos) != l)
        {
                printk(KERN_INFO "Failed to read 7200_firmware\n");
                vfree(dp);
                fput(filp);
		set_fs(old_fs);
                return 1;
        }
        fput(filp);
	set_fs(old_fs);

	disable_hdcp(data);
       // for(i=0;i< 20;i++){
//	        printk(KERN_ERR "7200 rom read buf =%x\n", *(dp+i));
//	}

	erase_ret = SynaVxr_Erase(data);
	mdelay(6000);
//	printk(KERN_ERR "erase_ret =%x\n", erase_ret);

	update_packet = l/PKT_LEN_BT;
	for(i =0;i < update_packet; i++){
		data->update_percent = (int) (100*i/update_packet);
        //	printk(KERN_ERR "update update_percent =%d\n", data->update_percent);
		memcpy(write_data, dp+i*PKT_LEN_BT, PKT_LEN_BT);
		SynaVxr_SPI_Write(data, (uint32_t)(i * PKT_LEN_BT), PKT_LEN_BT, write_data);
		#if SYNA_UPDATE_CHECKSUM
		Packet_checksum = 0;
		for(j=0;j< PKT_LEN_BT;j++)
		    Packet_checksum = Packet_checksum + write_data[j];

		FlashCheckSum = SynaVxr_CheckSum(data, PKT_LEN_BT, i * PKT_LEN_BT);
		if(Packet_checksum != FlashCheckSum)
		{
			printk(KERN_ERR "vxr7200 update failed \n");
			data->update_percent = -100;
			return 2;
		}
		#endif
	}
	data->update_percent = 100;
	pr_info("vxr7200 rom update end\n");
        if(Syna_IOTimings.RC_CMD_Enable == 1)
        {
             pr_info("RC disable");
             syna_rc_set(data, 0x02,0,0,NULL);
             Syna_IOTimings.RC_CMD_Enable = 0;
        }

	syna_reg_write(data, REG_RC_TRIGGER,0xf5);
	mdelay(100);

	return 0;
  }
/***************************************************************************************
 * @Function    :  SynaVxr_USB_Start_Pkt_Handle(void)
 * @Description :  Get Checksum and Erase the Flash
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/ 
 void SynaVxr_Start_Pkt_Handle(struct vxr7200_i2c_data *data)
 {
     BOOL erase_ret;
     erase_ret = SynaVxr_Erase(data);
 }
/***************************************************************************************
 * @Function    :  SynaVxr_USB_Start_Pkt_Handle(void)
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/ 
 void SynaVxr_Data_Pkt_Handle(struct vxr7200_i2c_data *data)
 {
     #if 0  //send 32 byte
     g_syna_transport.Packet_Index = (OUT(3) | (OUT(4) << 8) | (OUT(5) << 16) | (OUT(6) << 24));
     g_syna_transport.write_offset = g_syna_transport.Packet_Index * 32;
     memcpy(g_syna_transport.write_data,&OUT(7),PKT_LEN_BT); 
     //g_syna_transport.Packet_checksum = PacketCheckSum(g_syna_transport.write_data);
     SynaVxr_SPI_Write(g_syna_transport.write_offset,PKT_LEN_BT,g_syna_transport.write_data);
     for(int i = 0 ; i < PKT_LEN_BT; i++)
     g_syna_transport.Packet_checksum =  g_syna_transport.Packet_checksum + g_syna_transport.write_data[i];
     #endif
    
 #if 0 
     uint32_t FlashCheckSum = 0;
     FlashCheckSum = SynaVxr_CheckSum(PKT_LEN_BT,g_syna_transport.write_offset);
     pr_info("Packet:%d,Offset:0x%x,CheckSum: 0x%x",g_syna_transport.Packet_Index,g_syna_transport.write_offset,FlashCheckSum);
#endif
 }
