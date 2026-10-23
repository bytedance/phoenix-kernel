/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : app_vxr7200.c
 *
 * Description : 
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

#include "app_vxr7200.h"
#include "syna_remotectrl.h"
#include "syna_vmmAPI.h"

__IO_TIMINGS Syna_IOTimings;
/***************************************************************************************
 * @Function    : app_vxr7200_init
 * @Description : NO-BLOCK
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
 uint16_t SynaVxr_GetChipID(struct vxr7200_i2c_data *data)
 {
	 uint8_t temp[4];
	 uint16_t ret;
	 SynaVmmRegRead(data, 0x200d38, 4, temp);
	 ret = (uint16_t)(temp[2] | (temp[3] << 8));
	 return ret;
 }
 
/***************************************************************************************
 * @Function    : app_vxr7200_fw_update
 * @Description : 
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
 void app_vxr7200_fw_update(struct vxr7200_i2c_data *data)
 {
	 /*1. Enable the remote update feature*/
	 RCSetCommand(data, RC_ENABLE_RC,5,0,(BYTE *)"VXR00");
	 /*2. Erase the FLASH sector*/
	 SynaVmm_ChipErase(data);
	 /*3. Wait 5 seconds to ensure the SPI flash ready to access write command*/
	 msleep(5000);
	 /*4. Loop to write all the firmware data to the flash*/
	// while(g_system_mode == UPDATE_SYNA)
	// {
		 
	// }
 }
/***************************************************************************************
 * @Function    : SynaVxr_Get_Fw_Version(void)
 * @Description : Run in Init / Execute Once
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
void SynaVxr_Get_Fw_Version(struct vxr7200_i2c_data *data)
{
    uint32_t temp;
    SynaVxr_Set_RC_Enable(data);
    syna_rc_get(data, RC_READ_FROM_MEMORY,0x17F0,0x0F,Syna_IOTimings.firmware_name);
    temp = syna_reg_read(data, CORE_MCU_FW_VERSION_LEAF);
    Syna_IOTimings.Minor_Version = temp;
    Syna_IOTimings.Major_Version = temp >> 8;
    Syna_IOTimings.Build_Version = temp >> 16;
    pr_info("synaptics firmware name:  %s",Syna_IOTimings.firmware_name);  

    if(Syna_IOTimings.firmware_name[0]  ==  0xff) //NULL  BLANK 
    {
        Syna_IOTimings.Major_Version = 0;
        Syna_IOTimings.Minor_Version = 0;
        Syna_IOTimings.Build_Version = 0;
    }
    
    pr_info("synaptics firmware version : %d.%d.%d",Syna_IOTimings.Major_Version,Syna_IOTimings.Minor_Version,Syna_IOTimings.Build_Version);
}
/***************************************************************************************
 * @Function    : SynaVxr_Set_RC_Enable(void)
 * @Description : Run in Init
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
void SynaVxr_Set_RC_Enable(struct vxr7200_i2c_data *data)
{
    if(Syna_IOTimings.RC_CMD_Enable == 0)
    {
        pr_info("RC Enable");
        syna_rc_set(data, 0x01,0x00,0x05,(uint8_t *)"VXR00");
        Syna_IOTimings.RC_CMD_Enable = 1;
    }
}
/***************************************************************************************
 * @Function    : SynaVxr_Get_IOTimings(void)
 * @Description : For Debug Purpose
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
 /* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --start-- */
void SynaVxr_Get_IOTimings(struct vxr7200_i2c_data *data)
{
    uint32_t reg_temp;
    uint8_t  rxtmp = 0;

    SynaVxr_Set_RC_Enable(data);
    /*1. RX Status0 : Link and Video Status*/
    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1810,0x01,&Syna_IOTimings.RX_Status);
    pr_info("[vxr7200] RX Status = 0x%x",Syna_IOTimings.RX_Status);
    /*2. RX_Link_Rate*/
    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1880,0x01,&Syna_IOTimings.RX_Link_Rate);
    pr_info("[vxr7200] RX Link Rate HBR3:0x1E HBR2:0x14 HBR:0x0A RBR:0x06");
    pr_info("[vxr7200] RX Link Rate = 0x%x",Syna_IOTimings.RX_Link_Rate);
    /*3. RX Lanes Count*/
    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1881,0x01,&Syna_IOTimings.Lane_Counts);
    pr_info("[vxr7200] Lane Counts = 0x%x",Syna_IOTimings.Lane_Counts & 0x1F);

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1811,0x01,&rxtmp);
    pr_info("[vxr7200] link training RX_LINK_LOST:0 RX_NO_VIDEO:1 RX_CHECK_AUDIO:6 RX_CONFIGURE_AUDIO:7 RX_IDLE:8 RX_VBID_MUTE:9");
    pr_info("[vxr7200] link training is %d",rxtmp);

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1DA7,0x01,&rxtmp);
    pr_info("[vxr7200] HDCP2.2 Status STATE_UNCONNECTED:0 STATE_AUTH_OK:18(0x12)");
    pr_info("[vxr7200] HDCP2.2 Status is 0x%x",rxtmp);

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x19EF,0x01,&rxtmp);
    pr_info("[vxr7200] HDCP1.4 Status RHDCP_IDLE:0 RHDCP_AUTH_OK:5 RHDCP_AUTH_FAIL:6 RHDCP_ENC_ON:7 RHDCP_ENC_OFF:8");
    pr_info("[vxr7200] HDCP1.4 Status is 0x%x",rxtmp);

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1851,0x01,&rxtmp);
    pr_info("[vxr7200] DPCD Mapping HBR3:0x1E HBR2:0x14 HBR:0x0A RBR:0x06");
    pr_info("[vxr7200] DPCD 01H = 0x%x",rxtmp);

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1852,0x01,&rxtmp);
    pr_info("[vxr7200] DPCD Mapping 0xc4:4lane 0xc2:2lane 0xc1:1lane");
    pr_info("[vxr7200] DPCD 02H = 0x%x",rxtmp);

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1730,0x01,&rxtmp);
    pr_info("[vxr7200] DSC&FEC Capable = 0x%x",rxtmp);
    if(rxtmp & 0x01) printk("DSC enbale \n");
    if(rxtmp & 0x02) printk("FEC enbale \n");

    /*4. Vtotal Htotal*/
    reg_temp = syna_reg_read(data, 0x220830);
    Syna_IOTimings.Vtotal =  (reg_temp >> 16)&0xffff;
    Syna_IOTimings.Htotal =  reg_temp & 0xffff;
    pr_info("[vxr7200] 0x220830 Vtotal = %d, Htotal = %d",Syna_IOTimings.Vtotal, Syna_IOTimings.Htotal);
    /*5. Vactive Hactive*/
    reg_temp = syna_reg_read(data,0x220838);
    Syna_IOTimings.Vactive =  (reg_temp >> 16)&0xffff;
    Syna_IOTimings.Hactive =  reg_temp & 0xffff;
    pr_info("[vxr7200] 0x220838 Vactive = %d, Hactive = %d",Syna_IOTimings.Vactive, Syna_IOTimings.Hactive);
    Syna_IOTimings.Frame_Rate = SynaVxr_FrameRate(data); 
    pr_info("[vxr7200] FrameRate = %d", (uint32_t)Syna_IOTimings.Frame_Rate);
    Syna_IOTimings.Pclk = Syna_IOTimings.Frame_Rate * Syna_IOTimings.Vtotal * Syna_IOTimings.Htotal;
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --end-- */

  // pr_info("PCLK = %f",Syna_IOTimings.Pclk);
}

/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --start-- */
// 1 rx link failed
// 返回值  0 ok  其他错误
uint8_t SynaVxr_Get_Reg_Status(struct vxr7200_i2c_data *data)
{
    uint8_t  rxtmp = 0;

    SynaVxr_Set_RC_Enable(data);

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1810,0x01,&rxtmp);
    pr_info("[vxr7200] RX(TX0) Status = 0x%x",rxtmp);
    if(rxtmp==0) return -1; // link failed

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1880,0x01,&rxtmp);
    pr_info("[vxr7200] RX Link Rate = 0x%x",Syna_IOTimings.RX_Link_Rate);
    if(rxtmp!=0x14) return -2;

    //RX Lanes Count
    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1881,0x01,&rxtmp);
    pr_info("[vxr7200] Lane Counts = 0x%x",(rxtmp & 0x1F));
    if((rxtmp & 0x1F)==0x0) return -3;

    syna_rc_get(data, RC_READ_FROM_MEMORY,0x1811,0x01,&rxtmp);
    pr_info("[vxr7200] link training is %d",rxtmp);
    if(rxtmp==0) return -4;

    return 0;
}
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --end-- */

/***************************************************************************************
 * @Function    : Video IN or Not
 * @Description : When Plug in USB Cable, detect it video in or not
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
BOOL SynaVxr_IsVideoIn(struct vxr7200_i2c_data *data)
{
    uint32_t temp;
    uint16_t va,ha;
    temp = syna_reg_read(data, 0x220838);
    va = (temp >> 16)&0xffff;
    ha = temp & 0xffff;

//    pr_info("[vxr7200] va=%d, ha=%d\n",va, ha);
    if(((va == 3840) && (ha == 2160)) || ((va == 3664) && (ha == 1920)) || ((va == 3664) && (ha == 3840)))
    {
        pr_info("[vxr7200] Video In");
        return TRUE;
    }
    else
    {
        pr_info("[vxr7200] No Video");
        return FALSE;
    }
}
/***************************************************************************************
 * @Function    : DP PIXEL CLK
 * @Description : When Plug in USB Cable, detect it video in or not
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
float SynaVxr_FrameRate(struct vxr7200_i2c_data *data)
{
    uint32_t Cnts;
    uint32_t nFrame;
    uint32_t nClk;  
    uint32_t raw_reg[3];   
 
    raw_reg[0] = syna_reg_read(data, 0x220814);
    raw_reg[1] = syna_reg_read(data, 0x220804);
    raw_reg[2] = syna_reg_read(data, 0x200008);
    pr_info("SynaVxr_FrameRate =%x =%x = %x\n",raw_reg[0], raw_reg[1], raw_reg[2]);
    Cnts = raw_reg[0];
    nFrame = raw_reg[1] & 0xFF;
    nClk = ( (raw_reg[2]>> 16) & 0x3FF );
    return (float)(( nClk * nFrame * 1000000.0f / Cnts ));
}
/***************************************************************************************
 * @Function    : void SynaVxr_Erase 
 * @Description : When Plug in USB Cable, detect it video in or not
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
BOOL SynaVxr_Erase(struct vxr7200_i2c_data *data)
{
    BOOL ret;
    int  i;
    uint8_t m_data[2] = {0xff,0xff};

    SynaVxr_Set_RC_Enable(data);
    //syna_rc_set(data, 0x01,0x00,0x05,(uint8_t *)"VXR00");
    mdelay(100);
    pr_info("Erase the Synaptics chip ...");
    for(i = 0; i < 8; i++)
    {
        m_data[0] = i;
        m_data[1] = 0x30;
        ret = syna_rc_set(data, RC_FLASH_ERASE, 0x00, 0x02,(uint8_t *)m_data);
        msleep(500);
    }
    if(ret)
    pr_info("Erase Done!");
    else
    pr_info("Erase Failed!");
    return ret;
}
/***************************************************************************************
 * @Function    : SynaVxr_SPI_Write 
 * @Description : 
* @Input        : len: 1 - 32
 * @Ouptut      : 
 ****************************************************************************************/
void SynaVxr_SPI_Write(struct vxr7200_i2c_data *data, uint32_t Offset,uint8_t len, uint8_t *pdata)
{
    SynaVxr_Set_RC_Enable(data);
//    for(int i = 0; i <  len; i++)
//    {
//        pr_info("write data start from 0x%x is 0x%x",Offset , *(pdata + i));
//    }
    syna_rc_set(data,0x20,Offset,len,pdata);
}
/***************************************************************************************
 * @Function    : SynaVxr_SPI_Read
 * @Description : 
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
void SynaVxr_SPI_Read(struct vxr7200_i2c_data *data, uint32_t Offset,uint8_t len, uint8_t *pdata)
{
    int i;

    SynaVxr_Set_RC_Enable(data);
    syna_rc_get(data, 0x30,Offset,len,pdata);
    for(i = 0; i <  len; i++)
    {
        pr_info("read data start from 0x%x is 0x%x",Offset , *(pdata + i));
    }
}

/***************************************************************************************
 * @Function    : SynaVxr_SPI_RW_Cmd
 * @Description : syna spiw 00000000 04 01234567     0 - 5 - 10 -19 -22
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
 void SynaVxr_SPI_RW_Cmd(void)
 {
#if 0
    uint32_t offset;
    uint8_t data[32];
    uint8_t  len = 4;
    if((g_cmdline.PacketData[0] == 's')&&
      (g_cmdline.PacketData[1] == 'y')&&
      (g_cmdline.PacketData[2] == 'n')&&
      (g_cmdline.PacketData[3] == 'a')&&
      (g_cmdline.PacketData[4] == ' ')&&
      (g_cmdline.PacketData[5] == 's')&&
      (g_cmdline.PacketData[6] == 'p')&&
      (g_cmdline.PacketData[7] == 'i'))
    {
        pr_msg("%s",g_cmdline.PacketData);
        if(g_cmdline.PacketData[8] == 'w')
        {
            offset = String_To_U32(&g_cmdline.PacketData[10],8);
            len = String_To_U32(&g_cmdline.PacketData[19],2);
            String_To_ByteArray(&g_cmdline.PacketData[22],data,len);
            pr_info("offset = 0x%x, len = 0x%x",offset,len);
            for(int i = 0; i < len; i++)
            {
                pr_info("data[%d] = 0x%x", i , data[i]);
            }
            SynaVxr_SPI_Write(offset,len,data);
        }
        else if(g_cmdline.PacketData[8] == 'r')
        {
            offset = String_To_U32(&g_cmdline.PacketData[10],8);
            len = String_To_U32(&g_cmdline.PacketData[19],2);
            pr_info("offset = 0x%x, len = 0x%x",offset,len);
            SynaVxr_SPI_Read(offset,len,data);
        }
    }
#endif
 }
/***************************************************************************************
 * @Function    : Syna_CheckSum
 * @Description : 
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
 uint32_t SynaVxr_CheckSum(struct vxr7200_i2c_data *data, uint32_t length, uint32_t offset)
 {
     uint8_t checksum[4];
     uint32_t ret = 0;

     syna_rc_setget(data, RC_CAL_EEPROM_CHECKSUM,offset,length,NULL,4,checksum);
     ret = checksum[0] | (checksum[1] << 8) | (checksum[2] << 16) | (checksum[3] << 24);
     //pr_info("checksum = 0x%x",ret);
     return ret;
 }
/***************************************************************************************
 * @Function    : SynaVxr_CheckSum_Cmd
 * @Description : syna checksum 00000001(len) 00000000(offset)
 * @Input       : 
 * @Ouptut      : 
 ****************************************************************************************/
 void SynaVxr_CheckSum_Cmd(void)
 {
	#if 0
     uint32_t len,offset;
    if((g_cmdline.PacketData[0] == 's')&&
      (g_cmdline.PacketData[1] == 'y')&&
      (g_cmdline.PacketData[2] == 'n')&&
      (g_cmdline.PacketData[3] == 'a')&&
      (g_cmdline.PacketData[4] == ' ')&&
      (g_cmdline.PacketData[5] == 'c')&&
      (g_cmdline.PacketData[6] == 'h')&&
      (g_cmdline.PacketData[7] == 'e')&&
      (g_cmdline.PacketData[8] == 'c')&&
      (g_cmdline.PacketData[9] == 'k')&&
      (g_cmdline.PacketData[10] == 's')&&
      (g_cmdline.PacketData[11] == 'u')&&
      (g_cmdline.PacketData[12] == 'm'))
    {
        pr_msg("%s",g_cmdline.PacketData);
        offset = String_To_U32(&g_cmdline.PacketData[23],8);
        len = String_To_U32(&g_cmdline.PacketData[14],8);
        pr_info("len = 0x%x, offset = 0x%x", len, offset);
        pr_info("checksum = %x",SynaVxr_CheckSum(len,offset));
    }
	#endif
 }
