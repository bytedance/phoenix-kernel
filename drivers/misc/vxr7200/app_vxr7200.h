/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : app_vxr7200.h
 *
 * Description : According to <Synaptics VXR series VR bridge chip I2C 
 *                             interface remote control application note V1.2>
 *
 * Author : 
 *
 * Date : 
 *
 * ***************************************************************************************/
 #ifndef APP_VXR7200_H
 #define APP_VXR7200_H

 #include "syna_interface.h"
 #include "syna_general.h"

 void SynaVxr_Set_RC_Enable(struct vxr7200_i2c_data *data);
 void SynaVxr_Get_Fw_Version(struct vxr7200_i2c_data *data);
 void SynaVxr_Get_IOTimings(struct vxr7200_i2c_data *data);
 void app_vxr7200_fw_update(struct vxr7200_i2c_data *data);
 uint16_t SynaVxr_GetChipID(struct vxr7200_i2c_data *data);
 BOOL SynaVxr_Erase(struct vxr7200_i2c_data *data);
 float SynaVxr_FrameRate(struct vxr7200_i2c_data *data);
 BOOL SynaVxr_IsVideoIn(struct vxr7200_i2c_data *data);

 void SynaVxr_SPI_Write(struct vxr7200_i2c_data *data, uint32_t Offset,uint8_t len, uint8_t *pdata);
 void SynaVxr_SPI_Read(struct vxr7200_i2c_data *data, uint32_t Offset,uint8_t len, uint8_t *pdata);
 void SynaVxr_SPI_RW_Cmd(void);
 uint32_t SynaVxr_CheckSum(struct vxr7200_i2c_data *data, uint32_t length, uint32_t offset);
 void SynaVxr_CheckSum_Cmd(void);
 /* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --start-- */
 uint8_t SynaVxr_Get_Reg_Status(struct vxr7200_i2c_data *data);
/* Modified by PICO_Driver dean.ji for bug 66342 : 插拔DP黑屏   --end-- */

 typedef struct{
	 BYTE fw_status;
 }__SYNA_FW;

 typedef struct{
     // RC Enable 
     // 1 Enabled
     // 0 Disabled
     uint8_t RC_CMD_Enable;
     // Firmware Version
     uint8_t Major_Version;
     uint8_t Minor_Version;
     uint8_t Build_Version;
     // Firmware Name
     uint8_t firmware_name[30];
     uint8_t RC_CMD_EN;
     // RX_Status === OFFSET: 1810
     // 0: training Fail         
     // 1: training successful but no video
     // 2: check if there is a audio
     // 3: configure the audio
     // 8: idle
     // 9: vbid mute     
     uint8_t RX_Status;
     // RX_Link_Rate === OFFSET:1880
     // 0x1E - HBR3
     // 0x14 - HBR2
     // 0x0a - HBR
     // 0x06 - RBR
     uint8_t RX_Link_Rate;    
     // Lane Counts === OFFSET:1881
     uint8_t Lane_Counts;
     // Htotal & Vtotal == REG: 0x220830
     uint16_t Vtotal; //[31:16]
     uint16_t Htotal; //[15:0]
     // Vactive & Hactive == REG: 0x220838
     uint16_t Vactive; // [31:16]
     uint16_t Hactive; // [15:0]
     float Frame_Rate;
     float Pclk;
     
 }__IO_TIMINGS;
 #endif
