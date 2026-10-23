/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : syna_fw_update.h
 *
 * Description : firmware update api for vxr7200
 *
 * Author :   
 *
 * Date : 
 *
 * ***************************************************************************************/
 #ifndef SYNA_FW_UPDATE_H
 #define SYNA_FW_UPDATE_H
 #include "syna_interface.h"
 #include "syna_general.h"
 
 #define PKT_LEN_BT  32
 #define SYNA_UPDATE_CHECKSUM 1
 
 
 BOOL Is_SynaVxr_Update(struct vxr7200_i2c_data *data);
// void SynaVxr_Enter_Update(void);
// void SynaVxr_Clear_Update(void);
 void SynaVxr_Start_Pkt_Handle(struct vxr7200_i2c_data *data);
 void SynaVxr_Data_Pkt_Handle(struct vxr7200_i2c_data *data);
 int  SynaVxr_FW_Update(struct vxr7200_i2c_data *data);

 typedef enum{
     SYNA_UPDATE_READY,    //PURPLE ON 
     SYNA_UPDATE_TRANSFER, //PURPLE BLINK
     SYNA_UPDATE_NONEED    //NO NEED
 }__SYNA_UPDATE_STATUS;
 
 
 
 typedef struct{
     uint32_t Packet_Index; // From 0 - 16383     
     uint32_t checksum;
     uint32_t Packet_checksum;
     uint32_t write_offset;
     uint8_t  write_data[32];
 }__SYNA_UPDATE_TRANSPORT;
 
 #endif
