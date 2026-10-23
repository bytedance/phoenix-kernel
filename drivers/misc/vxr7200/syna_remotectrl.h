/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : syna_remotectrl.h
 *
 * Description : 
 *
 * Author :   
 *
 * Date : 
 *
 * ***************************************************************************************/
 #ifndef SYNA_REMOTECTRL_H
 #define SYNA_REMOTECTRL_H

 #include "vxr7200_i2c.h"
// #include "user_config.h"
// #include "user_define.h"
 #include "syna_general.h"
 #define MAX_I2C_RETRY 3
 RC_STATUS SynaVmmRegWrite(struct vxr7200_i2c_data *data, uint32_t regaddr,uint32_t size,uint8_t *pData);
 RC_STATUS SynaVmmRegRead(struct vxr7200_i2c_data *data, uint32_t regaddr,uint32_t size,uint8_t *pData);
 RC_STATUS SynaVmmRegWriteEx(struct vxr7200_i2c_data *data, uint32_t regaddr,uint32_t size,uint8_t *pData);
 
 RC_STATUS	RCSetCommand( struct vxr7200_i2c_data *data, BYTE byCmd, ULONG u32TotalLength, ULONG u32Offset, BYTE	*pData );
 RC_STATUS	RCGetCommand( struct vxr7200_i2c_data *data, BYTE byCmd, ULONG u32TotalLength, ULONG u32Offset, BYTE	*pData );
 RC_STATUS	RCSetGetCommand(struct vxr7200_i2c_data *data, BYTE byCmd, ULONG u32Length, ULONG u32Offset, BYTE *pSetData, BYTE wReadLen, BYTE *pReadData );
 
 #endif
