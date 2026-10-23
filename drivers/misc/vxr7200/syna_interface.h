/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : syna_interface.h
 *
 * Description : 
 *
 * Author :  
 *
 * Date : 
 *
 * ***************************************************************************************/
 #ifndef SYNA_INTERFACE_H
 #define SYNA_INTERFACE_H
 
 #include "vxr7200_i2c.h"
 #define READBACK_CONFIRM  0
 
 void syna_reg_write(struct vxr7200_i2c_data *data, uint32_t reg,uint32_t wrdata);
 uint32_t syna_reg_read(struct vxr7200_i2c_data *data, uint32_t reg);
 void syna_rc_get(struct vxr7200_i2c_data *data, uint8_t cmdtype, uint32_t offset, uint32_t length, uint8_t *pdata);
 bool syna_rc_set(struct vxr7200_i2c_data *data, uint8_t cmdtype, uint32_t offset, uint32_t length, uint8_t *pdata);
 void syna_rc_setget(struct vxr7200_i2c_data *data, uint8_t cmdtype, uint32_t offset, uint32_t wr_len_bt, uint8_t *pwrite, uint32_t rd_len_bt, uint8_t *pread);
 #endif
