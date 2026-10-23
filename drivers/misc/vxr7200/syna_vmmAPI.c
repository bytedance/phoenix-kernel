/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : syna_vmmAPI.c
 *
 * Description : 
 *
 * Author : Solen Liu  
 *
 * Date : 2019/04/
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

#include "syna_vmmAPI.h"
#include "syna_remotectrl.h"
/* **************************************************************************************
 * Function     :  SynaVmm_VerifyData
 * Description  :  Verify the local EEPROM file
 * Input data   :  pu8Data: Local file data
 *       					 u32Length: File size
 * Output data  :  the value is 0 if there is no error occur, 
 *                 otherwise non-zero value is returned as error code
 *                 0      --- Valid
 *                 Bit 0  --- EDID BASE
 *              	 Bit 1  --- EDID EXTERN
 *              	 Bit 2  --- Configuration Block 0
 *              	 Bit 3  --- Configuration Block 1
 *              	 Bit 4  --- firmware size error
 *              	 Bit 5  --- firmware checksum error
 *-------------+-----------------------------------------------------------
 |  EDID  BASE |  128 Byte
 +-------------+-----------------------------------------------------------
 |  EDID  EXT  |  128 Byte
 +-------------+-----------------------------------------------------------
 |  CONFIG 0   |  256 Byte
 +-------------+-----------------------------------------------------------
 |  CONFIG 1   |  512 Byte
 +-------------+-----------------------------------------------------------
 |  FW         |  < 64K + 17
 +-------------+-----------------------------------------------------------
 * ***************************************************************************************/
 UINT32 SynaVmm_VerifyData(__in PUINT8 pu8Data, __in UINT32 u32Length)
 {
		int		nOffset = 0, i;
	 	int		nChecksum = 0;
		int		nResult = 0;
		int		nCount = 0;
		if(u32Length < 0x400){
			pr_err("data size error");
			return 0x80;		// data size error
		}
    /*1. Check EDID-BASE 128*/
		nOffset		= 0;
		nChecksum	= 0;
		for(i = 0; i < 128; i++){
			nChecksum += pu8Data[nOffset + i];
		}
		if(nChecksum & 0xFF){
			pr_err("EDID base block checksum error");
			nResult |= 0x1;	// EDID base block checksum error
		}
		/*2. Check EDID-External 128*/
		nOffset		= 128;
		nChecksum	= 0;
		for(i = 0; i < 128; i++){
			nChecksum += pu8Data[nOffset + i];
		}
		if(nChecksum & 0xFF){
			pr_err("EDID extern block checksum error");
			nResult |= 0x2;	// EDID extern block checksum error
		}
		/*3. Configuration 0*/
		nOffset = 0x100;
		nChecksum = 0;
		for(i = 0; i < 256; i++){
			nChecksum += pu8Data[nOffset + i];
		}
		if(nChecksum & 0xFF){
			pr_err("Configuration block0 checksum error");
			nResult |= 0x4;	// Configuration block0 checksum error
		}
		/*4. Configuration 1*/
		nOffset = 0x200;
		nChecksum = 0;
		for( i = 0; i < 512; i++ ){
			nChecksum += pu8Data[ nOffset + i ];
		}
		if(nChecksum & 0xFF){
			pr_err("Configuration block1 checksum error");
			nResult |= 0x8;	// Configuration block0 checksum error
		}
		/*5. Firmware*/
		nOffset = 0x400;
		nCount = ( pu8Data[ nOffset ] << 8 ) + pu8Data[ nOffset + 1 ];
		if( nCount >= 0xFFFF ){
			pr_err("firmware size error");
			nResult |= 0x10;
		}
		else {
			nChecksum = 0;
			for(i = 0; i < nCount + 17; i++){
				nChecksum += pu8Data[nOffset + i];
			}
			if(nChecksum & 0xFF){
				pr_err("firmware checksum error");
				nResult |= 0x10;	// firmware checksum error
			}
		} 
		return nResult;
 }
/***************************************************************************************
 * @Function    : SynaVmm_ChipErase
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
 RC_STATUS SynaVmm_ChipErase(struct vxr7200_i2c_data *data)
 {
	UINT8 i;
	RC_STATUS nRet;

        for(i = 0; i < 8;i++){
		nRet |=	SynaVmm_SectorErase(data, i);
	}

	return nRet;
 }
/***************************************************************************************
 * @Function    : SynaVmm_SectorErase
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
 RC_STATUS SynaVmm_SectorErase(struct vxr7200_i2c_data *data, UINT8 sector)
 {
	RC_STATUS nRet;
	UINT8 Data_Bt[2];

	Data_Bt[0] = 0x30;
	Data_Bt[1] = sector;
        nRet = RCSetCommand(data, RC_FLASH_ERASE,2,0,Data_Bt);

        return nRet;
 }

