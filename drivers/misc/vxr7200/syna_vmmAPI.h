/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : 
 *
 * Description : transplant VmmExternalAPI
 *
 * Author : Solen Liu  
 *
 * Date : 2019/04/
 *
 * ***************************************************************************************/
 #ifndef SYNA_VMMAPI_H
 #define SYNA_VMMAPI_H
 
 #include "syna_general.h"
 #include "vxr7200_i2c.h"
 
 #ifndef __in
 #define __in
 #endif

 #ifndef __out
 #define __out
 #endif
 
 #define ERR_SUCCESS				  0
 #define ERR_UNSUPPORTED_CHIP	0xF0
 #define ERR_CANCELLED			  0xF1
 #define ERR_CHECKSUM					0xF2
 #define ERR_MISMATCH_CHIP		0xF3
 #define ERR_UNKNOWN					-1L
 
 typedef	enum
 {
	 CHIP_PRIUS          = 0, 
	 CHIP_TESLA,          // VMM2xxx chip
	 CHIP_LEAF,			      // VMM3xxx chip
	 CHIP_PANAMERA,            // 
	 CHIP_UNKNOW	       = 0xFF// Unknown
 }CHIP_TYPE;
 
 typedef enum
{
	RUNNING_BOOTLOADER,	// Current code is running in bootloader (no firmware)
	RUNNING_FIRMWARE	// Current code is running in firmware 
}RUNNING_TYPE;

 typedef enum
 {
	 GPU_MASK_NVIDIA     = 1,
	 GPU_MASK_AMD		= 2,
	 GPU_MASK_INTEL	    = 4,
	 GPU_MASK_WiGig	    = 8,
 }GPU_MASK;
 
 typedef struct
 {
    UINT32 ConfigVersion             :8;
    UINT32 BuildVersion              :8;
    UINT32 MajorVersion              :8;
    UINT32 MinorVersion              :8;
 }VERSIONINFO_t;
 
 typedef struct
 {
         UINT32 BLVersion                 :8;
         UINT32 GPIO_BootStrap            :8;
         UINT32 BLErrorCode               :8;
         UINT32 IsBootloader              :1;
         UINT32                           :3;
         UINT32 Config1Chk                :1;
         UINT32 Config0Chk                :1;
         UINT32 HDCPChk                   :1;
         UINT32 FWChk                     :1;
 }reg;
 typedef union
 {   
	 UINT8 u8Data[4];
   reg m_reg;
 }BOOTLOADERINFO_t;
 typedef struct
 {
     UINT8  MajorChipID;
     UINT8  MinorChipID;
 }SYSTEM_ID_t;
 typedef struct
 {
	SYSTEM_ID_t		          SystemID;
	int                       ChipType;
	int                    RunningType;
	VERSIONINFO_t	       VersionInfo;
	BOOTLOADERINFO_t    BootloaderInfo;
 }VMM_INFO, *PVMM_INFO;

 UINT32 SynaVmm_VerifyData(__in PUINT8 pu8Data, __in UINT32 u32Length);
 RC_STATUS SynaVmm_ChipErase(struct vxr7200_i2c_data *data);
 RC_STATUS SynaVmm_SectorErase(struct vxr7200_i2c_data *data, UINT8 sector);
#if 0
 UINT32 SynaVmm_GetDeviceInfo(__out PVMM_INFO  pVmmInfo);
 UINT8 SynaVmm_GetChipType(struct vxr7200_i2c_data *data);
#endif
 #endif
