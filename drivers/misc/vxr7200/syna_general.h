#ifndef _GENERAL_H_
#define	_GENERAL_H_
#include "syna_reg.h"
//#include "VmmExternAPI.h"
//#include "VmmSPIAPI.h"
//#include "VmmRemoteCtrlAPI.h"

#if 0
#define VXR7200_I2C_ADDR  (0x39<<1)
#define BIT( n )	( 1 << (n) )

#define ARRAY_SIZE( ar ) ( sizeof( (ar) ) / sizeof( (ar)[ 0 ] ) )

#ifndef _MCCS_
#define EEPROM_UNIT_SIZE 32
#elif defined (_WINI2CDDC_)
#define EEPROM_UNIT_SIZE 256
#else
#define EEPROM_UNIT_SIZE 64
#endif

#define ERR_OK				0x0
#endif

#define BYTE     uint8_t
#define WORD     uint32_t
#define DWORD    uint64_t
#define U16      uint16_t
#define ULONG    uint32_t
#define UINT8    uint8_t
#define UINT16   uint16_t
#define UINT32   uint32_t
#define UINT64   uint64_t
#define PUINT8   uint8_t *
#define PUINT16  uint16_t *
#define PUINT32  uint32_t *
typedef enum
{
        FALSE,
        TRUE
}BOOL;

typedef enum
{
	RC_COMMAND_SUCCESS = 0,
	RC_COMMAND_INVALID,
	RC_COMMAND_UNSUPPORT,
	RC_COMMAND_FAILED,
	RC_COMMAND_DISABLED,
}RC_STATUS;

typedef enum 
{
	RC_ENABLE_RC = 1,
	RC_DISABLE_RC,
	RC_GET_ID,
	RC_GET_VERSION,
	RC_GET_TYPE,
	RC_GET_CAPABILITIES,
	RC_COPY_EEPROM = 0x10,				// from I2C to SPI
	RC_CAL_EEPROM_CHECKSUM,
	RC_READ_INTERNAL_EEPROM,
	RC_READ_SPI_STATUS,
	RC_FLASH_ERASE,
	RC_BOOT_FROM_MEMORY,
	RC_WRITE_TO_EEPROM = 0x20,
	RC_WRITE_TO_MEMORY,
	RC_WRITE_TO_DPCD0,
	RC_WRITE_TO_DPCD1,
	RC_WRITE_TO_DPCD2,
	RC_SEND_SPI_COMMAND,
	RC_WRITE_TO_HDCP_EEPROM,
	RC_READ_FROM_EEPROM = 0x30,
	RC_READ_FROM_MEMORY,
	RC_READ_FROM_DPCD0,
	RC_READ_FROM_DPCD1,
	RC_READ_FROM_DPCD2,
	RC_UPDATE_TX0 = 0x40,
	RC_UPDATE_TX1,
	RC_UPDATE_TX2,
	RC_READ_RX_EDID = 0x50,
	RC_READ_TX0_EDID,
	RC_READ_TX1_EDID,
	RC_READ_TX2_EDID,
	RC_PA_ACTION	= 0x60,
	RC_CFG_PTG0,
	RC_CFG_PTG1,
	RC_CFG_PTG2,
	
}RC_COMMAND;


#endif
