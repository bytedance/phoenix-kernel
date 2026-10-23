#ifndef _REG_H_
#define	_REG_H_
//
// Special value to trigger the firmware excute the RX command
//
#define REG_RC_TRIGGER                0x2000FC

//
//
//
#define REG_RC_COMMAND                0x200110

//
// Indicate the offset information of t
//
#define REG_RC_OFFSET                 0x200114

//
// Indicate the length information of the command data
//
#define REG_RC_LENGTH                 0x200118

//
// Used to save the command data, content is variable based on different command, total 32 bytes.
//
#define REG_RC_DATA0                  0x200120
#define REG_RC_DATA1                  0x200124
#define REG_RC_DATA2                  0x200128
#define REG_RC_DATA3                  0x20012C
#define REG_RC_DATA4                  0x200130
#define REG_RC_DATA5                  0x200134
#define REG_RC_DATA6                  0x200138
#define REG_RC_DATA7                  0x20013C

//
// Bootloader Status information
//
#define CORE_MCU_BOOTLOADER_STS       0x20010C

//
// Firmware version
//
#define CORE_MCU_FW_VERSION_TELSA     0x200140
#define CORE_MCU_FW_VERSION_LEAF      0x200160

//
// RX HPD pin status
//
#define RX_HPD_PIN_CONFIG             0x210400

//
// RX DP main link lock status
//
#define RX_ML_PHY_LOCK_STATES         0x220110

//
// TX0 HPD status
//
#define TX0_HPD0_PIN_CONFIG           0x300200

//
// TX1 HPD status
//
#define TX1_HPD0_PIN_CONFIG           0x340200

//
// TX0 MST mode
//
#define TX0_ML_COMMON_TX_GENERAL_CTRL 0x31002C

//
// TX1 MST mode
//
#define TX1_ML_COMMON_TX_GENERAL_CTRL 0x35002C

//
// GPU output resolution on TX0
//
#define RX_ML_FRM0_MSA_DIMENSIONS     0x220338

//
// GPU output resolution on TX1
//
#define RX_ML_FRM1_MSA_DIMENSIONS     0x220438

//
// GPIO tx-value
//
#define CORE_GPIO_TX                  0x2000c8


//
// Chip-level reset
//
#define CORE_CLK_RESET                0x200004

#endif
