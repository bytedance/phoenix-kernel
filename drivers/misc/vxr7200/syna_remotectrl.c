/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : syna_remotectrl.c
 *
 * Description : transplant VmmRemoteCtrlAPI.cpp here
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

#include "syna_remotectrl.h"

#define UNIT_SIZE 32
#define MSGQ_I2C_REMOTE_CONTROL_COMMAND    0xF2
#define MAX_WAIT_TIME 2000

/* **************************************************************************************
 * Function     : SynaVmmRegWrite
 * Description  : Write Data to register 
 * Input data   : 
 * Output data  : 
 * ***************************************************************************************/
 RC_STATUS SynaVmmRegWrite(struct vxr7200_i2c_data *data, uint32_t regaddr,uint32_t size,uint8_t *pData)
 {
    int ret;
    struct i2c_client *client = data->client;
    u8 temp[50];
    temp[0] = regaddr;
    temp[1] = regaddr>>8;
    temp[2] = regaddr>>16;
    temp[3] = regaddr>>24;
    memcpy(temp+4,pData,size);
	
    ret = i2c_master_send(client, temp, size+4);
    
    if(ret != 1){
        pr_err("SynaVmmRegWrite Failed to write %8x",regaddr);
        return RC_COMMAND_FAILED;
    }
    return RC_COMMAND_SUCCESS;
 }
/* **************************************************************************************
 * Function     : SynaVmmRegRead
 * Description  : Read Data from register 
 * Input data   : 
 * Output data  : 
 * ***************************************************************************************/
 RC_STATUS SynaVmmRegRead(struct vxr7200_i2c_data *data, uint32_t regaddr,uint32_t size, uint8_t *pData)
 {
	int ret = 0;
    	u8 temp[4];
	struct i2c_client *client = data->client;
	struct i2c_msg msgs[2];

    	temp[0] = regaddr;
    	temp[1] = regaddr>>8;
    	temp[2] = regaddr>>16;
    	temp[3] = regaddr>>24;

        msgs[0].addr = client->addr;
        msgs[0].len = 4;
        msgs[0].buf = temp;
        msgs[0].flags = 0;

        msgs[1].addr = client->addr;
        msgs[1].len = size;
        msgs[1].buf = pData;
        msgs[1].flags = I2C_M_RD;

        ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
        if (ret < 0)
                return RC_COMMAND_FAILED;
    
        return RC_COMMAND_SUCCESS;
 }
/* **************************************************************************************
 * Function     : SynaVmmRegWriteEx
 * Description  : Read Data from register 
 * Input data   : 
 * Output data  : 
 * ***************************************************************************************/
 RC_STATUS SynaVmmRegWriteEx(struct vxr7200_i2c_data *data, uint32_t regaddr, uint32_t size, uint8_t *pData)
 {
    uint8_t    byRetry = 0;
    //uint8_t    byaData[size];
    uint8_t    byaData[256];  //Fix later
    int	       ret;

    while(byRetry++ < MAX_I2C_RETRY)
    {
        ret = SynaVmmRegWrite(data, regaddr,size,pData);
        if(ret != RC_COMMAND_SUCCESS)
            return ret;
        ret = SynaVmmRegRead(data, regaddr,size,byaData);
        if(ret != RC_COMMAND_SUCCESS)
            return ret;
        if(memcmp( pData, byaData, size ) == 0 )
            return RC_COMMAND_SUCCESS;
        pr_info("Retry register write at index %08x %d time",regaddr,byRetry);
    }
    pr_err("Keep retry register write at index %08x failed",regaddr);
    return RC_COMMAND_FAILED;
 }
/* **************************************************************************************
 * Function     : SynaVmmRegWriteEx
 * Description  : Read Data from register 
 * Input data   : 
 * Output data  : 
 * ***************************************************************************************/
 RC_STATUS  RCSetCommand(struct vxr7200_i2c_data *data, BYTE byCmd, ULONG u32TotalLength, ULONG u32Offset, BYTE    *pData )
 {
    RC_STATUS nRet;
    BYTE      byaData[UNIT_SIZE]={0};
    DWORD     dwTime;
    ULONG     u32Length;
    DWORD     dwaVal[4];
    BOOL      isRetry = FALSE;
    int       try_times = 0;
    //char cB[256]; 
    while(u32TotalLength)
    {
        if( u32TotalLength > UNIT_SIZE )
            u32Length = UNIT_SIZE;
        else
            u32Length = u32TotalLength;  
        if(u32Length)
        {
            //1. Write data
            memcpy(byaData, pData, u32Length);
            nRet = SynaVmmRegWriteEx(data, REG_RC_DATA0, (BYTE)(((u32Length + 3) / 4)* 4) , byaData);
            if(nRet != RC_COMMAND_SUCCESS)
            {
                pr_err("Write data register failed: %d",nRet);
                return nRet;
            }
            //2. Write command, offset and length
            byCmd |= 0x80;  
            dwaVal[0] = ( byCmd << 16 );
            dwaVal[1] = u32Offset;
            dwaVal[2] = u32Length;
            nRet = SynaVmmRegWriteEx(data, REG_RC_COMMAND,3 * 4,(BYTE*)dwaVal);
            if(nRet != RC_COMMAND_SUCCESS)
            {
                pr_err("Write CMD,offset and length register failed: %d",nRet);
                return nRet;
            }     
        }
        //3. trigger the command
        dwaVal[0] = MSGQ_I2C_REMOTE_CONTROL_COMMAND;
        nRet = SynaVmmRegWrite(data, REG_RC_TRIGGER, 4, (BYTE*)dwaVal);
        if(nRet!= RC_COMMAND_SUCCESS)
        {
            pr_err( "Write command register failed" );
            return nRet;
        }
        //4. Wait command complete
        //dwTime = HAL_GetTick() + MAX_WAIT_TIME;
        do
        {
	    msleep(10);
	    try_times = try_times + 1; 
            nRet = SynaVmmRegRead(data, REG_RC_COMMAND, 4, (BYTE*)dwaVal);// read back both command and status register
            //if((dwaVal[0] & 0x800000)&&(HAL_GetTick()>dwTime))  //ACTIVE ING TILL TIMEOUR
            if((dwaVal[0] & 0x800000) && (try_times > 100))  //ACTIVE ING TILL TIMEOUR
            {
                nRet = SynaVmmRegRead(data, REG_RC_TRIGGER, 4, (BYTE*)byaData);
                if(*(WORD *)byaData)
                    nRet = RC_COMMAND_UNSUPPORT; //exit here
                else 
                { //retry here
                    if(!isRetry )
                    {
                        isRetry = TRUE;
                        pr_info("Retry to trigger the register again");
                        // trigger the command
                        dwaVal[ 0 ] = MSGQ_I2C_REMOTE_CONTROL_COMMAND;
                        nRet = SynaVmmRegWrite(data, REG_RC_TRIGGER, 4, (BYTE*)dwaVal);
                        if(nRet != RC_COMMAND_SUCCESS)
                        {
                            pr_err( "Write command register failed" );
                            return nRet;
                        }
                        dwTime += MAX_WAIT_TIME;
                        continue;
                    }
                    else
                    {
                        pr_info("Already retry on other registers");
                    }
                    nRet = RC_COMMAND_FAILED;
                }
            break;
          }
        }while((nRet == RC_COMMAND_SUCCESS)&&(dwaVal[0] & 0x800000)); 
        
        if(nRet != RC_COMMAND_SUCCESS)
            return nRet;
        else if(dwaVal[0] & 0xFF000000 )
        {   // [31:24]:0 the command is successful
            dwaVal[0] = (dwaVal[0] >> 24);
            if(dwaVal[0] == RC_COMMAND_DISABLED)
            {
                RCSetCommand(data, RC_ENABLE_RC, 5, 0, (BYTE*)"VXR00" );
                if(!isRetry )
                {
                    isRetry = TRUE;
                    continue;
                }
            }
            return ((RC_STATUS)dwaVal[0]);
        }
        if(u32Length)
        {
            nRet = SynaVmmRegRead(data, REG_RC_DATA0, (BYTE)( ((u32Length + 3) / 4)*4), (BYTE*)byaData);
            if(nRet != RC_COMMAND_SUCCESS)
            {
                pr_err("read data register failed: %d", nRet);
                return nRet;
            }
            memcpy( pData, byaData, u32Length );
        }
        pData += u32Length;
        u32Offset += u32Length;
        u32TotalLength -= u32Length;
    }
    return nRet;
 }
/* **************************************************************************************
 * Function     : RCGetCommand
 * Description  : Read Data from register 
 * Input data   : 
 * Output data  : 
 * ***************************************************************************************/
 RC_STATUS    RCGetCommand(struct vxr7200_i2c_data *data, BYTE byCmd, ULONG u32TotalLength, ULONG u32Offset, BYTE    *pData )
 {
    RC_STATUS    nRet;
    BYTE         byaData[ UNIT_SIZE ]={0};
    DWORD      dwTime;
    ULONG        u32Length;
    DWORD        dwaVal[ 4 ];
    BOOL         isRetry = FALSE;
    //char         cB[256];
    static       DWORD    dwCmdIndex = 0;
    U16 timeout = 0;
    int       try_times = 0;

    dwCmdIndex += 0x100;
    while(u32TotalLength)
    {
        if( u32TotalLength > UNIT_SIZE)
            u32Length = UNIT_SIZE;
        else
            u32Length = u32TotalLength;
            
        // write command, offset and length
        byCmd |= 0x80;
        dwaVal[ 0 ] = ( byCmd << 16 );
        dwaVal[ 1 ] = u32Offset;
        dwaVal[ 2 ] = u32Length;
        nRet = SynaVmmRegWriteEx(data, REG_RC_COMMAND,  3 * 4, (BYTE*)dwaVal);
        //
        // trigger the command
        //
        dwaVal[ 0 ] = ( dwCmdIndex | MSGQ_I2C_REMOTE_CONTROL_COMMAND );
        nRet = SynaVmmRegWrite(data, REG_RC_TRIGGER, 4, (BYTE*)dwaVal);
        if( nRet ){
            pr_err( "Write command register failed" );
            return nRet;
        }
        //
        // Wait command complete
        //
       // dwTime = HAL_GetTick() + MAX_WAIT_TIME; //fix
        do{
	    msleep(10);
	    try_times = try_times + 1;
            nRet = SynaVmmRegRead(data, REG_RC_COMMAND, 4, (BYTE*)dwaVal);// read back both command and status register
            if(nRet){
                pr_err("Read RC command register failed");
            }
           // if(HAL_GetTick() > dwTime)
            if(try_times > 100)
            {
                pr_info("Wait RC command finsih time out at index: %04xh, command index: %08xh\n", u32Offset, dwCmdIndex  );
                nRet = SynaVmmRegRead(data, REG_RC_TRIGGER, 4, (BYTE*)byaData);// read back both command and status register
                if( *(WORD *)byaData )
                    nRet = RC_COMMAND_UNSUPPORT;
                else 
                {
                    if(!isRetry)
                    {
                        isRetry = TRUE;
                        pr_info( "Retry to trigger the register again\n" );
                        //
                        // trigger the command
                        //
                        dwaVal[ 0 ] = MSGQ_I2C_REMOTE_CONTROL_COMMAND;
                        nRet = SynaVmmRegWrite(data, REG_RC_TRIGGER, 4, (BYTE*)dwaVal);
                        if(nRet){
                            pr_err( "Write command register failed" );
                            return nRet;
                        }
                        dwTime += MAX_WAIT_TIME;
                        continue;
                    }
                    else 
                    {
                        pr_info( "Already retry on other registers\n" );
                    }
                    nRet = RC_COMMAND_FAILED;
                }
                break;
            }
            else if(0) {// byCmd == 0xB0 && ( dwaVal[0] & 0xF00000 ) == 0xb00000 )
                pr_err("Read back value abnormal, stop on cmd index: %08xh\n", dwCmdIndex  );
                nRet = RC_COMMAND_FAILED;
                break;
            }
          }while( nRet == 0 && (dwaVal[0] & 0x800000) &&(timeout < 200) );
          
          if(nRet)
                return nRet;
          else if( dwaVal[0] & 0xFF000000 )
          {
                dwaVal[0] = (dwaVal[0] >> 24);
                if(dwaVal[0] == RC_COMMAND_DISABLED)
                {
                    //
                    // Enable the RC command interrupt
                    //
                    RCSetCommand(data, RC_ENABLE_RC, 5, 0, (BYTE*)"VXR00" );
                    if( !isRetry){
                        isRetry = TRUE;
                        continue;
                    }
                }
                return ((RC_STATUS)dwaVal[0]);    // Firmware retrun error status
          }
          if( u32Length )
          {
            // read data
            nRet = SynaVmmRegRead(data, REG_RC_DATA0, (BYTE)( ((u32Length + 3) / 4)*4), (BYTE*)byaData);
            if(nRet)
            {
                pr_info("read data register failed: %d",nRet);
                return nRet;
            }
            memcpy( pData, byaData, u32Length );
          }
        pData += u32Length;
        u32Offset += u32Length;
        u32TotalLength -= u32Length;
    }
    return nRet;
 }
/* **************************************************************************************
 * Function     : RC_SetGet CMD
 * Description  : Read Data from register 
 * Input data   : 
 * Output data  : 
 * ***************************************************************************************/
 RC_STATUS    RCSetGetCommand(struct vxr7200_i2c_data *data, BYTE byCmd, ULONG u32Length, ULONG u32Offset, BYTE *pSetData, BYTE wReadLen, BYTE *pReadData )
 {
    RC_STATUS nRet;
    BYTE    byaData[UNIT_SIZE]={0};
    //DWORD    dwTime;
    DWORD    dwaVal[ 4 ];
    //U16 timeout = 0;
    //char cB[256];
    int  try_times = 0;

    if(u32Length)
    {
        if(pSetData)
        {
            // write data
            memcpy( byaData, pSetData, u32Length );
            nRet = SynaVmmRegWriteEx(data, REG_RC_DATA0, (BYTE)( ((u32Length + 3) / 4)*4), (BYTE*)byaData);
            if(nRet)
            {
                pr_err("Write data register failed: %d",nRet);
                return nRet;
            }
        }
        // write command, offset and length
        byCmd |= 0x80;
        dwaVal[ 0 ] = ( byCmd << 16 );
        dwaVal[ 1 ] = u32Offset;
        dwaVal[ 2 ] = u32Length;
        nRet = SynaVmmRegWrite(data, REG_RC_COMMAND, 3 * 4, (BYTE*)dwaVal);
        if(nRet)
        {
            pr_err("Write offset and length register failed: %d", nRet );
            return nRet;
        }
    }
    //
    // trigger the command
    //
    dwaVal[ 0 ] = MSGQ_I2C_REMOTE_CONTROL_COMMAND;
    nRet = SynaVmmRegWrite(data, REG_RC_TRIGGER, 4, (BYTE*)dwaVal);
    if(nRet)
    {
        pr_err( "Write command register failed" );
        return nRet;
    }
    //
    // Wait command complete
    //
    //dwTime = HAL_GetTick() + 2*MAX_WAIT_TIME;
    do
    {
        msleep(10);
	try_times = try_times + 1;

        nRet = SynaVmmRegRead(data, REG_RC_COMMAND, 4, (BYTE*)dwaVal);// read back both command and status register
        //if(HAL_GetTick() > dwTime)
        if(try_times > 100)   //fix later
        {
            nRet = SynaVmmRegRead(data, REG_RC_TRIGGER, 4, (BYTE*)byaData);// read back both command and status register
            if( *(WORD *)byaData )
                nRet = RC_COMMAND_UNSUPPORT;
            else
                nRet = RC_COMMAND_FAILED;
            break;
        }
    }while(nRet == 0 && (dwaVal[0] & 0x800000));
         
    if(nRet)
        return nRet;
    else if(dwaVal[0] & 0xFF000000)
    {
        return (RC_STATUS)(dwaVal[0] >> 24);    // Firmware retrun error status
    }
    if(wReadLen)
    {
        // read data
        nRet = SynaVmmRegRead(data, REG_RC_DATA0, (BYTE)( ((wReadLen + 3) / 4)*4), (BYTE*)byaData);
        if(nRet)
        {
                pr_err("read data register failed: %d");
                return nRet;
        }
        memcpy( pReadData, byaData, wReadLen );
    }
    return nRet;
 }
