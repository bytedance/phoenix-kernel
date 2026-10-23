/* **************************************************************************************
 * All Rights Reserved
 * Pico
 * **************************************************************************************
 * Name : syna_interface.c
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

#include "syna_reg.h"
#include "syna_interface.h"


/***************************************************************************************
 * @Function    : syna_reg_write
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
 void syna_reg_write(struct vxr7200_i2c_data *data, uint32_t reg, uint32_t wrdata)
 {
    int ret;
    int tries = 0;
    u8 temp[8];
    struct i2c_client *client = data->client;

    temp[0] = reg;
    temp[1] = reg>>8;
    temp[2] = reg>>16;
    temp[3] = reg>>24;
    temp[4] = wrdata;
    temp[5] = wrdata>>8;
    temp[6] = wrdata>>16;
    temp[7] = wrdata>>24;

     do {
    		ret = i2c_master_send(client, temp, 8);
                if (likely(ret == 8))
                        break;

                msleep(20);
     } while (++tries < 3);
  
 }

 /***************************************************************************************
 * @Function    : syna_reg_read
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
 uint32_t syna_reg_read(struct vxr7200_i2c_data *data, uint32_t reg)
 {
	int ret = 0;
	struct i2c_client *client = data->client;
	struct i2c_msg msgs[2];
    	u8 temp0[4];
    	u8 temp1[5];

	temp0[0] = reg;
    	temp0[1] = reg>>8;
    	temp0[2] = reg>>16;
    	temp0[3] = reg>>24;
        //put_unaligned_be16(addr, buf);

        msgs[0].addr = client->addr;
        msgs[0].len = 4;
        msgs[0].buf = temp0;
        msgs[0].flags = 0;

        msgs[1].addr = client->addr;
        msgs[1].len = 5;
        msgs[1].buf = temp1;
        msgs[1].flags = I2C_M_RD;

        ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
        if (ret < 0)
               pr_err("[vxr7200] SynaVmmRegWrite Failed to read %x",reg);
        else if (ret != ARRAY_SIZE(msgs))
               pr_err("[vxr7200] SynaVmmRegWrite Failed to read %x",reg);

        return temp1[0] | (temp1[1] << 8) | (temp1[2] << 16) | (temp1[3] << 24);

//    ret = i2c_master_send(client, temp, 4);
//    ret = i2c_master_recv(client, temp, 5);

 }

/***************************************************************************************
 * @Function    : syna_rc_set
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/

 bool syna_rc_set(struct vxr7200_i2c_data *data, uint8_t cmdtype, uint32_t offset, uint32_t length, uint8_t *pdata)
 {
    uint32_t ret = 0;
    uint8_t tmout = 0;
    uint16_t word_length,i;

    //uint32_t p_word[word_length];
    uint32_t p_word[32];

    word_length = (length + 3)/4;
    memcpy((uint8_t*)&p_word[0],(uint8_t*)pdata,length); 
    /*1. Implement Data*/ 
    for(i = 0; i < word_length; i++){
        syna_reg_write(data, REG_RC_DATA0 + (4*i),p_word[i]);
    }
 #if 0 //READBACK_CONFIRM
    /*2. ReadOut Check*/
    for(i = 0; i < word_length; i++){
        if(syna_reg_read(REG_RC_DATA0 + (4*i)) != p_word[i])
        {
            syna_reg_write(REG_RC_DATA0 + (4*i),p_word[i]); //Rewrite    
            pr_err("rewrite 0x%x",REG_RC_DATA0 + (4*i));
        }
    }
 #endif
    /*3. Set Command  Offset  Len*/
    syna_reg_write(data, REG_RC_COMMAND,(cmdtype | 0x80) << 16);
    syna_reg_write(data, REG_RC_OFFSET,offset);
    syna_reg_write(data, REG_RC_LENGTH,length);
    mdelay(1);
    /*4. Read Back*/
 #if 0 //READBACK_CONFIRM
    if(syna_reg_read(REG_RC_COMMAND) != (cmdtype | 0x80) << 16)
    {
        syna_reg_write(REG_RC_COMMAND,(cmdtype | 0x80) << 16);
        pr_err("rewrite REG_RC_COMMAND");
    }
    if(syna_reg_read(REG_RC_OFFSET) != offset)
    {
        syna_reg_write(REG_RC_OFFSET,offset);
        pr_err("rewrite REG_RC_OFFSET");
    }
    if(syna_reg_read(REG_RC_LENGTH) != length)
    {
        syna_reg_write(REG_RC_LENGTH,length);
        pr_err("rewrite REG_RC_LENGTH");
    }
 #endif
    /*5. Trigger*/
    syna_reg_write(data, REG_RC_TRIGGER,0xf2);
    do{
        tmout++;
	mdelay(1);
        ret = syna_reg_read(data, REG_RC_COMMAND);
    }while((((ret >> 24)&0xff) != 0)&&(tmout < 20));
    
    if(tmout >= 20)
    {
        pr_err("trigger failed");
        return 0;
    }
    return 1;
 }
/***************************************************************************************
 * @Function    : syna_rc_get
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
 void syna_rc_get(struct vxr7200_i2c_data *data, uint8_t cmdtype, uint32_t offset, uint32_t length, uint8_t *pdata)
 {
    uint32_t ret;
    uint16_t word_length,i;
    uint8_t tmout = 0;
    uint8_t  read_value[32];
    /*1.  Set Command  Offset  Len*/
    word_length = (length + 3)/4;
    syna_reg_write(data, REG_RC_COMMAND,(cmdtype | 0x80) << 16);
    syna_reg_write(data, REG_RC_OFFSET,offset);
    syna_reg_write(data, REG_RC_LENGTH,length);     
    /*2. Read Back*/
    mdelay(10);
 #if 1 // READBACK_CONFIRM
    if(syna_reg_read(data, REG_RC_COMMAND) != (cmdtype | 0x80) << 16)
    {
        syna_reg_write(data, REG_RC_COMMAND,(cmdtype | 0x80) << 16);
        pr_err("rewrite REG_RC_COMMAND");
    }
    if(syna_reg_read(data, REG_RC_OFFSET) != offset)
    {
        syna_reg_write(data, REG_RC_OFFSET,offset);
        pr_err("rewrite REG_RC_OFFSET");
    }
    if(syna_reg_read(data, REG_RC_LENGTH)!=length)
    {
        syna_reg_write(data, REG_RC_LENGTH,length);   
        pr_err("rewrite REG_RC_LENGTH");
    }
 #endif
    /*2.  Trigger*/
    syna_reg_write(data, REG_RC_TRIGGER,0xf2);    
    do{
        tmout++;
        mdelay(10);
        ret = syna_reg_read(data, REG_RC_COMMAND);
    }while(((((ret >> 24)&0xff) != 0) || (((ret >> 16)&0xff) != cmdtype)) && (tmout < 20));
    
    if(tmout < 20)
    {
        for(i = 0;i < word_length;i++)
        {
            ret = syna_reg_read(data, REG_RC_DATA0 + i*4);  
            read_value[i * 4] = ret;
            read_value[i * 4 + 1] = ret>>8;
            read_value[i * 4 + 2] = ret>>16;
            read_value[i * 4 + 3] = ret>>24; 
        }
        memcpy(pdata,read_value,length);
    }
    else
       pr_err("rc command trigger failed ret = %x",ret);  
    
//    ret = syna_reg_read(REG_RC_COMMAND);
//    if((((ret >> 24)&0xff) == 0) && (((ret >> 16)&0xff) == cmdtype)) //Valid
//    {
//        for(i = 0;i < word_length;i++)
//        {
//            ret = syna_reg_read(REG_RC_DATA0 + i*4);  
//            read_value[i * 4] = ret;
//            read_value[i * 4 + 1] = ret>>8;
//            read_value[i * 4 + 2] = ret>>16;
//            read_value[i * 4 + 3] = ret>>24; 
//        }
//        memcpy(pdata,read_value,length);
//    }
//    else
//    {
//        pr_err("rc command trigger failed ret = %x",ret);
//    }   
 }
/***************************************************************************************
 * @Function    : syna_rc_setget
 * @Description : 
 * @Input       : 
 * @Output      : 
 ****************************************************************************************/
  void syna_rc_setget(struct vxr7200_i2c_data *data, uint8_t cmdtype, uint32_t offset, uint32_t wr_len_bt, uint8_t *pwrite, uint32_t rd_len_bt, uint8_t *pread)
  {
    /*1.  Parameters*/
    uint32_t ret;
    uint8_t tmout = 0;
    uint16_t wr_len_word,i,rd_len_word;
    uint8_t read_value[32];
      
    uint32_t p_word_wr[32];
    wr_len_word = (wr_len_bt + 3)/4;
    rd_len_word = (rd_len_bt + 3)/4;
    /*1. Implement Data*/ 
    if(pwrite != NULL)
    {
	memcpy((uint8_t*)&p_word_wr[0],(uint8_t*)pwrite,wr_len_bt); 
        pr_info("syna_rc_setget: no data to set");
        for(i = 0; i < wr_len_word; i++){
            syna_reg_write(data, REG_RC_DATA0 + (4*i),p_word_wr[i]);
        } 
        /*2. ReadOut Check*/
 #if 0 //READBACK_CONFIRM
        for(i = 0; i < wr_len_word; i++){
            if(syna_reg_read(REG_RC_DATA0 + (4*i)) != p_word_wr[i])
            {
                syna_reg_write(REG_RC_DATA0 + (4*i),p_word_wr[i]); //Rewrite    
                pr_err("rewrite 0x%x",REG_RC_DATA0 + (4*i));
            }
        }
 #endif
    }
    /*3. Set Command  Offset  Len*/
    syna_reg_write(data, REG_RC_COMMAND,(cmdtype | 0x80) << 16);
    syna_reg_write(data, REG_RC_OFFSET,offset);
    syna_reg_write(data, REG_RC_LENGTH,wr_len_bt);
    /*4. Read Back*/
    mdelay(1);
 #if 0 //READBACK_CONFIRM
    if(syna_reg_read(REG_RC_COMMAND) != (cmdtype | 0x80) << 16)
    {
        syna_reg_write(REG_RC_COMMAND,(cmdtype | 0x80) << 16);
        pr_err("rewrite REG_RC_COMMAND");
    }
    if(syna_reg_read(REG_RC_OFFSET) != offset)
    {
        syna_reg_write(REG_RC_OFFSET,offset);
        pr_err("rewrite REG_RC_OFFSET");
    }
    if(syna_reg_read(REG_RC_LENGTH) != wr_len_bt)
    {
        syna_reg_write(REG_RC_LENGTH,wr_len_bt);
        pr_err("rewrite REG_RC_LENGTH");
    }
 #endif
    /*5. Trigger*/
    syna_reg_write(data, REG_RC_TRIGGER,0xf2);
    do{
        tmout++;
        mdelay(1);
        ret = syna_reg_read(data, REG_RC_COMMAND);
    }while((((ret >> 24)&0xff) != 0) && (tmout < 20));
    
    if(tmout >= 20)
    {
        pr_err("rc command trigger failed ret = %x",ret);  
    }
    else{
    
//    ret = syna_reg_read(REG_RC_COMMAND);
//    if(((ret >> 24)&0xff) != 0) //Valid
//    {
//        pr_err("rc command trigger failed ret = %x",ret);
//    }
    /*6. ReadBack*/
    for(i = 0;i < rd_len_word;i++)
    {
            ret = syna_reg_read(data, REG_RC_DATA0 + i*4);  
            read_value[i * 4] = ret;
            read_value[i * 4 + 1] = ret>>8;
            read_value[i * 4 + 2] = ret>>16;
            read_value[i * 4 + 3] = ret>>24; 
        }
        memcpy(pread,read_value,rd_len_bt);
    }
  }


