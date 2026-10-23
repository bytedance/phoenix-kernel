// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef TRACEPOINT_DATA_TYPE
#define TRACEPOINT_DATA_TYPE

/* Display event data */

enum display_trace_type {
	LCD_INFO = 0,
	TEAR_DATA,
	MTP_DATA,
	DISP_TP_TYPE_MAX,
};

typedef struct
{
    u32  type;  // lcd panel type
    u32 h_active;
    u32 v_active;
    u32 v_back_porch;
    u32 v_front_porch;
    u32 refresh_rate;
} lcd_info_data_t;

typedef struct
{
    u32 tears_num;   // tears 出现的次数
    uint64_t runtime[7][2]; // 出现异常时runtime 的时间
    uint64_t vsync_time;  //vsync 时间点
    uint64_t mipi_start;   //MIPI开始时间点
    uint64_t mipi_center;  //MIPI中心点时间
    u32 fps; // 当时时帧率
    u32 error; //异常类型
} display_tear_data_t;

typedef struct
{
    u32  left_fifo;      //左眼 fifo
    u32  right_fifo;     //右眼 fifo
    u32  left_blu_on;    //左眼blu 开始亮的时间
    u32  right_blu_on;    //右眼blu 开始亮的时间
    u32  blu_on_duration;  //blu 的宽度
    u32  left_lcd_mtp;     //左眼MTP
    u32  right_lcd_mtp;    //右眼MTP
} lcd_mtp_data_t;

typedef struct {
    int64_t timestamp;
    int32_t averagefps;
    int32_t fpscount;
    int32_t averagelatency;
    int32_t latencycount;
    int32_t maxlatency;
}display_frame_item;  //just a test data

/* USB event data */
typedef struct {
    int64_t timestamp;
    char disk_name[20];
    int32_t connect_fail;
    char fail_log[20];
}usb_data_item;


/* io event data */
typedef struct {
    int64_t timestamp;

}io_data_item;

#endif //TRACEPOINT_DATA_TYPE
