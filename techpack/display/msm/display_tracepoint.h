// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef _DISPLAY_TRACEPOINT_H
#define _DISPLAY_TRACEPOINT_H

enum display_trace_type {
    LCD_INFO = 0,
    TEAR_DATA,
    MTP_DATA,
    DSE_DSI_ERROR,
    DISP_TP_TYPE_MAX,
};

typedef struct
{
    u32 type;
    u32 h_active;
    u32 v_active;
    u32 v_back_porch;
    u32 v_sync_width;
    u32 v_front_porch;
    u32 refresh_rate;
} lcd_info_data_t;

typedef struct display_tear_data
{
    uint64_t runtime[7][2];
    uint64_t vsync_time;
    uint64_t mipi_start;
    uint64_t mipi_center;
    u32 fps;
    u32 error;
    u32 tears_num;
} display_tear_data_t;

typedef struct
{
    u32  panel_temp;
    u32  left_fifo;
    u32  right_fifo;
    u32  left_blu_on;
    u32  right_blu_on;
    u32  blu_on_duration;
    u32  left_lcd_mtp;
    u32  right_lcd_mtp;
    u32  refresh_rate;
} lcd_mtp_data_t;

typedef struct lcd_display_error
{
    u32  cmd_transfer_err;
    u32  cmd_transfer_dma_err;
    u32  cmd_transfer_read_err;
    u32  cmd_transfer_panel_err;

    u32  dsi_phy_cont_err;
    u32  dsi_fifo_underflow;
    u32  dsi_fifo_overflow;
    u32  dsi_lp_rx_timeout;
    u32  dsi_pll_unlock_err;
    u32  dsi_ack_err;
    u32  dsi_spurious_err;

    u32  commit_done_err;

    u32  smmu_fault_err;

    u32  plane_size_err;
    u32  plane_check_failed_err;

    u32  display_tears;
    u32  flags;
} lcd_display_error_t;

enum tear_error {
    mipi_center_error = 0,
    runtime_max_error = 1,
    runtime_diff_error = 2,
};
extern  struct lcd_display_error lcd_error_point;
extern  struct display_tear_data tear_data_point;
#endif
