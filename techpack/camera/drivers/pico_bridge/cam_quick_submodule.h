/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022-2023, The Linux Foundation. All rights reserved.
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#ifndef _CAM_QUICK_SUBMODULE_H_
#define _CAM_QUICK_SUBMODULE_H_

#include <linux/videodev2.h>
#include <linux/radix-tree.h>
#include <linux/slab.h>
#include <linux/atomic.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <linux/videodev2.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ctrls.h>
#include <media/videobuf2-v4l2.h>
#include "cam_subdev.h"


/**
 * struct vbqueuq stream statue
 * @is_streaming: flag queue at steam on status
 * @buffer_type:  vb queue buffer type
 * @req:          request vb queue buffer info
 */
struct virtual_queue_state {
	bool                                   is_streaming;
	enum v4l2_buf_type                     buf_type;
	struct 	v4l2_requestbuffers            req;
};

struct buf_queue
{
    struct vb2_queue queue;
    struct mutex mutex;
};

struct map_data {
    __u32 value;
};
/**
 * struct virtual_mono_subdev
 * @pdev:                   Pointer to the platform device
 * @device_name:            Device name
 * @name:                   name of the sub-device. Please notice that the name
 *                          must be unique.
 * @matched_id              camera slot id
 * @vb2_hal:                Videobuf 2 queue for hal
 * @vb2_camx:               Videobuf 2 queue for camx
 * @format:                 v4l2_format format
 * @mutex:                  v4l2_mutex
 * @open_cnt:               number of open
 * @v4l2_dev_str:           V4L2 device structure for CRM
 *
 */

struct virtual_mono_subdev {
	char                                    device_name[V4L2_SUBDEV_NAME_SIZE];
	struct platform_device                  *pdev;
	char                                    *name;
	int                                     matched_id;
	struct buf_queue                        vb2_hal;
	struct buf_queue                        vb2_camx;
	struct v4l2_format                      format;
	struct mutex                            mutex;
	int32_t                                 open_cnt;
	struct cam_subdev                       v4l2_dev_str;
	struct virtual_queue_state              vb2_hal_state;
	struct virtual_queue_state              vb2_camx_state;
	atomic_t                                vb2_hal_processing;
	atomic_t                                vb2_camx_processing;
	struct radix_tree_root                  vb2_hal_buffer_index;
	struct radix_tree_root                  vb2_camx_buffer_index;
};
int cam_quick_register_virtual_device(int index);
#endif