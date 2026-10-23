/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#ifndef _CAM_QUICK_BRIDGE_DEV_H_
#define _CAM_QUICK_BRIDGE_DEV_H_


#include <linux/videodev2.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <linux/videodev2.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ctrls.h>
#include <media/videobuf2-v4l2.h>
#include "cam_quick_submodule.h"



/*
 * struct cam_memory_info - Structure to mark alloced memory.
 * @buf_handle: allocated memory handle
 * @entry       list node
 */
struct cam_memory_info {
	uint32_t 					buf_handle;
	struct list_head            entry;
};
/*
 * struct cam_quick_bridge_ctx - Structure contains per open file handle context.
 * @fh: V4l2 file handle.
 * @lock: mutex to protect
 */
struct cam_quick_bridge_ctx {
	struct v4l2_fh fh;
	struct list_head memory_info_head;
    struct mutex lock;
};


/**
 * struct cam_quick_bridge_device - a camera request manager device
 *
 * @video: pointer to struct video device.
 * @v4l2_dev: pointer to struct v4l2 device.
 * @subdev_nodes_created: flag to check the created state.
 * @count: number of subdevices registered.
 * @dev_lock: lock for the subdevice count.
 * @state: state of the root device.
 * @open_cnt: open count of subdev
 * @cam_lock: per file handle lock
 * @cam_eventq_lock: lock for event queue
 */
struct cam_quick_bridge_device {
	struct video_device *video;
	struct v4l2_device *v4l2_dev;
    bool subdev_nodes_created;
	int count;
	struct mutex dev_lock;
	bool state;
	int32_t open_cnt;
	struct mutex cam_lock;
	spinlock_t cam_eventq_lock;
};

int cam_quick_register_subdev(struct virtual_mono_subdev *csd);
int cam_quick_unregister_subdev(struct virtual_mono_subdev *csd);
#endif
