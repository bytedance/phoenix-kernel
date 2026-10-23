// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __CAM_SUBDEVICES_HUB_H__
#define __CAM_SUBDEVICES_HUB_H__
#include <linux/videodev2.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <linux/videodev2.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ctrls.h>
#include <media/videobuf2-v4l2.h>

#ifdef ENABLE_SUBDEVICE_HUB
int cam_device_hub_handle_video_device_register(struct video_device *vdev, /*out*/void **private_data);
int cam_device_hub_handle_video_device_unregister(struct video_device *vdev);

int cam_device_hub_handle_vl42_subdevice_register(struct video_device *vdev, struct v4l2_subdev *v4l2_dev);
int cam_device_hub_handle_vl42_subdevice_unregister(struct video_device *vdev, struct v4l2_subdev *v4l2_dev);

int cam_device_hub_handle_v4l2_subdevice_ops_changed(struct v4l2_subdev *sd, struct v4l2_file_operations *ops);
//maybe from interrupted
int cam_device_hub_handle_event(struct video_device *vdev, const struct v4l2_event *evt);
bool cam_device_hub_match_tgid(pid_t tgid);
#else
abcdefg
static int __maybe_unused cam_device_hub_handle_video_device_register(struct video_device *vdev, /*out*/void **private_data) {return 0;};
static int __maybe_unused cam_device_hub_handle_video_device_unregister(struct video_device *vdev) {return 0;};

static int __maybe_unused cam_device_hub_handle_vl42_subdevice_register(struct video_device *vdev, struct v4l2_subdev *v4l2_dev) {return 0;};
static int __maybe_unused cam_device_hub_handle_vl42_subdevice_unregister(struct video_device *vdev, struct v4l2_subdev *v4l2_dev) {return 0;};

static int __maybe_unused cam_device_hub_handle_v4l2_subdevice_ops_changed(struct v4l2_subdev *sd, struct v4l2_file_operations *ops) {return 0;};
static int __maybe_unused cam_device_hub_handle_event(struct video_device *vdev, const struct v4l2_event *evt) {return 0;};
#endif



#endif
