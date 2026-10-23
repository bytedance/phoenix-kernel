// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __CAM_SUBDEVICE_MEMENTO_H__
#define __CAM_SUBDEVICE_MEMENTO_H__
#include <media/v4l2-subdev.h>
int memento_hook_subdevice_open_before(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh);
int memento_hook_subdevice_open_after(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh);

int memento_hook_subdevice_close_before(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh);
int memento_hook_subdevice_close_after(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh);

int memento_hook_subdevice_ioctl_before(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh, unsigned int cmd, void *arg);
int memento_hook_subdevice_ioctl_after(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh, unsigned int cmd, void *arg);

void memento_handle_video_device_close(void (*enqueue_work) (struct work_struct *),pid_t tgid);
#endif
