
// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023, The Linux Foundation. All rights reserved.
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/platform_device.h>
#include <linux/highmem.h>
#include <linux/delay.h>
#include <mm/slab.h>

#include <media/v4l2-fh.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/cam_defs.h>

#include "cam_mem_mgr.h"
#include "cam_quick_bridge.h"
#include "cam_quick_submodule.h"
#include "cam_debug_util.h"
#include "cam_common_util.h"
#include "cam_quick_bridge.h"


#define DQ_BUFFER_FLAG  O_RDWR  // O_NONBLOCK ?




static void lock_buf_queue(struct vb2_queue *vq)
{
    if (vq->lock != NULL)
    {
        mutex_lock(vq->lock);
    }
}

static void unlock_buf_queue(struct vb2_queue *vq)
{
    if (vq->lock != NULL)
    {
        mutex_unlock(vq->lock);
    }
}

static int mono_subdev_queue_setup(struct vb2_queue *q,
		       unsigned int *num_buffers, unsigned int *num_planes,
		       unsigned int sizes[], struct device *alloc_devs[])
{
	struct virtual_mono_subdev *ctx = vb2_get_drv_priv(q);

	*num_planes = 1;
    sizes[0] = ctx->format.fmt.pix.sizeimage;
    CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_queue_setup: for camera slot id %d", ctx->matched_id);
	return 0;
}

int mono_subdev_buf_init(struct vb2_buffer *vb)
{
	INIT_LIST_HEAD(&vb->queued_entry);
    CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_buf_init: vb %p", vb);
	return 0;
}

static void mono_subdev_buf_queue(struct vb2_buffer *vb)
{
	struct virtual_mono_subdev *ctx = vb2_get_drv_priv(vb->vb2_queue);
    CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_buf_queue: ctx %p", ctx);
}

static int mono_subdev_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct virtual_mono_subdev *ctx = vb2_get_drv_priv(q);
	int ret = 0;

    CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_start_streaming: for camera slot id %d count %d", ctx->matched_id, count);
	return ret;
}

static void mono_subdev_stop_streaming(struct vb2_queue *q)
{
	struct virtual_mono_subdev *ctx = vb2_get_drv_priv(q);
    CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_stop_streaming: for camera slot id %d", ctx->matched_id);

}

/* Videobuf2 queue callbacks. */
static struct vb2_ops mono_subdev_vb2_q_ops = {
	.queue_setup     = mono_subdev_queue_setup,
	.buf_init        = mono_subdev_buf_init,
	.buf_queue       = mono_subdev_buf_queue,
	.start_streaming = mono_subdev_start_streaming,
	.stop_streaming  = mono_subdev_stop_streaming,
	.wait_prepare    = vb2_ops_wait_prepare,
	.wait_finish     = vb2_ops_wait_finish,
};


static void *mono_subdev_vb2_dc_get_userptr(struct device *dev, unsigned long vaddr,
	unsigned long size, enum dma_data_direction dma_dir)
{

	int ret;
    CAM_DBG(CAM_BRIDGE_SUB, "vbridge_vb2_dc_get_userptr: %d dev vaddr %lx vaddr p %p", ret,vaddr,(void*)vaddr);
	return (void *)vaddr;
}

static void mono_subdev_vb2_put_userptr(void *buf_priv)
{
	struct vb2_dc_buf *buf = buf_priv;
    CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_vb2_put_userptr: buf %p", buf);
}

/* Videobuf2 memory callbacks. */
static struct vb2_mem_ops mono_subdev_vb2_mem_ops = {
	.get_userptr = mono_subdev_vb2_dc_get_userptr,
	.put_userptr = mono_subdev_vb2_put_userptr,
};


static int virtual_mono_subdev_open(struct v4l2_subdev *sd,
	struct v4l2_subdev_fh *fh)
{
	struct virtual_mono_subdev *mono_subdev =
		v4l2_get_subdevdata(sd);
	int ret = 0;
	if (!mono_subdev) {
		CAM_ERR(CAM_BRIDGE_SUB, "mono_subdev ptr is NULL");
		return -EINVAL;
	}
	mutex_lock(&mono_subdev->mutex);
	CAM_INFO(CAM_BRIDGE_SUB, "virtual_mono_subdev_open open_cnt %d for camera slot id %d E", mono_subdev->open_cnt, mono_subdev->matched_id);
	mono_subdev->open_cnt++;
	CAM_INFO(CAM_BRIDGE_SUB, " virtual_mono_subdev_open open_cnt %d for camera slot id %d Ex", mono_subdev->open_cnt, mono_subdev->matched_id);
	mutex_unlock(&mono_subdev->mutex);
	return ret;
}

static int virtual_mono_subdev_close(struct v4l2_subdev *sd,struct v4l2_subdev_fh *fh)
{
	struct virtual_mono_subdev *mono_subdev =
		v4l2_get_subdevdata(sd);

	if (!mono_subdev) {
		CAM_ERR(CAM_BRIDGE_SUB, "mono_subdev ptr is NULL");
		return -EINVAL;
	}

    mutex_lock(&mono_subdev->mutex);
	mono_subdev->open_cnt--;
	CAM_INFO(CAM_BRIDGE_SUB, "virtual_mono_subdev_close open_cnt %d Ex for camera slot id %d", mono_subdev->open_cnt,mono_subdev->matched_id);
	mutex_unlock(&mono_subdev->mutex);

	return 0;
}


static const struct v4l2_subdev_internal_ops virtual_mono_subdev_intern_ops = {
	.open  = virtual_mono_subdev_open,
	.close = virtual_mono_subdev_close,
};

static int insert_vbqueue_data(struct radix_tree_root *tree, unsigned long key, __u32 index )
{
    struct map_data *data;
    int ret;

    data = kmalloc(sizeof(struct map_data), GFP_KERNEL);
    if (!data)
        return -ENOMEM;

    data->value = index;
    ret = radix_tree_insert(tree, key, data);
    if (ret)
	{
        kfree(data);
	}
	else
	{
		CAM_DBG(CAM_BRIDGE_SUB, "insert_vbqueue_data index %d key %lu",index,key);
	}
    return ret;
}

static int lookup_vbqueue_index_data(struct radix_tree_root *tree, unsigned long key , __u32 *index)
{
	int rc = 0;
	struct map_data *data = radix_tree_lookup(tree, key);
	if(data != NULL)
	{
		*index = data->value;
	}
	else
	{
		CAM_DBG(CAM_BRIDGE_SUB, "can'not found buffer index for key %lu",key);
		rc = -1;
	}
	return rc;
}

static void clear_vbqueue_tree_data(struct radix_tree_root *tree) {
    struct radix_tree_iter iter;
    void **slot;

    radix_tree_for_each_slot(slot, tree, &iter, 0) {
        struct map_data *data = radix_tree_deref_slot(slot);
        radix_tree_delete(tree, iter.index);
        kfree(data);
    }
}

static int mono_sub_queue_init(struct virtual_mono_subdev *virtual_mono_dev)
{
	int ret;
	CAM_INFO(CAM_BRIDGE_SUB, "CAM_ACQUIRE_DEV for camera slot id %d En", virtual_mono_dev->matched_id);
	// init hal queue
	mutex_lock(&virtual_mono_dev->mutex);
	virtual_mono_dev->vb2_hal.queue.drv_priv = virtual_mono_dev;
	virtual_mono_dev->vb2_hal.queue.mem_ops = &mono_subdev_vb2_mem_ops;
	virtual_mono_dev->vb2_hal.queue.ops = &mono_subdev_vb2_q_ops;
	virtual_mono_dev->vb2_hal.queue.buf_struct_size = 0;
	virtual_mono_dev->vb2_hal.queue.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	virtual_mono_dev->vb2_hal.queue.io_modes = VB2_USERPTR;
	virtual_mono_dev->vb2_hal.queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	virtual_mono_dev->vb2_hal.queue.lock = &virtual_mono_dev->vb2_hal.mutex;

	ret = vb2_queue_init(&virtual_mono_dev->vb2_hal.queue);
	if (ret < 0) {
		CAM_ERR(CAM_BRIDGE_SUB, "error_vb2_queue_init vb2_hal");
		goto error_vb2_queue_init;
	}
	// init camx queue
	virtual_mono_dev->vb2_camx.queue.drv_priv = virtual_mono_dev;
	virtual_mono_dev->vb2_camx.queue.mem_ops = &mono_subdev_vb2_mem_ops;
	virtual_mono_dev->vb2_camx.queue.ops = &mono_subdev_vb2_q_ops;
	virtual_mono_dev->vb2_camx.queue.buf_struct_size = 0;
	virtual_mono_dev->vb2_camx.queue.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	virtual_mono_dev->vb2_camx.queue.io_modes = VB2_USERPTR;
	virtual_mono_dev->vb2_camx.queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	virtual_mono_dev->vb2_camx.queue.lock = &virtual_mono_dev->vb2_camx.mutex;
	ret = vb2_queue_init(&virtual_mono_dev->vb2_camx.queue);
	if (ret < 0) {
		CAM_ERR(CAM_BRIDGE_SUB, "error_vb2_queue_init vb2_camx");
		vb2_queue_release(&virtual_mono_dev->vb2_hal.queue);
		goto error_vb2_queue_init;
	}
	virtual_mono_dev->vb2_camx_state.is_streaming = false;
	virtual_mono_dev->vb2_hal_state.is_streaming = false;
	CAM_INFO(CAM_BRIDGE_SUB, "CAM_ACQUIRE_DEV for camera slot id %d ret %d Ex", virtual_mono_dev->matched_id, ret);
	mutex_unlock(&virtual_mono_dev->mutex);
	return ret;
error_vb2_queue_init:
	CAM_ERR(CAM_BRIDGE_SUB, "CAM_ACQUIRE_DEV failed for camera slot id %d ret %d Ex", virtual_mono_dev->matched_id, ret);
	mutex_unlock(&virtual_mono_dev->mutex);
	return ret;
}
static int mono_subdev_reqbufs(struct virtual_mono_subdev *virtual_mono_dev,
			struct cam_bridge_reqbufs_cmd *cmd)
{
	int rc;
	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_reqbufs for camera slot id %d En",virtual_mono_dev->matched_id);
	if(cmd->is_camx == true){
		rc = vb2_reqbufs(&virtual_mono_dev->vb2_camx.queue, &cmd->req);
		memset(&virtual_mono_dev->vb2_camx_state.req, 0x00, sizeof(struct v4l2_requestbuffers));
		virtual_mono_dev->vb2_camx_state.req.type = cmd->req.type;
		virtual_mono_dev->vb2_camx_state.req.memory = cmd->req.memory;
	}
	else{
		rc = vb2_reqbufs(&virtual_mono_dev->vb2_hal.queue, &cmd->req);
		memset(&virtual_mono_dev->vb2_hal_state.req, 0x00, sizeof(struct v4l2_requestbuffers));
		virtual_mono_dev->vb2_hal_state.req.type = cmd->req.type;
		virtual_mono_dev->vb2_hal_state.req.memory = cmd->req.memory;
	}
	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_reqbufs rc %d for camera slot id %d Ex", rc,virtual_mono_dev->matched_id);
	return rc;
}

static int mono_subdev_qbuf(struct virtual_mono_subdev *virtual_mono_dev,
			struct cam_bridge_qbuf_cmd *cmd)
{
	int rc;
	__u32 temp_index;

	CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_qbuf for camera slot id %d En", virtual_mono_dev->matched_id);
	if(cmd->is_camx == true){
		atomic_inc(&virtual_mono_dev->vb2_camx_processing);
		if (lookup_vbqueue_index_data(&virtual_mono_dev->vb2_camx_buffer_index,cmd->buffer.m.userptr,&temp_index) == 0){
			CAM_DBG(CAM_BRIDGE_SUB, "override camx buffer index org %d new %d ptr %x for camera slot id %d ", cmd->buffer.index, temp_index, cmd->buffer.m.userptr, virtual_mono_dev->matched_id);
			cmd->buffer.index = temp_index;
		}
		else{
			CAM_INFO(CAM_BRIDGE_SUB, "insert camx buffer index %d ptr %x for camera slot id %d ", cmd->buffer.index,cmd->buffer.m.userptr, virtual_mono_dev->matched_id);
			rc = insert_vbqueue_data(&virtual_mono_dev->vb2_camx_buffer_index, cmd->buffer.m.userptr,cmd->buffer.index);
			if(rc)
				CAM_ERR(CAM_BRIDGE_SUB, "insert camx fail buffer index %d ptr %x for camera slot id %d ", cmd->buffer.index,cmd->buffer.m.userptr, virtual_mono_dev->matched_id);
		}
		rc = vb2_qbuf(&virtual_mono_dev->vb2_camx.queue, &cmd->buffer);
		if (rc){
			CAM_ERR(CAM_BRIDGE_SUB, "vb2_dqbuf fails");
		}
		else{
			struct vb2_buffer *vb = NULL;
			vb = virtual_mono_dev->vb2_camx.queue.bufs[cmd->buffer.index];
			if(vb->state == VB2_BUF_STATE_ACTIVE){
				vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
			}
			else{
				CAM_WARN(CAM_BRIDGE_SUB, "Vb buffer state not VB2_BUF_STATE_ACTIVE vb2_camx %d", virtual_mono_dev->matched_id);
				rc = -EPERM;
			}
		}
		atomic_dec(&virtual_mono_dev->vb2_camx_processing);
	}
	else{
		atomic_inc(&virtual_mono_dev->vb2_hal_processing);
		if (lookup_vbqueue_index_data(&virtual_mono_dev->vb2_hal_buffer_index,cmd->buffer.m.userptr,&temp_index) == 0){
			CAM_DBG(CAM_BRIDGE_SUB, "override hal buffer index org %d new %d ptr %x for camera slot id %d ", cmd->buffer.index, temp_index, cmd->buffer.m.userptr, virtual_mono_dev->matched_id);
			cmd->buffer.index = temp_index;
		}
		else{
			CAM_INFO(CAM_BRIDGE_SUB, "insert hal buffer index %d ptr %x for camera slot id %d ", cmd->buffer.index,cmd->buffer.m.userptr, virtual_mono_dev->matched_id);
			rc = insert_vbqueue_data(&virtual_mono_dev->vb2_hal_buffer_index, cmd->buffer.m.userptr,cmd->buffer.index);
			if(rc)
				CAM_ERR(CAM_BRIDGE_SUB, "insert hal fail buffer index %d ptr %x for camera slot id %d ", cmd->buffer.index,cmd->buffer.m.userptr, virtual_mono_dev->matched_id);
		}
		rc = vb2_qbuf(&virtual_mono_dev->vb2_hal.queue, &cmd->buffer);
		if (rc){
			CAM_ERR(CAM_BRIDGE_SUB, "vb2_dqbuf fails");
		}
		else{
			struct vb2_buffer *vb = NULL;
			vb = virtual_mono_dev->vb2_hal.queue.bufs[cmd->buffer.index];
			if(vb->state == VB2_BUF_STATE_ACTIVE){
				vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
			}
			else{
				CAM_WARN(CAM_BRIDGE_SUB, "Vb buffer state not VB2_BUF_STATE_ACTIVE vb2_hal %d",virtual_mono_dev->matched_id);
				rc = -EPERM;
			}
		}
		atomic_dec(&virtual_mono_dev->vb2_hal_processing);
	}
	CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_qbuf rc %d for camera slot id %d Ex", rc, virtual_mono_dev->matched_id);
	return rc;
}

static int mono_subdev_dqbuf(struct virtual_mono_subdev *virtual_mono_dev,
			struct cam_bridge_dqbuf_cmd *cmd)
{
	int rc;
	CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_dqbuf En");
	if(cmd->is_camx == true){
		atomic_inc(&virtual_mono_dev->vb2_camx_processing);
		lock_buf_queue(&virtual_mono_dev->vb2_camx.queue);
		rc = vb2_dqbuf(&virtual_mono_dev->vb2_camx.queue, &cmd->buffer,DQ_BUFFER_FLAG & O_NONBLOCK);
		unlock_buf_queue(&virtual_mono_dev->vb2_camx.queue);
		atomic_dec(&virtual_mono_dev->vb2_camx_processing);
	}
	else{
		atomic_inc(&virtual_mono_dev->vb2_hal_processing);
		lock_buf_queue(&virtual_mono_dev->vb2_hal.queue);
		rc = vb2_dqbuf(&virtual_mono_dev->vb2_hal.queue, &cmd->buffer,DQ_BUFFER_FLAG & O_NONBLOCK);
		unlock_buf_queue(&virtual_mono_dev->vb2_hal.queue);
		atomic_dec(&virtual_mono_dev->vb2_hal_processing);
	}
	CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_dqbuf rc %d Ex",rc);
	return rc;
}

static int mono_subdev_streamon(struct virtual_mono_subdev *virtual_mono_dev,
			struct cam_bridge_streamon_cmd *cmd)
{
	int rc;
	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_streamon for camera slot id %d En", virtual_mono_dev->matched_id);
	mutex_lock(&virtual_mono_dev->mutex);
	if(cmd->is_camx == true){
		rc = vb2_streamon(&virtual_mono_dev->vb2_camx.queue, cmd->buf_type);
		if(rc >= 0){
			virtual_mono_dev->vb2_camx_state.is_streaming = true;
			virtual_mono_dev->vb2_camx_state.buf_type = cmd->buf_type;
			CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_streamon is_streaming vb2_camx %d",virtual_mono_dev->vb2_camx_state.is_streaming);
		}
	}
	else{
		rc = vb2_streamon(&virtual_mono_dev->vb2_hal.queue, cmd->buf_type);
		if(rc >= 0){
			virtual_mono_dev->vb2_hal_state.is_streaming = true;
			virtual_mono_dev->vb2_hal_state.buf_type = cmd->buf_type;
			CAM_DBG(CAM_BRIDGE_SUB, "mono_subdev_streamon is_streaming vb2_hal %d",virtual_mono_dev->vb2_camx_state.is_streaming);
		}
	}
	mutex_unlock(&virtual_mono_dev->mutex);
	if (rc < 0)
		CAM_ERR(CAM_BRIDGE_SUB, "Stream on fails for camera slot id ",virtual_mono_dev->matched_id);

	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_streamon for camera slot id %d rc %d Ex", virtual_mono_dev->matched_id,rc);
	return rc;
}

static int mono_subdev_streamoff(struct virtual_mono_subdev *virtual_mono_dev,
			struct cam_bridge_streamoff_cmd *cmd)
{
	int rc;
	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_streamoff for camera slot id %d En", virtual_mono_dev->matched_id);
	mutex_lock(&virtual_mono_dev->mutex);
	if(cmd->is_camx == true){
		lock_buf_queue(&virtual_mono_dev->vb2_camx.queue);
		rc = vb2_streamoff(&virtual_mono_dev->vb2_camx.queue, cmd->buf_type);
		unlock_buf_queue(&virtual_mono_dev->vb2_camx.queue);
		if(rc >= 0){
			virtual_mono_dev->vb2_camx_state.is_streaming = false;
		}
	}
	else{
		lock_buf_queue(&virtual_mono_dev->vb2_hal.queue);
		rc = vb2_streamoff(&virtual_mono_dev->vb2_hal.queue, cmd->buf_type);
		unlock_buf_queue(&virtual_mono_dev->vb2_hal.queue);
		if(rc >= 0){
			virtual_mono_dev->vb2_hal_state.is_streaming = false;
		}
	}
	mutex_unlock(&virtual_mono_dev->mutex);
	if (rc < 0)
		CAM_ERR(CAM_BRIDGE_SUB, "Stream off fails for camera slot id %d", virtual_mono_dev->matched_id);

	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_streamoff for camera slot id %d rc Ex", virtual_mono_dev->matched_id,rc);
	return rc;
}

static int mono_subdev_queue_reset(struct virtual_mono_subdev *virtual_mono_dev)
{
	int rc;
	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_queue_reset for camera slot id %d En", virtual_mono_dev->matched_id);
	mutex_lock(&virtual_mono_dev->mutex);
	if(virtual_mono_dev->vb2_hal_state.is_streaming == true){
		CAM_DBG(CAM_BRIDGE_SUB," vb2_streamoff vb2_hal");
		rc = vb2_streamoff(&virtual_mono_dev->vb2_hal.queue, virtual_mono_dev->vb2_hal_state.buf_type);
		if(rc >= 0){
			while(atomic_read(&virtual_mono_dev->vb2_hal_processing) != 0){
				CAM_WARN(CAM_BRIDGE_SUB,"vb2_hal_processing waitting for id %d",virtual_mono_dev->matched_id);
				mdelay(5);
			}
			virtual_mono_dev->vb2_hal_state.is_streaming = false;
			virtual_mono_dev->vb2_hal_state.req.count = 0;
			rc = vb2_reqbufs(&virtual_mono_dev->vb2_hal.queue, &virtual_mono_dev->vb2_hal_state.req);
		}
		else
			CAM_ERR(CAM_BRIDGE_SUB, "vb2_streamoff vb2_hal fail ");
	}
	if(virtual_mono_dev->vb2_camx_state.is_streaming == true){
		CAM_DBG(CAM_BRIDGE_SUB,"vb2_streamoff vb2_camx");
		rc = vb2_streamoff(&virtual_mono_dev->vb2_camx.queue, virtual_mono_dev->vb2_camx_state.buf_type);
		if(rc >= 0){
			while(atomic_read(&virtual_mono_dev->vb2_camx_processing) != 0){
				CAM_WARN(CAM_BRIDGE_SUB,"vb2_camx_processing waitting for id %d",virtual_mono_dev->matched_id);
				mdelay(5);
			}
			virtual_mono_dev->vb2_camx_state.is_streaming = false;
			virtual_mono_dev->vb2_camx_state.req.count = 0;
			rc = vb2_reqbufs(&virtual_mono_dev->vb2_camx.queue, &virtual_mono_dev->vb2_camx_state.req);
		}
		else
			CAM_ERR(CAM_BRIDGE_SUB, " vb2_streamoff vb2_camx fail ");
	}
	mutex_unlock(&virtual_mono_dev->mutex);
	CAM_INFO(CAM_BRIDGE_SUB, "mono_subdev_queue_reset for camera slot id %d Ex", virtual_mono_dev->matched_id);
	return rc;
}
static int mono_subdev_queue_release(struct virtual_mono_subdev *virtual_mono_dev)
{
	int rc = 0;
	CAM_INFO(CAM_BRIDGE_SUB, "CAM_RELEASE_DEV for camera slot id %d En", virtual_mono_dev->matched_id);
	if((virtual_mono_dev->vb2_camx_state.is_streaming == true) ||
		(virtual_mono_dev->vb2_hal_state.is_streaming == true))
	{
		mono_subdev_queue_reset(virtual_mono_dev);
	}
	while(atomic_read(&virtual_mono_dev->vb2_hal_processing) != 0)
	{
		CAM_WARN(CAM_BRIDGE_SUB,"vb2_hal_processing waitting for id %d",virtual_mono_dev->matched_id);
		mdelay(5);
	}
	vb2_queue_release(&virtual_mono_dev->vb2_hal.queue);
	memset(&virtual_mono_dev->vb2_hal.queue, 0x00, sizeof(struct vb2_queue));

	clear_vbqueue_tree_data(&virtual_mono_dev->vb2_hal_buffer_index);
	while(atomic_read(&virtual_mono_dev->vb2_camx_processing) != 0)
	{
		CAM_WARN(CAM_BRIDGE_SUB,"vb2_camx_processing waitting for id %d",virtual_mono_dev->matched_id);
		mdelay(5);
	}
	vb2_queue_release(&virtual_mono_dev->vb2_camx.queue);
	memset(&virtual_mono_dev->vb2_camx.queue, 0x00, sizeof(struct vb2_queue));
	clear_vbqueue_tree_data(&virtual_mono_dev->vb2_camx_buffer_index);
	CAM_INFO(CAM_BRIDGE_SUB, "CAM_RELEASE_DEV for camera slot id %d Ex", virtual_mono_dev->matched_id);
	return rc;
}
long virtual_mono_subdev_ioctl(struct v4l2_subdev *sd,
	unsigned int cmd, void *arg)
{

	struct virtual_mono_subdev *virtual_mono_dev = v4l2_get_subdevdata(sd);
	int rc = 0;

	struct cam_control *k_ioctl;
	CAM_DBG(CAM_BRIDGE_SUB, "virtual_mono_subdev_ioctl En");
	if ((!arg) || (cmd != VIDIOC_CAM_CONTROL)){
		CAM_ERR(CAM_BRIDGE_SUB, "Invalid argument cmd %d pid %d for camera slot id %d",cmd, task_tgid_nr(current), virtual_mono_dev->matched_id);
		return -EINVAL;
	}
    k_ioctl = (struct cam_control *)arg;
	if ((!k_ioctl->handle) && (k_ioctl->op_code != CAM_RELEASE_DEV)){
		CAM_ERR(CAM_BRIDGE_SUB, "Invalid k_ioctl argument k_ioctl->op_code 0x%x pid %d for camera slot id %d",k_ioctl->op_code, task_tgid_nr(current), virtual_mono_dev->matched_id);
		return -EINVAL;
	}

	switch (k_ioctl->op_code) {
		case VIDIOC_REQBUFS:
		{
			struct cam_bridge_reqbufs_cmd cmd;

			if (k_ioctl->size != sizeof(struct cam_bridge_reqbufs_cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_bridge_reqbufs_cmd))) {
				rc = -EFAULT;
				break;
			}

			rc = mono_subdev_reqbufs(virtual_mono_dev,&cmd);
			if (!rc){
				if (copy_to_user(
					u64_to_user_ptr(k_ioctl->handle),
					&cmd, sizeof(struct cam_bridge_reqbufs_cmd))) {
					rc = -EFAULT;
					break;
				}
			}
			else{
				CAM_ERR(CAM_BRIDGE_SUB, "VIDIOC_REQBUFS faild %d pid %d for camera slot id %d", rc, task_tgid_nr(current), virtual_mono_dev->matched_id);
			}
		}
			break;
		case VIDIOC_QBUF:
		{
			struct cam_bridge_qbuf_cmd cmd;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_bridge_qbuf_cmd))) {
				rc = -EFAULT;
				break;
			}

			rc = mono_subdev_qbuf(virtual_mono_dev,&cmd);
			if (!rc){
				if (copy_to_user(
					u64_to_user_ptr(k_ioctl->handle),
					&cmd, sizeof(struct cam_bridge_qbuf_cmd))) {
					rc = -EFAULT;
					break;
				}
			}
			else{
				CAM_ERR(CAM_BRIDGE_SUB, "VIDIOC_QBUF faild %d pid %d for camera slot id %d", rc, task_tgid_nr(current), virtual_mono_dev->matched_id);
			}
		}
			break;
		case VIDIOC_DQBUF:
		{
			struct cam_bridge_dqbuf_cmd cmd;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_bridge_dqbuf_cmd))) {
				rc = -EFAULT;
				break;
			}

			rc = mono_subdev_dqbuf(virtual_mono_dev,&cmd);
			if (!rc){
				if (copy_to_user(
					u64_to_user_ptr(k_ioctl->handle),
					&cmd, sizeof(struct cam_bridge_dqbuf_cmd))) {
					rc = -EFAULT;
					break;
				}
			}
			else{
				CAM_ERR(CAM_BRIDGE_SUB, "VIDIOC_DQBUF faild %d pid %d for camera slot id %d", rc, task_tgid_nr(current), virtual_mono_dev->matched_id);
			}
		}
			break;
		case VIDIOC_STREAMON:
		{
			struct cam_bridge_streamon_cmd cmd;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_bridge_streamon_cmd))) {
				rc = -EFAULT;
				break;
			}

			rc = mono_subdev_streamon(virtual_mono_dev,&cmd);
			if (!rc){
				if (copy_to_user(
					u64_to_user_ptr(k_ioctl->handle),
					&cmd, sizeof(struct cam_bridge_streamon_cmd))) {
					rc = -EFAULT;
					break;
				}
			}
			else{
				CAM_ERR(CAM_BRIDGE_SUB, "VIDIOC_STREAMON faild %d pid %d for camera slot id %d", rc, task_tgid_nr(current), virtual_mono_dev->matched_id);
			}
		}
			break;
		case VIDIOC_STREAMOFF:
		{
			struct cam_bridge_streamoff_cmd cmd;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_bridge_streamoff_cmd))) {
				rc = -EFAULT;
				break;
			}

			rc = mono_subdev_streamoff(virtual_mono_dev,&cmd);
			if (!rc){
				if (copy_to_user(
					u64_to_user_ptr(k_ioctl->handle),
					&cmd, sizeof(struct cam_bridge_streamoff_cmd))) {
					rc = -EFAULT;
					break;
				}
			}
			else{
				CAM_ERR(CAM_BRIDGE_SUB, "VIDIOC_STREAMOFF faild %d pid %d for camera slot id %d", rc, task_tgid_nr(current), virtual_mono_dev->matched_id);
			}
		}
			break;
		case CAM_RELEASE_DEV:
		{
			rc = mono_subdev_queue_release(virtual_mono_dev);
			if(rc){
				CAM_ERR(CAM_BRIDGE_SUB, "CAM_RELEASE_DEV faild %d pid %d for camera slot id %d", rc, task_tgid_nr(current), virtual_mono_dev->matched_id);
			}
		}
		break;
		case CAM_ACQUIRE_DEV:
		{
			rc = mono_sub_queue_init(virtual_mono_dev);
			if(rc){
				CAM_ERR(CAM_BRIDGE_SUB, "CAM_ACQUIRE_DEV faild %d pid %d for camera slot id %d", rc, task_tgid_nr(current), virtual_mono_dev->matched_id);
			}
		}
		break;
		default:
			rc = -ENOIOCTLCMD;
    }

	if(rc)
		CAM_ERR(CAM_BRIDGE_SUB, "virtual_mono_subdev_ioctl faild %d op_code 0x%x pid %d for camera slot id %d", rc, k_ioctl->op_code, task_tgid_nr(current), virtual_mono_dev->matched_id);
	return rc;
}

#ifdef CONFIG_COMPAT
static long virtual_mono_subdev_compat_ioctl(struct v4l2_subdev *sd,
	unsigned int cmd, unsigned long arg)
{
	int32_t rc = 0;
	struct cam_control cmd_data;

	if (copy_from_user(&cmd_data, (void __user *)arg,
		sizeof(cmd_data))) {
		CAM_ERR(CAM_BRIDGE_SUB, "Failed to copy from user_ptr=%pK size=%zu",
			(void __user *)arg, sizeof(cmd_data));
		return -EFAULT;
	}

	/* All the arguments converted to 64 bit here
	 * Passed to the api in core.c
	 */
	switch (cmd) {
	case VIDIOC_CAM_CONTROL:
		rc = virtual_mono_subdev_ioctl(sd, cmd, &cmd_data);
		break;
	default:
		CAM_ERR(CAM_BRIDGE_SUB, "Invalid compat ioctl cmd: %d", cmd);
		rc = -EINVAL;
	}

	if (!rc) {
		if (copy_to_user((void __user *)arg, &cmd_data,
			sizeof(cmd_data))) {
			CAM_ERR(CAM_BRIDGE_SUB,
				"Failed to copy to user_ptr=%pK size=%zu",
				(void __user *)arg, sizeof(cmd_data));
			rc = -EFAULT;
		}
	}

	return rc;
}
#endif

static struct v4l2_subdev_core_ops virtual_mono_subdev_core_ops = {
	.ioctl = virtual_mono_subdev_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = virtual_mono_subdev_compat_ioctl,
#endif
};

static const struct v4l2_subdev_ops virtual_mono_subdev_ops = {
	.core = &virtual_mono_subdev_core_ops,
};


static int32_t cam_virtual_mono_platform_probe(struct platform_device *pdev)
{
	struct virtual_mono_subdev *new_mono_subdev;
	int32_t              rc = 0;

	new_mono_subdev = devm_kzalloc(&pdev->dev,
		sizeof(struct virtual_mono_subdev), GFP_KERNEL);
	if (!new_mono_subdev)
		return -ENOMEM;


	mutex_init(&new_mono_subdev->mutex);
	mutex_init(&new_mono_subdev->vb2_hal.mutex);
	mutex_init(&new_mono_subdev->vb2_camx.mutex);
	new_mono_subdev->pdev = pdev;

	new_mono_subdev->v4l2_dev_str.pdev = pdev;
	strlcpy(new_mono_subdev->device_name, "cam_virtual_mono",sizeof(new_mono_subdev->device_name));
	new_mono_subdev->v4l2_dev_str.name = new_mono_subdev->device_name;
	new_mono_subdev->open_cnt = 0;
	new_mono_subdev->matched_id = pdev->id;
	new_mono_subdev->v4l2_dev_str.internal_ops =&virtual_mono_subdev_intern_ops;
	new_mono_subdev->v4l2_dev_str.ops = &virtual_mono_subdev_ops;
	new_mono_subdev->v4l2_dev_str.sd_flags =
		(V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS);
	new_mono_subdev->v4l2_dev_str.ent_function =
		CAM_VIRTUAL_DEVICE_TYPE;

	new_mono_subdev->v4l2_dev_str.token =
		new_mono_subdev;

	atomic_set(&new_mono_subdev->vb2_hal_processing, 0);
	atomic_set(&new_mono_subdev->vb2_camx_processing, 0);
	INIT_RADIX_TREE(&new_mono_subdev->vb2_hal_buffer_index, GFP_KERNEL);
	INIT_RADIX_TREE(&new_mono_subdev->vb2_camx_buffer_index, GFP_KERNEL);
	rc = cam_register_subdev(&(new_mono_subdev->v4l2_dev_str));
	if (rc < 0) {
		CAM_ERR(CAM_BRIDGE_SUB, "cam_register_subdev Failed rc: %d", rc);
		goto virtual_mono_no_resource;
	}

	platform_set_drvdata(pdev, new_mono_subdev);

	CAM_DBG(CAM_BRIDGE_SUB, "cam_virtual_mono_platform_probe rc: %d new_mono_subdev->open_cnt %d sloat id", rc,new_mono_subdev->open_cnt,new_mono_subdev->matched_id);
	return rc;

virtual_mono_no_resource:
	mutex_destroy(&new_mono_subdev->mutex);
	devm_kfree(&pdev->dev, new_mono_subdev);
	return rc;
}

static int32_t cam_virtual_mono_device_remove(struct platform_device *pdev)
{
	struct virtual_mono_subdev *new_mono_subdev =
		platform_get_drvdata(pdev);

	CAM_ERR(CAM_BRIDGE_SUB, "device remove invoked");

	mutex_destroy(&new_mono_subdev->mutex);

	cam_unregister_subdev(&(new_mono_subdev->v4l2_dev_str));

	platform_set_drvdata(pdev, NULL);

	v4l2_set_subdevdata(&(new_mono_subdev->v4l2_dev_str.sd), NULL);
	devm_kfree(&pdev->dev, new_mono_subdev);

	return 0;
}

static const struct of_device_id cam_virtual_mono_dt_match[] = {
	{.compatible = "qcom,virtual-mono"},
	{}
};

MODULE_DEVICE_TABLE(of, cam_virtual_mono_dt_match);

static struct platform_driver virtual_driver = {
	.probe = cam_virtual_mono_platform_probe,
	.remove = cam_virtual_mono_device_remove,
	.driver = {
		.name = "cam_virtual_mono",
		.owner = THIS_MODULE,
		.of_match_table = cam_virtual_mono_dt_match,
		.suppress_bind_attrs = true,
	},
};

int cam_quick_register_virtual_device(int index)
{

	int rc;
	struct platform_device *pdev;
	pdev = platform_device_alloc("cam_virtual_mono", index);
	if (!pdev) {
		rc = -ENOMEM;
		return rc;
	}
	rc = platform_device_add(pdev);
	if (rc)
		goto put_device;

	CAM_INFO(CAM_BRIDGE_SUB, "Mono virtual device register %d ret %d",index,rc);
	return rc;

put_device:
	platform_device_put(pdev);
	return rc;
}

EXPORT_SYMBOL(cam_quick_register_virtual_device);

static int32_t __init cam_virtual_mono_init_module(void)
{
	return platform_driver_register(&virtual_driver);
}

static void __exit cam_virtual_mono_exit_module(void)
{
	platform_driver_unregister(&virtual_driver);
}

module_init(cam_virtual_mono_init_module);
module_exit(cam_virtual_mono_exit_module);
MODULE_DESCRIPTION("Pico Quick Virtual subdev");
MODULE_LICENSE("GPL v2");