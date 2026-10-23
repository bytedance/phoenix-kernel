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

#include <mm/slab.h>

#include <media/v4l2-fh.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/cam_defs.h>

#include "cam_mem_mgr.h"
#include "cam_quick_bridge.h"
#include "cam_debug_util.h"
#include "cam_common_util.h"
#include "cam_req_mgr_dev.h"
#include "cam_req_mgr_core.h"
#include "cam_sync_api.h"
#include <media/cam_sync.h>

struct cam_quick_bridge_device g_bridge_dev;



#define QUICK_BRIDGE_VIDEO_NUMBER 10



/*
 * cam_quick_bridge_ctx_from_fh - Get fd context from v4l2 fh.
 * @fh: Pointer to v4l2 fh.
 */
static inline struct cam_quick_bridge_ctx *cam_quick_bridge_ctx_from_fh(struct v4l2_fh *fh)
{
	return container_of(fh, struct cam_quick_bridge_ctx, fh);
}






static int cam_subscribe_event(struct v4l2_fh *fh,
	const struct v4l2_event_subscription *sub)
{
	int ret;
	CAM_DBG(CAM_BRIDGE, "cam_subscribe_event");
	ret = bridge_cam_subscribe_event(fh,sub);
	return ret;
}

static int cam_unsubscribe_event(struct v4l2_fh *fh,
	const struct v4l2_event_subscription *sub)
{
	CAM_DBG(CAM_BRIDGE, "cam_unsubscribe_event");
	return bridge_cam_unsubscribe_event(fh,sub);
}

int cam_release_memory(struct list_head* info_head,uint32_t buf_handle)
{
	struct cam_memory_info *mem_info, *temp;
	list_for_each_entry_safe(mem_info, temp, info_head, entry) {

		if (buf_handle == mem_info->buf_handle) {
			CAM_DBG(CAM_BRIDGE, "cam_release_memory handle %d",mem_info->buf_handle);
			list_del_init(&mem_info->entry);
			kfree(mem_info);
		}
	}
	return 0;
}

int cam_add_memory(struct list_head* info_head,uint32_t buf_handle)
{
	int rc;
	struct cam_memory_info *mem_info = NULL;
	mem_info = kzalloc(sizeof(*mem_info),
		GFP_KERNEL);
	if (!mem_info) {
		rc = -ENOMEM;
		return rc;
	}
	mem_info->buf_handle = buf_handle;
	list_add_tail(&mem_info->entry, info_head);
	CAM_DBG(CAM_BRIDGE, "cam_add_memory handle %d",mem_info->buf_handle);
	return 0;
}
static long cam_bridge_private_ioctl(struct file *file, void *fh,
	bool valid_prio, unsigned int cmd, void *arg)
{

	int rc = 0;
    struct cam_control *k_ioctl;
	struct cam_private_ioctl_arg *pk_ioctl;
	struct v4l2_fh *vfh = file->private_data;
	struct cam_quick_bridge_ctx *ctx = cam_quick_bridge_ctx_from_fh(vfh);

	if ((!arg) || (cmd != VIDIOC_CAM_CONTROL))
		return -EINVAL;

    k_ioctl = (struct cam_control *)arg;
	if (!k_ioctl->handle)
		return -EINVAL;

    switch (k_ioctl->op_code) {
		case CAM_REQ_MGR_CREATE_SESSION:{
			struct cam_req_mgr_session_info ses_info;
			rc = crm_cam_private_ioctl(file,fh,valid_prio,cmd,arg);
			if (!rc) {
				if (copy_from_user(&ses_info,
					u64_to_user_ptr(k_ioctl->handle),
					sizeof(struct cam_req_mgr_session_info))) {
					return -EFAULT;
				}
				CAM_DBG(CAM_BRIDGE, "CAM_REQ_MGR_CREATE_SESSION %x",ses_info.session_hdl);
				cam_mono_add_session(ses_info.session_hdl);
			}
			break;
		}
		case CAM_REQ_MGR_DESTROY_SESSION:{
			struct cam_req_mgr_session_info ses_info;
			if (k_ioctl->size != sizeof(ses_info))
				return -EINVAL;

			if (copy_from_user(&ses_info,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_req_mgr_session_info))) {
				return -EFAULT;
			}
			rc = crm_cam_private_ioctl(file,fh,valid_prio,cmd,arg);
			if (!rc) {

				CAM_DBG(CAM_BRIDGE, "CAM_REQ_MGR_DESTROY_SESSION %x",ses_info.session_hdl);
				cam_mono_release_session(ses_info.session_hdl);
			}
			break;
		}
		case CAM_REQ_MGR_LINK_V2:
		case CAM_REQ_MGR_LINK_CONTROL:
		case CAM_REQ_MGR_UNLINK:
		case CAM_REQ_MGR_SCHED_REQ:
		case CAM_REQ_MGR_FLUSH_REQ:

			rc = crm_cam_private_ioctl(file,fh,valid_prio,cmd,arg);
			break;
		case CAM_REQ_MGR_SYNC_CREATE:{
			CAM_DBG(CAM_BRIDGE, "CAM_REQ_MGR_SYNC_CREATE");
			pk_ioctl = (struct cam_private_ioctl_arg *)arg;
			pk_ioctl->id = CAM_SYNC_CREATE;
			rc = bridge_cam_sync_handle_create(pk_ioctl);
			break;
		}
		case CAM_REQ_MGR_SYNC_REGISTER_PAYLOAD:{
			CAM_DBG(CAM_BRIDGE, "CAM_REQ_MGR_SYNC_REGISTER_PAYLOAD");
			pk_ioctl = (struct cam_private_ioctl_arg *)arg;
			pk_ioctl->id = CAM_SYNC_REGISTER_PAYLOAD;
			rc = bridge_cam_sync_handle_register_user_payload(pk_ioctl);
			break;
		}
		case CAM_REQ_MGR_SYNC_DESTROY:{
			CAM_DBG(CAM_BRIDGE, " CAM_REQ_MGR_SYNC_DESTROY");
			pk_ioctl = (struct cam_private_ioctl_arg *)arg;
			pk_ioctl->id = CAM_SYNC_DESTROY;
			rc = bridge_cam_sync_handle_destroy(pk_ioctl);
			break;
		}
		case CAM_REQ_MGR_ALLOC_BUF: {
			struct cam_mem_mgr_alloc_cmd cmd;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_mem_mgr_alloc_cmd))) {
				rc = -EFAULT;
				break;
			}

			if(!cam_mem_state_inited()){
				rc = cam_mem_mgr_init();
				if (rc) {
					CAM_ERR(CAM_BRIDGE, "mem mgr init failed");
					break;
				}
			}
			rc = cam_mem_mgr_alloc_and_map(&cmd);
			if (!rc)
				if (copy_to_user(
					u64_to_user_ptr(k_ioctl->handle),
					&cmd, sizeof(struct cam_mem_mgr_alloc_cmd))) {
					rc = -EFAULT;
					break;
				}

				mutex_lock(&ctx->lock);
				cam_add_memory(&ctx->memory_info_head,cmd.out.buf_handle);
				mutex_unlock(&ctx->lock);
			}
			break;
		case CAM_REQ_MGR_MAP_BUF: {
			struct cam_mem_mgr_map_cmd cmd;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_mem_mgr_map_cmd))) {
				rc = -EFAULT;
				break;
			}

			rc = cam_mem_mgr_map(&cmd);
			if (!rc)
				if (copy_to_user(
					u64_to_user_ptr(k_ioctl->handle),
					&cmd, sizeof(struct cam_mem_mgr_map_cmd))) {
					rc = -EFAULT;
					break;
				}
			}
			break;
		case CAM_REQ_MGR_RELEASE_BUF: {
			struct cam_mem_mgr_release_cmd cmd;
			uint32_t temp_handle;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_mem_mgr_release_cmd))) {
				rc = -EFAULT;
				break;
			}

			temp_handle = cmd.buf_handle;
			rc = cam_mem_mgr_release(&cmd);
			if (!rc){
				mutex_lock(&ctx->lock);
				cam_release_memory(&ctx->memory_info_head,temp_handle);
				mutex_unlock(&ctx->lock);
			}

			}
			break;
		case CAM_REQ_MGR_CACHE_OPS: {
			struct cam_mem_cache_ops_cmd cmd;

			if (k_ioctl->size != sizeof(cmd))
				return -EINVAL;

			if (copy_from_user(&cmd,
				u64_to_user_ptr(k_ioctl->handle),
				sizeof(struct cam_mem_cache_ops_cmd))) {
				rc = -EFAULT;
				break;
			}

			rc = cam_mem_mgr_cache_ops(&cmd);
			if (rc)
				rc = -EINVAL;
			}
			break;
		default:
			rc = -ENOIOCTLCMD;
    }
    CAM_DBG(CAM_BRIDGE, "cam_private_ioctl rc %d Ex",rc);

	return rc;
}

static const struct v4l2_ioctl_ops g_cam_ioctl_ops = {
	.vidioc_subscribe_event = cam_subscribe_event,
	.vidioc_unsubscribe_event = cam_unsubscribe_event,
	.vidioc_default = cam_bridge_private_ioctl,
};



int cam_quick_register_subdev(struct virtual_mono_subdev *csd)
{
	struct v4l2_subdev *sd;
	int rc;

	if (g_bridge_dev.state != true) {
		CAM_ERR(CAM_BRIDGE, "camera root device not ready yet");
		return -ENODEV;
	}

	if (!csd || !csd->name) {
		CAM_ERR(CAM_BRIDGE, "invalid arguments");
		return -EINVAL;
	}

	mutex_lock(&g_bridge_dev.dev_lock);
	if ((g_bridge_dev.subdev_nodes_created) &&
		(csd->sd_flags & V4L2_SUBDEV_FL_HAS_DEVNODE)) {
		CAM_ERR(CAM_BRIDGE,
			"dynamic node is not allowed, name: %s, type :%d",
			csd->name, csd->ent_function);
		rc = -EINVAL;
		goto reg_fail;
	}

	sd = &csd->sd;
	v4l2_subdev_init(sd, csd->ops);
	sd->internal_ops = csd->internal_ops;
	snprintf(sd->name, V4L2_SUBDEV_NAME_SIZE, "%s", csd->name);
	v4l2_set_subdevdata(sd, csd->token);

	sd->flags = csd->sd_flags;
	sd->entity.num_pads = 0;
	sd->entity.pads = NULL;
	sd->entity.function = csd->ent_function;

	rc = v4l2_device_register_subdev(g_bridge_dev.v4l2_dev, sd);
	if (rc) {
		CAM_ERR(CAM_BRIDGE, "register subdev failed");
		goto reg_fail;
	}
	g_bridge_dev.count++;
	CAM_ERR(CAM_BRIDGE, "cam_quick_register_subdev count %d", g_bridge_dev.count);
reg_fail:
	mutex_unlock(&g_bridge_dev.dev_lock);
	return rc;
}
EXPORT_SYMBOL(cam_quick_register_subdev);

int cam_quick_unregister_subdev(struct virtual_mono_subdev *csd)
{
	if (g_bridge_dev.state != true) {
		CAM_ERR(CAM_BRIDGE, "camera root device not ready yet");
		return -ENODEV;
	}

	mutex_lock(&g_bridge_dev.dev_lock);
	v4l2_device_unregister_subdev(&csd->sd);
	g_bridge_dev.count--;
	mutex_unlock(&g_bridge_dev.dev_lock);

	return 0;
}
EXPORT_SYMBOL(cam_quick_unregister_subdev);

static int cam_bridge_open(struct file *filep)
{

    struct cam_quick_bridge_ctx *ctx;
	struct video_device *vfd;
	int ret;
    CAM_INFO(CAM_BRIDGE, "cam_bridge_open  En");
	mutex_lock(&g_bridge_dev.dev_lock);
	if(g_bridge_dev.open_cnt < 1){
		ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
		vfd = video_devdata(filep);
		v4l2_fh_init(&ctx->fh, vfd);
		filep->private_data = &ctx->fh;
		v4l2_fh_add(&ctx->fh);
		INIT_LIST_HEAD(&ctx->memory_info_head);
		mutex_init(&ctx->lock);
	}else{
		ret = 0;
	}
	g_bridge_dev.open_cnt++;
    CAM_INFO(CAM_BRIDGE, " Quick Bridge open cnt %d Ex", g_bridge_dev.open_cnt);
	mutex_unlock(&g_bridge_dev.dev_lock);
	return ret;
}

int cam_release_all_memory(struct list_head* info_head)
{
	int ret;
	struct cam_memory_info *mem_info, *temp;
	list_for_each_entry_safe(mem_info, temp, info_head, entry) {
		struct cam_mem_mgr_release_cmd cmd;
		cmd.buf_handle = mem_info->buf_handle;
		ret = cam_mem_mgr_release(&cmd);
		list_del_init(&mem_info->entry);
		CAM_DBG(CAM_BRIDGE, "cam_release_memory handle %d",mem_info->buf_handle);
		kfree(mem_info);
	}
	return ret;
}
static int cam_bridge_close(struct file *filep)
{
	struct v4l2_subdev *sd;
	struct v4l2_fh *vfh = filep->private_data;
	struct v4l2_subdev_fh *subdev_fh = to_v4l2_subdev_fh(vfh);
    struct cam_quick_bridge_ctx *ctx = cam_quick_bridge_ctx_from_fh(vfh);

    mutex_lock(&g_bridge_dev.dev_lock);
	CAM_INFO(CAM_BRIDGE, " Quick Bridge open_cnt %d", g_bridge_dev.open_cnt);
	if(g_bridge_dev.open_cnt == 1){
		CAM_INFO(CAM_BRIDGE," cam_bridge_close release resource");

		list_for_each_entry(sd, &g_bridge_dev.v4l2_dev->subdevs, list) {
			if (!(sd->flags & V4L2_SUBDEV_FL_HAS_DEVNODE))
				continue;
			if (sd->internal_ops && sd->internal_ops->close) {
				CAM_DBG(CAM_CRM, "Invoke subdev close for device %s",
					sd->name);
				sd->internal_ops->close(sd, subdev_fh);
			}
		}
		if (!list_empty(&ctx->memory_info_head))
		{
			CAM_INFO(CAM_BRIDGE, "memory goto release memory");
			cam_release_all_memory(&ctx->memory_info_head);
		}
		else
		{
			CAM_INFO(CAM_BRIDGE, "memory have released");
		}
		cam_mono_release_all_fence();
		cam_mono_release_all_session();
		mutex_destroy(&ctx->lock);
		v4l2_fh_release(filep);
	}
	g_bridge_dev.open_cnt--;
	mutex_unlock(&g_bridge_dev.dev_lock);
	return 0;
}

/*Todo*/
static unsigned int cam_bridge_poll(struct file *f,
	struct poll_table_struct *pll_table)
{
	int rc = 0;
	struct v4l2_fh *eventq = f->private_data;

	if (!eventq)
		return -EINVAL;

	poll_wait(f, &eventq->wait, pll_table);
	if (v4l2_event_pending(eventq))
		rc = POLLPRI;
	return rc;
}



static struct v4l2_file_operations g_cam_fops = {
	.owner  = THIS_MODULE,
	.open   = cam_bridge_open,
	.poll   = cam_bridge_poll,
	.release = cam_bridge_close,
	.unlocked_ioctl   = video_ioctl2,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = video_ioctl2,
#endif
};




static int cam_media_device_setup(struct device *dev)
{
	int rc;

	g_bridge_dev.v4l2_dev->mdev = kzalloc(sizeof(*g_bridge_dev.v4l2_dev->mdev),
		GFP_KERNEL);
	if (!g_bridge_dev.v4l2_dev->mdev) {
		rc = -ENOMEM;
		goto mdev_fail;
	}

	media_device_init(g_bridge_dev.v4l2_dev->mdev);
	g_bridge_dev.v4l2_dev->mdev->dev = dev;
	strlcpy(g_bridge_dev.v4l2_dev->mdev->model, "cam-quick-bridge-devno",
		sizeof(g_bridge_dev.v4l2_dev->mdev->model));

	rc = media_device_register(g_bridge_dev.v4l2_dev->mdev);
	if (rc)
		goto media_fail;

	return rc;

media_fail:
	kfree(g_bridge_dev.v4l2_dev->mdev);
	g_bridge_dev.v4l2_dev->mdev = NULL;
mdev_fail:
	return rc;
}

static void cam_media_device_cleanup(void)
{
	media_entity_cleanup(&g_bridge_dev.video->entity);
	media_device_unregister(g_bridge_dev.v4l2_dev->mdev);
	kfree(g_bridge_dev.v4l2_dev->mdev);
	g_bridge_dev.v4l2_dev->mdev = NULL;
}

static int cam_video_device_setup(void)
{
	int rc;

	g_bridge_dev.video = video_device_alloc();
	if (!g_bridge_dev.video) {
		rc = -ENOMEM;
		goto video_fail;
	}

	g_bridge_dev.video->v4l2_dev = g_bridge_dev.v4l2_dev;

	strlcpy(g_bridge_dev.video->name, "cam-quick-bridge",
		sizeof(g_bridge_dev.video->name));
	g_bridge_dev.video->release = video_device_release;
	g_bridge_dev.video->fops = &g_cam_fops;
	g_bridge_dev.video->ioctl_ops = &g_cam_ioctl_ops;
	g_bridge_dev.video->minor = -1;
	g_bridge_dev.video->vfl_type = VFL_TYPE_GRABBER;
    g_bridge_dev.video->vfl_dir = VFL_DIR_TX; // ????

	rc = video_register_device(g_bridge_dev.video, VFL_TYPE_GRABBER, QUICK_BRIDGE_VIDEO_NUMBER);
	if (rc)
		goto v4l2_fail;

	rc = media_entity_pads_init(&g_bridge_dev.video->entity, 0, NULL);
	if (rc)
		goto entity_fail;

	g_bridge_dev.video->entity.function = CAM_QUICK_BRIDGE_DEVICE_TYPE;
	g_bridge_dev.video->entity.name = video_device_node_name(g_bridge_dev.video);

	return rc;
entity_fail:
	video_unregister_device(g_bridge_dev.video);
v4l2_fail:
	video_device_release(g_bridge_dev.video);
video_fail:
	g_bridge_dev.video = NULL;
	return rc;
}


static int cam_v4l2_device_setup(struct device *dev)
{
	int rc;

	g_bridge_dev.v4l2_dev = kzalloc(sizeof(*g_bridge_dev.v4l2_dev),
		GFP_KERNEL);
	CAM_INFO(CAM_BRIDGE, "cam_v4l2_device_setup En");
	if (!g_bridge_dev.v4l2_dev)
		return -ENOMEM;

	rc = v4l2_device_register(dev, g_bridge_dev.v4l2_dev);
	if (rc)
		goto reg_fail;

	return rc;

reg_fail:
	kfree(g_bridge_dev.v4l2_dev);
	g_bridge_dev.v4l2_dev = NULL;
	return rc;
}

static void cam_v4l2_device_cleanup(void)
{
	v4l2_device_unregister(g_bridge_dev.v4l2_dev);
	kfree(g_bridge_dev.v4l2_dev);
	g_bridge_dev.v4l2_dev = NULL;
}

static void cam_video_device_cleanup(void)
{
	video_unregister_device(g_bridge_dev.video);
	video_device_release(g_bridge_dev.video);
	g_bridge_dev.video = NULL;
}


static int cam_bridge_remove(struct platform_device *pdev)
{
	cam_media_device_cleanup();
	cam_video_device_cleanup();
	cam_v4l2_device_cleanup();
	mutex_destroy(&g_bridge_dev.dev_lock);
	mutex_destroy(&g_bridge_dev.cam_lock);
	g_bridge_dev.state = false;

	return 0;
}


static int cam_bridge_probe(struct platform_device *pdev)
{

	int rc;

	CAM_INFO(CAM_BRIDGE, "cam_bridge_probe En");
	rc = cam_v4l2_device_setup(&pdev->dev);
	if (rc)
		return rc;

	rc = cam_media_device_setup(&pdev->dev);
	if (rc)
		goto media_setup_fail;

	rc = cam_video_device_setup();
	if (rc)
		goto video_setup_fail;

	g_bridge_dev.open_cnt = 0;
	mutex_init(&g_bridge_dev.cam_lock);
	spin_lock_init(&g_bridge_dev.cam_eventq_lock);
	mutex_init(&g_bridge_dev.dev_lock);

	g_bridge_dev.state = true;
	CAM_INFO(CAM_BRIDGE, "cam_bridge_probe Ex");
	return rc;

video_setup_fail:
	cam_media_device_cleanup();
media_setup_fail:
	cam_v4l2_device_cleanup();
	CAM_ERR(CAM_BRIDGE, "video_setup_fail Ex");
	return rc;
}

static const struct of_device_id cam_bridge_dt_match[] = {
	{.compatible = "qcom,cam-quick-bridge"},
	{}
};
MODULE_DEVICE_TABLE(of, cam_bridge_dt_match);

/* cam_bridge platform driver definition */
static struct platform_driver bridge_driver = {
	.probe = cam_bridge_probe,
	.remove = cam_bridge_remove,
	.driver = {
		.name = "cam_quick_bridge",
		.owner = THIS_MODULE,
		.of_match_table = cam_bridge_dt_match,
		.suppress_bind_attrs = true,
	},
};

int cam_quick_bridge_create_subdev_nodes(void)
{
	int rc;
	struct v4l2_subdev *sd;

	if (!g_bridge_dev.v4l2_dev)
		return -EINVAL;

	if (g_bridge_dev.state != true) {
		CAM_ERR(CAM_BRIDGE, "camera root device not ready yet");
		return -ENODEV;
	}

	mutex_lock(&g_bridge_dev.dev_lock);
	if (g_bridge_dev.subdev_nodes_created)	{
		rc = -EEXIST;
		goto create_fail;
	}

	rc = v4l2_device_register_subdev_nodes(g_bridge_dev.v4l2_dev);
	if (rc) {
		CAM_ERR(CAM_BRIDGE, "failed to register the sub devices");
		goto create_fail;
	}

	list_for_each_entry(sd, &g_bridge_dev.v4l2_dev->subdevs, list) {
		if (!(sd->flags & V4L2_SUBDEV_FL_HAS_DEVNODE))
			continue;
		sd->entity.name = video_device_node_name(sd->devnode);
		CAM_DBG(CAM_BRIDGE, "created node :%s", sd->entity.name);
	}

	g_bridge_dev.subdev_nodes_created = true;

create_fail:
	mutex_unlock(&g_bridge_dev.dev_lock);
	return rc;
}

static int __init cam_quick_bridge_init(void)
{
	CAM_INFO(CAM_BRIDGE, "cam_bridge_init_module");
	return platform_driver_register(&bridge_driver);
}

static int __init cam_quick_bridge_late_init(void)
{
	return cam_quick_bridge_create_subdev_nodes();
}
static void __exit cam_quick_bridge_exit(void)
{
	CAM_INFO(CAM_BRIDGE, "cam_bridge_exit_module");
	platform_driver_unregister(&bridge_driver);
}


module_init(cam_quick_bridge_init);
late_initcall(cam_quick_bridge_late_init);
module_exit(cam_quick_bridge_exit);
MODULE_DESCRIPTION("Pico Quick Bridge driver");
MODULE_LICENSE("GPL v2");
