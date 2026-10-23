// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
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
#include <media/v4l2-subdev.h>
#include <linux/delay.h>
#include <linux/spinlock.h>

#include <media/cam_defs.h>
#include <media/cam_sync.h>
#include <media/cam_req_mgr.h>

#include "cam_req_mgr_dev.h"
#include "cam_subdevice_hub.h"
#include "cam_sync_api.h"
#include "cam_req_mgr_core.h"
#include "cam_mem_mgr.h"
#include "cam_subdevice_memento.h"
#include "cam_debug_util.h"

#define HUB_PREFIX "hub"

#ifdef __CAMERA_EDITOR__
#define CAM_REQ_MGR_EVENT_MAX 240
#endif

#define MAX_OPEN_CRM_PROCESS 8
#define MAX_FDS 1024


static struct v4l2_file_operations hub_video_device_fops;
static struct v4l2_file_operations hub_v4l2_subdev_fops;
static struct v4l2_ioctl_ops hub_video_device_ioctl;

struct multi_client_flag_map_t {
	uint32_t device_function;
	bool     is_needed;
} device_need_multi_client_map[] = {
	{
		.device_function = CAM_VNODE_DEVICE_TYPE,
		.is_needed = true,
	},

	{
		.device_function = CAM_ICP_DEVICE_TYPE,
		.is_needed = true,
	},

	{
		.device_function = CAM_SYNC_DEVICE_TYPE,
		.is_needed = true,
	}

};


enum work_struct_private_type {
	VIDEO_OPEN,
	VIDEO_CLOSE,
	SUBDEVICE_OPEN,
	SUBDEVICE_CLOSE,
};


struct open_work_private_data
{
	char path_name[64];
	struct file **f; /*out*/
	struct completion wait;
};

struct close_work_private_data
{
	struct file *f; /*out*/
	struct completion wait;
};

struct work_struct_private {
	enum work_struct_private_type type;
	struct work_struct  work;
	union {
		struct open_work_private_data p_open;
		struct close_work_private_data p_close;
	}u;
};

struct subdevice_hub_private {
	struct media_device mdev; //new media device
	struct list_head video_device_list; // struct video_subdevice_private list
	spinlock_t lock; //global lock
	struct workqueue_struct *work_queue; //workqueue
};

struct v4l2_subdevice_private {
	struct v4l2_subdev *origin_subdev; //origin v4l2 sub device
	struct v4l2_subdev *subdev; //new v4l2 subdevice
	struct video_subdevice_private *pvdev;

	bool enable_multiclient_feature; //flags for device driver support multi client

	struct v4l2_file_operations *origin_file_ops; //hooked video device file ops

	struct v4l2_file_operations new_file_ops; //hooked video device file ops

	struct file *origin_sdev_file_instance; //v4l2-subdevice file instace

	struct v4l2_subdev_internal_ops *origin_internal_ops; //origin internal ops

	struct list_head sub_device_file_private_list; // listed subdevice file private struct v4l2_subdevice_file_private

	struct list_head list; //this struct in other list

};

struct video_subdevice_private {
	struct video_device *vdev;  //new video device
	struct video_device *origin_vdev; //origin video device

	struct v4l2_device  *v4l2_dev; //new v4l2 device
	atomic_t shark_instance; //current video device shark instance

	struct list_head subdevice_list; //subdevice list head struct v4l2_subdevice_private

	struct v4l2_file_operations *origin_file_ops; //hooked video device file ops
	struct v4l2_file_operations new_file_ops; //hooked video device file ops
	struct v4l2_ioctl_ops *origin_ioctl_ops; //hooked video device ioctl ops

	struct file *origin_vdev_file_instance;

	bool enable_multiclient_feature; //flags for device driver support multi client

	struct list_head v4l2_event_subscribed_list; //listed all subscribed events struct v4l2_event_subscribed_data

	struct list_head video_device_file_private_list; //listed all video_device_file_private in this sub device

	struct mutex device_ioctl_mutex;
	bool device_ioctl_locked;


	struct list_head list; //this struct in other list
	spinlock_t lock; //device global lock
	struct mutex open_lock; //device open lock
};

struct fence_data {
	struct cam_sync_info sync_info;
	struct list_head list; //this struct in other list
};

struct session_data {
	struct cam_req_mgr_session_info session_info;
	struct list_head list; //this struct in other list
	struct rcu_head rcu_head;
};

struct buffer_data {
	struct cam_mem_mgr_alloc_cmd buffer_info;
	struct list_head list;
};

struct link_data {
	struct cam_req_mgr_ver_info ver_info;
	struct list_head list;
};

struct v4l2_event_subscribed_data {
	struct v4l2_event_subscription evt; //subscribed event
	atomic_t ref_count;
	struct list_head list; //this struct in other list
};

struct video_device_file_private {
	struct video_subdevice_private *pvdev; //private video device

	struct list_head fence_data_list; //fence data list struct fence_data

	struct list_head session_data_list; //session data list struct session_data

	struct list_head buffer_alloc_list; //buffer alloc list struct buffer_data

	struct list_head link_data_list; //link info list struct link_data

	pid_t tgid; //opened process id

	spinlock_t fence_data_lock;
	spinlock_t session_data_list_lock;

	struct v4l2_fh fh;

	struct list_head list;

	spinlock_t lock; //device global lock
};

struct v4l2_subdevice_file_private {
	struct video_subdevice_private *pvdev;
	struct v4l2_subdevice_private *psdev;
	struct v4l2_subdev_fh subdev_fh;

	struct list_head list;

};

static atomic_t g_process_id[MAX_OPEN_CRM_PROCESS];

struct subdevice_hub_private g_hub_device_private;

bool cam_device_hub_match_tgid(pid_t tgid)
{
	bool rc = false;
	int i;
	for (i = 0; i < MAX_OPEN_CRM_PROCESS; i++) {
		if (atomic_read(&g_process_id[i]) == tgid) {
			rc = true;
			break;
		}
	}
	return rc;
}

static bool _find_subdev_private_and_video_device_private(struct v4l2_subdev *sd, struct video_subdevice_private **video_p, struct v4l2_subdevice_private **v4l2_sub_p)
{
	struct video_subdevice_private *entry = NULL;
	struct v4l2_subdevice_private  *sub_entry;
	*video_p = NULL;
	*v4l2_sub_p = NULL;

	rcu_read_lock();
	list_for_each_entry_rcu(entry, &g_hub_device_private.video_device_list, list) {
		list_for_each_entry_rcu(sub_entry, &entry->subdevice_list, list) {
			if (sub_entry->origin_subdev == sd || sd == sub_entry->subdev) {
				*video_p = entry;
				*v4l2_sub_p = sub_entry;
				rcu_read_unlock();
				return true;
			}
		}
	}
	rcu_read_unlock();

	return false;
}

static bool _is_device_type_need_multi_client(uint32_t function)
{
	uint32_t i = 0;
	for (i = 0; i < sizeof(device_need_multi_client_map)/sizeof(device_need_multi_client_map[0]); i++) {
		if (device_need_multi_client_map[i].device_function == function) {
			return true;
		}
	}
	return false;
}

/*static bool _is_origin_v4l2_sub_device()*/
/*{*/

/*}*/

static bool _is_origin_video_device(struct video_device *vdev, /*out*/struct video_subdevice_private **_entry)
{
	struct video_subdevice_private *entry = NULL;
	*_entry = NULL;

	rcu_read_lock();
	list_for_each_entry_rcu(entry, &g_hub_device_private.video_device_list, list) {
		if (entry->origin_vdev == vdev) {
			if (_entry) {
				*_entry = entry;
			}
			rcu_read_unlock();
			return true;
		}
		if (entry->vdev == vdev) {
			if (_entry) {
				*_entry = entry;
			}
			rcu_read_unlock();
			return true;
		}
	}
	rcu_read_unlock();

	return false;
}

static void _video_device_workfn(struct work_struct *work)
{
	struct work_struct_private *private = container_of(work, struct work_struct_private, work);
	if (private->type == VIDEO_OPEN || private->type == SUBDEVICE_OPEN) {
		*private->u.p_open.f = filp_open(private->u.p_open.path_name, O_RDWR, 0);
		if (IS_ERR(*private->u.p_open.f)) {
			CAM_ERR(CAM_HUB, "can not open device: %s", private->u.p_open.path_name);
		}
		complete(&private->u.p_open.wait);

	} else if (private->type == VIDEO_CLOSE || private->type == SUBDEVICE_CLOSE) {
		__fput_sync(private->u.p_close.f);
		complete(&private->u.p_close.wait);
	}
}

//caojie.12g@camera team 20230324 fix cam-icp open timeout,change timeout by name
static int getTimeout(uint32_t function)
{
    int timeout = 0;

    switch(function)
    {
        case CAM_ICP_DEVICE_TYPE:
            timeout = 5000;
            break;

        default:
            timeout = 500;
            break;
    }

    return timeout;
}

static int unlock_ioctl(struct video_subdevice_private *private)
{
	if (private->device_ioctl_locked == true) {
		private->device_ioctl_locked = false;
		mutex_unlock(&private->device_ioctl_mutex);
	}
	return 0;
}

//video device open
static int video_device_open(struct file *f)
{
	int rc = 0, i;
	struct video_subdevice_private *entry = NULL;
	struct video_device *vdev = video_devdata(f);
	bool is_origin_vdev = false;
	struct video_device_file_private *private_data;
	struct work_struct_private *workprivate = NULL;


	is_origin_vdev = _is_origin_video_device(vdev, &entry);
	if (entry == NULL) {
			CAM_ERR(CAM_HUB, "can not find vdev: %p in hub private video_device_list", vdev);
			rc = -1;
			goto out;
	}

	if (vdev->entity.function == CAM_VNODE_DEVICE_TYPE) {
		for (i = 0; i < MAX_OPEN_CRM_PROCESS; i++) {
			if (atomic_read(&g_process_id[i]) == -1) {
				atomic_set(&g_process_id[i], task_tgid_nr(current));
				break;
			}
		}
	}

	//check enable multi client feature
	if (entry->enable_multiclient_feature == false) {
		//call original open direct
		return entry->origin_file_ops->open(f);
	} else {
		//need support multi client feature
		//lock
		mutex_lock(&entry->open_lock);
		if (entry->origin_vdev_file_instance == NULL) {
			//construct /dev/vidoeX
			workprivate = kzalloc(sizeof(struct work_struct_private), GFP_KERNEL);
			if (workprivate == NULL) {
				CAM_ERR(CAM_HUB, "can not alloc mem for struct work_struct_private");
				mutex_unlock(&entry->open_lock);
				return -1;
			}

			workprivate->type = VIDEO_OPEN;
			snprintf(workprivate->u.p_open.path_name, sizeof(workprivate->u.p_open.path_name), "/dev/%s", video_device_node_name(entry->origin_vdev));
			workprivate->u.p_open.f = &entry->origin_vdev_file_instance;
			init_completion(&workprivate->u.p_open.wait);
			//init work
			INIT_WORK(&workprivate->work, _video_device_workfn);

			//reset file ops to origin
			entry->origin_vdev->fops = entry->origin_file_ops;

			CAM_INFO(CAM_HUB, "entry->origin_vdev_file_instance == NULL, need act open dev: %s, path: %s", \
				entry->origin_vdev->name, workprivate->u.p_open.path_name);

			queue_work(g_hub_device_private.work_queue, &workprivate->work);

			//wait work complete
			if (wait_for_completion_timeout(&workprivate->u.p_open.wait, msecs_to_jiffies(getTimeout(vdev->entity.function))) == 0)  {
				mutex_unlock(&entry->open_lock);
				CAM_ERR(CAM_HUB, "wait open timeout, dev: %s", entry->origin_vdev->name);
				kfree(workprivate);
				entry->origin_vdev->fops = &entry->new_file_ops;
				return -1;
			}

			CAM_INFO(CAM_HUB, "open dev: %s, path: %s Done", \
				entry->origin_vdev->name, workprivate->u.p_open.path_name);

			if (IS_ERR(entry->origin_vdev_file_instance)) {
				mutex_unlock(&entry->open_lock);
				CAM_ERR(CAM_HUB, "open failed %s", workprivate->u.p_open.path_name);
				kfree(workprivate);
				entry->origin_vdev->fops = &entry->new_file_ops;
				return -1;
			}

			//reset file ops to hub
			entry->origin_vdev->fops = &entry->new_file_ops;
			//open video device
			kfree(workprivate);
			workprivate = NULL;
		}


		CAM_DBG(CAM_HUB, "after open f_count : %lld devName: %s", atomic_long_read(&entry->origin_vdev_file_instance->f_count), entry->vdev->name);
		mutex_unlock(&entry->open_lock);

		//alloc private data
		private_data = kzalloc(sizeof(struct video_device_file_private), GFP_KERNEL);
		if (!private_data) {
			CAM_ERR(CAM_HUB, "alloc struct video_device_file_private failed");
			rc = -1;
			goto error1;
		}

		//ref++
		atomic_long_add(1, &entry->origin_vdev_file_instance->f_count);

		private_data->pvdev = entry;
		private_data->tgid = task_tgid_nr(current);

		//init list
		INIT_LIST_HEAD(&private_data->fence_data_list);
		INIT_LIST_HEAD_RCU(&private_data->session_data_list);
		INIT_LIST_HEAD(&private_data->buffer_alloc_list);
		INIT_LIST_HEAD(&private_data->link_data_list);
		spin_lock_init(&private_data->lock);
		spin_lock_init(&private_data->fence_data_lock);
		spin_lock_init(&private_data->session_data_list_lock);

		//open new device
		//init fh
		v4l2_fh_init(&private_data->fh, entry->vdev);
		f->private_data = &private_data->fh; //using to get struct video_device_file_private
		//add fh
		v4l2_fh_add(&private_data->fh);
		INIT_LIST_HEAD_RCU(&private_data->list);
		list_add_rcu(&private_data->list, &entry->video_device_file_private_list);
	}

	return rc;

error1:
	if (0 == atomic_long_sub_return(1, &entry->origin_vdev_file_instance->f_count)) {
		//act close
		mutex_lock(&entry->open_lock);

		//reset file ops to origin
		entry->origin_vdev->fops = entry->origin_file_ops;
		filp_close(entry->origin_vdev_file_instance, NULL);
		//reset file ops to hub
		entry->origin_vdev->fops = &hub_video_device_fops;
		//free private data
		entry->origin_vdev_file_instance = NULL;
		kfree(private_data);

		mutex_unlock(&entry->open_lock);
	}
out:
	return rc;
}

//used by memento to enqueue stop or release work
static void sub_device_work_queue_qwork(struct work_struct *work)
{
	spin_lock(&g_hub_device_private.lock);
	//queue work to workqueue
	queue_work(g_hub_device_private.work_queue, work);
	spin_unlock(&g_hub_device_private.lock);
}


//video device close
static int video_device_close(struct file *f)
{
	struct video_device *vdev = video_devdata(f);
	struct work_struct_private *workprivate = NULL;
	struct video_subdevice_private *entry = NULL;
	struct fence_data *entry_f = NULL, *entry_f_tmp = NULL;
	struct session_data *entry_s = NULL, *entry_s_tmp = NULL;
	struct buffer_data *entry_b = NULL, *entry_b_tmp = NULL;
	struct link_data *entry_l = NULL, *entry_l_tmp = NULL;
	bool is_origin_vdev = false;
	struct video_device_file_private *private_data;
	unsigned long flags;
	struct list_head fence_list;

	is_origin_vdev = _is_origin_video_device(vdev, &entry);
	if (entry->enable_multiclient_feature == false) {
		if (entry == NULL) {
			CAM_ERR(CAM_HUB, "can not find vdev: %p in hub private video_device_list", vdev);
			return -1;
		}
		return entry->origin_file_ops->release(f);

	} else {
		int rc;
		if (f->private_data == NULL) {
			CAM_ERR(CAM_HUB, "video_device_close can not get video_device_file_private");
			return -1;
		}
		private_data = container_of(f->private_data, struct video_device_file_private, fh);
		if (private_data == NULL) {
			CAM_ERR(CAM_HUB, "can not get struct video_device_file_private");
			return -1;
		}
		//releaes resource
		//unlink
		spin_lock(&private_data->lock);
		CAM_INFO(CAM_HUB, "In close Start unlink, dev: %s", vdev->name);

		list_for_each_entry_safe(entry_l, entry_l_tmp, &private_data->link_data_list, list) {
			struct cam_req_mgr_unlink_info unlink_info;
			list_del(&entry_l->list);
			spin_unlock(&private_data->lock);

			unlink_info.session_hdl = entry_l->ver_info.u.link_info_v2.session_hdl;
			unlink_info.link_hdl = entry_l->ver_info.u.link_info_v2.link_hdl;

			CAM_INFO(CAM_HUB, "unlink: session_hdl: 0x%x, link_hdl: 0x%x", unlink_info.session_hdl, unlink_info.link_hdl);

			rc = cam_req_mgr_unlink(&unlink_info);
			if (rc != 0) {
				CAM_ERR(CAM_HUB, "can not unlink session: 0x%x, link: 0x%x", unlink_info.session_hdl, unlink_info.link_hdl);
			}

			kfree(entry_l);
			spin_lock(&private_data->lock);
		}

		CAM_INFO(CAM_HUB, "In close Start destroy session, dev: %s", vdev->name);
		//destroy session
		list_for_each_entry_safe(entry_s, entry_s_tmp, &private_data->session_data_list, list) {
			list_del_rcu(&entry_s->list);
			spin_unlock(&private_data->lock);

			CAM_INFO(CAM_HUB, "destroy session session_hdl: 0x%x", entry_s->session_info.session_hdl);

			rc = cam_req_mgr_destroy_session(&entry_s->session_info, false);
			if (rc != 0) {
				CAM_ERR(CAM_HUB, "can not destroy session: 0x%x", entry_s->session_info.session_hdl);
			}
			kfree_rcu(entry_s, rcu_head);
			spin_lock(&private_data->lock);
		}
		if (vdev->entity.function == CAM_SYNC_DEVICE_TYPE) {
			CAM_INFO(CAM_HUB, "In close Start release fence, dev: %s", vdev->name);
			mutex_lock(&entry->device_ioctl_mutex);
			entry->device_ioctl_locked = true;
			//release fences
			INIT_LIST_HEAD(&fence_list);
			spin_lock_irqsave(&private_data->fence_data_lock, flags);
			/* copy fence data list to local and release lock */
			list_splice_init(&private_data->fence_data_list, &fence_list);
			spin_unlock_irqrestore(&private_data->fence_data_lock, flags);

			list_for_each_entry_safe(entry_f, entry_f_tmp, &fence_list, list) {
				list_del(&entry_f->list);
				spin_unlock(&private_data->lock);

				CAM_INFO(CAM_HUB ,"destroy fence, fence_hdl: 0x%x, name: %s", entry_f->sync_info.sync_obj, entry_f->sync_info.name);

				rc = cam_sync_destroy(entry_f->sync_info.sync_obj);
				if (rc != 0) {
					CAM_ERR(CAM_HUB, "can not destroy sync: 0x%x", entry_f->sync_info.sync_obj);
				}
				kfree(entry_f);
				spin_lock(&private_data->lock);
			}
			unlock_ioctl(entry);
		}
		CAM_INFO(CAM_HUB, "In close Start release buffer, dev: %s", vdev->name);
		//release buffer
		list_for_each_entry_safe(entry_b, entry_b_tmp, &private_data->buffer_alloc_list, list) {
			list_del(&entry_b->list);
			spin_unlock(&private_data->lock);
			{
				struct cam_mem_mgr_release_cmd cmd;
				cmd.buf_handle = entry_b->buffer_info.out.buf_handle;

				CAM_INFO(CAM_HUB, "release buffer in closed, buf_hande: 0x%x(%d), lens: %d", cmd.buf_handle, cmd.buf_handle, entry_b->buffer_info.len);
				rc = cam_mem_mgr_release(&cmd);
				if (rc != 0) {
					CAM_ERR(CAM_HUB, "can not release buf, buf_handle: 0x%x", cmd.buf_handle);
				}
			}
			kfree(entry_b);
			spin_lock(&private_data->lock);
		}

		//close new video device
		list_del_rcu(&private_data->list);
		spin_unlock(&private_data->lock);
		synchronize_rcu();

		v4l2_fh_del(&private_data->fh);
		v4l2_fh_exit(&private_data->fh);
		//ref--
		CAM_DBG(CAM_HUB, "before realse f_count : %lld dev name: %s", atomic_long_read(&private_data->pvdev->origin_vdev_file_instance->f_count), private_data->pvdev->vdev->name);
		if (1 == atomic_long_sub_return(1, &private_data->pvdev->origin_vdev_file_instance->f_count)) {
			//act close
			CAM_INFO(CAM_HUB, "open count 1, need act release, relase: %s", private_data->pvdev->vdev->name);
			spin_lock(&private_data->pvdev->lock);

			workprivate = kzalloc(sizeof(struct work_struct_private), GFP_KERNEL);
			if (workprivate == NULL) {
				CAM_ERR(CAM_HUB, "can not alloc mem for struct work_struct_private");
				spin_unlock(&private_data->pvdev->lock);
				return -1;
			}

			workprivate->type = VIDEO_CLOSE;
			workprivate->u.p_close.f = private_data->pvdev->origin_vdev_file_instance;
			init_completion(&workprivate->u.p_close.wait);
			//init work
			INIT_WORK(&workprivate->work, _video_device_workfn);

			//reset file ops to origin
			private_data->pvdev->origin_vdev->fops = private_data->pvdev->origin_file_ops;

			queue_work(g_hub_device_private.work_queue, &workprivate->work);
			//wait work complete
			spin_unlock(&private_data->pvdev->lock);
			if (wait_for_completion_timeout(&workprivate->u.p_close.wait, msecs_to_jiffies(500)) == 0)  {
				CAM_ERR(CAM_HUB, "wait close timeout, dev: %s", private_data->pvdev->vdev->name);
				private_data->pvdev->origin_vdev->fops = &entry->new_file_ops;
				return -1;
			}
			spin_lock(&private_data->pvdev->lock);
			//reset file ops to hub
			private_data->pvdev->origin_vdev->fops = &entry->new_file_ops;

			//free private data
			private_data->pvdev->origin_vdev_file_instance = NULL;
			spin_unlock(&private_data->pvdev->lock);

		}
		//if req-mgr node, call sub device node to enqueu there owner relase/stop work
		if (vdev->entity.function == CAM_VNODE_DEVICE_TYPE) {
			memento_handle_video_device_close(sub_device_work_queue_qwork,private_data->tgid);
			if (vdev->entity.function == CAM_VNODE_DEVICE_TYPE) {
				for (rc = 0; rc < MAX_OPEN_CRM_PROCESS; rc++) {
					if (atomic_read(&g_process_id[rc]) == private_data->tgid) {
						atomic_set(&g_process_id[rc], -1);
					}
				}
			}
		}
		kfree(private_data);

	}
	return 0;
}

int get_fd_start_idx(void)
{
	int rc = 0;
	for (rc = 0; rc < MAX_OPEN_CRM_PROCESS; rc++) {
		if (atomic_read(&g_process_id[rc]) == task_tgid_nr(current)) {
			return rc * MAX_FDS;
		}
	}
	return -1;
}

//static __poll_t video_device_poll(struct file *file, poll_table *poll)
//{
//	struct video_device_file_private *private_data = container_of(f->private_data, struct video_device_file_private, fh);
//	
//
//}
//

static int add_evt_and_fetch(struct video_subdevice_private *vdev_private, uint32_t offset, const struct v4l2_event_subscription *sub)
{
	struct v4l2_event_subscribed_data *entry = NULL;
	bool is_found = false;
	struct v4l2_event_subscribed_data *local_evt = NULL;
	int ref_count = 0;

	assert_spin_locked(&vdev_private->lock);

	list_for_each_entry(entry, &vdev_private->v4l2_event_subscribed_list, list) {
		if (sub->type == entry->evt.type && sub->id == entry->evt.id) {
			is_found = true;
			break;
		}
	}

	if (!is_found && (offset > 0)) {
		//new entry
		local_evt = kzalloc(sizeof(struct v4l2_event_subscribed_data), GFP_KERNEL);
		if (local_evt == NULL) {
			CAM_ERR(CAM_HUB, "can not alloc mem for struct v4l2_event_subscribed_data");
			return -1;
		}

		local_evt->evt = *sub;
		INIT_LIST_HEAD(&local_evt->list);
		list_add(&local_evt->list, &vdev_private->v4l2_event_subscribed_list);
		ref_count = atomic_add_return(offset, &local_evt->ref_count);

		CAM_INFO(CAM_HUB, "add evt: %#x, type: %d to subscribed list, dev: %s, ref_count: %d", sub->id, sub->type, vdev_private->vdev->name, ref_count);

	} else {
		ref_count = atomic_add_return(offset, &entry->ref_count);
		if (ref_count == 0) {
			//free local evt;
			list_del(&entry->list);
		}
	}
	return ref_count;

}

static int video_device_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	struct v4l2_subscribed_event *sev = NULL;
	bool is_origin_vdev = false;
	struct video_device_file_private *private_data = NULL;
	struct v4l2_fh *instance_fh = NULL;
	struct video_subdevice_private *entry = NULL;
	int rc = 0;
	int ref_count = 0;

	is_origin_vdev = _is_origin_video_device(fh->vdev, &entry);
	if (entry == NULL) {
		CAM_ERR(CAM_HUB, "can not find vdev: %p in hub private video_device_list", fh->vdev);
		return -1;
	}
	if (entry->enable_multiclient_feature == false) {
		//direct origin ops
		return entry->origin_ioctl_ops->vidioc_subscribe_event(fh, sub);
	} else {
		//handle lock to avoid open not finish
		spin_lock(&entry->lock);
		instance_fh = (struct v4l2_fh *)entry->origin_vdev_file_instance->private_data;
		private_data = container_of(fh, struct video_device_file_private, fh);
		spin_unlock(&entry->lock);

		if (private_data == NULL) {
			CAM_ERR(CAM_HUB, "video_device_subscribe_event can not get video_device_file_private");
			return -1;
		}
		//original device subscribe
		rc = private_data->pvdev->origin_ioctl_ops->vidioc_subscribe_event(instance_fh, sub);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "origin ioctl ops vidioc_subscribe_event failed!");
			return -1;
		}

		sev = list_first_entry(&instance_fh->subscribed, struct v4l2_subscribed_event, list);
		if (sev == NULL) {
			CAM_ERR(CAM_HUB, "instance_fh->subscribed list null");
			return -1;
		}

		//new dev subscribe
		rc = v4l2_event_subscribe(fh, sub, sev->elems, sev->ops);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "v4l2_event_subscribe failed!");
			return -1;
		}
		spin_lock(&entry->lock);
		//unscribed origin all events scribe
		v4l2_event_unsubscribe_all(instance_fh); //we need using hub event routing
		//add evt to local evt list
		ref_count = add_evt_and_fetch(entry, 1, sub);
		if (ref_count <= 0) {
			CAM_ERR(CAM_HUB, "add evt failed");
			rc = -1;
		}
		spin_unlock(&entry->lock);

		return rc;
	}
}

static int video_device_unsubscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
//	struct v4l2_subscribed_event *sev = NULL;
//	int rc = 0;
	struct video_device_file_private *private_data = NULL;
	bool is_origin_vdev = false;
	struct video_subdevice_private *entry = NULL;
	int ref_count = 0;
	int rc = 0;
	struct v4l2_fh *instance_fh = NULL;
	is_origin_vdev = _is_origin_video_device(fh->vdev, &entry);
	if (entry == NULL) {
		CAM_ERR(CAM_HUB, "can not find vdev: %p in hub private video_device_list", fh->vdev);
		return -1;
	}
	if (entry->enable_multiclient_feature == false) {
		//direct origin ops
		return entry->origin_ioctl_ops->vidioc_unsubscribe_event(fh, sub);
	} else {
		instance_fh = (struct v4l2_fh *)entry->origin_vdev_file_instance->private_data;
		private_data = container_of(fh, struct video_device_file_private, fh);
		if (private_data == NULL) {
			CAM_ERR(CAM_HUB, "video_device_unsubscribe_event can not get video_device_file_private");
			return -1;
		}
		spin_lock(&entry->lock);
		ref_count = add_evt_and_fetch(entry, -1, sub);
		if (ref_count < 0) {
			CAM_ERR(CAM_HUB, "add_evt_and_fetch offset -1");
			rc = -1;

		} else if (ref_count == 0) {
			//if ref count == 0, unscribe origin
			rc = entry->origin_ioctl_ops->vidioc_unsubscribe_event(instance_fh, sub);
			if (rc != 0) {
				CAM_ERR(CAM_HUB, "origin video device subscribe_event failed");
			}
		}
		spin_unlock(&entry->lock);
		return v4l2_event_unsubscribe(fh, sub);
	}
}

static int handle_video_device_fence_add(struct video_device_file_private *private_data, struct cam_sync_info *sync_info)
{
	struct fence_data *entry;
	unsigned long flags;

	spin_lock_irqsave(&private_data->fence_data_lock, flags);
	list_for_each_entry(entry, &private_data->fence_data_list, list) {
		if (sync_info->sync_obj == entry->sync_info.sync_obj) {
			CAM_ERR(CAM_HUB, "fence add failed  sync 0x%x(%s) alread in list", sync_info->sync_obj, sync_info->name);
			spin_unlock_irqrestore(&private_data->fence_data_lock, flags);
			panic("fence add failed  sync 0x%x(%s) alread in list", sync_info->sync_obj, sync_info->name);
			return -1;
		}
	}
	spin_unlock_irqrestore(&private_data->fence_data_lock, flags);

	//alloc sync info
	entry = kzalloc(sizeof(struct fence_data), GFP_KERNEL);
	if (entry == NULL) {
		CAM_ERR(CAM_HUB, "can not alloc struct fence_data");
		return -1;
	}
	sync_info->name[sizeof(sync_info->name) - 1] = '\0';
	entry->sync_info = *sync_info;

	spin_lock_irqsave(&private_data->fence_data_lock, flags);
	list_add(&entry->list, &private_data->fence_data_list);
	spin_unlock_irqrestore(&private_data->fence_data_lock, flags);

	CAM_DBG(CAM_HUB, "add sync: 0x%x (%s) into fence_data_list", sync_info->sync_obj, sync_info->name);
	return 0;
}

static int handle_video_device_fence_del(struct video_device_file_private *private_data, struct cam_sync_info *sync_info)
{
	struct fence_data *entry, *entry_tmp;
	unsigned long flags;

	spin_lock_irqsave(&private_data->fence_data_lock, flags);
	list_for_each_entry_safe(entry, entry_tmp, &private_data->fence_data_list, list) {
		if (sync_info->sync_obj == entry->sync_info.sync_obj) {
			//find
			list_del(&entry->list);
			CAM_DBG(CAM_HUB, "del snc obj: 0x%x(%s) from list", sync_info->sync_obj, entry->sync_info.name);
			kfree(entry);
			spin_unlock_irqrestore(&private_data->fence_data_lock, flags);
			return 0;
		}
	}
	spin_unlock_irqrestore(&private_data->fence_data_lock, flags);

	CAM_ERR(CAM_HUB, "failed to del sync obj: 0x%x(%s) from list", sync_info->sync_obj, sync_info->name);
	panic("failed to del sync obj: 0x%x(%s) from list", sync_info->sync_obj, sync_info->name);

	return -1;
}

static int handle_video_device_session_add(struct video_device_file_private *private_data, struct cam_req_mgr_session_info *session_info)
{
	struct session_data *entry;

	rcu_read_lock();
	list_for_each_entry(entry, &private_data->session_data_list, list) {
		if (session_info->session_hdl == entry->session_info.session_hdl) {
			CAM_ERR(CAM_HUB, "session add failed session 0x%x alread in list", session_info->session_hdl);
			rcu_read_unlock();
			return -1;
		}
	}
	rcu_read_unlock();

	//alloc sync info
	entry = kzalloc(sizeof(struct session_data), GFP_KERNEL);
	entry->session_info = *session_info;

	INIT_LIST_HEAD_RCU(&entry->list);
	spin_lock(&private_data->session_data_list_lock);
	list_add_rcu(&entry->list, &private_data->session_data_list);
	spin_unlock(&private_data->session_data_list_lock);
	synchronize_rcu();

	CAM_INFO(CAM_HUB, "add session: 0x%x in session_data_list", session_info->session_hdl);

	return 0;
}

static int handle_video_device_session_del(struct video_device_file_private *private_data, struct cam_req_mgr_session_info *session_info)
{
	struct session_data *entry;

	rcu_read_lock();
	list_for_each_entry_rcu(entry, &private_data->session_data_list, list) {
		if (session_info->session_hdl == entry->session_info.session_hdl) {
			//find
			spin_lock(&private_data->session_data_list_lock);
			list_del_rcu(&entry->list);
			kfree_rcu(entry, rcu_head);
			spin_unlock(&private_data->session_data_list_lock);

			rcu_read_unlock();
			CAM_INFO(CAM_HUB, "del session: 0x%x from list", session_info->session_hdl);
			synchronize_rcu();
			return 0;
		}
	}
	rcu_read_unlock();

	CAM_ERR(CAM_HUB, "session del from list failed can not find session: 0x%x", session_info->session_hdl);

	return -1;
}

static int handle_video_device_buffer_alloc(struct video_device_file_private *private_data, struct cam_mem_mgr_alloc_cmd *cmd)
{
	struct buffer_data *entry;

	spin_lock(&private_data->lock);
	list_for_each_entry(entry, &private_data->buffer_alloc_list, list) {
		if (cmd->out.buf_handle == entry->buffer_info.out.buf_handle) {
			CAM_ERR(CAM_HUB, "buf 0x%x alread in list", cmd->out.buf_handle);
			spin_unlock(&private_data->lock);
			return -1;
		}
	}
	spin_unlock(&private_data->lock);

	entry = kzalloc(sizeof(struct buffer_data), GFP_KERNEL);
	entry->buffer_info = *cmd;

	spin_lock(&private_data->lock);
	list_add(&entry->list, &private_data->buffer_alloc_list);
	spin_unlock(&private_data->lock);

	if (cmd->out.fd == 0 && cmd->len == 0) {
		CAM_DBG(CAM_HUB, "map buf success add in buffer_alloc_list, lens: %d, buf_hdl: 0x%x, fd: %d", cmd->len, cmd->out.buf_handle, cmd->out.fd);
	} else {
		CAM_INFO(CAM_HUB, "alloc buf success add in buffer_alloc_list, lens: %d, buf_hdl: 0x%x, fd: %d", cmd->len, cmd->out.buf_handle, cmd->out.fd);
	}

	return 0;
}

static int handle_video_device_buffer_release(struct video_device_file_private *private_data, struct cam_mem_mgr_release_cmd *cmd)
{
	struct buffer_data *entry, *entry_tmp;

	spin_lock(&private_data->lock);
	list_for_each_entry_safe(entry, entry_tmp, &private_data->buffer_alloc_list, list) {
		if (cmd->buf_handle == entry->buffer_info.out.buf_handle) {
			//find
			list_del(&entry->list);
			kfree(entry);
			spin_unlock(&private_data->lock);
			CAM_DBG(CAM_HUB, "del buf: 0x%x from list success!", cmd->buf_handle);
			return 0;
		}
	}
	spin_unlock(&private_data->lock);

	CAM_ERR(CAM_HUB, "buffer release failed can not find buf_hdl: 0x%x", cmd->buf_handle);

	return -1;
}

static int handle_video_device_link(struct video_device_file_private *private_data, struct cam_req_mgr_ver_info *cmd)
{
	struct link_data *entry;

	spin_lock(&private_data->lock);
	list_for_each_entry(entry, &private_data->link_data_list, list) {
		if (cmd->u.link_info_v2.link_hdl == entry->ver_info.u.link_info_v2.link_hdl) {
			CAM_ERR(CAM_HUB, "link_hdl 0x%x alread in list", cmd->u.link_info_v2.link_hdl);
			spin_unlock(&private_data->lock);
			return -1;
		}
	}
	spin_unlock(&private_data->lock);

	entry = kzalloc(sizeof(struct link_data), GFP_KERNEL);
	entry->ver_info = *cmd;

	spin_lock(&private_data->lock);
	INIT_LIST_HEAD(&entry->list);
	list_add(&entry->list, &private_data->link_data_list);
	spin_unlock(&private_data->lock);

	CAM_INFO(CAM_HUB, "add link: 0x%x in link_data_list success", cmd->u.link_info_v2.link_hdl);

	return 0;
}

static int handle_video_device_unlink(struct video_device_file_private *private_data, struct cam_req_mgr_unlink_info *cmd)
{
	struct link_data *entry, *entry_tmp;

	spin_lock(&private_data->lock);
	list_for_each_entry_safe(entry, entry_tmp, &private_data->link_data_list, list) {
		if (cmd->link_hdl == entry->ver_info.u.link_info_v2.link_hdl) {
			//find
			list_del(&entry->list);
			kfree(entry);
			spin_unlock(&private_data->lock);
			CAM_INFO(CAM_HUB, "del link: 0x%x from list success", cmd->link_hdl);
			return 0;
		}
	}
	spin_unlock(&private_data->lock);

	CAM_ERR(CAM_HUB, "unlink failed can not find link_hdl: 0x%x", cmd->link_hdl);

	return -1;
}

static int lock_ioctl_if_need(struct video_subdevice_private *private, unsigned int cmd, void *arg, struct video_device *vdev)
{

	if (vdev->entity.function == CAM_SYNC_DEVICE_TYPE) {
		struct cam_private_ioctl_arg k_ioctl;
		k_ioctl = *(struct cam_private_ioctl_arg *)arg;
		if (cmd != CAM_PRIVATE_IOCTL_CMD) {
			CAM_ERR(CAM_HUB, "cmd is not CAM_PRIVATE_IOCTL_CMD , failed");
			return -1;
		}
		if (k_ioctl.id == CAM_SYNC_CREATE || CAM_SYNC_DESTROY == k_ioctl.id) {
			mutex_lock(&private->device_ioctl_mutex);
			private->device_ioctl_locked = true;
			return 1;
		}
	}
	return 0;
}

static long video_device_ioctl_default(struct file *file, void *fh, bool valid_prio, unsigned int cmd, void *arg)
{
	struct cam_private_ioctl_arg k_ioctl;
	struct cam_sync_info tmp_sync_create;
	bool is_origin_vdev = false;
	struct video_subdevice_private *entry = NULL;
	struct video_device_file_private *private_data;
	struct video_device *vdev = video_devdata(file);
	int rc = 0;

	is_origin_vdev = _is_origin_video_device(vdev, &entry);
	if (entry == NULL) {
		CAM_ERR(CAM_HUB, "can not find vdev: %p(%s) in hub private video_device_list", vdev, vdev->name);
		return -1;
	}
	if (entry->enable_multiclient_feature == false) {
		//call original open direct
		return entry->origin_vdev->ioctl_ops->vidioc_default(file, fh, valid_prio, cmd, arg);
	} else {
		if (file->private_data == NULL) {
			CAM_ERR(CAM_HUB, "video_device_ioctl_default can not get video_device_file_private");
			return -1;
		}
		private_data = container_of(file->private_data, struct video_device_file_private, fh);
		if (private_data == NULL) {
			CAM_ERR(CAM_HUB, "can not get video_device_file_private");
		}
		//sync device can not thread safe
		lock_ioctl_if_need(entry, cmd, arg, vdev);

		rc = entry->origin_ioctl_ops->vidioc_default(entry->origin_vdev_file_instance, &private_data->fh, valid_prio, cmd, arg);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "ioctl failed cmd: %d(0x%x), dev: %s", cmd, cmd, vdev->name);
			unlock_ioctl(entry);
			return rc;
		}
		if (entry->enable_multiclient_feature == false) {
			unlock_ioctl(entry);
			return rc;
		}
		//multi client
		if (vdev->entity.function == CAM_SYNC_DEVICE_TYPE) {
			k_ioctl = *(struct cam_private_ioctl_arg *)arg;
			if (cmd != CAM_PRIVATE_IOCTL_CMD) {
				CAM_ERR(CAM_HUB, "cmd is not CAM_PRIVATE_IOCTL_CMD , failed");
				unlock_ioctl(entry);
				return -1;
			}
			switch (k_ioctl.id) {
				case CAM_SYNC_CREATE:
				{
					rc = copy_from_user(&tmp_sync_create, u64_to_user_ptr(k_ioctl.ioctl_ptr), k_ioctl.size);
					if (rc != 0) {
						CAM_ERR(CAM_HUB, "can not copy from user");
						unlock_ioctl(entry);
						return -1;
					}
					if(0 != handle_video_device_fence_add(private_data, &tmp_sync_create)) {
						CAM_ERR(CAM_HUB, "handle_video_device_fence_add failed");
						unlock_ioctl(entry);
						return -1;
					}
					unlock_ioctl(entry);
				}
				break;
				case CAM_SYNC_DESTROY:
					k_ioctl = *(struct cam_private_ioctl_arg *)arg;
					rc = copy_from_user(&tmp_sync_create, u64_to_user_ptr(k_ioctl.ioctl_ptr), k_ioctl.size);
					if (rc != 0) {
						CAM_ERR(CAM_HUB, "can not copy from user");
						unlock_ioctl(entry);
						return -1;
					}
					if (handle_video_device_fence_del(private_data, &tmp_sync_create) != 0) {
						CAM_ERR(CAM_HUB, "handle_video_device_fence_del failed!");
						unlock_ioctl(entry);
						return -1;
					}
					unlock_ioctl(entry);
					break;
			}
		} else if (vdev->entity.function == CAM_VNODE_DEVICE_TYPE) {
			struct cam_control *k_ioctl =  (struct cam_control *)arg;
			if (cmd != VIDIOC_CAM_CONTROL) {
				CAM_ERR(CAM_HUB, "cmd not VIDIOC_CAM_CONTROL failed");
				return -1;
			}
			switch (k_ioctl->op_code) {
				struct cam_req_mgr_session_info ses_info;
				case CAM_REQ_MGR_CREATE_SESSION:
				{
					if (k_ioctl->size != sizeof(ses_info)) {
						CAM_ERR(CAM_HUB, "k_ioctl->size != sizeof(ses_info)");
						return -1;
					}
					if (copy_from_user(&ses_info, u64_to_user_ptr(k_ioctl->handle), sizeof(struct cam_req_mgr_session_info))) {
						CAM_ERR(CAM_HUB, "can not copy struct cam_req_mgr_session_info from user space");
						return -1;
					}
					if (handle_video_device_session_add(private_data, &ses_info) != 0) {
						CAM_ERR(CAM_HUB, "can not add session");
						return -1;
					}
					break;
				}

				case CAM_REQ_MGR_DESTROY_SESSION:
				{
					if (k_ioctl->size != sizeof(ses_info)) {
						CAM_ERR(CAM_HUB, "k_ioctl->size != sizeof(ses_info)");
						return -1;
					}
					if (copy_from_user(&ses_info, u64_to_user_ptr(k_ioctl->handle), sizeof(struct cam_req_mgr_session_info))) {
						CAM_ERR(CAM_HUB, "can not copy struct cam_req_mgr_session_info from user space");
						return -1;
					}
					if (handle_video_device_session_del(private_data, &ses_info) != 0) {
						CAM_ERR(CAM_HUB, "can not del session");
						return -1;
					}
					break;
				}
				case CAM_REQ_MGR_ALLOC_BUF:
				{
					struct cam_mem_mgr_alloc_cmd cmd;
					if (k_ioctl->size != sizeof(cmd)) {
						CAM_ERR(CAM_HUB, "k_ioctl->size != sizeof(cam_mem_mgr_alloc_cmd)");
						return -1;
					}
					if (copy_from_user(&cmd,
							u64_to_user_ptr(k_ioctl->handle),
							sizeof(struct cam_mem_mgr_alloc_cmd))) {
						CAM_ERR(CAM_HUB, "can not copy from user");
						rc = -EFAULT;
						break;
					}
					if (handle_video_device_buffer_alloc(private_data, &cmd) != 0) {
						CAM_ERR(CAM_HUB, "can not handle buffer alloc");
						return -1;
					}
					break;
				}
				case CAM_REQ_MGR_MAP_BUF:
				{
					struct cam_mem_mgr_map_cmd cmd;
					struct cam_mem_mgr_alloc_cmd _cmd;
					memset(&_cmd, 0x00, sizeof(_cmd));
					if (k_ioctl->size != sizeof(cmd))
						return -EINVAL;

					if (copy_from_user(&cmd,
							u64_to_user_ptr(k_ioctl->handle),
							sizeof(struct cam_mem_mgr_map_cmd))) {
						CAM_ERR(CAM_HUB, "can not copy from user");
						rc = -EFAULT;
						break;
					}
					_cmd.out.buf_handle = cmd.out.buf_handle;
					if (handle_video_device_buffer_alloc(private_data, &_cmd) != 0) {
						CAM_ERR(CAM_HUB, "can not handle buffer map");
						return -1;
					}

					break;
				}
				case CAM_REQ_MGR_RELEASE_BUF:
				{
					struct cam_mem_mgr_release_cmd cmd;
					if (k_ioctl->size != sizeof(cmd)) {
						CAM_ERR(CAM_HUB, "k_ioctl->size != sizeof(cam_mem_mgr_release_cmd)");
						return -1;
					}
					if (copy_from_user(&cmd,
							u64_to_user_ptr(k_ioctl->handle),
							sizeof(struct cam_mem_mgr_release_cmd))) {
						CAM_ERR(CAM_HUB, "can not copy from user");
						rc = -EFAULT;
						break;
					}
					if (handle_video_device_buffer_release(private_data, &cmd) != 0) {
						CAM_ERR(CAM_HUB, "can not handle buffer release");
						return -1;
					}
					break;
				}
				case CAM_REQ_MGR_LINK_V2:
				{
					struct cam_req_mgr_ver_info ver_info;
					if (k_ioctl->size != sizeof(ver_info.u.link_info_v2)) {
						CAM_ERR(CAM_HUB, "size not equal sizeof(ver_info.u.link_info_v2)");
						return -EINVAL;
					}

					if (copy_from_user(&ver_info.u.link_info_v2,
							u64_to_user_ptr(k_ioctl->handle),
							sizeof(struct cam_req_mgr_link_info_v2))) {
						CAM_ERR(CAM_HUB, "can not copy from user");
						return -EFAULT;
					}
					if (handle_video_device_link(private_data, &ver_info) != 0) {
						CAM_ERR(CAM_HUB, "can not handle link");
						return -1;
					}
					break;
				}
				case CAM_REQ_MGR_UNLINK:
				{
					struct cam_req_mgr_unlink_info unlink_info;
					if (k_ioctl->size != sizeof(unlink_info))
						return -EINVAL;

					if (copy_from_user(&unlink_info,
							u64_to_user_ptr(k_ioctl->handle),
							sizeof(struct cam_req_mgr_unlink_info))) {
						return -EFAULT;
					}
					if (handle_video_device_unlink(private_data, &unlink_info) != 0) {
						CAM_ERR(CAM_HUB, "can not handle unlink");
						return -1;
					}
					break;
				}
			}

		}
	}

	return rc;
}



static long _sub_device_ioctl_after(struct file *file, unsigned int cmd, void *arg)
{
	//hook memento to handle ioctl after
	return memento_hook_subdevice_ioctl_after(vdev_to_v4l2_subdev(video_devdata(file)), to_v4l2_subdev_fh(file->private_data),cmd, arg);
}

static long _sub_device_ioctl_before(struct file *file, unsigned int cmd, void *arg)
{
	//hook memento to handle ioctl before
	return memento_hook_subdevice_ioctl_before(vdev_to_v4l2_subdev(video_devdata(file)), to_v4l2_subdev_fh(file->private_data),cmd, arg);
}

static long sub_device_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct video_device *vdev = video_devdata(file);
	struct v4l2_subdev *sd = vdev_to_v4l2_subdev(vdev);
	bool is_origin_vdev = false;
	struct video_subdevice_private *video_entry = NULL;
	struct v4l2_subdevice_private  *v4l2_sub_entry = NULL;
	int rc = 0;

	is_origin_vdev = _find_subdev_private_and_video_device_private(sd, &video_entry, &v4l2_sub_entry);
	if (video_entry == NULL || v4l2_sub_entry == NULL) {
		CAM_ERR(CAM_HUB, "can not find sub device: %p in _list", sd);
		return -1;
	}
	if (v4l2_sub_entry->enable_multiclient_feature == false) {
		//call original open direct
		//call before hook
		rc = video_usercopy(file, cmd, arg, _sub_device_ioctl_before);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "memento_hook_subdevice_ioctl_before failed! cmd: %#x, dev: %s", cmd, vdev->name);
			return rc;
		}
		rc = v4l2_subdev_fops.unlocked_ioctl(file, cmd, arg);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "ioctl failed! cmd: %#x, dev: %s", cmd, vdev->name);
			return rc;
		}
		//call after hook
		rc = video_usercopy(file, cmd, arg, _sub_device_ioctl_after);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "memento_hook_subdevice_ioctl_after failed! cmd: %#x, dev: %s", cmd, vdev->name);
			return rc;
		}
	} else {
		//call before hook
		rc = video_usercopy(v4l2_sub_entry->origin_sdev_file_instance, cmd, arg, _sub_device_ioctl_before);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "memento_hook_subdevice_ioctl_before failed! cmd: %#x, dev: %s", cmd, vdev->name);
			return rc;
		}
		rc = v4l2_subdev_fops.unlocked_ioctl(v4l2_sub_entry->origin_sdev_file_instance, cmd, arg);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "ioctl failed! cmd: %#x, dev: %s", cmd, vdev->name);
			return rc;
		}
		//call after hook
		rc = video_usercopy(v4l2_sub_entry->origin_sdev_file_instance, cmd, arg, _sub_device_ioctl_after);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "memento_hook_subdevice_ioctl_after failed! cmd: %#x, dev: %s", cmd, vdev->name);
			return rc;
		}
	}
	if (rc != 0) {
		CAM_ERR(CAM_HUB, "subdevice: %s, ioctl failed! cmd: %d", vdev->name, cmd);
	} else {
		//save
	}
	return rc;
}



static int sub_device_open(struct file *f)
{
	struct video_device *vdev = video_devdata(f);
	struct v4l2_subdev *sd = vdev_to_v4l2_subdev(vdev);
	bool is_origin_vdev = false;
	struct video_subdevice_private *video_entry = NULL;
	struct v4l2_subdevice_private  *v4l2_sub_entry = NULL;
	struct v4l2_subdevice_file_private *private_data = NULL;
	struct work_struct_private *workprivate = NULL;
	int rc = 0;
#if defined(CONFIG_MEDIA_CONTROLLER)
	struct media_entity *entity = NULL;
#endif


	is_origin_vdev = _find_subdev_private_and_video_device_private(sd, &video_entry, &v4l2_sub_entry);
	if (video_entry == NULL || v4l2_sub_entry == NULL) {
		CAM_ERR(CAM_HUB, "can not find sub device: %p in _list", sd);
		return -1;
	}

	rc = memento_hook_subdevice_open_before(sd, NULL);
	if (rc != 0) {
		CAM_ERR(CAM_HUB, "memento_hook_subdevice_open_before failed!");
		return rc;
	}

	if (v4l2_sub_entry->enable_multiclient_feature == false) {
		//call original open direct
		rc = v4l2_sub_entry->origin_file_ops->open(f); //subdev_open
	} else {
		if (v4l2_sub_entry->origin_sdev_file_instance == NULL) {
			//mean first open
			workprivate = kzalloc(sizeof(struct work_struct_private), GFP_KERNEL);
			if (workprivate == NULL) {
				CAM_ERR(CAM_HUB, "can not alloc mem for struct work_struct_private");
				return -1;
			}
			//triger work using kthread to open /dev/v4l-subdevX, and get struct file *
			workprivate->type = SUBDEVICE_OPEN;
			//construct /dev/v4l-subdevX
			snprintf(workprivate->u.p_open.path_name, sizeof(workprivate->u.p_open.path_name), "/dev/%s", \
				video_device_node_name(v4l2_sub_entry->origin_subdev->devnode));
			workprivate->u.p_open.f = &v4l2_sub_entry->origin_sdev_file_instance;
			init_completion(&workprivate->u.p_open.wait);
			//init work
			INIT_WORK(&workprivate->work, _video_device_workfn);

			CAM_INFO(CAM_HUB, "subdevice entry->origin_sdev_file_instance == NULL, need act open dev: %s, path: %s", \
				v4l2_sub_entry->origin_subdev->name, workprivate->u.p_open.path_name);

			//reset fops to origin
			v4l2_sub_entry->origin_subdev->devnode->fops = v4l2_sub_entry->origin_file_ops;
			//lock queue
			spin_lock(&g_hub_device_private.lock);
			//queue work to open device using origin fops
			queue_work(g_hub_device_private.work_queue, &workprivate->work);
			spin_unlock(&g_hub_device_private.lock);

			if (wait_for_completion_timeout(&workprivate->u.p_open.wait, msecs_to_jiffies(getTimeout(sd->entity.function))) == 0)  {
				CAM_ERR(CAM_HUB, "wait open timeout, dev: %s", workprivate->u.p_open.path_name);
				v4l2_sub_entry->origin_subdev->devnode->fops = &hub_v4l2_subdev_fops;
				return -1;
			}
			//completion
			if (IS_ERR(v4l2_sub_entry->origin_sdev_file_instance)) {
				CAM_ERR(CAM_HUB, "open failed %s, dev: %s", workprivate->u.p_open.path_name, v4l2_sub_entry->origin_subdev->devnode->name);
				kfree(workprivate);
				v4l2_sub_entry->origin_subdev->devnode->fops = &hub_v4l2_subdev_fops;
				return -1;
			}

			//reset file ops to hub
			v4l2_sub_entry->origin_subdev->devnode->fops = &hub_v4l2_subdev_fops;
			CAM_ERR(CAM_HUB, "open sub: %s Done", v4l2_sub_entry->origin_subdev->devnode->name);
		}

		//open done or not first open
		//alloc file private data
		private_data = kzalloc(sizeof(struct v4l2_subdevice_file_private), GFP_KERNEL);
		if (!private_data) {
			CAM_ERR(CAM_HUB, "alloc struct struct v4l2_subdevice_file_private failed");
			return -1;
		}
		private_data->pvdev = video_entry; //video device, not sub->devnode struct video_subdevice_private
		private_data->psdev = v4l2_sub_entry; //sub device
#if defined(CONFIG_VIDEO_V4L2_SUBDEV_API)
		if (sd->entity.num_pads) {
			private_data->subdev_fh.pad = v4l2_subdev_alloc_pad_config(sd);
			if (private_data->subdev_fh.pad == NULL) {
				CAM_ERR(CAM_HUB, "can alloc subdev pad config");
				kfree(private_data);
				return -1;
			}
		}
#endif
		//init fh and add to fh list , to new vdev fh list
		v4l2_fh_init(&private_data->subdev_fh.vfh, vdev);
		v4l2_fh_add(&private_data->subdev_fh.vfh);
#if defined(CONFIG_MEDIA_CONTROLLER)
		if (sd->v4l2_dev->mdev) {
			entity = media_entity_get(&sd->entity);
			if (!entity) {
				CAM_ERR(CAM_HUB, "entity busy");
				kfree(private_data);
				return -1;
			}
		}
#endif
		//we do not need internal ops open
		// sd->internal_ops->open(sd, subdev_fh); ?
		f->private_data = &private_data->subdev_fh.vfh;

		INIT_LIST_HEAD(&private_data->list);
		list_add(&private_data->list, &v4l2_sub_entry->sub_device_file_private_list);
		//add ref count
		atomic_long_add(1, &v4l2_sub_entry->origin_sdev_file_instance->f_count);
		CAM_INFO(CAM_HUB, "open sub f_count : %lld", atomic_long_read(&v4l2_sub_entry->origin_sdev_file_instance->f_count));

	}
	if (rc == 0) {
		if (v4l2_sub_entry->enable_multiclient_feature == false) {
			rc = memento_hook_subdevice_open_after(sd, to_v4l2_subdev_fh(f->private_data));
		} else {
			rc = memento_hook_subdevice_open_after(sd, to_v4l2_subdev_fh(v4l2_sub_entry->origin_sdev_file_instance->private_data));
		}
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "memento_hook_subdevice_open_after failed!!");
			return rc;
		}
	}
	return rc;


}


static int sub_device_close(struct file *f)
{
	struct video_device *vdev = video_devdata(f);
	struct v4l2_subdev *sd = vdev_to_v4l2_subdev(vdev);
	struct work_struct_private *workprivate = NULL;
	struct video_subdevice_private *video_entry = NULL;
	struct v4l2_subdevice_private  *v4l2_sub_entry = NULL;
	struct v4l2_subdevice_file_private *private_data;
	struct v4l2_subdev_fh *subdev_fh = NULL;
	bool is_origin_vdev = false;
	int rc = 0;

	is_origin_vdev = _find_subdev_private_and_video_device_private(sd, &video_entry, &v4l2_sub_entry);
	if (video_entry == NULL || v4l2_sub_entry == NULL) {
		CAM_ERR(CAM_HUB, "can not find sub device: %p in _list", sd);
		return -1;
	}

	//caojie.12g@camera team 20230516 fix cam-icp close failed
	if (v4l2_sub_entry->enable_multiclient_feature == false) {
		rc = memento_hook_subdevice_close_before(sd, to_v4l2_subdev_fh(f->private_data));
	} else {
		rc = memento_hook_subdevice_close_before(sd, to_v4l2_subdev_fh(v4l2_sub_entry->origin_sdev_file_instance->private_data));
	}
	if (rc != 0) {
		CAM_ERR(CAM_HUB, "memento_hook_subdevice_close_before failed!!");
		return rc;
	}

	if (v4l2_sub_entry->enable_multiclient_feature == false) {
		//call original open direct
		rc = v4l2_sub_entry->origin_file_ops->release(f); //subdev_open
	} else {
		if (f->private_data == NULL) {
			CAM_ERR(CAM_HUB, "can not get v4l2_subdevice_file_private");
			return -1;
		}
		subdev_fh = container_of(f->private_data, struct v4l2_subdev_fh, vfh);
		if (subdev_fh == NULL) {
			CAM_ERR(CAM_HUB, "can not get struct v4l2_subdev_fh");
			return -1;
		}
		private_data = container_of(subdev_fh, struct v4l2_subdevice_file_private, subdev_fh);
		if (private_data == NULL) {
			CAM_ERR(CAM_HUB, "can not get struct v4l2_subdevice_file_private");
			return -1;
		}
#if defined(CONFIG_MEDIA_CONTROLLER)
		//put entity
		if (sd->v4l2_dev->mdev) {
			media_entity_put(&sd->entity);
		}
#endif
		//close and del fh
		list_del(&private_data->list);
		v4l2_fh_del(&private_data->subdev_fh.vfh);
		v4l2_fh_exit(&private_data->subdev_fh.vfh);
#if defined(CONFIG_VIDEO_V4L2_SUBDEV_API)
		v4l2_subdev_free_pad_config(private_data->subdev_fh.pad);
#endif
		if (1 == atomic_long_sub_return(1, &v4l2_sub_entry->origin_sdev_file_instance->f_count)) {
			//act close
			CAM_INFO(CAM_HUB, "open count 1, need act relase: %s", private_data->psdev->subdev->name);
			workprivate = kzalloc(sizeof(struct work_struct_private), GFP_KERNEL);
			if (workprivate == NULL) {
				CAM_ERR(CAM_HUB, "can not alloc mem for struct work_struct_private");
				return -1;
			}
			workprivate->type = SUBDEVICE_CLOSE;
			workprivate->u.p_close.f = v4l2_sub_entry->origin_sdev_file_instance;
			init_completion(&workprivate->u.p_close.wait);
			//init work
			INIT_WORK(&workprivate->work, _video_device_workfn);

			//reset file ops to origin
			v4l2_sub_entry->origin_subdev->devnode->fops = v4l2_sub_entry->origin_file_ops;

			spin_lock(&g_hub_device_private.lock);
			//queue work to workqueue
			queue_work(g_hub_device_private.work_queue, &workprivate->work);
			spin_unlock(&g_hub_device_private.lock);

			//wait complete
			if (wait_for_completion_timeout(&workprivate->u.p_close.wait, msecs_to_jiffies(500)) == 0)  {
				//question:qHow to handle origin_sdev_file_instance?
				CAM_ERR(CAM_HUB, "wait open timeout, dev: %s", private_data->psdev->subdev->name);
				v4l2_sub_entry->origin_subdev->devnode->fops = &hub_v4l2_subdev_fops;
				return -1;
			}

			//reset file ops to hub
			v4l2_sub_entry->origin_subdev->devnode->fops = &hub_v4l2_subdev_fops;
			v4l2_sub_entry->origin_sdev_file_instance = NULL;

		} // firt init end

		//free private info
		kfree(private_data);
	}

	if (rc == 0) {
		rc = memento_hook_subdevice_close_after(sd, NULL);
		if (rc != 0) {
			CAM_ERR(CAM_HUB, "memento_hook_subdevice_close_after failed!!");
			return rc;
		}
	} else {
		CAM_ERR(CAM_HUB, "subdev: %s origin close failed!", sd->name);
	}
	return 0;

}


//subdevice ioctl
static long v4l2_subdevice_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct v4l2_subdevice_private  *v4l2_entry = NULL;
	v4l2_entry = v4l2_get_subdevdata(sd);
	if (v4l2_entry->origin_subdev && v4l2_entry->origin_subdev->ops && v4l2_entry->origin_subdev->ops->core) {
		if (v4l2_entry->origin_subdev->ops->core->ioctl) {
			return v4l2_subdev_call(v4l2_entry->origin_subdev, core, ioctl, cmd, arg);
		}
	}
	return -1;
}

#ifdef CONFIG_COMPAT
static long v4l2_subdevice_compat_ioctl(struct v4l2_subdev *sd, unsigned int cmd, unsigned long arg)
{
	return v4l2_subdevice_ioctl(sd, cmd, (void *)arg);
}
#endif


//subdevice ioctl and others
const struct v4l2_subdev_ops _v4l2_subdev_ops = {
	.core = &(struct v4l2_subdev_core_ops) {
		.ioctl = v4l2_subdevice_ioctl,
#ifdef CONFIG_COMPAT
		.compat_ioctl32 = v4l2_subdevice_compat_ioctl,
#endif
	},

};

static bool _is_v4l2dev_exist(struct video_subdevice_private *dev,  struct v4l2_subdev *v4l2_dev, /*out*/struct v4l2_subdevice_private **_entry)
{
	struct v4l2_subdevice_private *entry = NULL;
	rcu_read_lock();
	list_for_each_entry_rcu(entry, &dev->subdevice_list, list) {
		if (entry->origin_subdev == v4l2_dev) {
			if (_entry) {
				*_entry = entry;
			}
			rcu_read_unlock();
			return true;
		}
	}
	rcu_read_unlock();
	return false;
}

static bool _is_vdev_exist(struct video_device *vdev, struct video_subdevice_private **_entry)
{
	struct video_subdevice_private *entry = NULL;
	rcu_read_lock();
	list_for_each_entry_rcu(entry, &g_hub_device_private.video_device_list, list) {
		if (entry->origin_vdev == vdev) {
			if (_entry) {
				*_entry = entry;
			}
			rcu_read_unlock();
			return true;
		}
	}
	rcu_read_unlock();
	return false;
}

int cam_device_hub_handle_video_device_register(struct video_device *vdev, void **private_data)
{
	int rc = 0;
	char device_name[V4L2_DEVICE_NAME_SIZE] = {0};
	struct video_subdevice_private *_entry = NULL;
	struct video_subdevice_private *entry = NULL;

	if (_is_vdev_exist(vdev, &_entry)) {
		CAM_ERR(CAM_HUB, "vdev alread exist , failed, vdev: %p, name: %s _entry: %p!!", vdev, vdev->name, _entry);
		rc = -1;
		goto out;
	}
	//alloc new video device struct list
	entry = kzalloc(sizeof(struct video_subdevice_private), GFP_KERNEL);
	if (entry == NULL) {
		CAM_ERR(CAM_HUB, "no mem to alloc for struct video_subdevice_private entry");
		rc = -1;
		goto out;
	}

	entry->enable_multiclient_feature = _is_device_type_need_multi_client(vdev->entity.function);

	//init list
	INIT_LIST_HEAD_RCU(&entry->subdevice_list);
	INIT_LIST_HEAD(&entry->v4l2_event_subscribed_list);
	INIT_LIST_HEAD_RCU(&entry->video_device_file_private_list);

	entry->origin_vdev = vdev;
	//lock init
	spin_lock_init(&entry->lock);
	mutex_init(&entry->open_lock);

	mutex_init(&entry->device_ioctl_mutex);

	//alloc v4l2 device
	entry->v4l2_dev = kzalloc(sizeof(struct v4l2_device ), GFP_KERNEL);
	if (entry->v4l2_dev == NULL) {
		CAM_ERR(CAM_HUB, "no mem to alloc for struct v4l2_device");
		rc = -1;
		goto error1;
	}

	//using private media deivce as mdev
	entry->v4l2_dev->mdev = &g_hub_device_private.mdev;
	atomic_set(&entry->shark_instance, 0);

	//set name
	snprintf(device_name, sizeof(device_name), HUB_PREFIX"_%s", vdev->name);
	v4l2_device_set_name(entry->v4l2_dev, device_name, &entry->shark_instance);

	//register v4l2 device
	rc = v4l2_device_register(entry->v4l2_dev->mdev->dev, entry->v4l2_dev);
	if (rc != 0) {
		CAM_ERR(CAM_HUB, "v4l2_device_register failed for device: %s", device_name);
		goto error2;
	}

	//alloc video device
	entry->vdev = video_device_alloc();
	if (entry->vdev == NULL) {
		CAM_ERR(CAM_HUB, "can not alloc video device shadow: %s", device_name);
		rc = -1;
		goto error3;
	}
	entry->vdev->release = video_device_release;
	//setup new file ops copied from global fops
	entry->new_file_ops = hub_video_device_fops;
	//changing poll method
	entry->new_file_ops.poll = vdev->fops->poll;
	entry->vdev->fops = &entry->new_file_ops;
	entry->vdev->ioctl_ops = &hub_video_device_ioctl;
	entry->vdev->v4l2_dev = entry->v4l2_dev;
	strlcpy(entry->vdev->name, device_name, sizeof(entry->vdev->name));

	//hook origin video device file ops and ioctl ops ?
	//TODO: we need ?
	//we need to hook video device open / close / ioctl action
	if (entry->enable_multiclient_feature == true) {
		CAM_INFO(CAM_HUB, "device: %s, function: 0x%x is support multiclient", vdev->name, vdev->entity.function);
		//if not enable multiclient, we do not need to change default ops
		entry->origin_file_ops = (struct v4l2_file_operations *)vdev->fops;
		entry->origin_ioctl_ops = (struct v4l2_ioctl_ops *)vdev->ioctl_ops;
		//override fops and ioctl ops
		vdev->fops = entry->vdev->fops;
		vdev->ioctl_ops = entry->vdev->ioctl_ops;
	} else {
		CAM_INFO(CAM_HUB, "device: %s, function: 0x%x NOT! support multiclient", vdev->name, vdev->entity.function);
	}


	//set priavte data, open can find this entry
	video_set_drvdata(entry->vdev, entry);

	//register video device
	rc = video_register_device(entry->vdev, VFL_TYPE_GRABBER, -1);
	if (rc != 0) {
		CAM_ERR(CAM_HUB, "can not register video device : %s", device_name);
		goto error4;
	}
	rc = media_entity_pads_init(&entry->vdev->entity, 0, NULL);
	if (rc != 0) {
		CAM_ERR(CAM_HUB, "media_entity_pads_init failed for device: %s", device_name);
		goto error5;
	}


	//using origin function
	entry->vdev->entity.function = vdev->entity.function;

	//set private data
	*private_data = entry;

	//using new dev name (/dev/videoX)


	if (entry->enable_multiclient_feature == true) {
		//using new subdevice path
		entry->vdev->entity.name = video_device_node_name(entry->vdev);
	} else {
		//using origin sub device path
		entry->vdev->entity.name = video_device_node_name(entry->origin_vdev);
	}
	CAM_INFO(CAM_HUB, "register video device success: %s, video_name: %s", device_name, entry->vdev->entity.name);

	INIT_LIST_HEAD_RCU(&entry->list);
	list_add_rcu(&entry->list, &g_hub_device_private.video_device_list);

out:
	return rc;
error5:
	video_unregister_device(entry->vdev);
error4:
	video_device_release(entry->vdev);
error3:
	v4l2_device_unregister(entry->v4l2_dev);
error2:
	kfree(entry->v4l2_dev);
error1:
	kfree(entry);
	return rc;
}


int cam_device_hub_handle_video_device_unregister(struct video_device *vdev)
{
	struct video_subdevice_private *entry;
	if (_is_vdev_exist(vdev, &entry)) {

		//del list
		spin_lock(&g_hub_device_private.lock);
		list_del(&entry->list);
		spin_unlock(&g_hub_device_private.lock);

		video_unregister_device(entry->vdev);
		v4l2_device_unregister(entry->v4l2_dev);

		kfree(entry->v4l2_dev);
		kfree(entry);
	}
	return 0;
}


int cam_device_hub_handle_vl42_subdevice_register(struct video_device *vdev, struct v4l2_subdev *v4l2_dev)
{
	//find exist video device
	struct video_subdevice_private *vdev_entry = NULL;
	struct v4l2_subdevice_private  *v4l2_entry = NULL;
	int rc = 0;
	int origin_flags = v4l2_dev->flags;
	if (!_is_vdev_exist(vdev, &vdev_entry)) {
		CAM_ERR(CAM_HUB, "video device: %p not exist in video device list", vdev);
		rc = -1;
		goto out;
	}

	if (_is_v4l2dev_exist(vdev_entry, v4l2_dev, &v4l2_entry)) {
		CAM_ERR(CAM_HUB, "v4l2 device already exists: %p", v4l2_dev);
		rc = -1;
		goto out;
	}
	//alloc vl42 entry
	v4l2_entry = kzalloc(sizeof(struct v4l2_subdevice_private), GFP_KERNEL);
	if (!v4l2_entry) {
		CAM_ERR(CAM_HUB, "no mem to alloc for v4l2_subdevice_private");
		rc = -1;
		goto out;
	}

	v4l2_entry->origin_subdev = v4l2_dev;
	v4l2_entry->enable_multiclient_feature = _is_device_type_need_multi_client(v4l2_dev->entity.function);

	//alloc new v4l2 device
	v4l2_entry->subdev = kzalloc(sizeof(struct v4l2_subdev), GFP_KERNEL);
	if (!v4l2_entry->subdev) {
		CAM_ERR(CAM_HUB, "no mem to alloc v4l2_subdev");
		rc = -1;
		goto error1;
	}
	v4l2_subdev_init(v4l2_entry->subdev, &_v4l2_subdev_ops);
	//v4l2_entry->subdev->internal_ops = &_v4l2_subdev_internal_ops;
	v4l2_entry->subdev->internal_ops = NULL; //we done need internal ops

	//set dev private data
	v4l2_set_subdevdata(v4l2_entry->subdev, v4l2_entry);


	v4l2_entry->subdev->flags = v4l2_dev->flags;
	strlcpy(v4l2_entry->subdev->name, v4l2_dev->name, sizeof(v4l2_entry->subdev->name));

	INIT_LIST_HEAD(&v4l2_entry->sub_device_file_private_list);

	if (v4l2_entry->enable_multiclient_feature == false) {
		//clean flags
		v4l2_entry->subdev->flags &= ~V4L2_SUBDEV_FL_HAS_DEVNODE;
	}

	rc = media_entity_pads_init(&v4l2_entry->subdev->entity, 0, NULL);
	if (rc < 0) {
		CAM_ERR(CAM_HUB, "media_entity_pads_init failed!");
		goto error2;
	}

	v4l2_entry->subdev->entity.function = v4l2_dev->entity.function;
	rc = v4l2_device_register_subdev(vdev_entry->v4l2_dev, v4l2_entry->subdev);
	if (rc < 0) {
		CAM_ERR(CAM_HUB, "v4l2_device_register_subdev failed, %s", v4l2_dev->name);
		goto error3;
	}

	//create subdevice nodes
	rc = v4l2_device_register_subdev_nodes(vdev_entry->v4l2_dev);
	if (rc < 0) {
		CAM_ERR(CAM_HUB, "v4l2_device_register_subdev_nodes failed");
		goto error4;
	}

	//
	//pads name init
	if ((origin_flags & V4L2_SUBDEV_FL_HAS_DEVNODE)) {

		if (v4l2_entry->enable_multiclient_feature == true) {
			v4l2_entry->subdev->entity.name = video_device_node_name(v4l2_entry->subdev->devnode);
		} else {
			//using origin subdevice path
			v4l2_entry->subdev->entity.name = video_device_node_name(v4l2_dev->devnode);
		}

		CAM_INFO(CAM_HUB, "subdev: %s, support multiclient: %d, devname: %s", v4l2_entry->subdev->name, v4l2_entry->enable_multiclient_feature, \
			v4l2_entry->subdev->entity.name);

		//hook ioctl
		v4l2_entry->origin_file_ops = (struct v4l2_file_operations *)v4l2_dev->devnode->fops;//save origin v4l2-subdevice fops
		v4l2_dev->devnode->fops = &hub_v4l2_subdev_fops; //hook origin v4l2 subdevice fops
	} else {
		CAM_INFO(CAM_HUB, "subdev: %s not has node flag", v4l2_entry->subdev->name);
	}

	//add to list
	INIT_LIST_HEAD_RCU(&v4l2_entry->list);
	list_add_rcu(&v4l2_entry->list, &vdev_entry->subdevice_list);

out:
	return rc;
error4:
	v4l2_device_unregister_subdev(v4l2_entry->subdev);
error3:
	media_entity_cleanup(&v4l2_entry->subdev->entity);
error2:
	kfree(v4l2_entry->subdev);
error1:
	kfree(v4l2_entry);
	return rc;
}


int cam_device_hub_handle_vl42_subdevice_unregister(struct video_device *vdev, struct v4l2_subdev *v4l2_dev)
{
	struct video_subdevice_private *vdev_entry = NULL;
	struct v4l2_subdevice_private  *v4l2_entry = NULL;
	int rc = 0;
	if (!_is_vdev_exist(vdev, &vdev_entry)) {
		CAM_ERR(CAM_HUB, "video device: %p not exist in video device list", vdev);
		rc = -1;
		goto out;
	}

	if (!_is_v4l2dev_exist(vdev_entry, v4l2_dev, &v4l2_entry)) {
		CAM_ERR(CAM_HUB, "v4l2 device not exists: %p", v4l2_dev);
		rc = -1;
		goto out;
	}

out:
	return rc;
}

int cam_device_hub_handle_v4l2_subdevice_ops_changed(struct v4l2_subdev *sd, struct v4l2_file_operations *ops)
{
	//find v4l2 sub device private
	bool is_origin_vdev = false;
	struct video_subdevice_private *video_entry = NULL;
	struct v4l2_subdevice_private  *v4l2_sub_entry = NULL;

	is_origin_vdev = _find_subdev_private_and_video_device_private(sd, &video_entry, &v4l2_sub_entry);
	if (video_entry == NULL || v4l2_sub_entry == NULL) {
		CAM_ERR(CAM_HUB, "can not find sub device : %p in list", sd);
		return -1;
	}
	if (v4l2_sub_entry->enable_multiclient_feature == true) {
		v4l2_sub_entry->origin_file_ops = ops;
	}
	return 0;

}

//maybe from irq
int cam_device_hub_send_sync_device_event(struct video_subdevice_private *private_data, const struct v4l2_event *evt)
{
	struct video_device_file_private *entry = NULL;
	struct fence_data *fence_entry = NULL;
	struct cam_sync_ev_header *ev_header = NULL;
	bool found = false;
	unsigned long flags;

	ev_header = CAM_SYNC_GET_HEADER_PTR((*evt));

	rcu_read_lock();
	//find fh
	list_for_each_entry_rcu(entry, &private_data->video_device_file_private_list, list) {
		spin_lock_irqsave(&entry->fence_data_lock, flags);
		list_for_each_entry(fence_entry, &entry->fence_data_list, list) {
			if (ev_header->sync_obj == fence_entry->sync_info.sync_obj) {
				found = true;
				spin_unlock_irqrestore(&entry->fence_data_lock, flags);
				goto out;
			}
		}
		spin_unlock_irqrestore(&entry->fence_data_lock, flags);
	}
out:
	rcu_read_unlock();
	if (!found) {
		CAM_ERR(CAM_HUB, "can not find syncobj: %d, in list", ev_header->sync_obj);
		return -1;
	}

	v4l2_event_queue_fh(&entry->fh, evt);
	return 0;
}


//maybe from irq
int cam_device_hub_send_vnode_device_event(struct video_subdevice_private *private_data, const struct v4l2_event *evt)
{
	struct video_device_file_private *entry = NULL;
	struct session_data *session_entry = NULL;
	struct cam_req_mgr_message *ev_header;
	bool found = false;

	ev_header = CAM_REQ_MGR_GET_PAYLOAD_PTR((*evt), struct cam_req_mgr_message);

	rcu_read_lock();
	//find fh
	list_for_each_entry_rcu(entry, &private_data->video_device_file_private_list, list) {
		list_for_each_entry_rcu(session_entry, &entry->session_data_list, list) {
			if (ev_header->session_hdl == session_entry->session_info.session_hdl) {
				found = true;
				goto out;
			}
		}
	}
out:
	rcu_read_unlock();
	if (!found) {
		CAM_ERR(CAM_HUB, "can not find session_hdl: %d, in list", ev_header->session_hdl);
		return -1;
	}

	v4l2_event_queue_fh(&entry->fh, evt);
	return 0;

}

//maybe from interrupted
int cam_device_hub_handle_event(struct video_device *vdev, const struct v4l2_event *evt)
{
	struct video_subdevice_private *entry = NULL;
	bool found = false;

	rcu_read_lock();
	list_for_each_entry_rcu(entry, &g_hub_device_private.video_device_list, list) {
		if (entry->origin_vdev == vdev) {
			found = true;
			break;
		}
	}
	rcu_read_unlock();

	if (found) {
		//find in video device
		if (entry->enable_multiclient_feature == false) {
			CAM_ERR(CAM_HUB, "dev: %s not support multiclient, and not handled evt", vdev->name);
			return 0;
		}
		found = false;
		if (vdev->entity.function == CAM_SYNC_DEVICE_TYPE) {
			//sync device
			return cam_device_hub_send_sync_device_event(entry, evt);
		} else if (vdev->entity.function == CAM_VNODE_DEVICE_TYPE) {
			//vnd device
			return cam_device_hub_send_vnode_device_event(entry, evt);
		}
	} else {
		//check if subdevice
		//TBD
	}
	return 0;
}

//video device ops open close
static struct v4l2_file_operations hub_video_device_fops = {
	.owner = THIS_MODULE,
	.poll = v4l2_ctrl_poll,
	.open = video_device_open,
	.release = video_device_close,
	.unlocked_ioctl   = video_ioctl2,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = video_ioctl2,
#endif
};

//video device ioctl
static struct v4l2_ioctl_ops hub_video_device_ioctl = {
	.vidioc_subscribe_event = video_device_subscribe_event,
	.vidioc_unsubscribe_event = video_device_unsubscribe_event,
	.vidioc_default = video_device_ioctl_default,
};

static struct v4l2_file_operations hub_v4l2_subdev_fops = {
	.owner = THIS_MODULE,
	.poll = NULL,
	.open = sub_device_open,
	.release = sub_device_close,
	.unlocked_ioctl   = sub_device_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = sub_device_ioctl,
#endif

};

static int __init cam_device_hub_init(void)
{
	int rc = 0;
	//assign hub_v4l2_subdev_fops poll
	hub_v4l2_subdev_fops.poll = v4l2_subdev_fops.poll;
	//init lock
	//
	spin_lock_init(&g_hub_device_private.lock);
	//init list header
	//
	INIT_LIST_HEAD_RCU(&g_hub_device_private.video_device_list);
	//init media device
	//
	media_device_init(&g_hub_device_private.mdev);
	strlcpy(g_hub_device_private.mdev.model, "pico_device_hub", sizeof(g_hub_device_private.mdev.model));
	strlcpy(g_hub_device_private.mdev.driver_name, "pico_device_hub", sizeof(g_hub_device_private.mdev.driver_name));

	rc = media_device_register(&g_hub_device_private.mdev);
	if (rc != 0) {
		CAM_ERR(CAM_HUB, "media_device_register failed for pico_device_hub");
		return -1;
	}

	for (rc = 0; rc < MAX_OPEN_CRM_PROCESS; rc++) {
		atomic_set(&g_process_id[rc], -1);
	}

	//create workqueue , single thread, current same in open and close
	g_hub_device_private.work_queue = create_singlethread_workqueue("cam-devicehub-wq");

	return 0;
}

static void __exit cam_device_hub_exit(void)
{
	//deinitworkqueue
	if (g_hub_device_private.work_queue != NULL) {
		destroy_workqueue(g_hub_device_private.work_queue);
		g_hub_device_private.work_queue = NULL;
	}
	//unregister media devices
	media_device_unregister(&g_hub_device_private.mdev);
}


module_init(cam_device_hub_init);
module_exit(cam_device_hub_exit);
MODULE_LICENSE("GPL");
