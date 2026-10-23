// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/wait.h>
#include "cam_subdevice_memento.h"
#include "media/cam_sensor.h"
#include "media/cam_defs.h"
#include "media/cam_req_mgr.h"
#include "cam_node.h"
#include "cam_debug_util.h"

struct sub_device_fh_private {
	struct v4l2_subdev *sd;
	struct v4l2_subdev_fh *subdev_fh;
	pid_t tgid; //process id
	struct list_head acquire_params_list; // list of acquired devices, struct acquire_params
	struct list_head start_stop_params_list; //list of start stop params, struct start_stop_params

	spinlock_t acquire_params_list_lock;
	spinlock_t start_stop_params_list_lock;

	struct list_head delayed_workqueue_work_list; //work list for delayed release/stop, struct work_private
	spinlock_t delayed_workqueue_work_list_lock; //list lock

	atomic_t video_node_closed; //atomic flag of video crm device closed

	struct list_head list; //this struct in other list
	struct rcu_head rcu_head;
};

enum acquire_type {
	TYPE_SENSOR,////sensor/actuator/ois/eeprom/csiphy/flash
	TYPE_NODE,////node(lrme/isp/fd/jpeg/icp)
};

struct acquire_params {
	int device_function;
	uint32_t op_code; //cmd
	enum acquire_type type;
	union {
		struct cam_sensor_acquire_dev sensor_acquire_info; //sensor/actuator/ois/eeprom/csiphy/flash acquire info
		struct cam_acquire_dev_cmd    node_acquire_info; //node(lrme/isp/fd/jpeg/icp) acquire info
	}u;
	struct list_head list; //this struct in other list;
	struct rcu_head rcu_head;
};

struct start_stop_params {
	int device_function;
	uint32_t op_code;
	enum acquire_type type;
	union {
		struct cam_start_stop_dev_cmd start_stop_info; //all device using same struct
	}u;

	struct list_head list; //this struct in other list
	struct rcu_head rcu_head;
};


struct memento_subdev_ctrl {
	spinlock_t list_lock;
	struct list_head sub_device_fh_private_list; //fh private list, struct sub_device_fh_private;
};


enum work_type {
	WORK_RELEASE,
};

//workqueue relese private data
struct work_release_data {
	struct v4l2_subdev *sd;
	struct v4l2_subdev_fh *subdev_fh;
	bool pf_exiting;
	struct acquire_params acquire_params;
};

struct work_private {
	struct work_struct work; //work queue work
	enum work_type type;  //work type enum work_type, type release or close
	union {
		struct work_release_data release; //release data; struct work_release_data
	}u;
	struct list_head list;
};


static struct memento_subdev_ctrl g_subdev_ctrl;

static int _find_subdevice_fh_private_by_fh_and_sd(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh, /*out*/ struct sub_device_fh_private **out);
static void _print_sub_device_fh_private_list(void);

int memento_hook_subdevice_open_before(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh)
{
	//check if alread opened
	return 0;
}

int memento_hook_subdevice_open_after(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh)
{
	struct sub_device_fh_private *private = kzalloc(sizeof(struct sub_device_fh_private), GFP_KERNEL);
	if (private == NULL) {
		CAM_ERR(CAM_MEMENTO, "can not alloc mem for struct sub_device_fh_private, size: %d", sizeof(struct sub_device_fh_private));
		return -1;
	}

	private->sd = sd;
	private->subdev_fh = subdev_fh;
	private->tgid = task_tgid_nr(current);

	INIT_LIST_HEAD_RCU(&private->acquire_params_list);
	INIT_LIST_HEAD_RCU(&private->start_stop_params_list);
	INIT_LIST_HEAD(&private->delayed_workqueue_work_list);

	spin_lock_init(&private->delayed_workqueue_work_list_lock);
	spin_lock_init(&private->acquire_params_list_lock);
	spin_lock_init(&private->start_stop_params_list_lock);

	atomic_set(&private->video_node_closed, 0);
	spin_lock(&g_subdev_ctrl.list_lock);
	list_add_rcu(&private->list, &g_subdev_ctrl.sub_device_fh_private_list);
	spin_unlock(&g_subdev_ctrl.list_lock);
	synchronize_rcu();

	if (_find_subdevice_fh_private_by_fh_and_sd(sd, subdev_fh, &private) != 0) {
		CAM_ERR(CAM_MEMENTO, "memento_hook_subdevice_open_after can not find sd and fh in private ctrl, dev: %s(%p), function: 0x%x, fh: %p pid: %d", sd->name, sd, sd->entity.function, \
			subdev_fh, task_tgid_nr(current));
		_print_sub_device_fh_private_list();
		return -1;
	}

	CAM_INFO(CAM_MEMENTO, "dev: %s, function: 0x%x, pid: %d opened, sd: %p, fh: %p, entry: %p", sd->name, sd->entity.function, private->tgid, sd, subdev_fh, private);
	return 0;
}

extern long cam_actuator_subdev_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg);
extern int32_t rollback_cam_csiphy_core_cfg(void *phy_dev, void *arg);
extern long cam_flash_subdev_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg);
extern long cam_ois_subdev_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg);
extern long cam_sensor_subdev_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg);
extern long cam_eeprom_subdev_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg);
extern int __cam_node_handle_stop_dev(struct cam_node *node, struct cam_start_stop_dev_cmd *stop);
extern int __cam_node_handle_release_dev(struct cam_node *node, struct cam_release_dev_cmd *release);
extern long virtual_mono_subdev_ioctl(struct v4l2_subdev *sd,unsigned int cmd, void *arg);


static int memento_triger_start_stop_rollback(struct v4l2_subdev *sd, struct start_stop_params *entry)
{
	struct cam_control ctrl;
	int rc = 0;

	memset(&ctrl, 0x00, sizeof(ctrl));

	switch (entry->device_function) {
	case CAM_ACTUATOR_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_STOP_DEV;
			rc = cam_actuator_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_CSIPHY_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_STOP_DEV;
			ctrl.handle = (uint64_t)&entry->u.start_stop_info;
			rc = rollback_cam_csiphy_core_cfg(v4l2_get_subdevdata(sd), &ctrl);
		}
		break;
	case CAM_FLASH_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_STOP_DEV;
			rc = cam_flash_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_OIS_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_STOP_DEV;
			rc = cam_ois_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_SENSOR_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_STOP_DEV;
			rc = cam_sensor_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_CUSTOM_DEVICE_TYPE:
	case CAM_LRME_DEVICE_TYPE:
	case CAM_IFE_DEVICE_TYPE:
	case CAM_FD_DEVICE_TYPE:
	case CAM_ICP_DEVICE_TYPE:
	case CAM_JPEG_DEVICE_TYPE:
		{
			rc = __cam_node_handle_stop_dev(v4l2_get_subdevdata(sd), &entry->u.start_stop_info);
		}
		break;
	default:
		CAM_ERR(CAM_MEMENTO, "can not find device function: %#x, dev: %s(%p)", entry->device_function, sd->name, sd);
		break;
	}

	CAM_INFO(CAM_MEMENTO, "triger dev: %s(%p) function: 0x%x rollback stop, rc: %d", sd->name, sd, entry->device_function, rc);
	return 0;

}

static int memento_triger_acquire_release_rollback(struct v4l2_subdev *sd, struct acquire_params *entry)
{
	struct cam_control ctrl;
	int rc = 0;

	memset(&ctrl, 0x00, sizeof(ctrl));

	switch (entry->device_function) {
	case CAM_ACTUATOR_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_RELEASE_DEV;
			rc = cam_actuator_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_CSIPHY_DEVICE_TYPE:
		{
			struct cam_release_dev_cmd release;
			memset(&release, 0x00, sizeof(release));
			release.session_handle = entry->u.sensor_acquire_info.session_handle;
			release.dev_handle = entry->u.sensor_acquire_info.device_handle;
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_RELEASE_DEV;
			ctrl.handle = (uint64_t)&release;
			rc = rollback_cam_csiphy_core_cfg(v4l2_get_subdevdata(sd), &ctrl);
		}
		break;
	case CAM_EEPROM_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_RELEASE_DEV;
			rc = cam_eeprom_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_FLASH_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_RELEASE_DEV;
			rc = cam_flash_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_OIS_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_RELEASE_DEV;
			rc = cam_ois_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_SENSOR_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_RELEASE_DEV;
			rc = cam_sensor_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_VIRTUAL_DEVICE_TYPE:
		{
			ctrl.handle_type = CAM_HANDLE_USER_POINTER;
			ctrl.op_code = CAM_RELEASE_DEV;
			rc = virtual_mono_subdev_ioctl(sd, VIDIOC_CAM_CONTROL, &ctrl);
		}
		break;
	case CAM_CUSTOM_DEVICE_TYPE:
	case CAM_LRME_DEVICE_TYPE:
	case CAM_IFE_DEVICE_TYPE:
	case CAM_FD_DEVICE_TYPE:
	case CAM_ICP_DEVICE_TYPE:
	case CAM_JPEG_DEVICE_TYPE:
		{
			struct cam_release_dev_cmd release;
			memset(&release, 0x00, sizeof(release));
			release.session_handle = entry->u.node_acquire_info.session_handle;
			release.dev_handle = entry->u.node_acquire_info.dev_handle;
			rc = __cam_node_handle_release_dev(v4l2_get_subdevdata(sd), &release);
		}
		break;
	default:
		CAM_ERR(CAM_MEMENTO, "can not find device function: %#x, dev: %s(%p)", entry->device_function, sd->name, sd);
		break;
	}
	CAM_INFO(CAM_MEMENTO, "triger dev: %s(%p) function: 0x%x rollback release, rc: %d", sd->name, sd, entry->device_function, rc);
	return rc;

}

static void _release_close_workfn(struct work_struct *work)
{
	struct work_private *private = container_of(work, struct work_private, work);
	if (private->type == WORK_RELEASE) {
		CAM_INFO(CAM_MEMENTO, "memento release workqueue, triger release rollback");
		memento_triger_acquire_release_rollback(private->u.release.sd, &private->u.release.acquire_params);
	}
	//free work private
	kfree(private);
}

void memento_handle_video_device_close(void (*enqueue_work)(struct work_struct *), pid_t tgid)
{
	struct work_private *entry, *entry_tmp;
	struct sub_device_fh_private *entry_p;

	CAM_INFO(CAM_MEMENTO, "video crm deivce closed, triger delayed release workqueue, pid: %d %d", task_tgid_nr(current),tgid);

	rcu_read_lock();
	spin_lock(&g_subdev_ctrl.list_lock);
	list_for_each_entry_rcu(entry_p, &g_subdev_ctrl.sub_device_fh_private_list, list) {
		//foreach all subdev_ctrl
		if (entry_p->tgid == tgid) {
			//matched pid
			atomic_set(&entry_p->video_node_closed, 1);
			spin_lock(&entry_p->delayed_workqueue_work_list_lock);
			//lock delay work list lock
			list_for_each_entry_safe(entry, entry_tmp, &entry_p->delayed_workqueue_work_list, list) {
				list_del(&entry->list);
				enqueue_work(&entry->work); //queue work to workq
			}
			spin_unlock(&entry_p->delayed_workqueue_work_list_lock);
			list_del_rcu(&entry_p->list);
			kfree_rcu(entry_p, rcu_head);
		}
	}
	spin_unlock(&g_subdev_ctrl.list_lock);
	rcu_read_unlock();
}

int memento_hook_subdevice_close_before(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh)
{
	//triger rollback
	struct sub_device_fh_private *private = NULL;
	struct work_private *work = NULL;
	bool is_enqueued_delayed_work = false;

	//sync rcu
	synchronize_rcu();
	if(_find_subdevice_fh_private_by_fh_and_sd(sd, subdev_fh, &private) != 0) {
		CAM_ERR(CAM_MEMENTO, "can not find sd and fh in private ctrl, dev: %s(%p), function: 0x%x, fh: %p pid: %d", sd->name, sd, sd->entity.function, \
			subdev_fh, task_tgid_nr(current));
		_print_sub_device_fh_private_list();
		return -1;
	}

	{
		//rollback start/stop
		struct start_stop_params *entry;
		struct start_stop_params entry_copyed;
		CAM_INFO(CAM_MEMENTO, "printing start stop entrys start, dev: %s(%p), pid: %d", sd->name, sd, task_tgid_nr(current));
		rcu_read_lock();
		list_for_each_entry_rcu(entry, &private->start_stop_params_list, list) {
			CAM_INFO(CAM_MEMENTO, "dev: %s, type: %d, session_hdl: %#x, dev_hdl: %#x", sd->name, entry->type, entry->u.start_stop_info.session_handle, \
				entry->u.start_stop_info.dev_handle);
			//call device to stop
			entry_copyed = *entry;
			rcu_read_unlock();
			memento_triger_start_stop_rollback(sd, &entry_copyed);
			rcu_read_lock();

			spin_lock(&private->start_stop_params_list_lock);
			list_del_rcu(&entry->list);
			kfree_rcu(entry, rcu_head);
			spin_unlock(&private->start_stop_params_list_lock);
		}
		rcu_read_unlock();
		CAM_INFO(CAM_MEMENTO, "printing start stop entrys end, dev: %s(%p), pid: %d", sd->name, sd, task_tgid_nr(current));
	}

	{
		struct acquire_params *entry;
		struct acquire_params entry_copyed;
		int rc = -1;
		//rollback acquire/release
		CAM_INFO(CAM_MEMENTO, "printing acquire release entrys start, dev: %s(%p) pid: %d", sd->name, sd, task_tgid_nr(current));
		rcu_read_lock();
		list_for_each_entry_rcu(entry, &private->acquire_params_list, list) {
			struct cam_sensor_acquire_dev *sensor_acquire_info;
			struct cam_acquire_dev_cmd    *node_acquire_info;
			if (entry->type == TYPE_SENSOR) {
				sensor_acquire_info = &entry->u.sensor_acquire_info;
				CAM_INFO(CAM_MEMENTO, "dev: %s(%p), type: %d, session_hdl: %#x, dev_hdl: %#x", sd->name, sd, entry->type, sensor_acquire_info->session_handle, \
					sensor_acquire_info->device_handle);
				//call device device to relase

			} else if (entry->type == TYPE_NODE) {
				node_acquire_info = &entry->u.node_acquire_info;
				CAM_INFO(CAM_MEMENTO, "dev: %s(%p), type: %d, session_hdl: %#x, dev_hdl: %#x", sd->name, sd, entry->type, node_acquire_info->session_handle, \
					node_acquire_info->dev_handle);
				//call device device to relase

			} else {
				CAM_ERR(CAM_MEMENTO, "unknow type: %d, dev function: 0x%x", entry->type, entry->device_function);
				rcu_read_unlock();
				return -1;
			}

			CAM_INFO(CAM_MEMENTO, "try to rollback relase, dev: %s(%p)", sd->name, sd);
			entry_copyed = *entry;
			rcu_read_unlock();
			rc = memento_triger_acquire_release_rollback(sd, &entry_copyed);
			rcu_read_lock();
			//release device failed,so we enqueue work to workqueue
			if (rc != 0)
			{

				if (atomic_read(&private->video_node_closed) == 0) {
					//video node not closed, enqueue work to workqueue
					work = kzalloc(sizeof(struct work_private), GFP_KERNEL);
					work->type = WORK_RELEASE;
					work->u.release.sd = sd;
					work->u.release.subdev_fh = subdev_fh;
					work->u.release.acquire_params = *entry;
					INIT_WORK(&work->work, _release_close_workfn);
					spin_lock(&private->delayed_workqueue_work_list_lock);
					list_add(&work->list, &private->delayed_workqueue_work_list);
					spin_unlock(&private->delayed_workqueue_work_list_lock);
					if (entry->type == TYPE_SENSOR) {
						CAM_INFO(CAM_MEMENTO, "video crm device not closed, add dev: %s(%p), session_hdl: 0x%x in delayed workqueue list, wait triger", \
							sd->name, sd, sensor_acquire_info->session_handle);
					} else {
						CAM_INFO(CAM_MEMENTO, "video crm device not closed, add dev: %s(%p), session_hdl: 0x%x in delayed workqueue list, wait triger", \
							sd->name, sd, node_acquire_info->session_handle);
					}
					is_enqueued_delayed_work = true;

				} else {
					//already closed, direct release resource
					CAM_INFO(CAM_MEMENTO, "video crm device already close, direct rollback relase, dev: %s(%p)", sd->name, sd);
					entry_copyed = *entry;
					rcu_read_unlock();
					rc = memento_triger_acquire_release_rollback(sd, &entry_copyed);
					rcu_read_lock();
				}
			}
			spin_lock(&private->acquire_params_list_lock);
			list_del_rcu(&entry->list);
			kfree_rcu(entry, rcu_head);
			spin_unlock(&private->acquire_params_list_lock);
		}
		rcu_read_unlock();
		CAM_INFO(CAM_MEMENTO, "printing acquire release entrys stop, dev: %s(%p)", sd->name, sd);
	}

	spin_lock(&g_subdev_ctrl.list_lock);
	if (is_enqueued_delayed_work == false) {
		//if enqueued delayed work, will call kfree when act released
		list_del_rcu(&private->list);
		kfree_rcu(private, rcu_head);
	}
	spin_unlock(&g_subdev_ctrl.list_lock);
	synchronize_rcu();

	return 0;


}

int memento_hook_subdevice_close_after(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh)
{

	return 0;
}


static int _find_subdevice_fh_private_by_fh_and_sd(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh, /*out*/ struct sub_device_fh_private **out)
{
	struct sub_device_fh_private *entry;
	rcu_read_lock();
	if (sd == NULL || subdev_fh == NULL) {
		CAM_ERR(CAM_MEMENTO, "sd: %p, subdev_fh: %p, device may closed", sd, subdev_fh);
		return -1;
	}
	list_for_each_entry_rcu(entry, &g_subdev_ctrl.sub_device_fh_private_list, list) {
		if (entry->sd == sd && entry->subdev_fh == subdev_fh) {
			*out = entry;
			rcu_read_unlock();
			return 0;
		}
	}
	rcu_read_unlock();
	return -1;
}

static void _print_sub_device_fh_private_list(void)
{
	struct sub_device_fh_private *entry;
	rcu_read_lock();
	CAM_INFO(CAM_MEMENTO, "printing sub_device_fh_private list:");
	list_for_each_entry_rcu(entry, &g_subdev_ctrl.sub_device_fh_private_list, list) {
		CAM_INFO(CAM_MEMENTO, "name: %s, pid: %d, sd: %p, fh: %p, function: 0x%x, entry: %p", entry->sd->name, entry->tgid, \
			entry->sd, entry->subdev_fh, entry->sd->entity.function, entry);
	}
	rcu_read_unlock();
}


static struct acquire_params* _find_acquire_params(struct sub_device_fh_private *fh_private, int device_function, uint32_t session_hdl, uint32_t device_hdl)
{
	struct acquire_params *params = NULL;
	struct acquire_params *entry = NULL;
	rcu_read_lock();
	list_for_each_entry_rcu(entry, &fh_private->acquire_params_list, list) {
		if (entry->device_function == device_function) {
			if (entry->type == TYPE_SENSOR) {
				struct cam_sensor_acquire_dev *info = &entry->u.sensor_acquire_info;
				if (info->session_handle == session_hdl && info->device_handle == device_hdl) {
					params = entry;
					goto out;
				}
			}
			if (entry->type == TYPE_NODE) {
				struct cam_acquire_dev_cmd *info = &entry->u.node_acquire_info;
				if (info->session_handle == session_hdl && info->dev_handle == device_hdl) {
					params = entry;
					goto out;
				}
			}
		}

	}
out:
	rcu_read_unlock();
	return params;
}

static struct start_stop_params* _find_start_stop_params(struct sub_device_fh_private *fh_private, int device_function, uint32_t session_hdl, uint32_t device_hdl)
{
	struct start_stop_params *params = NULL;
	struct start_stop_params *entry = NULL;
	rcu_read_lock();
	list_for_each_entry_rcu(entry, &fh_private->start_stop_params_list, list) {
		if (entry->device_function == device_function) {
			if (entry->type == TYPE_SENSOR) {
				struct cam_start_stop_dev_cmd *info = &entry->u.start_stop_info;
				if (info->session_handle == session_hdl && info->dev_handle == device_hdl) {
					params = entry;
					goto out;
				}
			}
			if (entry->type == TYPE_NODE) {
				struct cam_start_stop_dev_cmd *info = &entry->u.start_stop_info;
				if (info->session_handle == session_hdl && info->dev_handle == device_hdl) {
					params = entry;
					goto out;
				}
			}
		}

	}
out:
	rcu_read_unlock();
	return params;
}

int memento_hook_subdevice_ioctl_before(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh, unsigned int cmd, void *arg)
{

	return 0;
}


static int recoder_sensor_ioctl_info(struct sub_device_fh_private *fh_private, unsigned int _cmd, void *arg, enum acquire_type type)
{
	int rc = -1;
	struct cam_control *cmd = (struct cam_control *)arg;

	if (_cmd != VIDIOC_CAM_CONTROL) {
		CAM_ERR(CAM_MEMENTO, "invalid cmd: %d", _cmd);
		return -1;
	}

	switch (cmd->op_code) {
		case CAM_ACQUIRE_DEV:
		{
			struct acquire_params *acquire_info = kzalloc(sizeof(struct acquire_params), GFP_KERNEL);
			struct cam_sensor_acquire_dev *sensor_acquire;
			struct cam_acquire_dev_cmd *node_acquire;
			if (acquire_info == NULL) {
				CAM_ERR(CAM_MEMENTO, "can not alloc mem for struct acquire_params");
				return -1;
			}
			acquire_info->op_code = cmd->op_code;
			acquire_info->type = type;
			acquire_info->device_function = fh_private->sd->entity.function;
			sensor_acquire = &acquire_info->u.sensor_acquire_info;
			node_acquire = &acquire_info->u.node_acquire_info;
			if (type == TYPE_SENSOR) {
				rc = copy_from_user(sensor_acquire, u64_to_user_ptr(cmd->handle), sizeof(struct cam_sensor_acquire_dev));
			} else if (type == TYPE_NODE) {
				rc = copy_from_user(node_acquire, u64_to_user_ptr(cmd->handle), sizeof(struct cam_acquire_dev_cmd));
			} else {
				CAM_ERR(CAM_MEMENTO, "unknow type: %d", type);
				kfree(acquire_info);
				return -1;
			}
			if (rc < 0) {
				CAM_ERR(CAM_MEMENTO, "copy from user failed! dev: %s(%p) cmd: %d", fh_private->sd->name, fh_private->sd, cmd);
				kfree(acquire_info);
				return -1;
			}
			if (type == TYPE_SENSOR) {
				CAM_INFO(CAM_MEMENTO, "acuiqre dev: %s(%p), function: 0x%x, add in list, src_pid: %d, dst_pid: %d, session_handle: 0x%x, dev_handle: 0x%x", \
					fh_private->sd->name, fh_private->sd, fh_private->sd->entity.function, task_tgid_nr(current), fh_private->tgid, \
					sensor_acquire->session_handle, sensor_acquire->device_handle);
			} else if (type == TYPE_NODE) {
				CAM_INFO(CAM_MEMENTO, "acuiqre dev: %s(%p), function: 0x%x, add in list, src_pid: %d, dst_pid: %d, session_handle: 0x%x, dev_handle: 0x%x", \
					fh_private->sd->name, fh_private->sd, fh_private->sd->entity.function, task_tgid_nr(current), fh_private->tgid, \
					node_acquire->session_handle, node_acquire->dev_handle);
			}
			spin_lock(&fh_private->acquire_params_list_lock);
			list_add_rcu(&acquire_info->list, &fh_private->acquire_params_list);
			spin_unlock(&fh_private->acquire_params_list_lock);
			break;
		}
		case CAM_RELEASE_DEV:
		{
			struct cam_release_dev_cmd release;
			struct acquire_params *params;
			rc = copy_from_user(&release, u64_to_user_ptr(cmd->handle), sizeof(struct cam_release_dev_cmd));
			if (rc < 0) {
				CAM_ERR(CAM_MEMENTO, "copy from user failed!");
				return -1;
			}
			params = _find_acquire_params(fh_private, fh_private->sd->entity.function, release.session_handle, release.dev_handle);
			if (params == NULL) {
				CAM_ERR(CAM_MEMENTO, "can not find acquire params, dev: %s(%p), session_handle: %#x, dev_handle: %#x", fh_private->sd->name, fh_private->sd, \
					release.session_handle, release.dev_handle);
				return -1;
			}
			//delete list
			spin_lock(&fh_private->acquire_params_list_lock);
			list_del_rcu(&params->list);
			kfree_rcu(params, rcu_head);
			spin_unlock(&fh_private->acquire_params_list_lock);
			synchronize_rcu();
			CAM_INFO(CAM_MEMENTO, "release dev: %s(%p), function: 0x%x, del from list, src_pid: %d, dst_pid: %d, session_handle: 0x%x, dev_handle: 0x%x", \
				fh_private->sd->name, fh_private->sd, fh_private->sd->entity.function, task_tgid_nr(current), fh_private->tgid, \
				release.session_handle, release.dev_handle);
			break;
		}
		case CAM_START_DEV:
		{
			struct start_stop_params *start_stop_info = kzalloc(sizeof(struct start_stop_params), GFP_KERNEL);
			if (start_stop_info == NULL) {
				CAM_ERR(CAM_MEMENTO, "can not alloc mem for struct acquire_params");
				return -1;
			}
			start_stop_info->op_code = cmd->op_code;
			start_stop_info->type = type;
			start_stop_info->device_function = fh_private->sd->entity.function;

			if ((start_stop_info->device_function == CAM_CSIPHY_DEVICE_TYPE) || (type == TYPE_NODE)) {
				rc = copy_from_user(&start_stop_info->u.start_stop_info, u64_to_user_ptr(cmd->handle), sizeof(struct cam_start_stop_dev_cmd));
			} else {
				//mem set to zero
				memset(&start_stop_info->u.start_stop_info, 0x00, sizeof(struct cam_start_stop_dev_cmd));
				rc = 0;
			}

			spin_lock(&fh_private->start_stop_params_list_lock);
			list_add_rcu(&start_stop_info->list, &fh_private->start_stop_params_list);
			spin_unlock(&fh_private->start_stop_params_list_lock);

			CAM_INFO(CAM_MEMENTO, "start dev: %s(%p), function: 0x%x, add in list, src_pid: %d, dst_pid: %d, session_handle: 0x%x, dev_handle: 0x%x", \
				fh_private->sd->name, fh_private->sd, fh_private->sd->entity.function, task_tgid_nr(current), fh_private->tgid, \
				start_stop_info->u.start_stop_info.session_handle, start_stop_info->u.start_stop_info.dev_handle);

			break;
		}
		case CAM_STOP_DEV:
		{
			struct start_stop_params *params;
			struct cam_start_stop_dev_cmd stop;
			rc = copy_from_user(&stop, u64_to_user_ptr(cmd->handle), sizeof(stop));
			if (rc < 0) {
				CAM_ERR(CAM_MEMENTO, "copy from user failed!");
				return -1;
			}
			if ((fh_private->sd->entity.function == CAM_CSIPHY_DEVICE_TYPE) || (type == TYPE_NODE)) {
				params = _find_start_stop_params(fh_private, fh_private->sd->entity.function, stop.session_handle, stop.dev_handle);
			} else {
				params = _find_start_stop_params(fh_private, fh_private->sd->entity.function, 0, 0);
			}
			if (params == NULL) {
				CAM_ERR(CAM_MEMENTO, "can not find stop params, function: %#x", fh_private->sd->entity.function);
				return -1;
			}
			//delete list
			spin_lock(&fh_private->start_stop_params_list_lock);
			list_del_rcu(&params->list);
			kfree_rcu(params, rcu_head);
			spin_unlock(&fh_private->start_stop_params_list_lock);
			synchronize_rcu();
			CAM_INFO(CAM_MEMENTO, "stop dev: %s(%p), function: 0x%x, del from list, src_pid: %d, dst_pid: %d, session_handle: 0x%x, dev_handle: 0x%x", \
				fh_private->sd->name, fh_private->sd, fh_private->sd->entity.function, task_tgid_nr(current), fh_private->tgid, \
				stop.session_handle, stop.dev_handle);
			break;
		}
		default:
			break;
	}
	return 0;
}

static int recoder_node_ioctl_info(struct sub_device_fh_private *fh_private, unsigned int cmd, void *arg, enum acquire_type type)
{
	return recoder_sensor_ioctl_info(fh_private, cmd, arg, type);
}

int memento_hook_subdevice_ioctl_after(struct v4l2_subdev *sd, struct v4l2_subdev_fh *subdev_fh, unsigned int cmd, void *arg)
{
	//save infos
	struct sub_device_fh_private *private = NULL;
	int rc = -1;
	if (_find_subdevice_fh_private_by_fh_and_sd(sd, subdev_fh, &private) != 0) {
		CAM_ERR(CAM_MEMENTO, "can not find sd and fh in private ctrl, dev: %s(%p), function: 0x%x, fh: %p pid: %d", sd->name, sd, sd->entity.function, \
			subdev_fh, task_tgid_nr(current));
		_print_sub_device_fh_private_list();
		return -1;
	}
	switch (sd->entity.function) {
		case CAM_SENSOR_DEVICE_TYPE:
		case CAM_CSIPHY_DEVICE_TYPE:
		case CAM_ACTUATOR_DEVICE_TYPE:
		case CAM_FLASH_DEVICE_TYPE:
		case CAM_EEPROM_DEVICE_TYPE:
		case CAM_OIS_DEVICE_TYPE:
		case CAM_VIRTUAL_DEVICE_TYPE:
			rc = recoder_sensor_ioctl_info(private, cmd, arg, TYPE_SENSOR);
			break;
		case CAM_CUSTOM_DEVICE_TYPE:
		case CAM_LRME_DEVICE_TYPE:
		case CAM_IFE_DEVICE_TYPE:
		case CAM_FD_DEVICE_TYPE:
		case CAM_ICP_DEVICE_TYPE:
		case CAM_JPEG_DEVICE_TYPE:
			rc = recoder_node_ioctl_info(private, cmd, arg, TYPE_NODE);
			break;
		case CAM_CPAS_DEVICE_TYPE:
			rc = 0;
			break;
		default:
			CAM_ERR(CAM_MEMENTO, "unknow device: %s(%p), cmd: %#x, function: %#x failed!", sd->name, sd, cmd, sd->entity.function);
			rc = -1;
			break;
	}

	return rc;
}


static int __init memento_init(void)
{
	memset(&g_subdev_ctrl, 0x00, sizeof(g_subdev_ctrl));
	INIT_LIST_HEAD_RCU(&g_subdev_ctrl.sub_device_fh_private_list);
	spin_lock_init(&g_subdev_ctrl.list_lock);
	return 0;
}


module_init(memento_init);
MODULE_LICENSE("GPL v2");
