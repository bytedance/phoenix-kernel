// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __F2FS_BSPTRACE_H__
#define __F2FS_BSPTRACE_H__

enum filesystem_type {
	FS_EXT4 = 1,
	FS_F2FS,
	FS_EROFS,
	FS_VFAT,
	FS_NTFS,
	FS_EXFAT,
	FS_OVERLAYFS,
	FS_MAX
};

#define E_NO_ERROR_REPORT		0x0001	/* No error */
#define E_INVALID_SB			0x0002	/* invalide super block */
#define E_INVALID_CP			0x0004	/* invalide checkpoint */
#define E_NEED_FSCK			0x0008	/* need run fsck */
#define E_RECOVER_DATA			0x0010	/* do recover data */
#define E_UNCLEAN_FS			0x0020	/* No Unmounted cleanly */
#define E_MOUNT_FAIL			0x0040	/* mount fail */
#define E_DATA_OPT_FAIL			0x0080	/* data open/read/write fail */
#define E_UNKNOWN			0x0100>-/* other error */

struct fs_trace_info{
	unsigned int fs_type;
	unsigned int e_type;
	unsigned int state;
	unsigned int e_cnt;
	unsigned int features;
	char fail_keyword[24];
	char partition[40];
	bool force_fix;
};

extern int fs_trace_point_set(void *trace_content, int e_size, char sub_index);

#endif
