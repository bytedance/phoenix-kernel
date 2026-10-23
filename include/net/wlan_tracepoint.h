/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2023-2023, ByteDance Inc. All rights reserved. */

#ifndef _WLAN_TRACEPOINT_H
#define _WLAN_TRACEPOINT_H

#define RDDM_SFRINFO_SIZE 128

#define ROAM_INFO_TRACE_POINT_UPDATE_TIMEOUT_MS 5000
#define MAX_ROAM_TRIGGER_REASON_LEN 40
#define MAX_ROAM_SCAN_TYPE_LEN 10
#define MAX_ROAM_STATUS_LEN 10
#define MAX_ROAM_RESULT_FAIL_REASON_LEN 50
#define MAX_ROAM_SCAN_CHAN_NUM 38

#define DISCONNECT_INFO_TRACE_POINT_UPDATE_TIMEOUT_MS 5000
#define MAX_DISCONNECT_REASON_LEN 60

enum wifi_trace_type {
	CRASH_INFO,
	ROAM_INFO,
	DISCONNECT_INFO
};

/*
 *collect the cnss state and mhi state info, when wlan subsystem crashed
 */
struct wlan_crash_trace {
	int reason;
	int pci_link_state;
	int pci_link_down_ind;
	int mhi_state;
	int driver_state;
	int cnss_plat_quirks;
	int connected_last;
	char rddm_sfr_info[RDDM_SFRINFO_SIZE];
};

/*
 *collect roam info when roaming is triggered
 */
struct wifi_tp_roam_trigger_info {
	char trigger_reason[MAX_ROAM_TRIGGER_REASON_LEN];
	char trigger_sub_reason[MAX_ROAM_TRIGGER_REASON_LEN];
	uint32_t current_rssi;
};

struct wifi_tp_roam_scan_data {
	char type[MAX_ROAM_SCAN_TYPE_LEN];
	uint16_t num_ap;
	uint16_t num_chan;
	uint32_t next_rssi_threshold;
	uint16_t chan_freq[MAX_ROAM_SCAN_CHAN_NUM];
};

struct wifi_tp_roam_result {
	char status[MAX_ROAM_STATUS_LEN];
	char fail_reason[MAX_ROAM_RESULT_FAIL_REASON_LEN];
};

struct wifi_tp_roam_info {
	struct wifi_tp_roam_trigger_info trigger;
	struct wifi_tp_roam_scan_data scan;
	struct wifi_tp_roam_result result;
};

/*
 *collect disconnect info when wifi disconnection happens
 */
struct wifi_tp_disconnect_info {
	char ieee80211_reason[MAX_DISCONNECT_REASON_LEN];
	char qca_disconnect_reason[MAX_DISCONNECT_REASON_LEN];
	bool locally_generated;
};

extern int wifi_trace_point_set(void *trace_content, int e_size, char sub_index);

#endif /* _WLAN_TRACEPOINT_H */
