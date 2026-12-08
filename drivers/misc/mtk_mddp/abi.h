/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * MediaTek MDDP /dev/mddp command payloads, based on the Acer MT6877 ABI.
 * Copyright (c) 2020 MediaTek Inc.
 */
#ifndef _MTK_MDDP_ABI_H
#define _MTK_MDDP_ABI_H

#include <linux/if.h>
#include <linux/types.h>

#define MDDP_CTRL_MSG_MCODE	0x2454
#define MDDP_CTRL_MSG_VERSION	1

enum mddp_ctrl_msg_e {
	MDDP_CMCMD_ENABLE_REQ,
	MDDP_CMCMD_DISABLE_REQ,
	MDDP_CMCMD_ACT_REQ,
	MDDP_CMCMD_DEACT_REQ,
	MDDP_CMCMD_GET_OFFLOAD_STATS_REQ,
	MDDP_CMCMD_SET_DATA_LIMIT_REQ,
	MDDP_CMCMD_SET_CT_VALUE_REQ,
	MDDP_CMCMD_SET_WARNING_AND_DATA_LIMIT_REQ,
	MDDP_CMCMD_ENABLE_RSP = 0x100,
	MDDP_CMCMD_DISABLE_RSP,
	MDDP_CMCMD_ACT_RSP,
	MDDP_CMCMD_DEACT_RSP,
	MDDP_CMCMD_LIMIT_IND,
	MDDP_CMCMD_CT_IND,
	MDDP_CMCMD_WARNING_IND,
};

enum mddp_dev_evt_type_e {
	MDDP_DEV_EVT_NONE,
	MDDP_DEV_EVT_STARTED,
	MDDP_DEV_EVT_STOPPED_ERROR,
	MDDP_DEV_EVT_STOPPED_UNSUPPORTED,
	MDDP_DEV_EVT_SUPPORT_AVAILABLE,
	MDDP_DEV_EVT_STOPPED_LIMIT_REACHED,
	MDDP_DEV_EVT_CONNECT_UPDATE,
	MDDP_DEV_EVT_WARNING_REACHED,
};

struct mddp_dev_req_common_t {
	__u16 mcode;
	__u16 version;
	__u32 app_type;
	__u32 msg;
	__u32 data_len;
	__u8 data[];
};

struct mddp_dev_rsp_common_t {
	__u16 mcode;
	__u16 status;
	__u32 app_type;
	__u32 msg;
	__u32 data_len;
	__u8 data[];
};

struct mddp_dev_req_act_t {
	char ul_dev_name[IFNAMSIZ];
	char dl_dev_name[IFNAMSIZ];
};

struct mddp_dev_req_set_data_limit_t {
	char ul_dev_name[IFNAMSIZ];
	__aligned_u64 limit_size;
};

struct mddp_dev_req_set_warning_and_data_limit_t {
	char ul_dev_name[IFNAMSIZ];
	__aligned_u64 limit_size;
	__aligned_u64 warning_size;
};

struct mddp_dev_req_set_ct_value_t {
	__u32 udp_ct_timeout;
	__u32 tcp_ct_timeout;
};

struct mddp_u_data_stats_t {
	__aligned_u64 total_tx_bytes;
	__aligned_u64 total_tx_pkts;
	__aligned_u64 tx_tcp_bytes;
	__aligned_u64 tx_tcp_pkts;
	__aligned_u64 tx_udp_bytes;
	__aligned_u64 tx_udp_pkts;
	__aligned_u64 tx_others_bytes;
	__aligned_u64 tx_others_pkts;
	__aligned_u64 total_rx_bytes;
	__aligned_u64 total_rx_pkts;
	__aligned_u64 rx_tcp_bytes;
	__aligned_u64 rx_tcp_pkts;
	__aligned_u64 rx_udp_bytes;
	__aligned_u64 rx_udp_pkts;
	__aligned_u64 rx_others_bytes;
	__aligned_u64 rx_others_pkts;
};

struct mddp_ct_nat_table_t {
	__u8 private_ip[4];
	__u8 target_ip[4];
	__u8 public_ip[4];
	__u16 private_port;
	__u16 target_port;
	__u16 public_port;
	__u8 protocol;
	__u8 reserved;
	__u32 timestamp;
	__u8 dst_nat;
	__u8 pad[3];
};

#endif
