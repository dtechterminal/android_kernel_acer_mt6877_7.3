/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MTK_MDDP_TRANSPORT_H
#define _LINUX_MTK_MDDP_TRANSPORT_H

#include <linux/types.h>

struct net_device;
struct sk_buff;

/* Wire IDs on CCCI ccci_0_200, relative to MDFPM_USER_MSG_BEGIN (zero). */
#define MDDP_DPFM_USAGE		1
#define MDDP_DPFM_CT_REQ	2
#define MDDP_DPFM_CT_RSP	3
#define MDDP_DPFM_CT_IND	4
#define MDDP_WFPM_ENABLE_REQ	5
#define MDDP_WFPM_ENABLE_RSP	6
#define MDDP_WFPM_DISABLE_REQ	7
#define MDDP_WFPM_DISABLE_RSP	8
#define MDDP_WFPM_DEACT_REQ	9
#define MDDP_WFPM_DEACT_RSP	10
#define MDDP_WFPM_DEACT_IND	11
#define MDDP_WFPM_ACT_REQ	12
#define MDDP_WFPM_ACT_RSP	13
#define MDDP_WFPM_TXD		14
#define MDDP_WFPM_WIFI_NOTIFY	15
#define MDDP_WFPM_MD_NOTIFY	16
#define MDDP_WFPM_RESET		17
#define MDDP_MDFPM_SUSPEND	34
#define MDDP_MDFPM_SUSPEND_ACK	35
#define MDDP_MDFPM_RESUME	36
#define MDDP_MDFPM_RESUME_ACK	37
#define MDDP_MDFPM_FEATURE_REQ	41
#define MDDP_MDFPM_FEATURE_RSP	42

#define MDDP_CCCI_PORT		"ccci_0_200"
#define MDDP_IPC_MAX_PAYLOAD	256
#define MDDP_IPC_NO_REPLY	U32_MAX

#define MDDP_IPC_WFPM		1
#define MDDP_IPC_DPFM		2
#define MDDP_IPC_MDFPM		3

struct mddp_ipc_frame {
	__le32 user;
	__le32 id;
	__le32 length;
	u8 payload[MDDP_IPC_MAX_PAYLOAD];
};

/*
 * Register only after the transport can isolate the modem forwarding path.
 * transact matches the reply ID and must have a bounded timeout. When no
 * reply is expected, reply is NULL. request contains only header + length
 * bytes on the wire. Notifications must be dispatched separately from xfer.
 *
 * learn consumes skb on success and is called in an RCU read-side section.
 * It must use a firmware-only channel. A tagged skb must never go to the
 * normal TX queue. Firmware must install exact tuples with a bounded
 * lifetime and handle flow closes. quiesce must synchronously block both
 * directions and revoke previous tuples even if the control port fails.
 *
 * bind validates the actual Wi-Fi AP and cellular devices. Shared memory
 * returned by wifi_region must be coherent, suitably aligned and remain
 * valid until the Wi-Fi client stops using the API. Control callbacks must
 * not acquire RTNL or call back into MDDP synchronously.
 */
struct mddp_transport_ops {
	int (*transact)(void *context, const struct mddp_ipc_frame *request,
			size_t wire_len, u32 expected_id, struct mddp_ipc_frame *reply);
	int (*send_async)(void *context, const struct mddp_ipc_frame *request, size_t wire_len);
	int (*bind)(void *context, const struct net_device *wan,
		    const struct net_device *lan);
	int (*learn)(void *context, struct net_device *wan, struct sk_buff *skb);
	void (*quiesce)(void *context);
	void *(*wifi_region)(void *context, size_t *size);
	int (*read_stats)(void *context, u8 wan_index, void *stats, size_t size);
};

int mddp_transport_register(const struct mddp_transport_ops *ops, void *context);
void mddp_transport_unregister(const struct mddp_transport_ops *ops);
int mddp_transport_notify(const struct mddp_transport_ops *ops,
			  const struct mddp_ipc_frame *msg, size_t wire_len);

#if IS_ENABLED(CONFIG_MTK_MDDP_TEST)
int mddp_test_set_policy(bool armed);
#endif

#endif
