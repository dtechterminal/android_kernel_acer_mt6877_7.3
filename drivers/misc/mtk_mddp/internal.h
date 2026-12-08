/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_MDDP_INTERNAL_H
#define _MTK_MDDP_INTERNAL_H

#include "abi.h"
#include "transport.h"
#include <linux/netfilter.h>
#include <linux/spinlock.h>

#define MDDP_ACCEPT_MARK	BIT(31)
#define MDDP_WITNESS_BITS	8
#define MDDP_WIFI_NETIF_ID	0x500
#define MDDP_WIRE_VERSION	2
#define MDDP_TAG_PATTERN	0x4646
#define MDDP_TAG_FAKE_DL	1
#define MDDP_TAG_MAC		1

/* Legacy v2 trailer, appended after the synthetic IPv4 packet. */
struct mddp_v2_tag {
	__le16 guard;
	u8 version;
	u8 length;
	u8 kind;
	u8 reserved;
	__be16 public_port;
	__le32 lan_id;
	__be32 public_addr;
	u8 ext_type;
	u8 ext_len;
	u8 client_mac[6];
	__le32 access_count;
} __packed;

struct nf_conn;

struct mddp_witness {
	struct nf_conn *ct;
	unsigned long retry_at;
};

struct mddp_path {
	const struct mddp_transport_ops *ops;
	void *context;
	struct net_device *wan;
	struct net_device *lan;
	spinlock_t lock;
	struct mddp_witness witnesses[1 << MDDP_WITNESS_BITS];
};

extern struct mddp_path __rcu *mddp_active_path;

int mddp_filter_init(void);
void mddp_filter_exit(void);
void mddp_filter_reset(struct mddp_path *path);

#endif
