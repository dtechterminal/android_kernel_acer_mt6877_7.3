// SPDX-License-Identifier: GPL-2.0-only
#include <linux/etherdevice.h>
#include <linux/ip.h>
#include <linux/mddp_export.h>
#include <linux/module.h>
#include <linux/netfilter_ipv4.h>
#include <linux/rtnetlink.h>
#include <linux/tcp.h>
#include <linux/udp.h>
#include <net/arp.h>
#include <net/netfilter/nf_conntrack.h>
#include <net/netfilter/nf_conntrack_core.h>
#include <net/netfilter/nf_conntrack_zones.h>

#include "internal.h"

#define IPC_HEADER offsetof(struct mddp_ipc_frame, payload)
#define PRIVATE_ADDR cpu_to_be32(0xc0000202)
#define TARGET_ADDR cpu_to_be32(0xcb007105)
#define PUBLIC_ADDR cpu_to_be32(0xc633640a)
#define CLIENT_PORT cpu_to_be16(23456)
#define TARGET_PORT cpu_to_be16(443)
#define WAN_PORT cpu_to_be16(34567)

enum test_verdict {
	STAMP,
	NO_STAMP,
	DROP,
};

static struct net_device *wan, *lan, *vpn;
static struct mddpw_drv_handle_t wifi;
static struct mddp_drv_conf_t wifi_conf = { .app_type = MDDP_APP_TYPE_WH };
static struct mddp_drv_handle_t wifi_handle = { .wifi_handle = &wifi };
static struct {
	struct mddpw_net_stat_t legacy;
	struct mddpw_net_stat_ext_t extended;
	struct mddpw_sys_stat_t system;
} wifi_region;
static const u8 station_mac[] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
static bool active;
static u8 client_ttl = MDDP_LEARN_TTL;
static bool bad_ack;
static unsigned int learns, drained, faults;
module_param(bad_ack, bool, 0600);
module_param(learns, uint, 0400);
module_param(drained, uint, 0400);
module_param(faults, uint, 0400);

static int mock_xfer(void *ctx, const struct mddp_ipc_frame *req, size_t wire_len,
		     u32 expected, struct mddp_ipc_frame *rsp)
{
	u32 id = le32_to_cpu(req->id);
	u32 len = le32_to_cpu(req->length);
	u32 reply_len = 4;

	if (wire_len != IPC_HEADER + len || len > MDDP_IPC_MAX_PAYLOAD)
		return -EPROTO;

	switch (id) {
	case MDDP_MDFPM_FEATURE_REQ:
		if (len || !rsp || expected != MDDP_MDFPM_FEATURE_RSP)
			return -EPROTO;
		rsp->payload[0] = MDDP_FEATURE_MCIF_WIFI;
		break;
	case MDDP_WFPM_ENABLE_REQ:
		if (len != 64 || req->payload[1] != 2 ||
		    req->payload[2] != 5 || expected != MDDP_WFPM_ENABLE_RSP)
			return -EPROTO;
		rsp->payload[2] = 2;
		fallthrough;
	case MDDP_WFPM_ACT_REQ:
	case MDDP_WFPM_DEACT_REQ:
	case MDDP_WFPM_DISABLE_REQ:
		if (!rsp || expected != id + 1 || (id != MDDP_WFPM_ENABLE_REQ && len != 4))
			return -EPROTO;
		rsp->payload[1] = 1;
		if (id == MDDP_WFPM_ACT_REQ)
			WRITE_ONCE(active, true);
		break;
	case MDDP_DPFM_CT_REQ:
		if (len != 12 || expected != MDDP_DPFM_CT_RSP)
			return -EPROTO;
		reply_len = 12;
		rsp->payload[8] = 1;
		break;
	case MDDP_DPFM_USAGE:
		if (expected != MDDP_IPC_NO_REPLY ||
		    (len != 24 && len != 32) ||
		    req->payload[0] != (len == 24 ? 2 : 5))
			return -EPROTO;
		return 0;
	default:
		return -EOPNOTSUPP;
	}
	rsp->user = req->user;
	rsp->id = cpu_to_le32(expected);
	rsp->length = cpu_to_le32(reply_len);
	return IPC_HEADER + reply_len - (READ_ONCE(bad_ack) ? 1 : 0);
}

static int mock_send_async(void *ctx, const struct mddp_ipc_frame *req, size_t wire_len)
{
	u32 id = le32_to_cpu(req->id);
	u32 len = le32_to_cpu(req->length);

	if (wire_len != IPC_HEADER + len ||
	    (id != MDDP_WFPM_TXD && id != MDDP_WFPM_WIFI_NOTIFY))
		return -EPROTO;
	return 0;
}

static int mock_bind(void *ctx, const struct net_device *out, const struct net_device *in)
{
	return out == wan && in == lan ? 0 : -EINVAL;
}

static int mock_learn(void *ctx, struct net_device *out, struct sk_buff *skb)
{
	const struct iphdr *ip = ip_hdr(skb);
	const struct mddp_v2_tag *tag = (const void *)(skb_tail_pointer(skb) - sizeof(*tag));
	const struct udphdr *ports = udp_hdr(skb);

	if (!READ_ONCE(active) || out != wan || ip->saddr != TARGET_ADDR ||
	    ip->daddr != PRIVATE_ADDR || ports->source != TARGET_PORT ||
	    ports->dest != CLIENT_PORT || skb->len != ntohs(ip->tot_len) + sizeof(*tag) ||
	    le16_to_cpu(tag->guard) != MDDP_TAG_PATTERN || tag->version != MDDP_WIRE_VERSION ||
	    tag->length != sizeof(*tag) || tag->kind != MDDP_TAG_FAKE_DL ||
	    tag->public_port != WAN_PORT || tag->public_addr != PUBLIC_ADDR ||
	    le32_to_cpu(tag->lan_id) != MDDP_WIFI_NETIF_ID ||
	    tag->ext_type != MDDP_TAG_MAC || tag->ext_len != 12 ||
	    memcmp(tag->client_mac, station_mac, sizeof(station_mac))) {
		pr_err("M3_MDDP: invalid learning frame: active=%d proto=%u len=%u ip_len=%u tag_len=%u ext_len=%u tuple=%pI4:%u/%pI4:%u tag=%pI4:%u mac=%pM\n",
		       active, ip->protocol, skb->len, ntohs(ip->tot_len),
		       tag->length, tag->ext_len, &ip->saddr, ntohs(ports->source),
		       &ip->daddr, ntohs(ports->dest), &tag->public_addr,
		       ntohs(tag->public_port), tag->client_mac);
		faults++;
		return -EINVAL;
	}
	learns++;
	kfree_skb(skb);
	return 0;
}

static void mock_quiesce(void *ctx)
{
	WRITE_ONCE(active, false);
	drained++;
}

static void *mock_region(void *ctx, size_t *size)
{
	*size = sizeof(wifi_region);
	return &wifi_region;
}

static int mock_stats(void *ctx, u8 wan_index, void *stats, size_t size)
{
	__le64 *words = stats;

	if (wan_index || size != sizeof(struct mddp_u_data_stats_t))
		return -EINVAL;
	memset(stats, 0, size);
	words[0] = cpu_to_le64(120);
	words[8] = cpu_to_le64(480);
	return 0;
}

static const struct mddp_transport_ops mock_ops = {
	.transact = mock_xfer,
	.send_async = mock_send_async,
	.bind = mock_bind,
	.learn = mock_learn,
	.quiesce = mock_quiesce,
	.wifi_region = mock_region,
	.read_stats = mock_stats,
};

static netdev_tx_t mock_xmit(struct sk_buff *skb, struct net_device *dev)
{
	/* Ignore link-control traffic generated as the mock devices come up. */
	if (skb->protocol == htons(ETH_P_IP))
		faults++;
	kfree_skb(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops mock_netdev = { .ndo_start_xmit = mock_xmit };

static void mock_setup(struct net_device *dev)
{
	ether_setup(dev);
	eth_hw_addr_random(dev);
	dev->netdev_ops = &mock_netdev;
}

static struct net_device *mock_link(const char *name)
{
	struct net_device *dev;
	int ret;

	dev = alloc_netdev(0, name, NET_NAME_USER, mock_setup);
	if (!dev)
		return ERR_PTR(-ENOMEM);
	rtnl_lock();
	ret = register_netdevice(dev);
	if (ret) {
		rtnl_unlock();
		free_netdev(dev);
		return ERR_PTR(ret);
	}
	ret = dev_open(dev, NULL);
	rtnl_unlock();
	if (ret) {
		unregister_netdev(dev);
		free_netdev(dev);
		return ERR_PTR(ret);
	}
	return dev;
}

static void mock_unlink(struct net_device *dev)
{
	if (!IS_ERR_OR_NULL(dev)) {
		unregister_netdev(dev);
		free_netdev(dev);
	}
}

/* Simulate Android/DTT filtering and the post-policy stamp with kernel hooks. */
static unsigned int mock_policy(void *priv, struct sk_buff *skb,
				 const struct nf_hook_state *state)
{
	enum ip_conntrack_info info;

	nf_ct_get(skb, &info);
	if (skb->priority == DROP || (state->in == wan && info == IP_CT_NEW))
		return NF_DROP;
	return NF_ACCEPT;
}

static unsigned int mock_stamp(void *priv, struct sk_buff *skb,
				const struct nf_hook_state *state)
{
	enum ip_conntrack_info info;

	nf_ct_get(skb, &info);
	if (skb->priority == STAMP &&
	    (info == IP_CT_ESTABLISHED || info == IP_CT_ESTABLISHED_REPLY))
		skb->mark |= MDDP_ACCEPT_MARK;
	return NF_ACCEPT;
}

static const struct nf_hook_ops mock_hooks[] = {
	{ .hook = mock_policy, .pf = NFPROTO_IPV4, .hooknum = NF_INET_FORWARD,
	  .priority = NF_IP_PRI_FILTER + 10 },
	{ .hook = mock_stamp, .pf = NFPROTO_IPV4, .hooknum = NF_INET_FORWARD,
	  .priority = NF_IP_PRI_FILTER + 20 },
};

static struct nf_conn *mock_conn(u8 proto, int dir)
{
	struct nf_conntrack_tuple original = {
		.src.l3num = NFPROTO_IPV4,
		.src.u3.ip = PRIVATE_ADDR, .src.u.all = CLIENT_PORT,
		.dst.u3.ip = TARGET_ADDR, .dst.u.all = TARGET_PORT,
		.dst.protonum = proto, .dst.dir = dir,
	};
	struct nf_conntrack_tuple reply = {
		.src.l3num = NFPROTO_IPV4,
		.src.u3.ip = TARGET_ADDR, .src.u.all = TARGET_PORT,
		.dst.u3.ip = PUBLIC_ADDR, .dst.u.all = WAN_PORT,
		.dst.protonum = proto, .dst.dir = !dir,
	};
	struct nf_conn *ct;

	ct = nf_conntrack_alloc(&init_net, &nf_ct_zone_dflt, &original, &reply, GFP_KERNEL);
	if (IS_ERR(ct))
		return ct;
	refcount_set(&ct->ct_general.use, 1);
	ct->status = IPS_CONFIRMED | IPS_SRC_NAT | IPS_SRC_NAT_DONE | IPS_SEEN_REPLY | IPS_ASSURED;
	/* D71: dtt-netd marks connections from fast-path devices. */
	ct->mark = MDDP_ACCEPT_MARK;
	if (proto == IPPROTO_TCP)
		ct->proto.tcp.state = TCP_CONNTRACK_ESTABLISHED;
	return ct;
}

static int mock_forward(struct nf_conn *ct, enum test_verdict verdict,
			enum ip_conntrack_info info, struct net_device *in,
			struct net_device *out, bool forged_mark, bool drop)
{
	bool reply = info == IP_CT_ESTABLISHED_REPLY;
	u8 proto = nf_ct_protonum(ct);
	size_t len = sizeof(struct iphdr) +
		(proto == IPPROTO_TCP ? sizeof(struct tcphdr) : sizeof(struct udphdr));
	struct sk_buff *skb = alloc_skb(len, GFP_KERNEL);
	struct iphdr *ip;
	struct udphdr *ports;
	int rc;

	if (!skb)
		return -ENOMEM;
	ip = skb_put_zero(skb, len);
	skb_reset_network_header(skb);
	skb_set_transport_header(skb, sizeof(*ip));
	skb->skb_iif = in->ifindex;
	skb->dev = out;
	skb->protocol = htons(ETH_P_IP);
	skb->priority = verdict;
	skb->mark = forged_mark ? MDDP_ACCEPT_MARK : 0;
	ip->ihl = 5;
	ip->version = 4;
	ip->ttl = reply ? 63 : client_ttl;
	ip->protocol = proto;
	ip->tot_len = htons(len);
	ip->saddr = reply ? TARGET_ADDR : PUBLIC_ADDR;
	ip->daddr = reply ? PRIVATE_ADDR : TARGET_ADDR;
	ports = udp_hdr(skb);
	ports->source = reply ? TARGET_PORT : WAN_PORT;
	ports->dest = reply ? CLIENT_PORT : TARGET_PORT;
	if (proto == IPPROTO_TCP) {
		tcp_hdr(skb)->doff = 5;
		tcp_hdr(skb)->ack = 1;
	} else {
		ports->len = htons(sizeof(*ports));
	}

	nf_conntrack_get(&ct->ct_general);
	nf_ct_set(skb, ct, info);
	rc = nf_hook(NFPROTO_IPV4, NF_INET_FORWARD, &init_net, NULL, skb, in, out, NULL);
	if (rc != 1)
		return drop && rc == -EPERM ? 0 : -EPROTO;
	if (drop) {
		kfree_skb(skb);
		return -EPROTO;
	}
	rc = nf_hook(NFPROTO_IPV4, NF_INET_POST_ROUTING, &init_net, NULL, skb, NULL, out, NULL);
	if (rc != 1)
		return -EPROTO;
	rc = skb->mark ? -EPROTO : 0;
	kfree_skb(skb);
	return rc;
}

static int run_proto(u8 proto)
{
	struct nf_conn *ct = mock_conn(proto, IP_CT_DIR_ORIGINAL);
	unsigned int before = learns;
	int ret = -EINVAL;

	if (IS_ERR(ct))
		return PTR_ERR(ct);

	if (mock_forward(ct, STAMP, IP_CT_NEW, lan, wan, false, false) ||
	    mock_forward(ct, STAMP, IP_CT_NEW, wan, lan, true, true) ||
	    mock_forward(ct, DROP, IP_CT_ESTABLISHED_REPLY, wan, lan, true, true) ||
	    mock_forward(ct, STAMP, IP_CT_ESTABLISHED, lan, wan, false, false) ||
	    learns != before) {
		pr_err("M3_MDDP: new, unsolicited or denied-reply test failed\n");
		goto done;
	}
	if (mock_forward(ct, STAMP, IP_CT_ESTABLISHED_REPLY, wan, lan, false, false) ||
	    mock_forward(ct, DROP, IP_CT_ESTABLISHED, lan, wan, true, true) ||
	    mock_forward(ct, NO_STAMP, IP_CT_ESTABLISHED, lan, wan, true, false) ||
	    mock_forward(ct, STAMP, IP_CT_ESTABLISHED, lan, vpn, false, false) ||
	    learns != before) {
		pr_err("M3_MDDP: denied uplink, forged stamp or VPN test failed\n");
		goto done;
	}
	set_bit(IPS_OFFLOAD_BIT, &ct->status);
	if (mock_forward(ct, STAMP, IP_CT_ESTABLISHED, lan, wan, false, false) ||
	    learns != before) {
		pr_err("M3_MDDP: software flowtable exclusion failed\n");
		goto done;
	}
	clear_bit(IPS_OFFLOAD_BIT, &ct->status);

	/* D71: an accepted, stamped flow of a device not on the fast path. */
	WRITE_ONCE(ct->mark, 0);
	if (mock_forward(ct, STAMP, IP_CT_ESTABLISHED_REPLY, wan, lan, false, false) ||
	    mock_forward(ct, STAMP, IP_CT_ESTABLISHED, lan, wan, false, false) ||
	    learns != before) {
		pr_err("M3_MDDP: unselected device exclusion failed\n");
		goto done;
	}
	WRITE_ONCE(ct->mark, MDDP_ACCEPT_MARK);
	/* A client TTL other than 64 stays on the CPU path, where tc sets 64. */
	client_ttl = 127;
	if (mock_forward(ct, STAMP, IP_CT_ESTABLISHED, lan, wan, false, false) ||
	    learns != before) {
		client_ttl = MDDP_LEARN_TTL;
		pr_err("M3_MDDP: TTL normalisation exclusion failed\n");
		goto done;
	}
	client_ttl = MDDP_LEARN_TTL;

	if (mock_forward(ct, STAMP, IP_CT_ESTABLISHED, lan, wan, false, false) ||
	    mock_forward(ct, STAMP, IP_CT_ESTABLISHED, lan, wan, false, false) ||
	    learns != before + 1 || faults) {
		pr_err("M3_MDDP: established admission or tag validation failed (learns=%u expected=%u faults=%u)\n",
		       learns, before + 1, faults);
		goto done;
	}
	ret = 0;
	pr_info("M3_MDDP: %s learned one admitted established SNAT flow; new, denied, WAN-origin, forged-mark, wg0, flowtable, unselected and TTL-127 cases skipped\n",
		proto == IPPROTO_TCP ? "TCP" : "UDP");
done:
	/* This synthetic entry never belonged to the NAT by-source hash. */
	clear_bit(IPS_SRC_NAT_DONE_BIT, &ct->status);
	nf_ct_put(ct);
	return ret;
}

static int test_arm(const char *s, const struct kernel_param *kp)
{
	bool armed;
	int ret = kstrtobool(s, &armed);

	return ret ?: mddp_test_set_policy(armed);
}
static const struct kernel_param_ops test_arm_ops = { .set = test_arm };
module_param_cb(arm, &test_arm_ops, NULL, 0200);

static int test_run(const char *s, const struct kernel_param *kp)
{
	int ret;

	if (!READ_ONCE(active) || !wifi.get_mddp_feature ||
	    !(wifi.get_mddp_feature() & MDDP_FEATURE_MDDP_WH))
		return -ENODEV;

	ret = run_proto(IPPROTO_TCP);
	if (!ret)
		ret = run_proto(IPPROTO_UDP);
	return ret;
}
static const struct kernel_param_ops test_run_ops = { .set = test_run };
module_param_cb(run, &test_run_ops, NULL, 0200);

static int __init mock_init(void)
{
	struct neighbour *neigh;
	__be32 address = PRIVATE_ADDR;
	int ret;

	wan = mock_link("ccmni0");
	lan = mock_link("ap0");
	vpn = mock_link("wg0");
	if (IS_ERR(wan) || IS_ERR(lan) || IS_ERR(vpn)) {
		ret = -ENODEV;
		goto links;
	}
	neigh = neigh_create(&arp_tbl, &address, lan);
	if (IS_ERR(neigh)) {
		ret = PTR_ERR(neigh);
		goto links;
	}
	ret = neigh_update(neigh, station_mac, NUD_PERMANENT,
			   NEIGH_UPDATE_F_OVERRIDE | NEIGH_UPDATE_F_ADMIN, 0);
	neigh_release(neigh);
	if (ret) {
		pr_err("M3_MDDP: client neighbour entry failed (%d)\n", ret);
		goto links;
	}

	ret = nf_register_net_hooks(&init_net, mock_hooks, ARRAY_SIZE(mock_hooks));
	if (ret)
		goto links;
	ret = mddp_drv_attach(&wifi_conf, &wifi_handle);
	if (ret)
		goto hooks;
	ret = mddp_transport_register(&mock_ops, NULL);
	if (!ret)
		return 0;
	pr_err("M3_MDDP: synthetic transport registration failed (%d)\n", ret);
	mddp_drv_detach(&wifi_conf, &wifi_handle);
hooks:
	nf_unregister_net_hooks(&init_net, mock_hooks, ARRAY_SIZE(mock_hooks));
links:
	mock_unlink(vpn);
	mock_unlink(lan);
	mock_unlink(wan);
	return ret;
}

static void __exit mock_exit(void)
{
	mddp_transport_unregister(&mock_ops);
	mddp_drv_detach(&wifi_conf, &wifi_handle);
	nf_unregister_net_hooks(&init_net, mock_hooks, ARRAY_SIZE(mock_hooks));
	mock_unlink(vpn);
	mock_unlink(lan);
	mock_unlink(wan);
}

module_init(mock_init);
module_exit(mock_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Synthetic MDDP modem transport, netfilter and conntrack fixture");
