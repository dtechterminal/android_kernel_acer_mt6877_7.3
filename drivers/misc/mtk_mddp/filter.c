// SPDX-License-Identifier: GPL-2.0-only
/*
 * IPv4 learning for MediaTek MDDP. The v2 tag format comes from the
 * original MediaTek filter (Copyright (c) 2020 MediaTek Inc.).
 */
#include <linux/etherdevice.h>
#include <linux/hash.h>
#include <linux/ip.h>
#include <linux/jiffies.h>
#include <linux/netdevice.h>
#include <linux/netfilter_ipv4.h>
#include <linux/skbuff.h>
#include <linux/tcp.h>
#include <linux/udp.h>
#include <net/arp.h>
#include <net/dst.h>
#include <net/ip.h>
#include <net/netfilter/nf_conntrack.h>
#include <net/netfilter/nf_conntrack_helper.h>
#include <net/netfilter/nf_conntrack_zones.h>
#include <net/xfrm.h>

#include "internal.h"

struct mddp_path __rcu *mddp_active_path;

static bool mddp_packet_matches(struct sk_buff *skb, const struct nf_conn *ct,
				bool reply, struct iphdr *ip)
{
	const struct nf_conntrack_tuple *orig = &ct->tuplehash[IP_CT_DIR_ORIGINAL].tuple;
	const struct nf_conntrack_tuple *rev = &ct->tuplehash[IP_CT_DIR_REPLY].tuple;
	struct {
		__be16 src;
		__be16 dst;
	} port_buf, *ports;
	int offset = skb_network_offset(skb);
	unsigned int len;
	struct iphdr *header;

	if (offset < 0 || skb->protocol != htons(ETH_P_IP) ||
	    skb_is_gso(skb) || secpath_exists(skb) ||
	    (skb_dst(skb) && dst_xfrm(skb_dst(skb))))
		return false;

	header = skb_header_pointer(skb, offset, sizeof(*ip), ip);
	if (!header || header->version != 4 || header->ihl != 5 ||
	    ip_is_fragment(header) || header->protocol != orig->dst.protonum ||
	    (!reply && header->ttl != MDDP_LEARN_TTL))
		return false;
	*ip = *header;

	len = ntohs(ip->tot_len);
	if (len > skb->len - offset ||
	    len < sizeof(*ip) + (ip->protocol == IPPROTO_TCP ?
				sizeof(struct tcphdr) : sizeof(struct udphdr)))
		return false;

	ports = skb_header_pointer(skb, offset + sizeof(*ip), sizeof(port_buf), &port_buf);
	if (!ports)
		return false;

	if (ip->protocol == IPPROTO_TCP) {
		struct tcphdr tcp_buf, *tcp;

		tcp = skb_header_pointer(skb, offset + sizeof(*ip), sizeof(tcp_buf), &tcp_buf);
		if (!tcp || tcp->doff < 5 || len < sizeof(*ip) + tcp->doff * 4 ||
		    tcp->fin || tcp->rst || tcp->syn)
			return false;
	} else if (ports->src == htons(67) || ports->src == htons(68) ||
		   ports->dst == htons(67) || ports->dst == htons(68)) {
		return false;
	}

	if (reply)
		return ip->saddr == orig->dst.u3.ip && ip->daddr == orig->src.u3.ip &&
		       ports->src == orig->dst.u.all && ports->dst == orig->src.u.all;

	return ip->saddr == rev->dst.u3.ip && ip->daddr == orig->dst.u3.ip &&
	       ports->src == rev->dst.u.all && ports->dst == orig->dst.u.all;
}

static struct nf_conn *mddp_established(struct sk_buff *skb, bool reply)
{
	enum ip_conntrack_info info;
	struct nf_conn *ct = nf_ct_get(skb, &info);
	unsigned long status;
	u8 proto;

	if (!ct || info != (reply ? IP_CT_ESTABLISHED_REPLY : IP_CT_ESTABLISHED) ||
	    nf_ct_l3num(ct) != NFPROTO_IPV4 || nf_ct_zone(ct)->id != NF_CT_DEFAULT_ZONE_ID ||
	    !(READ_ONCE(ct->mark) & MDDP_ACCEPT_MARK))
		return NULL;

	status = READ_ONCE(ct->status);
	if ((status & (IPS_CONFIRMED | IPS_SEEN_REPLY | IPS_ASSURED | IPS_SRC_NAT |
		       IPS_SRC_NAT_DONE)) !=
	    (IPS_CONFIRMED | IPS_SEEN_REPLY | IPS_ASSURED | IPS_SRC_NAT | IPS_SRC_NAT_DONE) ||
	    status & (IPS_DYING | IPS_DST_NAT | IPS_EXPECTED | IPS_SEQ_ADJUST |
		      IPS_OFFLOAD | IPS_HW_OFFLOAD) || nfct_help(ct))
		return NULL;

	proto = nf_ct_protonum(ct);
	if (proto == IPPROTO_TCP &&
	    READ_ONCE(ct->proto.tcp.state) == TCP_CONNTRACK_ESTABLISHED)
		return ct;

	return proto == IPPROTO_UDP ? ct : NULL;
}

/*
 * Only a reply that reached this hook can witness forwarding in both
 * directions. Keep a bounded, per-activation cache of references so
 * recycled conntrack addresses cannot inherit an earlier decision.
 */
static bool mddp_witness(struct mddp_path *path, struct nf_conn *ct, bool reply)
{
	struct mddp_witness *entry = &path->witnesses[hash_ptr(ct, MDDP_WITNESS_BITS)];
	struct nf_conn *replace = NULL;
	bool learn = false;

	spin_lock_bh(&path->lock);
	if (reply && entry->ct != ct) {
		replace = entry->ct;
		nf_conntrack_get(&ct->ct_general);
		entry->ct = ct;
		entry->retry_at = jiffies;
	} else if (!reply && entry->ct == ct && time_after_eq(jiffies, entry->retry_at)) {
		entry->retry_at = jiffies + HZ;
		learn = true;
	}
	spin_unlock_bh(&path->lock);
	if (replace)
		nf_ct_put(replace);

	return learn;
}

static void mddp_submit(struct mddp_path *path, struct sk_buff *skb,
			const struct nf_conn *ct, const struct iphdr *ip)
{
	const struct nf_conntrack_tuple *orig = &ct->tuplehash[IP_CT_DIR_ORIGINAL].tuple;
	const struct nf_conntrack_tuple *rev = &ct->tuplehash[IP_CT_DIR_REPLY].tuple;
	struct mddp_v2_tag *tag;
	struct neighbour *neigh;
	struct sk_buff *learn;
	struct iphdr *fake;
	unsigned int len;
	int mtu = READ_ONCE(path->wan->mtu);
	u8 mac[ETH_ALEN];

	if (mtu < sizeof(struct mddp_v2_tag) + sizeof(struct iphdr) + sizeof(struct tcphdr))
		return;

	neigh = neigh_lookup(&arp_tbl, &orig->src.u3.ip, path->lan);
	if (!neigh)
		return;
	if (!(READ_ONCE(neigh->nud_state) & NUD_VALID)) {
		neigh_release(neigh);
		return;
	}
	neigh_ha_snapshot(mac, neigh, path->lan);
	neigh_release(neigh);
	if (!is_valid_ether_addr(mac))
		return;

	len = min_t(unsigned int, ntohs(ip->tot_len), mtu - sizeof(*tag));
	learn = alloc_skb(LL_MAX_HEADER + len + sizeof(*tag), GFP_ATOMIC);
	if (!learn)
		return;
	skb_reserve(learn, LL_MAX_HEADER);
	skb_reset_network_header(learn);
	skb_reset_mac_header(learn);
	if (skb_copy_bits(skb, skb_network_offset(skb), skb_put(learn, len), len))
		goto free;
	skb_set_transport_header(learn, sizeof(*fake));
	learn->protocol = htons(ETH_P_IP);

	fake = ip_hdr(learn);
	fake->saddr = orig->dst.u3.ip;
	fake->daddr = orig->src.u3.ip;
	fake->tot_len = htons(len);
	fake->check = 0;
	if (ip->protocol == IPPROTO_TCP) {
		struct tcphdr *tcp = tcp_hdr(learn);

		if (len < sizeof(*fake) + tcp->doff * 4)
			goto free;
		tcp->source = orig->dst.u.all;
		tcp->dest = orig->src.u.all;
	} else {
		struct udphdr *udp = udp_hdr(learn);

		udp->source = orig->dst.u.all;
		udp->dest = orig->src.u.all;
		udp->len = htons(len - sizeof(*fake));
	}

	tag = skb_put_zero(learn, sizeof(*tag));
	tag->guard = cpu_to_le16(MDDP_TAG_PATTERN);
	tag->version = MDDP_WIRE_VERSION;
	tag->length = sizeof(*tag);
	tag->kind = MDDP_TAG_FAKE_DL;
	tag->public_port = rev->dst.u.all;
	tag->public_addr = rev->dst.u3.ip;
	tag->lan_id = cpu_to_le32(MDDP_WIFI_NETIF_ID);
	tag->ext_type = MDDP_TAG_MAC;
	tag->ext_len = sizeof(*tag) - offsetof(struct mddp_v2_tag, ext_type);
	memcpy(tag->client_mac, mac, ETH_ALEN);
	if (!path->ops->learn(path->context, path->wan, learn))
		return;
free:
	kfree_skb(learn);
}

static unsigned int mddp_forward(void *priv, struct sk_buff *skb,
				 const struct nf_hook_state *state)
{
	if (rcu_access_pointer(mddp_active_path))
		skb->mark &= ~MDDP_ACCEPT_MARK;
	return NF_ACCEPT;
}

static unsigned int mddp_postrouting(void *priv, struct sk_buff *skb,
				     const struct nf_hook_state *state)
{
	struct mddp_path *path;
	struct nf_conn *ct;
	struct iphdr ip;
	bool reply;

	scoped_guard(rcu) {
		path = rcu_dereference(mddp_active_path);
		if (!path || !(skb->mark & MDDP_ACCEPT_MARK))
			return NF_ACCEPT;
		skb->mark &= ~MDDP_ACCEPT_MARK;
		if (state->out == path->wan && skb->skb_iif == path->lan->ifindex)
			reply = false;
		else if (state->out == path->lan && skb->skb_iif == path->wan->ifindex)
			reply = true;
		else
			return NF_ACCEPT;

		ct = mddp_established(skb, reply);
		if (ct && mddp_packet_matches(skb, ct, reply, &ip) &&
		    mddp_witness(path, ct, reply))
			mddp_submit(path, skb, ct, &ip);
	}

	return NF_ACCEPT;
}

static const struct nf_hook_ops mddp_hooks[] = {
	{
		.hook = mddp_forward,
		.pf = NFPROTO_IPV4,
		.hooknum = NF_INET_FORWARD,
		.priority = NF_IP_PRI_FIRST,
	},
	{
		.hook = mddp_postrouting,
		.pf = NFPROTO_IPV4,
		.hooknum = NF_INET_POST_ROUTING,
		.priority = NF_IP_PRI_CONNTRACK_CONFIRM - 1,
	},
};

void mddp_filter_reset(struct mddp_path *path)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(path->witnesses); i++) {
		if (path->witnesses[i].ct) {
			nf_ct_put(path->witnesses[i].ct);
			path->witnesses[i].ct = NULL;
		}
	}
}

static bool mddp_hooks_registered;

/* Call with mddp_lock. The hooks exist only while a path is active (D69). */
int mddp_filter_attach(void)
{
	int ret;

	if (mddp_hooks_registered)
		return 0;
	ret = nf_register_net_hooks(&init_net, mddp_hooks, ARRAY_SIZE(mddp_hooks));
	mddp_hooks_registered = !ret;
	return ret;
}

void mddp_filter_detach(void)
{
	if (!mddp_hooks_registered)
		return;
	nf_unregister_net_hooks(&init_net, mddp_hooks, ARRAY_SIZE(mddp_hooks));
	mddp_hooks_registered = false;
}
