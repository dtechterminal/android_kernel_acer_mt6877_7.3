// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MDDP control and Wi-Fi attach. Wire layouts and HIDL event mapping
 * derive from the MediaTek 4.19 driver (Copyright (c) 2020 MediaTek Inc.).
 */
#include <linux/capability.h>
#include <linux/ctype.h>
#include <linux/fs.h>
#include <linux/if_arp.h>
#include <linux/kfifo.h>
#include <linux/mddp_export.h>
#include <linux/miscdevice.h>
#include <linux/netdevice.h>
#include <linux/nsproxy.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <net/rtnetlink.h>

#include "internal.h"

#define MDDP_IPC_HEADER offsetof(struct mddp_ipc_frame, payload)
#define MDDP_LEGACY_SMEM_ENTRIES 5
#define MDDP_STATS_WORDS (sizeof(struct mddp_u_data_stats_t) / sizeof(u64))
#define WIFI_EXT_OFFSET sizeof(struct mddpw_net_stat_t)
#define WIFI_SYS_OFFSET (WIFI_EXT_OFFSET + sizeof(struct mddpw_net_stat_ext_t))
#define WIFI_REGION_SIZE (WIFI_SYS_OFFSET + sizeof(struct mddpw_sys_stat_t))

struct mddp_event {
	u16 mcode;
	u16 status;
	u32 app_type;
	u32 msg;
	u32 data_len;
	u8 data[sizeof(struct mddp_ct_nat_table_t)];
};

struct mddp_backend {
	const struct mddp_transport_ops *ops;
	void *context;
	void *wifi;
};

struct mddp_quota {
	__le32 command;
	__le32 transaction;
	__le32 status;
	__le64 limit;
	u8 id;
	u8 reserved[3];
} __packed;

struct mddp_quota_v2 {
	__le32 command;
	__le32 transaction;
	__le32 status;
	__le64 limit;
	__le64 warning;
	u8 id;
	u8 reserved[3];
} __packed;

static DEFINE_MUTEX(mddp_lock);
static DECLARE_WAIT_QUEUE_HEAD(event_wait);
static DEFINE_KFIFO(events, struct mddp_event, 64);
static struct mddp_backend backend;
static struct mddp_backend __rcu *wifi_backend;
static struct mddp_drv_handle_t *wifi_driver;
static struct mddp_path path;
static enum mddp_state_e state = MDDP_STATE_DISABLED;
static u32 features;
static u32 quota_transaction;
static u64 stats_previous[MDDP_STATS_WORDS];
static u8 wan_index;
static bool opened;
static bool policy_armed;

static void mddp_event(u32 app, u32 msg, u16 status, const void *data, u32 len)
{
	struct mddp_event event = {
		.mcode = MDDP_CTRL_MSG_MCODE,
		.status = status,
		.app_type = app,
		.msg = msg,
		.data_len = len,
	};

	if (!opened)
		return;
	if (len)
		memcpy(event.data, data, len);
	if (kfifo_is_full(&events))
		kfifo_skip(&events);
	kfifo_put(&events, event);
	wake_up_interruptible(&event_wait);
}

static void mddp_state(enum mddp_state_e next)
{
	state = next;
	if (wifi_driver && wifi_driver->change_state)
		wifi_driver->change_state(next, NULL, NULL);
}

static bool mddp_frame_valid(const struct mddp_ipc_frame *msg, size_t wire_len)
{
	return wire_len >= MDDP_IPC_HEADER && wire_len <= sizeof(*msg) &&
	       le32_to_cpu(msg->length) == wire_len - MDDP_IPC_HEADER;
}

static int mddp_xfer(u32 user, u32 id, const void *buf, size_t len,
		     u32 expected, void *reply, size_t expected_len)
{
	struct mddp_ipc_frame request = {
		.user = cpu_to_le32(user),
		.id = cpu_to_le32(id),
		.length = cpu_to_le32(len),
	};
	struct mddp_ipc_frame response = {};
	int ret;

	if (!backend.ops)
		return -ENODEV;
	if (len > sizeof(request.payload))
		return -EMSGSIZE;
	if (len)
		memcpy(request.payload, buf, len);

	ret = backend.ops->transact(backend.context, &request, MDDP_IPC_HEADER + len,
				   expected, reply ? &response : NULL);
	if (ret < 0 || !reply)
		return ret < 0 ? ret : 0;
	if (!mddp_frame_valid(&response, ret) || le32_to_cpu(response.id) != expected ||
	    le32_to_cpu(response.user) != user || le32_to_cpu(response.length) != expected_len)
		return -EPROTO;

	memcpy(reply, response.payload, expected_len);
	return 0;
}

static int mddp_wfpm(u32 req, u32 rsp, const void *data, size_t len)
{
	struct wfpm_md_fast_path_common_rsp_t response;
	int ret = mddp_xfer(MDDP_IPC_WFPM, req, data, len, rsp, &response, sizeof(response));

	if (ret)
		return ret;
	if (response.mode != WFPM_FUNC_MODE_TETHER || !response.result)
		return -EIO;
	if (req == MDDP_WFPM_ENABLE_REQ &&
	    response.reserved[0] != MDDP_WIRE_VERSION)
		return -EPROTONOSUPPORT;
	return 0;
}

/* Call with mddp_lock. Withdraw admission before doing any sleeping operation. */
static void mddp_quiesce(void)
{
	RCU_INIT_POINTER(mddp_active_path, NULL);
	synchronize_net();
	mddp_filter_detach();
	if (backend.ops)
		backend.ops->quiesce(backend.context);
	mddp_filter_reset(&path);
	if (path.lan)
		dev_put(path.lan);
	if (path.wan)
		dev_put(path.wan);
	path.lan = NULL;
	path.wan = NULL;
}

static void mddp_deactivate(bool notify)
{
	const struct wfpm_md_fast_path_common_req_t req = {};
	u32 reserved = 0;

	if (state != MDDP_STATE_ACTIVATED)
		return;
	mddp_state(MDDP_STATE_DEACTIVATING);
	mddp_quiesce();
	mddp_wfpm(MDDP_WFPM_DEACT_REQ, MDDP_WFPM_DEACT_RSP, &req, sizeof(req));
	mddp_state(MDDP_STATE_DEACTIVATED);
	if (notify)
		mddp_event(MDDP_APP_TYPE_WH, MDDP_CMCMD_DEACT_RSP,
			   MDDP_DEV_EVT_STOPPED_UNSUPPORTED, &reserved, sizeof(reserved));
}

static void mddp_disable(void)
{
	const struct wfpm_md_fast_path_common_req_t req = {};

	mddp_deactivate(false);
	if (state == MDDP_STATE_DEACTIVATED) {
		mddp_state(MDDP_STATE_DISABLING);
		mddp_wfpm(MDDP_WFPM_DISABLE_REQ, MDDP_WFPM_DISABLE_RSP, &req, sizeof(req));
	}
	WRITE_ONCE(features, 0);
	mddp_state(MDDP_STATE_DISABLED);
}

static void mddp_enable(void)
{
	const struct {
		u8 mode;
		u8 version;
		__le16 count;
		struct wfpm_smem_info_t regions[MDDP_LEGACY_SMEM_ENTRIES];
	} req = {
		.mode = WFPM_FUNC_MODE_TETHER,
		.version = MDDP_WIRE_VERSION,
		.count = cpu_to_le16(MDDP_LEGACY_SMEM_ENTRIES),
		.regions = {
			{ 0, 0, WFPM_SM_E_ATTRI_WO, 0, 0 },
			{ 1, 0, WFPM_SM_E_ATTRI_RO, 0, 0 },
			{ 2, 0, WFPM_SM_E_ATTRI_RO, 0, sizeof(struct mddpw_net_stat_t) },
			{ 3, 0, WFPM_SM_E_ATTRI_RO, WIFI_EXT_OFFSET,
			  sizeof(struct mddpw_net_stat_ext_t) },
			{ 4, 0, WFPM_SM_E_ATTRI_RW, WIFI_SYS_OFFSET,
			  sizeof(struct mddpw_sys_stat_t) },
		},
	};
	u16 status = MDDP_DEV_EVT_STOPPED_ERROR;
	__le32 negotiated;
	u32 reserved = 0;

	if (state == MDDP_STATE_DEACTIVATED || state == MDDP_STATE_ACTIVATED) {
		status = MDDP_DEV_EVT_SUPPORT_AVAILABLE;
	} else if (policy_armed && backend.ops && wifi_driver) {
		mddp_state(MDDP_STATE_ENABLING);
		if (!mddp_xfer(MDDP_IPC_MDFPM, MDDP_MDFPM_FEATURE_REQ, NULL, 0,
			       MDDP_MDFPM_FEATURE_RSP, &negotiated, sizeof(negotiated)) &&
		    (le32_to_cpu(negotiated) & MDDP_FEATURE_MCIF_WIFI) &&
		    !mddp_wfpm(MDDP_WFPM_ENABLE_REQ, MDDP_WFPM_ENABLE_RSP, &req, sizeof(req))) {
			WRITE_ONCE(features, MDDP_FEATURE_MCIF_WIFI | MDDP_FEATURE_MDDP_WH);
			mddp_state(MDDP_STATE_DEACTIVATED);
			status = MDDP_DEV_EVT_SUPPORT_AVAILABLE;
		} else {
			backend.ops->quiesce(backend.context);
			mddp_state(MDDP_STATE_DISABLED);
		}
	}
	mddp_event(MDDP_APP_TYPE_WH, MDDP_CMCMD_ENABLE_RSP, status, &reserved, sizeof(reserved));
}

static int mddp_wan_index(const char name[IFNAMSIZ])
{
	unsigned int index;
	size_t len = strnlen(name, IFNAMSIZ);

	if (len < 6 || len > 7 || strncmp(name, "ccmni", 5) ||
	    !isdigit(name[5]) || (len == 7 && (!isdigit(name[6]) || name[5] == '0')) ||
	    kstrtouint(name + 5, 10, &index) || index > 31)
		return -EINVAL;
	return index;
}

static int mddp_activate(const struct mddp_dev_req_act_t *req)
{
	const struct wfpm_activate_md_func_req_t act = {};
	u32 reserved = 0;
	int index, ret;

	index = mddp_wan_index(req->ul_dev_name);
	if (index < 0 || !memchr(req->dl_dev_name, 0, IFNAMSIZ) ||
	    !req->dl_dev_name[0] || !strncmp(req->dl_dev_name, "wg", 2))
		return -EINVAL;

	if (state != MDDP_STATE_DEACTIVATED || !policy_armed || !wifi_driver)
		return -EOPNOTSUPP;

	path.wan = dev_get_by_name(&init_net, req->ul_dev_name);
	path.lan = dev_get_by_name(&init_net, req->dl_dev_name);
	if (!path.wan || !path.lan || path.wan == path.lan ||
	    !netif_running(path.wan) || !netif_running(path.lan) ||
	    path.lan->type != ARPHRD_ETHER ||
	    (path.lan->rtnl_link_ops && !strcmp(path.lan->rtnl_link_ops->kind, "wireguard"))) {
		ret = -ENODEV;
		goto fail;
	}

	ret = backend.ops->bind(backend.context, path.wan, path.lan);
	if (ret)
		goto fail;
	ret = mddp_filter_attach();
	if (ret)
		goto fail;

	mddp_state(MDDP_STATE_ACTIVATING);
	ret = mddp_wfpm(MDDP_WFPM_ACT_REQ, MDDP_WFPM_ACT_RSP, &act, sizeof(act));
	if (ret)
		goto fail;

	path.ops = backend.ops;
	path.context = backend.context;
	wan_index = index;
	memset(stats_previous, 0, sizeof(stats_previous));
	rcu_assign_pointer(mddp_active_path, &path);
	mddp_state(MDDP_STATE_ACTIVATED);
	mddp_event(MDDP_APP_TYPE_WH, MDDP_CMCMD_ACT_RSP, MDDP_DEV_EVT_STARTED,
		   &reserved, sizeof(reserved));
	return 0;

fail:
	mddp_quiesce();
	mddp_state(MDDP_STATE_DEACTIVATED);
	mddp_event(MDDP_APP_TYPE_WH, MDDP_CMCMD_ACT_RSP, MDDP_DEV_EVT_STOPPED_ERROR,
		   &reserved, sizeof(reserved));
	return ret;
}

static int mddp_set_quota(const struct mddp_dev_req_set_warning_and_data_limit_t *data,
			  bool warning)
{
	int id = mddp_wan_index(data->ul_dev_name);

	if (id < 0)
		return id;
	if (!backend.ops || state == MDDP_STATE_DISABLED)
		return -ENODEV;

	if (warning) {
		const struct mddp_quota_v2 quota = {
			.command = cpu_to_le32(5),
			.transaction = cpu_to_le32(quota_transaction++),
			.limit = cpu_to_le64(data->limit_size),
			.warning = cpu_to_le64(data->warning_size),
			.id = id,
		};

		return mddp_xfer(MDDP_IPC_DPFM, MDDP_DPFM_USAGE, &quota, sizeof(quota),
				 MDDP_IPC_NO_REPLY, NULL, 0);
	} else {
		const struct mddp_quota quota = {
			.command = cpu_to_le32(2),
			.transaction = cpu_to_le32(quota_transaction++),
			.limit = cpu_to_le64(data->limit_size),
			.id = id,
		};

		return mddp_xfer(MDDP_IPC_DPFM, MDDP_DPFM_USAGE, &quota, sizeof(quota),
				 MDDP_IPC_NO_REPLY, NULL, 0);
	}
}

static int mddp_stats(void __user *user)
{
	struct {
		u16 mcode;
		u16 status;
		u32 app_type;
		u32 msg;
		u32 data_len;
		u64 stats[MDDP_STATS_WORDS];
	} rsp = {
		.mcode = MDDP_CTRL_MSG_MCODE,
		.app_type = MDDP_APP_TYPE_ALL,
		.msg = MDDP_CMCMD_GET_OFFLOAD_STATS_REQ,
	};
	__le64 samples[MDDP_STATS_WORDS];
	unsigned int i;

	if (backend.ops && state >= MDDP_STATE_DEACTIVATED && state <= MDDP_STATE_ACTIVATED &&
	    !backend.ops->read_stats(backend.context, wan_index, samples, sizeof(samples))) {
		rsp.data_len = sizeof(rsp.stats);
		for (i = 0; i < ARRAY_SIZE(samples); i++) {
			u64 sample = le64_to_cpu(samples[i]);

			rsp.stats[i] = sample >= stats_previous[i] ? sample - stats_previous[i] : 0;
		}
	}
	if (copy_to_user(user, &rsp, offsetof(typeof(rsp), stats) + rsp.data_len))
		return -EFAULT;
	if (rsp.data_len) {
		for (i = 0; i < ARRAY_SIZE(samples); i++)
			stats_previous[i] = le64_to_cpu(samples[i]);
	}
	return 0;
}

static long mddp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *user = (void __user *)arg;
	struct mddp_dev_req_common_t req;
	union {
		struct mddp_dev_req_act_t act;
		struct mddp_dev_req_set_warning_and_data_limit_t quota;
		struct mddp_dev_req_set_ct_value_t ct;
		u32 reserved;
	} data = {};
	static const u8 lengths[] = {
		[MDDP_CMCMD_ACT_REQ] = sizeof(data.act),
		[MDDP_CMCMD_SET_CT_VALUE_REQ] = sizeof(data.ct),
		[MDDP_CMCMD_SET_DATA_LIMIT_REQ] = sizeof(struct mddp_dev_req_set_data_limit_t),
		[MDDP_CMCMD_SET_WARNING_AND_DATA_LIMIT_REQ] = sizeof(data.quota),
	};
	bool hotspot;

	/* The stock handler dispatches by the payload message ID, not cmd. */
	if (copy_from_user(&req, user, sizeof(req)))
		return -EFAULT;
	if (req.mcode != MDDP_CTRL_MSG_MCODE || req.msg >= ARRAY_SIZE(lengths))
		return -EINVAL;
	hotspot = req.msg == MDDP_CMCMD_ACT_REQ || req.msg == MDDP_CMCMD_DEACT_REQ;
	if (req.app_type != (hotspot ? MDDP_APP_TYPE_WH : MDDP_APP_TYPE_ALL))
		return -EINVAL;
	if (req.data_len != lengths[req.msg] &&
	    (lengths[req.msg] || req.data_len != sizeof(data.reserved) ||
	     req.msg == MDDP_CMCMD_GET_OFFLOAD_STATS_REQ))
		return -EINVAL;
	if (req.data_len && copy_from_user(&data, user + sizeof(req), req.data_len))
		return -EFAULT;

	guard(mutex)(&mddp_lock);
	switch (req.msg) {
	case MDDP_CMCMD_ENABLE_REQ:
		mddp_enable();
		return 0;
	case MDDP_CMCMD_DISABLE_REQ:
		mddp_disable();
		return 0;
	case MDDP_CMCMD_ACT_REQ:
		return mddp_activate(&data.act);
	case MDDP_CMCMD_DEACT_REQ:
		mddp_deactivate(true);
		return 0;
	case MDDP_CMCMD_GET_OFFLOAD_STATS_REQ:
		return mddp_stats(user);
	case MDDP_CMCMD_SET_DATA_LIMIT_REQ:
		return mddp_set_quota(&data.quota, false);
	case MDDP_CMCMD_SET_WARNING_AND_DATA_LIMIT_REQ:
		return mddp_set_quota(&data.quota, true);
	case MDDP_CMCMD_SET_CT_VALUE_REQ: {
		__le32 timeouts[] = {cpu_to_le32(data.ct.udp_ct_timeout),
				     cpu_to_le32(data.ct.tcp_ct_timeout), 0};
		u8 reply[12];
		int ret;

		if (state == MDDP_STATE_DISABLED)
			return -ENODEV;
		ret = mddp_xfer(MDDP_IPC_DPFM, MDDP_DPFM_CT_REQ, timeouts, sizeof(timeouts),
				MDDP_DPFM_CT_RSP, reply, sizeof(reply));
		return ret ?: (reply[8] ? 0 : -EIO);
	}
	}
	return -EINVAL;
}

static int mddp_open(struct inode *inode, struct file *file)
{
	if (current->nsproxy->net_ns != &init_net || !capable(CAP_NET_ADMIN))
		return -EPERM;
	guard(mutex)(&mddp_lock);
	if (opened)
		return -EBUSY;
	kfifo_reset(&events);
	opened = true;
	/*
	 * D71: the single owner (dtt-netd, SELinux dtt_mddp_device) arms the
	 * policy by opening the device; release disarms it. Learning still
	 * needs dtt-netd's fast-path conntrack mark and post-verdict stamp.
	 * The synthetic test build arms only through its module parameter.
	 */
	if (!IS_ENABLED(CONFIG_MTK_MDDP_TEST))
		WRITE_ONCE(policy_armed, true);
	return nonseekable_open(inode, file);
}

static int mddp_release(struct inode *inode, struct file *file)
{
	guard(mutex)(&mddp_lock);
	WRITE_ONCE(policy_armed, false);
	mddp_disable();
	opened = false;
	kfifo_reset(&events);
	return 0;
}

static ssize_t mddp_read(struct file *file, char __user *user, size_t count, loff_t *pos)
{
	struct mddp_event event;
	size_t len;
	int ret;

	if (!count)
		return 0;
	for (;;) {
		scoped_guard(mutex, &mddp_lock) {
			if (kfifo_peek(&events, &event)) {
				len = offsetof(struct mddp_event, data) + event.data_len;
				if (count < len)
					return -ENOBUFS;
				if (copy_to_user(user, &event, len))
					return -EFAULT;
				kfifo_skip(&events);
				return len;
			}
		}
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(event_wait, !kfifo_is_empty(&events));
		if (ret)
			return ret;
	}
}

static ssize_t mddp_write(struct file *file, const char __user *user, size_t count, loff_t *pos)
{
	return count;
}

static __poll_t mddp_poll(struct file *file, poll_table *wait)
{
	poll_wait(file, &event_wait, wait);
	return kfifo_is_empty(&events) ? 0 : EPOLLIN | EPOLLRDNORM;
}

#if IS_ENABLED(CONFIG_MTK_MDDP_TEST)
int mddp_test_set_policy(bool armed)
{
	guard(mutex)(&mddp_lock);
	if (armed && !backend.ops)
		return -ENODEV;
	policy_armed = armed;
	if (!armed) {
		mddp_deactivate(true);
		mddp_disable();
	}
	return 0;
}
EXPORT_SYMBOL_GPL(mddp_test_set_policy);
#endif

static const struct file_operations mddp_fops = {
	.owner = THIS_MODULE,
	.open = mddp_open,
	.release = mddp_release,
	.read = mddp_read,
	.write = mddp_write,
	.poll = mddp_poll,
	.unlocked_ioctl = mddp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice mddp_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "mddp",
	.fops = &mddp_fops,
	.mode = 0600,
};

static int mddp_netdev_event(struct notifier_block *nb, unsigned long event, void *info)
{
	struct net_device *dev = netdev_notifier_info_to_dev(info);

	switch (event) {
	case NETDEV_DOWN:
	case NETDEV_UNREGISTER:
	case NETDEV_CHANGENAME:
	case NETDEV_CHANGEMTU:
	case NETDEV_CHANGEADDR:
	case NETDEV_CHANGEUPPER:
		guard(mutex)(&mddp_lock);
		if (dev == path.lan || dev == path.wan) {
			WRITE_ONCE(policy_armed, false);
			mddp_deactivate(true);
			mddp_disable();
		}
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block mddp_netdev_nb = { .notifier_call = mddp_netdev_event };

int mddp_transport_register(const struct mddp_transport_ops *ops, void *context)
{
	void *memory;
	size_t size;

	if (!ops || !ops->transact || !ops->send_async || !ops->bind ||
	    !ops->learn || !ops->quiesce || !ops->wifi_region || !ops->read_stats)
		return -EINVAL;
	guard(mutex)(&mddp_lock);
	if (backend.ops)
		return -EBUSY;
	memory = ops->wifi_region(context, &size);
	if (!memory || size < WIFI_REGION_SIZE || !IS_ALIGNED((unsigned long)memory, 8))
		return -EINVAL;

	ops->quiesce(context);
	backend.ops = ops;
	backend.context = context;
	backend.wifi = memory;
	rcu_assign_pointer(wifi_backend, &backend);
	return 0;
}
#if IS_ENABLED(CONFIG_MTK_MDDP_TEST)
EXPORT_SYMBOL_GPL(mddp_transport_register);
#endif

void mddp_transport_unregister(const struct mddp_transport_ops *ops)
{
	guard(mutex)(&mddp_lock);
	if (!ops || ops != backend.ops)
		return;

	WRITE_ONCE(policy_armed, false);
	mddp_deactivate(true);
	mddp_disable();
	RCU_INIT_POINTER(wifi_backend, NULL);
	synchronize_rcu();
	memset(&backend, 0, sizeof(backend));
}
#if IS_ENABLED(CONFIG_MTK_MDDP_TEST)
EXPORT_SYMBOL_GPL(mddp_transport_unregister);
#endif

int mddp_transport_notify(const struct mddp_transport_ops *ops,
			  const struct mddp_ipc_frame *msg, size_t wire_len)
{
	u32 id, user, len;

	if (!msg || !mddp_frame_valid(msg, wire_len))
		return -EINVAL;
	guard(mutex)(&mddp_lock);
	if (!ops || backend.ops != ops)
		return -ENODEV;
	id = le32_to_cpu(msg->id);
	user = le32_to_cpu(msg->user);
	len = le32_to_cpu(msg->length);
	switch (id) {
	case MDDP_DPFM_USAGE: {
		const struct mddp_quota *quota = (const void *)msg->payload;

		if (user != MDDP_IPC_DPFM || len != sizeof(*quota))
			return -EPROTO;
		if (le32_to_cpu(quota->command) == 3) {
			mddp_deactivate(false);
			mddp_event(MDDP_APP_TYPE_ALL, MDDP_CMCMD_LIMIT_IND,
				   MDDP_DEV_EVT_STOPPED_LIMIT_REACHED, NULL, 0);
		} else if (le32_to_cpu(quota->command) == 6) {
			mddp_event(MDDP_APP_TYPE_ALL, MDDP_CMCMD_WARNING_IND,
				   MDDP_DEV_EVT_WARNING_REACHED, NULL, 0);
		} else {
			return -EOPNOTSUPP;
		}
		break;
	}
	case MDDP_DPFM_CT_IND: {
		const struct mddp_ct_nat_table_t *items = (const void *)(msg->payload + 4);
		unsigned int count, i;

		if (user != MDDP_IPC_DPFM || len < 4)
			return -EPROTO;
		count = get_unaligned_le16(msg->payload);
		if (count > 64 || count * sizeof(*items) != len - 4)
			return -EPROTO;
		for (i = 0; i < count; i++)
			mddp_event(MDDP_APP_TYPE_ALL, MDDP_CMCMD_CT_IND,
				   MDDP_DEV_EVT_CONNECT_UPDATE, &items[i], sizeof(*items));
		break;
	}
	case MDDP_WFPM_MD_NOTIFY: {
		struct mddpw_md_notify_info_t *notify = (void *)msg->payload;
		int (*callback)(struct mddpw_md_notify_info_t *info);

		if (user != MDDP_IPC_WFPM || len < sizeof(*notify) ||
		    notify->buf_len != len - sizeof(*notify))
			return -EPROTO;
		if (wifi_driver) {
			callback = READ_ONCE(wifi_driver->wifi_handle->notify_md_info);
			if (callback)
				return callback(notify);
		}
		break;
	}
	case MDDP_WFPM_RESET:
	case MDDP_WFPM_DEACT_IND:
		if (user != MDDP_IPC_WFPM || len > sizeof(struct wfpm_md_fast_path_common_rsp_t))
			return -EPROTO;
		WRITE_ONCE(policy_armed, false);
		mddp_quiesce();
		WRITE_ONCE(features, 0);
		mddp_state(MDDP_STATE_DISABLED);
		mddp_event(MDDP_APP_TYPE_WH, MDDP_CMCMD_DEACT_RSP,
			   MDDP_DEV_EVT_STOPPED_UNSUPPORTED, &((u32){0}), sizeof(u32));
		break;
	case MDDP_MDFPM_SUSPEND:
	case MDDP_MDFPM_RESUME:
		if (user != MDDP_IPC_MDFPM || len)
			return -EPROTO;
		/* A new HAL activation is required after modem suspension. */
		if (id == MDDP_MDFPM_SUSPEND)
			mddp_deactivate(true);
		return mddp_xfer(user, id + 1, NULL, 0, MDDP_IPC_NO_REPLY, NULL, 0);
	default:
		return -EOPNOTSUPP;
	}
	return 0;
}
#if IS_ENABLED(CONFIG_MTK_MDDP_TEST)
EXPORT_SYMBOL_GPL(mddp_transport_notify);
#endif

static int mddp_wifi_send(u32 id, const void *data, size_t len)
{
	struct mddp_ipc_frame msg = {
		.user = cpu_to_le32(MDDP_IPC_WFPM),
		.id = cpu_to_le32(id),
		.length = cpu_to_le32(len),
	};
	const struct mddp_backend *b;

	if (len > sizeof(msg.payload))
		return -EMSGSIZE;
	memcpy(msg.payload, data, len);
	guard(rcu)();
	b = rcu_dereference(wifi_backend);
	if (!b || !READ_ONCE(features))
		return -ENODEV;
	return b->ops->send_async(b->context, &msg, MDDP_IPC_HEADER + len);
}

static int mddp_wifi_txd(struct mddpw_txd_t *txd)
{
	if (!txd)
		return -EINVAL;
	return mddp_wifi_send(MDDP_WFPM_TXD, txd, sizeof(*txd) + txd->txd_length);
}

static int mddp_wifi_notify(struct mddpw_drv_notify_info_t *info)
{
	if (!info)
		return -EINVAL;
	return mddp_wifi_send(MDDP_WFPM_WIFI_NOTIFY, info, sizeof(*info) + info->buf_len);
}

static int mddp_wifi_stats(struct mddpw_net_stat_ext_t *stats)
{
	const struct mddp_backend *b;

	if (!stats)
		return -EINVAL;
	guard(rcu)();
	b = rcu_dereference(wifi_backend);
	if (!b || !READ_ONCE(features))
		return -ENODEV;
	memcpy(stats, b->wifi + WIFI_EXT_OFFSET, sizeof(*stats));
	return 0;
}

static int mddp_wifi_sys(struct mddpw_sys_stat_t **stat)
{
	const struct mddp_backend *b;

	if (!stat)
		return -EINVAL;
	guard(rcu)();
	b = rcu_dereference(wifi_backend);
	*stat = NULL;
	if (!b || !READ_ONCE(features))
		return -ENODEV;
	*stat = b->wifi + WIFI_SYS_OFFSET;
	return 0;
}

static int mddp_wifi_features(void)
{
	return READ_ONCE(features);
}

static int mddp_wifi_legacy_stats(struct mddpw_net_stat_t *stats)
{
	const struct mddp_backend *b;
	static struct mddpw_net_stat_t previous;
	struct mddpw_net_stat_t sample;
	static DEFINE_SPINLOCK(lock);

	if (!stats)
		return -EINVAL;
	guard(rcu)();
	b = rcu_dereference(wifi_backend);
	if (!b || !READ_ONCE(features))
		return -ENODEV;
	guard(spinlock_bh)(&lock);
	memcpy(&sample, b->wifi, sizeof(sample));
#define MDDP_DELTA(field) (stats->field = sample.field >= previous.field ? \
						sample.field - previous.field : 0)
	MDDP_DELTA(tx_packets);
	MDDP_DELTA(rx_packets);
	MDDP_DELTA(tx_bytes);
	MDDP_DELTA(rx_bytes);
	MDDP_DELTA(tx_errors);
	MDDP_DELTA(rx_errors);
#undef MDDP_DELTA
	previous = sample;
	return 0;
}

int mddp_drv_attach(struct mddp_drv_conf_t *conf, struct mddp_drv_handle_t *handle)
{
	struct mddpw_drv_handle_t *wifi;

	if (!conf || conf->app_type != MDDP_APP_TYPE_WH || !handle || !handle->wifi_handle)
		return -EINVAL;
	guard(mutex)(&mddp_lock);
	if (wifi_driver && wifi_driver != handle)
		return -EBUSY;
	wifi = handle->wifi_handle;
	wifi->add_txd = mddp_wifi_txd;
	wifi->notify_drv_info = mddp_wifi_notify;
	wifi->get_net_stat = mddp_wifi_legacy_stats;
	wifi->get_net_stat_ext = mddp_wifi_stats;
	wifi->get_sys_stat = mddp_wifi_sys;
	wifi->get_mddp_feature = mddp_wifi_features;
	wifi->get_ap_rx_reorder_buf = NULL;
	wifi->get_md_rx_reorder_buf = NULL;
	wifi->get_mddp_featset = NULL;
	wifi->get_lls_stat = NULL;
	wifi_driver = handle;
	return 0;
}
EXPORT_SYMBOL(mddp_drv_attach);

void mddp_drv_detach(struct mddp_drv_conf_t *conf, struct mddp_drv_handle_t *handle)
{
	struct mddpw_drv_handle_t *wifi;

	guard(mutex)(&mddp_lock);
	if (!conf || conf->app_type != MDDP_APP_TYPE_WH || !handle || wifi_driver != handle)
		return;
	WRITE_ONCE(policy_armed, false);
	mddp_deactivate(true);
	mddp_disable();
	wifi = handle->wifi_handle;
	wifi->add_txd = NULL;
	wifi->notify_drv_info = NULL;
	wifi->get_net_stat = NULL;
	wifi->get_net_stat_ext = NULL;
	wifi->get_sys_stat = NULL;
	wifi->get_mddp_feature = NULL;
	wifi_driver = NULL;
}
EXPORT_SYMBOL(mddp_drv_detach);

static int __init mddp_init(void)
{
	int ret;

	spin_lock_init(&path.lock);
	ret = register_netdevice_notifier(&mddp_netdev_nb);
	if (ret)
		return ret;
	ret = misc_register(&mddp_dev);
	if (ret)
		unregister_netdevice_notifier(&mddp_netdev_nb);
	return ret;
}

static void __exit mddp_exit(void)
{
	misc_deregister(&mddp_dev);
	unregister_netdevice_notifier(&mddp_netdev_nb);
}
module_init(mddp_init);
module_exit(mddp_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek modem direct path control and IPv4 flow admission");
