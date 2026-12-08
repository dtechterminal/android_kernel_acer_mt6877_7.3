/* SPDX-License-Identifier: GPL-2.0 */
/* MediaTek MDDP gen4m attach ABI. Copyright (c) 2020 MediaTek Inc. */
#ifndef _LINUX_MDDP_EXPORT_H
#define _LINUX_MDDP_EXPORT_H

#include <linux/mddp_wifi_def.h>

enum mddp_app_type_e {
	MDDP_APP_TYPE_RESERVED_1 = 0,
	MDDP_APP_TYPE_WH = 1,
	MDDP_APP_TYPE_CNT,
	MDDP_APP_TYPE_ALL = 0xff,
};

enum mddp_state_e {
	MDDP_STATE_UNINIT,
	MDDP_STATE_ENABLING,
	MDDP_STATE_DEACTIVATED,
	MDDP_STATE_ACTIVATING,
	MDDP_STATE_ACTIVATED,
	MDDP_STATE_DEACTIVATING,
	MDDP_STATE_DISABLING,
	MDDP_STATE_DISABLED,
};

struct mddp_drv_conf_t {
	enum mddp_app_type_e app_type;
};

struct mddp_drv_handle_t {
	int (*change_state)(enum mddp_state_e state, void *buf, u32 *buf_len);
	struct mddpw_drv_handle_t *wifi_handle;
};

int mddp_drv_attach(struct mddp_drv_conf_t *conf, struct mddp_drv_handle_t *handle);
void mddp_drv_detach(struct mddp_drv_conf_t *conf, struct mddp_drv_handle_t *handle);

#endif
