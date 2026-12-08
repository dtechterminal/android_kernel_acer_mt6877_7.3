/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_TPD_M3_H
#define _LINUX_TPD_M3_H

#include <linux/compiler.h>
#include <linux/types.h>

int tpd_device_init(void);
void tpd_device_exit(void);
int tpd_log_init(void);
void tpd_log_exit(void);

extern int tpd_v_magnify_x;
extern int tpd_v_magnify_y;
extern int tpd_type_cap;
extern int tpd_load_status;
void tpd_m3_set_resolution(u32 width, u32 height);

void MET_touch(int raw_x, int raw_y, int cal_x, int cal_y, int pressure,
	       int down);
void tpd_enable_em_log(int enable);
bool tpd_em_log_enabled(void);
void tpd_em_log_store(unsigned int x, unsigned int y, unsigned int pressure,
		      bool pressed);
void tpd_switch_single_mode(void);
void tpd_switch_multiple_mode(void);
void tpd_switch_sleep_mode(void);
void tpd_switch_normal_mode(void);

#ifdef CONFIG_AI_BSP_TOUCHSCREEN_AI_TP
extern int lcm_id;

static inline bool tpd_m3_panel_uses_low_id(void)
{
	return READ_ONCE(lcm_id) == 0;
}
#else
static inline bool tpd_m3_panel_uses_low_id(void)
{
	return false;
}
#endif

#endif
