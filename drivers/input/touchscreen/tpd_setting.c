// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek touch panel engineering settings on the Acer M3.
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/module.h>
#include <linux/tpd_m3.h>

static int tpd_calmat[8];
static int tpd_def_calmat[8];
static unsigned int tpd_calmat_size = ARRAY_SIZE(tpd_calmat);
static unsigned int tpd_def_calmat_size = ARRAY_SIZE(tpd_def_calmat);
module_param_array(tpd_calmat, int, &tpd_calmat_size, 0664);
module_param_array(tpd_def_calmat, int, &tpd_def_calmat_size, 0444);

int tpd_v_magnify_x = 10;
int tpd_v_magnify_y = 10;
module_param(tpd_v_magnify_x, int, 0664);
module_param(tpd_v_magnify_y, int, 0664);

int tpd_type_cap;
module_param(tpd_type_cap, int, 0444);

static int tpd_firmware_version[2];
static unsigned int tpd_firmware_version_size = ARRAY_SIZE(tpd_firmware_version);
module_param_array(tpd_firmware_version, int, &tpd_firmware_version_size, 0444);

static int tpd_mode;
static int tpd_mode_axis;
static int tpd_mode_min = 400;
static int tpd_mode_max = 800;
static int tpd_mode_keypad_tolerance = 480 * 480 / 1600;
module_param(tpd_mode, int, 0664);
module_param(tpd_mode_axis, int, 0664);
module_param(tpd_mode_min, int, 0664);
module_param(tpd_mode_max, int, 0664);
module_param(tpd_mode_keypad_tolerance, int, 0664);

static int tpd_em_debounce_time0 = 1;
static int tpd_em_debounce_time1 = 4;
static int tpd_em_debounce_time;
static int tpd_em_spl_num = 1;
static int tpd_em_pressure_threshold;
static int tpd_em_auto_time_interval = 10;
static int tpd_em_sample_cnt = 16;
static int tpd_em_asamp = 1;
module_param(tpd_em_debounce_time0, int, 0664);
module_param(tpd_em_debounce_time1, int, 0664);
module_param(tpd_em_debounce_time, int, 0664);
module_param(tpd_em_spl_num, int, 0664);
module_param(tpd_em_pressure_threshold, int, 0664);
module_param(tpd_em_auto_time_interval, int, 0664);
module_param(tpd_em_sample_cnt, int, 0664);
module_param(tpd_em_asamp, int, 0664);

int tpd_load_status;
module_param(tpd_load_status, int, 0664);

void tpd_m3_set_resolution(u32 width, u32 height)
{
	WRITE_ONCE(tpd_mode, 0);
	WRITE_ONCE(tpd_mode_axis, 0);
	WRITE_ONCE(tpd_mode_min, height / 2);
	WRITE_ONCE(tpd_mode_max, height);
	WRITE_ONCE(tpd_mode_keypad_tolerance, (u64)width * width / 1600);
}
