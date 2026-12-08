# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(src)/include -I$(src)/ccci_util -I$(src)/ccmni \
	-I$(src)/eccci -I$(src)/eccci/inc -I$(src)/eccci/fsm \
	-I$(src)/eccci/hif -I$(src)/eccci/port -I$(src)/eccci/udc \
	-I$(src)/eccci/udc/udc_lib_inc -DRX_PAGE_POOL

# Keep vendor declarations and optional debug code during the API port.
ccflags-y += -Wno-error=missing-prototypes -Wno-error=unused-function

obj-y += ccci_util/ccci_util_lib_fo.o ccci_util/ccci_util_lib_load_img.o \
	ccci_util/ccci_util_lib_sys.o ccci_util/ccci_private_log.o \
	ccci_util/ccci_util_lib_main.o ccci_util/ccci_util_ld_md_errno.o \
	ccci_util/ccci_util_broadcast.o ccci_util/ccci_util_pin_broadcast.o \
	ccci_util/ccci_util_sib.o ccci_util/ccci_util_lib_reserved_mem.o \
	ccci_util/ccci_util_md_rat.o ccci_util/ccci_util_boot_args.o \
	ccci_util/ccci_util_img_parsing.o ccci_util/ccci_util_md_mem.o

obj-y += eccci/ccci_core.o eccci/ccci_bm.o eccci/ccci_modem.o \
	eccci/ccci_auxadc.o eccci/udc/udc.o

obj-y += eccci/port/port_cfg.o eccci/port/port_char.o \
	eccci/port/port_ctlmsg.o eccci/port/port_udc.o eccci/port/port_ipc.o \
	eccci/port/port_poller.o eccci/port/port_proxy.o eccci/port/port_rpc.o \
	eccci/port/port_smem.o eccci/port/port_sysmsg.o eccci/port/ccci_swtp.o \
	eccci/port/port_kernel_interface.o

obj-y += eccci/fsm/ap_md_mem.o eccci/fsm/ap_md_reg_dump.o \
	eccci/fsm/ap_md_reg_dump_gen93.o eccci/fsm/ap_md_reg_dump_gen95.o \
	eccci/fsm/ap_md_reg_dump_gen97.o eccci/fsm/ccci_fsm.o \
	eccci/fsm/ccci_fsm_ioctl.o eccci/fsm/ccci_fsm_monitor.o \
	eccci/fsm/ccci_fsm_poller.o eccci/fsm/ccci_fsm_scp_c.o \
	eccci/fsm/ccci_fsm_ee.o eccci/fsm/ccci_fsm_sys.o \
	eccci/fsm/mdee_dumper_v1.o eccci/fsm/mdee_dumper_v2.o \
	eccci/fsm/mdee_dumper_v3.o eccci/fsm/mdee_dumper_v5.o \
	eccci/fsm/mdee_dumper_v6.o eccci/fsm/modem_sys1.o

obj-y += eccci/hif/ccci_hif.o eccci/hif/ccci_cldma_plat.o \
	eccci/hif/ccci_hif_cldma.o eccci/hif/ccci_ringbuf.o eccci/hif/ccci_hif_ccif.o \
	eccci/hif/net_pool.o eccci/hif/md_spd_dvfs_fn.o \
	eccci/hif/md_spd_dvfs_method.o eccci/hif/net_speed.o \
	eccci/hif/ccci_dpmaif_com.o eccci/hif/ccci_dpmaif_bat.o \
	eccci/hif/ccci_dpmaif_debug.o eccci/hif/ccci_dpmaif_resv_mem.o \
	eccci/hif/ccci_dpmaif_drv_com.o eccci/hif/ccci_dpmaif_drv_v1.o \
	eccci/hif/ccci_dpmaif_drv_v2.o eccci/hif/ccci_dpmaif_drv_v3.o \
	eccci/hif/ccci_dpmaif_page_pool.o

obj-y += ccmni/ccmni.o eccci/fsm/md_sys1_platform.o
