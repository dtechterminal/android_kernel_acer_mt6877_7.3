/* SPDX-License-Identifier: MIT */
/*
 * Lab-only Acer M3 boot bisect checkpoints (CONFIG_M3_BISECT). Never in a release image.
 *
 * m3_bisect_cfg.stop selects one checkpoint. When the boot reaches it, the kernel resets at
 * once (PSCI SYSTEM_RESET; checkpoint 11 uses TOPRGU SWRST with the MMU off). The shim has
 * already set the RTC fastboot request, so LK comes back in fastboot quickly. The packer
 * patches the word after the 16-byte magic "M3BISECT-STOP-AT" in the Image; 0xffffffff
 * (the built value) never stops.
 *
 *   1  __primary_switched, MMU on          6  after the core initcall level
 *   2  start_kernel entry                  7  eMMC host 11230000.mmc bound to its driver
 *   3  after setup_arch                    8  just before running /init
 *   4  after time_init and console_init    9  diag ring: first tick's state dump done
 *   5  before the first early_initcall    10  diag ring: first write to metadata done
 *  11  primary_entry, MMU off (TOPRGU SWRST, the shim's reset method)
 * Second set (between 7 and 8, then between 8 and 9):
 *  12  late initcall level done           17  /init + 1 s (timer armed at 8)
 *  13  deferred-probe flush done          18  first exec of /system/bin/init (selinux_setup)
 *  14  initramfs unpack done              19  second exec of /system/bin/init (second_stage)
 *  15  free_initmem done                  20  diag ring first tick, before any read
 *  16  mark_readonly done                 21  ring: after USB and deferred-probe state
 *  22  ring: after the TOPRGU window      23  ring: after the /chosen dump
 *  24  ring: after the MT6359 top ranges  25  ring: after the RTC range
 *  26  ring: after the SSUSB IPPC dump    (9: after the per-write TOPRGU line)
 * Third set (delayed work, first-stage init, the reboot path); "after /init" means after 8:
 *  27  diag ring's delayed-work timer fired (delayed_work_timer_fn for the ring's work)
 *  28  first system_percpu_wq work item run after /init
 *  29  first unbound-pool work item run after /init
 *  30  guard keepalive first run (system_percpu_wq, guard start + keepalive s)
 *  31  uevent for the "super" partition after /init (first-stage coldboot reached it)
 *  32  first successful mount of a device-mapper block device (first-stage /system)
 *  33  eMMC card on 11230000.mmc added (mmc_add_card)
 *  34  "super" partition created (add_partition)
 *  35  first device-mapper device created (DM_DEV_CREATE)
 *  36  first work item run by any kworker after /init
 *  37  reboot(2) called with valid magic (e.g. first-stage init's fatal reboot)
 *  38  kernel_restart: device shutdown done, about to call machine_restart
 *  39  guard keepalive's delayed-work timer fired
 * Fourth set (modules, init's exit, panic, and the kernel's own read of super):
 *  40  first load_module (finit_module/init_module) entered
 *  41  first module's init function returned
 *  45  init (pid 1) exited: just before "Attempted to kill init" panic
 *  46  panic() entered (any panic)
 *  47  kernel read of super at byte 4096: LP geometry magic "gDla" present
 *  48  kernel read of super at byte 4096: magic absent
 *  49  kernel read of super failed (open or read error)
 * Checkpoint 0 (shim entry) is a shim build option, not a kernel one.
 */
#ifndef _LINUX_M3_BISECT_H
#define _LINUX_M3_BISECT_H

#define M3_BISECT_MAGIC_BYTES	16
#define M3_BISECT_NONE		0xffffffffU

#ifndef __ASSEMBLY__
#include <linux/types.h>

struct m3_bisect_cfg {
	char magic[M3_BISECT_MAGIC_BYTES];
	u32 stop;
};

struct super_block;

#ifdef CONFIG_M3_BISECT
extern struct m3_bisect_cfg m3_bisect_cfg;
void m3_bisect_check(unsigned int checkpoint);
void m3_bisect_init_started(void);
void m3_bisect_exec(const char *filename);
void m3_bisect_watch_dwork(const void *dwork, unsigned int checkpoint);
void m3_bisect_dwork_fired(const void *dwork);
void m3_bisect_work_run(bool system_percpu, bool unbound);
void m3_bisect_part(const char *volname, dev_t dev, bool uevent);
void m3_bisect_mounted(struct super_block *sb);
#else
static inline void m3_bisect_check(unsigned int checkpoint) { }
static inline void m3_bisect_init_started(void) { }
static inline void m3_bisect_exec(const char *filename) { }
static inline void m3_bisect_watch_dwork(const void *dwork, unsigned int checkpoint) { }
static inline void m3_bisect_dwork_fired(const void *dwork) { }
static inline void m3_bisect_work_run(bool system_percpu, bool unbound) { }
static inline void m3_bisect_part(const char *volname, dev_t dev, bool uevent) { }
static inline void m3_bisect_mounted(struct super_block *sb) { }
#endif
#endif /* __ASSEMBLY__ */
#endif
