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

#ifdef CONFIG_M3_BISECT
extern struct m3_bisect_cfg m3_bisect_cfg;
void m3_bisect_check(unsigned int checkpoint);
void m3_bisect_init_started(void);
void m3_bisect_exec(const char *filename);
#else
static inline void m3_bisect_check(unsigned int checkpoint) { }
static inline void m3_bisect_init_started(void) { }
static inline void m3_bisect_exec(const char *filename) { }
#endif
#endif /* __ASSEMBLY__ */
#endif
