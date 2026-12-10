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
#else
static inline void m3_bisect_check(unsigned int checkpoint) { }
#endif
#endif /* __ASSEMBLY__ */
#endif
