/* SPDX-License-Identifier: MIT */
/*
 * Lab-only Acer M3 suspend/resume breadcrumbs (r7p). Never in a release image.
 *
 * This kernel has no tracepoints, so trace_suspend_resume() and
 * trace_device_pm_callback_{start,end}() are empty stubs. A file that includes
 * this header after <trace/events/power.h> sends its call sites to
 * m3_diag_ring instead, which (with m3_diag_ring.crumb=1 and pm_crumb=1)
 * writes each step to TOPRGU NONRST_REG. That register survives the watchdog
 * reset and the next preloader prints it ("[RGU] NONRST_REG: 0x...") into
 * expdb, so a suspend/resume hang leaves the phase and the device it hung in:
 *
 *   31-28  27-20      19     18-0         phase step (state 4)
 *   4      phase id   start  value (event / CPU / state)
 *   31-28  27-24      23-0                device callback (state 3 begin, 5 done, 6 error)
 *   3/5/6  phase id   zlib crc32(dev_name) & 0xffffff
 *
 * Phase ids are the index in m3_pm_phase_names[] (m3_diag_ring.c); decode
 * with dtt-r7p/decode-crumb.py. The 100 ms heartbeat (state 1) pauses from
 * PM_SUSPEND_PREPARE to PM_POST_SUSPEND so it cannot overwrite a step.
 */
#ifndef _LINUX_M3_PM_CRUMB_H
#define _LINUX_M3_PM_CRUMB_H

#ifdef CONFIG_M3_DIAG_RING
#include <linux/types.h>

struct device;
void m3_pm_phase(const char *action, int val, bool start);
void m3_pm_dev(const struct device *dev, bool start, int error);

#define trace_suspend_resume(action, val, start)	m3_pm_phase(action, val, start)
#define trace_device_pm_callback_start(dev, info, event)	m3_pm_dev(dev, true, 0)
#define trace_device_pm_callback_end(dev, error)	m3_pm_dev(dev, false, error)
#endif

#endif
