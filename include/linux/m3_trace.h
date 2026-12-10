/* SPDX-License-Identifier: MIT */
/*
 * Lab-only Acer M3 boot trace (diag C3). With CONFIG_M3_DIAG_RING and m3_diag_ring.trace=1
 * (the default), once the system is running (/init started) the kernel logs each synthetic
 * uevent (ueventd coldboot writes "add" to every uevent file), each driver probe, each
 * firmware request and each module init, before and after. The last unmatched ">" line in
 * the pstore console names what a stall is stuck in. Never in a release image.
 *
 * C3b: with m3_diag_ring.sync (a bit mask, default 0), m3_trace_sync() writes the ring to
 * the metadata partition synchronously right after a ">" line, before the step runs:
 * bit 0 probe>, bit 1 uevent>, bit 2 firmware, bit 3 module>. A whole-system freeze then
 * leaves the step it started in on disk, without any workqueue or DRAM retention.
 */
#ifndef _LINUX_M3_TRACE_H
#define _LINUX_M3_TRACE_H

#include <linux/bits.h>
#include <linux/kernel.h>

#ifdef CONFIG_M3_DIAG_RING
extern bool m3_trace;
#define m3_trace_on()	(READ_ONCE(m3_trace) && system_state == SYSTEM_RUNNING)
#define M3_SYNC_PROBE		BIT(0)
#define M3_SYNC_UEVENT		BIT(1)
#define M3_SYNC_FIRMWARE	BIT(2)
#define M3_SYNC_MODULE		BIT(3)
void m3_trace_sync(unsigned int what);
#else
#define m3_trace_on()	false
static inline void m3_trace_sync(unsigned int what) { }
#endif

#endif
