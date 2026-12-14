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
 * C3f adds userspace steps (bits 4-9, see M3_SYNC_*): exec, character device opens, sysfs,
 * sysctl and IRQ affinity writes, and /dev/kmsg lines (init's actions and services).
 */
#ifndef _LINUX_M3_TRACE_H
#define _LINUX_M3_TRACE_H

#include <linux/bits.h>
#include <linux/kernel.h>

/*
 * The bits are defined in every build: the call sites name them inside if (m3_trace_on())
 * blocks that compile away without CONFIG_M3_DIAG_RING.
 */
#define M3_SYNC_PROBE		BIT(0)
#define M3_SYNC_UEVENT		BIT(1)
#define M3_SYNC_FIRMWARE	BIT(2)
#define M3_SYNC_MODULE		BIT(3)
#define M3_SYNC_EXEC		BIT(4)	/* exec> before every execve */
#define M3_SYNC_CHRDEV		BIT(5)	/* open> before a character device open (not major 1) */
#define M3_SYNC_SYSFS		BIT(6)	/* sysfs> before a sysfs attribute write (not uevent) */
#define M3_SYNC_SYSCTL		BIT(7)	/* sysctl> before a /proc/sys write */
#define M3_SYNC_IRQ		BIT(8)	/* irq> before a /proc/irq/N affinity write */
#define M3_SYNC_KMSG		BIT(9)	/* after each line userspace writes to /dev/kmsg */

#ifdef CONFIG_M3_DIAG_RING
extern bool m3_trace;
#define m3_trace_on()	(READ_ONCE(m3_trace) && system_state == SYSTEM_RUNNING)
void m3_trace_sync(unsigned int what);
#else
#define m3_trace_on()	false
static inline void m3_trace_sync(unsigned int what) { }
#endif

#endif
