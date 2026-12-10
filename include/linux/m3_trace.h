/* SPDX-License-Identifier: MIT */
/*
 * Lab-only Acer M3 boot trace (diag C3). With CONFIG_M3_DIAG_RING and m3_diag_ring.trace=1
 * (the default), once the system is running (/init started) the kernel logs each synthetic
 * uevent (ueventd coldboot writes "add" to every uevent file), each driver probe, each
 * firmware request and each module init, before and after. The last unmatched ">" line in
 * the pstore console names what a stall is stuck in. Never in a release image.
 */
#ifndef _LINUX_M3_TRACE_H
#define _LINUX_M3_TRACE_H

#include <linux/kernel.h>

#ifdef CONFIG_M3_DIAG_RING
extern bool m3_trace;
#define m3_trace_on()	(READ_ONCE(m3_trace) && system_state == SYSTEM_RUNNING)
#else
#define m3_trace_on()	false
#endif

#endif
