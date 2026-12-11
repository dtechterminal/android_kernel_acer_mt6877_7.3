/* SPDX-License-Identifier: GPL-2.0 */
/*
 * DTT boot progress milestones (drivers/gpu/drm/clients/drm_dtt_boot.c).
 */
#ifndef _LINUX_DTT_BOOT_PROGRESS_H
#define _LINUX_DTT_BOOT_PROGRESS_H

#ifdef CONFIG_DRM_CLIENT_DTT_BOOT
/* All initcall levels have run (kernel_init_freeable). */
void dtt_boot_progress_initcalls_done(void);
/* PID 1 completed an execve: first-stage init, selinux_setup, second stage. */
void dtt_boot_progress_init_exec(void);
#else
static inline void dtt_boot_progress_initcalls_done(void) { }
static inline void dtt_boot_progress_init_exec(void) { }
#endif

#endif
