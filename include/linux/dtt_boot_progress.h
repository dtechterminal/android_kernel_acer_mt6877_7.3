/* SPDX-License-Identifier: GPL-2.0 */
/*
 * DTT boot progress milestones (drivers/gpu/drm/clients/drm_dtt_boot.c).
 */
#ifndef _LINUX_DTT_BOOT_PROGRESS_H
#define _LINUX_DTT_BOOT_PROGRESS_H

struct drm_device;

#ifdef CONFIG_DRM_CLIENT_DTT_BOOT
/* All initcall levels have run (kernel_init_freeable). */
void dtt_boot_progress_initcalls_done(void);
/* PID 1 completed an execve: first-stage init, selinux_setup, second stage. */
void dtt_boot_progress_init_exec(void);
/*
 * drm_auth: current made a DRM file master, or dropped master. Logs who
 * froze the boot client. Called with dev->master_mutex held; takes no lock.
 */
void dtt_boot_progress_master_set(struct drm_device *dev);
void dtt_boot_progress_master_drop(struct drm_device *dev);
/* drivers/base/dd.c: a driver bound a device (driver-group captions). */
void dtt_boot_progress_bound(const char *driver);
#else
static inline void dtt_boot_progress_initcalls_done(void) { }
static inline void dtt_boot_progress_init_exec(void) { }
static inline void dtt_boot_progress_master_set(struct drm_device *dev) { }
static inline void dtt_boot_progress_master_drop(struct drm_device *dev) { }
static inline void dtt_boot_progress_bound(const char *driver) { }
#endif

#endif
