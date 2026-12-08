/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_AI_DEVICE_CHECK_H
#define _LINUX_AI_DEVICE_CHECK_H

enum ai_device_slot {
	AI_DEVICE_TOUCHSCREEN,
	AI_DEVICE_BATTERY,
	AI_DEVICE_MEMORY,
	AI_DEVICE_COUNT,
};

#if defined(CONFIG_AI_BSP_MTK_DEVICE_CHECK) && !defined(MODULE)
int ai_set_device_info(enum ai_device_slot slot, const char *name,
		       const char *vendor, const char *version);
#else
static inline int ai_set_device_info(enum ai_device_slot slot, const char *name,
				     const char *vendor, const char *version)
{
	return 0;
}
#endif

#endif
