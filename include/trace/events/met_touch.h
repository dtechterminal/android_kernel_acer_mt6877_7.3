/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2016 MediaTek Inc.
 */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM met_touch

#if !defined(_TRACE_MET_TOUCH_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_MET_TOUCH_H

#include <linux/string.h>
#include <linux/tracepoint.h>

TRACE_EVENT(MET_touch,

	TP_PROTO(const char *type, long sec, long usec, const char *mode,
		 int value),

	TP_ARGS(type, sec, usec, mode, value),

	TP_STRUCT__entry(
		__array(char, _touch_type, 16)
		__field(long, _tsec)
		__field(long, _tusec)
		__array(char, _mode, 16)
		__field(int, _value)
	),

	TP_fast_assign(
		strscpy_pad(__entry->_touch_type, type, sizeof(__entry->_touch_type));
		__entry->_tsec = sec;
		__entry->_tusec = usec;
		strscpy_pad(__entry->_mode, mode, sizeof(__entry->_mode));
		__entry->_value = value;
	),

	TP_printk("%s,%ld.%06ld,%s,%x", __entry->_touch_type, __entry->_tsec,
		  __entry->_tusec, __entry->_mode, __entry->_value)
);

#endif /* _TRACE_MET_TOUCH_H */

#include <trace/define_trace.h>
