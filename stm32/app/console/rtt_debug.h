#ifndef RTT_DEBUG_H
#define RTT_DEBUG_H

/*
 * Logging over RTT, with a compile-time level.
 *
 * Set RTT_DEBUG_LEVEL at build time (or here) to trade flash for visibility:
 *
 *   0 OFF     nothing
 *   1 ERROR   failures only: a peripheral that will not start, a sensor that is absent
 *   2 INFO    default: init milestones, task start, command summaries
 *   3 TRACE   per-frame traffic; only useful with a viewer attached, costs ~1.5 KiB
 *
 * Channel 0 carries text for every level. The console keeps its own channel map in
 * tlm.c, so the numbers stay in one place per feature.
 */

#include "SEGGER_RTT.h"

#ifndef RTT_DEBUG_LEVEL
#define RTT_DEBUG_LEVEL 2
#endif

#define RTT_LVL_OFF   0
#define RTT_LVL_ERROR 1
#define RTT_LVL_INFO  2
#define RTT_LVL_TRACE 3

/* Text channel for log lines and console traffic. */
#define RTT_CH_TEXT 0

#define RTT_LOG(lvl, fmt, ...) \
	do { if ((lvl) <= RTT_DEBUG_LEVEL) SEGGER_RTT_printf(RTT_CH_TEXT, fmt, ##__VA_ARGS__); } while (0)

#define RTT_ERR(fmt, ...) RTT_LOG(RTT_LVL_ERROR, fmt, ##__VA_ARGS__)
#define RTT_INF(fmt, ...) RTT_LOG(RTT_LVL_INFO,  fmt, ##__VA_ARGS__)
#define RTT_DBG(fmt, ...) RTT_LOG(RTT_LVL_TRACE, fmt, ##__VA_ARGS__)

/* Console output: same channel, never gated - a command must answer even at level 0. */
#define RTT_CON(fmt, ...) SEGGER_RTT_printf(RTT_CH_TEXT, fmt, ##__VA_ARGS__)

#endif /* RTT_DEBUG_H */
