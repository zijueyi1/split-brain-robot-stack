#ifndef RTT_CONSOLE_H
#define RTT_CONSOLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Interactive console over RTT.
 *
 * Channel 0 is line oriented text; channels 1 and 2 carry fixed-size binary frames
 * for a host-side waveform viewer. The console is a diagnostic tool, not a control
 * path: every command it offers has a CAN equivalent, and the CAN path is the one
 * the robot uses in operation.
 *
 * Grammar is deliberately shallow: `cmd [sub] [arg...]`, five whitespace separated
 * tokens at most, answered with one `key=value` line or one `ack`/`err` line so a
 * log can be machine-read.
 *
 * This header is the surface the rest of the firmware sees. The router lives in
 * cli.c, the command bodies in cli_cmds.c, the streams in tlm.c.
 */

/* Announce the console and configure the scope channels. Call once after RTT is
 * ready, before the scheduler starts. */
void cli_init(void);

/* Drain the RTT down-buffer and dispatch complete lines. Never blocks; call it
 * from a task that can tolerate a few microseconds of jitter. */
void cli_poll(void);

/* Emit one binary scope frame per channel, throttled internally to 10 ms. */
void scope_pump(void);

/* Emit one telemetry line per active view, throttled internally to 500 ms. */
void tlm_pump(void);

#ifdef __cplusplus
}
#endif

#endif /* RTT_CONSOLE_H */
