#ifndef CLI_H
#define CLI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Console internals, split from the public surface in rtt_console.h:
 *
 *   rtt_console.h  what the rest of the firmware calls (cli_init/poll, pumps)
 *   cli.h          the router and the command bodies, shared by cli.c and
 *                  cli_cmds.c only
 *
 * Handlers return void and print their own answer; there is no exit status because
 * the only consumer is a human reading a terminal, plus a log line.
 */

/* Parse one complete line and run the matching command. */
void cli_dispatch(const char *line);

/* Command bodies, cli_cmds.c. */
void cli_info(void);
void cli_show_tlm(const char *arg);
void cli_show_can(void);
void cli_selftest_can(const char *arg);
void cli_show_status(void);
void cli_show_imu(void);
void cli_set_speed(int idx, int16_t v);
void cli_set_speed_all(int16_t v);
void cli_stop(void);
void cli_set_gain(int idx, char gain_key, float v);
int  cli_parse_wheel(const char *s);

#ifdef __cplusplus
}
#endif

#endif /* CLI_H */
