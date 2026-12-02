/*
 * cli.c -- line reader and command router over RTT channel 0.
 *
 * Grammar: `cmd [sub] [arg...]`, at most five whitespace separated tokens. Anything
 * the console can do has a CAN equivalent; this path exists for bring-up and for
 * watching the loop while the Linux side is not attached.
 *
 * Router only: the command bodies are in cli_cmds.c, the periodic streams in tlm.c.
 */

#include "cli.h"

#include "motor.h"
#include "rtt_console.h"
#include "rtt_debug.h"
#include "tlm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define kCmdBufSize 64

void cli_init(void)
{
	tlm_configure_channels();
	RTT_CON("cli role=debug transport=rtt cmds=info,show,set,stop,selftest\n");
}

void cli_dispatch(const char *line)
{
	while (*line == ' ' || *line == '\t') line++;
	if (*line == '\0') return;

	char t0[16] = "", t1[16] = "", t2[16] = "", t3[16] = "", t4[16] = "";
	sscanf(line, "%15s%15s%15s%15s%15s", t0, t1, t2, t3, t4);

	if (!strcmp(t0, "info")) {
		cli_info();
	} else if (!strcmp(t0, "stop")) {
		cli_stop();
	} else if (!strcmp(t0, "show")) {
		if (!strcmp(t1, "status"))      cli_show_status();
		else if (!strcmp(t1, "imu"))    cli_show_imu();
		else if (!strcmp(t1, "can"))    cli_show_can();
		else if (!strcmp(t1, "tlm"))    cli_show_tlm(t2);
		else                            RTT_CON("err show arg=%s\n", t1);
	} else if (!strcmp(t0, "selftest")) {
		if (!strcmp(t1, "can"))         cli_selftest_can(t2);
		else                            RTT_CON("err selftest arg=%s\n", t1);
	} else if (!strcmp(t0, "set")) {
		if (!strcmp(t1, "speed")) {
			if (t2[0] == 'a') cli_set_speed_all((int16_t)atoi(t3));
			else {
				int i = cli_parse_wheel(t2);
				if (i >= 0) cli_set_speed(i, (int16_t)atoi(t3));
				else RTT_CON("err set speed w=%s\n", t2);
			}
		} else if (!strcmp(t1, "gain") && t2[0] == 'k') {
			char key = t2[1];
			float v = (float)atof(t4);
			if (t3[0] == 'a') {
				for (int j = 0; j < WHEEL_COUNT; j++) cli_set_gain(j, key, v);
			} else {
				int i = cli_parse_wheel(t3);
				if (i >= 0) cli_set_gain(i, key, v);
				else RTT_CON("err set gain w=%s\n", t3);
			}
		} else {
			RTT_CON("err set arg=%s\n", t1);
		}
	} else {
		RTT_CON("err cmd=%s\n", t0);
	}
}

void cli_poll(void)
{
	static char buf[kCmdBufSize];
	static int pos = 0;
	while (SEGGER_RTT_HasKey()) {
		int c = SEGGER_RTT_GetKey();
		if (c < 0) break;
		if (c == '\r' || c == '\n') {
			if (pos > 0) {
				buf[pos] = '\0';
				cli_dispatch(buf);
				pos = 0;
			}
		} else if (c == '\b' || c == 0x7f) {
			if (pos > 0) pos--;
		} else if (pos < kCmdBufSize - 1) {
			buf[pos++] = (char)c;
			SEGGER_RTT_Write(RTT_CH_TEXT, &c, 1);
		}
	}
}

/* --- scope frames, 10 ms -------------------------------------------------- */

