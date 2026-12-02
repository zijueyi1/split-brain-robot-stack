/*
 * cli_cmds.c -- command bodies for the console.
 *
 * Each handler answers in one of three shapes, so a captured log can be parsed
 * without knowing which command produced it:
 *
 *   key=value ...   a snapshot
 *   ack cmd=...     an accepted mutation
 *   err cmd=...     a rejected one
 */

#include "cli.h"

#include "can_bus.h"
#include "can_codec.h"
#include "imu.h"
#include "motor.h"
#include "rtt_console.h"
#include "tlm.h"
#include "rtt_debug.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

extern ImuData   g_imu_data;
extern uint8_t   g_imu_ready;

void cli_info(void)
{
	static const char *lines[] = {
	"cmd            args                       effect",
	"info           -                          this list",
	"set speed      <1-4|all> <mm/s>           wheel speed setpoint",
	"set gain       <kp|ki|kd|kf> <1-4|all> <v> loop gain, kf is feed-forward",
	"stop           -                          setpoint zero on all wheels",
	"show status    -                          per-wheel snapshot",
	"show imu       -                          sensor snapshot, SI and raw",
	"show can       -                          bus state, ring occupancy",
	"show tlm       <motor|imu|all|off>        periodic telemetry stream",
	"selftest can   [period_ms]                probe frames, telemetry paused",
	"selftest can   off                        resume telemetry",
	"",
	"tlm view=off by default; 'show tlm motor' turns the stream on",
	"scope channels are always live: ch1 wheels, ch2 imu, one frame per 10 ms",
	NULL};
	for (int i = 0; lines[i]; i++)
		RTT_CON("%s\n", lines[i]);
}

/* --- show tlm ------------------------------------------------------------- */

void cli_show_tlm(const char *arg)
{
	TlmView v = TLM_VIEW_MOTOR;
	if (strcmp(arg, "imu") == 0)       v = TLM_VIEW_IMU;
	else if (strcmp(arg, "all") == 0)  v = TLM_VIEW_ALL;
	else if (strcmp(arg, "off") == 0)  v = TLM_VIEW_OFF;
	tlm_set_view(v);

	const char *name = (v == TLM_VIEW_IMU) ? "imu"
	                 : (v == TLM_VIEW_ALL) ? "motor+imu"
	                 : (v == TLM_VIEW_OFF) ? "off"
	                 :                       "motor";
	RTT_CON("tlm view=%s\n", name);
}

/* --- show can ------------------------------------------------------------- */

void cli_show_can(void)
{
	const char *role = (g_bus_mode == 0) ? "telemetry" : "probe";
	RTT_CON("can role=%s baud=500k prescaler=%lu tsr=0x%08lX esr=0x%08lX"
		" rx_ring empty=%d full=%d depth=%d\n",
		role, hcan1.Init.Prescaler,
		(unsigned long)READ_REG(hcan1.Instance->TSR),
		(unsigned long)READ_REG(hcan1.Instance->ESR),
		can_rx_ring_empty(), can_rx_ring_full(), CAN_RX_RING_DEPTH);
}

/* --- selftest can [period_ms] / selftest can off -------------------------- */

void cli_selftest_can(const char *arg)
{
	if (strcmp(arg, "off") == 0) {
		g_bus_mode = 0;
		RTT_CON("selftest can state=off tx=resumed\n");
		return;
	}

	int ms = (arg[0] != '\0') ? atoi(arg) : (int)g_probe_period_ms;
	if (ms < 5) {
		RTT_CON("err selftest period_ms=min 5\n");
		return;
	}
	if (ms > 5000) {
		RTT_CON("err selftest period_ms=max 5000\n");
		return;
	}
	g_bus_mode = 1;
	g_probe_period_ms = (uint32_t)ms;
	RTT_CON("selftest can state=on period_ms=%lu rate_hz=%d tx=paused"
		" hint=\"selftest can off\"\n",
		(unsigned long)ms, 1000 / ms);
}

/* --- show status ---------------------------------------------------------- */

void cli_show_status(void)
{
	RTT_CON("wheel set_mms act_mms duty kp ki kd ff\n");
	for (int i = 0; i < WHEEL_COUNT; i++) {
		Wheel *m = motor_instance((WheelId)i);
		RTT_CON("w%d %d %d %ld %d.%02d %d.%03d %d.%03d %d.%02d\n",
			i + 1, m->setpoint_mms, m->speed_mms, (long)m->duty,
			(int)m->pid.Kp, (int)(m->pid.Kp * 100) % 100,
			(int)m->pid.Ki, (int)(m->pid.Ki * 1000) % 1000,
			(int)m->pid.Kd, (int)(m->pid.Kd * 1000) % 1000,
			(int)m->ff, (int)(m->ff * 100) % 100);
	}
}

/* --- show imu ------------------------------------------------------------- */

void cli_show_imu(void)
{
	if (!g_imu_ready) {
		RTT_CON("imu state=not_ready\n");
		return;
	}
	const ImuData *s = &g_imu_data;

	float af[3], gf[3];
	for (int i = 0; i < 3; i++) {
		af[i] = (float)s->accel[i] / kAccelLsbPerG * kGravityMps2;
		gf[i] = (float)s->gyro[i]  / kGyroLsbPerDps;   /* deg/s */
	}
	float mx = (float)s->mag[0] * kMagUtPerLsb;
	float my = (float)s->mag[1] * kMagUtPerLsb;
	float mz = (float)s->mag[2] * kMagUtPerLsb;
	float tc = (float)s->temp / 333.87f + 21.0f;

	RTT_CON("imu acc_mps2=%d.%02d,%d.%02d,%d.%02d\n",
		(int)(af[0] * 100) / 100, ((int)(fabsf(af[0]) * 100)) % 100,
		(int)(af[1] * 100) / 100, ((int)(fabsf(af[1]) * 100)) % 100,
		(int)(af[2] * 100) / 100, ((int)(fabsf(af[2]) * 100)) % 100);
	RTT_CON("imu gyro_dps=%d.%02d,%d.%02d,%d.%02d\n",
		(int)(gf[0] * 100) / 100, ((int)(fabsf(gf[0]) * 100)) % 100,
		(int)(gf[1] * 100) / 100, ((int)(fabsf(gf[1]) * 100)) % 100,
		(int)(gf[2] * 100) / 100, ((int)(fabsf(gf[2]) * 100)) % 100);
	RTT_CON("imu mag_ut=%d.%d,%d.%d,%d.%d temp_c=%d.%d\n",
		(int)(mx * 10) / 10, ((int)(fabsf(mx) * 10)) % 10,
		(int)(my * 10) / 10, ((int)(fabsf(my) * 10)) % 10,
		(int)(mz * 10) / 10, ((int)(fabsf(mz) * 10)) % 10,
		(int)(tc * 10) / 10, ((int)(fabsf(tc) * 10)) % 10);
	RTT_CON("imu raw id=0x203 %d %d %d ; id=0x204 %d %d %d ; id=0x205 %d %d %d\n",
		s->accel[0], s->accel[1], s->accel[2],
		s->gyro[0],  s->gyro[1],  s->gyro[2],
		s->mag[0],   s->mag[1],   s->mag[2]);
}

/* --- set speed / set gain / stop ----------------------------------------- */

void cli_set_speed(int idx, int16_t v)
{
	motor_set_speed((WheelId)idx, v);
	RTT_CON("ack set speed w=%d mm_s=%d\n", idx + 1, v);
}

void cli_set_speed_all(int16_t v)
{
	for (int i = 0; i < WHEEL_COUNT; i++)
		motor_set_speed((WheelId)i, v);
	RTT_CON("ack set speed w=all mm_s=%d\n", v);
}

void cli_stop(void)
{
	motor_stop_all();
	RTT_CON("ack stop w=all state=idle\n");
}

void cli_set_gain(int idx, char t, float v)
{
	Wheel *m = motor_instance((WheelId)idx);
	if (!m) return;
	switch (t) {
	case 'p': pid_configure(&m->pid, v, m->pid.Ki, m->pid.Kd); break;
	case 'i': pid_configure(&m->pid, m->pid.Kp, v, m->pid.Kd); break;
	case 'd': pid_configure(&m->pid, m->pid.Kp, m->pid.Ki, v); break;
	case 'f': motor_set_ff((WheelId)idx, v); break;
	}
	RTT_CON("ack set gain w=%d key=k%c value=%d.%02d\n",
		idx + 1, t, (int)v, (int)(v * 100) % 100);
}

int cli_parse_wheel(const char *s)
{
	int i = atoi(s) - 1;
	return (i >= 0 && i < WHEEL_COUNT) ? i : -1;
}

/* --- command parser ------------------------------------------------------- */

