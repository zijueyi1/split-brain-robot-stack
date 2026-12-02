/*
 * can_codec.c -- payload layer: what the bytes in a frame mean.
 *
 * The nine identifiers and the payload layouts are the contract with the Linux
 * side; this file owns the direction that matters most at runtime (host commands
 * into motor setpoints) plus the telemetry frames the firmware injects for
 * diagnostics.
 *
 * Nothing here touches registers: frames go out through can_tx(), and the ring is
 * drained by can_io.c. That keeps the payload code testable on a host.
 */

#include "can_codec.h"

#include "can_bus.h"
#include "imu.h"
#include "motor.h"
#include "pid.h"
#include "rtt_debug.h"

#include <math.h>
#include <string.h>

/* Set by an asserted halt frame: while set, drive setpoints are ignored. */
static uint8_t halt_asserted;
/* Last fault raised by the application, reported in the health frame. */
static uint8_t fault_code;

/* Little-endian payload accessors. The wire format is little-endian regardless of
 * what the compiler would do with a cast, so bytes are assembled explicitly. */
static inline int16_t get_le16(const uint8_t *buf)
{
	return (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

static inline int32_t get_le32(const uint8_t *buf)
{
	return (int32_t)((uint32_t)buf[0]
		| ((uint32_t)buf[1] << 8)
		| ((uint32_t)buf[2] << 16)
		| ((uint32_t)buf[3] << 24));
}

void can_codec_reset(void)
{
	halt_asserted = 0;
	fault_code = 0;
}

int can_tx_halt(uint8_t state)
{
	uint8_t buf[8] = {0};
	buf[0] = state;
	return can_tx(CANID_HALT, buf, 8);
}
int can_tx_tune(uint8_t motor_id, uint8_t param_type, float value)
{
	uint8_t buf[8] = {0};
	buf[0] = motor_id;
	buf[1] = param_type;
	// float → 4 bytes little-endian
	uint32_t raw;
	memcpy(&raw, &value, 4);
	buf[2] = raw & 0xFF;
	buf[3] = (raw >> 8) & 0xFF;
	buf[4] = (raw >> 16) & 0xFF;
	buf[5] = (raw >> 24) & 0xFF;
	return can_tx(CANID_LOOP_TUNE, buf, 8);
}
static void can_log_short_dlc(uint32_t std_id, uint32_t dlc)
{
	static uint32_t bad_dlc_cnt;
	bad_dlc_cnt++;
	if (bad_dlc_cnt <= 5 || bad_dlc_cnt % 100 == 0) {
		RTT_ERR("err can event=short_dlc id=0x%03lX dlc=%lu n=%lu\n",
			(unsigned long)std_id, (unsigned long)dlc, (unsigned long)bad_dlc_cnt);
	}
}

void can_bus_dispatch(void)
{
	CanFrame f;

	while (rx_pop(&f)) {
		switch (f.header.StdId) {

		case CANID_DRIVE_SETPOINT: {	// 0x101
			if (f.header.DLC != 8) {
				can_log_short_dlc(f.header.StdId, f.header.DLC);
				break;
			}

			// Suppress motor command when estop is engaged
			if (halt_asserted) break;

			int16_t targets[4];
			targets[0] = get_le16(&f.data[0]);	// M1(LB)
			targets[1] = get_le16(&f.data[2]);	// M2(LF)
			targets[2] = get_le16(&f.data[4]);	// M3(RF)
			targets[3] = get_le16(&f.data[6]);	// M4(RB)

			motor_cmd_watchdog_feed();
			for (int i = 0; i < 4; i++)
				motor_set_speed((WheelId)i, targets[i]);

			// Debug: first 5 + every 50th (avoids flooding at 50Hz)
			static uint32_t cmd_cnt;
			cmd_cnt++;
			if (cmd_cnt <= 5 || cmd_cnt % 50 == 0)
				RTT_INF(
					"can event=cmd_drive set=%d,%d,%d,%d unit=mm_s n=%lu\n",
					targets[0], targets[1], targets[2], targets[3],
					(unsigned long)cmd_cnt);
			break;
		}

		case CANID_HALT: {		// 0x102
			if (f.header.DLC < 1) {
				can_log_short_dlc(f.header.StdId, f.header.DLC);
				break;
			}

			if (f.data[0] == HALT_ASSERT) {
				halt_asserted = 1;
				motor_stop_all();
				RTT_INF("can event=halt state=asserted wheels=idle\n");
			} else {
				halt_asserted = 0;
				RTT_INF("can event=halt state=cleared wheels=armed\n");
			}
			break;
		}

		case CANID_LOOP_TUNE: {	// 0x103
			if (f.header.DLC < 6) {
				can_log_short_dlc(f.header.StdId, f.header.DLC);
				break;
			}

			uint8_t mid = f.data[0];
			uint8_t param = f.data[1];
			if (mid >= WHEEL_COUNT || param >= 4) break;

			Wheel *m = motor_instance((WheelId)mid);
			if (!m) break;

			float val;
			int32_t raw = get_le32(&f.data[2]);
			memcpy(&val, &raw, 4);

			if (!isfinite(val)) {
				RTT_ERR("err can event=cmd_tune w=%u reason=non_finite\n",
					(unsigned)(mid + 1));
				break;
			}
			if (val < 0.0f) val = 0.0f;
			else if (val > 1e4f) val = 1e4f;

			static const char *pname[] = {"Kp","Ki","Kd","Kf"};
			const char *pn = pname[param];

			switch (param) {
			case 0:	// Kp
				pid_configure(&m->pid, val, m->pid.Ki, m->pid.Kd);
				break;
			case 1:	// Ki
				pid_configure(&m->pid, m->pid.Kp, val, m->pid.Kd);
				break;
			case 2:	// Kd
				pid_configure(&m->pid, m->pid.Kp, m->pid.Ki, val);
				break;
			case 3:	// Kf (feed-forward gain)
				motor_set_ff((WheelId)mid, val);
				break;
			default:
				break;
			}

			int ipart = (int)val;
			int fpart = (int)(fabsf(val - (float)ipart) * 10000.0f + 0.5f);
			RTT_INF(
				"can event=cmd_tune w=%d key=%s value=%d.%04d\n",
				mid+1, pn, ipart, fpart);
			break;
		}

		default:
			break;	// unknown ID — silently drop
		}
	}
}

uint32_t g_probe_period_ms = 500;
int      g_bus_mode          = 0;    // 0=normal telemetry, 1=test burst

int can_tx_probe(void)
{
	static uint32_t last_ms;
	static uint32_t print_count;
	static uint8_t  seq;
	uint32_t now = HAL_GetTick();

	if (now - last_ms < g_probe_period_ms) return 0;
	last_ms = now;

	uint8_t buf[8] = {0};
	buf[0] = seq++;
	for (int i = 1; i < 8; i++) buf[i] = (uint8_t)i;

	uint32_t tsr = READ_REG(hcan1.Instance->TSR);
	uint32_t esr = READ_REG(hcan1.Instance->ESR);

	int rc = can_tx(0x201, buf, 8);

	// Print every 100 frames to avoid flooding RTT at high rates
	print_count++;
	if (print_count % 100 == 0 || rc != 0) {
		RTT_DBG("can event=probe seq=%u rc=%d tsr=0x%08lX esr=0x%08lX period_ms=%lu\n",
			(unsigned)(uint8_t)(seq - 1), rc, (unsigned long)tsr, (unsigned long)esr,
			(unsigned long)g_probe_period_ms);
	}

	return rc;
}
int can_tx_health(void)
{
	uint8_t buf[4] = {0};
	buf[0] = can_status_bits();
	buf[1] = can_fault_code();
	// battery_mV: 0 = not available (TODO: ADC)
	buf[2] = 0;
	buf[3] = 0;
	return can_tx(CANID_HEALTH, buf, 4);
}
uint8_t can_status_bits(void)
{
	uint8_t f = 0;
	if (halt_asserted)    f |= STATUS_BIT_HALT;
	if (can_fault_code()) f |= STATUS_BIT_FAULT;
	if (g_imu_ready)      f |= STATUS_BIT_IMU_OK;
	// TODO: read battery ADC → set STATUS_BIT_BATT_LOW when < 10.5V
	return f;
}

uint8_t can_fault_code(void)
{
	uint8_t code = fault_code;
	if (motor_cmd_timed_out()) code |= FAULT_BIT_CMD_TIMEOUT;
	if (g_imu_fault)           code |= FAULT_BIT_IMU_INIT;
	return code;
}

