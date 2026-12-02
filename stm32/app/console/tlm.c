/*
 * tlm.c -- periodic streams: binary scope frames and the telemetry line.
 *
 * Both are throttled here rather than in the caller, so the task that drives them
 * only has to call the pump as often as it likes. The scope channels are always on:
 * they are how the loop is tuned, and a viewer that has to be enabled is a viewer
 * that is not running when the oscillation happens.
 */

#include "tlm.h"

#include "imu.h"
#include "motor.h"
#include "tasks.h"

#include "rtt_debug.h"

#include "SEGGER_RTT.h"

#include <math.h>

#define kScopePeriodMs     10
#define kTelemetryPeriodMs 500

/* Channel map: 0 is the terminal, 1 and 2 carry binary frames. */
#define RTT_CH_SCOPE_M 1
#define RTT_CH_SCOPE_I 2

/* Names the host viewer matches on. Part of the interface, not a label. */
#define kScopeNameMotor "wave.motor.i16x8"
#define kScopeNameImu   "wave.imu.i16x8"

extern ImuData  g_imu_data;
extern Attitude g_attitude;
extern uint8_t  g_imu_ready;

#pragma pack(push, 1)
typedef struct {
	int16_t m1_act, m1_tgt, m2_act, m2_tgt;
	int16_t m3_act, m3_tgt, m4_act, m4_tgt;
} WheelScope;
typedef struct {
	int16_t ax, ay, az;   /* accel, cm/s^2 */
	int16_t gx, gy, gz;   /* gyro, 0.1 deg/s */
	int16_t mx, my;       /* mag, uT */
} ImuScope;
#pragma pack(pop)

/* Channel buffers are owned here because the frames are written here. */
static uint8_t scope_motor_buf[512];
static uint8_t scope_imu_buf[512];

static TlmView g_view = TLM_VIEW_OFF;

void tlm_set_view(TlmView view) { g_view = view; }
TlmView tlm_get_view(void) { return g_view; }

void tlm_configure_channels(void)
{
	SEGGER_RTT_ConfigUpBuffer(RTT_CH_SCOPE_M, kScopeNameMotor,
				  (char *)scope_motor_buf, sizeof(scope_motor_buf),
				  SEGGER_RTT_MODE_NO_BLOCK_SKIP);
	SEGGER_RTT_ConfigUpBuffer(RTT_CH_SCOPE_I, kScopeNameImu,
				  (char *)scope_imu_buf, sizeof(scope_imu_buf),
				  SEGGER_RTT_MODE_NO_BLOCK_SKIP);
}

static void scope_motor(void)
{
	WheelScope d;
	Wheel *w0 = motor_instance(WHEEL_LB), *w1 = motor_instance(WHEEL_LF);
	Wheel *w2 = motor_instance(WHEEL_RF), *w3 = motor_instance(WHEEL_RB);
	d.m1_act = w0->speed_mms; d.m1_tgt = w0->setpoint_mms;
	d.m2_act = w1->speed_mms; d.m2_tgt = w1->setpoint_mms;
	d.m3_act = w2->speed_mms; d.m3_tgt = w2->setpoint_mms;
	d.m4_act = w3->speed_mms; d.m4_tgt = w3->setpoint_mms;
	SEGGER_RTT_Write(RTT_CH_SCOPE_M, &d, sizeof(d));
}

static void scope_imu(void)
{
	ImuScope d;
	d.ax = (int16_t)((float)g_imu_data.accel[0] / kAccelLsbPerG * kGravityMps2 * 100);
	d.ay = (int16_t)((float)g_imu_data.accel[1] / kAccelLsbPerG * kGravityMps2 * 100);
	d.az = (int16_t)((float)g_imu_data.accel[2] / kAccelLsbPerG * kGravityMps2 * 100);
	d.gx = (int16_t)((float)g_imu_data.gyro[0] / kGyroLsbPerDps * 10);
	d.gy = (int16_t)((float)g_imu_data.gyro[1] / kGyroLsbPerDps * 10);
	d.gz = (int16_t)((float)g_imu_data.gyro[2] / kGyroLsbPerDps * 10);
	d.mx = (int16_t)((float)g_imu_data.mag[0] * kMagUtPerLsb);
	d.my = (int16_t)((float)g_imu_data.mag[1] * kMagUtPerLsb);
	SEGGER_RTT_Write(RTT_CH_SCOPE_I, &d, sizeof(d));
}

void scope_pump(void)
{
	static uint32_t last_ms = 0;
	uint32_t now = HAL_GetTick();
	if (now - last_ms < kScopePeriodMs) return;
	last_ms = now;
	scope_motor();
	scope_imu();
}

/* --- periodic telemetry, 500 ms ------------------------------------------ */

#define kTelemetryPeriodMs 500

static void telem_motor(void)
{
	Wheel *w[4] = { motor_instance(WHEEL_LB), motor_instance(WHEEL_LF),
			motor_instance(WHEEL_RF), motor_instance(WHEEL_RB) };
	RTT_CON("tlm motor w1=%d/%d/%ld w2=%d/%d/%ld w3=%d/%d/%ld w4=%d/%d/%ld\n",
		w[0]->speed_mms, w[0]->setpoint_mms, (long)w[0]->duty,
		w[1]->speed_mms, w[1]->setpoint_mms, (long)w[1]->duty,
		w[2]->speed_mms, w[2]->setpoint_mms, (long)w[2]->duty,
		w[3]->speed_mms, w[3]->setpoint_mms, (long)w[3]->duty);
}

static void telem_imu(void)
{
	ImuData imu_snap;
	Attitude att_snap;

	if (imu_lock) osMutexAcquire(imu_lock, osWaitForever);
	imu_snap = g_imu_data;
	att_snap = g_attitude;
	if (imu_lock) osMutexRelease(imu_lock);

	int ax = (int)((float)imu_snap.accel[0] / kAccelLsbPerG * kGravityMps2 * 100);
	int ay = (int)((float)imu_snap.accel[1] / kAccelLsbPerG * kGravityMps2 * 100);
	int az = (int)((float)imu_snap.accel[2] / kAccelLsbPerG * kGravityMps2 * 100);
	int gx = (int)((float)imu_snap.gyro[0] / kGyroLsbPerDps * 100);
	int gy = (int)((float)imu_snap.gyro[1] / kGyroLsbPerDps * 100);
	int gz = (int)((float)imu_snap.gyro[2] / kGyroLsbPerDps * 100);
	int mx = (int)((float)imu_snap.mag[0] * kMagUtPerLsb);
	int my = (int)((float)imu_snap.mag[1] * kMagUtPerLsb);
	int mz = (int)((float)imu_snap.mag[2] * kMagUtPerLsb);
	int r  = (int)(att_snap.roll * 10);
	int p  = (int)(att_snap.pitch * 10);
	int y  = (int)(att_snap.yaw * 10);

	RTT_CON("tlm imu a=%d.%02d,%d.%02d,%d.%02d g=%d.%02d,%d.%02d,%d.%02d"
		" m=%d.%d,%d.%d,%d.%d rpy=%d.%d,%d.%d,%d.%d\n",
		ax / 100, (ax < 0 ? -ax : ax) % 100,
		ay / 100, (ay < 0 ? -ay : ay) % 100,
		az / 100, (az < 0 ? -az : az) % 100,
		gx / 100, (gx < 0 ? -gx : gx) % 100,
		gy / 100, (gy < 0 ? -gy : gy) % 100,
		gz / 100, (gz < 0 ? -gz : gz) % 100,
		mx / 10, (mx < 0 ? -mx : mx) % 10,
		my / 10, (my < 0 ? -my : my) % 10,
		mz / 10, (mz < 0 ? -mz : mz) % 10,
		r / 10, (r < 0 ? -r : r) % 10,
		p / 10, (p < 0 ? -p : p) % 10,
		y / 10, (y < 0 ? -y : y) % 10);
}

void tlm_pump(void)
{
	static uint32_t last_ms = 0;
	uint32_t now = HAL_GetTick();
	if (now - last_ms < kTelemetryPeriodMs) return;
	last_ms = now;
	switch (g_view) {
	case TLM_VIEW_OFF:   break;
	case TLM_VIEW_IMU:   telem_imu(); break;
	case TLM_VIEW_ALL:   telem_motor(); telem_imu(); break;
	case TLM_VIEW_MOTOR:
	default:             telem_motor(); break;
	}

}
