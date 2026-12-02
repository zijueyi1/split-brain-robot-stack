#include "encoder.h"
#include "madgwick.h"
#include "motor.h"
#include "pid.h"
#include "stm32_stubs.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_checks;
static int g_failures;

#define CHECK(cond) do { \
	g_checks++; \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		g_failures++; \
	} \
} while (0)

static void check_wheel_short_brake(WheelId id)
{
	Wheel *m = motor_instance(id);
	CHECK(m != NULL);
	CHECK(stub_gpio_read_pin(m->in1_port, m->in1_pin) == 1U);
	CHECK(stub_gpio_read_pin(m->in2_port, m->in2_pin) == 1U);
	CHECK(htim1.Instance->CCR[(m->pwm_channel >> 2U) & 3U] == 0U);
}

static void test_motor_watchdog_200ms(void)
{
	stub_reset_all();
	motor_setup();

	/* Unarmed boot must not trigger a false command timeout. */
	for (int i = 0; i < 400; i++) {
		stub_advance_tick(1U);
		motor_tick();
	}
	CHECK(motor_cmd_timed_out() == 0U);

	/* Arm with non-zero motion command. */
	stub_set_tick(1000U);
	motor_cmd_watchdog_feed();
	motor_set_speed(WHEEL_LB, 200);
	motor_set_speed(WHEEL_LF, 200);

	/* Advance 200 ms: at exact boundary (elapsed == 200), watchdog must stay armed and alive. */
	for (int i = 0; i < 200; i++) {
		stub_advance_tick(1U);
		motor_tick();
	}
	CHECK(motor_cmd_timed_out() == 0U);
	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == 200);
	CHECK(motor_instance(WHEEL_LB)->ramp_mms > 50.0f);

	/* Feed refreshes timestamp for another full 200 ms window. */
	motor_cmd_watchdog_feed();
	for (int i = 0; i < 150; i++) {
		stub_advance_tick(1U);
		motor_tick();
	}
	CHECK(motor_cmd_timed_out() == 0U);
	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == 200);

	/* Advance to 201 ms since refresh -> triggers motor_stop_all() and timeout flag. */
	for (int i = 0; i < 51; i++) {
		stub_advance_tick(1U);
		motor_tick();
	}
	CHECK(motor_cmd_timed_out() == 1U);
	for (int i = 0; i < WHEEL_COUNT; i++) {
		Wheel *m = motor_instance((WheelId)i);
		CHECK(m->setpoint_mms == 0);
		CHECK(m->pending_mms == 0);
	}

	/* Subsequent ticks must ramp down to zero and engage short-brake. */
	for (int i = 0; i < 300; i++) {
		stub_advance_tick(1U);
		motor_tick();
	}
	for (int i = 0; i < WHEEL_COUNT; i++) {
		Wheel *m = motor_instance((WheelId)i);
		CHECK(m->ramp_mms == 0.0f);
		CHECK(m->duty == 0);
		CHECK(m->idle == 1U);
		check_wheel_short_brake((WheelId)i);
	}

	/* Uint32 tick wraparound across 0xFFFFFFFF -> 0x00000000. */
	stub_reset_all();
	motor_setup();
	stub_set_tick(0xFFFFFF9CU); /* 100 ticks before wrap */
	motor_cmd_watchdog_feed();
	motor_set_speed(WHEEL_RF, 120);
	stub_set_tick(0x00000064U); /* elapsed == 200 ms */
	motor_tick();
	CHECK(motor_cmd_timed_out() == 0U);
	CHECK(motor_instance(WHEEL_RF)->setpoint_mms == 120);

	stub_set_tick(0x00000065U); /* elapsed == 201 ms */
	motor_tick();
	CHECK(motor_cmd_timed_out() == 1U);
	CHECK(motor_instance(WHEEL_RF)->setpoint_mms == 0);

	/* Zero-commanded armed state disarms cleanly without raising timeout fault. */
	stub_reset_all();
	motor_setup();
	stub_set_tick(10U);
	motor_cmd_watchdog_feed();
	motor_set_speed(WHEEL_LB, 0);
	stub_set_tick(220U);
	motor_tick();
	CHECK(motor_cmd_timed_out() == 0U);
}

static void test_motor_direction_reversal_latch(void)
{
	stub_reset_all();
	motor_setup();
	stub_set_tick(10U);
	motor_cmd_watchdog_feed();
	motor_set_speed(WHEEL_LB, 20);

	for (int i = 0; i < 40; i++) {
		stub_advance_tick(1U);
		motor_tick();
	}
	CHECK(fabsf(motor_instance(WHEEL_LB)->ramp_mms - 20.0f) < 1e-4f);

	/* Reverse command must ramp to zero first via pending_mms. */
	motor_cmd_watchdog_feed();
	motor_set_speed(WHEEL_LB, -30);
	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == 0);
	CHECK(motor_instance(WHEEL_LB)->pending_mms == -30);

	for (int i = 0; i < 20; i++) {
		stub_advance_tick(1U);
		motor_tick();
	}
	/* After hitting 0, pending_mms applies as new setpoint. */
	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == -30);
	CHECK(motor_instance(WHEEL_LB)->pending_mms == 0);
}

static void test_encoder_wrap_and_sliding_window(void)
{
	stub_reset_all();
	Encoder enc;
	htim2.Instance->CNT = 65530U; /* (int16_t)-6 */
	encoder_setup(&enc, &htim2);

	/* Forward 16-bit wrap: 65530 -> 5 (+11 counts). */
	htim2.Instance->CNT = 5U;
	encoder_tick(&enc);
	CHECK(enc.delta == 11);
	CHECK(encoder_delta_sum(&enc) == 11);

	/* Backward 16-bit wrap: 5 -> 65530 (-11 counts). */
	htim2.Instance->CNT = 65530U;
	encoder_tick(&enc);
	CHECK(enc.delta == -11);
	CHECK(encoder_delta_sum(&enc) == 0);

	/* Signed int16 boundary crossing: 32760 -> 32775 (+15 counts). */
	encoder_clear(&enc);
	htim2.Instance->CNT = 32760U;
	encoder_clear(&enc);
	htim2.Instance->CNT = 32775U;
	encoder_tick(&enc);
	CHECK(enc.delta == 15);
	CHECK(encoder_delta_sum(&enc) == 15);

	/* Sliding-window anti-bias check across a huge single-tick jump (near int16 limit). */
	encoder_clear(&enc);
	htim2.Instance->CNT = 0U;
	encoder_clear(&enc);
	htim2.Instance->CNT = 30000U;
	encoder_tick(&enc);
	CHECK(enc.delta == 30000);
	CHECK(encoder_delta_sum(&enc) == 30000);

	/* 9 zero-delta ticks keep the spike in the 10-ms window. */
	for (int i = 0; i < 9; i++) {
		encoder_tick(&enc);
		CHECK(enc.delta == 0);
		CHECK(encoder_delta_sum(&enc) == 30000);
	}
	/* 10th zero-delta tick must completely evict the spike with zero bias left. */
	encoder_tick(&enc);
	CHECK(encoder_delta_sum(&enc) == 0);
	CHECK(encoder_rpm(&enc) == 0.0f);
	CHECK(encoder_speed_mms(&enc) == 0.0f);

	/* Negative extreme jump (-30000) also leaves zero residual bias after 10 ticks. */
	htim2.Instance->CNT = (uint32_t)(uint16_t)(30000 - 30000);
	encoder_clear(&enc);
	htim2.Instance->CNT = (uint32_t)(uint16_t)(-30000);
	encoder_tick(&enc);
	CHECK(enc.delta == -30000);
	for (int i = 0; i < 10; i++) {
		encoder_tick(&enc);
	}
	CHECK(encoder_delta_sum(&enc) == 0);
	CHECK(encoder_rpm(&enc) == 0.0f);
	CHECK(encoder_speed_mms(&enc) == 0.0f);

	/* Steady motion math check: +2 counts per tick for 10 ticks -> win_sum = 20. */
	uint16_t cnt = 0;
	htim2.Instance->CNT = cnt;
	encoder_clear(&enc);
	for (int i = 0; i < 10; i++) {
		cnt = (uint16_t)(cnt + 2U);
		htim2.Instance->CNT = cnt;
		encoder_tick(&enc);
	}
	const float expected_rpm = 20.0f * (60000.0f / (44.0f * 10.0f));
	const float expected_mms = expected_rpm * kWheelCircumferenceMm / (60.0f * (float)kGearRatio);
	CHECK(encoder_delta_sum(&enc) == 20);
	CHECK(fabsf(encoder_rpm(&enc) - expected_rpm) < 1e-3f);
	CHECK(fabsf(encoder_speed_mms(&enc) - expected_mms) < 1e-3f);
}

static void test_pid_configure_and_step_guards(void)
{
	PID pid;
	pid_setup(NULL, 1.0f, 1.0f, 0.0f);
	pid_configure(NULL, 1.0f, 1.0f, 0.0f);

	pid_setup(&pid, 4.0f, 5.0f, 0.01f);
	CHECK(fabsf(pid.i_limit - 160.0f) < 1e-4f);

	/* Ki == 0 and Ki <= 1e-6f must clamp i_limit to 0 (never +inf). */
	pid_configure(&pid, 4.0f, 0.0f, 0.01f);
	CHECK(isfinite(pid.i_limit) && pid.i_limit == 0.0f);
	float out_zero_ki = pid_step(&pid, 30.0f, 0.0f, 0.001f);
	CHECK(isfinite(out_zero_ki) && pid.i_acc == 0.0f);

	pid_configure(&pid, 4.0f, 1e-7f, 0.01f);
	CHECK(isfinite(pid.i_limit) && pid.i_limit == 0.0f);

	/* Restore valid Ki, then ensure negative and non-finite inputs are rejected. */
	pid_configure(&pid, 4.0f, 10.0f, 0.02f);
	CHECK(fabsf(pid.i_limit - 80.0f) < 1e-4f);

	pid_configure(&pid, 4.0f, -5.0f, 0.02f);
	CHECK(fabsf(pid.Ki - 10.0f) < 1e-6f && fabsf(pid.i_limit - 80.0f) < 1e-4f);
	pid_configure(&pid, -1.0f, 5.0f, 0.02f);
	CHECK(fabsf(pid.Kp - 4.0f) < 1e-6f);
	pid_configure(&pid, 4.0f, 5.0f, -0.5f);
	CHECK(fabsf(pid.Kd - 0.02f) < 1e-6f);

	pid_configure(&pid, NAN, 5.0f, 0.02f);
	CHECK(fabsf(pid.Kp - 4.0f) < 1e-6f);
	pid_configure(&pid, 4.0f, INFINITY, 0.02f);
	CHECK(fabsf(pid.Ki - 10.0f) < 1e-6f && fabsf(pid.i_limit - 80.0f) < 1e-4f);
	pid_configure(&pid, 4.0f, 5.0f, -INFINITY);
	CHECK(fabsf(pid.Kd - 0.02f) < 1e-6f);

	/* Deadband, integral separation, and output rail behavior. */
	pid_setup(&pid, 4.0f, 5.0f, 0.01f);
	CHECK(pid_step(&pid, 100.0f, 98.5f, 0.001f) == 0.0f);
	pid.i_acc = 12.0f;
	pid.err_prev = 60.0f;
	float sep_out = pid_step(&pid, 60.0f, 0.0f, 0.001f); /* |error| = 60 > i_split (50), out=240 < 1000 */
	CHECK(fabsf(sep_out - 240.0f) < 1e-4f && pid.i_acc == 0.0f);
	float sat = pid_step(&pid, 1000.0f, 0.0f, 0.001f);
	CHECK(fabsf(sat - kLoopOutLimit) < 1e-4f);
}

static void test_madgwick_zero_norm_and_nan_guards(void)
{
	Madgwick m;
	Attitude att;
	madgwick_update(NULL, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.004f);

	/* All-zero inputs must never produce NaN via inv_sqrt(0) * 0. */
	madgwick_init(&m);
	for (int i = 0; i < 100; i++) {
		madgwick_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.004f);
	}
	CHECK(isfinite(m.q0) && isfinite(m.q1) && isfinite(m.q2) && isfinite(m.q3));
	CHECK(fabsf(m.q0 - 1.0f) < 1e-6f);

	/* Perfectly aligned accel + zero mag + zero gyro (zero gradient norm s0..s3). */
	madgwick_init(&m);
	for (int i = 0; i < 100; i++) {
		madgwick_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9.80665f, 0.0f, 0.0f, 0.0f, 0.004f);
	}
	float norm_sq = m.q0 * m.q0 + m.q1 * m.q1 + m.q2 * m.q2 + m.q3 * m.q3;
	CHECK(isfinite(norm_sq) && fabsf(norm_sq - 1.0f) < 1e-5f);

	/* Sub-epsilon norms + non-zero gyro must integrate cleanly. */
	madgwick_init(&m);
	madgwick_update(&m, 0.5f, -0.2f, 0.1f, 1e-9f, 0.0f, 0.0f, 1e-9f, 0.0f, 0.0f, 0.004f);
	norm_sq = m.q0 * m.q0 + m.q1 * m.q1 + m.q2 * m.q2 + m.q3 * m.q3;
	CHECK(isfinite(norm_sq) && fabsf(norm_sq - 1.0f) < 1e-5f);

	/* Non-finite inputs or negative dt must not corrupt quaternion state. */
	const Madgwick saved = m;
	madgwick_update(&m, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 9.81f, 0.0f, 0.0f, 0.0f, 0.004f);
	madgwick_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9.81f, INFINITY, 0.0f, 0.0f, 0.004f);
	madgwick_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9.81f, 0.0f, 0.0f, 0.0f, -0.01f);
	CHECK(m.q0 == saved.q0 && m.q1 == saved.q1 && m.q2 == saved.q2 && m.q3 == saved.q3);

	/* Degenerate zero or NaN quaternion recovers via madgwick_init(). */
	m.q0 = 0.0f; m.q1 = 0.0f; m.q2 = 0.0f; m.q3 = 0.0f;
	madgwick_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9.80665f, 0.0f, 0.0f, 0.0f, 0.004f);
	norm_sq = m.q0 * m.q0 + m.q1 * m.q1 + m.q2 * m.q2 + m.q3 * m.q3;
	CHECK(isfinite(norm_sq) && fabsf(norm_sq - 1.0f) < 1e-5f);

	m.q0 = NAN; m.q1 = 0.0f; m.q2 = 0.0f; m.q3 = 0.0f;
	madgwick_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9.80665f, 0.0f, 0.0f, 0.0f, 0.004f);
	norm_sq = m.q0 * m.q0 + m.q1 * m.q1 + m.q2 * m.q2 + m.q3 * m.q3;
	CHECK(isfinite(norm_sq) && fabsf(norm_sq - 1.0f) < 1e-5f);

	/* Attitude Euler conversion remains finite even at pitch gimbal boundary. */
	m.q0 = 0.70710678f; m.q1 = 0.0f; m.q2 = 0.70710678f; m.q3 = 0.0f;
	madgwick_get_attitude(&m, &att);
	CHECK(isfinite(att.roll) && isfinite(att.pitch) && isfinite(att.yaw));
}

int main(void)
{
	test_motor_watchdog_200ms();
	test_motor_direction_reversal_latch();
	test_encoder_wrap_and_sliding_window();
	test_pid_configure_and_step_guards();
	test_madgwick_zero_norm_and_nan_guards();

	printf("test_stm32_control: %d checks, %d failures\n", g_checks, g_failures);
	return g_failures ? 1 : 0;
}
