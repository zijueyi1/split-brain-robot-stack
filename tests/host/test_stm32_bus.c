#include "can_bus.h"
#include "can_codec.h"
#include "imu.h"
#include "motor.h"
#include "stm32_stubs.h"
#include "task.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

extern TaskHandle_t g_rx_task;

static int g_checks;
static int g_failures;

#define CHECK(cond) do { \
	g_checks++; \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		g_failures++; \
	} \
} while (0)

static void encode_i16_le(uint8_t *dst, int16_t v)
{
	dst[0] = (uint8_t)(v & 0xFF);
	dst[1] = (uint8_t)((v >> 8) & 0xFF);
}

static void encode_f32_le(uint8_t *dst, float v)
{
	uint32_t raw = 0;
	memcpy(&raw, &v, sizeof(raw));
	dst[0] = (uint8_t)(raw & 0xFFU);
	dst[1] = (uint8_t)((raw >> 8) & 0xFFU);
	dst[2] = (uint8_t)((raw >> 16) & 0xFFU);
	dst[3] = (uint8_t)((raw >> 24) & 0xFFU);
}

static CanFrame make_frame(uint32_t std_id, uint32_t dlc, const uint8_t data[8])
{
	CanFrame f;
	memset(&f, 0, sizeof(f));
	f.header.StdId = std_id;
	f.header.IDE = CAN_ID_STD;
	f.header.RTR = CAN_RTR_DATA;
	f.header.DLC = dlc;
	if (data) {
		memcpy(f.data, data, 8);
	}
	return f;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void poison_stack(uint8_t byte_val)
{
	volatile uint8_t buf[256];
	for (size_t i = 0; i < sizeof(buf); i++) {
		buf[i] = byte_val;
	}
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void invoke_rx_isr(void)
{
	HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
}

static void reset_bus_and_motors(void)
{
	stub_reset_all();
	g_rx_task = NULL;
	motor_setup();
	can_bus_start();
}

static void test_rx_isr_memset_zeroes_trailing_bytes(void)
{
	reset_bus_and_motors();
	g_rx_task = (TaskHandle_t)(uintptr_t)0x1234U;

	/* Short DLC=4 0x101 frame: HAL only populates data[0..3]. */
	const uint8_t payload[4] = { 0x64, 0x00, 0x9C, 0xFF }; /* 100, -100 */
	stub_can_set_rx_message(HAL_OK, CANID_DRIVE_SETPOINT, 4U, payload, 4U);

	poison_stack(0xA5U);
	invoke_rx_isr();

	CanFrame popped;
	memset(&popped, 0x5AU, sizeof(popped));
	CHECK(rx_pop(&popped) == 1);
	CHECK(popped.header.StdId == CANID_DRIVE_SETPOINT);
	CHECK(popped.header.DLC == 4U);
	CHECK(popped.data[0] == 0x64U && popped.data[1] == 0x00U);
	CHECK(popped.data[2] == 0x9CU && popped.data[3] == 0xFFU);
	/* Trailing bytes must be zeroed by memset(&f, 0, sizeof(f)), never stack garbage. */
	CHECK(popped.data[4] == 0x00U);
	CHECK(popped.data[5] == 0x00U);
	CHECK(popped.data[6] == 0x00U);
	CHECK(popped.data[7] == 0x00U);
	CHECK(stub_notify_count() == 1U);

	/* HAL error must not enqueue into the ring. */
	stub_can_set_rx_message(HAL_ERROR, CANID_DRIVE_SETPOINT, 8U, payload, 4U);
	invoke_rx_isr();
	CHECK(can_rx_ring_empty() == 1);
	CHECK(stub_notify_count() == 1U);
}

static void test_ring_capacity_and_reset(void)
{
	reset_bus_and_motors();
	CHECK(stub_can_selftest_calls() == 1);
	CHECK(can_rx_ring_empty() == 1);
	CHECK(can_rx_ring_full() == 0);

	uint8_t data[8] = {0};
	for (uint32_t i = 0; i < CAN_RX_RING_DEPTH - 1U; i++) {
		data[0] = (uint8_t)i;
		CanFrame f = make_frame(CANID_DRIVE_SETPOINT, 8U, data);
		rx_push(&f);
	}
	CHECK(can_rx_ring_full() == 1);

	/* Extra push while full must drop cleanly without corrupting stored frames. */
	data[0] = 0xFFU;
	CanFrame extra = make_frame(CANID_DRIVE_SETPOINT, 8U, data);
	rx_push(&extra);

	CanFrame out;
	int count = 0;
	while (rx_pop(&out)) {
		CHECK(out.data[0] == (uint8_t)count);
		count++;
	}
	CHECK(count == (int)(CAN_RX_RING_DEPTH - 1U));
	CHECK(can_rx_ring_empty() == 1);
}

static void test_short_dlc_0x101_rejected_no_pollution(void)
{
	reset_bus_and_motors();

	/* First: short DLC=4 via real ISR path with poisoned stack and zeroed targets. */
	const uint8_t short_payload[4] = { 0x2C, 0x01, 0xE8, 0x03 }; /* 300, 1000 */
	stub_can_set_rx_message(HAL_OK, CANID_DRIVE_SETPOINT, 4U, short_payload, 4U);
	poison_stack(0x5AU);
	invoke_rx_isr();
	can_bus_dispatch();

	for (int i = 0; i < WHEEL_COUNT; i++) {
		CHECK(motor_instance((WheelId)i)->setpoint_mms == 0);
	}
	CHECK(motor_cmd_timed_out() == 0);

	/* Second: valid 0x101 sets known targets, then bad DLC frames with nonzero tail
	 * bytes in the buffer must be rejected without touching targets[2]/[3] or
	 * refreshing the watchdog. */
	uint8_t valid[8];
	encode_i16_le(&valid[0], 110);
	encode_i16_le(&valid[2], 220);
	encode_i16_le(&valid[4], 330);
	encode_i16_le(&valid[6], 440);
	CanFrame f_ok = make_frame(CANID_DRIVE_SETPOINT, 8U, valid);
	rx_push(&f_ok);
	can_bus_dispatch();

	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == 110);
	CHECK(motor_instance(WHEEL_LF)->setpoint_mms == 220);
	CHECK(motor_instance(WHEEL_RF)->setpoint_mms == 330);
	CHECK(motor_instance(WHEEL_RB)->setpoint_mms == 440);

	stub_advance_tick(150U);

	const uint32_t bad_dlcs[] = { 0U, 2U, 4U, 7U, 9U };
	const uint8_t dirty_tail[8] = { 0x11, 0x22, 0x33, 0x44, 0x77, 0x66, 0x55, 0x44 };
	for (size_t i = 0; i < sizeof(bad_dlcs) / sizeof(bad_dlcs[0]); i++) {
		CanFrame f_bad = make_frame(CANID_DRIVE_SETPOINT, bad_dlcs[i], dirty_tail);
		rx_push(&f_bad);
		can_bus_dispatch();
	}

	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == 110);
	CHECK(motor_instance(WHEEL_LF)->setpoint_mms == 220);
	CHECK(motor_instance(WHEEL_RF)->setpoint_mms == 330);
	CHECK(motor_instance(WHEEL_RB)->setpoint_mms == 440);

	/* Advancing another 51 ms reaches 201 ms since the last valid 0x101:
	 * invalid DLC frames must not have fed the watchdog. */
	stub_advance_tick(51U);
	motor_tick();
	CHECK(motor_cmd_timed_out() == 1);
	for (int i = 0; i < WHEEL_COUNT; i++) {
		CHECK(motor_instance((WheelId)i)->setpoint_mms == 0);
	}
}

static void test_valid_0x101_0x102_dispatch_and_halt(void)
{
	reset_bus_and_motors();

	uint8_t cmd[8];
	encode_i16_le(&cmd[0], -250);
	encode_i16_le(&cmd[2], 350);
	encode_i16_le(&cmd[4], -450);
	encode_i16_le(&cmd[6], 550);
	CanFrame drive = make_frame(CANID_DRIVE_SETPOINT, 8U, cmd);
	rx_push(&drive);
	can_bus_dispatch();

	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == -250);
	CHECK(motor_instance(WHEEL_LF)->setpoint_mms == 350);
	CHECK(motor_instance(WHEEL_RF)->setpoint_mms == -450);
	CHECK(motor_instance(WHEEL_RB)->setpoint_mms == 550);

	/* Short 0x102 (DLC=0) must be ignored. */
	uint8_t halt_data[8] = { HALT_ASSERT, 0, 0, 0, 0, 0, 0, 0 };
	CanFrame short_halt = make_frame(CANID_HALT, 0U, halt_data);
	rx_push(&short_halt);
	can_bus_dispatch();
	CHECK((can_status_bits() & STATUS_BIT_HALT) == 0);
	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == -250);

	/* Valid 0x102 HALT_ASSERT stops all motors and latches halt. */
	CanFrame halt_on = make_frame(CANID_HALT, 1U, halt_data);
	rx_push(&halt_on);
	can_bus_dispatch();
	CHECK((can_status_bits() & STATUS_BIT_HALT) != 0);
	for (int i = 0; i < WHEEL_COUNT; i++) {
		CHECK(motor_instance((WheelId)i)->setpoint_mms == 0);
	}

	/* Drive frame while halted must be ignored. */
	rx_push(&drive);
	can_bus_dispatch();
	for (int i = 0; i < WHEEL_COUNT; i++) {
		CHECK(motor_instance((WheelId)i)->setpoint_mms == 0);
	}

	/* Clear halt and verify drive resumes. */
	halt_data[0] = HALT_CLEAR;
	CanFrame halt_off = make_frame(CANID_HALT, 1U, halt_data);
	rx_push(&halt_off);
	can_bus_dispatch();
	CHECK((can_status_bits() & STATUS_BIT_HALT) == 0);

	rx_push(&drive);
	can_bus_dispatch();
	CHECK(motor_instance(WHEEL_LB)->setpoint_mms == -250);
	CHECK(motor_instance(WHEEL_RB)->setpoint_mms == 550);
}

static void test_0x103_loop_tune_and_guards(void)
{
	reset_bus_and_motors();

	Wheel *w = motor_instance(WHEEL_LF);
	CHECK(w != NULL);
	const float init_kp = w->pid.Kp;
	const float init_ki = w->pid.Ki;
	const float init_limit = w->pid.i_limit;

	/* Short DLC=5 must be rejected. */
	uint8_t tune[8] = {0};
	tune[0] = WHEEL_LF;
	tune[1] = 0; /* Kp */
	encode_f32_le(&tune[2], 9.5f);
	CanFrame f_short = make_frame(CANID_LOOP_TUNE, 5U, tune);
	rx_push(&f_short);
	can_bus_dispatch();
	CHECK(fabsf(w->pid.Kp - init_kp) < 1e-6f);

	/* Out-of-range wheel id / param index ignored safely. */
	tune[0] = WHEEL_COUNT;
	tune[1] = 0;
	CanFrame f_bad_id = make_frame(CANID_LOOP_TUNE, 6U, tune);
	rx_push(&f_bad_id);
	tune[0] = WHEEL_LF;
	tune[1] = 4;
	CanFrame f_bad_param = make_frame(CANID_LOOP_TUNE, 6U, tune);
	rx_push(&f_bad_param);
	can_bus_dispatch();
	CHECK(fabsf(w->pid.Kp - init_kp) < 1e-6f);

	/* NaN, +Inf, -Inf must be rejected without modifying PID state. */
	const float bad_floats[3] = { NAN, INFINITY, -INFINITY };
	for (size_t i = 0; i < 3; i++) {
		tune[0] = WHEEL_LF;
		tune[1] = 1; /* Ki */
		encode_f32_le(&tune[2], bad_floats[i]);
		CanFrame f_nan = make_frame(CANID_LOOP_TUNE, 6U, tune);
		rx_push(&f_nan);
		can_bus_dispatch();
		CHECK(isfinite(w->pid.Ki) && fabsf(w->pid.Ki - init_ki) < 1e-6f);
		CHECK(isfinite(w->pid.i_limit) && fabsf(w->pid.i_limit - init_limit) < 1e-4f);
	}

	/* Valid Ki update via can_tx_tune() round-trip recomputes i_limit via pid_configure(). */
	stub_can_clear_tx_log();
	CHECK(can_tx_tune(WHEEL_LF, 1U, 10.0f) == 0);
	CHECK(stub_can_tx_count() == 1U);
	const StubTxRecord *tx_rec = stub_can_tx_at(0U);
	CHECK(tx_rec != NULL && tx_rec->std_id == CANID_LOOP_TUNE && tx_rec->dlc == 8U);
	CanFrame f_ki = make_frame(tx_rec->std_id, tx_rec->dlc, tx_rec->data);
	rx_push(&f_ki);
	can_bus_dispatch();
	CHECK(fabsf(w->pid.Ki - 10.0f) < 1e-6f);
	CHECK(fabsf(w->pid.i_limit - 80.0f) < 1e-3f); /* 0.8 * 1000 / 10 */

	/* Negative tuning value clamps to 0.0f and zeroes i_limit for Ki=0. */
	tune[0] = WHEEL_LF;
	tune[1] = 1U;
	encode_f32_le(&tune[2], -5.0f);
	CanFrame f_neg = make_frame(CANID_LOOP_TUNE, 6U, tune);
	rx_push(&f_neg);
	can_bus_dispatch();
	CHECK(w->pid.Ki == 0.0f);
	CHECK(w->pid.i_limit == 0.0f);

	/* Huge finite value clamps to 1e4f. */
	tune[1] = 0U; /* Kp */
	encode_f32_le(&tune[2], 50000.0f);
	CanFrame f_hi = make_frame(CANID_LOOP_TUNE, 6U, tune);
	rx_push(&f_hi);
	can_bus_dispatch();
	CHECK(fabsf(w->pid.Kp - 10000.0f) < 1e-3f);

	/* param == 2 (Kd) and param == 3 (Kf). */
	tune[1] = 2U;
	encode_f32_le(&tune[2], 0.25f);
	CanFrame f_kd = make_frame(CANID_LOOP_TUNE, 6U, tune);
	rx_push(&f_kd);
	tune[1] = 3U;
	encode_f32_le(&tune[2], 1.75f);
	CanFrame f_kf = make_frame(CANID_LOOP_TUNE, 6U, tune);
	rx_push(&f_kf);
	can_bus_dispatch();
	CHECK(fabsf(w->pid.Kd - 0.25f) < 1e-6f);
	CHECK(fabsf(w->ff - 1.75f) < 1e-6f);
}

static void test_dynamic_fault_code_and_health_tx(void)
{
	reset_bus_and_motors();
	CHECK(can_fault_code() == 0U);
	CHECK(can_status_bits() == 0U);

	/* Trigger command timeout fault. */
	uint8_t cmd[8];
	encode_i16_le(&cmd[0], 100);
	encode_i16_le(&cmd[2], 100);
	encode_i16_le(&cmd[4], 100);
	encode_i16_le(&cmd[6], 100);
	CanFrame drive = make_frame(CANID_DRIVE_SETPOINT, 8U, cmd);
	rx_push(&drive);
	can_bus_dispatch();
	stub_advance_tick(201U);
	motor_tick();

	CHECK(can_fault_code() == FAULT_BIT_CMD_TIMEOUT);
	CHECK((can_status_bits() & STATUS_BIT_FAULT) != 0);

	/* Combine with g_imu_fault dynamically. */
	g_imu_fault = 1U;
	CHECK(can_fault_code() == (FAULT_BIT_CMD_TIMEOUT | FAULT_BIT_IMU_INIT));

	stub_can_clear_tx_log();
	CHECK(can_tx_health() == 0);
	CHECK(stub_can_tx_count() == 1U);
	const StubTxRecord *h = stub_can_tx_at(0U);
	CHECK(h != NULL);
	CHECK(h->std_id == CANID_HEALTH);
	CHECK(h->dlc == 4U);
	CHECK(h->data[0] == STATUS_BIT_FAULT);
	CHECK(h->data[1] == (FAULT_BIT_CMD_TIMEOUT | FAULT_BIT_IMU_INIT));
	CHECK(h->data[2] == 0U && h->data[3] == 0U);

	/* Fresh 0x101 clears FAULT_BIT_CMD_TIMEOUT dynamically while IMU fault persists. */
	rx_push(&drive);
	can_bus_dispatch();
	CHECK(can_fault_code() == FAULT_BIT_IMU_INIT);

	/* can_codec_reset() must not erase active g_imu_fault aggregation. */
	can_codec_reset();
	CHECK(can_fault_code() == FAULT_BIT_IMU_INIT);

	g_imu_fault = 0U;
	g_imu_ready = 1U;
	CHECK(can_fault_code() == 0U);
	CHECK(can_status_bits() == STATUS_BIT_IMU_OK);

	/* Verify TX failure return path. */
	stub_can_set_tx_fail(1);
	CHECK(can_tx_halt(HALT_ASSERT) == -1);
}

int main(void)
{
	test_rx_isr_memset_zeroes_trailing_bytes();
	test_ring_capacity_and_reset();
	test_short_dlc_0x101_rejected_no_pollution();
	test_valid_0x101_0x102_dispatch_and_halt();
	test_0x103_loop_tune_and_guards();
	test_dynamic_fault_code_and_health_tx();

	printf("test_stm32_bus: %d checks, %d failures\n", g_checks, g_failures);
	return g_failures ? 1 : 0;
}
