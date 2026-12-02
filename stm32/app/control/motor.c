#include "motor.h"
#include "bsp_tim.h"
#include "rtt_debug.h"
#include <math.h>
#include <stdlib.h>


#include "wheel_calib.h"

// Loop gains come from the calibration header: they are vehicle parameters, not
// implementation constants. Change them there, not here.

// Soft ramp: mm/s change per 1ms tick (500 mm/s^2 accel, 1000 mm/s^2 decel)
#define kRampUpMmsPerTick		0.5f
#define kRampDownMmsPerTick		1.0f


// --- Static motor pool ---
static Wheel g_motors[WHEEL_COUNT];
static volatile uint32_t g_last_cmd_ms   = 0;
static volatile uint8_t  g_cmd_armed     = 0;
static volatile uint8_t  g_cmd_timed_out = 0;

// --- Hardware descriptor table ---
static const struct {
	WheelId			id;
	GPIO_TypeDef	*in1_port; uint16_t in1_pin;
	GPIO_TypeDef	*in2_port; uint16_t in2_pin;
	uint32_t		pwm_ch;
	TIM_HandleTypeDef *htim_enc;
} motor_cfg[WHEEL_COUNT] = {
	{ WHEEL_LB, M1_IN1_GPIO_Port, M1_IN1_Pin, M1_IN2_GPIO_Port, M1_IN2_Pin,
	TIM_CHANNEL_1, &htim2 },
	{ WHEEL_LF, M2_IN1_GPIO_Port, M2_IN1_Pin, M2_IN2_GPIO_Port, M2_IN2_Pin,
	TIM_CHANNEL_2, &htim3 },
	{ WHEEL_RF, M3_IN1_GPIO_Port, M3_IN1_Pin, M3_IN2_GPIO_Port, M3_IN2_Pin,
	TIM_CHANNEL_3, &htim4 },
	{ WHEEL_RB, M4_IN1_GPIO_Port, M4_IN1_Pin, M4_IN2_GPIO_Port, M4_IN2_Pin,
	TIM_CHANNEL_4, &htim8 },
};

// --- Per-motor direction helpers ---
static inline void motor_set_direction(const Wheel *m)
{
	if (m->duty > 0) {
		HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
	} else if (m->duty < 0) {
		HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
	} else {
		HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
	}
}

static inline void motor_set_pwm(const Wheel *m)
{
	uint32_t duty;
	if (m->duty == 0) {
		duty = 0;
	} else {
		duty = (uint32_t)((int32_t)abs(m->duty) * kPwmPeriod / kPwmOutLimit);
		if (duty > kPwmDutyMax) duty = kPwmDutyMax;
		else if (duty < kPwmDutyMin) duty = kPwmDutyMin;
	}
	__HAL_TIM_SET_COMPARE(&htim1, m->pwm_channel, duty);
}

// --- Public API ---



void motor_set_ff(WheelId id, float gain)
{
	if (id >= WHEEL_COUNT || !isfinite(gain) || gain < 0.0f) return;
	g_motors[id].ff = gain;
}

Wheel* motor_instance(WheelId id)
{
	if (id >= WHEEL_COUNT) return NULL;
	return &g_motors[id];
}

static void motor_apply_speed(WheelId id, int16_t speed_mms)
{
	if (id >= WHEEL_COUNT) return;
	Wheel *m = &g_motors[id];

	// Direction reversal: force a full stop (ramp→0→short brake) before turning
	if (speed_mms != 0 && m->ramp_mms != 0.0f &&
		(speed_mms > 0) != (m->ramp_mms > 0.0f)) {
		m->pending_mms = speed_mms;
		m->setpoint_mms = 0;  // triggers ramp-down + short brake
		return;
	}

	m->setpoint_mms = speed_mms;
	m->pending_mms = 0;
	if (speed_mms != 0) {
		m->idle = 0;
	}
}

static uint8_t motor_any_commanded(void)
{
	for (int i = 0; i < WHEEL_COUNT; i++) {
		if (g_motors[i].setpoint_mms != 0 || g_motors[i].pending_mms != 0)
			return 1;
	}
	return 0;
}

void motor_cmd_watchdog_feed(void)
{
	/* Write timestamp before arming/clearing so higher-priority motor_tick() never sees stale time. */
	g_last_cmd_ms   = HAL_GetTick();
	g_cmd_timed_out = 0;
	g_cmd_armed     = 1;
}

uint8_t motor_cmd_timed_out(void)
{
	return g_cmd_timed_out;
}

void motor_set_speed(WheelId id, int16_t speed_mms)
{
	motor_apply_speed(id, speed_mms);
}

void motor_setup(void)
{
	g_last_cmd_ms   = HAL_GetTick();
	g_cmd_armed     = 0;
	g_cmd_timed_out = 0;

	// Start PWM on all 4 channels
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

	// Start encoder on all 4 timers (encoder_setup does this now, skip duplicates)
	for (int i = 0; i < WHEEL_COUNT; i++) {
		Wheel *m = &g_motors[i];
		m->id			= motor_cfg[i].id;
		m->in1_port		= motor_cfg[i].in1_port;
		m->in1_pin		= motor_cfg[i].in1_pin;
		m->in2_port		= motor_cfg[i].in2_port;
		m->in2_pin		= motor_cfg[i].in2_pin;
		m->pwm_channel	= motor_cfg[i].pwm_ch;
		m->setpoint_mms = 0;
		m->ramp_mms	= 0.0f;
		m->speed_mms = 0;
		m->duty	= 0;
		m->ff		= kWheelFf[i];
		m->pending_mms = 0;
		m->idle		= 1;

		encoder_setup(&m->encoder, motor_cfg[i].htim_enc);
		pid_setup(&m->pid, kLoopGainKp, kLoopGainKi, kLoopGainKd);

		motor_set_direction(m);
		motor_set_pwm(m);
	}
}

void motor_tick(void)
{
	if (g_cmd_armed && !g_cmd_timed_out) {
		uint32_t last_ms = g_last_cmd_ms;
		uint32_t elapsed = HAL_GetTick() - last_ms;
		if (elapsed > kMotorCmdTimeoutMs) {
			if (motor_any_commanded()) {
				motor_stop_all();
				g_cmd_timed_out = 1;
				RTT_ERR("err motor event=cmd_timeout elapsed_ms=%lu action=stop_all\n",
					(unsigned long)elapsed);
			} else {
				g_cmd_armed = 0;
			}
		}
	}

	for (int i = 0; i < WHEEL_COUNT; i++) {
		Wheel *m = &g_motors[i];

		// 1. Read encoder
		encoder_tick(&m->encoder);
		m->speed_mms = (int16_t)m->encoder.speed_mms;

		// 2. Soft ramp: move ramp_mms toward setpoint_mms at controlled rate
		float target_f = (float)m->setpoint_mms;
		if (m->ramp_mms < target_f) {
			m->ramp_mms += kRampUpMmsPerTick;
			if (m->ramp_mms > target_f) m->ramp_mms = target_f;
		} else if (m->ramp_mms > target_f) {
			m->ramp_mms -= kRampDownMmsPerTick;
			if (m->ramp_mms < target_f) m->ramp_mms = target_f;
		}

		// 3. When fully idle (target=0, ramp=0): short-brake, hold firm
		if (m->setpoint_mms == 0 && m->ramp_mms == 0.0f) {
			if (!m->idle) {
				pid_clear(&m->pid);
				m->duty = 0;
				m->idle = 1;
			}
			// If a direction reversal was requested, now apply the pending target
			if (m->pending_mms != 0) {
				m->setpoint_mms = m->pending_mms;
				m->pending_mms = 0;
				m->idle = 0;	// re-enable PID for new direction
				// fall through to PID path below
			} else {
				// IN1=IN2=1 shorts motor windings via low-side FETs = dynamic brake
				HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
				HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
				__HAL_TIM_SET_COMPARE(&htim1, m->pwm_channel, 0);
				continue;
			}
		}

		m->idle = 0;

		// 4. Feed-forward + PID correction
		// FF provides the bulk output based on target speed (derived from open-loop data)
		// PID only corrects residual errors → much faster response at all speeds
		float ff = m->ramp_mms * m->ff;
		float pid_out = pid_step(&m->pid, m->ramp_mms,
								   (float)m->speed_mms, kControlPeriodSec);
		int32_t out = (int32_t)(ff + pid_out);
		if (out > kPwmOutLimit) out = kPwmOutLimit;
		if (out < -kPwmOutLimit) out = -kPwmOutLimit;
		m->duty = out;

		// 5. Apply output: direction + PWM
		motor_set_direction(m);
		motor_set_pwm(m);
	}
}

void motor_stop(WheelId id)
{
	motor_apply_speed(id, 0);
}

void motor_stop_all(void)
{
	for (int i = 0; i < WHEEL_COUNT; i++) {
		motor_stop((WheelId)i);
	}
}

