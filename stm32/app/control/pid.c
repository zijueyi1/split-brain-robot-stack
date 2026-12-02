#include "pid.h"
#include "wheel_calib.h"
#include <math.h>   // fabsf
#include <string.h> // memset

void pid_setup(PID *pid, float Kp, float Ki, float Kd)
{
	if (!pid) return;
	memset(pid, 0, sizeof(PID));
	pid->i_split  = kIntegralSplitMms;
	pid->deadband = kLoopDeadbandMms;
	pid->out_lo   = -kLoopOutLimit;
	pid->out_hi   = kLoopOutLimit;
	pid->i_limit  = 0.0f;
	pid_configure(pid, Kp, Ki, Kd);
}

void pid_configure(PID *pid, float Kp, float Ki, float Kd)
{
	if (!pid) return;
	if (!isfinite(Kp) || !isfinite(Ki) || !isfinite(Kd)) return;
	if (Kp < 0.0f || Ki < 0.0f || Kd < 0.0f) return;

	pid->Kp       = Kp;
	pid->Ki       = Ki;
	pid->Kd       = Kd;
	pid->i_acc    = 0.0f;
	pid->err_prev = 0.0f;
	if (!(Ki > 1e-6f)) {
		pid->i_limit = 0.0f;
	} else {
		pid->i_limit = kIntegralWindupRatio * pid->out_hi / Ki;  /* re-clamp for new Ki */
	}
}

void pid_clear(PID *pid)
{
	pid->i_acc   = 0.0f;
	pid->err_prev = 0.0f;
}

float pid_step(PID *pid, float setpoint, float measurement, float dt)
{
	float error = setpoint - measurement;

	/* Dead band: output zero and hold the integral at zero, otherwise the loop
	   integrates noise while the wheel is nominally stopped. */
	if (fabsf(error) < pid->deadband) {
		pid->i_acc   = 0.0f;
		pid->err_prev = error;
		return 0.0f;
	}

	// Integral separation: reset i_acc when error is large
	if (fabsf(error) > pid->i_split) {
		pid->i_acc = 0.0f;
	} else {
		pid->i_acc += error * dt;
		// Clamp i_acc to prevent windup during sustained small errors
		if (pid->i_acc >  pid->i_limit) pid->i_acc =  pid->i_limit;
		if (pid->i_acc < -pid->i_limit) pid->i_acc = -pid->i_limit;
	}

	float derivative = (dt > 0.0f) ? (error - pid->err_prev) / dt : 0.0f;
	float out = pid->Kp * error + pid->Ki * pid->i_acc + pid->Kd * derivative;

	// Output clamp with anti-windup
	if (out > pid->out_hi) {
		out = pid->out_hi;
		pid->i_acc -= error * dt;
	} else if (out < pid->out_lo) {
		out = pid->out_lo;
		pid->i_acc -= error * dt;
	}

	pid->err_prev = error;
	return out;
}
