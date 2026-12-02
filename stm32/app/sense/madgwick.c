/*
 * madgwick.c -- quaternion attitude filter.
 *
 * Arithmetic only: gyro rates, accelerometer and magnetometer in SI units, one
 * sample period out. Nothing here touches a register, a handle or a peripheral;
 * the chip layer in imu.c feeds it from task_imu_250hz.
 *
 * Two behaviours worth keeping in mind when reading the algorithm:
 *   - accelerometer and magnetometer feedback is skipped when the accel vector is
 *     exactly zero, because the normalisation would divide by zero and poison the
 *     quaternion with NaN;
 *   - the magnetometer branch is skipped for a zero mag vector, so a board without
 *     an AK8963 still runs as 6-axis rather than failing.
 */

#include "madgwick.h"

#include <math.h>

#define kNormSqEps 1e-12f

static float inv_sqrt(float x)
{
	if (!isfinite(x) || x <= kNormSqEps)
		return 0.0f;
	return 1.0f / sqrtf(x);
}

// --- Madgwick AHRS ---

void madgwick_init(Madgwick *m)
{
	m->q0 = 1.0f;
	m->q1 = 0.0f;
	m->q2 = 0.0f;
	m->q3 = 0.0f;
}

void madgwick_update(Madgwick *m,
		     float gx, float gy, float gz,
		     float ax, float ay, float az,
		     float mx, float my, float mz,
		     float dt)
{
	if (!m || !isfinite(dt) || dt < 0.0f ||
	    !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
	    !isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
	    !isfinite(mx) || !isfinite(my) || !isfinite(mz)) {
		return;
	}

	float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
	float recip_norm;
	float s0, s1, s2, s3;
	float q_dot1, q_dot2, q_dot3, q_dot4;
	float hx, hy;
	float _2q0mx, _2q0my, _2q0mz, _2q1mx, _2bx, _2bz, _4bx, _4bz;
	float _2q0, _2q1, _2q2, _2q3;
	float _2q0q2, _2q2q3;
	float q0q0, q0q1, q0q2, q0q3;
	float q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

	// Gyroscope: rate of change of quaternion
	q_dot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
	q_dot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
	q_dot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
	q_dot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

	// Accelerometer + magnetometer feedback (skip near-zero norm to avoid NaN)
	float a_norm_sq = ax * ax + ay * ay + az * az;
	if (a_norm_sq > kNormSqEps) {

		// Normalise accelerometer
		recip_norm = inv_sqrt(a_norm_sq);
		ax *= recip_norm;
		ay *= recip_norm;
		az *= recip_norm;

		// Normalise magnetometer (skip if near-zero)
		float m_norm_sq = mx * mx + my * my + mz * mz;
		if (m_norm_sq > kNormSqEps) {
			recip_norm = inv_sqrt(m_norm_sq);
			mx *= recip_norm;
			my *= recip_norm;
			mz *= recip_norm;
		} else {
			mx = 0.0f;
			my = 0.0f;
			mz = 0.0f;
		}

		// Pre-compute repeated terms
		_2q0mx = 2.0f * q0 * mx;
		_2q0my = 2.0f * q0 * my;
		_2q0mz = 2.0f * q0 * mz;
		_2q1mx = 2.0f * q1 * mx;
		_2q0   = 2.0f * q0;
		_2q1   = 2.0f * q1;
		_2q2   = 2.0f * q2;
		_2q3   = 2.0f * q3;
		_2q0q2 = _2q0 * q2;
		_2q2q3 = _2q2 * q3;
		q0q0 = q0 * q0;
		q0q1 = q0 * q1;
		q0q2 = q0 * q2;
		q0q3 = q0 * q3;
		q1q1 = q1 * q1;
		q1q2 = q1 * q2;
		q1q3 = q1 * q3;
		q2q2 = q2 * q2;
		q2q3 = q2 * q3;
		q3q3 = q3 * q3;

		// Reference direction of Earth's magnetic field
		hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1
		     + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
		hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2
		     - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
		_2bx = sqrtf(hx * hx + hy * hy);
		_2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3
		       - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
		_4bx = 2.0f * _2bx;
		_4bz = 2.0f * _2bz;

		// Gradient descent corrective step
		s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax)
		     + _2q1 * (2.0f * q0q1 + _2q2q3 - ay)
		     - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3)
			+ _2bz * (q1q3 - q0q2) - mx)
		     + (-_2bx * q3 + _2bz * q1)
			* (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
		     + _2bx * q2 * (_2bx * (q0q2 + q1q3)
			+ _2bz * (0.5f - q1q1 - q2q2) - mz);

		s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax)
		     + _2q0 * (2.0f * q0q1 + _2q2q3 - ay)
		     - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
		     + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3)
			+ _2bz * (q1q3 - q0q2) - mx)
		     + (_2bx * q2 + _2bz * q0)
			* (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
		     + (_2bx * q3 - _4bz * q1)
			* (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

		s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax)
		     + _2q3 * (2.0f * q0q1 + _2q2q3 - ay)
		     - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
		     + (-_4bx * q2 - _2bz * q0)
			* (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
		     + (_2bx * q1 + _2bz * q3)
			* (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
		     + (_2bx * q0 - _4bz * q2)
			* (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

		s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax)
		     + _2q2 * (2.0f * q0q1 + _2q2q3 - ay)
		     + (-_4bx * q3 + _2bz * q1)
			* (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
		     + (-_2bx * q0 + _2bz * q2)
			* (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
		     + _2bx * q1 * (_2bx * (q0q2 + q1q3)
			+ _2bz * (0.5f - q1q1 - q2q2) - mz);

		// Normalise gradient step when non-zero
		float s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
		if (s_norm_sq > kNormSqEps) {
			recip_norm = inv_sqrt(s_norm_sq);
			s0 *= recip_norm;
			s1 *= recip_norm;
			s2 *= recip_norm;
			s3 *= recip_norm;

			// Apply feedback
			q_dot1 -= MADGWICK_BETA * s0;
			q_dot2 -= MADGWICK_BETA * s1;
			q_dot3 -= MADGWICK_BETA * s2;
			q_dot4 -= MADGWICK_BETA * s3;
		}
	}

	// Integrate quaternion
	q0 += q_dot1 * dt;
	q1 += q_dot2 * dt;
	q2 += q_dot3 * dt;
	q3 += q_dot4 * dt;

	// Normalise quaternion; preserve previous valid state (or re-init) if degenerate
	float q_norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
	if (!isfinite(q_norm_sq) || q_norm_sq <= kNormSqEps) {
		float prev_sq = m->q0 * m->q0 + m->q1 * m->q1 + m->q2 * m->q2 + m->q3 * m->q3;
		if (!isfinite(prev_sq) || prev_sq <= kNormSqEps) {
			madgwick_init(m);
		}
		return;
	}
	recip_norm = inv_sqrt(q_norm_sq);
	m->q0 = q0 * recip_norm;
	m->q1 = q1 * recip_norm;
	m->q2 = q2 * recip_norm;
	m->q3 = q3 * recip_norm;
}

void madgwick_get_attitude(const Madgwick *m, Attitude *a)
{
	float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
	// The chip-to-body transform in imu_raw_to_si() is a point reflection
	// (X,Y,Z) → (-X,-Y,-Z), which is improper (det=-1) and reverses the
	// frame handedness.  Madgwick operates in SO(3) so the output Euler
	// angles pick up a sign reversal on Roll and Pitch (Yaw is unaffected
	// because the Z rotation axis is preserved under reflection).
	float sinp = 2.0f * (q0 * q2 - q3 * q1);
	if (sinp > 1.0f) sinp = 1.0f;
	else if (sinp < -1.0f) sinp = -1.0f;

	a->roll  = -atan2f(2.0f * (q0 * q1 + q2 * q3),
			   1.0f - 2.0f * (q1 * q1 + q2 * q2)) * 57.2957795f;
	a->pitch = -asinf(sinp) * 57.2957795f;
	a->yaw   =  atan2f(2.0f * (q0 * q3 + q1 * q2),
			   1.0f - 2.0f * (q2 * q2 + q3 * q3)) * 57.2957795f;
}
