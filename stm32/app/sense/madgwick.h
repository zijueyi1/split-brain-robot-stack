#ifndef __MADGWICK_H__
#define __MADGWICK_H__

#ifdef __cplusplus
extern "C" {
#endif

// Madgwick AHRS — quaternion attitude from gyro + accel + mag.
//
// Split out of imu.h because it is arithmetic, not a device: it takes SI inputs
// (rad/s, m/s², µT) and a sample period, and knows nothing about I2C or registers.
// The chip layer in imu.c feeds it; tlm.c reads the result.

#define MADGWICK_BETA		0.1f		// gyroscope noise weight
#define MADGWICK_SAMPLE_HZ	200.0f

// Euler angles in degrees
typedef struct {
	float	roll;		// X-axis rotation
	float	pitch;		// Y-axis rotation
	float	yaw;		// Z-axis rotation (drifting without GPS)
} Attitude;

// Madgwick filter state (quaternion)
typedef struct {
	float	q0, q1, q2, q3;
} Madgwick;

void madgwick_init(Madgwick *m);
void madgwick_update(Madgwick *m,
		     float gx, float gy, float gz,	// rad/s
		     float ax, float ay, float az,	// m/s²
		     float mx, float my, float mz,	// µT
		     float dt);				// seconds
void madgwick_get_attitude(const Madgwick *m, Attitude *a);

#ifdef __cplusplus
}
#endif

#endif /* __MADGWICK_H__ */
