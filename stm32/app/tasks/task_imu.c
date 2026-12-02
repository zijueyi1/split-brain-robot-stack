/**
 * task_imu.c -- 250 Hz sensor acquisition, 20 Hz magnetometer.
 */

#include "tasks.h"

#include "can_bus.h"
#include "can_codec.h"
#include "imu.h"
#include "motor.h"
#include "rtt_console.h"
#include "rtt_debug.h"

#include "FreeRTOS.h"
#include "task.h"

void task_imu(void *argument)
{
	static Madgwick ahrs;
	TickType_t xLastWakeTime = xTaskGetTickCount();
	uint32_t last_ahrs_ms = 0;
	uint8_t ahrs_have_prev = 0;

	madgwick_init(&ahrs);
	RTT_INF("task name=imu state=started prio=%lu\n",
		(unsigned long)osPriorityAboveNormal);

	for (;;) {
		if (g_imu_ready) {
			ImuRaw6Axis raw;
			if (imu_read_6axis(&raw) == 0) {
				uint32_t now = HAL_GetTick();
				ImuData snap;

				// Lock → write → unlock (critical section ~2 µs)
				osMutexAcquire(imu_lock, osWaitForever);
				g_imu_data.accel[0] = -raw.accel[0];
				g_imu_data.accel[1] = +raw.accel[1];
				g_imu_data.accel[2] = -raw.accel[2];
				g_imu_data.gyro[0]  = -raw.gyro[0] - g_gyro_bias[0];
				g_imu_data.gyro[1]  = +raw.gyro[1] - g_gyro_bias[1];
				g_imu_data.gyro[2]  = -raw.gyro[2] - g_gyro_bias[2];
				g_imu_data.temp      = raw.temp;
				snap = g_imu_data;
				osMutexRelease(imu_lock);

				// Mag @ 20Hz
				static uint32_t last_mag_ms;
				if (g_mag_available && now - last_mag_ms >= MAG_READ_MS) {
					ImuRawMag raw_mag;
					if (imu_read_mag(&raw_mag) == 0) {
						osMutexAcquire(imu_lock, osWaitForever);
						g_imu_data.mag[0] = -raw_mag.mag[1];
						g_imu_data.mag[1] = +raw_mag.mag[0];
						g_imu_data.mag[2] = +raw_mag.mag[2];
						snap.mag[0] = g_imu_data.mag[0];
						snap.mag[1] = g_imu_data.mag[1];
						snap.mag[2] = g_imu_data.mag[2];
						osMutexRelease(imu_lock);
					}
					last_mag_ms = now;
				}

				float dt;
				if (!ahrs_have_prev) {
					dt = 0.004f;
					ahrs_have_prev = 1;
				} else {
					uint32_t delta_ms = now - last_ahrs_ms;
					if (delta_ms == 0u) {
						dt = 0.004f;
					} else {
						if (delta_ms > 50u) delta_ms = 50u;
						dt = (float)delta_ms * 0.001f;
					}
				}
				last_ahrs_ms = now;

				float gx = ((float)snap.gyro[0] / kGyroLsbPerDps) * kDegToRad;
				float gy = ((float)snap.gyro[1] / kGyroLsbPerDps) * kDegToRad;
				float gz = ((float)snap.gyro[2] / kGyroLsbPerDps) * kDegToRad;
				float ax = ((float)snap.accel[0] / kAccelLsbPerG) * kGravityMps2;
				float ay = ((float)snap.accel[1] / kAccelLsbPerG) * kGravityMps2;
				float az = ((float)snap.accel[2] / kAccelLsbPerG) * kGravityMps2;
				float mx = g_mag_available ? ((float)snap.mag[0] * kMagUtPerLsb) : 0.0f;
				float my = g_mag_available ? ((float)snap.mag[1] * kMagUtPerLsb) : 0.0f;
				float mz = g_mag_available ? ((float)snap.mag[2] * kMagUtPerLsb) : 0.0f;

				Attitude att;
				madgwick_update(&ahrs, gx, gy, gz, ax, ay, az, mx, my, mz, dt);
				madgwick_get_attitude(&ahrs, &att);

				osMutexAcquire(imu_lock, osWaitForever);
				g_attitude = att;
				osMutexRelease(imu_lock);
			}
		}
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(4));
	}
}

/*
 * [1kHz] CAN TX slot scheduler.
 *
 * 8-slot round-robin at 1 ms per slot (8 ms full cycle):
 *   0: 0x201 motor speeds 125 Hz
 *   1: 0x202 motor PWM     10 Hz
 *   2,6: 0x203 accel      250 Hz
 *   3,7: 0x204 gyro       250 Hz
 *   4: 0x205 mag+temp      20 Hz
 *   5: 0x206 system status  1 Hz
 *
 * Takes stack snapshots of IMU and motor data under brief locks to avoid
 * reading partially-updated data mid-encode.
 */
