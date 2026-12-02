/**
 * task_motor.c -- 1 kHz wheel control loop, highest priority in the system.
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

// ---------------------------------------------------------------------------
// Task implementations
// ---------------------------------------------------------------------------

/*
 * [1kHz] Wheel PID + encoder control.
 *
 * vTaskDelayUntil provides precise 1ms period.  On a 168 MHz Cortex-M4 the
 * motor_tick() takes ~20 µs, so this task is active < 2 % of the
 * time and blocks (sleeps) the remaining ~98 %.
 */
void task_motor(void *argument)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();
	RTT_INF("task name=motor state=started prio=%lu\n",
		(unsigned long)osPriorityHigh);

	for (;;) {
		motor_tick();
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
	}
}

/*
 * [250Hz] IMU data acquisition.
 *
 * Reads accelerometer + gyroscope every 4 ms (14-byte burst, ~300 µs on
 * I2C1 @ 400 kHz).  Magnetometer is read at 20 Hz (every 50 ms) internally
 * via HAL_GetTick gating.
 *
 * Holds imu_lock while writing g_imu_data.  IMU I2C read is done outside
 * the lock to keep the critical section short.
 */
