#ifndef TASKS_H
#define TASKS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"

/*
 * Task set for the control board.
 *
 * Five threads, one job each, all created by MX_FREERTOS_Init():
 *
 *   motor    1 kHz   encoder -> ramp -> feed-forward + PID -> PWM  (highest)
 *   cmd      event   drain CAN RX ring, apply commands, poll console
 *   imu      250 Hz  burst-read accel/gyro, mag at 20 Hz, under imu_lock
 *   can_tx   1 kHz   emit the telemetry set on a fixed slot cycle
 *   house    2 Hz    console telemetry and stack watermarks   (lowest)
 *
 * Priorities are not decoration: cmd sits above can_tx so a control input is
 * never queued behind a telemetry frame, and motor sits above both because a late
 * PWM update is a control error while a late frame is just noise.
 */

/* CubeMX entry point, kept by name: the .ioc expects to generate a call to it. */
void MX_FREERTOS_Init(void);

/* Guards g_imu_data between task_imu (writer) and task_can_tx (reader).
 * Priority inheritance is on, so a low-priority reader cannot block the writer. */
extern osMutexId_t imu_lock;

/* Task handles, exposed for stack watermark reporting. */
extern osThreadId_t task_motor_h;
extern osThreadId_t task_imu_h;
extern osThreadId_t task_can_tx_h;
extern osThreadId_t task_cmd_h;
extern osThreadId_t task_house_h;

void task_motor(void *argument);
void task_imu(void *argument);
void task_can_tx(void *argument);
void task_cmd(void *argument);
void task_house(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* TASKS_H */
