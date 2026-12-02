/*
 * tasks.c -- task creation and priority assignment.
 *
 * The bodies live in task_*.c; this file owns only the set: which threads exist,
 * how much stack each gets and at what priority, plus the IMU mutex.
 */

#include "tasks.h"

#include "imu.h"

#include "FreeRTOS.h"
#include "task.h"

/*
 * IMU mutex: g_imu_data is written by task_imu and read by task_can_tx. Priority
 * inheritance keeps a low-priority reader from blocking the writer.
 */
osMutexId_t imu_lock;
const osMutexAttr_t imu_lock_attr = {
	.name      = "imu_lock",
	.attr_bits = osMutexPrioInherit,
};

/* ---------------------------------------------------------------------------
 * Thread set. Stack sizes are in bytes (CMSIS-RTOS2), priorities are CMSIS ones.
 * ------------------------------------------------------------------------- */

/* 1 kHz wheel control: encoder -> ramp -> feed-forward + PID -> PWM. */
osThreadId_t task_motor_h;
const osThreadAttr_t task_motor_attr = {
	.name       = "motor",
	.stack_size = 768,
	.priority   = osPriorityHigh,
};

/* 250 Hz IMU acquisition; above normal so a burst read cannot be starved. */
osThreadId_t task_imu_h;
const osThreadAttr_t task_imu_attr = {
	.name       = "imu",
	.stack_size = 1024,
	.priority   = osPriorityAboveNormal,
};

/* 1 kHz telemetry slot cycle. Below cmd: a stale frame is noise, a stale setpoint is not. */
osThreadId_t task_can_tx_h;
const osThreadAttr_t task_can_tx_attr = {
	.name       = "can_tx",
	.stack_size = 768,
	.priority   = osPriorityNormal,
};

/*
 * Event driven command dispatch. Above can_tx (24) so a setpoint is never queued
 * behind a telemetry frame, below motor (40) because it only writes a setpoint -
 * the real-time work happens in the control loop.
 */
osThreadId_t task_cmd_h;
const osThreadAttr_t task_cmd_attr = {
	.name       = "cmd",
	.stack_size = 1024,
	.priority   = osPriorityAboveNormal1,  // 33
};

/* 2 Hz housekeeping: console telemetry and stack watermarks. */
osThreadId_t task_house_h;
const osThreadAttr_t task_house_attr = {
	.name       = "house",
	.stack_size = 768,
	.priority   = osPriorityLow,
};

/**
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void)
{
		imu_lock = osMutexNew(&imu_lock_attr);




	/* Create the thread(s) */
	task_motor_h = osThreadNew(task_motor, NULL, &task_motor_attr);
	task_imu_h   = osThreadNew(task_imu,   NULL, &task_imu_attr);
	task_can_tx_h = osThreadNew(task_can_tx, NULL, &task_can_tx_attr);
	task_cmd_h   = osThreadNew(task_cmd, NULL, &task_cmd_attr);
	task_house_h   = osThreadNew(task_house, NULL, &task_house_attr);


}

