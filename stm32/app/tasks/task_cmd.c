/**
 * task_cmd.c -- event-driven command dispatch and console polling.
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

/* Defined in can_io.c: the RX interrupt notifies whoever holds this handle. */
extern TaskHandle_t g_rx_task;

void task_cmd(void *argument)
{
	// Register handle so the CAN ISR can wake us
	g_rx_task = xTaskGetCurrentTaskHandle();

	RTT_INF("task name=cmd state=started prio=%lu\n",
		(unsigned long)osPriorityAboveNormal1);

	for (;;) {
		// Block until CAN ISR notifies us (consumes the notification)
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

		// Drain all pending CAN frames
		can_bus_dispatch();

		// Also poll RTT console input
		cli_poll();
	}
}

/*
 * [2Hz] RTT telemetry output.
 *
 * Prints motor/IMU telemetry text and stack high-water marks every 500 ms.
 * Lowest priority — if the system is busy this task simply skips a beat.
 */
