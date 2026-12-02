/**
 * task_house.c -- housekeeping: telemetry line and stack watermarks, 2 Hz.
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

void task_house(void *argument)
{
	RTT_INF("task name=house state=started prio=%lu\n",
		(unsigned long)osPriorityLow);

	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(500));

		// Print stack high-water marks for all tasks (debug / tuning)
		
		RTT_INF("tlm stack_free motor=%lu imu=%lu can_tx=%lu cmd=%lu house=%lu\n",
			(unsigned long)uxTaskGetStackHighWaterMark(task_motor_h),
			(unsigned long)uxTaskGetStackHighWaterMark(task_imu_h),
			(unsigned long)uxTaskGetStackHighWaterMark(task_can_tx_h),
			(unsigned long)uxTaskGetStackHighWaterMark(task_cmd_h),
			(unsigned long)uxTaskGetStackHighWaterMark(task_house_h));

		// Existing telemetry output

			// CPU runtime stats (per-task runtime %)
			{
				static char rt_buf[512];
				vTaskGetRunTimeStats(rt_buf);
				RTT_INF("tlm runtime %s", rt_buf);
			}
		tlm_pump();
	}
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

