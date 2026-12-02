/**
 * task_can_tx.c -- 1 kHz telemetry emitter on a fixed 8-slot cycle.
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

void task_can_tx(void *argument)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();
	static uint8_t  slot;
	static uint8_t  cnt_slot1;   // 0x202 phase counter
	static uint8_t  cnt_slot4;   // 0x205 phase counter
	static uint16_t cnt_slot5;   // 0x206 phase counter
	uint8_t buf[8];
	Wheel *m;

	RTT_INF("task name=can_tx state=started prio=%lu\n",
		(unsigned long)osPriorityNormal);

	for (;;) {
		if (g_bus_mode == 0) {
			// Snapshot IMU data under mutex
			ImuData imu_snap;
			osMutexAcquire(imu_lock, osWaitForever);
			imu_snap = g_imu_data;
			osMutexRelease(imu_lock);

			// Snapshot motor speed/PWM (int16 atomic on M4; copy together
			// to avoid racing across slots)
			int16_t spd[4], pwm[4];
			for (int i = 0; i < 4; i++) {
				m = motor_instance((WheelId)i);
				spd[i] = m->speed_mms;
				pwm[i] = (int16_t)m->duty;
			}

			switch (slot) {
			case 0: // 0x201: all 4 wheel speeds — 125 Hz
				for (int i = 0; i < 4; i++)
					put_le16(&buf[i * 2], spd[i]);
				can_tx(CANID_WHEEL_SPEED, buf, 8);
				break;

			case 1: // 0x202: all 4 PWM — ~10 Hz
				cnt_slot1++;
				if (cnt_slot1 >= 12) {
					cnt_slot1 = 0;
					for (int i = 0; i < 4; i++)
						put_le16(&buf[i * 2], pwm[i]);
					can_tx(CANID_WHEEL_DUTY, buf, 8);
				}
				break;

			case 2: case 6: // 0x203: Accel — 250 Hz
				if (g_imu_ready) {
					put_le16(&buf[0], imu_snap.accel[0]);
					put_le16(&buf[2], imu_snap.accel[1]);
					put_le16(&buf[4], imu_snap.accel[2]);
					can_tx(CANID_ACCEL_RAW, buf, 6);
				}
				break;

			case 3: case 7: // 0x204: Gyro — 250 Hz
				if (g_imu_ready) {
					put_le16(&buf[0], imu_snap.gyro[0]);
					put_le16(&buf[2], imu_snap.gyro[1]);
					put_le16(&buf[4], imu_snap.gyro[2]);
					can_tx(CANID_GYRO_RAW, buf, 6);
				}
				break;

			case 4: // 0x205: Mag+Temp — ~20 Hz
				cnt_slot4++;
				if (cnt_slot4 >= 6) {
					cnt_slot4 = 0;
					if (g_imu_ready) {
						put_le16(&buf[0], imu_snap.mag[0]);
						put_le16(&buf[2], imu_snap.mag[1]);
						put_le16(&buf[4], imu_snap.mag[2]);
						put_le16(&buf[6], imu_snap.temp);
						can_tx(CANID_MAG_RAW, buf, 8);
					}
				}
				break;

			case 5: // 0x206: System status — 1 Hz
				cnt_slot5++;
				if (cnt_slot5 >= 125) {
					cnt_slot5 = 0;
					put_le16(&buf[2], 0); // reserved (battery ADC TODO)
					buf[0] = can_status_bits();
					buf[1] = can_fault_code();
					can_tx(CANID_HEALTH, buf, 4);
				}
				break;
			}
			slot = (slot + 1) & 7;

		} else if (g_bus_mode == 1) {
			can_tx_probe();
		}

		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
	}
}

/*
 * Event-driven CAN command dispatch.
 *
 * Blocks on ulTaskNotifyTake() — woken by CAN RX ISR via
 * vTaskNotifyGiveFromISR().  Each wakeup drains the ring buffer completely
 * (can_bus_dispatch() runs while(rx_pop) internally).
 *
 * Also polls RTT console input for debug commands.
 */
