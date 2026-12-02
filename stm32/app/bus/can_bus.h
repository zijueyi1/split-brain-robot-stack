#ifndef CAN_BUS_H
#define CAN_BUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"
#include "bsp_can.h"

// ---------------------------------------------------------------------------
// CAN message IDs
// 0x1xx = control (smaller ID → higher arbitration priority)
// 0x2xx = telemetry
// ---------------------------------------------------------------------------
#define CANID_DRIVE_SETPOINT	0x101	// RK3588→STM32: 4-motor speed targets (100Hz)
#define CANID_HALT		0x102	// RK3588→STM32: emergency stop (event)
#define CANID_LOOP_TUNE	0x103	// RK3588→STM32: PID parameter tuning (event)
#define CANID_WHEEL_SPEED	0x201	// STM32→RK3588: 4-wheel speeds, DLC=8 (125Hz)
#define CANID_WHEEL_DUTY	0x202	// STM32→RK3588: 4-wheel PWM, DLC=8 (10.417Hz)
#define CANID_ACCEL_RAW	0x203	// STM32→RK3588: Accel raw ADC (body frame), DLC=6 (250Hz)
#define CANID_GYRO_RAW	0x204	// STM32→RK3588: Gyro raw ADC (body frame), DLC=6 (250Hz)
#define CANID_MAG_RAW		0x205	// STM32→RK3588: Mag raw ADC + Temp raw, DLC=8 (20.833Hz)
#define CANID_HEALTH	0x206	// STM32→RK3588: system status + battery, DLC=4 (1Hz)
// Scale: Accel/8192*9.80665=m/s², Gyro/65.536=°/s, Mag*0.15=µT, Temp/333.87+21=°C

// ---------------------------------------------------------------------------
// Estop command codes (0x102 data[0])
// ---------------------------------------------------------------------------
#define HALT_ASSERT		0x01
#define HALT_CLEAR		0x00

// ---------------------------------------------------------------------------
// System status flags (0x206 data[0])
// ---------------------------------------------------------------------------
#define STATUS_BIT_HALT		(1 << 0)
#define STATUS_BIT_FAULT		(1 << 1)
#define STATUS_BIT_IMU_OK	(1 << 2)
#define STATUS_BIT_BATT_LOW	(1 << 3)

// ---------------------------------------------------------------------------
// Application fault bits (0x206 data[1], bitmask)
// ---------------------------------------------------------------------------
#define FAULT_BIT_CMD_TIMEOUT	(1u << 0)	// 0x01: no fresh 0x101 command within watchdog window
#define FAULT_BIT_IMU_INIT	(1u << 1)	// 0x02: IMU register write or readback failure

// ---------------------------------------------------------------------------
// RX ring buffer — decouples ISR from main loop
// Depth must outpace worst-case interrupt burst (3 frames × 200Hz burst = 600
// frames/sec, main loop drains at ~1000 Hz → 64 is generous).
// ---------------------------------------------------------------------------
#define CAN_RX_RING_DEPTH	64

typedef struct {
	CAN_RxHeaderTypeDef	header;
	uint8_t			data[8];
} CanFrame;

typedef struct {
	CanFrame		buf[CAN_RX_RING_DEPTH];
	volatile uint32_t	head;	// ISR writes
	uint32_t		tail;	// main loop reads
} CanRxRing;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

// Helper: pack int16 into buf (little-endian)
static inline void put_le16(uint8_t *buf, int16_t v)
	{ buf[0] = (uint8_t)v; buf[1] = (uint8_t)(v >> 8); }

// One-time initialisation: start CAN peripheral, config filter, activate
// interrupt notification. Must be called after bsp_can_init() and before
// any TX/RX.
void can_bus_start(void);

// Loopback probe: force LBKM on CAN1, send one frame at 0x555, read it back,
// then reset the peripheral so bsp_can_init() starts clean. Logs one verdict
// line and returns nothing - it is a bring-up gate, not a test suite.
// Defined in can_selftest.c.
void can_self_test(void);

// Send one CAN frame (non-blocking). Returns 0 on success, -1 if all
// mailboxes full (frame dropped). Clears completed mailboxes first.
int  can_tx(uint32_t std_id, const uint8_t *data, uint8_t dlc);

// Called from main loop — pops frames from ring buffer, decodes and
// dispatches: 0x101→motor_set_speed, 0x102→motor_stop_all,
// 0x103→motor_set_ff / PID tuning.
void can_bus_dispatch(void);

// Interrupt callback — enqueues received frame into ring buffer.
// Called by HAL_CAN_IRQHandler() from CAN1_RX0_IRQHandler context.
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

// Ring primitives. Push runs in the CAN ISR, pop in the RX task; the payload
// layer owns the loop, the transport owns the storage.
void rx_push(const CanFrame *f);
int         rx_pop(CanFrame *f);

// Ring buffer helpers (also exposed for debug/diagnostic)
int  can_rx_ring_empty(void);
int  can_rx_ring_full(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_BUS_H */
