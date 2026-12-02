#ifndef CAN_CODEC_H
#define CAN_CODEC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Payload layer of the MCU <-> host bus.
 *
 * Direction of travel matters for every entry point:
 *
 *   host -> MCU   can_tx_halt()      asserts / clears the halt latch
 *                 (dispatch inside can_bus_dispatch())
 *   MCU -> host   can_tx_probe()     diagnostic burst on the wheel-speed id
 *                 can_tx_health()    flags + fault code, 1 Hz
 *                 can_status_bits()  builds the flag byte for the caller
 *
 * The decoded command path lives in can_bus_dispatch() because it is the mirror
 * image of the encoders and keeping the two next to each other is the point of the
 * identifier table.
 */

/* Clear latched state: halt and fault. Called once at bus bring-up. */
void can_codec_reset(void);

/* [event] halt frame: 0 = clear, 1 = assert. See HALT_ASSERT / HALT_CLEAR. */
int can_tx_halt(uint8_t state);

/* [event] loop tuning frame: one gain of one wheel. */
int can_tx_tune(uint8_t wheel, uint8_t gain_id, float value);

/* Probe mode: emit one frame per g_probe_period_ms instead of the telemetry set. */
extern uint32_t g_probe_period_ms;
extern int      g_bus_mode;          /* 0 = telemetry, 1 = probe */
int  can_tx_probe(void);

/* Health frame, 1 Hz from the TX scheduler. */
int  can_tx_health(void);

/* Status byte and last fault code, shared with the health frame and the console. */
uint8_t can_status_bits(void);
uint8_t can_fault_code(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_CODEC_H */
