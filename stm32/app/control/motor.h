#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"
#include "pid.h"
#include "encoder.h"
#include "motor_protocol.h"

// --- Wheel ID enum ---
typedef enum {
	WHEEL_LB = 0,	// Left Back
	WHEEL_LF,	// Left Front
	WHEEL_RF,	// Right Front
	WHEEL_RB,	// Right Back
	WHEEL_COUNT
} WheelId;

// --- Per-motor descriptor ---
typedef struct {
	WheelId			 id;
	GPIO_TypeDef	*in1_port;
	uint16_t		 in1_pin;
	GPIO_TypeDef	*in2_port;
	uint16_t		 in2_pin;
	uint32_t		 pwm_channel;
	Encoder			 encoder;
	PID				 pid;
	int16_t			 setpoint_mms;	// mm/s — final target set by host
	float			 ramp_mms;	// mm/s — ramped setpoint fed to PID
	int16_t			 speed_mms;	// mm/s
	int32_t			 duty;	// [-1000, 1000]
	float			 ff;		// feed-forward gain (pwm_out per mm/s)
	int16_t			 pending_mms; // stored target during direction reversal
	uint8_t			 idle;		// 1 = fully idle, skip PID
} Wheel;

// --- Public API ---
#define kMotorCmdTimeoutMs	200u

void	motor_setup(void);
void	motor_tick(void);					 // call at 1 kHz
void	motor_set_speed(WheelId id, int16_t speed_mms);
void	motor_set_ff(WheelId id, float gain);
void	motor_stop(WheelId id);
void	motor_stop_all(void);
void	motor_cmd_watchdog_feed(void);
uint8_t	motor_cmd_timed_out(void);
Wheel*	motor_instance(WheelId id);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
