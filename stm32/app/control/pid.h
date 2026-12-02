#ifndef __PID_H__
#define __PID_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct {
    float Kp, Ki, Kd;
    float i_acc;
    float err_prev;
    float i_split;   // |error| > this -> reset i_acc (i_acc separation)
    float i_limit;     // clamp |i_acc| to this (anti-windup, = 0.8*out_hi/Ki)
    float deadband;         // |error| < this -> output 0
    float out_lo, out_hi; // output clamp (suggest +-1000)
} PID;

void pid_setup(PID *pid, float Kp, float Ki, float Kd);
float pid_step(PID *pid, float setpoint, float measurement, float dt);
void pid_clear(PID *pid);
void pid_configure(PID *pid, float Kp, float Ki, float Kd);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H__ */
