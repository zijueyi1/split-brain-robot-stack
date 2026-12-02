#ifndef APP_BOOT_H
#define APP_BOOT_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Brings up everything that lives above the CubeMX peripheral initialisation:
 * motor driver, console, IMU (including the stationary gyro calibration) and the
 * CAN link layer. Call once from main(), after the MX_*_Init() calls and before
 * the RTOS scheduler starts.
 *
 * Ordering matters and is deliberate:
 *   1. motors first, so PWM outputs are defined before any task can run;
 *   2. console next, so failures below are visible;
 *   3. IMU, because gyro bias calibration needs the board stationary - it takes
 *      about a second and must not overlap with motor activity;
 *   4. CAN last: it starts the RX interrupt, and the ISR notifies a task that does
 *      not exist yet, which is safe only because the ring buffer absorbs frames.
 */
void app_init(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_BOOT_H */
