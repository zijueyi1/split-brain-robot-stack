#ifndef WHEEL_CALIB_H
#define WHEEL_CALIB_H

#ifdef __cplusplus
extern "C" {
#endif


/*
 * Per-vehicle calibration table.
 *
 * Everything here is a property of one chassis, not of the firmware: wheel geometry,
 * encoder resolution, feed-forward slope per wheel, and the default loop gains. Using
 * a table rather than a single #define lets a second chassis swap parameters in one
 * header without editing the control loop.
 *
 * No measurement on this hardware was made by me: these constants come from open-loop
 * chassis calibration data rather than tests on this board, so re-fit them per vehicle
 * before trusting them - see docs/scope-and-limits.md, "Lineage of the numbers".
 */

/* --- drivetrain geometry --- */
#define kWheelDiameterMm        65.0f
#define kWheelCircumferenceMm   (3.14159265f * kWheelDiameterMm)

/* Wheel shaft : wheel. A 30:1 gearbox on a 65 mm wheel. */
#define kGearRatio              30u

/* Quadrature counts per motor revolution: 11 lines x 4 edges. */
#define kEncoderCpr             44

/* Speed measurement window, in 1 kHz control ticks (10 ticks = 10 ms). */
#define kSpeedWindowMs          10

/*
 * Feed-forward slope per wheel, in PWM counts per mm/s.
 *
 * One baseline value (1.24, from a bench fit on a loaded chassis) seeds all four
 * entries; per-wheel entries are kept separate because wheel 2 and wheel 4 of a
 * four-wheel chassis rarely share identical friction. Re-fit if a wheel lags.
 */
#define kWheelCount 4

static const float kWheelFf[kWheelCount] = { 1.24f, 1.24f, 1.24f, 1.24f };

/* --- loop defaults, mm/s domain --- */
static const float kLoopGainKp = 4.0f;
static const float kLoopGainKi = 5.0f;
static const float kLoopGainKd = 0.01f;

/*
 * Integral clamp as a fraction of the output range: the I term may never exceed
 * this share of full authority, so a stuck wheel cannot wind the loop up.
 */
#define kIntegralWindupRatio    0.8f

/* Output rails, in PWM counts (the PID works in the -1000..1000 domain). */
#define kLoopOutLimit           1000.0f

/* Integral separation threshold, mm/s: beyond this the I term is held at zero. */
#define kIntegralSplitMms       50.0f

/* Error dead band, mm/s: below this the output is forced to zero. */
#define kLoopDeadbandMms        3.0f

/*
 * PWM timer facts (TIM1, 168 MHz, prescaler 1, period 16799 -> ~10 kHz carrier).
 * The duty ceiling is a driver protection limit, not a preference: TB6612 and the
 * motors are rated for about 60 % of the carrier period at this frequency.
 */
#define kPwmPeriod       16799u
#define kPwmDutyMax      10079u    /* 60 % of kPwmPeriod */
#define kPwmDutyMin      840u      /* 5 % of kPwmPeriod: below this the bridge stalls */
#define kPwmOutLimit     1000

/* --- ramp limits, mm/s per 1 ms tick (0.5 -> 500 mm/s^2 of acceleration) --- */
#define kRampUpMmsPerTick       0.5f
#define kRampDownMmsPerTick     1.0f

/* Control period of the 1 kHz task. */
#define kControlPeriodSec       0.001f

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_CALIB_H */
