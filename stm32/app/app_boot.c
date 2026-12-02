#include "app_boot.h"

#include "can_bus.h"
#include "imu.h"
#include "motor.h"
#include "rtt_console.h"
#include "rtt_debug.h"

void app_init(void)
{
	motor_setup();
	cli_init();

	if (imu_init() == 0) {
		g_imu_ready = 1;
	}
	if (g_imu_ready) {
		/* ~1 s of sampling; the chassis must be still while this runs. */
		imu_calibrate_gyro();
	}

	can_bus_start();
}
