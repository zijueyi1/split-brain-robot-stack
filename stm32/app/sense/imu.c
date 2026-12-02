/*
 * imu.c -- MPU9250 / MPU6500 + AK8963 chip layer over I2C1.
 *
 * Everything here is about the two devices: bus recovery, register reads and
 * writes, the bring-up sequence, the gyro bias calibration, and the two burst
 * reads. The attitude filter that consumes these numbers lives in madgwick.c.
 *
 * The magnetometer is optional by design: if AK8963 does not answer its WHO_AM_I,
 * g_mag_available stays 0 and the board runs 6-axis instead of refusing to start.
 */

#include "imu.h"
#include "bsp_i2c.h"
#include "rtt_console.h"
#include <math.h>
#include <string.h>
#include "rtt_debug.h"

extern I2C_HandleTypeDef hi2c1;

// --- Global state ---
ImuData		g_imu_data;
Attitude	g_attitude;
uint8_t		g_imu_ready;
uint8_t		g_imu_fault;
uint8_t		g_mag_available;
int16_t		g_gyro_bias[3];		// gyro zero-offset (raw ADC, body frame)

// --- Static helpers ---

static HAL_StatusTypeDef reg_read(uint8_t dev_addr, uint8_t reg, uint8_t *val)
{
	return HAL_I2C_Mem_Read(&hi2c1, dev_addr, reg,
				I2C_MEMADD_SIZE_8BIT, val, 1,
				HAL_MAX_DELAY);
}

static HAL_StatusTypeDef reg_write(uint8_t dev_addr, uint8_t reg, uint8_t val)
{
	return HAL_I2C_Mem_Write(&hi2c1, dev_addr, reg,
				 I2C_MEMADD_SIZE_8BIT, &val, 1,
				 HAL_MAX_DELAY);
}

static HAL_StatusTypeDef burst_read(uint8_t dev_addr, uint8_t start_reg, uint8_t *buf, uint8_t len)
{
	return HAL_I2C_Mem_Read(&hi2c1, dev_addr, start_reg,
				I2C_MEMADD_SIZE_8BIT, buf, len,
				HAL_MAX_DELAY);
}

// --- Public API ---

// I2C bus recovery: bit-bang SCL to release a stuck SDA (e.g. MPU9250 holding it low
// after an incomplete transaction). Standard I2C spec §3.1.16 recovery procedure.
static int i2c_bus_recover(void)
{
	GPIO_InitTypeDef gpio = {0};
	int sda_stuck;

	// Switch SCL(PB6) and SDA(PB7) to GPIO open-drain
	gpio.Pin  = GPIO_PIN_6 | GPIO_PIN_7;
	gpio.Mode = GPIO_MODE_OUTPUT_OD;
	gpio.Pull = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &gpio);

	// Check if SDA is stuck low
	sda_stuck = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET);

	if (sda_stuck) {
		// Toggle SCL up to 9 times to clock out any hung transaction
		for (int i = 0; i < 9; i++) {
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
			for (volatile int d = 0; d < 100; d++) {}
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
			for (volatile int d = 0; d < 100; d++) {}
			// If SDA released, send a STOP (SDA ↑ while SCL ↑) and stop
			if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) != GPIO_PIN_RESET) {
				HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
				for (volatile int d = 0; d < 100; d++) {}
				HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
				break;
			}
		}
	}

	// Restore I2C alternate function
	gpio.Mode      = GPIO_MODE_AF_OD;
	gpio.Pull      = GPIO_NOPULL;
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF4_I2C1;
	HAL_GPIO_Init(GPIOB, &gpio);

	// Re-init I2C peripheral
	HAL_I2C_Init(&hi2c1);

	return sda_stuck;
}

int imu_init(void)
{
	uint8_t who = 0;
	uint8_t cfg = 0;
	HAL_StatusTypeDef status = HAL_ERROR;
	int retry;

	g_imu_ready = 0;
	g_imu_fault = 0;
	g_mag_available = 0;

	// 0. Recover potentially stuck I2C bus
	int was_stuck = i2c_bus_recover();
	if (was_stuck)
		RTT_ERR("err imu event=i2c_stuck action=recovered\n");

	// 1. Check WHO_AM_I (0x75): retry up to 3 times
	for (retry = 0; retry < 3; retry++) {
		if (retry > 0) {
			RTT_ERR("imu event=whoami_retry n=%d\n", retry);
			i2c_bus_recover();
			HAL_Delay(100);
		}
		status = reg_read(MPU9250_I2C_ADDR, MPU9250_WHO_AM_I, &who);
		if (status == HAL_OK && (who == 0x71 || who == 0x70))
			break;
	}
	if (retry >= 3) {
		RTT_ERR("err imu event=whoami_fail retries=%d hal=%d val=0x%02X\n",
				  retry, status, who);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}
	RTT_INF("imu event=whoami_ok val=0x%02X part=%s%s\n", who,
			  who == 0x71 ? "mpu9250" : "mpu6500",
			  retry > 0 ? " note=retried" : "");

	// 2. Wake up: clear sleep bit
	status = reg_write(MPU9250_I2C_ADDR, MPU9250_PWR_MGMT_1, 0x00);
	if (status != HAL_OK) {
		RTT_ERR("err imu event=reg_write reg=0x%02X hal=%d\n", MPU9250_PWR_MGMT_1, status);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}
	HAL_Delay(10);

	// 3. DLPF config: 92Hz bandwidth (gyro & accel)
	status = reg_write(MPU9250_I2C_ADDR, MPU9250_CONFIG, 0x02);
	if (status != HAL_OK) {
		RTT_ERR("err imu event=reg_write reg=0x%02X hal=%d\n", MPU9250_CONFIG, status);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}

	// 4. Sample rate divider: 0 → internal sample rate = 1kHz
	status = reg_write(MPU9250_I2C_ADDR, MPU9250_SMPLRT_DIV, 0x00);
	if (status != HAL_OK) {
		RTT_ERR("err imu event=reg_write reg=0x%02X hal=%d\n", MPU9250_SMPLRT_DIV, status);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}

	// 5. Gyro ±500°/s (0x08) and readback verification
	//    Register FS_SEL: 0x00=±250, 0x08=±500, 0x10=±1000, 0x18=±2000
	//    Chosen: ±500°/s — 4x better resolution than default ±2000,
	//    still 2.5x headroom over worst-case robot turn (~200°/s).
	status = reg_write(MPU9250_I2C_ADDR, MPU9250_GYRO_CONFIG, 0x08);
	if (status != HAL_OK) {
		RTT_ERR("err imu event=reg_write reg=0x%02X hal=%d\n", MPU9250_GYRO_CONFIG, status);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}
	status = reg_read(MPU9250_I2C_ADDR, MPU9250_GYRO_CONFIG, &cfg);
	if (status != HAL_OK || (cfg & 0x18u) != 0x08u) {
		RTT_ERR("err imu event=verify_fail reg=0x%02X hal=%d val=0x%02X\n",
			MPU9250_GYRO_CONFIG, status, cfg);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}

	// 6. Accel ±4g (0x08) and readback verification
	//    Register AFS_SEL: 0x00=±2g, 0x08=±4g, 0x10=±8g, 0x18=±16g
	//    Chosen: ±4g — 4x better resolution than default ±16g,
	//    handles normal driving (<0.5g) and bump shocks (<3g) without clipping.
	status = reg_write(MPU9250_I2C_ADDR, MPU9250_ACCEL_CONFIG, 0x08);
	if (status != HAL_OK) {
		RTT_ERR("err imu event=reg_write reg=0x%02X hal=%d\n", MPU9250_ACCEL_CONFIG, status);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}
	status = reg_read(MPU9250_I2C_ADDR, MPU9250_ACCEL_CONFIG, &cfg);
	if (status != HAL_OK || (cfg & 0x18u) != 0x08u) {
		RTT_ERR("err imu event=verify_fail reg=0x%02X hal=%d val=0x%02X\n",
			MPU9250_ACCEL_CONFIG, status, cfg);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}

	// 7. Enable I2C bypass to access AK8963
	status = reg_write(MPU9250_I2C_ADDR, MPU9250_INT_PIN_CFG, 0x02);
	if (status != HAL_OK) {
		RTT_ERR("err imu event=reg_write reg=0x%02X hal=%d\n", MPU9250_INT_PIN_CFG, status);
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}
	HAL_Delay(10);

	// 8. Check AK8963 WHO_AM_I (0x00 → 0x48)
	//    Graceful degradation: if absent, still run 6-axis (accel+gyro only)
	status = reg_read(AK8963_I2C_ADDR, AK8963_WHO_AM_I, &who);
	if (status != HAL_OK || who != 0x48) {
		g_mag_available = 0;
		RTT_INF("imu event=mag_absent hal=%d val=0x%02X axes=6\n",
				  status, who);
		RTT_INF("imu event=init_done axes=6 mag=none\n");
		return 0;
	}
	g_mag_available = 1;
	RTT_INF("imu event=mag_ok val=0x%02X\n", who);

	// 9. AK8963 continuous mode 2 (100Hz)
	status = reg_write(AK8963_I2C_ADDR, AK8963_CNTL1, 0x16);
	if (status != HAL_OK) {
		RTT_ERR("err imu event=reg_write reg=0x%02X hal=%d\n", AK8963_CNTL1, status);
		g_mag_available = 0;
		g_imu_ready = 0;
		g_imu_fault = 1;
		return -1;
	}
	HAL_Delay(10);

	RTT_INF("imu event=init_done axes=9 accel=4g gyro=500dps mag=100hz\n");
	return 0;
}

void imu_calibrate_gyro(void)
{
#define CALIB_SAMPLES	200	// 1 second @ 200Hz
#define CALIB_DISCARD	30	// discard first 150ms (DLPF settling)

	ImuRaw6Axis raw;
	int32_t	sum[3] = {0, 0, 0};
	int	valid = 0;

	RTT_INF("imu event=bias_start hint=keep_still\n");

	for (int i = 0; i < CALIB_SAMPLES + CALIB_DISCARD; i++) {
		if (imu_read_6axis(&raw) != 0) continue;

		if (i < CALIB_DISCARD) {
			HAL_Delay(5);
			continue;
		}

		// same coordinate transform as task_imu_250hz:
		//   body = (-chip_X, +chip_Y, -chip_Z)
		sum[0] += (int32_t)-raw.gyro[0];
		sum[1] += (int32_t)+raw.gyro[1];
		sum[2] += (int32_t)-raw.gyro[2];
		valid++;

		HAL_Delay(5);	// 5ms → 200Hz
	}

	if (valid < 50) {
		RTT_ERR("err imu event=bias_failed samples=%d bias=0\n", valid);
		return;
	}

	g_gyro_bias[0] = (int16_t)(sum[0] / valid);
	g_gyro_bias[1] = (int16_t)(sum[1] / valid);
	g_gyro_bias[2] = (int16_t)(sum[2] / valid);

	RTT_INF("imu event=bias_done x=%d y=%d z=%d samples=%d\n",
		g_gyro_bias[0], g_gyro_bias[1], g_gyro_bias[2], valid);
}

int imu_read_6axis(ImuRaw6Axis *raw)
{
	uint8_t buf[14];
	HAL_StatusTypeDef status;

	status = burst_read(MPU9250_I2C_ADDR, MPU9250_ACCEL_XOUT_H, buf, 14);
	if (status != HAL_OK) return -1;

	// Parse big-endian: accel(6) + temp(2) + gyro(6)
	raw->accel[0] = (int16_t)((buf[0] << 8) | buf[1]);
	raw->accel[1] = (int16_t)((buf[2] << 8) | buf[3]);
	raw->accel[2] = (int16_t)((buf[4] << 8) | buf[5]);
	raw->temp     = (int16_t)((buf[6] << 8) | buf[7]);
	raw->gyro[0]  = (int16_t)((buf[8] << 8) | buf[9]);
	raw->gyro[1]  = (int16_t)((buf[10] << 8) | buf[11]);
	raw->gyro[2]  = (int16_t)((buf[12] << 8) | buf[13]);

	return 0;
}

int imu_read_mag(ImuRawMag *raw)
{
	uint8_t buf[8];	// HXL..HZH + ST2
	uint8_t st1;
	HAL_StatusTypeDef status;

	// Read ST1 to check DRDY
	status = reg_read(AK8963_I2C_ADDR, 0x02, &st1);
	if (status != HAL_OK) return -1;
	if (!(st1 & 0x01)) return 1;	// data not ready

	// Burst read 8 bytes: HXL..HZH + ST2 (ST2 read clears DRDY)
	status = burst_read(AK8963_I2C_ADDR, AK8963_HXL, buf, 8);
	if (status != HAL_OK) return -1;

	// Magnetic sensor overflow check (ST2 bit 3)
	if (buf[7] & 0x08) return 2;

	// Parse little-endian (AK8963 is LE — unlike MPU6500 which is BE)
	raw->mag[0] = (int16_t)((buf[1] << 8) | buf[0]);	// X
	raw->mag[1] = (int16_t)((buf[3] << 8) | buf[2]);	// Y
	raw->mag[2] = (int16_t)((buf[5] << 8) | buf[4]);	// Z

	return 0;
}
