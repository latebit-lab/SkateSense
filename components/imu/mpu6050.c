/*
 * mpu6050.c
 *
 * InvenSense MPU6050 driver for the imu_sensor.h interface (selected with
 * CONFIG_IMU_SENSOR_MPU6050), on the ESP-IDF i2c_master API. Configures the
 * sensor for SkateSense: 200 Hz output (1 kHz / (1 + SMPLRT_DIV 4), DLPF on),
 * DLPF_CFG 2 (gyro 98 Hz / accel 94 Hz), gyro +-2000 dps, accel +-16 g,
 * accel+gyro into the FIFO (12 bytes per frame: ax ay az gx gy gz,
 * big-endian int16) and a 50 us data-ready pulse on INT.
 */

#include "sdkconfig.h"

#if CONFIG_IMU_SENSOR_MPU6050

#include "imu_sensor.h"

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char TAG[] = "mpu6050";

// Registers (MPU-6000/6050 Register Map rev 4.2)
#define REG_SMPLRT_DIV			0x19
#define REG_CONFIG				0x1A
#define REG_GYRO_CONFIG			0x1B
#define REG_ACCEL_CONFIG		0x1C
#define REG_FIFO_EN				0x23
#define REG_INT_PIN_CFG			0x37
#define REG_INT_ENABLE			0x38
#define REG_SIGNAL_PATH_RESET	0x68
#define REG_USER_CTRL			0x6A
#define REG_PWR_MGMT_1			0x6B
#define REG_PWR_MGMT_2			0x6C
#define REG_FIFO_COUNTH			0x72
#define REG_FIFO_R_W			0x74
#define REG_WHO_AM_I			0x75

// Register values
#define PWR_MGMT_1_DEVICE_RESET	0x80
#define PWR_MGMT_1_CLK_PLL_XGYRO	0x01	// more stable than the internal 8 MHz oscillator
#define SIGNAL_PATH_RESET_ALL	0x07
#define SMPLRT_DIV_200HZ		4		// 1 kHz (DLPF enabled) / (1 + 4) = 200 Hz
#define CONFIG_DLPF_98HZ		2		// gyro 98 Hz / accel 94 Hz bandwidth, Fs = 1 kHz
#define GYRO_CONFIG_2000DPS		0x18	// FS_SEL = 3
#define ACCEL_CONFIG_16G		0x18	// AFS_SEL = 3
#define FIFO_EN_ACCEL_GYRO		0x78	// XG | YG | ZG | ACCEL -> 12-byte frames
#define INT_PIN_CFG_PULSE		0x10	// active high, push-pull, 50 us pulse, INT_RD_CLEAR
#define INT_ENABLE_DATA_RDY		0x01
#define USER_CTRL_FIFO_EN		0x40
#define USER_CTRL_FIFO_RESET	0x04

#define MPU6050_WHO_AM_I_VALUE	0x68
#define FIFO_FRAME_BYTES		12
#define FIFO_SIZE_BYTES			1024

_Static_assert(MPU6050_WHO_AM_I_VALUE == IMU_SENSOR_WHO_AM_I, "imu.h and driver disagree");
#define I2C_TIMEOUT_MS			50

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
	const uint8_t buf[2] = { reg, value };
	return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *out, size_t len)
{
	return i2c_master_transmit_receive(s_dev, &reg, 1, out, len, I2C_TIMEOUT_MS);
}

esp_err_t imu_sensor_open(int port, int sda_gpio, int scl_gpio, uint16_t addr, uint32_t scl_hz)
{
	const i2c_master_bus_config_t bus_cfg = {
		.i2c_port = port,
		.sda_io_num = sda_gpio,
		.scl_io_num = scl_gpio,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = true,	// GY-521 boards also have 4.7k on-board
	};
	ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "i2c_new_master_bus");

	esp_err_t err = i2c_master_probe(s_bus, addr, I2C_TIMEOUT_MS);
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "No device at 0x%02x on SDA=%d SCL=%d: %s", addr, sda_gpio, scl_gpio, esp_err_to_name(err));
		return err;
	}

	const i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = addr,
		.scl_speed_hz = scl_hz,
	};
	ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev), TAG, "i2c_master_bus_add_device");
	return ESP_OK;
}

esp_err_t imu_sensor_configure(uint8_t *who_am_i)
{
	ESP_RETURN_ON_ERROR(write_reg(REG_PWR_MGMT_1, PWR_MGMT_1_DEVICE_RESET), TAG, "reset");
	vTaskDelay(pdMS_TO_TICKS(100));
	ESP_RETURN_ON_ERROR(write_reg(REG_SIGNAL_PATH_RESET, SIGNAL_PATH_RESET_ALL), TAG, "signal path reset");
	vTaskDelay(pdMS_TO_TICKS(100));
	ESP_RETURN_ON_ERROR(write_reg(REG_PWR_MGMT_1, PWR_MGMT_1_CLK_PLL_XGYRO), TAG, "wake up");
	vTaskDelay(pdMS_TO_TICKS(10));

	uint8_t id = 0;
	ESP_RETURN_ON_ERROR(read_regs(REG_WHO_AM_I, &id, 1), TAG, "WHO_AM_I");
	*who_am_i = id;
	if (id != MPU6050_WHO_AM_I_VALUE)
	{
		// Clones (and the MPU6500/9250 family) answer 0x70/0x71/0x72/0x98 but
		// share the registers used here; carry on and let the data speak.
		ESP_LOGW(TAG, "WHO_AM_I = 0x%02x (expected 0x%02x) - continuing", id, MPU6050_WHO_AM_I_VALUE);
	}

	ESP_RETURN_ON_ERROR(write_reg(REG_PWR_MGMT_2, 0x00), TAG, "all axes on");
	ESP_RETURN_ON_ERROR(write_reg(REG_CONFIG, CONFIG_DLPF_98HZ), TAG, "DLPF");
	ESP_RETURN_ON_ERROR(write_reg(REG_SMPLRT_DIV, SMPLRT_DIV_200HZ), TAG, "SMPLRT_DIV");
	ESP_RETURN_ON_ERROR(write_reg(REG_GYRO_CONFIG, GYRO_CONFIG_2000DPS), TAG, "gyro range");
	ESP_RETURN_ON_ERROR(write_reg(REG_ACCEL_CONFIG, ACCEL_CONFIG_16G), TAG, "accel range");
	ESP_RETURN_ON_ERROR(write_reg(REG_INT_PIN_CFG, INT_PIN_CFG_PULSE), TAG, "INT pin");
	ESP_RETURN_ON_ERROR(write_reg(REG_FIFO_EN, FIFO_EN_ACCEL_GYRO), TAG, "FIFO_EN");
	ESP_RETURN_ON_ERROR(imu_sensor_fifo_reset(), TAG, "FIFO reset");
	ESP_RETURN_ON_ERROR(write_reg(REG_INT_ENABLE, INT_ENABLE_DATA_RDY), TAG, "INT enable");

	ESP_LOGI(TAG, "Configured: 200 Hz, DLPF 98 Hz, +-2000 dps, +-16 g, FIFO accel+gyro");
	return ESP_OK;
}

esp_err_t imu_sensor_fifo_status(uint32_t *samples, bool *overflow)
{
	uint8_t buf[2];
	esp_err_t err = read_regs(REG_FIFO_COUNTH, buf, sizeof(buf));
	if (err != ESP_OK)
	{
		return err;
	}
	const uint16_t count = (uint16_t)((buf[0] << 8) | buf[1]);
	// The MPU overwrites old data when full, which breaks frame alignment.
	*overflow = count >= FIFO_SIZE_BYTES - FIFO_FRAME_BYTES;
	*samples = count / FIFO_FRAME_BYTES;
	return ESP_OK;
}

esp_err_t imu_sensor_fifo_read(imu_sample_t *out, uint32_t max, uint32_t *got)
{
	static uint8_t buf[IMU_SENSOR_READ_MAX_SAMPLES * FIFO_FRAME_BYTES];
	*got = 0;
	if (max > IMU_SENSOR_READ_MAX_SAMPLES)
	{
		max = IMU_SENSOR_READ_MAX_SAMPLES;
	}
	// Burst reads of FIFO_R_W keep returning consecutive FIFO bytes.
	ESP_RETURN_ON_ERROR(read_regs(REG_FIFO_R_W, buf, max * FIFO_FRAME_BYTES), TAG, "FIFO read");
	for (uint32_t k = 0; k < max; k++)
	{
		const uint8_t *f = &buf[k * FIFO_FRAME_BYTES];
		for (int i = 0; i < IMU_AXES; i++)
		{
			out[k].v[i] = (int16_t)((f[2 * i] << 8) | f[2 * i + 1]);	// big-endian
		}
	}
	*got = max;
	return ESP_OK;
}

esp_err_t imu_sensor_fifo_reset(void)
{
	ESP_RETURN_ON_ERROR(write_reg(REG_USER_CTRL, 0x00), TAG, "FIFO off");
	ESP_RETURN_ON_ERROR(write_reg(REG_USER_CTRL, USER_CTRL_FIFO_RESET), TAG, "FIFO reset");
	ESP_RETURN_ON_ERROR(write_reg(REG_USER_CTRL, USER_CTRL_FIFO_EN), TAG, "FIFO on");
	return ESP_OK;
}

#endif /* CONFIG_IMU_SENSOR_MPU6050 */
