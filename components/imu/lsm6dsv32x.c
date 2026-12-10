/*
 * lsm6dsv32x.c
 *
 * ST LSM6DSV32X driver for the imu_sensor.h interface (selected with
 * CONFIG_IMU_SENSOR_LSM6DSV32X), on the ESP-IDF i2c_master API.
 *
 * EXPERIMENTAL: written from the datasheet (DS13511 rev 2), compiled, but
 * NOT run on hardware yet. Things to verify on the first board are listed
 * in README.md (section "IMU sensor").
 *
 * Configuration for SkateSense:
 *   - accel +-32 g (0.976 mg/LSB), gyro +-4000 dps (140 mdps/LSB)
 *   - high-accuracy ODR mode with HAODR_SEL = 10, so ODR code 0111 is
 *     exactly 200 Hz (table 20) instead of 240 Hz, matching IMU_SAMPLE_RATE_HZ
 *   - gyro LPF1 on, ~96 Hz; accel LPF2 off, ODR/2 = 100 Hz
 *     (close to the MPU6050 DLPF 98 Hz / 94 Hz the dataset was recorded with)
 *   - accel and gyro batched into the FIFO at the same rate, continuous mode
 *   - INT1: gyro data-ready, pulsed (65 us), push-pull, active high
 *
 * The FIFO is tagged: every 7-byte word is TAG + X/Y/Z (little-endian int16)
 * of ONE sensor. Accel and gyro words of the same time slot share TAG_CNT;
 * the driver pairs them into one imu_sample_t (ax ay az gx gy gz).
 */

#include "sdkconfig.h"

#if CONFIG_IMU_SENSOR_LSM6DSV32X

#include "imu_sensor.h"

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char TAG[] = "lsm6dsv32x";

// Registers (DS13511 rev 2, section 9)
#define REG_FIFO_CTRL1			0x07
#define REG_FIFO_CTRL2			0x08
#define REG_FIFO_CTRL3			0x09
#define REG_FIFO_CTRL4			0x0A
#define REG_INT1_CTRL			0x0D
#define REG_WHO_AM_I			0x0F
#define REG_CTRL1				0x10	// accelerometer
#define REG_CTRL2				0x11	// gyroscope
#define REG_CTRL3				0x12
#define REG_CTRL4				0x13
#define REG_CTRL6				0x15
#define REG_CTRL7				0x16
#define REG_CTRL8				0x17
#define REG_FIFO_STATUS1		0x1B
#define REG_HAODR_CFG			0x62
#define REG_FIFO_DATA_OUT_TAG	0x78	// followed by X_L .. Z_H (79h-7Eh)

// Register values
#define CTRL3_SW_RESET			0x01
#define CTRL3_BDU_IF_INC		0x44	// block data update + address auto-increment (reset default)
#define HAODR_SEL_200HZ_SET		0x02	// HAODR_SEL = 10: ODR set 12.5 .. 6400 Hz (table 20)
#define CTRL_OP_MODE_HAODR		(0x1 << 4)	// OP_MODE_[2:0] = 001: high-accuracy ODR
#define CTRL_ODR_CODE_200HZ		0x7			// 0111: 240 Hz, 200 Hz with HAODR_SEL = 10
#define CTRL1_XL_HAODR_200HZ	(CTRL_OP_MODE_HAODR | CTRL_ODR_CODE_200HZ)
#define CTRL2_G_HAODR_200HZ		(CTRL_OP_MODE_HAODR | CTRL_ODR_CODE_200HZ)
#define CTRL4_DRDY_PULSED		0x02	// data-ready pulses (65 us) instead of latched
#define CTRL6_FS_G_4000DPS		0x0C	// FS_G = 1100, LPF1_G_BW = 000 (~96 Hz at 200-240 Hz ODR, table 64)
#define CTRL7_LPF1_G_EN			0x01
#define CTRL8_FS_XL_32G			0x07	// bit 2 must stay 1 (reset value 04h), FS_XL = 11
#define FIFO_CTRL3_BDR_200HZ	((CTRL_ODR_CODE_200HZ << 4) | CTRL_ODR_CODE_200HZ)	// gyro | accel
#define FIFO_MODE_BYPASS		0x00
#define FIFO_MODE_CONTINUOUS	0x06	// overwrite the oldest word when full
#define INT1_DRDY_G				0x02

// FIFO_STATUS2 (1Ch) bits
#define FIFO_STATUS2_OVR_IA		0x40
#define FIFO_STATUS2_OVR_LATCHED	0x08
#define FIFO_STATUS2_DIFF_8		0x01

// FIFO tags (table 218)
#define TAG_GYRO_NC				0x01
#define TAG_ACCEL_NC			0x02
#define FIFO_WORD_BYTES			7

#define LSM6DSV32X_WHO_AM_I_VALUE	0x70
#define I2C_TIMEOUT_MS			50
#define RESET_TIMEOUT_MS		50

_Static_assert(LSM6DSV32X_WHO_AM_I_VALUE == IMU_SENSOR_WHO_AM_I, "imu.h and driver disagree");

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;

// Pairing state: the half of a time slot read so far (accel or gyro).
static struct {
	bool have_acc, have_gyro;
	uint8_t cnt;			// TAG_CNT of the slot being assembled
	int16_t acc[3], gyro[3];
} s_pair;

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
		.flags.enable_internal_pullup = true,	// boards should still have external pull-ups (2.2k-10k)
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
	uint8_t id = 0;
	ESP_RETURN_ON_ERROR(read_regs(REG_WHO_AM_I, &id, 1), TAG, "WHO_AM_I");
	*who_am_i = id;
	if (id != LSM6DSV32X_WHO_AM_I_VALUE)
	{
		// Other LSM6DSV parts share this register map but not the 32 g range.
		ESP_LOGE(TAG, "WHO_AM_I = 0x%02x (expected 0x%02x) - not an LSM6DSV32X?", id, LSM6DSV32X_WHO_AM_I_VALUE);
		return ESP_ERR_NOT_FOUND;
	}

	// Software reset: all control registers back to defaults (IF_CFG is kept).
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL3, CTRL3_SW_RESET), TAG, "SW reset");
	uint8_t ctrl3 = CTRL3_SW_RESET;
	const int64_t deadline_us = esp_timer_get_time() + RESET_TIMEOUT_MS * 1000;
	while ((ctrl3 & CTRL3_SW_RESET) && esp_timer_get_time() < deadline_us)
	{
		vTaskDelay(1);
		ESP_RETURN_ON_ERROR(read_regs(REG_CTRL3, &ctrl3, 1), TAG, "CTRL3");
	}
	if (ctrl3 & CTRL3_SW_RESET)
	{
		ESP_LOGE(TAG, "SW reset did not complete");
		return ESP_ERR_TIMEOUT;
	}
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL3, CTRL3_BDU_IF_INC), TAG, "CTRL3");

	// Sensors are in power-down after the reset: HAODR may only change there.
	ESP_RETURN_ON_ERROR(write_reg(REG_HAODR_CFG, HAODR_SEL_200HZ_SET), TAG, "HAODR_CFG");
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL6, CTRL6_FS_G_4000DPS), TAG, "gyro range");
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL7, CTRL7_LPF1_G_EN), TAG, "gyro LPF1");
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL8, CTRL8_FS_XL_32G), TAG, "accel range");

	// FIFO: accel + gyro at the output data rate, no watermark, no compression.
	ESP_RETURN_ON_ERROR(write_reg(REG_FIFO_CTRL1, 0x00), TAG, "FIFO_CTRL1");
	ESP_RETURN_ON_ERROR(write_reg(REG_FIFO_CTRL2, 0x00), TAG, "FIFO_CTRL2");
	ESP_RETURN_ON_ERROR(write_reg(REG_FIFO_CTRL3, FIFO_CTRL3_BDR_200HZ), TAG, "FIFO_CTRL3");
	ESP_RETURN_ON_ERROR(imu_sensor_fifo_reset(), TAG, "FIFO start");

	// INT1: gyro data-ready pulse (IF_CFG defaults: push-pull, active high).
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL4, CTRL4_DRDY_PULSED), TAG, "CTRL4");
	ESP_RETURN_ON_ERROR(write_reg(REG_INT1_CTRL, INT1_DRDY_G), TAG, "INT1_CTRL");

	// Power up last: both sensors in high-accuracy ODR mode, 200 Hz.
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL1, CTRL1_XL_HAODR_200HZ), TAG, "accel ODR");
	ESP_RETURN_ON_ERROR(write_reg(REG_CTRL2, CTRL2_G_HAODR_200HZ), TAG, "gyro ODR");

	ESP_LOGW(TAG, "Configured: 200 Hz (HAODR), +-32 g, +-4000 dps, FIFO accel+gyro - EXPERIMENTAL driver, not verified on hardware");
	return ESP_OK;
}

esp_err_t imu_sensor_fifo_status(uint32_t *samples, bool *overflow)
{
	uint8_t st[2];
	ESP_RETURN_ON_ERROR(read_regs(REG_FIFO_STATUS1, st, sizeof(st)), TAG, "FIFO_STATUS");
	const uint32_t words = st[0] | ((st[1] & FIFO_STATUS2_DIFF_8) ? 0x100u : 0u);
	*overflow = (st[1] & (FIFO_STATUS2_OVR_IA | FIFO_STATUS2_OVR_LATCHED)) != 0;
	*samples = words / 2;	// one accel + one gyro word per sample
	return ESP_OK;
}

esp_err_t imu_sensor_fifo_read(imu_sample_t *out, uint32_t max, uint32_t *got)
{
	*got = 0;
	if (max > IMU_SENSOR_READ_MAX_SAMPLES)
	{
		max = IMU_SENSOR_READ_MAX_SAMPLES;
	}

	// One I2C transaction per 7-byte word: multi-word bursts are not
	// documented for this part. At 200 Hz that is 400 short reads per second.
	for (uint32_t w = 0; w < 2 * max && *got < max; w++)
	{
		uint8_t word[FIFO_WORD_BYTES];
		ESP_RETURN_ON_ERROR(read_regs(REG_FIFO_DATA_OUT_TAG, word, sizeof(word)), TAG, "FIFO word");

		const uint8_t tag = word[0] >> 3;
		const uint8_t cnt = (word[0] >> 1) & 0x03;
		int16_t xyz[3];
		for (int i = 0; i < 3; i++)
		{
			xyz[i] = (int16_t)(word[1 + 2 * i] | (word[2 + 2 * i] << 8));	// little-endian
		}

		if (tag != TAG_ACCEL_NC && tag != TAG_GYRO_NC)
		{
			continue;	// empty slot or a sensor we did not batch
		}
		if ((s_pair.have_acc || s_pair.have_gyro) && cnt != s_pair.cnt)
		{
			// The other half of the previous slot never came: drop it.
			s_pair.have_acc = s_pair.have_gyro = false;
		}
		s_pair.cnt = cnt;
		if (tag == TAG_ACCEL_NC)
		{
			s_pair.acc[0] = xyz[0]; s_pair.acc[1] = xyz[1]; s_pair.acc[2] = xyz[2];
			s_pair.have_acc = true;
		}
		else
		{
			s_pair.gyro[0] = xyz[0]; s_pair.gyro[1] = xyz[1]; s_pair.gyro[2] = xyz[2];
			s_pair.have_gyro = true;
		}

		if (s_pair.have_acc && s_pair.have_gyro)
		{
			imu_sample_t *s = &out[(*got)++];
			for (int i = 0; i < 3; i++)
			{
				s->v[i] = s_pair.acc[i];
				s->v[3 + i] = s_pair.gyro[i];
			}
			s_pair.have_acc = s_pair.have_gyro = false;
		}
	}
	return ESP_OK;
}

esp_err_t imu_sensor_fifo_reset(void)
{
	// Bypass mode empties the FIFO; continuous mode starts it again.
	ESP_RETURN_ON_ERROR(write_reg(REG_FIFO_CTRL4, FIFO_MODE_BYPASS), TAG, "FIFO bypass");
	ESP_RETURN_ON_ERROR(write_reg(REG_FIFO_CTRL4, FIFO_MODE_CONTINUOUS), TAG, "FIFO continuous");
	s_pair.have_acc = s_pair.have_gyro = false;
	return ESP_OK;
}

#endif /* CONFIG_IMU_SENSOR_LSM6DSV32X */
