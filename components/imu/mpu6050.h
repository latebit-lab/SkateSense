/*
 * mpu6050.h
 *
 * Minimal MPU6050 register driver on the ESP-IDF i2c_master API, private
 * to the imu component. Configures the sensor for SkateSense:
 * 200 Hz output (1 kHz / (1 + SMPLRT_DIV 4), DLPF on), DLPF_CFG 2 (gyro 98 Hz /
 * accel 94 Hz), gyro +-2000 dps, accel +-16 g, accel+gyro into the FIFO
 * (12 bytes per frame: ax ay az gx gy gz, big-endian int16) and a 50 us
 * data-ready pulse on INT.
 */

#ifndef IMU_MPU6050_H_
#define IMU_MPU6050_H_

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define MPU6050_FIFO_FRAME_BYTES	12
#define MPU6050_FIFO_SIZE_BYTES		1024
#define MPU6050_ACC_LSB_PER_G		2048.0f		// +-16 g
#define MPU6050_GYRO_LSB_PER_DPS	16.4f		// +-2000 dps

/**
 * Creates the I2C master bus and the MPU6050 device handle.
 */
esp_err_t mpu6050_open(int port, int sda_gpio, int scl_gpio, uint16_t addr, uint32_t scl_hz);

/**
 * Resets and configures the sensor (see file header) and starts the FIFO.
 * @param[out] who_am_i  WHO_AM_I register value (0x68 for a genuine MPU6050).
 */
esp_err_t mpu6050_configure(uint8_t *who_am_i);

/** Number of bytes currently in the FIFO. */
esp_err_t mpu6050_fifo_count(uint16_t *count);

/** Burst-reads @p len bytes from the FIFO (len should be a multiple of 12). */
esp_err_t mpu6050_fifo_read(uint8_t *buf, size_t len);

/** Disables, resets and re-enables the FIFO (after an overflow). */
esp_err_t mpu6050_fifo_reset(void);

#endif /* IMU_MPU6050_H_ */
