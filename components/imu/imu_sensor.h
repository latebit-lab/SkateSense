/*
 * imu_sensor.h
 *
 * Sensor driver interface, private to the imu component. Exactly one
 * implementation is compiled in, selected in menuconfig
 * (SkateSense IMU -> IMU sensor):
 *
 *   mpu6050.c     InvenSense MPU6050 (default, tested)
 *   lsm6dsv32x.c  ST LSM6DSV32X (experimental, not tested on hardware yet)
 *
 * Every driver configures its sensor for SkateSense: 200 Hz output data rate,
 * accelerometer + gyroscope into the sensor FIFO, a data-ready pulse on INT
 * (active high, push-pull) and the full-scale ranges published in imu.h
 * (IMU_ACC_LSB_PER_G, IMU_GYRO_LSB_PER_DPS). imu.c only sees imu_sample_t in
 * raw sensor LSB, in the sensor's own axis frame.
 */

#ifndef IMU_SENSOR_H_
#define IMU_SENSOR_H_

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "imu.h"

/** Upper bound for one imu_sensor_fifo_read() call (sets the driver buffers). */
#define IMU_SENSOR_READ_MAX_SAMPLES	20

/**
 * Creates the I2C master bus and the device handle, and checks that a device
 * answers at @p addr.
 */
esp_err_t imu_sensor_open(int port, int sda_gpio, int scl_gpio, uint16_t addr, uint32_t scl_hz);

/**
 * Resets and configures the sensor (see file header) and starts the FIFO.
 * @param[out] who_am_i  WHO_AM_I register value (see IMU_SENSOR_WHO_AM_I in imu.h).
 */
esp_err_t imu_sensor_configure(uint8_t *who_am_i);

/**
 * FIFO fill level.
 * @param[out] samples   complete accel+gyro samples waiting (for a tagged FIFO
 *                       this is an estimate: half the number of words)
 * @param[out] overflow  true if the FIFO overflowed and data were lost; the
 *                       caller then calls imu_sensor_fifo_reset()
 */
esp_err_t imu_sensor_fifo_status(uint32_t *samples, bool *overflow);

/**
 * Reads up to @p max samples (max <= IMU_SENSOR_READ_MAX_SAMPLES), oldest first.
 * @param[out] out  ax, ay, az, gx, gy, gz in raw LSB
 * @param[out] got  number of samples written to @p out (may be less than @p max)
 * On error the FIFO may be misaligned: call imu_sensor_fifo_reset().
 */
esp_err_t imu_sensor_fifo_read(imu_sample_t *out, uint32_t max, uint32_t *got);

/** Empties the FIFO and restarts it (after an overflow or a failed read). */
esp_err_t imu_sensor_fifo_reset(void);

#endif /* IMU_SENSOR_H_ */
