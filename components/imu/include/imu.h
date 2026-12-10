/*
 * imu.h
 *
 * IMU module: owns the IMU sensor (MPU6050 or LSM6DSV32X, see imu_sensor.h), the 3 s sample ring buffer and the capture
 * trigger. imu_task (core 1, see tasks_common.h) is the *producer* side of
 * the capture pipeline:
 *
 *   imu_task --(capture queue: capture_t*)--> recorder_task
 *            \-(live queue: imu_sample_t, every Nth sample, drop if full)--> WebSocket broadcaster
 *
 * Ownership of a capture_t passes to whoever receives the pointer from the
 * capture queue; it must be released with imu_capture_free().
 *
 * Thread safety: every public function may be called from any task. The
 * runtime configuration (thresholds, calibration, capture gate) is guarded
 * by a spinlock inside the module; the ring buffer and trigger state are
 * private to imu_task.
 */

#ifndef IMU_H_
#define IMU_H_

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_SAMPLE_RATE_HZ		200
#define IMU_SAMPLE_PERIOD_US	(1000000 / IMU_SAMPLE_RATE_HZ)
#define IMU_AXES				6		// ax, ay, az, gx, gy, gz
#define IMU_RING_LEN			600		// 3.0 s, internal RAM
#define IMU_CAPTURE_PRE			200		// 1.0 s before the trigger sample
#define IMU_CAPTURE_POST		300		// 1.5 s from the trigger sample on (inclusive)
#define IMU_CAPTURE_LEN			(IMU_CAPTURE_PRE + IMU_CAPTURE_POST)	// 500 samples, 2.5 s

// Sensor full-scale settings, fixed per sensor (menuconfig: SkateSense IMU -> IMU sensor).
// Samples stay raw int16 LSB everywhere; these constants convert them, and the
// dataset export publishes them so every file carries its own scale.
#define IMU_STANDARD_GRAVITY	9.80665
#if CONFIG_IMU_SENSOR_LSM6DSV32X
#define IMU_SENSOR_NAME			"LSM6DSV32X"
#define IMU_SENSOR_WHO_AM_I		0x70
#define IMU_ACC_LSB_PER_G		(1000.0f / 0.976f)	// +-32 g: 0.976 mg/LSB (DS13511 table 3)
#define IMU_GYRO_LSB_PER_DPS	(1000.0f / 140.0f)	// +-4000 dps: 140 mdps/LSB
#define IMU_ACC_RANGE_G			32
#define IMU_GYRO_RANGE_DPS		4000
#define IMU_ACC_SCALE_TO_MS2	(IMU_STANDARD_GRAVITY * 0.000976)	// raw LSB -> m/s^2
#define IMU_GYRO_SCALE_TO_DPS	(0.140)								// raw LSB -> deg/s
#else
#define IMU_SENSOR_NAME			"MPU6050"
#define IMU_SENSOR_WHO_AM_I		0x68
#define IMU_ACC_LSB_PER_G		2048.0f		// +-16 g
#define IMU_GYRO_LSB_PER_DPS	16.4f		// +-2000 dps
#define IMU_ACC_RANGE_G			16
#define IMU_GYRO_RANGE_DPS		2000
#define IMU_ACC_SCALE_TO_MS2	(IMU_STANDARD_GRAVITY / 2048.0)	// raw LSB -> m/s^2
#define IMU_GYRO_SCALE_TO_DPS	(1.0 / 16.4)					// raw LSB -> deg/s
#endif

// Runtime threshold limits (validated by imu_set_thresholds); the maxima stay
// just below full scale, so a trigger can never need a saturated reading.
#define IMU_GYRO_THR_MIN_DPS	50.0f
#define IMU_GYRO_THR_MAX_DPS	(IMU_GYRO_RANGE_DPS * 0.95f)
#define IMU_ACC_THR_MIN_G		0.5f
#define IMU_ACC_THR_MAX_G		(IMU_ACC_RANGE_G - 2.0f)
#define IMU_HOLD_MAX_MS			100

/** One sample, calibration offsets applied, raw sensor units (int16 LSB). */
typedef struct {
	int16_t v[IMU_AXES];	// ax, ay, az, gx, gy, gz
} imu_sample_t;

typedef enum {
	IMU_TRIGGER_GYRO = 1 << 0,
	IMU_TRIGGER_ACC  = 1 << 1,
} imu_trigger_source_t;

/** A captured trick window, allocated in PSRAM by imu_task. */
typedef struct {
	uint32_t seq;					// capture counter since boot (1, 2, ...)
	uint32_t trigger_sample_no;		// absolute sample number of the trigger sample
	int64_t  trigger_uptime_us;		// esp_timer time of the trigger sample (estimated from FIFO depth)
	uint16_t len;					// IMU_CAPTURE_LEN
	uint16_t trigger_index;			// index of the trigger sample in data[] (IMU_CAPTURE_PRE)
	uint8_t  trigger_source;		// imu_trigger_source_t bits
	float    peak_gyro_dps;			// max |gyro| over the window
	float    peak_acc_g;			// max |acc| over the window
	imu_sample_t data[IMU_CAPTURE_LEN];
} capture_t;

typedef struct {
	float gyro_dps;		// trigger when |gyro| > gyro_dps
	float acc_g;		// trigger when | |acc| - 1 g | > acc_g
	uint16_t hold_ms;	// ... for at least this long (consecutive samples)
} imu_thresholds_t;

/** Mount orientation: which sensor axis pointed up during calibration. */
typedef enum {
	IMU_UP_UNKNOWN = 0,
	IMU_UP_POS_X, IMU_UP_NEG_X,
	IMU_UP_POS_Y, IMU_UP_NEG_Y,
	IMU_UP_POS_Z, IMU_UP_NEG_Z,
} imu_up_axis_t;

/** Calibration, persisted in NVS. Offsets are subtracted from raw samples. */
typedef struct {
	uint8_t valid;
	uint8_t up_axis;			// imu_up_axis_t (mount orientation)
	int16_t acc_offset[3];		// LSB; gravity is kept on the up axis
	int16_t gyro_offset[3];		// LSB
} imu_calibration_t;

typedef enum {
	IMU_CALIB_OK = 0,
	IMU_CALIB_NOT_STILL,		// gyro/accel moved too much during the 1 s average
	IMU_CALIB_BAD_GRAVITY,		// |acc| not ~1 g (sensor fault or moving)
	IMU_CALIB_TIMEOUT,
	IMU_CALIB_NO_SENSOR,
	IMU_CALIB_BUSY,
	IMU_CALIB_SAVE_FAILED,		// computed and applied, but NVS write failed
} imu_calib_status_t;

typedef struct {
	bool     present;			// sensor found and configured
	uint8_t  who_am_i;
	uint32_t samples;			// total samples read
	uint32_t fifo_overflows;
	uint32_t i2c_errors;
	uint32_t triggers;			// triggers while capture was enabled
	uint32_t triggers_ignored;	// triggers while capture was disabled (not ARMED)
	uint32_t captures;			// captures handed to the capture queue
	uint32_t capture_drops;		// allocation or queue-send failures
	uint32_t live_drops;		// live samples dropped (queue full)
} imu_stats_t;

/**
 * Loads thresholds and calibration from NVS (Kconfig defaults otherwise),
 * creates the I2C bus and configures the sensor. Requires nvs_init_storage().
 * @return ESP_OK, or the I2C/sensor error (the rest of the firmware can still
 *         run; imu_get_stats() then reports present = false).
 */
esp_err_t imu_init(void);

/**
 * Starts imu_task and the data-ready interrupt.
 * @param capture_q  queue of capture_t* (consumer: recorder_task)
 * @param live_q     queue of imu_sample_t (consumer: WebSocket broadcaster)
 */
esp_err_t imu_start(QueueHandle_t capture_q, QueueHandle_t live_q);

/** Gate for captures: the recorder enables it only in the ARMED state. */
void imu_set_capture_enabled(bool enabled);

void imu_get_thresholds(imu_thresholds_t *out);

/** Validates, applies immediately and persists in NVS. */
esp_err_t imu_set_thresholds(const imu_thresholds_t *thr);

void imu_get_calibration(imu_calibration_t *out);

/**
 * Averages 1 s of samples (board flat and still), computes the offsets and
 * the mount orientation, applies and persists them. Blocks ~1.2 s.
 */
imu_calib_status_t imu_calibrate(imu_calibration_t *out);

void imu_get_stats(imu_stats_t *out);

void imu_capture_free(capture_t *capture);

const char *imu_calib_status_str(imu_calib_status_t status);
const char *imu_up_axis_str(uint8_t up_axis);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H_ */
