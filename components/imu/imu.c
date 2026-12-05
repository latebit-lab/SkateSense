/*
 * imu.c
 *
 * imu_task: woken by the MPU6050 data-ready interrupt (or a CONFIG_IMU_POLL_MS
 * timeout), it drains the sensor FIFO, so a flash write that stalls the CPUs
 * for a few tens of ms loses no samples (the FIFO holds 425 ms). Each
 * sample is offset-corrected, appended to the ring buffer, decimated into
 * the live queue and checked against the trigger thresholds. 1.5 s after
 * a trigger, the 2.5 s window is copied into a PSRAM capture_t and handed
 * to the capture queue.
 */

#include "imu.h"

#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "mpu6050.h"
#include "nvs_utils.h"
#include "mem_common.h"
#include "tasks_common.h"

static const char TAG[] = "imu";

// NVS keys (max 15 chars), stored through the flash_storage component
#define NVS_KEY_IMU_CALIB		"imu_calib"
#define NVS_KEY_IMU_THRESH		"imu_thresh"

#define REFRACTORY_SAMPLES		((CONFIG_IMU_REFRACTORY_MS * IMU_SAMPLE_RATE_HZ) / 1000)
#define FIFO_READ_MAX_FRAMES	20		// 240 bytes per I2C burst
#define I2C_ERROR_LOG_EVERY		50

// Calibration: 1 s average with stillness checks
#define CALIB_SAMPLES			IMU_SAMPLE_RATE_HZ
#define CALIB_TIMEOUT_MS		3000
#define CALIB_MAX_GYRO_SPREAD	(20.0f * IMU_GYRO_LSB_PER_DPS)		// max-min per gyro axis
#define CALIB_MAX_ACC_SPREAD	(0.15f * IMU_ACC_LSB_PER_G)			// max-min per accel axis
#define CALIB_GRAVITY_TOL_G		0.40f		// cheap MPU6050 modules can have ~0.3 g of Z bias; the offset removes it

_Static_assert(IMU_CAPTURE_LEN <= IMU_RING_LEN, "capture window must fit in the ring buffer");

// ---- State shared with other tasks (guarded by s_lock) -------------------
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static imu_thresholds_t s_thresholds;
static imu_calibration_t s_calibration;
static bool s_capture_enabled;
static bool s_calib_requested;
static imu_calib_status_t s_calib_result_status;
static imu_calibration_t s_calib_result;
static imu_stats_t s_stats;

// ---- Set once in imu_init()/imu_start() before imu_task runs --------------
static TaskHandle_t s_task;
static QueueHandle_t s_capture_q;
static QueueHandle_t s_live_q;
static SemaphoreHandle_t s_calib_done;
static SemaphoreHandle_t s_calib_api_mutex;	// one imu_calibrate() caller at a time

// ---- Private to imu_task ---------------------------------------------------
static imu_sample_t s_ring[IMU_RING_LEN];	// internal RAM (.bss)
static uint32_t s_sample_no;				// number of samples written so far
static uint32_t s_refractory_until;			// no trigger before this sample number
static bool s_collecting;					// trigger seen, waiting for the post window
static uint32_t s_trigger_no;
static int64_t s_trigger_us;
static uint8_t s_trigger_src;
static uint32_t s_capture_seq;
static uint32_t s_run_len;					// consecutive samples above a threshold
static uint32_t s_run_start;				// first sample of that run
static int64_t s_run_start_us;
static uint8_t s_run_src;

typedef struct {
	int64_t sum[IMU_AXES];
	int16_t min[IMU_AXES];
	int16_t max[IMU_AXES];
	uint32_t n;
	int64_t start_us;
	bool active;
} calib_acc_t;
static calib_acc_t s_calib;

/** Per-batch snapshot of the shared runtime configuration. */
typedef struct {
	imu_thresholds_t thr;
	imu_calibration_t cal;
	bool capture_enabled;
	bool calib_requested;
} runtime_cfg_t;

static inline int16_t sat16(int32_t v)
{
	if (v > INT16_MAX) return INT16_MAX;
	if (v < INT16_MIN) return INT16_MIN;
	return (int16_t)v;
}

static inline float gyro_mag_dps(const imu_sample_t *s)
{
	const float x = s->v[3], y = s->v[4], z = s->v[5];
	return sqrtf(x * x + y * y + z * z) / IMU_GYRO_LSB_PER_DPS;
}

static inline float acc_mag_g(const imu_sample_t *s)
{
	const float x = s->v[0], y = s->v[1], z = s->v[2];
	return sqrtf(x * x + y * y + z * z) / IMU_ACC_LSB_PER_G;
}

static void IRAM_ATTR imu_drdy_isr(void *arg)
{
	BaseType_t hp_task_woken = pdFALSE;
	vTaskNotifyGiveFromISR(s_task, &hp_task_woken);
	if (hp_task_woken == pdTRUE)
	{
		portYIELD_FROM_ISR();
	}
}

// ---------------------------------------------------------------------------
// Calibration (runs inside imu_task on raw, uncorrected samples)
// ---------------------------------------------------------------------------

static void calib_begin(void)
{
	memset(&s_calib, 0, sizeof(s_calib));
	for (int i = 0; i < IMU_AXES; i++)
	{
		s_calib.min[i] = INT16_MAX;
		s_calib.max[i] = INT16_MIN;
	}
	s_calib.start_us = esp_timer_get_time();
	s_calib.active = true;
}

static void calib_finish(void)
{
	imu_calib_status_t status = IMU_CALIB_OK;
	imu_calibration_t cal = { 0 };
	float mean[IMU_AXES];

	for (int i = 0; i < IMU_AXES; i++)
	{
		mean[i] = (float)s_calib.sum[i] / (float)s_calib.n;
		const float spread = (float)(s_calib.max[i] - s_calib.min[i]);
		const float limit = (i < 3) ? CALIB_MAX_ACC_SPREAD : CALIB_MAX_GYRO_SPREAD;
		if (spread > limit)
		{
			status = IMU_CALIB_NOT_STILL;
		}
	}

	const float g = sqrtf(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]) / IMU_ACC_LSB_PER_G;
	if (status == IMU_CALIB_OK && fabsf(g - 1.0f) > CALIB_GRAVITY_TOL_G)
	{
		status = IMU_CALIB_BAD_GRAVITY;
	}

	if (status == IMU_CALIB_OK)
	{
		// Mount orientation: the accel axis carrying gravity.
		int up = 0;
		for (int i = 1; i < 3; i++)
		{
			if (fabsf(mean[i]) > fabsf(mean[up])) up = i;
		}
		const bool positive = mean[up] > 0.0f;
		cal.up_axis = (uint8_t)(IMU_UP_POS_X + up * 2 + (positive ? 0 : 1));

		for (int i = 0; i < 3; i++)
		{
			float expected = 0.0f;
			if (i == up)
			{
				expected = positive ? IMU_ACC_LSB_PER_G : -IMU_ACC_LSB_PER_G;
			}
			cal.acc_offset[i] = sat16((int32_t)lroundf(mean[i] - expected));
			cal.gyro_offset[i] = sat16((int32_t)lroundf(mean[3 + i]));
		}
		cal.valid = 1;
	}

	ESP_LOGI(TAG, "Calibration %s: mean acc [%.0f %.0f %.0f] gyro [%.0f %.0f %.0f] LSB, |g| = %.3f",
			imu_calib_status_str(status), mean[0], mean[1], mean[2], mean[3], mean[4], mean[5], g);

	portENTER_CRITICAL(&s_lock);
	s_calib_result_status = status;
	s_calib_result = cal;
	s_calib_requested = false;
	portEXIT_CRITICAL(&s_lock);

	s_calib.active = false;
	xSemaphoreGive(s_calib_done);
}

static void calib_add(const imu_sample_t *raw)
{
	for (int i = 0; i < IMU_AXES; i++)
	{
		s_calib.sum[i] += raw->v[i];
		if (raw->v[i] < s_calib.min[i]) s_calib.min[i] = raw->v[i];
		if (raw->v[i] > s_calib.max[i]) s_calib.max[i] = raw->v[i];
	}
	if (++s_calib.n >= CALIB_SAMPLES)
	{
		calib_finish();
	}
}

// ---------------------------------------------------------------------------
// Capture assembly
// ---------------------------------------------------------------------------

static void emit_capture(void)
{
	capture_t *cap = heap_caps_malloc(sizeof(capture_t), APP_BIG_BUF_CAPS);
	if (cap == NULL)
	{
		ESP_LOGE(TAG, "Capture dropped: PSRAM allocation of %u bytes failed", (unsigned)sizeof(capture_t));
		portENTER_CRITICAL(&s_lock);
		s_stats.capture_drops++;
		portEXIT_CRITICAL(&s_lock);
		return;
	}

	const uint32_t first = s_trigger_no - IMU_CAPTURE_PRE;
	float peak_gyro = 0.0f, peak_acc = 0.0f;
	for (uint32_t k = 0; k < IMU_CAPTURE_LEN; k++)
	{
		cap->data[k] = s_ring[(first + k) % IMU_RING_LEN];
		const float gm = gyro_mag_dps(&cap->data[k]);
		const float am = acc_mag_g(&cap->data[k]);
		if (gm > peak_gyro) peak_gyro = gm;
		if (am > peak_acc) peak_acc = am;
	}
	cap->seq = ++s_capture_seq;
	cap->trigger_sample_no = s_trigger_no;
	cap->trigger_uptime_us = s_trigger_us;
	cap->len = IMU_CAPTURE_LEN;
	cap->trigger_index = IMU_CAPTURE_PRE;
	cap->trigger_source = s_trigger_src;
	cap->peak_gyro_dps = peak_gyro;
	cap->peak_acc_g = peak_acc;

	if (xQueueSend(s_capture_q, &cap, 0) != pdTRUE)
	{
		ESP_LOGE(TAG, "Capture #%u dropped: capture queue full", (unsigned)cap->seq);
		heap_caps_free(cap);
		portENTER_CRITICAL(&s_lock);
		s_stats.capture_drops++;
		portEXIT_CRITICAL(&s_lock);
		return;
	}

	portENTER_CRITICAL(&s_lock);
	s_stats.captures++;
	portEXIT_CRITICAL(&s_lock);

	ESP_LOGI(TAG, "Capture #%u: trigger %s%s, peak %.0f dps / %.2f g | free internal %u B, PSRAM %u B",
			(unsigned)cap->seq,
			(cap->trigger_source & IMU_TRIGGER_GYRO) ? "gyro " : "",
			(cap->trigger_source & IMU_TRIGGER_ACC) ? "acc" : "",
			peak_gyro, peak_acc,
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

// ---------------------------------------------------------------------------
// Per-sample pipeline
// ---------------------------------------------------------------------------

static void process_frame(const uint8_t *frame, int64_t t_us, const runtime_cfg_t *cfg)
{
	imu_sample_t raw, s;
	for (int i = 0; i < IMU_AXES; i++)
	{
		raw.v[i] = (int16_t)((frame[2 * i] << 8) | frame[2 * i + 1]);	// FIFO data is big-endian
	}

	if (s_calib.active)
	{
		calib_add(&raw);
	}

	for (int i = 0; i < 3; i++)
	{
		s.v[i] = sat16((int32_t)raw.v[i] - (cfg->cal.valid ? cfg->cal.acc_offset[i] : 0));
		s.v[3 + i] = sat16((int32_t)raw.v[3 + i] - (cfg->cal.valid ? cfg->cal.gyro_offset[i] : 0));
	}

	const uint32_t n = s_sample_no;
	s_ring[n % IMU_RING_LEN] = s;
	s_sample_no = n + 1;

	if ((n % CONFIG_IMU_LIVE_DECIMATION) == 0 && xQueueSend(s_live_q, &s, 0) != pdTRUE)
	{
		portENTER_CRITICAL(&s_lock);
		s_stats.live_drops++;
		portEXIT_CRITICAL(&s_lock);
	}

	uint8_t src = 0;
	if (!s_collecting && n >= s_refractory_until && !s_calib.active)
	{
		if (gyro_mag_dps(&s) > cfg->thr.gyro_dps) src |= IMU_TRIGGER_GYRO;
		if (fabsf(acc_mag_g(&s) - 1.0f) > cfg->thr.acc_g) src |= IMU_TRIGGER_ACC;
	}

	// The threshold must hold for hold_ms worth of consecutive samples, so
	// short vibration spikes from riding do not trigger. The capture window
	// is aligned to the first sample of the run (motion onset).
	if (src == 0)
	{
		s_run_len = 0;
	}
	else
	{
		if (s_run_len == 0)
		{
			s_run_start = n;
			s_run_start_us = t_us;
			s_run_src = 0;
		}
		s_run_len++;
		s_run_src |= src;

		const uint32_t hold = 1 + (cfg->thr.hold_ms * IMU_SAMPLE_RATE_HZ) / 1000;
		if (s_run_len >= hold && s_run_start >= IMU_CAPTURE_PRE)
		{
			s_run_len = 0;
			s_refractory_until = s_run_start + REFRACTORY_SAMPLES;
			portENTER_CRITICAL(&s_lock);
			if (cfg->capture_enabled) s_stats.triggers++; else s_stats.triggers_ignored++;
			portEXIT_CRITICAL(&s_lock);

			if (cfg->capture_enabled)
			{
				s_collecting = true;
				s_trigger_no = s_run_start;
				s_trigger_us = s_run_start_us;
				s_trigger_src = s_run_src;
				ESP_LOGD(TAG, "Trigger at sample %u after %u samples (src 0x%x)",
						(unsigned)s_run_start, (unsigned)hold, s_run_src);
			}
			else
			{
				ESP_LOGD(TAG, "Trigger ignored (not ARMED)");
			}
		}
	}

	if (s_collecting && n == s_trigger_no + IMU_CAPTURE_POST - 1)
	{
		s_collecting = false;
		emit_capture();
	}
}

static void count_i2c_error(esp_err_t err, const char *what)
{
	uint32_t errors;
	portENTER_CRITICAL(&s_lock);
	errors = ++s_stats.i2c_errors;
	portEXIT_CRITICAL(&s_lock);
	if (errors == 1 || (errors % I2C_ERROR_LOG_EVERY) == 0)
	{
		ESP_LOGW(TAG, "I2C %s failed: %s (%u errors so far)", what, esp_err_to_name(err), (unsigned)errors);
	}
}

static void drain_fifo(const runtime_cfg_t *cfg)
{
	static uint8_t buf[FIFO_READ_MAX_FRAMES * MPU6050_FIFO_FRAME_BYTES];
	uint16_t count = 0;

	esp_err_t err = mpu6050_fifo_count(&count);
	if (err != ESP_OK)
	{
		count_i2c_error(err, "FIFO count");
		return;
	}

	if (count >= MPU6050_FIFO_SIZE_BYTES - MPU6050_FIFO_FRAME_BYTES)
	{
		// The MPU overwrites old data when full, which breaks frame alignment.
		ESP_LOGW(TAG, "FIFO overflow (%u bytes) - resetting%s", count, s_collecting ? ", capture in progress aborted" : "");
		s_collecting = false;
		portENTER_CRITICAL(&s_lock);
		s_stats.fifo_overflows++;
		portEXIT_CRITICAL(&s_lock);
		err = mpu6050_fifo_reset();
		if (err != ESP_OK)
		{
			count_i2c_error(err, "FIFO reset");
		}
		return;
	}

	uint32_t frames_left = count / MPU6050_FIFO_FRAME_BYTES;
	uint32_t frames_done = 0;
	while (frames_left > 0)
	{
		const uint32_t n = (frames_left < FIFO_READ_MAX_FRAMES) ? frames_left : FIFO_READ_MAX_FRAMES;
		err = mpu6050_fifo_read(buf, n * MPU6050_FIFO_FRAME_BYTES);
		if (err != ESP_OK)
		{
			// A partial read leaves the FIFO misaligned: start over cleanly.
			count_i2c_error(err, "FIFO read");
			s_collecting = false;
			if (mpu6050_fifo_reset() != ESP_OK)
			{
				count_i2c_error(err, "FIFO reset");
			}
			break;
		}
		const int64_t now_us = esp_timer_get_time();
		frames_left -= n;
		for (uint32_t k = 0; k < n; k++)
		{
			// Frame k was sampled (frames after it still to be read) periods ago.
			const uint32_t newer = (n - 1 - k) + frames_left;
			process_frame(&buf[k * MPU6050_FIFO_FRAME_BYTES], now_us - (int64_t)newer * IMU_SAMPLE_PERIOD_US, cfg);
		}
		frames_done += n;
	}

	portENTER_CRITICAL(&s_lock);
	s_stats.samples += frames_done;
	portEXIT_CRITICAL(&s_lock);
}

static void imu_task(void *arg)
{
	ESP_LOGI(TAG, "imu_task started on core %d", xPortGetCoreID());
	runtime_cfg_t cfg;

	for (;;)
	{
		// Data-ready pulse every 5 ms; the timeout keeps the FIFO drained if
		// INT is not wired or an edge was missed.
		ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CONFIG_IMU_POLL_MS));

		portENTER_CRITICAL(&s_lock);
		cfg.thr = s_thresholds;
		cfg.cal = s_calibration;
		cfg.capture_enabled = s_capture_enabled;
		cfg.calib_requested = s_calib_requested;
		portEXIT_CRITICAL(&s_lock);

		if (cfg.calib_requested && !s_calib.active)
		{
			calib_begin();
			s_collecting = false;
		}

		drain_fifo(&cfg);

		if (s_calib.active && (esp_timer_get_time() - s_calib.start_us) > (int64_t)CALIB_TIMEOUT_MS * 1000)
		{
			ESP_LOGW(TAG, "Calibration timed out (%u samples)", (unsigned)s_calib.n);
			s_calib.active = false;
			portENTER_CRITICAL(&s_lock);
			s_calib_result_status = IMU_CALIB_TIMEOUT;
			s_calib_requested = false;
			portEXIT_CRITICAL(&s_lock);
			xSemaphoreGive(s_calib_done);
		}
	}
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

static bool thresholds_valid(const imu_thresholds_t *t)
{
	return t->gyro_dps >= IMU_GYRO_THR_MIN_DPS && t->gyro_dps <= IMU_GYRO_THR_MAX_DPS &&
		   t->acc_g >= IMU_ACC_THR_MIN_G && t->acc_g <= IMU_ACC_THR_MAX_G &&
		   t->hold_ms <= IMU_HOLD_MAX_MS;
}

static void load_config(void)
{
	imu_thresholds_t thr;
	// A blob saved by an older firmware (no hold_ms) has a different size,
	// so nvs_load_data() fails and the new Kconfig defaults apply.
	esp_err_t err = nvs_load_data(NVS_KEY_IMU_THRESH, &thr, sizeof(thr));
	if (err != ESP_OK || !thresholds_valid(&thr))
	{
		memset(&thr, 0, sizeof(thr));
		thr.gyro_dps = (float)CONFIG_IMU_GYRO_THRESHOLD_DPS;
		thr.acc_g = (float)CONFIG_IMU_ACC_THRESHOLD_CG / 100.0f;
		thr.hold_ms = CONFIG_IMU_TRIGGER_HOLD_MS;
		ESP_LOGI(TAG, "Thresholds: Kconfig defaults (NVS: %s)", esp_err_to_name(err));
	}
	s_thresholds = thr;

	imu_calibration_t cal;
	err = nvs_load_data(NVS_KEY_IMU_CALIB, &cal, sizeof(cal));
	if (err != ESP_OK || cal.valid != 1)
	{
		memset(&cal, 0, sizeof(cal));
		ESP_LOGW(TAG, "No IMU calibration stored (%s) - calibrate from the Settings tab", esp_err_to_name(err));
	}
	s_calibration = cal;

	ESP_LOGI(TAG, "Thresholds: gyro %.0f dps, acc %.2f g, hold %u ms | calibration %s, mount %s",
			thr.gyro_dps, thr.acc_g, thr.hold_ms, cal.valid ? "valid" : "none", imu_up_axis_str(cal.up_axis));
}

esp_err_t imu_init(void)
{
	load_config();

	s_calib_done = xSemaphoreCreateBinary();
	s_calib_api_mutex = xSemaphoreCreateMutex();
	if (s_calib_done == NULL || s_calib_api_mutex == NULL)
	{
		return ESP_ERR_NO_MEM;
	}

	ESP_LOGI(TAG, "MPU6050 on I2C%d SDA=%d SCL=%d INT=%d addr=0x%02x @ %d Hz",
			CONFIG_IMU_I2C_PORT, CONFIG_IMU_I2C_SDA_GPIO, CONFIG_IMU_I2C_SCL_GPIO, CONFIG_IMU_INT_GPIO,
			CONFIG_IMU_I2C_ADDRESS, CONFIG_IMU_I2C_HZ);

	ESP_RETURN_ON_ERROR(mpu6050_open(CONFIG_IMU_I2C_PORT, CONFIG_IMU_I2C_SDA_GPIO, CONFIG_IMU_I2C_SCL_GPIO,
									 CONFIG_IMU_I2C_ADDRESS, CONFIG_IMU_I2C_HZ), TAG, "MPU6050 not found");

	uint8_t who = 0;
	ESP_RETURN_ON_ERROR(mpu6050_configure(&who), TAG, "MPU6050 configuration failed");

	portENTER_CRITICAL(&s_lock);
	s_stats.present = true;
	s_stats.who_am_i = who;
	portEXIT_CRITICAL(&s_lock);

#if CONFIG_IMU_INT_GPIO >= 0
	const gpio_config_t io = {
		.pin_bit_mask = 1ULL << CONFIG_IMU_INT_GPIO,
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.pull_down_en = GPIO_PULLDOWN_ENABLE,	// MPU INT is push-pull active high
		.intr_type = GPIO_INTR_POSEDGE,
	};
	ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "INT gpio_config");
#endif
	return ESP_OK;
}

esp_err_t imu_start(QueueHandle_t capture_q, QueueHandle_t live_q)
{
	imu_stats_t st;
	imu_get_stats(&st);
	if (!st.present)
	{
		ESP_LOGE(TAG, "imu_start: no sensor, IMU task not started");
		return ESP_ERR_INVALID_STATE;
	}
	if (capture_q == NULL || live_q == NULL)
	{
		return ESP_ERR_INVALID_ARG;
	}
	s_capture_q = capture_q;
	s_live_q = live_q;

	if (xTaskCreatePinnedToCore(imu_task, "imu_task", IMU_TASK_STACK_SIZE, NULL, IMU_TASK_PRIORITY,
								&s_task, IMU_TASK_CORE_ID) != pdPASS)
	{
		return ESP_ERR_NO_MEM;
	}

#if CONFIG_IMU_INT_GPIO >= 0
	esp_err_t err = gpio_install_isr_service(0);
	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)	// INVALID_STATE: already installed
	{
		ESP_LOGE(TAG, "gpio_install_isr_service: %s - falling back to FIFO polling", esp_err_to_name(err));
		return ESP_OK;
	}
	err = gpio_isr_handler_add(CONFIG_IMU_INT_GPIO, imu_drdy_isr, NULL);
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "gpio_isr_handler_add: %s - falling back to FIFO polling", esp_err_to_name(err));
	}
#else
	ESP_LOGW(TAG, "INT not wired (CONFIG_IMU_INT_GPIO=-1): draining FIFO every %d ms", CONFIG_IMU_POLL_MS);
#endif
	return ESP_OK;
}

void imu_set_capture_enabled(bool enabled)
{
	portENTER_CRITICAL(&s_lock);
	s_capture_enabled = enabled;
	portEXIT_CRITICAL(&s_lock);
}

void imu_get_thresholds(imu_thresholds_t *out)
{
	portENTER_CRITICAL(&s_lock);
	*out = s_thresholds;
	portEXIT_CRITICAL(&s_lock);
}

esp_err_t imu_set_thresholds(const imu_thresholds_t *thr)
{
	if (thr == NULL || !thresholds_valid(thr))
	{
		return ESP_ERR_INVALID_ARG;
	}
	portENTER_CRITICAL(&s_lock);
	s_thresholds = *thr;
	portEXIT_CRITICAL(&s_lock);

	esp_err_t err = nvs_save_data(NVS_KEY_IMU_THRESH, thr, sizeof(*thr));
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "Thresholds applied but not saved to NVS: %s", esp_err_to_name(err));
		return err;
	}
	ESP_LOGI(TAG, "Thresholds set: gyro %.0f dps, acc %.2f g, hold %u ms", thr->gyro_dps, thr->acc_g, thr->hold_ms);
	return ESP_OK;
}

void imu_get_calibration(imu_calibration_t *out)
{
	portENTER_CRITICAL(&s_lock);
	*out = s_calibration;
	portEXIT_CRITICAL(&s_lock);
}

imu_calib_status_t imu_calibrate(imu_calibration_t *out)
{
	imu_stats_t st;
	imu_get_stats(&st);
	if (!st.present || s_task == NULL)
	{
		return IMU_CALIB_NO_SENSOR;
	}
	if (xSemaphoreTake(s_calib_api_mutex, 0) != pdTRUE)
	{
		return IMU_CALIB_BUSY;
	}

	xSemaphoreTake(s_calib_done, 0);	// clear a stale give
	portENTER_CRITICAL(&s_lock);
	s_calib_requested = true;
	portEXIT_CRITICAL(&s_lock);

	imu_calib_status_t status = IMU_CALIB_TIMEOUT;
	imu_calibration_t cal = { 0 };
	if (xSemaphoreTake(s_calib_done, pdMS_TO_TICKS(CALIB_TIMEOUT_MS + 1000)) == pdTRUE)
	{
		portENTER_CRITICAL(&s_lock);
		status = s_calib_result_status;
		cal = s_calib_result;
		if (status == IMU_CALIB_OK)
		{
			s_calibration = cal;
		}
		portEXIT_CRITICAL(&s_lock);
	}
	else
	{
		portENTER_CRITICAL(&s_lock);
		s_calib_requested = false;
		portEXIT_CRITICAL(&s_lock);
	}

	if (status == IMU_CALIB_OK)
	{
		esp_err_t err = nvs_save_data(NVS_KEY_IMU_CALIB, &cal, sizeof(cal));
		if (err != ESP_OK)
		{
			ESP_LOGE(TAG, "Calibration applied but not saved to NVS: %s", esp_err_to_name(err));
			status = IMU_CALIB_SAVE_FAILED;
		}
		else
		{
			ESP_LOGI(TAG, "Calibration saved: acc off [%d %d %d] gyro off [%d %d %d] LSB, mount %s",
					cal.acc_offset[0], cal.acc_offset[1], cal.acc_offset[2],
					cal.gyro_offset[0], cal.gyro_offset[1], cal.gyro_offset[2], imu_up_axis_str(cal.up_axis));
		}
	}
	if (out != NULL)
	{
		*out = cal;
	}
	xSemaphoreGive(s_calib_api_mutex);
	return status;
}

void imu_get_stats(imu_stats_t *out)
{
	portENTER_CRITICAL(&s_lock);
	*out = s_stats;
	portEXIT_CRITICAL(&s_lock);
}

void imu_capture_free(capture_t *capture)
{
	heap_caps_free(capture);
}

const char *imu_calib_status_str(imu_calib_status_t status)
{
	switch (status)
	{
		case IMU_CALIB_OK:			return "ok";
		case IMU_CALIB_NOT_STILL:	return "board not still";
		case IMU_CALIB_BAD_GRAVITY:	return "gravity not ~1 g";
		case IMU_CALIB_TIMEOUT:		return "timeout (no samples)";
		case IMU_CALIB_NO_SENSOR:	return "no sensor";
		case IMU_CALIB_BUSY:		return "already running";
		case IMU_CALIB_SAVE_FAILED:	return "applied, NVS save failed";
		default:					return "unknown";
	}
}

const char *imu_up_axis_str(uint8_t up_axis)
{
	static const char *const names[] = { "unknown", "+X", "-X", "+Y", "-Y", "+Z", "-Z" };
	return (up_axis < sizeof(names) / sizeof(names[0])) ? names[up_axis] : "unknown";
}
