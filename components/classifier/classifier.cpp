/*
 * classifier.cpp
 *
 * C wrapper around the Edge Impulse C++ SDK. See classifier.h.
 */

#include "classifier.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"

// The SDK headers are third-party code: do not let their warnings fail the build.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wuninitialized"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#pragma GCC diagnostic pop

static const char TAG[] = "classifier";

static bool s_ready;

static_assert(EI_CLASSIFIER_LABEL_COUNT <= CLASSIFIER_MAX_LABELS, "raise CLASSIFIER_MAX_LABELS");
static_assert(sizeof(imu_sample_t) == IMU_AXES * sizeof(int16_t), "imu_sample_t must be packed int16[6]");

// Axis scale, in the order of imu_sample_t::v and of the model's axes
// (accX, accY, accZ, gyrX, gyrY, gyrZ): raw LSB -> m/s^2, deg/s.
static const float k_scale[IMU_AXES] = {
	(float)IMU_ACC_SCALE_TO_MS2, (float)IMU_ACC_SCALE_TO_MS2, (float)IMU_ACC_SCALE_TO_MS2,
	(float)IMU_GYRO_SCALE_TO_DPS, (float)IMU_GYRO_SCALE_TO_DPS, (float)IMU_GYRO_SCALE_TO_DPS,
};

// The capture being classified (classifier_run() is single-threaded).
static const capture_t *s_cap;

/** signal_t callback: features are interleaved, index = sample * 6 + axis. */
static int get_features(size_t offset, size_t length, float *out)
{
	const int16_t *raw = &s_cap->data[0].v[0];
	for (size_t i = 0; i < length; i++)
	{
		const size_t f = offset + i;
		out[i] = (float)raw[f] * k_scale[f % IMU_AXES];
	}
	return 0;
}

extern "C" esp_err_t classifier_init(void)
{
	s_ready = false;
	if (EI_CLASSIFIER_RAW_SAMPLE_COUNT != IMU_CAPTURE_LEN || EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME != IMU_AXES ||
		EI_CLASSIFIER_FREQUENCY != IMU_SAMPLE_RATE_HZ ||
		strcmp(EI_CLASSIFIER_FUSION_AXES_STRING, "accX + accY + accZ + gyrX + gyrY + gyrZ") != 0)
	{
		ESP_LOGE(TAG, "Model %s v%d does not match the capture: %d samples x %d axes at %d Hz (%s), "
				 "capture is %d x %d at %d Hz - tests disabled",
				 EI_CLASSIFIER_PROJECT_NAME, EI_CLASSIFIER_PROJECT_DEPLOY_VERSION,
				 (int)EI_CLASSIFIER_RAW_SAMPLE_COUNT, (int)EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME,
				 (int)EI_CLASSIFIER_FREQUENCY, EI_CLASSIFIER_FUSION_AXES_STRING,
				 IMU_CAPTURE_LEN, IMU_AXES, IMU_SAMPLE_RATE_HZ);
		return ESP_ERR_NOT_SUPPORTED;
	}
	run_classifier_init();
	s_ready = true;
	ESP_LOGI(TAG, "Model %s v%d: %d labels, threshold %.2f", EI_CLASSIFIER_PROJECT_NAME,
			 EI_CLASSIFIER_PROJECT_DEPLOY_VERSION, (int)EI_CLASSIFIER_LABEL_COUNT, (double)EI_CLASSIFIER_THRESHOLD);
	return ESP_OK;
}

extern "C" bool classifier_ready(void)
{
	return s_ready;
}

extern "C" esp_err_t classifier_run(const capture_t *cap, classifier_result_t *out)
{
	memset(out, 0, sizeof(*out));
	out->top = -1;
	if (!s_ready)
	{
		return ESP_ERR_INVALID_STATE;
	}
	if (cap == NULL || cap->len != EI_CLASSIFIER_RAW_SAMPLE_COUNT)
	{
		return ESP_ERR_INVALID_ARG;
	}

	s_cap = cap;
	signal_t signal;
	signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
	signal.get_data = &get_features;

	ei_impulse_result_t result;
	memset(&result, 0, sizeof(result));
	const EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
	s_cap = NULL;
	if (err != EI_IMPULSE_OK)
	{
		ESP_LOGE(TAG, "run_classifier failed: %d", (int)err);
		return ESP_FAIL;
	}

	out->n_labels = EI_CLASSIFIER_LABEL_COUNT;
	for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++)
	{
		out->scores[i] = result.classification[i].value;
		if (out->top < 0 || out->scores[i] > out->top_score)
		{
			out->top = (int8_t)i;
			out->top_score = out->scores[i];
		}
	}
	out->confident = out->top_score >= (float)EI_CLASSIFIER_THRESHOLD;
	out->dsp_us = (uint32_t)result.timing.dsp_us;
	out->nn_us = (uint32_t)result.timing.classification_us;
	return ESP_OK;
}

extern "C" size_t classifier_label_count(void)
{
	return EI_CLASSIFIER_LABEL_COUNT;
}

extern "C" const char *classifier_label(size_t i)
{
	return (i < EI_CLASSIFIER_LABEL_COUNT) ? ei_classifier_inferencing_categories[i] : "";
}

extern "C" float classifier_threshold(void)
{
	return (float)EI_CLASSIFIER_THRESHOLD;
}

extern "C" const char *classifier_model_name(void)
{
	return EI_CLASSIFIER_PROJECT_NAME;
}

extern "C" int classifier_model_version(void)
{
	return EI_CLASSIFIER_PROJECT_DEPLOY_VERSION;
}
