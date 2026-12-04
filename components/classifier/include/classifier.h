/*
 * classifier.h
 *
 * Trick classifier: runs the Edge Impulse impulse (spectral features + a
 * small quantized neural network, ei_model/) over one capture window.
 *
 * The model was trained on the dataset export: 500 samples at 200 Hz, axes
 * accX, accY, accZ (m/s^2) and gyrX, gyrY, gyrZ (deg/s), calibration offsets
 * applied - exactly what tools/export_to_edge_impulse.py writes. The capture
 * holds the same samples as raw int16, so classifier_run() only scales them
 * (IMU_ACC_SCALE_TO_MS2, IMU_GYRO_SCALE_TO_DPS) on the fly, without a copy.
 *
 * Not thread-safe: call classifier_run() from one task (recorder_task).
 */

#ifndef CLASSIFIER_H_
#define CLASSIFIER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#include "imu.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CLASSIFIER_MAX_LABELS	16

typedef struct {
	int8_t top;								// index of the best label
	float top_score;						// 0..1
	bool confident;							// top_score >= classifier_threshold()
	uint8_t n_labels;
	float scores[CLASSIFIER_MAX_LABELS];	// per label, same order as classifier_label()
	uint32_t dsp_us;						// feature extraction time
	uint32_t nn_us;							// neural network time
} classifier_result_t;

/**
 * Checks that the model matches the capture (window length, rate, axes).
 * @return ESP_ERR_NOT_SUPPORTED if it does not: classifier_run() then
 *         refuses to run and classifier_ready() is false.
 */
esp_err_t classifier_init(void);

bool classifier_ready(void);

/** Classifies one capture (cap->len must be the model window). */
esp_err_t classifier_run(const capture_t *cap, classifier_result_t *out);

size_t classifier_label_count(void);

/** Label @p i (0 .. classifier_label_count() - 1), "" if out of range. */
const char *classifier_label(size_t i);

/** Minimum score for a confident answer (Edge Impulse project setting). */
float classifier_threshold(void);

/** Edge Impulse project name, e.g. "Impo1.0". */
const char *classifier_model_name(void);

/** Edge Impulse deployment version. */
int classifier_model_version(void);

#ifdef __cplusplus
}
#endif

#endif /* CLASSIFIER_H_ */
