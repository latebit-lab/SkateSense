/*
 * test_log.h
 *
 * Model test log: /data/test_log.csv on the dataset's LittleFS partition
 * (private to recorder). One CSV row per classified capture, appended in
 * one batch (and fsync'ed once) when the results kept in RAM are saved.
 * The first line is the header, which names the model's labels; when
 * results of a model with another header are saved, the old log is kept as
 * test_log.prev.csv and a new one is started.
 */

#ifndef RECORDER_TEST_LOG_H_
#define RECORDER_TEST_LOG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include "esp_err.h"

#include "dataset_store.h"

#define TEST_LOG_PATH			STORE_BASE_PATH "/test_log.csv"
#define TEST_LOG_PREV_PATH		STORE_BASE_PATH "/test_log.prev.csv"
#define TEST_LOG_LINE_MAX		512

/**
 * Makes sure the log starts with @p header (no trailing newline): a log
 * with another header is renamed to TEST_LOG_PREV_PATH (@p rotated = true).
 * The file itself is created by test_log_open().
 */
esp_err_t test_log_prepare(const char *header, bool *rotated);

/**
 * Opens the log for appending, writing @p header first into a new file.
 * Write rows with fprintf(f, "%s\n", row), then test_log_close().
 * @return NULL on error.
 */
FILE *test_log_open(const char *header);

/** Flushes, fsyncs and closes. @return ESP_FAIL if any write failed. */
esp_err_t test_log_close(FILE *f);

/** Data rows (without the header) and file size; 0/0 if there is no log. */
void test_log_stats(size_t *rows, size_t *bytes);

esp_err_t test_log_clear(void);

#endif /* RECORDER_TEST_LOG_H_ */
