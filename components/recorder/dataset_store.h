/*
 * dataset_store.h
 *
 * LittleFS-backed storage of /data/dataset.jsonl (private to recorder).
 * One JSON object per line; see recorder.c for the record format. All
 * writes are followed by fsync(), so a line is durable once
 * store_append() returns.
 *
 * Only recorder_task writes; esp_littlefs serializes concurrent readers
 * (the export handler) internally.
 */

#ifndef RECORDER_DATASET_STORE_H_
#define RECORDER_DATASET_STORE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define STORE_BASE_PATH			"/data"
#define STORE_PARTITION_LABEL	"storage"
#define STORE_DATASET_PATH		STORE_BASE_PATH "/dataset.jsonl"
#define STORE_TMP_PATH			STORE_BASE_PATH "/dataset.tmp"

/** Mounts the LittleFS partition (formats it if it cannot be mounted). */
esp_err_t store_mount(void);

esp_err_t store_info(size_t *total_bytes, size_t *used_bytes);

/** Current dataset file size (0 if it does not exist). */
size_t store_file_size(void);

/**
 * Appends @p len bytes and fsyncs. On failure the file is truncated back
 * to @p expected_size so no partial line is left behind.
 */
esp_err_t store_append(const char *data, size_t len, size_t expected_size);

esp_err_t store_truncate(size_t len);

/** Reads exactly @p len bytes at @p offset. */
esp_err_t store_read_at(uint32_t offset, char *buf, size_t len);

/**
 * Callback for each complete line (including its '\n', NUL-terminated
 * in @p line). Return false to stop the scan.
 */
typedef bool (*store_line_cb_t)(const char *line, size_t len, uint32_t offset, void *ctx);

/**
 * Reads the file line by line into @p buf (cap bytes). Lines longer than
 * the buffer are skipped (logged). @p valid_end receives the end offset
 * of the last complete line, so a torn tail can be cut off.
 */
esp_err_t store_scan(char *buf, size_t cap, store_line_cb_t cb, void *ctx, size_t *valid_end);

/** Line filter for store_rewrite(): return true to keep the line. */
typedef bool (*store_keep_cb_t)(const char *line, size_t len, void *ctx);

/** Writes the kept lines to a temporary file and renames it over the dataset. */
esp_err_t store_rewrite(char *buf, size_t cap, store_keep_cb_t keep, void *ctx);

/** Deletes the dataset file. */
esp_err_t store_clear(void);

#endif /* RECORDER_DATASET_STORE_H_ */
