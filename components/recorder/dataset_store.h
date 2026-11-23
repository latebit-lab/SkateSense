/*
 * dataset_store.h
 *
 * LittleFS-backed dataset file /data/dataset.bin (private to recorder).
 * Append-only sequence of binary records:
 *
 *   store_rec_hdr_t (20 B, little-endian)
 *   meta  [meta_len bytes]  UTF-8 JSON object, e.g. {"id":12,"trick":"ollie",...}
 *   data  [data_len bytes]  n x 6 int16 little-endian (ax ay az gx gy gz)
 *
 * crc32 (esp_rom_crc32_le) covers meta + data. A tombstone record (type
 * STORE_REC_TOMBSTONE) has no meta/data and marks `id` as deleted.
 * Every append is fsync'ed before it returns.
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
#define STORE_DATASET_PATH		STORE_BASE_PATH "/dataset.bin"
#define STORE_TMP_PATH			STORE_BASE_PATH "/dataset.tmp"
#define STORE_LEGACY_PATH		STORE_BASE_PATH "/dataset.jsonl"	// base64 JSONL format (firmware <= 0.1.0)

#define STORE_REC_MAGIC			0x314B5353u		// "SSK1" in file byte order
#define STORE_REC_VERSION		1
#define STORE_META_MAX			1024			// limit accepted when reading
#define STORE_DATA_MAX			(4 * 500 * 12)	// up to 4x the 2.5 s window

typedef enum {
	STORE_REC_SAMPLE = 1,
	STORE_REC_TOMBSTONE = 2,
} store_rec_type_t;

typedef struct {
	uint32_t magic;			// STORE_REC_MAGIC
	uint8_t  type;			// store_rec_type_t
	uint8_t  version;		// STORE_REC_VERSION
	uint16_t meta_len;
	uint32_t id;
	uint32_t data_len;
	uint32_t crc32;			// over meta + data
} store_rec_hdr_t;

_Static_assert(sizeof(store_rec_hdr_t) == 20, "record header must be 20 bytes, no padding");

/** Mounts the LittleFS partition (formats it if it cannot be mounted). */
esp_err_t store_mount(void);

esp_err_t store_info(size_t *total_bytes, size_t *used_bytes);

/** Size of @p path in bytes (0 if it does not exist). */
size_t store_path_size(const char *path);

/** Current dataset file size (0 if it does not exist). */
size_t store_file_size(void);

/**
 * Appends one record (header built here) and fsyncs. On failure the file is
 * truncated back to @p expected_size so no partial record is left behind.
 * @param[out] rec_len total bytes written (header + meta + data), may be NULL
 */
esp_err_t store_append_record(store_rec_type_t type, uint32_t id, const char *meta, size_t meta_len,
							  const void *data, size_t data_len, size_t expected_size, size_t *rec_len);

esp_err_t store_truncate(size_t len);

/**
 * Reads and verifies (magic, version, lengths, CRC) the record at @p offset.
 * @p meta is NUL-terminated. @return ESP_ERR_INVALID_CRC / ESP_ERR_INVALID_SIZE
 *         / ESP_ERR_NOT_FOUND on a bad or missing record.
 */
esp_err_t store_read_record(uint32_t offset, store_rec_hdr_t *hdr, char *meta, size_t meta_cap,
							uint8_t *data, size_t data_cap);

/**
 * Callback for each valid record. @p meta is NUL-terminated (empty for
 * tombstones), @p rec_len is header + meta + data. Return false to stop.
 */
typedef bool (*store_rec_cb_t)(const store_rec_hdr_t *hdr, const char *meta, const uint8_t *data,
							   uint32_t offset, uint32_t rec_len, void *ctx);

typedef struct {
	uint32_t records;		// valid records passed to the callback
	uint32_t bad_records;	// CRC errors (skipped)
	uint32_t skipped_bytes;	// garbage skipped while resynchronising on the magic
	size_t valid_end;		// end of the last valid record (a torn tail starts here)
} store_scan_result_t;

/**
 * Reads the file record by record. Records with a bad CRC are skipped; after
 * a corrupt header the scan searches forward for the next valid record.
 * Buffers: @p meta (meta_cap >= STORE_META_MAX + 1), @p data (data_cap >= STORE_DATA_MAX).
 */
esp_err_t store_scan(char *meta, size_t meta_cap, uint8_t *data, size_t data_cap,
					 store_rec_cb_t cb, void *ctx, store_scan_result_t *result);

/** Filter for store_rewrite(): return true to keep the record. */
typedef bool (*store_keep_cb_t)(const store_rec_hdr_t *hdr, const char *meta, void *ctx);

/** Writes the kept (valid) records to a temporary file and renames it over the dataset. */
esp_err_t store_rewrite(char *meta, size_t meta_cap, uint8_t *data, size_t data_cap,
						store_keep_cb_t keep, void *ctx);

/** Deletes @p path (no error if it does not exist). */
esp_err_t store_remove(const char *path);

/** Deletes the dataset file. */
esp_err_t store_clear(void);

/** Callback for each complete line of the legacy JSONL file ('\n' included). */
typedef bool (*store_line_cb_t)(const char *line, size_t len, void *ctx);

/** Reads the legacy dataset.jsonl line by line (for the one-time migration). */
esp_err_t store_legacy_scan(char *buf, size_t cap, store_line_cb_t cb, void *ctx);

#endif /* RECORDER_DATASET_STORE_H_ */
