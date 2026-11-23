/*
 * recorder.h
 *
 * Recorder: owns the dataset. recorder_task is the *consumer* of the
 * capture queue (filled by imu_task) and of the command queue (filled by
 * the HTTP/WebSocket handlers through recorder_post()).
 *
 * State machine:
 *
 *   IDLE --session_start--> ARMED --capture--> PENDING_LABEL --label/skip/auto-skip--> ARMED
 *     ^                       |                     |
 *     +------session_stop-----+---------------------+  (a pending capture is discarded)
 *
 * Captures are only produced while ARMED (the recorder drives
 * imu_set_capture_enabled()); one arriving in any other state is freed.
 *
 * Storage: a labelled sample first stays in PSRAM ("unsaved", the dataset
 * is dirty) to spare flash writes. Unsaved samples are appended to
 * /data/dataset.bin on LittleFS (binary records: JSON metadata + raw int16
 * samples + CRC32, see dataset_store.h, fsync'ed) when their number reaches
 * the auto-save threshold, at the end of a session, on "Store to flash"
 * (REC_CMD_FLUSH) and before a restart (recorder_flush_sync()). Unsaved
 * samples are lost on a reset. Everything is indexed in PSRAM; the index
 * is rebuilt from the file on boot. Deletions of stored samples:
 *  - the record at the end of the file (always the case for "undo" right
 *    after labelling) is removed by truncating the file;
 *  - any other record gets a tombstone record appended, and the file is
 *    compacted (rewritten without dead records) on the next boot or with
 *    the "compact" command, if there is room for the copy.
 * Sample ids are not reused while the dataset exists (the counter lives in
 * NVS); "clear all" resets it to 1.
 *
 * The read API below is thread-safe (one mutex around the shared state)
 * and never blocks on flash I/O.
 */

#ifndef RECORDER_H_
#define RECORDER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "imu.h"
#include "labels.h"

#ifdef __cplusplus
extern "C" {
#endif

#define REC_RIDER_MAX		32		// bytes including NUL (UTF-8)
#define REC_NOTICE_MAX		96
#define REC_META_MAX		1024				// max metadata JSON per record (bytes, without NUL)
#define REC_DATA_MAX		(4 * 500 * 12)		// max sample bytes per record (n x 6 int16)

typedef enum {
	REC_STATE_IDLE = 0,			// no session
	REC_STATE_ARMED,			// session active, trick selected, waiting for a trigger
	REC_STATE_PENDING_LABEL,	// a capture waits for a label
} rec_state_t;

typedef enum {
	REC_CMD_SESSION_START = 0,
	REC_CMD_SESSION_STOP,
	REC_CMD_SELECT_TRICK,
	REC_CMD_LABEL,
	REC_CMD_SKIP,
	REC_CMD_UNDO_LAST,
	REC_CMD_DELETE,
	REC_CMD_SET_THRESHOLDS,
	REC_CMD_CALIBRATE,
	REC_CMD_COMPACT,
	REC_CMD_CLEAR_ALL,
	REC_CMD_LABEL_ADD,			// add a name to a label category
	REC_CMD_LABEL_REMOVE,
	REC_CMD_LABEL_REORDER,		// new order of a whole category (drag & drop)
	REC_CMD_LABEL_RESET,
	REC_CMD_FLUSH,				// store unsaved samples to flash
	REC_CMD_FLUSH_SYNC,			// same, used by recorder_flush_sync()
	REC_CMD_SET_AUTOSAVE,		// auto-save threshold (samples)
} rec_cmd_type_t;

typedef struct {
	rec_cmd_type_t type;
	union {
		struct {
			char rider[REC_RIDER_MAX];
			label_name_t trick;
			label_name_t obstacle;
			int64_t browser_unix_ms;	// browser clock at session start (0 = unknown)
		} session;						// SESSION_START
		label_name_t name;				// SELECT_TRICK (trick), LABEL (quality)
		uint32_t id;					// DELETE
		uint16_t autosave_every;		// SET_AUTOSAVE
		imu_thresholds_t thresholds;	// SET_THRESHOLDS
		struct {
			label_cat_t cat;
			label_name_t name;
			// LABEL_REORDER: heap array (PSRAM) of `count` names. Ownership
			// passes to recorder_task once recorder_post() succeeds (the
			// caller frees it if the post fails).
			label_name_t *order;
			uint8_t count;
		} label;						// LABEL_ADD / LABEL_REMOVE / LABEL_REORDER / LABEL_RESET
	};
} recorder_cmd_t;

// Event bits passed to the event callback (coalescing: several changes may
// arrive as one call).
#define REC_EVT_STATE		(1u << 0)	// state, session, counters or notice changed
#define REC_EVT_CAPTURE		(1u << 1)	// a new capture is pending a label
#define REC_EVT_DATASET		(1u << 2)	// samples added or removed
#define REC_EVT_LABELS		(1u << 3)	// label catalog changed

typedef void (*recorder_event_cb_t)(uint32_t events, void *ctx);

typedef enum {
	REC_NOTICE_INFO = 0,
	REC_NOTICE_WARN,
	REC_NOTICE_ERROR,
} rec_notice_level_t;

typedef struct {
	rec_state_t state;
	bool storage_ok;
	bool calibrating;

	// Session
	bool session_active;
	char rider[REC_RIDER_MAX];
	label_name_t trick;
	label_name_t obstacle;

	// Pending capture
	uint32_t pending_seq;			// capture seq, 0 if none
	uint32_t pending_age_ms;
	uint32_t auto_skip_in_ms;		// 0 if auto-skip disabled or nothing pending
	float pending_peak_gyro_dps;
	float pending_peak_acc_g;
	uint8_t pending_trigger_source;

	// Dataset
	uint32_t total;					// live samples
	uint32_t last_id;				// highest live id, 0 if none
	uint32_t next_id;
	uint32_t dataset_rev;			// incremented on every add/remove
	uint32_t tombstones;			// dead records reclaimable by compaction
	uint32_t unsaved;				// labelled samples only in RAM ("dirty")
	uint16_t autosave_every;		// store to flash after this many unsaved samples
	uint16_t ram_max;				// RAM buffer capacity (samples)
	size_t file_bytes;
	size_t fs_total_bytes;
	size_t fs_used_bytes;

	// Last user-facing message ("Saved #12 kickflip / clean", errors...)
	uint32_t notice_seq;
	rec_notice_level_t notice_level;
	char notice[REC_NOTICE_MAX];
} recorder_status_t;

/** One row of the dataset list. */
typedef struct {
	uint32_t id;
	int64_t t_unix_ms;
	float peak_gyro_dps;
	float peak_acc_g;
	char rider[REC_RIDER_MAX];
	label_name_t trick;
	label_name_t quality;
	label_name_t obstacle;
	bool unsaved;					// still only in RAM
} recorder_sample_info_t;

/** Per (trick, quality) sample count. */
typedef struct {
	label_name_t trick;
	label_name_t quality;
	uint32_t count;
} recorder_count_t;

/** Where a record lives in dataset.bin (for the export). */
typedef struct {
	uint32_t id;
	uint32_t offset;
	uint32_t length;
} recorder_export_entry_t;

/**
 * Initializes the label catalog, mounts LittleFS, loads the id counter
 * from NVS, converts a firmware-0.1.0 dataset.jsonl if present, and
 * rebuilds the index from dataset.bin (compacting it if it
 * has tombstones). Requires nvs_init_storage().
 * @param capture_q  queue of capture_t* filled by imu_task
 */
esp_err_t recorder_init(QueueHandle_t capture_q);

/** Starts recorder_task. */
esp_err_t recorder_start(void);

/** Posts a command for recorder_task. @return ESP_ERR_TIMEOUT if the queue stays full. */
esp_err_t recorder_post(const recorder_cmd_t *cmd, TickType_t wait);

/**
 * Stores all unsaved samples to flash and waits until recorder_task has done
 * it (e.g. before a restart). Must not be called from recorder_task.
 * @return ESP_OK, ESP_ERR_TIMEOUT, or the flash error.
 */
esp_err_t recorder_flush_sync(TickType_t wait);

/** Registers the (single) event listener, called from recorder_task. */
void recorder_set_event_cb(recorder_event_cb_t cb, void *ctx);

void recorder_get_status(recorder_status_t *out);

/**
 * Copies the dataset list into a newly allocated PSRAM array (free with
 * free()). *out is NULL when the dataset is empty.
 */
esp_err_t recorder_list_samples(recorder_sample_info_t **out, size_t *count);

/** Aggregates counts per (trick, quality) into @p out. @return number of rows. */
size_t recorder_get_counts(recorder_count_t *out, size_t max);

/**
 * Copies the pending capture, decimated by @p decim, into @p out.
 * @return ESP_ERR_NOT_FOUND when nothing is pending.
 */
esp_err_t recorder_get_pending_preview(uint32_t *seq, uint16_t *trigger_index, imu_sample_t *out,
									   size_t max_points, size_t decim, size_t *n_out);

/** Snapshot of the record locations (PSRAM array, free with free()). */
esp_err_t recorder_export_snapshot(recorder_export_entry_t **out, size_t *count);

/**
 * Reads and verifies one record: @p meta receives its metadata JSON object
 * (NUL-terminated, meta_cap >= REC_META_MAX + 1), @p data the raw samples
 * (n x 6 int16 little-endian, data_cap >= REC_DATA_MAX).
 * @return ESP_ERR_NOT_FOUND if the record moved, was deleted or is damaged
 *         (the caller should skip it).
 */
esp_err_t recorder_read_record(const recorder_export_entry_t *entry, char *meta, size_t meta_cap,
							   uint8_t *data, size_t data_cap, size_t *data_len);

const char *recorder_state_str(rec_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* RECORDER_H_ */
