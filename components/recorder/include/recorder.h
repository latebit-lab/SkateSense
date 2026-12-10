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
 *   IDLE --test_start--> TESTING --capture--> classify, log, TESTING
 *     ^                     |
 *     +-----test_stop-------+
 *
 * Captures are only produced while ARMED or TESTING (the recorder drives
 * imu_set_capture_enabled()); one arriving in any other state is freed.
 * A recording session and a model test exclude each other.
 *
 * Model test: every capture is classified on the device (classifier.h) and
 * the result, with its timestamp, is kept in RAM (CONFIG_RECORDER_TEST_RAM_RESULTS,
 * oldest dropped when full, lost on reboot). The test_save command appends
 * every result not saved yet to the test log on flash (/data/test_log.csv,
 * see test_log.h). The dataset is not touched.
 *
 * Storage: each labelled sample is appended to /data/dataset.bin on
 * LittleFS as a binary record (JSON metadata + raw int16 samples + CRC32,
 * see dataset_store.h), fsync'ed before the label is acknowledged, and
 * indexed in PSRAM; the index is rebuilt from the file on boot. Deletions:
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
#define REC_TEST_HISTORY	30					// latest test results sent to the web app
#define REC_TEST_LABELS_MAX	16					// = CLASSIFIER_MAX_LABELS
#define REC_TEST_GATE_ACC_MAX_G		((float)IMU_ACC_RANGE_G)	// limits of the test gate (sensor range)
#define REC_TEST_GATE_GYRO_MAX_DPS	((float)IMU_GYRO_RANGE_DPS)

/** The rider's natural stance (front foot), stored with every sample. */
typedef enum {
	REC_STANCE_REGULAR = 0,		// left foot forward
	REC_STANCE_GOOFY,			// right foot forward
} rec_stance_t;

typedef enum {
	REC_STATE_IDLE = 0,			// no session
	REC_STATE_ARMED,			// session active, trick selected, waiting for a trigger
	REC_STATE_PENDING_LABEL,	// a capture waits for a label
	REC_STATE_TESTING,			// model test running: every capture is classified and logged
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
	REC_CMD_TEST_START,
	REC_CMD_TEST_STOP,
	REC_CMD_TEST_EXPECT,		// change the expected trick during a test
	REC_CMD_TEST_SAVE,			// append every unsaved result in RAM to the test log on flash
	REC_CMD_TEST_CLEAR,			// forget the results in RAM (saved or not)
	REC_CMD_TEST_LOG_CLEAR,		// delete the test log on flash
	REC_CMD_TEST_SET_GATE,		// minimum capture peaks for classification
} rec_cmd_type_t;

/**
 * Model test gate: a capture is classified only when both its peak |acc|
 * and its peak |gyro| reach these values; weaker ones are ignored. The
 * trigger thresholds stay as they are, so the capture window is aligned
 * like the training data.
 */
typedef struct {
	float min_acc_g;
	float min_gyro_dps;
} rec_test_gate_t;

typedef struct {
	rec_cmd_type_t type;
	union {
		struct {
			char rider[REC_RIDER_MAX];
			uint8_t stance;				// rec_stance_t
			label_name_t trick;
			label_name_t obstacle;
			int64_t browser_unix_ms;	// browser clock at session start (0 = unknown)
		} session;						// SESSION_START
		label_name_t name;				// SELECT_TRICK (trick)
		struct {
			label_name_t quality;
			// Trim range into the pending capture's data[], applied before
			// the sample is saved. trim_end == 0 means "no trim" (the full
			// capture is kept), so older browser pages that never send a
			// range keep working unchanged.
			uint16_t trim_start;
			uint16_t trim_end;			// exclusive
		} trim_label;					// LABEL
		uint32_t id;					// DELETE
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
		struct {
			char rider[REC_RIDER_MAX];
			uint8_t stance;				// rec_stance_t
			label_name_t expected;		// trick the rider is doing, "" = not specified
			int64_t browser_unix_ms;	// browser clock at test start (0 = unknown)
		} test;							// TEST_START / TEST_EXPECT (expected only)
		rec_test_gate_t gate;			// TEST_SET_GATE
	};
} recorder_cmd_t;

// Event bits passed to the event callback (coalescing: several changes may
// arrive as one call).
#define REC_EVT_STATE		(1u << 0)	// state, session, counters or notice changed
#define REC_EVT_CAPTURE		(1u << 1)	// a new capture is pending a label
#define REC_EVT_DATASET		(1u << 2)	// samples added or removed
#define REC_EVT_LABELS		(1u << 3)	// label catalog changed
#define REC_EVT_TEST		(1u << 4)	// a new test result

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
	uint8_t stance;					// rec_stance_t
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
	uint32_t tombstones;			// dead lines reclaimable by compaction
	size_t file_bytes;
	size_t fs_total_bytes;
	size_t fs_used_bytes;

	// Model test (state TESTING)
	bool test_model_ok;				// classifier loaded and matching the capture
	char test_rider[REC_RIDER_MAX];
	uint8_t test_stance;			// rec_stance_t
	label_name_t test_expected;		// "" = not specified
	uint32_t test_n;				// results in the current (or last) test
	uint32_t test_n_expected;		// ... of them with an expected trick
	uint32_t test_n_correct;		// ... of them detected as the expected trick
	rec_test_gate_t test_gate;
	uint32_t test_rejected;			// captures below the gate in the current (or last) test
	uint32_t test_reject_seq;		// capture seq of the last rejected one, 0 if none
	float test_reject_acc_g;		// ... its peaks
	float test_reject_gyro_dps;
	uint32_t test_ram_n;			// results in RAM
	uint32_t test_ram_max;			// RAM capacity
	uint32_t test_unsaved;			// ... of them not saved to flash yet
	uint32_t test_dropped;			// unsaved results dropped because the RAM was full
	uint32_t test_log_rows;			// rows in the test log
	size_t test_log_bytes;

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
	uint8_t stance;					// rec_stance_t
	label_name_t trick;
	label_name_t quality;
	label_name_t obstacle;
} recorder_sample_info_t;

/** One classified capture of a model test. */
typedef struct {
	uint32_t id;					// result number since boot (1, 2, ...)
	uint32_t capture_seq;
	int64_t t_unix_ms;				// 0 if the browser clock was unknown at test start
	uint32_t uptime_ms;				// trigger time since boot
	label_name_t expected;			// "" = not specified
	int8_t top;						// index into classifier_label(), -1 on error
	float top_score;
	bool confident;					// top_score >= the model threshold
	uint8_t n_labels;
	float scores[REC_TEST_LABELS_MAX];
	float peak_gyro_dps;
	float peak_acc_g;
	uint8_t trigger_source;			// imu_trigger_source_t bits
	uint16_t dsp_ms;
	uint16_t nn_ms;
	bool saved;						// written to the test log on flash
	uint8_t stance;					// rec_stance_t
	char rider[REC_RIDER_MAX];
} rec_test_result_t;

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

/**
 * Copies up to @p max of the latest test results, oldest first.
 * @return number copied.
 */
size_t recorder_get_test_results(rec_test_result_t *out, size_t max);

/**
 * Copies the capture of the latest test result, decimated by @p decim
 * (like recorder_get_pending_preview()). @p id receives the result id.
 * @return ESP_ERR_NOT_FOUND when there is none.
 */
esp_err_t recorder_get_test_preview(uint32_t *id, uint16_t *trigger_index, imu_sample_t *out,
									size_t max_points, size_t decim, size_t *n_out);

/** Path of the test log (CSV), for the download handler. */
const char *recorder_test_log_path(void);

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

/** "regular" / "goofy". */
const char *recorder_stance_str(uint8_t stance);

/** Parses "regular" / "goofy". @return false for anything else. */
bool recorder_stance_parse(const char *s, uint8_t *out);

#ifdef __cplusplus
}
#endif

#endif /* RECORDER_H_ */
