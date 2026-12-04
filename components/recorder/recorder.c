/*
 * recorder.c
 *
 * Dataset owner and label state machine. See recorder.h.
 *
 * Storage: /data/dataset.bin, one binary record per labelled sample (format
 * in dataset_store.h). The record's metadata is a JSON object, keys in this
 * order:
 *   {"id":12,"trick":"kickflip","quality":"clean","rider":"Ann",
 *    "stance":"regular","obstacle":"flat","t_unix_ms":1732380000000,
 *    "trigger_index":200,"uptime_ms":123456,"peak_gyro_dps":812.3,
 *    "peak_acc_g":5.12,"trigger":"gyro","n":500}
 * followed by the raw samples (n x 6 int16 little-endian, 6000 B for n = 500).
 * Deleting a record that is not at the end appends a tombstone record.
 *
 * Model test mode (state TESTING): captures are classified by the on-device
 * model instead of waiting for a label. Results stay in a RAM ring
 * (CONFIG_RECORDER_TEST_RAM_RESULTS) until test_save appends the unsaved ones
 * to /data/test_log.csv (test_log.h); the last capture is kept for the chart.
 *
 * Firmware 0.1.0 stored base64 text in /data/dataset.jsonl (~8.3 KB per
 * sample instead of ~6.3 KB). That file is converted once at boot
 * (migrate_legacy()) and deleted afterwards.
 */

#include "recorder.h"

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "classifier.h"
#include "dataset_store.h"
#include "nvs_utils.h"
#include "sense_base64.h"
#include "mem_common.h"
#include "tasks_common.h"
#include "test_log.h"

static const char TAG[] = "recorder";

#define NVS_KEY_NEXT_ID			"rec_next_id"
#define NVS_KEY_TEST_GATE		"test_gate"
#define META_CAP				(REC_META_MAX + 1)
#define LOOP_TIMEOUT_MS			500
#define INDEX_INITIAL_CAP		64
#define COMPACT_MARGIN_BYTES	(16 * 1024)

// Legacy JSONL format (migration only)
#define LEGACY_LINE_CAP			(12 * 1024)
#define LEGACY_DATA_KEY			",\"data_b64\":\""
#define LEGACY_RECORD_PREFIX	"{\"id\":"
#define LEGACY_TOMBSTONE_PREFIX	"{\"deleted\":"

_Static_assert(sizeof(imu_sample_t) == IMU_AXES * sizeof(int16_t), "imu_sample_t must be packed int16[6]");
_Static_assert(REC_TEST_LABELS_MAX == CLASSIFIER_MAX_LABELS, "recorder.h and classifier.h label limits must match");
_Static_assert(REC_META_MAX == STORE_META_MAX && REC_DATA_MAX == STORE_DATA_MAX, "recorder.h limits must match the store");

typedef struct {
	uint32_t id;
	uint32_t offset;		// of the record in dataset.bin
	uint32_t length;		// whole record (header + meta + data)
	int64_t t_unix_ms;
	float peak_gyro_dps;
	float peak_acc_g;
	char rider[REC_RIDER_MAX];
	uint8_t stance;			// rec_stance_t
	label_name_t trick;
	label_name_t quality;
	label_name_t obstacle;
} rec_entry_t;

// Records written before obstacles existed have no "obstacle" key; all of
// them were recorded on flat ground. Records without "stance" count as
// regular.
#define LEGACY_OBSTACLE		"flat"
#define LEGACY_STANCE		REC_STANCE_REGULAR

// ---- Shared state, guarded by s_mutex -------------------------------------
static SemaphoreHandle_t s_mutex;
static recorder_status_t s_st;			// pending_* fields are derived in recorder_get_status()
static rec_entry_t *s_entries;			// PSRAM, sorted by id (file order)
static size_t s_count;
static size_t s_cap;
static capture_t *s_pending;
static int64_t s_pending_since_us;
static recorder_event_cb_t s_cb;
static void *s_cb_ctx;
static rec_test_result_t *s_test_hist;	// ring of CONFIG_RECORDER_TEST_RAM_RESULTS, s_test_hist_n valid
static size_t s_test_hist_cap;
static size_t s_test_hist_head;			// index of the next write
static size_t s_test_hist_n;
static capture_t *s_test_cap;			// capture of the latest test result (owned)
static uint32_t s_test_cap_id;

// ---- recorder_task (and recorder_init before the task starts) only --------
static QueueHandle_t s_capture_q;
static QueueHandle_t s_cmd_q;
static QueueSetHandle_t s_qset;
static char *s_meta;					// PSRAM scratch: one record's metadata (META_CAP)
static uint8_t *s_data;					// PSRAM scratch: one record's samples (REC_DATA_MAX)
static int64_t s_unix_offset_ms;		// browser unix ms - uptime ms, set at session start
static uint32_t s_events;				// events collected during one loop iteration
static int64_t s_test_unix_offset_ms;	// browser unix ms - uptime ms, set at test start (0 = unknown)
static uint32_t s_test_next_id = 1;
static char s_test_header[TEST_LOG_LINE_MAX];
static bool s_test_stack_logged;

static inline void lock(void)   { xSemaphoreTake(s_mutex, portMAX_DELAY); }
static inline void unlock(void) { xSemaphoreGive(s_mutex); }

static void copy_name(label_name_t dst, const char *src)
{
	strlcpy(dst, src != NULL ? src : "", LABEL_NAME_MAX);
}

static void notice(rec_notice_level_t level, const char *fmt, ...)
{
	char msg[REC_NOTICE_MAX];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);

	if (level == REC_NOTICE_ERROR) ESP_LOGE(TAG, "%s", msg);
	else if (level == REC_NOTICE_WARN) ESP_LOGW(TAG, "%s", msg);
	else ESP_LOGI(TAG, "%s", msg);

	lock();
	strlcpy(s_st.notice, msg, sizeof(s_st.notice));
	s_st.notice_level = level;
	s_st.notice_seq++;
	unlock();
	s_events |= REC_EVT_STATE;
}

static void emit_events(void)
{
	if (s_events == 0)
	{
		return;
	}
	lock();
	recorder_event_cb_t cb = s_cb;
	void *ctx = s_cb_ctx;
	unlock();
	if (cb != NULL)
	{
		cb(s_events, ctx);
	}
	s_events = 0;
}

static void set_state(rec_state_t state)
{
	lock();
	s_st.state = state;
	unlock();
	imu_set_capture_enabled(state == REC_STATE_ARMED || state == REC_STATE_TESTING);
	s_events |= REC_EVT_STATE;
}

static void refresh_fs_info(void)
{
	size_t total = 0, used = 0;
	if (s_st.storage_ok && store_info(&total, &used) == ESP_OK)
	{
		lock();
		s_st.fs_total_bytes = total;
		s_st.fs_used_bytes = used;
		unlock();
	}
}

/** Recomputes the totals derived from the index. Caller holds the mutex. */
static void update_totals_locked(void)
{
	s_st.total = (uint32_t)s_count;
	s_st.last_id = (s_count > 0) ? s_entries[s_count - 1].id : 0;
}

static bool ensure_capacity_locked(void)
{
	if (s_count < s_cap)
	{
		return true;
	}
	if (s_cap >= CONFIG_RECORDER_MAX_SAMPLES)
	{
		return false;
	}
	size_t cap = s_cap * 2;
	if (cap > CONFIG_RECORDER_MAX_SAMPLES)
	{
		cap = CONFIG_RECORDER_MAX_SAMPLES;
	}
	rec_entry_t *p = heap_caps_realloc(s_entries, cap * sizeof(rec_entry_t), APP_BIG_BUF_CAPS);
	if (p == NULL)
	{
		return false;
	}
	s_entries = p;
	s_cap = cap;
	return true;
}

static int find_entry_locked(uint32_t id)
{
	// Sorted by id: binary search.
	int lo = 0, hi = (int)s_count - 1;
	while (lo <= hi)
	{
		const int mid = (lo + hi) / 2;
		if (s_entries[mid].id == id) return mid;
		if (s_entries[mid].id < id) lo = mid + 1; else hi = mid - 1;
	}
	return -1;
}

static void remove_entry_locked(int idx)
{
	memmove(&s_entries[idx], &s_entries[idx + 1], (s_count - (size_t)idx - 1) * sizeof(rec_entry_t));
	s_count--;
}

static const char *json_str(const cJSON *obj, const char *key)
{
	const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
	return cJSON_IsString(it) ? it->valuestring : NULL;
}

static double json_num(const cJSON *obj, const char *key, double dflt)
{
	const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
	return cJSON_IsNumber(it) ? it->valuedouble : dflt;
}

// ---------------------------------------------------------------------------
// Record metadata
// ---------------------------------------------------------------------------

/** Parses a record's metadata JSON into @p e (offset/length not set). */
static bool parse_meta(const char *meta, rec_entry_t *e)
{
	cJSON *obj = cJSON_Parse(meta);
	if (obj == NULL)
	{
		return false;
	}
	bool ok = false;
	const double id = json_num(obj, "id", -1);
	const char *trick = json_str(obj, "trick");
	const char *quality = json_str(obj, "quality");
	if (id >= 1 && id <= UINT32_MAX && labels_name_valid(trick) && labels_name_valid(quality))
	{
		memset(e, 0, sizeof(*e));
		e->id = (uint32_t)id;
		e->t_unix_ms = (int64_t)json_num(obj, "t_unix_ms", 0);
		e->peak_gyro_dps = (float)json_num(obj, "peak_gyro_dps", 0);
		e->peak_acc_g = (float)json_num(obj, "peak_acc_g", 0);
		copy_name(e->trick, trick);
		copy_name(e->quality, quality);
		const char *obstacle = json_str(obj, "obstacle");
		copy_name(e->obstacle, labels_name_valid(obstacle) ? obstacle : LEGACY_OBSTACLE);
		const char *rider = json_str(obj, "rider");
		strlcpy(e->rider, rider != NULL ? rider : "", sizeof(e->rider));
		if (!recorder_stance_parse(json_str(obj, "stance"), &e->stance))
		{
			e->stance = LEGACY_STANCE;
		}
		ok = true;
	}
	cJSON_Delete(obj);
	return ok;
}

static const char *trigger_str(uint8_t src)
{
	if ((src & IMU_TRIGGER_GYRO) && (src & IMU_TRIGGER_ACC)) return "gyro+acc";
	if (src & IMU_TRIGGER_GYRO) return "gyro";
	if (src & IMU_TRIGGER_ACC) return "acc";
	return "none";
}

/** Builds the metadata JSON for @p e + @p cap into s_meta. @return length, 0 on error. */
/**
 * @param trig_index trigger sample index within the (possibly trimmed)
 *                    range being saved, clamped to [0, len)
 * @param len         number of samples being saved (<= cap->len)
 */
static size_t build_meta(const rec_entry_t *e, const capture_t *cap, uint16_t trig_index, uint16_t len)
{
	cJSON *obj = cJSON_CreateObject();
	if (obj == NULL)
	{
		return 0;
	}
	cJSON_AddNumberToObject(obj, "id", e->id);
	cJSON_AddStringToObject(obj, "trick", e->trick);
	cJSON_AddStringToObject(obj, "quality", e->quality);
	cJSON_AddStringToObject(obj, "rider", e->rider);
	cJSON_AddStringToObject(obj, "stance", recorder_stance_str(e->stance));
	cJSON_AddStringToObject(obj, "obstacle", e->obstacle);
	cJSON_AddNumberToObject(obj, "t_unix_ms", (double)e->t_unix_ms);
	cJSON_AddNumberToObject(obj, "trigger_index", trig_index);
	cJSON_AddNumberToObject(obj, "uptime_ms", (double)(cap->trigger_uptime_us / 1000));
	cJSON_AddNumberToObject(obj, "peak_gyro_dps", round(e->peak_gyro_dps * 10.0) / 10.0);
	cJSON_AddNumberToObject(obj, "peak_acc_g", round(e->peak_acc_g * 100.0) / 100.0);
	cJSON_AddStringToObject(obj, "trigger", trigger_str(cap->trigger_source));
	cJSON_AddNumberToObject(obj, "n", len);

	const bool ok = cJSON_PrintPreallocated(obj, s_meta, META_CAP, false);
	cJSON_Delete(obj);
	return ok ? strlen(s_meta) : 0;
}

// ---------------------------------------------------------------------------
// Index load / compaction
// ---------------------------------------------------------------------------

typedef struct {
	uint32_t records;
	uint32_t dead;			// tombstones + the records they kill + unreadable records
	uint32_t max_id;
	bool index_full;
} load_ctx_t;

/** store_scan() callback. Runs with s_mutex held (see load_index()). */
static bool load_rec_cb(const store_rec_hdr_t *h, const char *meta, const uint8_t *data,
						uint32_t offset, uint32_t rec_len, void *arg)
{
	(void)data;
	load_ctx_t *ctx = arg;

	if (h->type == STORE_REC_TOMBSTONE)
	{
		const int idx = find_entry_locked(h->id);
		if (idx >= 0)
		{
			remove_entry_locked(idx);
		}
		ctx->dead += 2;	// the tombstone and the record it kills
		return true;
	}

	rec_entry_t e;
	if (!parse_meta(meta, &e) || e.id != h->id)
	{
		ESP_LOGW(TAG, "Unreadable metadata in record at offset %u - ignored", (unsigned)offset);
		ctx->dead++;
		return true;
	}
	e.offset = offset;
	e.length = rec_len;

	if (s_count > 0 && e.id <= s_entries[s_count - 1].id)
	{
		const int dup = find_entry_locked(e.id);
		ESP_LOGW(TAG, "Out-of-order or duplicate id %u at offset %u - %s", (unsigned)e.id, (unsigned)offset,
				dup >= 0 ? "keeping the newer record" : "ignored");
		ctx->dead++;
		if (dup < 0)
		{
			return true;
		}
		remove_entry_locked(dup);
	}
	if (!ensure_capacity_locked())
	{
		ctx->index_full = true;
		return false;
	}
	s_entries[s_count++] = e;
	ctx->records++;
	if (e.id > ctx->max_id)
	{
		ctx->max_id = e.id;
	}
	return true;
}

/** Rebuilds the index from dataset.bin, cutting off a torn tail. */
static esp_err_t load_index(load_ctx_t *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	store_scan_result_t res;

	lock();
	s_count = 0;
	esp_err_t err = store_scan(s_meta, META_CAP, s_data, REC_DATA_MAX, load_rec_cb, ctx, &res);
	update_totals_locked();
	// Damaged records and skipped garbage also count as dead space, so that
	// the boot-time compaction removes them.
	ctx->dead += res.bad_records + (res.skipped_bytes > 0 ? 1 : 0);
	ctx->records = (uint32_t)s_count;	// live samples (tombstones applied)
	s_st.tombstones = ctx->dead;
	s_st.dataset_rev++;
	unlock();

	if (err != ESP_OK)
	{
		return err;
	}
	const size_t size = store_file_size();
	if (!ctx->index_full && size > res.valid_end)
	{
		ESP_LOGW(TAG, "Cutting torn tail: %u -> %u bytes", (unsigned)size, (unsigned)res.valid_end);
		store_truncate(res.valid_end);
	}
	lock();
	s_st.file_bytes = ctx->index_full ? size : res.valid_end;
	unlock();

	if (ctx->index_full)
	{
		ESP_LOGE(TAG, "Index full (CONFIG_RECORDER_MAX_SAMPLES=%d): later records not loaded", CONFIG_RECORDER_MAX_SAMPLES);
	}
	ESP_LOGI(TAG, "Index: %u samples, %u dead records, file %u bytes",
			(unsigned)ctx->records, (unsigned)ctx->dead, (unsigned)s_st.file_bytes);
	return ESP_OK;
}

/** store_rewrite() filter: keep sample records that are in the index. */
static bool keep_rec_cb(const store_rec_hdr_t *h, const char *meta, void *arg)
{
	(void)meta;
	(void)arg;
	if (h->type != STORE_REC_SAMPLE)
	{
		return false;
	}
	const uint32_t len = (uint32_t)(sizeof(*h) + h->meta_len + h->data_len);
	lock();
	const int idx = find_entry_locked(h->id);
	const bool keep = idx >= 0 && s_entries[idx].length == len;
	unlock();
	return keep;
}

static esp_err_t compact(void)
{
	lock();
	const uint32_t dead = s_st.tombstones;
	size_t live_bytes = 0;
	for (size_t i = 0; i < s_count; i++)
	{
		live_bytes += s_entries[i].length;
	}
	unlock();

	if (dead == 0)
	{
		return ESP_OK;
	}
	refresh_fs_info();
	lock();
	const size_t free_bytes = s_st.fs_total_bytes - s_st.fs_used_bytes;
	unlock();
	if (free_bytes < live_bytes + COMPACT_MARGIN_BYTES)
	{
		notice(REC_NOTICE_WARN, "Not enough free space to compact (%u KB needed) - export, then clear",
				(unsigned)((live_bytes + COMPACT_MARGIN_BYTES) / 1024));
		return ESP_ERR_NO_MEM;
	}

	ESP_LOGI(TAG, "Compacting dataset (%u dead records, %u live bytes)...", (unsigned)dead, (unsigned)live_bytes);
	esp_err_t err = store_rewrite(s_meta, META_CAP, s_data, REC_DATA_MAX, keep_rec_cb, NULL);
	if (err != ESP_OK)
	{
		notice(REC_NOTICE_ERROR, "Compaction failed: %s", esp_err_to_name(err));
		return err;
	}
	load_ctx_t ctx;
	err = load_index(&ctx);
	refresh_fs_info();
	s_events |= REC_EVT_DATASET | REC_EVT_STATE;
	return err;
}

// ---------------------------------------------------------------------------
// One-time migration of the firmware 0.1.0 dataset.jsonl
// ---------------------------------------------------------------------------

typedef struct {
	uint32_t converted;
	uint32_t tombstones;
	uint32_t unreadable;
	size_t size;			// bytes written to dataset.bin so far
	bool failed;
} migrate_ctx_t;

static bool migrate_line_cb(const char *line, size_t len, void *arg)
{
	migrate_ctx_t *mc = arg;
	esp_err_t err;
	size_t rec_len = 0;

	if (strncmp(line, LEGACY_TOMBSTONE_PREFIX, strlen(LEGACY_TOMBSTONE_PREFIX)) == 0)
	{
		const uint32_t id = (uint32_t)strtoul(line + strlen(LEGACY_TOMBSTONE_PREFIX), NULL, 10);
		err = store_append_record(STORE_REC_TOMBSTONE, id, NULL, 0, NULL, 0, mc->size, &rec_len);
		mc->tombstones++;
	}
	else
	{
		// {"id":..., ... ,"data_b64":"<base64>"}\n -> metadata object + raw bytes
		const char *key = strstr(line, LEGACY_DATA_KEY);
		const size_t meta_len = (key != NULL) ? (size_t)(key - line) + 1 : 0;	// + closing brace
		if (strncmp(line, LEGACY_RECORD_PREFIX, strlen(LEGACY_RECORD_PREFIX)) != 0 || key == NULL ||
			len < 4 || strcmp(line + len - 3, "\"}\n") != 0 || meta_len + 1 > META_CAP)
		{
			mc->unreadable++;
			return true;
		}
		memcpy(s_meta, line, meta_len - 1);
		s_meta[meta_len - 1] = '}';
		s_meta[meta_len] = '\0';

		const char *b64 = key + strlen(LEGACY_DATA_KEY);
		const int bytes = sense_base64_decode(b64, (size_t)(line + len - 3 - b64), s_data, REC_DATA_MAX);
		rec_entry_t e;
		if (bytes <= 0 || (bytes % (int)sizeof(imu_sample_t)) != 0 || !parse_meta(s_meta, &e))
		{
			mc->unreadable++;
			return true;
		}
		err = store_append_record(STORE_REC_SAMPLE, e.id, s_meta, meta_len, s_data, (size_t)bytes, mc->size, &rec_len);
		mc->converted++;
	}
	if (err != ESP_OK)
	{
		mc->failed = true;
		return false;
	}
	mc->size += rec_len;
	return true;
}

/**
 * Converts /data/dataset.jsonl into /data/dataset.bin. Starts from scratch on
 * every attempt (a previous attempt may have been interrupted), and deletes
 * the old file only once the new one is complete.
 */
static esp_err_t migrate_legacy(void)
{
	const size_t legacy_size = store_path_size(STORE_LEGACY_PATH);
	if (legacy_size == 0)
	{
		return store_remove(STORE_LEGACY_PATH);	// absent (or empty): nothing to do
	}
	ESP_LOGW(TAG, "Converting %s (%u bytes) to the binary format...", STORE_LEGACY_PATH, (unsigned)legacy_size);

	esp_err_t err = store_clear();	// leftovers of an interrupted attempt
	size_t total = 0, used = 0;
	if (err == ESP_OK)
	{
		err = store_info(&total, &used);
	}
	// The binary file is ~3/4 of the JSONL size.
	if (err == ESP_OK && total - used < (legacy_size * 3) / 4 + COMPACT_MARGIN_BYTES)
	{
		ESP_LOGE(TAG, "Not enough free space to convert the dataset (%u KB free)", (unsigned)((total - used) / 1024));
		return ESP_ERR_NO_MEM;
	}
	char *line = heap_caps_malloc(LEGACY_LINE_CAP, APP_BIG_BUF_CAPS);
	if (err != ESP_OK || line == NULL)
	{
		heap_caps_free(line);
		return (err != ESP_OK) ? err : ESP_ERR_NO_MEM;
	}

	migrate_ctx_t mc = { 0 };
	err = store_legacy_scan(line, LEGACY_LINE_CAP, migrate_line_cb, &mc);
	heap_caps_free(line);
	if (err == ESP_OK && mc.failed)
	{
		err = ESP_ERR_NO_MEM;
	}
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "Conversion failed (%s) - keeping %s, will retry at next boot", esp_err_to_name(err), STORE_LEGACY_PATH);
		store_clear();
		return err;
	}
	ESP_LOGW(TAG, "Converted %u samples + %u tombstones (%u unreadable lines dropped): %u -> %u bytes",
			(unsigned)mc.converted, (unsigned)mc.tombstones, (unsigned)mc.unreadable,
			(unsigned)legacy_size, (unsigned)mc.size);
	return store_remove(STORE_LEGACY_PATH);
}

// ---------------------------------------------------------------------------
// Command handlers (recorder_task)
// ---------------------------------------------------------------------------

static void discard_pending(const char *why)
{
	lock();
	capture_t *cap = s_pending;
	s_pending = NULL;
	const bool session = s_st.session_active;
	unlock();
	if (cap != NULL)
	{
		notice(REC_NOTICE_INFO, "Capture #%u discarded (%s)", (unsigned)cap->seq, why);
		imu_capture_free(cap);
	}
	set_state(session ? REC_STATE_ARMED : REC_STATE_IDLE);
}

static void on_test_capture(capture_t *cap);

static void on_capture(capture_t *cap)
{
	lock();
	const rec_state_t state = s_st.state;
	unlock();

	if (state == REC_STATE_TESTING)
	{
		on_test_capture(cap);
		return;
	}
	if (state != REC_STATE_ARMED)
	{
		ESP_LOGI(TAG, "Capture #%u ignored in state %s", (unsigned)cap->seq, recorder_state_str(state));
		imu_capture_free(cap);
		return;
	}
	lock();
	s_pending = cap;
	s_pending_since_us = esp_timer_get_time();
	unlock();
	set_state(REC_STATE_PENDING_LABEL);
	s_events |= REC_EVT_CAPTURE;
	ESP_LOGI(TAG, "Capture #%u pending a label (peak %.0f dps / %.2f g)",
			(unsigned)cap->seq, cap->peak_gyro_dps, cap->peak_acc_g);
}

static void cmd_session_start(const recorder_cmd_t *cmd)
{
	lock();
	const bool testing = (s_st.state == REC_STATE_TESTING);
	unlock();
	if (testing)
	{
		notice(REC_NOTICE_ERROR, "Stop the model test first");
		return;
	}
	if (!labels_contains(LABEL_CAT_TRICK, cmd->session.trick))
	{
		notice(REC_NOTICE_ERROR, "Session not started: unknown trick '%s'", cmd->session.trick);
		return;
	}
	if (!labels_contains(LABEL_CAT_OBSTACLE, cmd->session.obstacle))
	{
		notice(REC_NOTICE_ERROR, "Session not started: unknown obstacle '%s'", cmd->session.obstacle);
		return;
	}
	const int64_t uptime_ms = esp_timer_get_time() / 1000;
	s_unix_offset_ms = (cmd->session.browser_unix_ms > 0) ? cmd->session.browser_unix_ms - uptime_ms : 0;

	lock();
	const bool was_active = s_st.session_active;
	const rec_state_t state = s_st.state;
	s_st.session_active = true;
	strlcpy(s_st.rider, cmd->session.rider, sizeof(s_st.rider));
	s_st.stance = cmd->session.stance;
	copy_name(s_st.trick, cmd->session.trick);
	copy_name(s_st.obstacle, cmd->session.obstacle);
	unlock();

	if (state == REC_STATE_IDLE)
	{
		set_state(REC_STATE_ARMED);
	}
	notice(REC_NOTICE_INFO, "%s: %s (%s), %s on %s", was_active ? "Session updated" : "Session started",
			cmd->session.rider[0] ? cmd->session.rider : "(no name)", recorder_stance_str(cmd->session.stance),
			cmd->session.trick, cmd->session.obstacle);
}

static void cmd_session_stop(void)
{
	lock();
	const bool active = s_st.session_active;
	s_st.session_active = false;
	unlock();
	if (!active)
	{
		return;
	}
	discard_pending("session stopped");
	set_state(REC_STATE_IDLE);
	notice(REC_NOTICE_INFO, "Session stopped");
}

static void cmd_select_trick(const char *trick)
{
	if (!labels_contains(LABEL_CAT_TRICK, trick))
	{
		notice(REC_NOTICE_ERROR, "Unknown trick '%s'", trick);
		return;
	}
	lock();
	copy_name(s_st.trick, trick);
	unlock();
	s_events |= REC_EVT_STATE;
	ESP_LOGI(TAG, "Trick selected: %s", trick);
}

/**
 * @param trim_start, trim_end  range to keep from the pending capture's
 *        data[], [trim_start, trim_end). trim_end == 0 means "no trim".
 */
static void cmd_label(const char *quality, uint16_t trim_start, uint16_t trim_end)
{
	if (!labels_contains(LABEL_CAT_QUALITY, quality))
	{
		notice(REC_NOTICE_ERROR, "Unknown quality '%s'", quality);
		return;
	}

	lock();
	capture_t *cap = s_pending;
	rec_entry_t e = { 0 };
	e.id = s_st.next_id;
	strlcpy(e.rider, s_st.rider, sizeof(e.rider));
	e.stance = s_st.stance;
	copy_name(e.trick, s_st.trick);
	copy_name(e.obstacle, s_st.obstacle);
	const size_t file_bytes = s_st.file_bytes;
	const bool storage_ok = s_st.storage_ok;
	const bool room = ensure_capacity_locked();
	unlock();

	if (cap == NULL)
	{
		notice(REC_NOTICE_WARN, "Nothing to label");
		return;
	}
	if (!storage_ok)
	{
		notice(REC_NOTICE_ERROR, "Storage not mounted - cannot save (Skip to continue)");
		return;
	}
	if (!room)
	{
		notice(REC_NOTICE_ERROR, "Dataset index full (%d) - export and clear", CONFIG_RECORDER_MAX_SAMPLES);
		return;
	}

	copy_name(e.quality, quality);
	e.t_unix_ms = cap->trigger_uptime_us / 1000 + s_unix_offset_ms;
	e.peak_gyro_dps = cap->peak_gyro_dps;
	e.peak_acc_g = cap->peak_acc_g;

	// Valid range: trim_end == 0 (no trim requested, or stale/out-of-range
	// values from a browser page that disagrees with this capture's length)
	// keeps the whole capture.
	uint16_t start = trim_start;
	uint16_t end = trim_end;
	if (end == 0 || end > cap->len || start >= end)
	{
		start = 0;
		end = cap->len;
	}
	const uint16_t eff_len = end - start;
	const uint16_t eff_trigger = (cap->trigger_index > start) ? (cap->trigger_index - start < eff_len ?
			cap->trigger_index - start : eff_len - 1) : 0;

	const size_t meta_len = build_meta(&e, cap, eff_trigger, eff_len);
	if (meta_len == 0)
	{
		notice(REC_NOTICE_ERROR, "Could not encode sample #%u", (unsigned)e.id);
		return;
	}
	// imu_sample_t is int16[6] and the ESP32 is little-endian, so the capture
	// buffer already has the documented on-disk layout.
	size_t len = 0;
	if (store_append_record(STORE_REC_SAMPLE, e.id, s_meta, meta_len, &cap->data[start],
							(size_t)eff_len * sizeof(imu_sample_t), file_bytes, &len) != ESP_OK)
	{
		notice(REC_NOTICE_ERROR, "Storage full? Sample not saved - export + clear, or Skip");
		return;
	}
	e.offset = (uint32_t)file_bytes;
	e.length = (uint32_t)len;

	lock();
	s_entries[s_count++] = e;
	s_st.file_bytes = file_bytes + len;
	s_st.next_id = e.id + 1;
	s_st.dataset_rev++;
	update_totals_locked();
	s_pending = NULL;
	const uint32_t next_id = s_st.next_id;
	unlock();

	imu_capture_free(cap);
	set_state(REC_STATE_ARMED);
	s_events |= REC_EVT_DATASET;

	esp_err_t err = nvs_save_data(NVS_KEY_NEXT_ID, &next_id, sizeof(next_id));
	if (err != ESP_OK)
	{
		// Not fatal: on boot next_id is max(NVS, highest id in the file) + 1.
		ESP_LOGW(TAG, "Saving next id to NVS failed: %s", esp_err_to_name(err));
	}
	refresh_fs_info();
	notice(REC_NOTICE_INFO, "Saved #%u %s / %s", (unsigned)e.id, e.trick, e.quality);
}

static void cmd_skip(void)
{
	lock();
	const bool pending = s_pending != NULL;
	unlock();
	if (!pending)
	{
		notice(REC_NOTICE_WARN, "Nothing to skip");
		return;
	}
	discard_pending("skipped");
}

/** Removes the record at index @p idx from the file (truncate or tombstone) and the index. */
static void delete_record(int idx, const char *verb)
{
	lock();
	const rec_entry_t e = s_entries[idx];
	const size_t file_bytes = s_st.file_bytes;
	unlock();

	esp_err_t err;
	size_t new_size = file_bytes;
	bool tombstone = false;
	if ((size_t)e.offset + e.length == file_bytes)
	{
		err = store_truncate(e.offset);
		new_size = e.offset;
	}
	else
	{
		size_t rec_len = 0;
		err = store_append_record(STORE_REC_TOMBSTONE, e.id, NULL, 0, NULL, 0, file_bytes, &rec_len);
		new_size = file_bytes + rec_len;
		tombstone = true;
	}
	if (err != ESP_OK)
	{
		notice(REC_NOTICE_ERROR, "Could not delete #%u: %s", (unsigned)e.id, esp_err_to_name(err));
		return;
	}

	lock();
	const int cur = find_entry_locked(e.id);
	if (cur >= 0)
	{
		remove_entry_locked(cur);
	}
	s_st.file_bytes = new_size;
	if (tombstone)
	{
		s_st.tombstones += 2;
	}
	s_st.dataset_rev++;
	update_totals_locked();
	unlock();

	s_events |= REC_EVT_DATASET;
	refresh_fs_info();
	notice(REC_NOTICE_INFO, "%s #%u %s / %s", verb, (unsigned)e.id, e.trick, e.quality);
}

static void cmd_undo_last(void)
{
	lock();
	const int idx = (int)s_count - 1;
	unlock();
	if (idx < 0)
	{
		notice(REC_NOTICE_WARN, "Nothing to undo");
		return;
	}
	delete_record(idx, "Undid");
}

static void cmd_delete(uint32_t id)
{
	lock();
	const int idx = find_entry_locked(id);
	unlock();
	if (idx < 0)
	{
		notice(REC_NOTICE_WARN, "Sample #%u not found", (unsigned)id);
		return;
	}
	delete_record(idx, "Deleted");
}

static void cmd_set_thresholds(const imu_thresholds_t *thr)
{
	esp_err_t err = imu_set_thresholds(thr);
	if (err == ESP_ERR_INVALID_ARG)
	{
		notice(REC_NOTICE_ERROR, "Out of range (gyro %.0f-%.0f dps, acc %.1f-%.1f g, hold 0-%d ms)",
				IMU_GYRO_THR_MIN_DPS, IMU_GYRO_THR_MAX_DPS, IMU_ACC_THR_MIN_G, IMU_ACC_THR_MAX_G, IMU_HOLD_MAX_MS);
	}
	else if (err != ESP_OK)
	{
		notice(REC_NOTICE_WARN, "Thresholds applied, NVS save failed");
	}
	else
	{
		notice(REC_NOTICE_INFO, "Saved: gyro %.0f dps, acc %.1f g, hold %u ms", thr->gyro_dps, thr->acc_g, thr->hold_ms);
	}
}

static void cmd_calibrate(void)
{
	lock();
	s_st.calibrating = true;
	const rec_state_t state = s_st.state;
	unlock();
	imu_set_capture_enabled(false);
	s_events |= REC_EVT_STATE;
	emit_events();	// let the browser show "calibrating" right away

	imu_calibration_t cal;
	const imu_calib_status_t status = imu_calibrate(&cal);

	lock();
	s_st.calibrating = false;
	unlock();
	imu_set_capture_enabled(state == REC_STATE_ARMED || state == REC_STATE_TESTING);

	if (status == IMU_CALIB_OK)
	{
		notice(REC_NOTICE_INFO, "Calibrated: mount %s, gyro offsets %d/%d/%d LSB", imu_up_axis_str(cal.up_axis),
				cal.gyro_offset[0], cal.gyro_offset[1], cal.gyro_offset[2]);
	}
	else
	{
		notice(REC_NOTICE_ERROR, "Calibration failed: %s", imu_calib_status_str(status));
	}
}

static void cmd_clear_all(void)
{
	esp_err_t err = store_clear();
	if (err != ESP_OK)
	{
		notice(REC_NOTICE_ERROR, "Clear failed: %s", esp_err_to_name(err));
		return;
	}
	lock();
	const uint32_t removed = (uint32_t)s_count;
	s_count = 0;
	s_st.file_bytes = 0;
	s_st.tombstones = 0;
	s_st.next_id = 1;			// the sample counter starts over with an empty dataset
	s_st.dataset_rev++;
	update_totals_locked();
	unlock();
	const uint32_t next_id = 1;
	err = nvs_save_data(NVS_KEY_NEXT_ID, &next_id, sizeof(next_id));
	if (err != ESP_OK)
	{
		// Not fatal for this boot; after a reboot the counter would continue from NVS.
		ESP_LOGW(TAG, "Resetting the id counter in NVS failed: %s", esp_err_to_name(err));
	}
	s_events |= REC_EVT_DATASET;
	refresh_fs_info();
	notice(REC_NOTICE_WARN, "Dataset cleared (%u samples removed), ids restart at 1", (unsigned)removed);
}

/** After a trick was removed (or the list reset), move the session off it. */
static void fix_session_label(label_cat_t cat, const char *removed)
{
	char *field = (cat == LABEL_CAT_TRICK) ? s_st.trick : (cat == LABEL_CAT_OBSTACLE) ? s_st.obstacle : NULL;
	if (field == NULL)
	{
		return;
	}
	label_name_t first;
	labels_first(cat, first);
	lock();
	if (removed == NULL ? !labels_contains(cat, field) : strcmp(field, removed) == 0)
	{
		copy_name(field, first);
	}
	unlock();
}

static void cmd_label_catalog(const recorder_cmd_t *cmd)
{
	const label_cat_t cat = cmd->label.cat;
	const char *name = cmd->label.name;
	const char *cat_s = labels_cat_str(cat);
	esp_err_t err;

	switch (cmd->type)
	{
		case REC_CMD_LABEL_ADD:
			err = labels_add(cat, name);
			if (err == ESP_OK) notice(REC_NOTICE_INFO, "Added %s '%s'", cat_s, name);
			else if (err == ESP_ERR_INVALID_ARG) notice(REC_NOTICE_ERROR, "Invalid name '%s' (a-z, 0-9, _; max %d)", name, LABEL_NAME_MAX - 1);
			else if (err == ESP_ERR_INVALID_STATE) notice(REC_NOTICE_WARN, "%s '%s' already exists", cat_s, name);
			else if (err == ESP_ERR_NO_MEM) notice(REC_NOTICE_ERROR, "Too many %s labels (max %d)", cat_s, LABELS_MAX_PER_CAT);
			else notice(REC_NOTICE_ERROR, "Saving %s labels failed: %s", cat_s, esp_err_to_name(err));
			break;

		case REC_CMD_LABEL_REMOVE:
			err = labels_remove(cat, name);
			if (err == ESP_OK)
			{
				fix_session_label(cat, name);
				notice(REC_NOTICE_INFO, "Removed %s '%s' (existing samples keep it)", cat_s, name);
			}
			else if (err == ESP_ERR_INVALID_STATE) notice(REC_NOTICE_WARN, "Keep at least one %s", cat_s);
			else if (err == ESP_ERR_NOT_FOUND) notice(REC_NOTICE_WARN, "%s '%s' not found", cat_s, name);
			else notice(REC_NOTICE_ERROR, "Saving %s labels failed: %s", cat_s, esp_err_to_name(err));
			break;

		case REC_CMD_LABEL_REORDER:
			err = labels_set_order(cat, cmd->label.order, cmd->label.count);
			heap_caps_free(cmd->label.order);	// owned by us since recorder_post()
			if (err == ESP_ERR_INVALID_STATE) notice(REC_NOTICE_WARN, "%s list changed meanwhile - order not saved", cat_s);
			else if (err != ESP_OK) notice(REC_NOTICE_ERROR, "Saving %s order failed: %s", cat_s, esp_err_to_name(err));
			break;

		case REC_CMD_LABEL_RESET:
			err = labels_reset(cat);
			fix_session_label(cat, NULL);
			notice(err == ESP_OK ? REC_NOTICE_INFO : REC_NOTICE_ERROR, "%s labels reset to defaults%s", cat_s,
					err == ESP_OK ? "" : " (NVS save failed)");
			break;

		default:
			return;
	}
	s_events |= REC_EVT_LABELS | REC_EVT_STATE;
}

// ---------------------------------------------------------------------------
// Model test (recorder_task)
// ---------------------------------------------------------------------------

/** Builds the CSV header; the label columns come from the model. */
static void build_test_header(void)
{
	size_t o = (size_t)snprintf(s_test_header, sizeof(s_test_header),
			"result,t_unix_ms,time_utc,uptime_ms,capture,model,rider,stance,expected,detected,score,confident,correct");
	for (size_t i = 0; i < classifier_label_count() && o < sizeof(s_test_header); i++)
	{
		o += (size_t)snprintf(s_test_header + o, sizeof(s_test_header) - o, ",p_%s", classifier_label(i));
	}
	if (o < sizeof(s_test_header))
	{
		snprintf(s_test_header + o, sizeof(s_test_header) - o, ",peak_gyro_dps,peak_acc_g,trigger,dsp_ms,nn_ms");
	}
}

static bool test_label_valid(const char *name)
{
	if (name[0] == '\0')
	{
		return true;	// not specified
	}
	for (size_t i = 0; i < classifier_label_count(); i++)
	{
		if (strcmp(name, classifier_label(i)) == 0)
		{
			return true;
		}
	}
	return false;
}

static void refresh_test_log_info(void)
{
	size_t rows = 0, bytes = 0;
	if (s_st.storage_ok)
	{
		test_log_stats(&rows, &bytes);
	}
	lock();
	s_st.test_log_rows = (uint32_t)rows;
	s_st.test_log_bytes = bytes;
	unlock();
}

/** Appends @p s as a CSV field: quoted, with quotes doubled. */
static size_t csv_str(char *dst, size_t cap, size_t o, const char *s)
{
	if (o + 1 < cap) dst[o++] = '"';
	for (; *s != '\0' && o + 2 < cap; s++)
	{
		if (*s == '"') dst[o++] = '"';
		dst[o++] = *s;
	}
	if (o + 1 < cap) dst[o++] = '"';
	dst[o < cap ? o : cap - 1] = '\0';
	return o;
}

#define ROW_PRINTF(...) \
	do { if (o < sizeof(row)) o += (size_t)snprintf(row + o, sizeof(row) - o, __VA_ARGS__); } while (0)

/** Writes @p r as one CSV row to @p f. */
static bool log_test_result(FILE *f, const rec_test_result_t *r)
{
	char row[TEST_LOG_LINE_MAX];
	size_t o = 0;
	char utc[48] = "";
	if (r->t_unix_ms > 0)
	{
		const time_t secs = (time_t)(r->t_unix_ms / 1000);
		struct tm tm;
		gmtime_r(&secs, &tm);
		snprintf(utc, sizeof(utc), "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ", tm.tm_year + 1900, tm.tm_mon + 1,
				tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec, (int)(r->t_unix_ms % 1000));
	}
	const char *detected = (r->top >= 0) ? classifier_label((size_t)r->top) : "";
	ROW_PRINTF("%" PRIu32 ",%lld,%s,%" PRIu32 ",%" PRIu32 ",%s v%d,", r->id, (long long)r->t_unix_ms, utc,
			r->uptime_ms, r->capture_seq, classifier_model_name(), classifier_model_version());
	if (o < sizeof(row)) o = csv_str(row, sizeof(row), o, r->rider);
	ROW_PRINTF(",%s,%s,%s,%.3f,%d,%s", recorder_stance_str(r->stance), r->expected, detected, r->top_score,
			r->confident ? 1 : 0, r->expected[0] == '\0' ? "" : (strcmp(r->expected, detected) == 0 ? "1" : "0"));
	for (size_t i = 0; i < r->n_labels; i++)
	{
		ROW_PRINTF(",%.3f", r->scores[i]);
	}
	ROW_PRINTF(",%.1f,%.2f,%s,%u,%u", r->peak_gyro_dps, r->peak_acc_g, trigger_str(r->trigger_source),
			(unsigned)r->dsp_ms, (unsigned)r->nn_ms);
	if (o >= sizeof(row))
	{
		ESP_LOGW(TAG, "Test log row truncated");
	}
	return fprintf(f, "%s\n", row) > 0;
}

static bool gate_valid(const rec_test_gate_t *g)
{
	return g->min_acc_g >= 0.0f && g->min_acc_g <= REC_TEST_GATE_ACC_MAX_G &&
		   g->min_gyro_dps >= 0.0f && g->min_gyro_dps <= REC_TEST_GATE_GYRO_MAX_DPS;
}

static void load_test_gate(void)
{
	rec_test_gate_t g;
	if (nvs_load_data(NVS_KEY_TEST_GATE, &g, sizeof(g)) != ESP_OK || !gate_valid(&g))
	{
		g.min_acc_g = CONFIG_RECORDER_TEST_MIN_ACC_CG / 100.0f;
		g.min_gyro_dps = (float)CONFIG_RECORDER_TEST_MIN_GYRO_DPS;
	}
	s_st.test_gate = g;
	ESP_LOGI(TAG, "Test gate: peak >= %.1f g and >= %.0f dps", g.min_acc_g, g.min_gyro_dps);
}

static void cmd_test_set_gate(const rec_test_gate_t *g)
{
	if (!gate_valid(g))
	{
		notice(REC_NOTICE_ERROR, "Out of range (acc 0-%.0f g, gyro 0-%.0f dps)", REC_TEST_GATE_ACC_MAX_G,
				REC_TEST_GATE_GYRO_MAX_DPS);
		return;
	}
	lock();
	s_st.test_gate = *g;
	unlock();
	const esp_err_t err = nvs_save_data(NVS_KEY_TEST_GATE, g, sizeof(*g));
	notice(err == ESP_OK ? REC_NOTICE_INFO : REC_NOTICE_WARN, "Test threshold: %.1f g and %.0f dps%s",
			g->min_acc_g, g->min_gyro_dps, err == ESP_OK ? "" : " (NVS save failed)");
}

static void on_test_capture(capture_t *cap)
{
	lock();
	const rec_test_gate_t gate = s_st.test_gate;
	const bool weak = cap->peak_acc_g < gate.min_acc_g || cap->peak_gyro_dps < gate.min_gyro_dps;
	if (weak)
	{
		s_st.test_rejected++;
		s_st.test_reject_seq = cap->seq;
		s_st.test_reject_acc_g = cap->peak_acc_g;
		s_st.test_reject_gyro_dps = cap->peak_gyro_dps;
	}
	unlock();
	if (weak)
	{
		ESP_LOGI(TAG, "Test: capture #%u ignored, peak %.1f g / %.0f dps below %.1f g / %.0f dps",
				(unsigned)cap->seq, cap->peak_acc_g, cap->peak_gyro_dps, gate.min_acc_g, gate.min_gyro_dps);
		imu_capture_free(cap);
		s_events |= REC_EVT_STATE;
		return;
	}

	rec_test_result_t r = { 0 };
	r.capture_seq = cap->seq;
	r.uptime_ms = (uint32_t)(cap->trigger_uptime_us / 1000);
	r.peak_gyro_dps = cap->peak_gyro_dps;
	r.peak_acc_g = cap->peak_acc_g;
	r.trigger_source = cap->trigger_source;

	classifier_result_t cr;
	const esp_err_t err = classifier_run(cap, &cr);
	if (!s_test_stack_logged)
	{
		s_test_stack_logged = true;
		ESP_LOGI(TAG, "First inference: recorder_task stack high-water mark %u bytes free",
				(unsigned)uxTaskGetStackHighWaterMark(NULL));
	}
	if (err != ESP_OK)
	{
		notice(REC_NOTICE_ERROR, "Classification of capture #%u failed: %s", (unsigned)cap->seq, esp_err_to_name(err));
		imu_capture_free(cap);
		return;
	}
	r.top = cr.top;
	r.top_score = cr.top_score;
	r.confident = cr.confident;
	r.n_labels = cr.n_labels;
	memcpy(r.scores, cr.scores, sizeof(r.scores));
	r.dsp_ms = (uint16_t)((cr.dsp_us + 500) / 1000);
	r.nn_ms = (uint16_t)((cr.nn_us + 500) / 1000);
	r.t_unix_ms = (s_test_unix_offset_ms != 0) ? s_test_unix_offset_ms + r.uptime_ms : 0;

	const char *detected = classifier_label((size_t)r.top);
	lock();
	r.id = s_test_next_id++;
	memcpy(r.expected, s_st.test_expected, sizeof(r.expected));
	memcpy(r.rider, s_st.test_rider, sizeof(r.rider));
	r.stance = s_st.test_stance;
	const bool correct = r.expected[0] != '\0' && strcmp(r.expected, detected) == 0;
	// Full ring: the oldest result goes, saved or not.
	bool dropped_unsaved = false;
	if (s_test_hist_n == s_test_hist_cap)
	{
		dropped_unsaved = !s_test_hist[s_test_hist_head].saved;
		s_test_hist_n--;
		if (dropped_unsaved)
		{
			s_st.test_unsaved--;
			s_st.test_dropped++;
		}
	}
	s_test_hist[s_test_hist_head] = r;
	s_test_hist_head = (s_test_hist_head + 1) % s_test_hist_cap;
	s_test_hist_n++;
	s_st.test_unsaved++;
	s_st.test_ram_n = (uint32_t)s_test_hist_n;
	const uint32_t dropped = s_st.test_dropped;
	capture_t *old = s_test_cap;
	s_test_cap = cap;		// kept for the chart / 3D replay in the web app
	s_test_cap_id = r.id;
	s_st.test_n++;
	if (r.expected[0] != '\0')
	{
		s_st.test_n_expected++;
		if (correct) s_st.test_n_correct++;
	}
	unlock();
	if (old != NULL)
	{
		imu_capture_free(old);
	}
	s_events |= REC_EVT_TEST | REC_EVT_STATE;

	ESP_LOGI(TAG, "Test #%u: %s %.0f%%%s (capture #%u, dsp %u ms, nn %u ms)", (unsigned)r.id, detected,
			r.top_score * 100.0f, r.confident ? "" : " - uncertain", (unsigned)cap->seq, (unsigned)r.dsp_ms,
			(unsigned)r.nn_ms);
	if (dropped_unsaved && dropped == 1)	// once per clear, not on every result
	{
		notice(REC_NOTICE_WARN, "RAM full (%u results): the oldest unsaved ones are being dropped - save to flash",
				(unsigned)s_test_hist_cap);
	}
}

/** Appends every result in RAM not saved yet to the test log on flash. */
static void cmd_test_save(void)
{
	lock();
	const bool storage_ok = s_st.storage_ok;
	const uint32_t unsaved = s_st.test_unsaved;
	unlock();
	if (!storage_ok)
	{
		notice(REC_NOTICE_ERROR, "Storage not available");
		return;
	}
	if (unsaved == 0)
	{
		notice(REC_NOTICE_INFO, "Nothing to save - all results are on flash");
		return;
	}
	bool rotated = false;
	if (test_log_prepare(s_test_header, &rotated) != ESP_OK)
	{
		notice(REC_NOTICE_ERROR, "Test log not writable");
		return;
	}
	FILE *f = test_log_open(s_test_header);
	if (f == NULL)
	{
		notice(REC_NOTICE_ERROR, "Test log not writable");
		return;
	}
	// Only recorder_task changes the ring, so it can be read here without the
	// lock; the lock is only needed to publish the saved flags.
	size_t written = 0;
	bool ok = true;
	size_t idx = (s_test_hist_head + s_test_hist_cap - s_test_hist_n) % s_test_hist_cap;
	for (size_t i = 0; i < s_test_hist_n && ok; i++, idx = (idx + 1) % s_test_hist_cap)
	{
		if (!s_test_hist[idx].saved)
		{
			ok = log_test_result(f, &s_test_hist[idx]);
			written += ok;
		}
	}
	ok = (test_log_close(f) == ESP_OK) && ok;
	if (ok)
	{
		lock();
		idx = (s_test_hist_head + s_test_hist_cap - s_test_hist_n) % s_test_hist_cap;
		for (size_t i = 0; i < s_test_hist_n; i++, idx = (idx + 1) % s_test_hist_cap)
		{
			s_test_hist[idx].saved = true;
		}
		s_st.test_unsaved = 0;
		unlock();
	}
	refresh_test_log_info();
	refresh_fs_info();
	s_events |= REC_EVT_TEST | REC_EVT_STATE;
	if (ok)
	{
		notice(rotated ? REC_NOTICE_WARN : REC_NOTICE_INFO, "Saved %u test results to flash%s", (unsigned)written,
				rotated ? " (new model: previous log kept as test_log.prev.csv)" : "");
	}
	else
	{
		notice(REC_NOTICE_ERROR, "Saving test results failed (storage full?) - they stay in RAM");
	}
}

/** Forgets the results in RAM (and the last capture). */
static void cmd_test_clear(void)
{
	lock();
	const uint32_t lost = s_st.test_unsaved;
	s_test_hist_n = 0;
	s_test_hist_head = 0;
	capture_t *old = s_test_cap;
	s_test_cap = NULL;
	s_test_cap_id = 0;
	s_st.test_ram_n = 0;
	s_st.test_unsaved = 0;
	s_st.test_dropped = 0;
	s_st.test_n = 0;
	s_st.test_n_expected = 0;
	s_st.test_n_correct = 0;
	s_st.test_rejected = 0;
	s_st.test_reject_seq = 0;
	unlock();
	if (old != NULL)
	{
		imu_capture_free(old);
	}
	s_events |= REC_EVT_TEST | REC_EVT_STATE;
	notice(lost ? REC_NOTICE_WARN : REC_NOTICE_INFO, "Test results cleared from RAM%s",
			lost ? " (unsaved ones discarded)" : "");
}

static void cmd_test_start(const recorder_cmd_t *cmd)
{
	lock();
	const rec_state_t state = s_st.state;
	const bool session = s_st.session_active;
	const bool model_ok = s_st.test_model_ok;
	unlock();

	if (!model_ok)
	{
		notice(REC_NOTICE_ERROR, "Test not started: the model does not match the capture (see the boot log)");
		return;
	}
	if (session || state == REC_STATE_ARMED || state == REC_STATE_PENDING_LABEL)
	{
		notice(REC_NOTICE_ERROR, "Stop the recording session first");
		return;
	}
	if (!test_label_valid(cmd->test.expected))
	{
		notice(REC_NOTICE_ERROR, "Test not started: the model has no trick '%s'", cmd->test.expected);
		return;
	}
	const int64_t uptime_ms = esp_timer_get_time() / 1000;
	s_test_unix_offset_ms = (cmd->test.browser_unix_ms > 0) ? cmd->test.browser_unix_ms - uptime_ms : 0;

	lock();
	strlcpy(s_st.test_rider, cmd->test.rider, sizeof(s_st.test_rider));
	s_st.test_stance = cmd->test.stance;
	copy_name(s_st.test_expected, cmd->test.expected);
	if (state != REC_STATE_TESTING)
	{
		s_st.test_n = 0;
		s_st.test_n_expected = 0;
		s_st.test_n_correct = 0;
		s_st.test_rejected = 0;
		s_st.test_reject_seq = 0;
	}
	unlock();
	if (state != REC_STATE_TESTING)
	{
		set_state(REC_STATE_TESTING);
	}
	notice(REC_NOTICE_INFO, "%s: %s%s%s", state == REC_STATE_TESTING ? "Test updated" : "Model test started",
			cmd->test.rider[0] ? cmd->test.rider : "(no name)",
			cmd->test.expected[0] ? ", expecting " : "", cmd->test.expected);
}

static void cmd_test_stop(void)
{
	lock();
	const bool testing = (s_st.state == REC_STATE_TESTING);
	const uint32_t n = s_st.test_n;
	unlock();
	if (!testing)
	{
		return;
	}
	set_state(REC_STATE_IDLE);
	notice(REC_NOTICE_INFO, "Model test stopped (%u results)", (unsigned)n);
}

static void cmd_test_expect(const char *expected)
{
	if (!test_label_valid(expected))
	{
		notice(REC_NOTICE_ERROR, "The model has no trick '%s'", expected);
		return;
	}
	lock();
	copy_name(s_st.test_expected, expected);
	unlock();
	s_events |= REC_EVT_STATE;
}

/** Deletes the test log on flash; results in RAM stay (and count as unsaved again). */
static void cmd_test_log_clear(void)
{
	lock();
	const bool storage_ok = s_st.storage_ok;
	unlock();
	if (!storage_ok)
	{
		notice(REC_NOTICE_ERROR, "Storage not available");
		return;
	}
	if (test_log_clear() != ESP_OK)
	{
		notice(REC_NOTICE_ERROR, "Clearing the test log failed");
		return;
	}
	lock();
	for (size_t i = 0; i < s_test_hist_n; i++)
	{
		s_test_hist[(s_test_hist_head + s_test_hist_cap - 1 - i) % s_test_hist_cap].saved = false;
	}
	s_st.test_unsaved = (uint32_t)s_test_hist_n;
	unlock();
	refresh_test_log_info();
	refresh_fs_info();
	s_events |= REC_EVT_TEST;
	notice(REC_NOTICE_WARN, "Test log on flash deleted (results in RAM kept)");
}

static void handle_cmd(const recorder_cmd_t *cmd)
{
	switch (cmd->type)
	{
		case REC_CMD_SESSION_START:		cmd_session_start(cmd); break;
		case REC_CMD_SESSION_STOP:		cmd_session_stop(); break;
		case REC_CMD_SELECT_TRICK:		cmd_select_trick(cmd->name); break;
		case REC_CMD_LABEL:				cmd_label(cmd->trim_label.quality, cmd->trim_label.trim_start,
												  cmd->trim_label.trim_end); break;
		case REC_CMD_SKIP:				cmd_skip(); break;
		case REC_CMD_UNDO_LAST:			cmd_undo_last(); break;
		case REC_CMD_DELETE:			cmd_delete(cmd->id); break;
		case REC_CMD_SET_THRESHOLDS:	cmd_set_thresholds(&cmd->thresholds); break;
		case REC_CMD_CALIBRATE:			cmd_calibrate(); break;
		case REC_CMD_COMPACT:
		{
			lock();
			const uint32_t dead = s_st.tombstones;
			unlock();
			if (dead == 0) notice(REC_NOTICE_INFO, "Nothing to compact");
			else if (compact() == ESP_OK) notice(REC_NOTICE_INFO, "Dataset compacted");
			break;
		}
		case REC_CMD_CLEAR_ALL:			cmd_clear_all(); break;
		case REC_CMD_LABEL_ADD:
		case REC_CMD_LABEL_REMOVE:
		case REC_CMD_LABEL_REORDER:
		case REC_CMD_LABEL_RESET:		cmd_label_catalog(cmd); break;
		case REC_CMD_TEST_START:		cmd_test_start(cmd); break;
		case REC_CMD_TEST_STOP:			cmd_test_stop(); break;
		case REC_CMD_TEST_EXPECT:		cmd_test_expect(cmd->test.expected); break;
		case REC_CMD_TEST_SAVE:			cmd_test_save(); break;
		case REC_CMD_TEST_CLEAR:		cmd_test_clear(); break;
		case REC_CMD_TEST_LOG_CLEAR:	cmd_test_log_clear(); break;
		case REC_CMD_TEST_SET_GATE:		cmd_test_set_gate(&cmd->gate); break;
		default:
			ESP_LOGW(TAG, "Unknown command %d", (int)cmd->type);
			break;
	}
}

static void check_auto_skip(void)
{
#if CONFIG_RECORDER_AUTO_SKIP_S > 0
	lock();
	const bool expired = s_pending != NULL &&
			(esp_timer_get_time() - s_pending_since_us) > (int64_t)CONFIG_RECORDER_AUTO_SKIP_S * 1000000;
	unlock();
	if (expired)
	{
		char why[32];
		snprintf(why, sizeof(why), "no label after %d s", CONFIG_RECORDER_AUTO_SKIP_S);
		discard_pending(why);
	}
#endif
}

static void recorder_task(void *arg)
{
	ESP_LOGI(TAG, "recorder_task started on core %d", xPortGetCoreID());
	for (;;)
	{
		QueueSetMemberHandle_t member = xQueueSelectFromSet(s_qset, pdMS_TO_TICKS(LOOP_TIMEOUT_MS));
		if (member == s_capture_q)
		{
			capture_t *cap = NULL;
			if (xQueueReceive(s_capture_q, &cap, 0) == pdTRUE && cap != NULL)
			{
				on_capture(cap);
			}
		}
		else if (member == s_cmd_q)
		{
			recorder_cmd_t cmd;
			if (xQueueReceive(s_cmd_q, &cmd, 0) == pdTRUE)
			{
				handle_cmd(&cmd);
			}
		}
		check_auto_skip();
		emit_events();
	}
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

esp_err_t recorder_init(QueueHandle_t capture_q)
{
	if (capture_q == NULL)
	{
		return ESP_ERR_INVALID_ARG;
	}
	s_capture_q = capture_q;
	s_mutex = xSemaphoreCreateMutex();
	s_cmd_q = xQueueCreate(RECORDER_CMD_QUEUE_LEN, sizeof(recorder_cmd_t));
	s_qset = xQueueCreateSet(CAPTURE_QUEUE_LEN + RECORDER_CMD_QUEUE_LEN);
	s_meta = heap_caps_malloc(META_CAP, APP_BIG_BUF_CAPS);
	s_data = heap_caps_malloc(REC_DATA_MAX, APP_BIG_BUF_CAPS);
	s_entries = heap_caps_malloc(INDEX_INITIAL_CAP * sizeof(rec_entry_t), APP_BIG_BUF_CAPS);
	s_cap = INDEX_INITIAL_CAP;
	s_test_hist_cap = CONFIG_RECORDER_TEST_RAM_RESULTS;
	s_test_hist = heap_caps_calloc(s_test_hist_cap, sizeof(rec_test_result_t), APP_BIG_BUF_CAPS);
	if (s_test_hist == NULL)	// not fatal: keep a short history
	{
		ESP_LOGW(TAG, "No RAM for %u test results - keeping %d", (unsigned)s_test_hist_cap, REC_TEST_HISTORY);
		s_test_hist_cap = REC_TEST_HISTORY;
		s_test_hist = heap_caps_calloc(s_test_hist_cap, sizeof(rec_test_result_t), APP_BIG_BUF_CAPS);
	}
	s_st.test_ram_max = (uint32_t)s_test_hist_cap;
	if (s_mutex == NULL || s_cmd_q == NULL || s_qset == NULL || s_meta == NULL || s_data == NULL || s_entries == NULL ||
		s_test_hist == NULL)
	{
		ESP_LOGE(TAG, "Out of memory");
		return ESP_ERR_NO_MEM;
	}
	if (xQueueAddToSet(s_capture_q, s_qset) != pdPASS || xQueueAddToSet(s_cmd_q, s_qset) != pdPASS)
	{
		ESP_LOGE(TAG, "xQueueAddToSet failed (queues must be empty)");
		return ESP_FAIL;
	}

	esp_err_t err = labels_init();
	if (err != ESP_OK)
	{
		return err;
	}

	label_name_t first;
	labels_first(LABEL_CAT_TRICK, first);
	copy_name(s_st.trick, first);
	labels_first(LABEL_CAT_OBSTACLE, first);
	copy_name(s_st.obstacle, first);
	s_st.state = REC_STATE_IDLE;
	imu_set_capture_enabled(false);

	uint32_t next_id = 1;
	err = nvs_load_data(NVS_KEY_NEXT_ID, &next_id, sizeof(next_id));
	if (err != ESP_OK || next_id == 0)
	{
		ESP_LOGI(TAG, "No sample id counter in NVS (%s), starting at 1", esp_err_to_name(err));
		next_id = 1;
	}

	err = store_mount();
	s_st.storage_ok = (err == ESP_OK);
	if (s_st.storage_ok)
	{
		err = migrate_legacy();
		if (err != ESP_OK)
		{
			// Keep the old file intact and do not record on top of a half-converted dataset.
			s_st.storage_ok = false;
			notice(REC_NOTICE_ERROR, "Dataset conversion failed (%s) - recording disabled", esp_err_to_name(err));
		}
	}
	if (s_st.storage_ok)
	{
		load_ctx_t ctx;
		err = load_index(&ctx);
		if (err != ESP_OK)
		{
			ESP_LOGE(TAG, "Loading the index failed: %s", esp_err_to_name(err));
		}
		if (ctx.max_id >= next_id)
		{
			ESP_LOGW(TAG, "NVS id counter %u behind the file (max id %u) - fixing", (unsigned)next_id, (unsigned)ctx.max_id);
			next_id = ctx.max_id + 1;
		}
		if (s_st.tombstones > 0)
		{
			compact();
		}
		refresh_fs_info();
	}
	else
	{
		notice(REC_NOTICE_ERROR, "LittleFS not mounted: %s - samples cannot be saved", esp_err_to_name(err));
	}
	s_st.next_id = next_id;

	s_st.test_model_ok = (classifier_init() == ESP_OK);
	load_test_gate();
	build_test_header();
	refresh_test_log_info();
	s_events = 0;	// nobody is listening yet

	ESP_LOGI(TAG, "Recorder ready: %u samples, next id %u, storage %u/%u KB used, test log %u rows",
			(unsigned)s_st.total, (unsigned)next_id,
			(unsigned)(s_st.fs_used_bytes / 1024), (unsigned)(s_st.fs_total_bytes / 1024),
			(unsigned)s_st.test_log_rows);
	return ESP_OK;
}

esp_err_t recorder_start(void)
{
	if (xTaskCreatePinnedToCore(recorder_task, "recorder_task", RECORDER_TASK_STACK_SIZE, NULL,
								RECORDER_TASK_PRIORITY, NULL, RECORDER_TASK_CORE_ID) != pdPASS)
	{
		return ESP_ERR_NO_MEM;
	}
	return ESP_OK;
}

esp_err_t recorder_post(const recorder_cmd_t *cmd, TickType_t wait)
{
	if (cmd == NULL || s_cmd_q == NULL)
	{
		return ESP_ERR_INVALID_ARG;
	}
	return (xQueueSend(s_cmd_q, cmd, wait) == pdTRUE) ? ESP_OK : ESP_ERR_TIMEOUT;
}

void recorder_set_event_cb(recorder_event_cb_t cb, void *ctx)
{
	lock();
	s_cb = cb;
	s_cb_ctx = ctx;
	unlock();
}

void recorder_get_status(recorder_status_t *out)
{
	lock();
	*out = s_st;
	if (s_pending != NULL)
	{
		const uint32_t age_ms = (uint32_t)((esp_timer_get_time() - s_pending_since_us) / 1000);
		out->pending_seq = s_pending->seq;
		out->pending_age_ms = age_ms;
		out->pending_peak_gyro_dps = s_pending->peak_gyro_dps;
		out->pending_peak_acc_g = s_pending->peak_acc_g;
		out->pending_trigger_source = s_pending->trigger_source;
#if CONFIG_RECORDER_AUTO_SKIP_S > 0
		const uint32_t limit_ms = CONFIG_RECORDER_AUTO_SKIP_S * 1000;
		out->auto_skip_in_ms = (age_ms < limit_ms) ? (limit_ms - age_ms) : 0;
#endif
	}
	unlock();
}

esp_err_t recorder_list_samples(recorder_sample_info_t **out, size_t *count)
{
	*out = NULL;
	*count = 0;
	lock();
	const size_t n = s_count;
	recorder_sample_info_t *arr = NULL;
	if (n > 0)
	{
		arr = heap_caps_malloc(n * sizeof(*arr), APP_BIG_BUF_CAPS);
		if (arr != NULL)
		{
			for (size_t i = 0; i < n; i++)
			{
				const rec_entry_t *e = &s_entries[i];
				recorder_sample_info_t *o = &arr[i];
				o->id = e->id;
				o->t_unix_ms = e->t_unix_ms;
				o->peak_gyro_dps = e->peak_gyro_dps;
				o->peak_acc_g = e->peak_acc_g;
				memcpy(o->rider, e->rider, sizeof(o->rider));
				o->stance = e->stance;
				memcpy(o->trick, e->trick, sizeof(o->trick));
				memcpy(o->quality, e->quality, sizeof(o->quality));
				memcpy(o->obstacle, e->obstacle, sizeof(o->obstacle));
			}
		}
	}
	unlock();
	if (n > 0 && arr == NULL)
	{
		return ESP_ERR_NO_MEM;
	}
	*out = arr;
	*count = n;
	return ESP_OK;
}

size_t recorder_get_counts(recorder_count_t *out, size_t max)
{
	size_t rows = 0;
	lock();
	for (size_t i = 0; i < s_count; i++)
	{
		const rec_entry_t *e = &s_entries[i];
		size_t r = 0;
		while (r < rows && (strcmp(out[r].trick, e->trick) != 0 || strcmp(out[r].quality, e->quality) != 0))
		{
			r++;
		}
		if (r == rows)
		{
			if (rows == max)
			{
				continue;	// table full: drop the combination
			}
			memcpy(out[r].trick, e->trick, sizeof(out[r].trick));
			memcpy(out[r].quality, e->quality, sizeof(out[r].quality));
			out[r].count = 0;
			rows++;
		}
		out[r].count++;
	}
	unlock();
	return rows;
}

esp_err_t recorder_get_pending_preview(uint32_t *seq, uint16_t *trigger_index, imu_sample_t *out,
									   size_t max_points, size_t decim, size_t *n_out)
{
	if (decim == 0)
	{
		return ESP_ERR_INVALID_ARG;
	}
	esp_err_t err = ESP_ERR_NOT_FOUND;
	lock();
	if (s_pending != NULL)
	{
		size_t n = 0;
		for (size_t k = 0; k < s_pending->len && n < max_points; k += decim)
		{
			out[n++] = s_pending->data[k];
		}
		*seq = s_pending->seq;
		*trigger_index = (uint16_t)(s_pending->trigger_index / decim);
		*n_out = n;
		err = ESP_OK;
	}
	unlock();
	return err;
}

size_t recorder_get_test_results(rec_test_result_t *out, size_t max)
{
	lock();
	const size_t n = (s_test_hist_n < max) ? s_test_hist_n : max;
	// Oldest of the n newest entries first.
	size_t idx = (s_test_hist_head + s_test_hist_cap - n) % s_test_hist_cap;
	for (size_t i = 0; i < n; i++)
	{
		out[i] = s_test_hist[idx];
		idx = (idx + 1) % s_test_hist_cap;
	}
	unlock();
	return n;
}

esp_err_t recorder_get_test_preview(uint32_t *id, uint16_t *trigger_index, imu_sample_t *out,
									size_t max_points, size_t decim, size_t *n_out)
{
	if (decim == 0)
	{
		return ESP_ERR_INVALID_ARG;
	}
	esp_err_t err = ESP_ERR_NOT_FOUND;
	lock();
	if (s_test_cap != NULL)
	{
		size_t n = 0;
		for (size_t k = 0; k < s_test_cap->len && n < max_points; k += decim)
		{
			out[n++] = s_test_cap->data[k];
		}
		*id = s_test_cap_id;
		*trigger_index = (uint16_t)(s_test_cap->trigger_index / decim);
		*n_out = n;
		err = ESP_OK;
	}
	unlock();
	return err;
}

const char *recorder_test_log_path(void)
{
	return TEST_LOG_PATH;
}

esp_err_t recorder_export_snapshot(recorder_export_entry_t **out, size_t *count)
{
	*out = NULL;
	*count = 0;
	lock();
	const size_t n = s_count;
	recorder_export_entry_t *arr = NULL;
	if (n > 0)
	{
		arr = heap_caps_malloc(n * sizeof(*arr), APP_BIG_BUF_CAPS);
		if (arr != NULL)
		{
			for (size_t i = 0; i < n; i++)
			{
				arr[i].id = s_entries[i].id;
				arr[i].offset = s_entries[i].offset;
				arr[i].length = s_entries[i].length;
			}
		}
	}
	unlock();
	if (n > 0 && arr == NULL)
	{
		return ESP_ERR_NO_MEM;
	}
	*out = arr;
	*count = n;
	return ESP_OK;
}

esp_err_t recorder_read_record(const recorder_export_entry_t *entry, char *meta, size_t meta_cap,
								uint8_t *data, size_t data_cap, size_t *data_len)
{
	// No recorder lock needed: esp_littlefs serializes file access, and the
	// record is verified (CRC, id) in case it was deleted or the file was
	// compacted since the snapshot.
	store_rec_hdr_t h;
	esp_err_t err = store_read_record(entry->offset, &h, meta, meta_cap, data, data_cap);
	if (err != ESP_OK || h.type != STORE_REC_SAMPLE || h.id != entry->id)
	{
		return ESP_ERR_NOT_FOUND;
	}
	*data_len = h.data_len;
	return ESP_OK;
}

const char *recorder_state_str(rec_state_t state)
{
	switch (state)
	{
		case REC_STATE_IDLE:			return "IDLE";
		case REC_STATE_ARMED:			return "ARMED";
		case REC_STATE_PENDING_LABEL:	return "PENDING_LABEL";
		case REC_STATE_TESTING:			return "TESTING";
		default:						return "?";
	}
}

const char *recorder_stance_str(uint8_t stance)
{
	return (stance == REC_STANCE_GOOFY) ? "goofy" : "regular";
}

bool recorder_stance_parse(const char *s, uint8_t *out)
{
	if (s == NULL)
	{
		return false;
	}
	if (strcmp(s, "regular") == 0)
	{
		*out = REC_STANCE_REGULAR;
		return true;
	}
	if (strcmp(s, "goofy") == 0)
	{
		*out = REC_STANCE_GOOFY;
		return true;
	}
	return false;
}
