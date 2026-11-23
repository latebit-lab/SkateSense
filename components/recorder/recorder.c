/*
 * recorder.c
 *
 * Dataset owner and label state machine. See recorder.h.
 *
 * dataset.jsonl record line (one per labelled sample, keys in this order):
 *   {"id":12,"trick":"kickflip","quality":"clean","rider":"Ann",
 *    "obstacle":"flat","t_unix_ms":1732380000000,
 *    "trigger_index":200,"uptime_ms":123456,"peak_gyro_dps":812.3,
 *    "peak_acc_g":5.12,"trigger":"gyro","n":500,
 *    "data_b64":"<base64 of n x 6 int16 little-endian: ax ay az gx gy gz>"}
 * Tombstone line: {"deleted":12}
 *
 * The data is stored as base64 rather than nested arrays because the JSON
 * array form is ~2.5x larger (20 KB vs 8 KB per sample) and flash is the
 * limiting resource on a 4 MB module. /api/export expands it back into the
 * "data":[[...],...] arrays.
 */

#include "recorder.h"

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "dataset_store.h"
#include "nvs_utils.h"
#include "sense_base64.h"
#include "tasks_common.h"

static const char TAG[] = "recorder";

#define NVS_KEY_NEXT_ID			"rec_next_id"
#define LINE_CAP				REC_LINE_MAX	// one record line is ~8.3 KB
#define META_CAP				768
#define DATA_BYTES				(IMU_CAPTURE_LEN * sizeof(imu_sample_t))
#define DATA_KEY				REC_JSONL_DATA_KEY
#define RECORD_PREFIX			"{\"id\":"
#define TOMBSTONE_PREFIX		"{\"deleted\":"
#define LOOP_TIMEOUT_MS			500
#define INDEX_INITIAL_CAP		64
#define COMPACT_MARGIN_BYTES	(16 * 1024)

_Static_assert(sizeof(imu_sample_t) == IMU_AXES * sizeof(int16_t), "imu_sample_t must be packed int16[6]");

typedef struct {
	uint32_t id;
	uint32_t offset;
	uint32_t length;
	int64_t t_unix_ms;
	float peak_gyro_dps;
	float peak_acc_g;
	char rider[REC_RIDER_MAX];
	label_name_t trick;
	label_name_t quality;
	label_name_t obstacle;
} rec_entry_t;

// Lines written before obstacles existed have no "obstacle" key; all of
// them were recorded on flat ground.
#define LEGACY_OBSTACLE		"flat"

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

// ---- recorder_task (and recorder_init before the task starts) only --------
static QueueHandle_t s_capture_q;
static QueueHandle_t s_cmd_q;
static QueueSetHandle_t s_qset;
static char *s_line;					// PSRAM scratch for one record line
static int64_t s_unix_offset_ms;		// browser unix ms - uptime ms, set at session start
static uint32_t s_events;				// events collected during one loop iteration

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
	imu_set_capture_enabled(state == REC_STATE_ARMED);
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
	rec_entry_t *p = heap_caps_realloc(s_entries, cap * sizeof(rec_entry_t), MALLOC_CAP_SPIRAM);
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
// Record lines
// ---------------------------------------------------------------------------

/** Parses the metadata of a record line into @p e (offset/length not set). */
static bool parse_record_line(const char *line, size_t len, rec_entry_t *e)
{
	const char *data = strstr(line, DATA_KEY);
	if (strncmp(line, RECORD_PREFIX, strlen(RECORD_PREFIX)) != 0 || data == NULL)
	{
		return false;
	}
	if (len < 3 || strcmp(line + len - 3, "\"}\n") != 0)
	{
		return false;
	}
	const size_t meta_len = (size_t)(data - line);
	if (meta_len + 2 > META_CAP)
	{
		return false;
	}
	char meta[META_CAP];
	memcpy(meta, line, meta_len);
	meta[meta_len] = '}';
	meta[meta_len + 1] = '\0';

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

/** Builds the record line for @p e + @p cap into s_line. @return length, 0 on error. */
static size_t build_record_line(const rec_entry_t *e, const capture_t *cap)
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
	cJSON_AddStringToObject(obj, "obstacle", e->obstacle);
	cJSON_AddNumberToObject(obj, "t_unix_ms", (double)e->t_unix_ms);
	cJSON_AddNumberToObject(obj, "trigger_index", cap->trigger_index);
	cJSON_AddNumberToObject(obj, "uptime_ms", (double)(cap->trigger_uptime_us / 1000));
	cJSON_AddNumberToObject(obj, "peak_gyro_dps", round(e->peak_gyro_dps * 10.0) / 10.0);
	cJSON_AddNumberToObject(obj, "peak_acc_g", round(e->peak_acc_g * 100.0) / 100.0);
	cJSON_AddStringToObject(obj, "trigger", trigger_str(cap->trigger_source));
	cJSON_AddNumberToObject(obj, "n", cap->len);

	char *meta = cJSON_PrintUnformatted(obj);
	cJSON_Delete(obj);
	if (meta == NULL)
	{
		return 0;
	}
	const size_t meta_len = strlen(meta);		// ends with '}'
	const size_t data_bytes = (size_t)cap->len * sizeof(imu_sample_t);
	const size_t need = (meta_len - 1) + strlen(DATA_KEY) + SENSE_BASE64_ENCODED_LEN(data_bytes) + 3 + 1;
	size_t pos = 0;
	if (meta_len >= 2 && need <= LINE_CAP)
	{
		memcpy(s_line, meta, meta_len - 1);
		pos = meta_len - 1;
		memcpy(s_line + pos, DATA_KEY, strlen(DATA_KEY));
		pos += strlen(DATA_KEY);
		// imu_sample_t is int16[6]; the ESP32 is little-endian, so the raw
		// bytes are already the documented on-disk layout.
		pos += sense_base64_encode((const uint8_t *)cap->data, data_bytes, s_line + pos, LINE_CAP - pos);
		memcpy(s_line + pos, "\"}\n", 4);
		pos += 3;
	}
	cJSON_free(meta);
	return pos;
}

// ---------------------------------------------------------------------------
// Index load / compaction
// ---------------------------------------------------------------------------

typedef struct {
	uint32_t records;
	uint32_t dead_lines;
	uint32_t max_id;
	bool index_full;
} load_ctx_t;

/** store_scan() callback. Runs with s_mutex held (see load_index()). */
static bool load_line_cb(const char *line, size_t len, uint32_t offset, void *arg)
{
	load_ctx_t *ctx = arg;

	if (strncmp(line, TOMBSTONE_PREFIX, strlen(TOMBSTONE_PREFIX)) == 0)
	{
		const uint32_t id = (uint32_t)strtoul(line + strlen(TOMBSTONE_PREFIX), NULL, 10);
		const int idx = find_entry_locked(id);
		if (idx >= 0)
		{
			remove_entry_locked(idx);
		}
		ctx->dead_lines += 2;	// the tombstone and the record it kills
		return true;
	}

	rec_entry_t e;
	if (!parse_record_line(line, len, &e))
	{
		ESP_LOGW(TAG, "Unreadable line at offset %u (%u bytes) - ignored", (unsigned)offset, (unsigned)len);
		ctx->dead_lines++;
		return true;
	}
	e.offset = offset;
	e.length = (uint32_t)len;

	if (s_count > 0 && e.id <= s_entries[s_count - 1].id)
	{
		const int dup = find_entry_locked(e.id);
		ESP_LOGW(TAG, "Out-of-order or duplicate id %u at offset %u - %s", (unsigned)e.id, (unsigned)offset,
				dup >= 0 ? "keeping the newer line" : "ignored");
		ctx->dead_lines++;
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

/** Rebuilds the index from dataset.jsonl, cutting off a torn tail. */
static esp_err_t load_index(load_ctx_t *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	size_t valid_end = 0;

	lock();
	s_count = 0;
	esp_err_t err = store_scan(s_line, LINE_CAP, load_line_cb, ctx, &valid_end);
	update_totals_locked();
	s_st.tombstones = ctx->dead_lines;
	s_st.dataset_rev++;
	unlock();

	if (err != ESP_OK)
	{
		return err;
	}
	const size_t size = store_file_size();
	if (!ctx->index_full && size > valid_end)
	{
		ESP_LOGW(TAG, "Cutting torn tail: %u -> %u bytes", (unsigned)size, (unsigned)valid_end);
		store_truncate(valid_end);
	}
	lock();
	s_st.file_bytes = ctx->index_full ? size : valid_end;
	unlock();

	if (ctx->index_full)
	{
		ESP_LOGE(TAG, "Index full (CONFIG_RECORDER_MAX_SAMPLES=%d): later records not loaded", CONFIG_RECORDER_MAX_SAMPLES);
	}
	ESP_LOGI(TAG, "Index: %u samples, %u dead lines, file %u bytes",
			(unsigned)ctx->records, (unsigned)ctx->dead_lines, (unsigned)s_st.file_bytes);
	return ESP_OK;
}

/** store_rewrite() filter: keep record lines that are in the index. */
static bool keep_line_cb(const char *line, size_t len, void *arg)
{
	(void)len;
	(void)arg;
	if (strncmp(line, RECORD_PREFIX, strlen(RECORD_PREFIX)) != 0)
	{
		return false;
	}
	const uint32_t id = (uint32_t)strtoul(line + strlen(RECORD_PREFIX), NULL, 10);
	lock();
	const int idx = find_entry_locked(id);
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

	ESP_LOGI(TAG, "Compacting dataset (%u dead lines, %u live bytes)...", (unsigned)dead, (unsigned)live_bytes);
	esp_err_t err = store_rewrite(s_line, LINE_CAP, keep_line_cb, NULL);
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

static void on_capture(capture_t *cap)
{
	lock();
	const rec_state_t state = s_st.state;
	unlock();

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
	copy_name(s_st.trick, cmd->session.trick);
	copy_name(s_st.obstacle, cmd->session.obstacle);
	unlock();

	if (state == REC_STATE_IDLE)
	{
		set_state(REC_STATE_ARMED);
	}
	notice(REC_NOTICE_INFO, "%s: %s, %s on %s", was_active ? "Session updated" : "Session started",
			cmd->session.rider[0] ? cmd->session.rider : "(no name)", cmd->session.trick, cmd->session.obstacle);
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

static void cmd_label(const char *quality)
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

	const size_t len = build_record_line(&e, cap);
	if (len == 0)
	{
		notice(REC_NOTICE_ERROR, "Could not encode sample #%u", (unsigned)e.id);
		return;
	}
	if (store_append(s_line, len, file_bytes) != ESP_OK)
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
		char line[32];
		const int n = snprintf(line, sizeof(line), TOMBSTONE_PREFIX "%" PRIu32 "}\n", e.id);
		err = store_append(line, (size_t)n, file_bytes);
		new_size = file_bytes + (size_t)n;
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
	imu_set_capture_enabled(state == REC_STATE_ARMED);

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
	s_st.dataset_rev++;
	update_totals_locked();
	unlock();
	s_events |= REC_EVT_DATASET;
	refresh_fs_info();
	notice(REC_NOTICE_WARN, "Dataset cleared (%u samples removed, ids continue)", (unsigned)removed);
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

static void handle_cmd(const recorder_cmd_t *cmd)
{
	switch (cmd->type)
	{
		case REC_CMD_SESSION_START:		cmd_session_start(cmd); break;
		case REC_CMD_SESSION_STOP:		cmd_session_stop(); break;
		case REC_CMD_SELECT_TRICK:		cmd_select_trick(cmd->name); break;
		case REC_CMD_LABEL:				cmd_label(cmd->name); break;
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
	s_line = heap_caps_malloc(LINE_CAP, MALLOC_CAP_SPIRAM);
	s_entries = heap_caps_malloc(INDEX_INITIAL_CAP * sizeof(rec_entry_t), MALLOC_CAP_SPIRAM);
	s_cap = INDEX_INITIAL_CAP;
	if (s_mutex == NULL || s_cmd_q == NULL || s_qset == NULL || s_line == NULL || s_entries == NULL)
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
	s_events = 0;	// nobody is listening yet

	ESP_LOGI(TAG, "Recorder ready: %u samples, next id %u, storage %u/%u KB used",
			(unsigned)s_st.total, (unsigned)next_id,
			(unsigned)(s_st.fs_used_bytes / 1024), (unsigned)(s_st.fs_total_bytes / 1024));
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
		arr = heap_caps_malloc(n * sizeof(*arr), MALLOC_CAP_SPIRAM);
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

esp_err_t recorder_export_snapshot(recorder_export_entry_t **out, size_t *count)
{
	*out = NULL;
	*count = 0;
	lock();
	const size_t n = s_count;
	recorder_export_entry_t *arr = NULL;
	if (n > 0)
	{
		arr = heap_caps_malloc(n * sizeof(*arr), MALLOC_CAP_SPIRAM);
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

esp_err_t recorder_read_record_line(const recorder_export_entry_t *entry, char *buf, size_t cap)
{
	if (entry->length + 1 > cap)
	{
		return ESP_ERR_INVALID_SIZE;
	}
	// No recorder lock needed for the read: esp_littlefs serializes file
	// access, and the content is validated against the expected id below
	// in case the record was deleted or the file compacted meanwhile.
	esp_err_t err = store_read_at(entry->offset, buf, entry->length);
	if (err != ESP_OK)
	{
		return ESP_ERR_NOT_FOUND;
	}
	buf[entry->length] = '\0';

	char prefix[24];
	const int n = snprintf(prefix, sizeof(prefix), RECORD_PREFIX "%" PRIu32 ",", entry->id);
	if (strncmp(buf, prefix, (size_t)n) != 0 || buf[entry->length - 1] != '\n')
	{
		return ESP_ERR_NOT_FOUND;
	}
	return ESP_OK;
}

const char *recorder_state_str(rec_state_t state)
{
	switch (state)
	{
		case REC_STATE_IDLE:			return "IDLE";
		case REC_STATE_ARMED:			return "ARMED";
		case REC_STATE_PENDING_LABEL:	return "PENDING_LABEL";
		default:						return "?";
	}
}
