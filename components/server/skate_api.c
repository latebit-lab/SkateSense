/*
 * skate_api.c
 *
 * SkateSense WebSocket API, broadcaster task, dataset export and test log download.
 * See skate_api.h for the protocol.
 */

#include "skate_api.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "classifier.h"
#include "imu.h"
#include "labels.h"
#include "recorder.h"
#include "mem_common.h"
#include "tasks_common.h"
#include "wifi_app.h"

static const char TAG[] = "skate_api";

#define WS_MAX_RX_LEN			1536		// largest accepted browser message (label_reorder of 32 names)
#define WS_MAX_CLIENTS			8
#define LIVE_BATCH_SAMPLES		5			// 5 samples @ 25 Hz -> 5 frames/s
#define LIVE_BATCH_MAX_AGE_US	250000
#define LIVE_BUF_SAMPLES		16
#define STATE_HEARTBEAT_US		2000000
#define PREVIEW_DECIM			2			// 500 -> 250 points (100 Hz: chart + 3D replay)
#define PREVIEW_MAX_POINTS		((IMU_CAPTURE_LEN + PREVIEW_DECIM - 1) / PREVIEW_DECIM)
#define COUNTS_MAX_ROWS			256
#define POST_TIMEOUT_MS			200
#define EXPORT_CHUNK_SIZE		4096
#define RESTART_DELAY_US		1000000

// Set once: s_live_q in skate_api_init() (before the server starts),
// s_bcast_task in skate_api_register() before any event can reach it.
static QueueHandle_t s_live_q;
static TaskHandle_t s_bcast_task;
static esp_timer_handle_t s_restart_timer;

// ---------------------------------------------------------------------------
// String builder (PSRAM, grows on demand)
// ---------------------------------------------------------------------------

typedef struct {
	char *buf;
	size_t len;
	size_t cap;
	bool oom;
} sb_t;

static bool sb_init(sb_t *sb, size_t cap)
{
	sb->buf = heap_caps_malloc(cap, APP_BIG_BUF_CAPS);
	sb->len = 0;
	sb->cap = (sb->buf != NULL) ? cap : 0;
	sb->oom = (sb->buf == NULL);
	if (sb->buf != NULL)
	{
		sb->buf[0] = '\0';
	}
	return !sb->oom;
}

static void sb_free(sb_t *sb)
{
	heap_caps_free(sb->buf);
	sb->buf = NULL;
	sb->len = sb->cap = 0;
}

static bool sb_reserve(sb_t *sb, size_t extra)
{
	if (sb->oom)
	{
		return false;
	}
	if (sb->len + extra + 1 <= sb->cap)
	{
		return true;
	}
	size_t cap = sb->cap * 2;
	while (cap < sb->len + extra + 1)
	{
		cap *= 2;
	}
	char *p = heap_caps_realloc(sb->buf, cap, APP_BIG_BUF_CAPS);
	if (p == NULL)
	{
		sb->oom = true;
		return false;
	}
	sb->buf = p;
	sb->cap = cap;
	return true;
}

static void sb_printf(sb_t *sb, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void sb_printf(sb_t *sb, const char *fmt, ...)
{
	if (sb->oom)
	{
		return;
	}
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(sb->buf + sb->len, sb->cap - sb->len, fmt, ap);
	va_end(ap);
	if (n < 0)
	{
		sb->oom = true;
		return;
	}
	if ((size_t)n >= sb->cap - sb->len)
	{
		if (!sb_reserve(sb, (size_t)n))
		{
			sb->buf[sb->len] = '\0';
			return;
		}
		va_start(ap, fmt);
		vsnprintf(sb->buf + sb->len, sb->cap - sb->len, fmt, ap);
		va_end(ap);
	}
	sb->len += (size_t)n;
}

/** Appends @p s as a quoted, escaped JSON string. */
static void sb_json_str(sb_t *sb, const char *s)
{
	if (!sb_reserve(sb, strlen(s) * 6 + 2))
	{
		return;
	}
	char *o = sb->buf + sb->len;
	*o++ = '"';
	for (const unsigned char *p = (const unsigned char *)s; *p != '\0'; p++)
	{
		if (*p == '"' || *p == '\\')
		{
			*o++ = '\\';
			*o++ = (char)*p;
		}
		else if (*p < 0x20)
		{
			o += sprintf(o, "\\u%04x", *p);
		}
		else
		{
			*o++ = (char)*p;
		}
	}
	*o++ = '"';
	*o = '\0';
	sb->len = (size_t)(o - sb->buf);
}

static void sb_name_list(sb_t *sb, label_cat_t cat)
{
	label_name_t names[LABELS_MAX_PER_CAT];
	const size_t n = labels_get(cat, names, LABELS_MAX_PER_CAT);
	sb_printf(sb, "[");
	for (size_t i = 0; i < n; i++)
	{
		if (i > 0) sb_printf(sb, ",");
		sb_json_str(sb, names[i]);
	}
	sb_printf(sb, "]");
}

static void sb_labels_obj(sb_t *sb)
{
	sb_printf(sb, "{");
	for (int c = 0; c < LABEL_CAT_COUNT; c++)
	{
		if (c > 0) sb_printf(sb, ",");
		sb_printf(sb, "\"%s\":", labels_cat_str((label_cat_t)c));
		sb_name_list(sb, (label_cat_t)c);
	}
	sb_printf(sb, "}");
}

static const char *trigger_name(uint8_t src)
{
	if ((src & IMU_TRIGGER_GYRO) && (src & IMU_TRIGGER_ACC)) return "gyro+acc";
	if (src & IMU_TRIGGER_GYRO) return "gyro";
	if (src & IMU_TRIGGER_ACC) return "acc";
	return "";
}

// ---------------------------------------------------------------------------
// Message builders
// ---------------------------------------------------------------------------

static void build_hello(sb_t *sb)
{
	const esp_app_desc_t *app = esp_app_get_description();
	sb_printf(sb, "{\"t\":\"hello\",\"fw\":");
	sb_json_str(sb, app->version);
	sb_printf(sb, ",\"rate\":%d,\"live_decim\":%d,\"capture_len\":%d,\"trigger_index\":%d,"
				  "\"imu_model\":\"%s\",\"acc_range_g\":%d,\"gyro_range_dps\":%d,"
				  "\"acc_lsb_per_g\":%.4f,\"gyro_lsb_per_dps\":%.4f,\"auto_skip_s\":%d,"
				  "\"label_name_max\":%d,\"labels_max\":%d,\"rider_max\":%d,"
				  "\"thr_limits\":{\"gyro\":[%.0f,%.0f],\"acc\":[%.1f,%.1f],\"hold\":[0,%d]},\"labels\":",
			  IMU_SAMPLE_RATE_HZ, CONFIG_IMU_LIVE_DECIMATION, IMU_CAPTURE_LEN, IMU_CAPTURE_PRE,
			  IMU_SENSOR_NAME, IMU_ACC_RANGE_G, IMU_GYRO_RANGE_DPS, IMU_ACC_LSB_PER_G, IMU_GYRO_LSB_PER_DPS, CONFIG_RECORDER_AUTO_SKIP_S,
			  LABEL_NAME_MAX - 1, LABELS_MAX_PER_CAT, REC_RIDER_MAX - 1,
			  IMU_GYRO_THR_MIN_DPS, IMU_GYRO_THR_MAX_DPS, IMU_ACC_THR_MIN_G, IMU_ACC_THR_MAX_G, IMU_HOLD_MAX_MS);
	sb_labels_obj(sb);
	sb_printf(sb, ",\"model\":{\"ok\":%s,\"name\":", classifier_ready() ? "true" : "false");
	sb_json_str(sb, classifier_model_name());
	sb_printf(sb, ",\"version\":%d,\"threshold\":%.2f,\"gate_max\":{\"acc_g\":%.0f,\"gyro_dps\":%.0f},\"labels\":[",
			  classifier_model_version(), (double)classifier_threshold(), REC_TEST_GATE_ACC_MAX_G,
			  REC_TEST_GATE_GYRO_MAX_DPS);
	for (size_t i = 0; i < classifier_label_count(); i++)
	{
		if (i > 0) sb_printf(sb, ",");
		sb_json_str(sb, classifier_label(i));
	}
	sb_printf(sb, "]}}");
}

static void build_labels(sb_t *sb)
{
	sb_printf(sb, "{\"t\":\"labels\",\"labels\":");
	sb_labels_obj(sb);
	sb_printf(sb, "}");
}

static void build_state(sb_t *sb)
{
	recorder_status_t st;
	recorder_get_status(&st);
	imu_thresholds_t thr;
	imu_get_thresholds(&thr);
	imu_stats_t imu;
	imu_get_stats(&imu);
	imu_calibration_t cal;
	imu_get_calibration(&cal);

	static const char *const levels[] = { "info", "warn", "error" };

	sb_printf(sb, "{\"t\":\"state\",\"state\":\"%s\",\"session\":%s,\"rider\":",
			  recorder_state_str(st.state), st.session_active ? "true" : "false");
	sb_json_str(sb, st.rider);
	sb_printf(sb, ",\"stance\":\"%s\",\"obstacle\":", recorder_stance_str(st.stance));
	sb_json_str(sb, st.obstacle);
	sb_printf(sb, ",\"trick\":");
	sb_json_str(sb, st.trick);

	if (st.pending_seq != 0)
	{
		sb_printf(sb, ",\"pending\":{\"seq\":%" PRIu32 ",\"age_ms\":%" PRIu32 ",\"auto_skip_ms\":%" PRIu32
					  ",\"peak_gyro\":%.0f,\"peak_acc\":%.2f,\"trigger\":\"%s\"}",
				  st.pending_seq, st.pending_age_ms, st.auto_skip_in_ms,
				  st.pending_peak_gyro_dps, st.pending_peak_acc_g, trigger_name(st.pending_trigger_source));
	}
	else
	{
		sb_printf(sb, ",\"pending\":null");
	}

	sb_printf(sb, ",\"calibrating\":%s,\"storage_ok\":%s,\"total\":%" PRIu32 ",\"last_id\":%" PRIu32
				  ",\"next_id\":%" PRIu32 ",\"rev\":%" PRIu32 ",\"dead\":%" PRIu32
				  ",\"file_bytes\":%u,\"fs_total\":%u,\"fs_used\":%u",
			  st.calibrating ? "true" : "false", st.storage_ok ? "true" : "false", st.total, st.last_id,
			  st.next_id, st.dataset_rev, st.tombstones,
			  (unsigned)st.file_bytes, (unsigned)st.fs_total_bytes, (unsigned)st.fs_used_bytes);

	sb_printf(sb, ",\"counts\":[");
	recorder_count_t *counts = heap_caps_malloc(COUNTS_MAX_ROWS * sizeof(recorder_count_t), APP_BIG_BUF_CAPS);
	if (counts != NULL)
	{
		const size_t rows = recorder_get_counts(counts, COUNTS_MAX_ROWS);
		for (size_t i = 0; i < rows; i++)
		{
			sb_printf(sb, "%s[", i > 0 ? "," : "");
			sb_json_str(sb, counts[i].trick);
			sb_printf(sb, ",");
			sb_json_str(sb, counts[i].quality);
			sb_printf(sb, ",%" PRIu32 "]", counts[i].count);
		}
		heap_caps_free(counts);
	}
	sb_printf(sb, "]");

	sb_printf(sb, ",\"thr\":{\"gyro_dps\":%.0f,\"acc_g\":%.2f,\"hold_ms\":%u},\"imu\":{\"ok\":%s,\"samples\":%" PRIu32
				  ",\"mount\":\"%s\"}",
			  thr.gyro_dps, thr.acc_g, thr.hold_ms, imu.present ? "true" : "false", imu.samples,
			  cal.valid ? imu_up_axis_str(cal.up_axis) : "");

	sb_printf(sb, ",\"test\":{\"model_ok\":%s,\"rider\":", st.test_model_ok ? "true" : "false");
	sb_json_str(sb, st.test_rider);
	sb_printf(sb, ",\"stance\":\"%s\",\"expected\":", recorder_stance_str(st.test_stance));
	sb_json_str(sb, st.test_expected);
	sb_printf(sb, ",\"n\":%" PRIu32 ",\"n_expected\":%" PRIu32 ",\"n_correct\":%" PRIu32
				  ",\"log_rows\":%" PRIu32 ",\"log_bytes\":%u,\"gate\":{\"acc_g\":%.1f,\"gyro_dps\":%.0f}"
				  ",\"rejected\":%" PRIu32 ",\"ram_n\":%" PRIu32 ",\"ram_max\":%" PRIu32 ",\"unsaved\":%" PRIu32
				  ",\"dropped\":%" PRIu32,
			  st.test_n, st.test_n_expected, st.test_n_correct, st.test_log_rows, (unsigned)st.test_log_bytes,
			  st.test_gate.min_acc_g, st.test_gate.min_gyro_dps, st.test_rejected, st.test_ram_n, st.test_ram_max,
			  st.test_unsaved, st.test_dropped);
	if (st.test_reject_seq != 0)
	{
		sb_printf(sb, ",\"last_reject\":{\"seq\":%" PRIu32 ",\"acc_g\":%.1f,\"gyro_dps\":%.0f}",
				  st.test_reject_seq, st.test_reject_acc_g, st.test_reject_gyro_dps);
	}
	sb_printf(sb, "}");

	sb_printf(sb, ",\"notice\":{\"seq\":%" PRIu32 ",\"level\":\"%s\",\"msg\":", st.notice_seq,
			  levels[st.notice_level <= REC_NOTICE_ERROR ? st.notice_level : 0]);
	sb_json_str(sb, st.notice);
	sb_printf(sb, "}}");
}

static void append_sample_row(sb_t *sb, const imu_sample_t *s)
{
	sb_printf(sb, "[%d,%d,%d,%d,%d,%d]", s->v[0], s->v[1], s->v[2], s->v[3], s->v[4], s->v[5]);
}

/** @return false when nothing is pending. */
static bool build_capture(sb_t *sb)
{
	imu_sample_t *pts = heap_caps_malloc(PREVIEW_MAX_POINTS * sizeof(imu_sample_t), APP_BIG_BUF_CAPS);
	if (pts == NULL)
	{
		return false;
	}
	uint32_t seq = 0;
	uint16_t trig = 0;
	size_t n = 0;
	const bool ok = recorder_get_pending_preview(&seq, &trig, pts, PREVIEW_MAX_POINTS, PREVIEW_DECIM, &n) == ESP_OK;
	if (ok)
	{
		sb_printf(sb, "{\"t\":\"capture\",\"seq\":%" PRIu32 ",\"decim\":%d,\"trigger_index\":%u,\"d\":[",
				  seq, PREVIEW_DECIM, (unsigned)trig);
		for (size_t i = 0; i < n; i++)
		{
			if (i > 0) sb_printf(sb, ",");
			append_sample_row(sb, &pts[i]);
		}
		sb_printf(sb, "]}");
	}
	heap_caps_free(pts);
	return ok;
}

static void append_test_result(sb_t *sb, const rec_test_result_t *r)
{
	sb_printf(sb, "{\"id\":%" PRIu32 ",\"cap\":%" PRIu32 ",\"t\":%lld,\"up\":%" PRIu32 ",\"exp\":",
			  r->id, r->capture_seq, (long long)r->t_unix_ms, r->uptime_ms);
	sb_json_str(sb, r->expected);
	sb_printf(sb, ",\"top\":");
	sb_json_str(sb, r->top >= 0 ? classifier_label((size_t)r->top) : "");
	sb_printf(sb, ",\"score\":%.3f,\"ok\":%s,\"p\":[", r->top_score, r->confident ? "true" : "false");
	for (size_t i = 0; i < r->n_labels; i++)
	{
		sb_printf(sb, "%s%.3f", i > 0 ? "," : "", r->scores[i]);
	}
	sb_printf(sb, "],\"gyro\":%.0f,\"acc\":%.2f,\"trig\":\"%s\",\"dsp\":%u,\"nn\":%u,\"saved\":%s}",
			  r->peak_gyro_dps, r->peak_acc_g, trigger_name(r->trigger_source), (unsigned)r->dsp_ms,
			  (unsigned)r->nn_ms, r->saved ? "true" : "false");
}

/** Latest model test results, oldest first. */
static void build_test(sb_t *sb)
{
	sb_printf(sb, "{\"t\":\"test\",\"results\":[");
	rec_test_result_t *res = heap_caps_malloc(REC_TEST_HISTORY * sizeof(*res), APP_BIG_BUF_CAPS);
	if (res != NULL)
	{
		const size_t n = recorder_get_test_results(res, REC_TEST_HISTORY);
		for (size_t i = 0; i < n; i++)
		{
			if (i > 0) sb_printf(sb, ",");
			append_test_result(sb, &res[i]);
		}
		heap_caps_free(res);
	}
	sb_printf(sb, "]}");
}

/** Capture of the latest test result. @return false when there is none. */
static bool build_test_capture(sb_t *sb)
{
	imu_sample_t *pts = heap_caps_malloc(PREVIEW_MAX_POINTS * sizeof(imu_sample_t), APP_BIG_BUF_CAPS);
	if (pts == NULL)
	{
		return false;
	}
	uint32_t id = 0;
	uint16_t trig = 0;
	size_t n = 0;
	const bool ok = recorder_get_test_preview(&id, &trig, pts, PREVIEW_MAX_POINTS, PREVIEW_DECIM, &n) == ESP_OK;
	if (ok)
	{
		sb_printf(sb, "{\"t\":\"test_capture\",\"id\":%" PRIu32 ",\"decim\":%d,\"trigger_index\":%u,\"d\":[",
				  id, PREVIEW_DECIM, (unsigned)trig);
		for (size_t i = 0; i < n; i++)
		{
			if (i > 0) sb_printf(sb, ",");
			append_sample_row(sb, &pts[i]);
		}
		sb_printf(sb, "]}");
	}
	heap_caps_free(pts);
	return ok;
}

/** @return false if the sample does not exist or could not be read. */
static bool build_sample_data(sb_t *sb, uint32_t id)
{
	recorder_export_entry_t *entries = NULL;
	size_t n = 0;
	if (recorder_export_snapshot(&entries, &n) != ESP_OK)
	{
		return false;
	}
	const recorder_export_entry_t *found = NULL;
	for (size_t i = 0; i < n; i++)
	{
		if (entries[i].id == id)
		{
			found = &entries[i];
			break;
		}
	}
	if (found == NULL)
	{
		heap_caps_free(entries);
		return false;
	}

	bool ok = false;
	char *meta = heap_caps_malloc(REC_META_MAX + 1, APP_BIG_BUF_CAPS);
	uint8_t *raw = heap_caps_malloc(REC_DATA_MAX, APP_BIG_BUF_CAPS);
	size_t bytes = 0;
	if (meta != NULL && raw != NULL &&
		recorder_read_record(found, meta, REC_META_MAX + 1, raw, REC_DATA_MAX, &bytes) == ESP_OK &&
		(bytes % sizeof(imu_sample_t)) == 0)
	{
		cJSON *obj = cJSON_Parse(meta);
		const cJSON *trig_j = (obj != NULL) ? cJSON_GetObjectItemCaseSensitive(obj, "trigger_index") : NULL;
		const double trig = cJSON_IsNumber(trig_j) ? trig_j->valuedouble : 0;
		cJSON_Delete(obj);

		const size_t n_samples = bytes / sizeof(imu_sample_t);
		sb_printf(sb, "{\"t\":\"sample_data\",\"id\":%" PRIu32 ",\"decim\":%d,\"trigger_index\":%u,\"d\":[",
				  id, PREVIEW_DECIM, (unsigned)(trig / PREVIEW_DECIM));
		for (size_t i = 0, c = 0; i < n_samples; i += PREVIEW_DECIM, c++)
		{
			const imu_sample_t *s = (const imu_sample_t *)(raw + i * sizeof(imu_sample_t));
			if (c > 0) sb_printf(sb, ",");
			append_sample_row(sb, s);
		}
		sb_printf(sb, "]}");
		ok = true;
	}
	heap_caps_free(meta);
	heap_caps_free(raw);
	heap_caps_free(entries);
	return ok;
}

static void build_samples(sb_t *sb)
{
	recorder_status_t st;
	recorder_get_status(&st);
	recorder_sample_info_t *items = NULL;
	size_t n = 0;
	recorder_list_samples(&items, &n);

	sb_printf(sb, "{\"t\":\"samples\",\"rev\":%" PRIu32 ",\"items\":[", st.dataset_rev);
	for (size_t i = 0; i < n; i++)
	{
		const recorder_sample_info_t *it = &items[i];
		sb_printf(sb, "%s[%" PRIu32 ",", i > 0 ? "," : "", it->id);
		sb_json_str(sb, it->trick);
		sb_printf(sb, ",");
		sb_json_str(sb, it->quality);
		sb_printf(sb, ",");
		sb_json_str(sb, it->rider);
		sb_printf(sb, ",%" PRId64 ",%.0f,%.2f,", it->t_unix_ms, it->peak_gyro_dps, it->peak_acc_g);
		sb_json_str(sb, it->obstacle);
		sb_printf(sb, ",\"%s\"]", recorder_stance_str(it->stance));
	}
	sb_printf(sb, "]}");
	free(items);
}

static void sb_ip(sb_t *sb, const char *key, esp_netif_t *netif)
{
	esp_netif_ip_info_t ip = { 0 };
	if (netif == NULL || esp_netif_get_ip_info(netif, &ip) != ESP_OK)
	{
		memset(&ip, 0, sizeof(ip));
	}
	sb_printf(sb, ",\"%s\":\"" IPSTR "\"", key, IP2STR(&ip.ip));
}

static void build_info(sb_t *sb)
{
	const esp_app_desc_t *app = esp_app_get_description();
	esp_chip_info_t chip;
	esp_chip_info(&chip);
	recorder_status_t st;
	recorder_get_status(&st);
	imu_stats_t imu;
	imu_get_stats(&imu);
	imu_calibration_t cal;
	imu_get_calibration(&cal);
	imu_thresholds_t thr;
	imu_get_thresholds(&thr);

	sb_printf(sb, "{\"t\":\"info\",\"fw\":");
	sb_json_str(sb, app->version);
	sb_printf(sb, ",\"build\":\"%s %s\",\"idf\":\"%s\",\"chip\":\"%s rev %d.%d, %d cores\",\"uptime_s\":%" PRId64,
			  app->date, app->time, esp_get_idf_version(), CONFIG_IDF_TARGET, chip.revision / 100, chip.revision % 100, chip.cores,
			  esp_timer_get_time() / 1000000);
	sb_printf(sb, ",\"wifi_connected\":%s", wifi_app_is_connected() ? "true" : "false");
	sb_ip(sb, "sta_ip", esp_netif_sta);
	sb_ip(sb, "ap_ip", esp_netif_ap);
	sb_printf(sb, ",\"ap_ssid\":\"%s\",\"hostname\":\"%s.local\"", WIFI_AP_SSID, CONFIG_SKATESENSE_MDNS_HOSTNAME);
	sb_printf(sb, ",\"heap_internal_free\":%u,\"heap_internal_min\":%u,\"heap_internal_largest\":%u"
				  ",\"psram_free\":%u,\"psram_total\":%u,\"fs_total\":%u,\"fs_used\":%u,\"file_bytes\":%u",
			  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
			  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
			  (unsigned)heap_caps_get_total_size(MALLOC_CAP_SPIRAM),
			  (unsigned)st.fs_total_bytes, (unsigned)st.fs_used_bytes, (unsigned)st.file_bytes);
	sb_printf(sb, ",\"imu\":{\"model\":\"%s\",\"present\":%s,\"who_am_i\":\"0x%02x\",\"samples\":%" PRIu32 ",\"fifo_overflows\":%" PRIu32
				  ",\"i2c_errors\":%" PRIu32 ",\"triggers\":%" PRIu32 ",\"triggers_ignored\":%" PRIu32
				  ",\"captures\":%" PRIu32 ",\"capture_drops\":%" PRIu32 ",\"live_drops\":%" PRIu32
				  ",\"pins\":\"SDA %d, SCL %d, INT %d\"}",
			  IMU_SENSOR_NAME, imu.present ? "true" : "false", imu.who_am_i, imu.samples, imu.fifo_overflows, imu.i2c_errors,
			  imu.triggers, imu.triggers_ignored, imu.captures, imu.capture_drops, imu.live_drops,
			  CONFIG_IMU_I2C_SDA_GPIO, CONFIG_IMU_I2C_SCL_GPIO, CONFIG_IMU_INT_GPIO);
	sb_printf(sb, ",\"calib\":{\"valid\":%s,\"mount\":\"%s\",\"acc_off\":[%d,%d,%d],\"gyro_off\":[%d,%d,%d]}",
			  cal.valid ? "true" : "false", imu_up_axis_str(cal.up_axis),
			  cal.acc_offset[0], cal.acc_offset[1], cal.acc_offset[2],
			  cal.gyro_offset[0], cal.gyro_offset[1], cal.gyro_offset[2]);
	sb_printf(sb, ",\"thr\":{\"gyro_dps\":%.0f,\"acc_g\":%.2f,\"hold_ms\":%u}}", thr.gyro_dps, thr.acc_g, thr.hold_ms);
}

// ---------------------------------------------------------------------------
// WebSocket
// ---------------------------------------------------------------------------

static esp_err_t ws_reply(httpd_req_t *req, const sb_t *sb)
{
	if (sb->oom)
	{
		ESP_LOGE(TAG, "Out of memory building a WebSocket reply");
		return ESP_ERR_NO_MEM;
	}
	httpd_ws_frame_t frame = {
		.final = true,
		.type = HTTPD_WS_TYPE_TEXT,
		.payload = (uint8_t *)sb->buf,
		.len = sb->len,
	};
	return httpd_ws_send_frame(req, &frame);
}

static esp_err_t ws_reply_error(httpd_req_t *req, const char *msg)
{
	sb_t sb;
	if (!sb_init(&sb, 128))
	{
		return ESP_ERR_NO_MEM;
	}
	sb_printf(&sb, "{\"t\":\"error\",\"msg\":");
	sb_json_str(&sb, msg);
	sb_printf(&sb, "}");
	esp_err_t err = ws_reply(req, &sb);
	sb_free(&sb);
	return err;
}

static bool get_name(const cJSON *obj, const char *key, label_name_t out)
{
	const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
	if (!cJSON_IsString(it) || it->valuestring == NULL || strlen(it->valuestring) >= LABEL_NAME_MAX)
	{
		return false;
	}
	strcpy(out, it->valuestring);
	return true;
}

/** Copies a UTF-8 string, never splitting a multi-byte sequence. */
static void copy_utf8(char *dst, size_t cap, const char *src)
{
	size_t o = 0;
	const unsigned char *p = (const unsigned char *)src;
	while (*p != '\0')
	{
		size_t n = 1;
		if (*p >= 0xF0) n = 4;
		else if (*p >= 0xE0) n = 3;
		else if (*p >= 0xC0) n = 2;
		if (o + n >= cap)
		{
			break;
		}
		for (size_t i = 0; i < n; i++)
		{
			if (p[i] == '\0')
			{
				dst[o] = '\0';
				return;
			}
			dst[o + i] = (char)((p[i] < 0x20) ? ' ' : p[i]);
		}
		o += n;
		p += n;
	}
	dst[o] = '\0';
}

/** Translates a browser command into a recorder command. @return error text or NULL. */
static const char *parse_recorder_cmd(const char *name, const cJSON *msg, recorder_cmd_t *cmd)
{
	memset(cmd, 0, sizeof(*cmd));

	if (strcmp(name, "session_start") == 0)
	{
		cmd->type = REC_CMD_SESSION_START;
		const cJSON *rider = cJSON_GetObjectItemCaseSensitive(msg, "rider");
		copy_utf8(cmd->session.rider, sizeof(cmd->session.rider),
				  (cJSON_IsString(rider) && rider->valuestring != NULL) ? rider->valuestring : "");
		if (!get_name(msg, "trick", cmd->session.trick))
		{
			return "session_start needs a trick";
		}
		// obstacle is optional (older pages): default to the first one.
		if (!get_name(msg, "obstacle", cmd->session.obstacle))
		{
			labels_first(LABEL_CAT_OBSTACLE, cmd->session.obstacle);
		}
		// stance is optional too (older pages): regular.
		const cJSON *stance = cJSON_GetObjectItemCaseSensitive(msg, "stance");
		if (stance != NULL && !recorder_stance_parse(cJSON_IsString(stance) ? stance->valuestring : NULL,
													 &cmd->session.stance))
		{
			return "stance must be regular or goofy";
		}
		const cJSON *ms = cJSON_GetObjectItemCaseSensitive(msg, "unix_ms");
		cmd->session.browser_unix_ms = cJSON_IsNumber(ms) ? (int64_t)ms->valuedouble : 0;
		return NULL;
	}
	if (strcmp(name, "session_stop") == 0) { cmd->type = REC_CMD_SESSION_STOP; return NULL; }
	if (strcmp(name, "skip") == 0)         { cmd->type = REC_CMD_SKIP; return NULL; }
	if (strcmp(name, "undo") == 0)         { cmd->type = REC_CMD_UNDO_LAST; return NULL; }
	if (strcmp(name, "calibrate") == 0)    { cmd->type = REC_CMD_CALIBRATE; return NULL; }
	if (strcmp(name, "compact") == 0)      { cmd->type = REC_CMD_COMPACT; return NULL; }
	if (strcmp(name, "clear_all") == 0)    { cmd->type = REC_CMD_CLEAR_ALL; return NULL; }
	if (strcmp(name, "test_stop") == 0)      { cmd->type = REC_CMD_TEST_STOP; return NULL; }
	if (strcmp(name, "test_log_clear") == 0) { cmd->type = REC_CMD_TEST_LOG_CLEAR; return NULL; }
	if (strcmp(name, "test_save") == 0)      { cmd->type = REC_CMD_TEST_SAVE; return NULL; }
	if (strcmp(name, "test_clear") == 0)     { cmd->type = REC_CMD_TEST_CLEAR; return NULL; }
	if (strcmp(name, "test_set_gate") == 0)
	{
		cmd->type = REC_CMD_TEST_SET_GATE;
		const cJSON *a = cJSON_GetObjectItemCaseSensitive(msg, "min_acc_g");
		const cJSON *g = cJSON_GetObjectItemCaseSensitive(msg, "min_gyro_dps");
		if (!cJSON_IsNumber(a) || !cJSON_IsNumber(g))
		{
			return "test_set_gate needs min_acc_g and min_gyro_dps";
		}
		cmd->gate.min_acc_g = (float)a->valuedouble;
		cmd->gate.min_gyro_dps = (float)g->valuedouble;
		return NULL;
	}
	if (strcmp(name, "test_start") == 0 || strcmp(name, "test_expect") == 0)
	{
		const bool start = (name[5] == 's');
		cmd->type = start ? REC_CMD_TEST_START : REC_CMD_TEST_EXPECT;
		// expected: a model label, or "" / missing = not specified
		const cJSON *exp = cJSON_GetObjectItemCaseSensitive(msg, "expected");
		if (cJSON_IsString(exp) && exp->valuestring != NULL && exp->valuestring[0] != '\0' &&
			!get_name(msg, "expected", cmd->test.expected))
		{
			return "expected trick name too long";
		}
		if (!start)
		{
			return NULL;
		}
		const cJSON *rider = cJSON_GetObjectItemCaseSensitive(msg, "rider");
		copy_utf8(cmd->test.rider, sizeof(cmd->test.rider),
				  (cJSON_IsString(rider) && rider->valuestring != NULL) ? rider->valuestring : "");
		const cJSON *stance = cJSON_GetObjectItemCaseSensitive(msg, "stance");
		if (stance != NULL && !recorder_stance_parse(cJSON_IsString(stance) ? stance->valuestring : NULL,
													 &cmd->test.stance))
		{
			return "stance must be regular or goofy";
		}
		const cJSON *ms = cJSON_GetObjectItemCaseSensitive(msg, "unix_ms");
		cmd->test.browser_unix_ms = cJSON_IsNumber(ms) ? (int64_t)ms->valuedouble : 0;
		return NULL;
	}
	if (strcmp(name, "select_trick") == 0)
	{
		cmd->type = REC_CMD_SELECT_TRICK;
		return get_name(msg, "trick", cmd->name) ? NULL : "select_trick needs trick";
	}
	if (strcmp(name, "label") == 0)
	{
		cmd->type = REC_CMD_LABEL;
		if (!get_name(msg, "quality", cmd->trim_label.quality))
		{
			return "label needs quality";
		}
		// trim_start/trim_end are optional, in preview-chart units (indices
		// into the decimated "capture"/"sample_data" d[] the browser drew
		// the trim handles over); scale back up to full-rate capture indices.
		const cJSON *ts = cJSON_GetObjectItemCaseSensitive(msg, "trim_start");
		const cJSON *te = cJSON_GetObjectItemCaseSensitive(msg, "trim_end");
		if (cJSON_IsNumber(ts) && cJSON_IsNumber(te))
		{
			if (ts->valuedouble < 0 || te->valuedouble <= ts->valuedouble || te->valuedouble > PREVIEW_MAX_POINTS)
			{
				return "invalid trim range";
			}
			cmd->trim_label.trim_start = (uint16_t)(ts->valuedouble * PREVIEW_DECIM);
			cmd->trim_label.trim_end = (uint16_t)(te->valuedouble * PREVIEW_DECIM);
		}
		return NULL;
	}
	if (strcmp(name, "delete") == 0)
	{
		cmd->type = REC_CMD_DELETE;
		const cJSON *id = cJSON_GetObjectItemCaseSensitive(msg, "id");
		if (!cJSON_IsNumber(id) || id->valuedouble < 1 || id->valuedouble > UINT32_MAX)
		{
			return "delete needs id";
		}
		cmd->id = (uint32_t)id->valuedouble;
		return NULL;
	}
	if (strcmp(name, "set_thresholds") == 0)
	{
		cmd->type = REC_CMD_SET_THRESHOLDS;
		const cJSON *g = cJSON_GetObjectItemCaseSensitive(msg, "gyro_dps");
		const cJSON *a = cJSON_GetObjectItemCaseSensitive(msg, "acc_g");
		if (!cJSON_IsNumber(g) || !cJSON_IsNumber(a))
		{
			return "set_thresholds needs gyro_dps and acc_g";
		}
		cmd->thresholds.gyro_dps = (float)g->valuedouble;
		cmd->thresholds.acc_g = (float)a->valuedouble;
		// hold_ms is optional: keep the current value when omitted.
		const cJSON *h = cJSON_GetObjectItemCaseSensitive(msg, "hold_ms");
		imu_thresholds_t cur;
		imu_get_thresholds(&cur);
		if (cJSON_IsNumber(h) && (h->valuedouble < 0 || h->valuedouble > IMU_HOLD_MAX_MS))
		{
			return "hold_ms out of range";
		}
		cmd->thresholds.hold_ms = cJSON_IsNumber(h) ? (uint16_t)h->valuedouble : cur.hold_ms;
		return NULL;
	}
	if (strncmp(name, "label_", 6) == 0)
	{
		const char *op = name + 6;
		if (strcmp(op, "add") == 0) cmd->type = REC_CMD_LABEL_ADD;
		else if (strcmp(op, "remove") == 0) cmd->type = REC_CMD_LABEL_REMOVE;
		else if (strcmp(op, "reorder") == 0) cmd->type = REC_CMD_LABEL_REORDER;
		else if (strcmp(op, "reset") == 0) cmd->type = REC_CMD_LABEL_RESET;
		else return "unknown label command";

		const cJSON *cat = cJSON_GetObjectItemCaseSensitive(msg, "cat");
		const int c = cJSON_IsString(cat) ? labels_cat_parse(cat->valuestring) : -1;
		if (c < 0)
		{
			return "unknown label category";
		}
		cmd->label.cat = (label_cat_t)c;
		if (cmd->type == REC_CMD_LABEL_REORDER)
		{
			const cJSON *names = cJSON_GetObjectItemCaseSensitive(msg, "names");
			const int n = cJSON_IsArray(names) ? cJSON_GetArraySize(names) : 0;
			if (n < 1 || n > LABELS_MAX_PER_CAT)
			{
				return "label_reorder needs names[]";
			}
			label_name_t *order = heap_caps_calloc((size_t)n, sizeof(label_name_t), APP_BIG_BUF_CAPS);
			if (order == NULL)
			{
				return "out of memory";
			}
			int i = 0;
			const cJSON *it;
			cJSON_ArrayForEach(it, names)
			{
				if (!cJSON_IsString(it) || it->valuestring == NULL || strlen(it->valuestring) >= LABEL_NAME_MAX)
				{
					heap_caps_free(order);
					return "bad name in label_reorder";
				}
				strcpy(order[i++], it->valuestring);
			}
			cmd->label.order = order;	// freed by recorder_task (or below if the post fails)
			cmd->label.count = (uint8_t)n;
			return NULL;
		}
		if (cmd->type != REC_CMD_LABEL_RESET && !get_name(msg, "name", cmd->label.name))
		{
			return "label name missing or too long";
		}
		return NULL;
	}
	return "unknown command";
}

static esp_err_t send_built(httpd_req_t *req, void (*build)(sb_t *), size_t initial)
{
	sb_t sb;
	if (!sb_init(&sb, initial))
	{
		return ESP_ERR_NO_MEM;
	}
	build(&sb);
	esp_err_t err = ws_reply(req, &sb);
	sb_free(&sb);
	return err;
}

static esp_err_t send_capture(httpd_req_t *req)
{
	sb_t sb;
	if (!sb_init(&sb, 12 * 1024))		// ~9 KB for 250 rows (PSRAM)
	{
		return ESP_ERR_NO_MEM;
	}
	esp_err_t err = ESP_OK;
	if (build_capture(&sb))
	{
		err = ws_reply(req, &sb);
	}
	sb_free(&sb);
	return err;
}

static esp_err_t send_test_capture(httpd_req_t *req)
{
	sb_t sb;
	if (!sb_init(&sb, 12 * 1024))
	{
		return ESP_ERR_NO_MEM;
	}
	esp_err_t err = ESP_OK;
	if (build_test_capture(&sb))
	{
		err = ws_reply(req, &sb);
	}
	sb_free(&sb);
	return err;
}

static esp_err_t ws_handle_message(httpd_req_t *req, const char *text)
{
	cJSON *msg = cJSON_Parse(text);
	const cJSON *cmd_j = (msg != NULL) ? cJSON_GetObjectItemCaseSensitive(msg, "cmd") : NULL;
	if (!cJSON_IsString(cmd_j) || cmd_j->valuestring == NULL)
	{
		cJSON_Delete(msg);
		return ws_reply_error(req, "expected {\"cmd\":...}");
	}
	const char *name = cmd_j->valuestring;
	esp_err_t err = ESP_OK;

	if (strcmp(name, "hello") == 0)
	{
		err = send_built(req, build_hello, 1024);
		if (err == ESP_OK) err = send_built(req, build_state, 1024);
		if (err == ESP_OK) err = send_capture(req);	// a capture taken while this phone was offline
	}
	else if (strcmp(name, "get_state") == 0)   err = send_built(req, build_state, 1024);
	else if (strcmp(name, "get_labels") == 0)  err = send_built(req, build_labels, 512);
	else if (strcmp(name, "get_samples") == 0) err = send_built(req, build_samples, 4096);
	else if (strcmp(name, "get_info") == 0)    err = send_built(req, build_info, 1024);
	else if (strcmp(name, "get_capture") == 0) err = send_capture(req);
	else if (strcmp(name, "get_test") == 0)
	{
		err = send_built(req, build_test, 4096);
		if (err == ESP_OK) err = send_test_capture(req);
	}
	else if (strcmp(name, "get_sample_data") == 0)
	{
		const cJSON *id_j = cJSON_GetObjectItemCaseSensitive(msg, "id");
		if (!cJSON_IsNumber(id_j) || id_j->valuedouble < 1 || id_j->valuedouble > UINT32_MAX)
		{
			err = ws_reply_error(req, "get_sample_data needs id");
		}
		else
		{
			sb_t sb;
			if (!sb_init(&sb, 12 * 1024))
			{
				err = ESP_ERR_NO_MEM;
			}
			else
			{
				if (build_sample_data(&sb, (uint32_t)id_j->valuedouble)) err = ws_reply(req, &sb);
				else err = ws_reply_error(req, "sample not found");
				sb_free(&sb);
			}
		}
	}
	else
	{
		recorder_cmd_t cmd;
		const char *problem = parse_recorder_cmd(name, msg, &cmd);
		if (problem != NULL)
		{
			err = ws_reply_error(req, problem);
		}
		else if (recorder_post(&cmd, pdMS_TO_TICKS(POST_TIMEOUT_MS)) != ESP_OK)
		{
			if (cmd.type == REC_CMD_LABEL_REORDER)
			{
				heap_caps_free(cmd.label.order);	// not handed over
			}
			err = ws_reply_error(req, "Device busy, try again");
		}
		// Results arrive as "state" broadcasts (notice field).
	}
	cJSON_Delete(msg);
	return err;
}

static esp_err_t ws_handler(httpd_req_t *req)
{
	if (req->method == HTTP_GET)
	{
		ESP_LOGI(TAG, "WebSocket client connected (fd %d)", httpd_req_to_sockfd(req));
		return ESP_OK;
	}

	httpd_ws_frame_t frame = { 0 };
	esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);	// length only
	if (err != ESP_OK)
	{
		return err;
	}
	if (frame.type != HTTPD_WS_TYPE_TEXT || frame.len == 0)
	{
		return ESP_OK;
	}
	if (frame.len > WS_MAX_RX_LEN)
	{
		ESP_LOGW(TAG, "WebSocket message too long (%u bytes)", (unsigned)frame.len);
		return ESP_FAIL;	// closes the connection; the browser reconnects
	}
	uint8_t buf[WS_MAX_RX_LEN + 1];
	frame.payload = buf;
	err = httpd_ws_recv_frame(req, &frame, frame.len);
	if (err != ESP_OK)
	{
		return err;
	}
	buf[frame.len] = '\0';
	return ws_handle_message(req, (const char *)buf);
}

// ---------------------------------------------------------------------------
// Broadcaster
// ---------------------------------------------------------------------------

static size_t ws_clients(httpd_handle_t hd, int *fds)
{
	size_t n = WS_MAX_CLIENTS;
	int all[WS_MAX_CLIENTS];
	if (httpd_get_client_list(hd, &n, all) != ESP_OK)
	{
		return 0;
	}
	size_t ws = 0;
	for (size_t i = 0; i < n; i++)
	{
		if (httpd_ws_get_fd_info(hd, all[i]) == HTTPD_WS_CLIENT_WEBSOCKET)
		{
			fds[ws++] = all[i];
		}
	}
	return ws;
}

static void broadcast(httpd_handle_t hd, const int *fds, size_t n, const sb_t *sb)
{
	if (sb->oom || sb->len == 0)
	{
		return;
	}
	for (size_t i = 0; i < n; i++)
	{
		httpd_ws_frame_t frame = {
			.final = true,
			.type = HTTPD_WS_TYPE_TEXT,
			.payload = (uint8_t *)sb->buf,
			.len = sb->len,
		};
		// Synchronous: queued to the httpd task, returns when sent.
		if (httpd_ws_send_data(hd, fds[i], &frame) != ESP_OK)
		{
			ESP_LOGI(TAG, "WebSocket send to fd %d failed - closing it", fds[i]);
			httpd_sess_trigger_close(hd, fds[i]);
		}
	}
}

static void recorder_event_cb(uint32_t events, void *ctx)
{
	xTaskNotify((TaskHandle_t)ctx, events, eSetBits);
}

static void bcast_task(void *arg)
{
	httpd_handle_t hd = (httpd_handle_t)arg;
	imu_sample_t live[LIVE_BUF_SAMPLES];
	size_t n_live = 0;
	int64_t live_first_us = 0;
	int64_t last_state_us = 0;
	int fds[WS_MAX_CLIENTS];
	sb_t sb;

	if (!sb_init(&sb, 2048))
	{
		ESP_LOGE(TAG, "Broadcaster: out of memory");
		vTaskDelete(NULL);
		return;
	}
	ESP_LOGI(TAG, "WebSocket broadcaster started on core %d", xPortGetCoreID());

	for (;;)
	{
		imu_sample_t s;
		if (xQueueReceive(s_live_q, &s, pdMS_TO_TICKS(50)) == pdTRUE)
		{
			do
			{
				if (n_live == 0)
				{
					live_first_us = esp_timer_get_time();
				}
				if (n_live == LIVE_BUF_SAMPLES)	// broadcaster fell behind: keep the newest
				{
					memmove(&live[0], &live[1], (LIVE_BUF_SAMPLES - 1) * sizeof(live[0]));
					n_live--;
				}
				live[n_live++] = s;
			} while (xQueueReceive(s_live_q, &s, 0) == pdTRUE);
		}

		uint32_t events = 0;
		xTaskNotifyWait(0, UINT32_MAX, &events, 0);
		const int64_t now = esp_timer_get_time();

		const size_t n_fds = ws_clients(hd, fds);
		if (n_fds == 0)
		{
			n_live = 0;
			continue;
		}

		if (events & REC_EVT_LABELS)
		{
			sb.len = 0;
			build_labels(&sb);
			broadcast(hd, fds, n_fds, &sb);
		}
		if ((events & (REC_EVT_STATE | REC_EVT_DATASET | REC_EVT_LABELS)) || (now - last_state_us) > STATE_HEARTBEAT_US)
		{
			sb.len = 0;
			build_state(&sb);
			broadcast(hd, fds, n_fds, &sb);
			last_state_us = now;
		}
		if (events & REC_EVT_TEST)
		{
			sb.len = 0;
			build_test(&sb);
			broadcast(hd, fds, n_fds, &sb);
			sb.len = 0;
			if (build_test_capture(&sb))
			{
				broadcast(hd, fds, n_fds, &sb);
			}
		}
		if (events & REC_EVT_CAPTURE)
		{
			sb.len = 0;
			if (build_capture(&sb))
			{
				broadcast(hd, fds, n_fds, &sb);
			}
		}
		if (n_live >= LIVE_BATCH_SAMPLES || (n_live > 0 && (now - live_first_us) > LIVE_BATCH_MAX_AGE_US))
		{
			sb.len = 0;
			sb_printf(&sb, "{\"t\":\"live\",\"d\":[");
			for (size_t i = 0; i < n_live; i++)
			{
				if (i > 0) sb_printf(&sb, ",");
				append_sample_row(&sb, &live[i]);
			}
			sb_printf(&sb, "]}");
			broadcast(hd, fds, n_fds, &sb);
			n_live = 0;
		}
		if (sb.oom)	// recover from a transient allocation failure
		{
			sb_free(&sb);
			if (!sb_init(&sb, 2048))
			{
				vTaskDelay(pdMS_TO_TICKS(1000));
			}
		}
	}
}

// ---------------------------------------------------------------------------
// Export
// ---------------------------------------------------------------------------

typedef struct {
	httpd_req_t *req;
	char *buf;
	size_t len;
	bool failed;
} chunk_out_t;

static void out_flush(chunk_out_t *o)
{
	if (!o->failed && o->len > 0 && httpd_resp_send_chunk(o->req, o->buf, (ssize_t)o->len) != ESP_OK)
	{
		o->failed = true;
	}
	o->len = 0;
}

static void out_write(chunk_out_t *o, const char *data, size_t len)
{
	while (len > 0 && !o->failed)
	{
		size_t n = EXPORT_CHUNK_SIZE - o->len;
		if (n > len) n = len;
		memcpy(o->buf + o->len, data, n);
		o->len += n;
		data += n;
		len -= n;
		if (o->len == EXPORT_CHUNK_SIZE)
		{
			out_flush(o);
		}
	}
}

static void out_printf(chunk_out_t *o, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void out_printf(chunk_out_t *o, const char *fmt, ...)
{
	char tmp[256];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
	va_end(ap);
	if (n > 0)
	{
		out_write(o, tmp, ((size_t)n < sizeof(tmp)) ? (size_t)n : sizeof(tmp) - 1);
	}
}

/**
 * Writes one record as {meta..., "data":[[...],...]}: the stored metadata
 * object without its closing brace, then the samples as JSON arrays.
 * @return false if the metadata is malformed.
 */
static bool export_record(chunk_out_t *o, const char *meta, const uint8_t *raw, size_t bytes, bool first)
{
	size_t meta_len = strlen(meta);
	if (meta_len < 2 || meta[0] != '{' || meta[meta_len - 1] != '}' || (bytes % sizeof(imu_sample_t)) != 0)
	{
		return false;
	}
	if (!first) out_write(o, ",", 1);
	out_write(o, meta, meta_len - 1);
	out_write(o, ",\"data\":[", 9);
	const size_t n = bytes / sizeof(imu_sample_t);
	for (size_t i = 0; i < n; i++)
	{
		int16_t v[IMU_AXES];
		memcpy(v, raw + i * sizeof(imu_sample_t), sizeof(v));	// little-endian int16, as stored
		out_printf(o, "%s[%d,%d,%d,%d,%d,%d]", i > 0 ? "," : "", v[0], v[1], v[2], v[3], v[4], v[5]);
	}
	out_write(o, "]}", 2);
	return true;
}

static esp_err_t export_handler(httpd_req_t *req)
{
	recorder_export_entry_t *entries = NULL;
	size_t n = 0;
	char *meta = heap_caps_malloc(REC_META_MAX + 1, APP_BIG_BUF_CAPS);
	uint8_t *raw = heap_caps_malloc(REC_DATA_MAX, APP_BIG_BUF_CAPS);
	char *chunk = heap_caps_malloc(EXPORT_CHUNK_SIZE, APP_BIG_BUF_CAPS);
	if (meta == NULL || raw == NULL || chunk == NULL || recorder_export_snapshot(&entries, &n) != ESP_OK)
	{
		heap_caps_free(meta);
		heap_caps_free(raw);
		heap_caps_free(chunk);
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
		return ESP_FAIL;
	}
	ESP_LOGI(TAG, "Export of %u samples started", (unsigned)n);
	const int64_t t0 = esp_timer_get_time();

	httpd_resp_set_type(req, "application/json");
	httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"skatesense-dataset.json\"");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");

	const esp_app_desc_t *app = esp_app_get_description();
	imu_calibration_t cal;
	imu_get_calibration(&cal);
	chunk_out_t o = { .req = req, .buf = chunk };

	out_printf(&o, "{\"version\":1,\"fw\":\"%s\",\"sample_rate_hz\":%d,"
				   "\"axes\":[\"accX\",\"accY\",\"accZ\",\"gyrX\",\"gyrY\",\"gyrZ\"],",
			   app->version, IMU_SAMPLE_RATE_HZ);
	out_printf(&o, "\"imu_model\":\"%s\",", IMU_SENSOR_NAME);
	out_printf(&o, "\"acc_scale_to_ms2\":%.12g,\"gyro_scale_to_dps\":%.12g,\"acc_range_g\":%d,\"gyro_range_dps\":%d,",
			   IMU_ACC_SCALE_TO_MS2, IMU_GYRO_SCALE_TO_DPS, IMU_ACC_RANGE_G, IMU_GYRO_RANGE_DPS);
	out_printf(&o, "\"window\":{\"pre_samples\":%d,\"post_samples\":%d},", IMU_CAPTURE_PRE, IMU_CAPTURE_POST);
	out_printf(&o, "\"calibration\":{\"offsets_applied\":true,\"valid\":%s,\"mount\":\"%s\","
				   "\"acc_offset\":[%d,%d,%d],\"gyro_offset\":[%d,%d,%d]},",
			   cal.valid ? "true" : "false", imu_up_axis_str(cal.up_axis),
			   cal.acc_offset[0], cal.acc_offset[1], cal.acc_offset[2],
			   cal.gyro_offset[0], cal.gyro_offset[1], cal.gyro_offset[2]);
	{
		sb_t sb;
		if (sb_init(&sb, 512))
		{
			sb_labels_obj(&sb);
			if (!sb.oom)
			{
				out_write(&o, "\"labels\":", 9);
				out_write(&o, sb.buf, sb.len);
				out_write(&o, ",", 1);
			}
			sb_free(&sb);
		}
	}
	out_write(&o, "\"samples\":[", 11);

	size_t written = 0, skipped = 0;
	for (size_t i = 0; i < n && !o.failed; i++)
	{
		size_t bytes = 0;
		if (recorder_read_record(&entries[i], meta, REC_META_MAX + 1, raw, REC_DATA_MAX, &bytes) != ESP_OK ||
			!export_record(&o, meta, raw, bytes, written == 0))
		{
			skipped++;
			continue;
		}
		written++;
	}
	out_write(&o, "]}", 2);
	out_flush(&o);
	if (!o.failed)
	{
		httpd_resp_send_chunk(req, NULL, 0);
	}

	free(entries);
	heap_caps_free(meta);
	heap_caps_free(raw);
	heap_caps_free(chunk);

	if (o.failed)
	{
		ESP_LOGW(TAG, "Export aborted by the client after %u samples", (unsigned)written);
		return ESP_FAIL;
	}
	ESP_LOGI(TAG, "Export done: %u samples (%u skipped) in %lld ms", (unsigned)written, (unsigned)skipped,
			(long long)((esp_timer_get_time() - t0) / 1000));
	return ESP_OK;
}

// ---------------------------------------------------------------------------
// Test log download
// ---------------------------------------------------------------------------

static esp_err_t test_log_handler(httpd_req_t *req)
{
	FILE *f = fopen(recorder_test_log_path(), "r");
	if (f == NULL)
	{
		httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No test log yet - run a model test first");
		return ESP_FAIL;
	}
	char *chunk = heap_caps_malloc(EXPORT_CHUNK_SIZE, APP_BIG_BUF_CAPS);
	if (chunk == NULL)
	{
		fclose(f);
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
		return ESP_FAIL;
	}
	httpd_resp_set_type(req, "text/csv");
	httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"skatesense-test-log.csv\"");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");

	esp_err_t err = ESP_OK;
	size_t n;
	while (err == ESP_OK && (n = fread(chunk, 1, EXPORT_CHUNK_SIZE, f)) > 0)
	{
		err = httpd_resp_send_chunk(req, chunk, (ssize_t)n);
	}
	fclose(f);
	heap_caps_free(chunk);
	if (err != ESP_OK)
	{
		ESP_LOGW(TAG, "Test log download aborted by the client");
		return ESP_FAIL;
	}
	return httpd_resp_send_chunk(req, NULL, 0);
}

// ---------------------------------------------------------------------------
// Restart
// ---------------------------------------------------------------------------

static void restart_cb(void *arg)
{
	ESP_LOGI(TAG, "Restarting on request from the web app");
	esp_restart();
}

static esp_err_t restart_handler(httpd_req_t *req)
{
	if (s_restart_timer == NULL)
	{
		const esp_timer_create_args_t args = {
			.callback = restart_cb,
			.dispatch_method = ESP_TIMER_TASK,
			.name = "restart",
		};
		if (esp_timer_create(&args, &s_restart_timer) != ESP_OK)
		{
			httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Timer error");
			return ESP_FAIL;
		}
	}
	esp_timer_stop(s_restart_timer);	// no-op unless already armed
	esp_err_t err = esp_timer_start_once(s_restart_timer, RESTART_DELAY_US);
	if (err != ESP_OK)
	{
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Timer error");
		return ESP_FAIL;
	}
	httpd_resp_set_type(req, "application/json");
	return httpd_resp_sendstr(req, "{\"status\":\"restarting\"}");
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

esp_err_t skate_api_init(QueueHandle_t live_q)
{
	if (live_q == NULL)
	{
		return ESP_ERR_INVALID_ARG;
	}
	s_live_q = live_q;
	return ESP_OK;
}

void skate_api_register(httpd_handle_t server)
{
	const httpd_uri_t ws = {
		.uri = "/ws",
		.method = HTTP_GET,
		.handler = ws_handler,
		.is_websocket = true,
	};
	const httpd_uri_t export_uri = {
		.uri = "/api/export",
		.method = HTTP_GET,
		.handler = export_handler,
	};
	const httpd_uri_t restart = {
		.uri = "/api/system/restart",
		.method = HTTP_POST,
		.handler = restart_handler,
	};
	const httpd_uri_t test_log = {
		.uri = "/api/test_log",
		.method = HTTP_GET,
		.handler = test_log_handler,
	};
	const httpd_uri_t *uris[] = { &ws, &export_uri, &restart, &test_log };
	_Static_assert(sizeof(uris) / sizeof(uris[0]) == SKATE_API_URI_HANDLERS, "update SKATE_API_URI_HANDLERS");
	for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++)
	{
		esp_err_t err = httpd_register_uri_handler(server, uris[i]);
		if (err != ESP_OK)
		{
			ESP_LOGE(TAG, "Registering %s failed: %s", uris[i]->uri, esp_err_to_name(err));
		}
	}

	if (s_bcast_task == NULL)
	{
		if (s_live_q == NULL)
		{
			ESP_LOGE(TAG, "skate_api_init() was not called - no live data");
			return;
		}
		if (xTaskCreatePinnedToCore(bcast_task, "ws_bcast", WS_BCAST_TASK_STACK_SIZE, server,
									WS_BCAST_TASK_PRIORITY, &s_bcast_task, WS_BCAST_TASK_CORE_ID) != pdPASS)
		{
			ESP_LOGE(TAG, "Could not start the WebSocket broadcaster");
			return;
		}
		recorder_set_event_cb(recorder_event_cb, s_bcast_task);
	}
}
