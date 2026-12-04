/*
 * skate_api.h
 *
 * SkateSense HTTP/WebSocket API, registered on the reused HTTP server:
 *
 *   GET  /ws                   WebSocket, JSON text frames (protocol below)
 *   GET  /api/export           dataset as one JSON document (chunked)
 *   GET  /api/test_log         model test log (CSV, one row per classified capture)
 *   POST /api/system/restart   reboot (e.g. after saving new Wi-Fi credentials)
 *
 * WebSocket protocol - browser -> device: {"cmd": "...", ...}
 *   hello | get_state | get_samples | get_info | get_capture
 *   session_start {rider, stance ("regular" | "goofy"), trick, obstacle, unix_ms} | session_stop
 *   select_trick {trick} | label {quality} | skip | undo | delete {id}
 *   set_thresholds {gyro_dps, acc_g, hold_ms} | calibrate | compact | clear_all
 *   label_add {cat, name} | label_remove {cat, name} | label_reorder {cat, names[]} | label_reset {cat}
 *   (cat = "trick" | "quality" | "obstacle")
 *   get_test | test_start {rider, stance, expected, unix_ms} | test_stop
 *   test_expect {expected}   (expected = a model label or "")
 *   test_save (unsaved results in RAM -> flash log) | test_clear (RAM) | test_log_clear (flash)
 *   test_set_gate {min_acc_g, min_gyro_dps}  (captures weaker than this are not classified)
 *
 * device -> browser: {"t": "...", ...}
 *   hello (firmware constants + label catalog), labels, state (also every 2 s
 *   as a heartbeat; imu.mount = calibrated up axis), live (25 Hz samples,
 *   batched), capture (pending capture at 100 Hz, for the chart and the 3D
 *   replay), samples, info, error,
 *   test (latest model test results, oldest first) and test_capture (the
 *   capture of the latest result at 100 Hz) - both after every new result
 *   and on get_test; hello.model describes the on-device classifier and
 *   state.test the running test.
 *
 * Handlers never touch raw IMU data or the dataset directly: commands are
 * posted to recorder_task, reads go through the thread-safe recorder API.
 * The broadcaster task forwards the live queue and recorder events.
 */

#ifndef SERVER_SKATE_API_H_
#define SERVER_SKATE_API_H_

#include "esp_err.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define SKATE_API_URI_HANDLERS	4

/** Must be called before the HTTP server starts. @param live_q imu_sample_t queue (consumer side). */
esp_err_t skate_api_init(QueueHandle_t live_q);

/** Registers the URI handlers and starts the broadcaster (called by http_server_configure()). */
void skate_api_register(httpd_handle_t server);

#endif /* SERVER_SKATE_API_H_ */
