/*
 * skate_api.h
 *
 * SkateSense HTTP/WebSocket API, registered on the reused HTTP server:
 *
 *   GET  /ws                   WebSocket, JSON text frames (protocol below)
 *   GET  /api/export           dataset as one JSON document (chunked)
 *   POST /api/system/restart   reboot (e.g. after saving new Wi-Fi credentials)
 *
 * WebSocket protocol - browser -> device: {"cmd": "...", ...}
 *   hello | get_state | get_samples | get_info | get_capture
 *   session_start {rider, stance ("regular" | "goofy"), trick, obstacle, unix_ms} | session_stop
 *   select_trick {trick} | label {quality} | skip | undo | delete {id}
 *   set_thresholds {gyro_dps, acc_g, hold_ms} | calibrate | compact | clear_all
 *   label_add {cat, name} | label_remove {cat, name} | label_reorder {cat, names[]} | label_reset {cat}
 *   (cat = "trick" | "quality" | "obstacle")
 *
 * device -> browser: {"t": "...", ...}
 *   hello (firmware constants + label catalog), labels, state (also every 2 s
 *   as a heartbeat; imu.mount = calibrated up axis), live (25 Hz samples,
 *   batched), capture (pending capture at 100 Hz, for the chart and the 3D
 *   replay), samples, info, error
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

#define SKATE_API_URI_HANDLERS	3

/** Must be called before the HTTP server starts. @param live_q imu_sample_t queue (consumer side). */
esp_err_t skate_api_init(QueueHandle_t live_q);

/** Registers the URI handlers and starts the broadcaster (called by http_server_configure()). */
void skate_api_register(httpd_handle_t server);

#endif /* SERVER_SKATE_API_H_ */
