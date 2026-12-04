/*
 * tasks_common.h
 *
 * Single place for every application task's stack size, priority and core
 * affinity, plus the inter-task queue depths. Originally part of the
 * voice-assistant `server` component (Wi-Fi / HTTP tasks); moved into
 * app_common so the IMU and recorder modules can share it without
 * depending on the server.
 *
 * Core layout (classic ESP32, dual core):
 *  - core 0 (PRO_CPU): Wi-Fi driver, lwIP, HTTP server, WebSocket
 *    broadcaster, recorder (flash I/O) - everything that may block.
 *  - core 1 (APP_CPU): imu_task only, at the highest application priority,
 *    so sampling never waits for networking or storage.
 * On a single-core target (ESP32-C3) everything runs on core 0; imu_task
 * still has the highest application priority, and the MPU FIFO (425 ms at
 * 200 Hz) absorbs the time Wi-Fi spends above it.
 *
 * For reference, IDF system tasks: esp_timer 22, Wi-Fi 23 and lwIP tcpip 18
 * (both core 0), IPC 24. configMAX_PRIORITIES is 25.
 *
 * Stacks are in bytes (ESP-IDF FreeRTOS convention) and are allocated from
 * internal RAM.
 */

#ifndef APP_COMMON_TASKS_COMMON_H_
#define APP_COMMON_TASKS_COMMON_H_

#include "sdkconfig.h"

// WiFi application task (components/server/wifi_app.c)
#define WIFI_APP_TASK_STACK_SIZE			4096
#define WIFI_APP_TASK_PRIORITY				5
#define WIFI_APP_TASK_CORE_ID				0

// HTTP Server task (esp_http_server's httpd task: page, OTA, /ws handler, export)
#define HTTP_SERVER_TASK_STACK_SIZE			8192
#define HTTP_SERVER_TASK_PRIORITY			4
#define HTTP_SERVER_TASK_CORE_ID			0

// HTTP Server Monitor task (OTA status messages)
#define HTTP_SERVER_MONITOR_STACK_SIZE		3072
#define HTTP_SERVER_MONITOR_PRIORITY		3
#define HTTP_SERVER_MONITOR_CORE_ID			0

// IMU task (components/imu): drains the MPU6050 FIFO on data-ready, trigger
// detection, capture assembly. Producer of the capture and live queues.
#define IMU_TASK_STACK_SIZE					4096
#define IMU_TASK_PRIORITY					12
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
#define IMU_TASK_CORE_ID					1
#else
#define IMU_TASK_CORE_ID					0
#endif

// Recorder task (components/recorder): dataset owner, state machine,
// LittleFS writes, NVS config. Consumer of the capture and command queues.
// Also runs the trick classifier in model test mode (Edge Impulse DSP + NN,
// the first inference logs the stack high-water mark).
#define RECORDER_TASK_STACK_SIZE			8192
#define RECORDER_TASK_PRIORITY				6
#define RECORDER_TASK_CORE_ID				0

// WebSocket broadcaster (components/server/skate_api.c): live chart frames
// and recorder state/capture events to every connected browser.
#define WS_BCAST_TASK_STACK_SIZE			6144	// float-heavy vsnprintf JSON building
#define WS_BCAST_TASK_PRIORITY				4
#define WS_BCAST_TASK_CORE_ID				0

// app_main: CONFIG_ESP_MAIN_TASK_STACK_SIZE = 8192 (sdkconfig.defaults), because
// recorder_init() rebuilds the dataset index from LittleFS (stdio + cJSON)
// and may compact the file before the other tasks start.

// Queue depths
#define CAPTURE_QUEUE_LEN					2	// capture_t* (only one can be pending a label anyway)
#define LIVE_QUEUE_LEN						32	// imu_sample_t, 25 Hz -> ~1.3 s of slack, dropped when full
#define RECORDER_CMD_QUEUE_LEN				8	// recorder_cmd_t from HTTP/WS handlers

#endif /* APP_COMMON_TASKS_COMMON_H_ */
