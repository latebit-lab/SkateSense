	/*
 * main.c - SkateSense: skateboard trick data collection for Edge Impulse.
 *
 * Wiring of the modules (task parameters in components/app_common/include/tasks_common.h):
 *
 *   imu_task ---(capture queue: capture_t*)---> recorder_task <---(cmd queue)--- HTTP/WS handlers
 *       \------(live queue, every 8th sample)----> WebSocket broadcaster <--(events)-- recorder_task
 *
 * app_main initializes NVS, the network stack and every module, then waits
 * for the first Wi-Fi STA connection to start mDNS (skatesense.local).
 */

#include <inttypes.h>
#include <stdio.h>

#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "mdns.h"
#include "sdkconfig.h"

#include "imu.h"
#include "nvs_utils.h"
#include "recorder.h"
#include "skate_api.h"
#include "tasks_common.h"
#include "wifi_app.h"

static const char TAG[] = "main";

#define NET_NOTIFY_CONNECTED	(1u << 0)

static TaskHandle_t s_main_task;

static void log_memory(const char *when)
{
	ESP_LOGI(TAG, "[%s] free internal RAM %u B (min %u, largest block %u), free PSRAM %u B of %u",
			when,
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
			(unsigned)heap_caps_get_total_size(MALLOC_CAP_SPIRAM));
}

/** Called by wifi_app from the event loop task: keep it short. */
static void on_net_status(bool connected, void *ctx)
{
	if (connected)
	{
		xTaskNotify((TaskHandle_t)ctx, NET_NOTIFY_CONNECTED, eSetBits);
	}
}

static void start_mdns(void)
{
	esp_err_t err = mdns_init();
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "mdns_init: %s", esp_err_to_name(err));
		return;
	}
	err = mdns_hostname_set(CONFIG_SKATESENSE_MDNS_HOSTNAME);
	if (err == ESP_OK)
	{
		err = mdns_instance_name_set("SkateSense");
	}
	if (err == ESP_OK)
	{
		err = mdns_service_add("SkateSense", "_http", "_tcp", 80, NULL, 0);
	}
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "mDNS setup: %s", esp_err_to_name(err));
		return;
	}
	// mDNS was started after the STA got its address: announce on it now.
	err = mdns_netif_action(esp_netif_sta, MDNS_EVENT_ENABLE_IP4 | MDNS_EVENT_ANNOUNCE_IP4);
	if (err != ESP_OK)
	{
		ESP_LOGW(TAG, "mdns_netif_action: %s", esp_err_to_name(err));
	}
	ESP_LOGI(TAG, "mDNS: http://%s.local", CONFIG_SKATESENSE_MDNS_HOSTNAME);
}

void app_main(void)
{
	const esp_app_desc_t *app = esp_app_get_description();
	esp_chip_info_t chip;
	esp_chip_info(&chip);
	ESP_LOGI(TAG, "SkateSense %s (IDF %s), %s rev %d.%d, %d cores",
			app->version, esp_get_idf_version(), CONFIG_IDF_TARGET, chip.revision / 100, chip.revision % 100, chip.cores);
	log_memory("boot");

	s_main_task = xTaskGetCurrentTaskHandle();

	// NVS (configuration only) and the TCP/IP stack; the default event loop
	// is created by wifi_app's task.
	ESP_ERROR_CHECK(nvs_init_storage());
	ESP_ERROR_CHECK(esp_netif_init());

	QueueHandle_t capture_q = xQueueCreate(CAPTURE_QUEUE_LEN, sizeof(capture_t *));
	QueueHandle_t live_q = xQueueCreate(LIVE_QUEUE_LEN, sizeof(imu_sample_t));
	if (capture_q == NULL || live_q == NULL)
	{
		ESP_LOGE(TAG, "Queue allocation failed");
		abort();
	}

	// Recorder first: it owns the dataset and gates the IMU captures.
	ESP_ERROR_CHECK(recorder_init(capture_q));

	esp_err_t err = imu_init();
	if (err != ESP_OK)
	{
		// Keep the web app reachable so the problem is visible in Settings -> Device.
		ESP_LOGE(TAG, "IMU init failed (%s) - check wiring/pins; running without sensor", esp_err_to_name(err));
	}
	else
	{
		ESP_ERROR_CHECK(imu_start(capture_q, live_q));
	}

	ESP_ERROR_CHECK(recorder_start());
	ESP_ERROR_CHECK(skate_api_init(live_q));

	// Wi-Fi (reused server component, unchanged STA logic) starts the HTTP
	// server once its task is up.
	wifi_app_register_status_cb(on_net_status, s_main_task);
	wifi_app_start();

	log_memory("started");

	bool mdns_started = false;
	for (;;)
	{
		uint32_t bits = 0;
		if (xTaskNotifyWait(0, UINT32_MAX, &bits, portMAX_DELAY) == pdTRUE && (bits & NET_NOTIFY_CONNECTED))
		{
			esp_netif_ip_info_t ip;
			if (esp_netif_get_ip_info(esp_netif_sta, &ip) == ESP_OK)
			{
				ESP_LOGI(TAG, "Connected: open http://" IPSTR " or http://%s.local",
						IP2STR(&ip.ip), CONFIG_SKATESENSE_MDNS_HOSTNAME);
			}
			if (!mdns_started)
			{
				start_mdns();
				mdns_started = true;
			}
			log_memory("connected");
		}
	}
}
