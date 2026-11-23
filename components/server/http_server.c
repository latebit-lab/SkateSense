/*
 * http_server.c
 *
 *  Created on: Oct 20, 2025
 *      Author: majorBien
 */

#include "esp_http_server.h"
#include "esp_log.h"

#include "http_server.h"
#include "tasks_common.h"
#include "wifi_app.h"
#include "freertos/idf_additions.h"
#include "sys/param.h"

#include <string.h>
#include <cJSON.h>
#include "nvs_flash.h"
#include "nvs_utils.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_heap_caps.h"
#include "wake_word.h"
#include "audio_codecs_selftest.h"
#include "audio_debug.h"
#include "audio_debug_wav.h"
#include "audio_pipeline.h"
#include "es8311.h"
#include <stdlib.h>

nvs_network_data_t network_data;
nvs_wake_word_data_t wake_word_data;

// Firmware update status
static int g_fw_update_status = OTA_UPDATE_PENDING;


// Tag used for ESP serial console messages
static const char TAG[] = "http_server";

// HTTP server task handle
static httpd_handle_t http_server_handle = NULL;

// HTTP server monitor task handle
static TaskHandle_t task_http_server_monitor = NULL;

// Queue handle used to manipulate the main queue of events
static QueueHandle_t http_server_monitor_queue_handle;

//net settings handlers
static esp_err_t settings_net_post_handler(httpd_req_t *req);
static esp_err_t settings_net_get_handler(httpd_req_t *req);
static esp_err_t settings_ip_get_handler(httpd_req_t *req);

//wake word settings handlers
static esp_err_t settings_wakeword_post_handler(httpd_req_t *req);
static esp_err_t settings_wakeword_get_handler(httpd_req_t *req);
static esp_err_t settings_ei_threshold_get_handler(httpd_req_t *req);
static esp_err_t settings_ei_threshold_post_handler(httpd_req_t *req);
static void wake_word_reset_callback(void *arg);

//debug tab handlers
static esp_err_t debug_selftest_post_handler(httpd_req_t *req);
static esp_err_t debug_record_post_handler(httpd_req_t *req);
static esp_err_t debug_record_status_get_handler(httpd_req_t *req);
static esp_err_t debug_recording_get_handler(httpd_req_t *req);
static esp_err_t debug_play_recording_post_handler(httpd_req_t *req);
static esp_err_t debug_play_wav_post_handler(httpd_req_t *req);
static esp_err_t debug_send_prompt_post_handler(httpd_req_t *req);
static esp_err_t debug_prompt_status_get_handler(httpd_req_t *req);
static esp_err_t debug_prompt_response_get_handler(httpd_req_t *req);
static esp_err_t debug_volume_get_handler(httpd_req_t *req);
static esp_err_t debug_volume_post_handler(httpd_req_t *req);


// Embedded files: JQuery, index.html, app.css, app.js and favicon.ico files
extern const uint8_t jquery_3_3_1_min_js_start[]	asm("_binary_jquery_3_3_1_min_js_start");
extern const uint8_t jquery_3_3_1_min_js_end[]		asm("_binary_jquery_3_3_1_min_js_end");
extern const uint8_t index_html_start[]				asm("_binary_index_html_start");
extern const uint8_t index_html_end[]				asm("_binary_index_html_end");
extern const uint8_t app_css_start[]				asm("_binary_app_css_start");
extern const uint8_t app_css_end[]					asm("_binary_app_css_end");
extern const uint8_t app_js_start[]					asm("_binary_app_js_start");
extern const uint8_t app_js_end[]					asm("_binary_app_js_end");
extern const uint8_t favicon_ico_start[]			asm("_binary_favicon_ico_start");
extern const uint8_t favicon_ico_end[]				asm("_binary_favicon_ico_end");
extern const uint8_t icons_svg_start[]				asm("_binary_icons_svg_start");
extern const uint8_t icons_svg_end[]				asm("_binary_icons_svg_end");

/**
 * Disable CORS policy by setting appropriate headers.
 * @param req HTTP request for which the headers need to be set.
 */

void set_cors_headers(httpd_req_t *req) {
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type, Authorization");
}

/**
 * ESP32 timer configuration passed to esp_timer_create.
 */
const esp_timer_create_args_t fw_update_reset_args = {
		.callback = &http_server_fw_update_reset_callback,
		.arg = NULL,
		.dispatch_method = ESP_TIMER_TASK,
		.name = "fw_update_reset"
};
esp_timer_handle_t fw_update_reset;

void http_server_fw_update_reset_callback(void *arg)
{
	ESP_LOGI(TAG, "http_server_fw_update_reset_callback: Timer timed-out, restarting the device");
	esp_restart();
}

/**
 * ESP32 timer configuration for restarting after a wake word engine change.
 * Kept separate from fw_update_reset_args (OTA-specific, coupled to
 * g_fw_update_status) to avoid cross-wiring unrelated restart flows.
 */
const esp_timer_create_args_t wake_word_reset_args = {
		.callback = &wake_word_reset_callback,
		.arg = NULL,
		.dispatch_method = ESP_TIMER_TASK,
		.name = "wake_word_reset"
};
esp_timer_handle_t wake_word_reset_timer;

static void wake_word_reset_callback(void *arg)
{
	ESP_LOGI(TAG, "wake_word_reset_callback: restarting device to apply new wake word engine");
	esp_restart();
}


/**
 * Checks the g_fw_update_status and creates the fw_update_reset timer if g_fw_update_status is true.
 */
static void http_server_fw_update_reset_timer(void)
{
	if (g_fw_update_status == OTA_UPDATE_SUCCESSFUL)
	{
		ESP_LOGI(TAG, "http_server_fw_update_reset_timer: FW updated successful starting FW update reset timer");

		// Give the web page a chance to receive an acknowledge back and initialize the timer
		ESP_ERROR_CHECK(esp_timer_create(&fw_update_reset_args, &fw_update_reset));
		ESP_ERROR_CHECK(esp_timer_start_once(fw_update_reset, 8000000));
	}
	else
	{
		ESP_LOGI(TAG, "http_server_fw_update_reset_timer: FW update unsuccessful");
	}
}


/**
 * HTTP server monitor task used to track events of the HTTP server
 * @param pvParameters parameter which can be passed to the task.
 */
static void http_server_monitor(void *parameter)
{
	http_server_queue_message_t msg;

	for (;;)
	{
		if (xQueueReceive(http_server_monitor_queue_handle, &msg, portMAX_DELAY))
		{
			switch (msg.msgID)
			{
				case HTTP_MSG_WIFI_CONNECT_INIT:
					ESP_LOGI(TAG, "HTTP_MSG_WIFI_CONNECT_INIT");

					break;

				case HTTP_MSG_WIFI_CONNECT_SUCCESS:
					ESP_LOGI(TAG, "HTTP_MSG_WIFI_CONNECT_SUCCESS");

					break;

				case HTTP_MSG_WIFI_CONNECT_FAIL:
					ESP_LOGI(TAG, "HTTP_MSG_WIFI_CONNECT_FAIL");

					break;

				case HTTP_MSG_FIRMWARE_UPDATE_SUCCESSFUL:
					ESP_LOGI(TAG, "HTTP_MSG_OTA_UPDATE_SUCCESSFUL");
					g_fw_update_status = OTA_UPDATE_SUCCESSFUL;
					http_server_fw_update_reset_timer();

					break;

				case HTTP_MSG_FIRMWARE_UPDATE_FAILED:
					ESP_LOGI(TAG, "HTTP_MSG_OTA_UPDATE_FAILED");
					g_fw_update_status = OTA_UPDATE_FAILED;

					break;

				case HTTP_MSG_FIRMWARE_UPATE_INITIALIZED:
					ESP_LOGI(TAG, "HTTP_MSG_OTA_UPATE_INITIALIZED");


					break;

				default:
					break;
			}
		}
	}
}

/**
 * Jquery get handler is requested when accessing the web page.
 * @param req HTTP request for which the uri needs to be handled.
 * @return ESP_OK
 */
static esp_err_t http_server_jquery_handler(httpd_req_t *req)
{
	ESP_LOGI(TAG, "Jquery requested");

	httpd_resp_set_type(req, "application/javascript");
	httpd_resp_send(req, (const char *)jquery_3_3_1_min_js_start, jquery_3_3_1_min_js_end - jquery_3_3_1_min_js_start);

	return ESP_OK;
}

/**
 * Sends the index.html page.
 * @param req HTTP request for which the uri needs to be handled.
 * @return ESP_OK
 */
static esp_err_t http_server_index_html_handler(httpd_req_t *req)
{
	ESP_LOGI(TAG, "index.html requested");

	httpd_resp_set_type(req, "text/html");
	httpd_resp_send(req, (const char *)index_html_start, index_html_end - index_html_start);

	return ESP_OK;
}

/**
 * app.css get handler is requested when accessing the web page.
 * @param req HTTP request for which the uri needs to be handled.
 * @return ESP_OK
 */
static esp_err_t http_server_app_css_handler(httpd_req_t *req)
{
	ESP_LOGI(TAG, "app.css requested");

	httpd_resp_set_type(req, "text/css");
	httpd_resp_send(req, (const char *)app_css_start, app_css_end - app_css_start);

	return ESP_OK;
}

/**
 * icons.svg get handler - serves the inline icon sprite (see webpage/icons.svg).
 * @param req HTTP request for which the uri needs to be handled.
 * @return ESP_OK
 */
static esp_err_t http_server_icons_svg_handler(httpd_req_t *req)
{
	ESP_LOGI(TAG, "icons.svg requested");

	httpd_resp_set_type(req, "image/svg+xml");
	httpd_resp_send(req, (const char *)icons_svg_start, icons_svg_end - icons_svg_start);

	return ESP_OK;
}

/**
 * app.js get handler is requested when accessing the web page.
 * @param req HTTP request for which the uri needs to be handled.
 * @return ESP_OK
 */
static esp_err_t http_server_app_js_handler(httpd_req_t *req)
{
	ESP_LOGI(TAG, "app.js requested");

	httpd_resp_set_type(req, "application/javascript");
	httpd_resp_send(req, (const char *)app_js_start, app_js_end - app_js_start);

	return ESP_OK;
}

/**
 * Sends the .ico (icon) file when accessing the web page.
 * @param req HTTP request for which the uri needs to be handled.
 * @return ESP_OK
 */
static esp_err_t http_server_favicon_ico_handler(httpd_req_t *req)
{
	ESP_LOGI(TAG, "favicon.ico requested");

	httpd_resp_set_type(req, "image/x-icon");
	httpd_resp_send(req, (const char *)favicon_ico_start, favicon_ico_end - favicon_ico_start);

	return ESP_OK;
}

esp_err_t http_server_OTA_update_handler(httpd_req_t *req)
{
	//deactivate CORS
	set_cors_headers(req);
	esp_ota_handle_t ota_handle;

	char ota_buff[1024];
	int content_length = req->content_len;
	int content_received = 0;
	int recv_len;
	bool is_req_body_started = false;
	bool flash_successful = false;

	const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);

	do
	{
		// Read the data for the request
		if ((recv_len = httpd_req_recv(req, ota_buff, MIN(content_length, sizeof(ota_buff)))) < 0)
		{
			// Check if timeout occurred
			if (recv_len == HTTPD_SOCK_ERR_TIMEOUT)
			{
				ESP_LOGI(TAG, "http_server_OTA_update_handler: Socket Timeout");
				continue; ///> Retry receiving if timeout occurred
			}
			ESP_LOGI(TAG, "http_server_OTA_update_handler: OTA other Error %d", recv_len);
			return ESP_FAIL;
		}
		printf("http_server_OTA_update_handler: OTA RX: %d of %d\r", content_received, content_length);

		// Is this the first data we are receiving
		// If so, it will have the information in the header that we need.
		if (!is_req_body_started)
		{
			is_req_body_started = true;

			// Get the location of the .bin file content (remove the web form data)
			char *body_start_p = strstr(ota_buff, "\r\n\r\n") + 4;
			int body_part_len = recv_len - (body_start_p - ota_buff);

			printf("http_server_OTA_update_handler: OTA file size: %d\r\n", content_length);

			esp_err_t err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &ota_handle);
			if (err != ESP_OK)
			{
				printf("http_server_OTA_update_handler: Error with OTA begin, cancelling OTA\r\n");
				return ESP_FAIL;
			}
			else
			{
				printf("http_server_OTA_update_handler: Writing to partition subtype %d at offset 0x%d\r\n", update_partition->subtype, (int)update_partition->address);
			}

			// Write this first part of the data
			esp_ota_write(ota_handle, body_start_p, body_part_len);
			content_received += body_part_len;
		}
		else
		{
			// Write OTA data
			esp_ota_write(ota_handle, ota_buff, recv_len);
			content_received += recv_len;
		}

	} while (recv_len > 0 && content_received < content_length);

	if (esp_ota_end(ota_handle) == ESP_OK)
	{
		// Lets update the partition
		if (esp_ota_set_boot_partition(update_partition) == ESP_OK)
		{
			const esp_partition_t *boot_partition = esp_ota_get_boot_partition();
			ESP_LOGI(TAG, "http_server_OTA_update_handler: Next boot partition subtype %d at offset 0x%d", boot_partition->subtype, (int)boot_partition->address);
			flash_successful = true;
		}
		else
		{
			ESP_LOGI(TAG, "http_server_OTA_update_handler: FLASHED ERROR!!!");
		}
	}
	else
	{
		ESP_LOGI(TAG, "http_server_OTA_update_handler: esp_ota_end ERROR!!!");
	}

	// We won't update the global variables throughout the file, so send the message about the status
	if (flash_successful) { http_server_monitor_send_message(HTTP_MSG_FIRMWARE_UPDATE_SUCCESSFUL); } else { http_server_monitor_send_message(HTTP_MSG_FIRMWARE_UPDATE_FAILED); }

	return ESP_OK;
}

esp_err_t http_server_OTA_status_handler(httpd_req_t *req)
{
	set_cors_headers(req);
	char otaJSON[100];

	ESP_LOGI(TAG, "OTAstatus requested");

	sprintf(otaJSON, "{\"ota_update_status\":%d,\"compile_time\":\"%s\",\"compile_date\":\"%s\"}", g_fw_update_status, __TIME__, __DATE__);

	httpd_resp_set_type(req, "application/json");
	httpd_resp_send(req, otaJSON, strlen(otaJSON));

	return ESP_OK;
}


/**
 * Sets up the default httpd server configuration.
 * @return http server instance handle if successful, NULL otherwise.
 */
static httpd_handle_t http_server_configure(void)
{
	// Generate the default configuration
	httpd_config_t config = HTTPD_DEFAULT_CONFIG();

	// Create HTTP server monitor task
	xTaskCreatePinnedToCore(&http_server_monitor, "http_server_monitor", HTTP_SERVER_MONITOR_STACK_SIZE, NULL, HTTP_SERVER_MONITOR_PRIORITY, &task_http_server_monitor, HTTP_SERVER_MONITOR_CORE_ID);

	// Create the message queue
	http_server_monitor_queue_handle = xQueueCreate(3, sizeof(http_server_queue_message_t));

	// The core that the HTTP server will run on
	config.core_id = HTTP_SERVER_TASK_CORE_ID;

	// Adjust the default priority to 1 less than the wifi application task
	config.task_priority = HTTP_SERVER_TASK_PRIORITY;

	// Bump up the stack size (default is 4096)
	config.stack_size = HTTP_SERVER_TASK_STACK_SIZE;

	// Increase uri handlers
	config.max_uri_handlers = 28; /* 26 registered below (incl. /api/config/wakeword/threshold GET+POST) + 2 headroom */

	// Increase the timeout limits
	config.recv_wait_timeout = 10;
	config.send_wait_timeout = 10;

	ESP_LOGI(TAG,
			"http_server_configure: Starting server on port: '%d' with task priority: '%d'",
			config.server_port,
			config.task_priority);

	// Start the httpd server
	if (httpd_start(&http_server_handle, &config) == ESP_OK)
	{
		ESP_LOGI(TAG, "http_server_configure: Registering URI handlers");

		// register query handler
		httpd_uri_t jquery_js = {
				.uri = "/jquery-3.3.1.min.js",
				.method = HTTP_GET,
				.handler = http_server_jquery_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &jquery_js);

		// register index.html handler
		httpd_uri_t index_html = {
				.uri = "/",
				.method = HTTP_GET,
				.handler = http_server_index_html_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &index_html);

		// register app.css handler
		httpd_uri_t app_css = {
				.uri = "/app.css",
				.method = HTTP_GET,
				.handler = http_server_app_css_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &app_css);

		// register icons.svg handler
		httpd_uri_t icons_svg = {
				.uri = "/icons.svg",
				.method = HTTP_GET,
				.handler = http_server_icons_svg_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &icons_svg);

		// register app.js handler
		httpd_uri_t app_js = {
				.uri = "/app.js",
				.method = HTTP_GET,
				.handler = http_server_app_js_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &app_js);
		// register favicon.ico handler
		httpd_uri_t favicon_ico = {
				.uri = "/favicon.ico",
				.method = HTTP_GET,
				.handler = http_server_favicon_ico_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &favicon_ico);
		
		httpd_uri_t OTA_update = {
				.uri = "/api/OTA/update",
				.method = HTTP_POST,
				.handler = http_server_OTA_update_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &OTA_update);

		// register OTAstatus handler
		httpd_uri_t OTA_status = {
				.uri = "/api/OTA/status",
				.method = HTTP_POST,
				.handler = http_server_OTA_status_handler,
				.user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &OTA_status);

		
		//network settings handlers	    
	    httpd_uri_t settings_net_post = {
    			 .uri = "/api/config/network",
   				 .method = HTTP_POST,
   				 .handler = settings_net_post_handler,
   				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &settings_net_post);
		
		httpd_uri_t settings_net_get = {
    			 .uri = "/api/config/network",
   				 .method = HTTP_GET,
   				 .handler = settings_net_get_handler,
   				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &settings_net_get);
		
				httpd_uri_t ip_addr_get = {
    			 .uri = "/api/config/ip_addr",
   				 .method = HTTP_GET,
   				 .handler = settings_ip_get_handler,
   				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &ip_addr_get);

		//wake word settings handlers
	    httpd_uri_t settings_wakeword_post = {
	    		 .uri = "/api/config/wakeword",
	    		 .method = HTTP_POST,
	    		 .handler = settings_wakeword_post_handler,
	    		 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &settings_wakeword_post);

		httpd_uri_t settings_wakeword_get = {
	    		 .uri = "/api/config/wakeword",
	    		 .method = HTTP_GET,
	    		 .handler = settings_wakeword_get_handler,
	    		 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &settings_wakeword_get);

		httpd_uri_t settings_ei_threshold_get = {
				 .uri = "/api/config/wakeword/threshold",
				 .method = HTTP_GET,
				 .handler = settings_ei_threshold_get_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &settings_ei_threshold_get);

		httpd_uri_t settings_ei_threshold_post = {
				 .uri = "/api/config/wakeword/threshold",
				 .method = HTTP_POST,
				 .handler = settings_ei_threshold_post_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &settings_ei_threshold_post);

		//debug tab handlers
		httpd_uri_t debug_selftest = {
				 .uri = "/api/debug/selftest",
				 .method = HTTP_POST,
				 .handler = debug_selftest_post_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_selftest);

		httpd_uri_t debug_record = {
				 .uri = "/api/debug/record",
				 .method = HTTP_POST,
				 .handler = debug_record_post_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_record);

		httpd_uri_t debug_record_status = {
				 .uri = "/api/debug/record/status",
				 .method = HTTP_GET,
				 .handler = debug_record_status_get_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_record_status);

		httpd_uri_t debug_recording = {
				 .uri = "/api/debug/recording",
				 .method = HTTP_GET,
				 .handler = debug_recording_get_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_recording);

		httpd_uri_t debug_play_recording = {
				 .uri = "/api/debug/play_recording",
				 .method = HTTP_POST,
				 .handler = debug_play_recording_post_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_play_recording);

		httpd_uri_t debug_play_wav = {
				 .uri = "/api/debug/play_wav",
				 .method = HTTP_POST,
				 .handler = debug_play_wav_post_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_play_wav);

		httpd_uri_t debug_send_prompt = {
				 .uri = "/api/debug/send_prompt",
				 .method = HTTP_POST,
				 .handler = debug_send_prompt_post_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_send_prompt);

		httpd_uri_t debug_prompt_status = {
				 .uri = "/api/debug/send_prompt/status",
				 .method = HTTP_GET,
				 .handler = debug_prompt_status_get_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_prompt_status);

		httpd_uri_t debug_prompt_response = {
				 .uri = "/api/debug/prompt_response",
				 .method = HTTP_GET,
				 .handler = debug_prompt_response_get_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_prompt_response);

		httpd_uri_t debug_volume_get = {
				 .uri = "/api/debug/volume",
				 .method = HTTP_GET,
				 .handler = debug_volume_get_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_volume_get);

		httpd_uri_t debug_volume_post = {
				 .uri = "/api/debug/volume",
				 .method = HTTP_POST,
				 .handler = debug_volume_post_handler,
				 .user_ctx = NULL
		};
		httpd_register_uri_handler(http_server_handle, &debug_volume_post);

		return http_server_handle;
	}

	return NULL;
}


void http_server_start(void)
{
	if (http_server_handle == NULL)
	{
		http_server_handle = http_server_configure();
	}
}

void http_server_stop(void)
{
	if (http_server_handle)
	{
		httpd_stop(http_server_handle);
		ESP_LOGI(TAG, "http_server_stop: stopping HTTP server");
		http_server_handle = NULL;
	}
	if (task_http_server_monitor)
	{
		vTaskDelete(task_http_server_monitor);
		ESP_LOGI(TAG, "http_server_stop: stopping HTTP server monitor");
		task_http_server_monitor = NULL;
	}
}

BaseType_t http_server_monitor_send_message(http_server_message_e msgID)
{
	http_server_queue_message_t msg;
	msg.msgID = msgID;
	return xQueueSend(http_server_monitor_queue_handle, &msg, portMAX_DELAY);
}



//***************************SETTINGS HANDLERS*****************************/
static esp_err_t settings_net_post_handler(httpd_req_t *req){
	set_cors_headers(req);
    ESP_LOGI(TAG, "Set serial number requested");
    char buf[256] = { 0 };
    int ret, total_length = 0;
    
    
   // Receive full request body
    do {
        ret = httpd_req_recv(req, buf + total_length, sizeof(buf) - total_length - 1);
        if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
            ESP_LOGI(TAG, "timeout, continue receiving");
            continue;
        }
        if (ret < 0) {
            ESP_LOGE(TAG, "Error receiving data! (status = %d)", ret);
            return ESP_FAIL;
        }
        total_length += ret;
        buf[total_length] = '\0';
    } while (ret >= sizeof(buf) - total_length);

    ESP_LOGI(TAG, "Received JSON: %s", buf);

    // Parse JSON to extract password and ssid
    cJSON *json = cJSON_Parse(buf);
    if (!json) {
        ESP_LOGE(TAG, "Failed to parse JSON");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    const cJSON *password_json = cJSON_GetObjectItemCaseSensitive(json, "password");
    const cJSON *ssid_json = cJSON_GetObjectItemCaseSensitive(json, "ssid");
    if (!cJSON_IsString(password_json) || (password_json->valuestring == NULL)||!cJSON_IsString(ssid_json) || (ssid_json->valuestring == NULL)) {
        ESP_LOGE(TAG, "network data missing or not a string");
        cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "serial_number is required");
        return ESP_FAIL;
    }
	
	strcpy(network_data.ssid, ssid_json->valuestring);
	strcpy(network_data.password, password_json->valuestring);
	
    // Save to NVS
    esp_err_t err = nvs_save_data(NVS_KEY_WIFI_CONFIG, &network_data, sizeof(network_data));
    cJSON_Delete(json);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save serial number (err=0x%x)", err);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to save serial number");
        return err;
    }

    httpd_resp_sendstr(req, "Serial set");
    return ESP_OK;
}

static esp_err_t settings_net_get_handler(httpd_req_t *req){
	set_cors_headers(req);
    ESP_LOGI(TAG, "JSON data requested");

    esp_err_t err = nvs_load_data(NVS_KEY_WIFI_CONFIG, &network_data, sizeof(network_data));

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Serial number not found");
        httpd_resp_sendstr(req, "{\"serial_number\":null}");
        return ESP_OK;
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to load serial number (err=0x%x)", err);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to read serial number");
        return err;
    }

    // Construct JSON response
    char json_response[128];
    snprintf(json_response, sizeof(json_response), "{\"ssid\":\"%s\",\"password\":\"%s\"}", network_data.ssid, network_data.password);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json_response);

    return ESP_OK;
}

static esp_err_t settings_ip_get_handler(httpd_req_t *req){
    char resp_str[64] = {0};

    if (esp_netif_sta != NULL){
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(esp_netif_sta, &ip_info) == ESP_OK){
            snprintf(resp_str, sizeof(resp_str), "{\"ip\":\"" IPSTR "\"}", IP2STR(&ip_info.ip));
        }
        else snprintf(resp_str, sizeof(resp_str), "{\"ip\":\"0.0.0.0\"}");

    }
    else snprintf(resp_str, sizeof(resp_str), "{\"ip\":\"0.0.0.0\"}");
    

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

    return ESP_OK;
}

/**
 * Saves the selected wake word engine (WAKE_WORD_ENGINE_MULTINET7 or
 * WAKE_WORD_ENGINE_EDGE_IMPULSE) to NVS and restarts the device shortly
 * after, so main.c's app_main() picks it up on the next boot (see
 * wake_word.h / main.c - switching is NVS + restart, not a live swap).
 */
static esp_err_t settings_wakeword_post_handler(httpd_req_t *req){
	set_cors_headers(req);
	ESP_LOGI(TAG, "Wake word engine change requested");
	char buf[64] = { 0 };
	int ret, total_length = 0;

	do {
		ret = httpd_req_recv(req, buf + total_length, sizeof(buf) - total_length - 1);
		if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
			ESP_LOGI(TAG, "timeout, continue receiving");
			continue;
		}
		if (ret < 0) {
			ESP_LOGE(TAG, "Error receiving data! (status = %d)", ret);
			return ESP_FAIL;
		}
		total_length += ret;
		buf[total_length] = '\0';
	} while (ret >= sizeof(buf) - total_length);

	ESP_LOGI(TAG, "Received JSON: %s", buf);

	cJSON *json = cJSON_Parse(buf);
	if (!json) {
		ESP_LOGE(TAG, "Failed to parse JSON");
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
		return ESP_FAIL;
	}

	const cJSON *engine_json = cJSON_GetObjectItemCaseSensitive(json, "engine");
	if (!cJSON_IsNumber(engine_json)) {
		ESP_LOGE(TAG, "engine field missing or not a number");
		cJSON_Delete(json);
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "engine (int) is required");
		return ESP_FAIL;
	}

	int engine_val = engine_json->valueint;
	/* Only MultiNet7 (0) and Edge Impulse (1) are selectable from the web
	 * panel today - WakeNet (2) is reserved for future use, see
	 * wake_word.h's wake_word_engine_kind_t. */
	if (engine_val != WAKE_WORD_ENGINE_MULTINET7 && engine_val != WAKE_WORD_ENGINE_EDGE_IMPULSE) {
		ESP_LOGE(TAG, "Unsupported wake word engine value: %d", engine_val);
		cJSON_Delete(json);
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "engine must be 0 (MultiNet7) or 1 (Edge Impulse)");
		return ESP_FAIL;
	}

	wake_word_data.engine = (uint8_t)engine_val;
	cJSON_Delete(json);

	esp_err_t err = nvs_save_data(NVS_KEY_WAKE_WORD_ENGINE, &wake_word_data, sizeof(wake_word_data));
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "Failed to save wake word engine choice (err=0x%x)", err);
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to save wake word engine choice");
		return err;
	}

	httpd_resp_sendstr(req, "Wake word engine saved, restarting...");

	/* Delayed restart: gives the HTTP response time to reach the browser
	 * before the device reboots, same pattern as
	 * http_server_fw_update_reset_timer(). */
	ESP_ERROR_CHECK(esp_timer_create(&wake_word_reset_args, &wake_word_reset_timer));
	ESP_ERROR_CHECK(esp_timer_start_once(wake_word_reset_timer, 3000000));

	return ESP_OK;
}

static esp_err_t settings_wakeword_get_handler(httpd_req_t *req){
	set_cors_headers(req);
	ESP_LOGI(TAG, "Wake word engine requested");

	esp_err_t err = nvs_load_data(NVS_KEY_WAKE_WORD_ENGINE, &wake_word_data, sizeof(wake_word_data));
	uint8_t engine = (err == ESP_OK) ? wake_word_data.engine : WAKE_WORD_ENGINE_MULTINET7;

	char json_response[64];
	snprintf(json_response, sizeof(json_response), "{\"engine\":%d}", (int)engine);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, json_response);

	return ESP_OK;
}

/**
 * GET /api/config/wakeword/threshold - current Edge Impulse detection
 * threshold and the allowed range.
 */
static esp_err_t settings_ei_threshold_get_handler(httpd_req_t *req) {
	set_cors_headers(req);

	char json_response[96];
	snprintf(json_response, sizeof(json_response), "{\"threshold\":%.2f,\"min\":%.2f,\"max\":%.2f}",
			 wake_word_ei_get_threshold(), WAKE_WORD_EI_THRESHOLD_MIN, WAKE_WORD_EI_THRESHOLD_MAX);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, json_response);
	return ESP_OK;
}

/**
 * POST /api/config/wakeword/threshold {"threshold": 0.50-0.99} - applies the
 * Edge Impulse detection threshold immediately (no restart) and persists it
 * in NVS (re-applied at boot by main.c).
 */
static esp_err_t settings_ei_threshold_post_handler(httpd_req_t *req) {
	set_cors_headers(req);
	char buf[64] = { 0 };

	int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
	if (ret <= 0) {
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty request");
		return ESP_FAIL;
	}
	buf[ret] = '\0';

	cJSON *json = cJSON_Parse(buf);
	const cJSON *thr_json = json ? cJSON_GetObjectItemCaseSensitive(json, "threshold") : NULL;
	float threshold = cJSON_IsNumber(thr_json) ? (float)thr_json->valuedouble : -1.0f;
	cJSON_Delete(json);
	/* Stored as whole percent, so round to 0.01 before validating. */
	int percent = (int)(threshold * 100.0f + 0.5f);
	threshold = percent / 100.0f;
	if (wake_word_ei_set_threshold(threshold) != ESP_OK) {
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "threshold (number 0.50-0.99) is required");
		return ESP_FAIL;
	}
	nvs_ei_threshold_data_t thr_data = { .percent = (uint8_t)percent };
	esp_err_t err = nvs_save_data(NVS_KEY_EI_THRESHOLD, &thr_data, sizeof(thr_data));
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "Edge Impulse threshold applied but not saved to NVS (err=0x%x)", err);
	}

	char json_response[48];
	snprintf(json_response, sizeof(json_response), "{\"threshold\":%.2f}", threshold);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, json_response);
	return ESP_OK;
}

//***************************DEBUG TAB HANDLERS*****************************/

/** Max accepted /api/debug/play_wav upload, to bound the PSRAM allocation
 *  before content_len is even validated as a real WAV file. */
#define DEBUG_PLAY_WAV_MAX_BYTES (2 * 1024 * 1024)

/**
 * Runs audio_debug_play_recording()/play_wav_buffer() in a dedicated task
 * so the (potentially several-second) blocking I2S playback never ties up
 * the httpd worker - see the plan's finding that esp_http_server is
 * effectively single-threaded per request.
 */
static void debug_play_recording_task(void *arg) {
	(void)arg;
	esp_err_t err = audio_debug_play_recording();
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "audio_debug_play_recording failed: %s", esp_err_to_name(err));
	}
	vTaskDelete(NULL);
}

typedef struct {
	uint8_t *wav_buf; /* heap/PSRAM, owned by the task, freed when done */
	size_t   wav_len;
} debug_play_wav_task_arg_t;

static void debug_play_wav_task(void *arg) {
	debug_play_wav_task_arg_t *task_arg = (debug_play_wav_task_arg_t *)arg;
	esp_err_t err = audio_debug_play_wav_buffer(task_arg->wav_buf, task_arg->wav_len);
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "audio_debug_play_wav_buffer failed: %s", esp_err_to_name(err));
	}
	free(task_arg->wav_buf);
	free(task_arg);
	vTaskDelete(NULL);
}

/**
 * GET /api/debug/volume - current speaker (ES8311 DAC) volume in percent.
 */
static esp_err_t debug_volume_get_handler(httpd_req_t *req) {
	set_cors_headers(req);

	char json_response[32];
	snprintf(json_response, sizeof(json_response), "{\"volume\":%d}", (int)es8311_get_volume());
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, json_response);
	return ESP_OK;
}

/**
 * POST /api/debug/volume {"volume": 0-100} - applies the speaker volume
 * immediately and persists it in NVS (re-applied at boot by main.c).
 */
static esp_err_t debug_volume_post_handler(httpd_req_t *req) {
	set_cors_headers(req);
	char buf[64] = { 0 };

	int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
	if (ret <= 0) {
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty request");
		return ESP_FAIL;
	}
	buf[ret] = '\0';

	cJSON *json = cJSON_Parse(buf);
	const cJSON *volume_json = json ? cJSON_GetObjectItemCaseSensitive(json, "volume") : NULL;
	if (!cJSON_IsNumber(volume_json) || volume_json->valueint < 0 || volume_json->valueint > 100) {
		cJSON_Delete(json);
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "volume (int 0-100) is required");
		return ESP_FAIL;
	}
	nvs_speaker_data_t speaker_data = { .volume = (uint8_t)volume_json->valueint };
	cJSON_Delete(json);

	esp_err_t err = es8311_set_volume(speaker_data.volume);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "Failed to set speaker volume (err=0x%x)", err);
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to set volume");
		return err;
	}
	err = nvs_save_data(NVS_KEY_SPEAKER_VOLUME, &speaker_data, sizeof(speaker_data));
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "Speaker volume applied but not saved to NVS (err=0x%x)", err);
	}
	ESP_LOGI(TAG, "Speaker volume set to %d%%", (int)speaker_data.volume);

	char json_response[32];
	snprintf(json_response, sizeof(json_response), "{\"volume\":%d}", (int)speaker_data.volume);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, json_response);
	return ESP_OK;
}

static esp_err_t debug_selftest_post_handler(httpd_req_t *req) {
	set_cors_headers(req);
	ESP_LOGI(TAG, "Audio codec self-test requested");

	audio_codecs_selftest_result_t result;
	esp_err_t err = audio_codecs_selftest_run(&result);
	if (err != ESP_OK) {
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Self-test failed to run (audio pipeline not initialised?)");
		return err;
	}

	char json_response[256];
	err = audio_codecs_selftest_to_json(&result, json_response, sizeof(json_response));
	if (err != ESP_OK) {
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to serialise self-test result");
		return err;
	}

	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, json_response);
	return ESP_OK;
}

static esp_err_t debug_record_post_handler(httpd_req_t *req) {
	set_cors_headers(req);
	char buf[64] = { 0 };
	int ret, total_length = 0;

	do {
		ret = httpd_req_recv(req, buf + total_length, sizeof(buf) - total_length - 1);
		if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
			continue;
		}
		if (ret < 0) {
			ESP_LOGE(TAG, "Error receiving data! (status = %d)", ret);
			return ESP_FAIL;
		}
		total_length += ret;
		buf[total_length] = '\0';
	} while (ret >= sizeof(buf) - total_length);

	cJSON *json = cJSON_Parse(buf);
	if (!json) {
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
		return ESP_FAIL;
	}

	const cJSON *duration_json = cJSON_GetObjectItemCaseSensitive(json, "duration_ms");
	if (!cJSON_IsNumber(duration_json)) {
		cJSON_Delete(json);
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "duration_ms (int) is required");
		return ESP_FAIL;
	}
	int duration_ms = duration_json->valueint;
	cJSON_Delete(json);

	if (duration_ms <= 0 || duration_ms > AUDIO_DEBUG_MAX_RECORD_MS) {
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "duration_ms out of range (1..10000)");
		return ESP_FAIL;
	}

	esp_err_t err = audio_debug_start_recording((uint32_t)duration_ms);
	if (err == ESP_ERR_INVALID_STATE) {
		/* HTTPD_409_CONFLICT does not exist in esp_http_server's err code
		 * enum - set the status line by hand. */
		httpd_resp_set_status(req, "409 Conflict");
		httpd_resp_set_type(req, "application/json");
		httpd_resp_sendstr(req, "{\"error\":\"recording or FSM already busy\"}");
		return ESP_OK;
	}
	if (err != ESP_OK) {
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to start recording");
		return err;
	}

	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, "{\"status\":\"recording\"}");
	return ESP_OK;
}

static esp_err_t debug_record_status_get_handler(httpd_req_t *req) {
	set_cors_headers(req);
	bool recording = (audio_debug_get_state() == AUDIO_DEBUG_STATE_RECORDING);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, recording ? "{\"state\":\"recording\"}" : "{\"state\":\"idle\"}");
	return ESP_OK;
}

static esp_err_t debug_recording_get_handler(httpd_req_t *req) {
	set_cors_headers(req);

	const int16_t *pcm = NULL;
	size_t samples = 0;
	esp_err_t err = audio_debug_get_recording(&pcm, &samples);
	if (err != ESP_OK) {
		httpd_resp_send_404(req);
		return ESP_OK;
	}

	uint8_t header[AUDIO_DEBUG_WAV_HEADER_SIZE];
	size_t pcm_bytes = samples * sizeof(int16_t);
	audio_debug_build_wav_header(header, (uint32_t)pcm_bytes, AUDIO_SAMPLE_RATE_HZ, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);

	httpd_resp_set_type(req, "audio/wav");
	httpd_resp_send_chunk(req, (const char *)header, sizeof(header));
	httpd_resp_send_chunk(req, (const char *)pcm, pcm_bytes);
	httpd_resp_send_chunk(req, NULL, 0);
	return ESP_OK;
}

static esp_err_t debug_play_recording_post_handler(httpd_req_t *req) {
	set_cors_headers(req);

	const int16_t *pcm = NULL;
	size_t samples = 0;
	if (audio_debug_get_recording(&pcm, &samples) != ESP_OK) {
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No recording available yet");
		return ESP_FAIL;
	}

	BaseType_t ok = xTaskCreate(debug_play_recording_task, "debug_play_rec", 4096, NULL, 5, NULL);
	if (ok != pdPASS) {
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to start playback task");
		return ESP_FAIL;
	}

	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, "{\"status\":\"playing\"}");
	return ESP_OK;
}

static esp_err_t debug_play_wav_post_handler(httpd_req_t *req) {
	set_cors_headers(req);

	if (req->content_len <= 0 || req->content_len > DEBUG_PLAY_WAV_MAX_BYTES) {
		httpd_resp_send_err(req, HTTPD_413_CONTENT_TOO_LARGE, "WAV file too large (max 2 MB)");
		return ESP_FAIL;
	}

	size_t total_len = (size_t)req->content_len;
	uint8_t *wav_buf = heap_caps_malloc(total_len, MALLOC_CAP_SPIRAM);
	if (wav_buf == NULL) {
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory receiving WAV upload");
		return ESP_FAIL;
	}

	size_t received = 0;
	while (received < total_len) {
		int ret = httpd_req_recv(req, (char *)wav_buf + received, total_len - received);
		if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
			continue;
		}
		if (ret <= 0) {
			ESP_LOGE(TAG, "Error receiving WAV upload (status = %d)", ret);
			free(wav_buf);
			return ESP_FAIL;
		}
		received += (size_t)ret;
	}

	debug_play_wav_task_arg_t *task_arg = malloc(sizeof(debug_play_wav_task_arg_t));
	if (task_arg == NULL) {
		free(wav_buf);
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
		return ESP_FAIL;
	}
	task_arg->wav_buf = wav_buf;
	task_arg->wav_len = total_len;

	BaseType_t ok = xTaskCreate(debug_play_wav_task, "debug_play_wav", 4096, task_arg, 5, NULL);
	if (ok != pdPASS) {
		free(wav_buf);
		free(task_arg);
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to start playback task");
		return ESP_FAIL;
	}

	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, "{\"status\":\"playing\"}");
	return ESP_OK;
}

static esp_err_t debug_send_prompt_post_handler(httpd_req_t *req) {
	set_cors_headers(req);

	esp_err_t err = audio_debug_send_recording_as_prompt();
	if (err == ESP_ERR_INVALID_STATE) {
		httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No recording available, or a send is already in progress");
		return ESP_FAIL;
	}
	if (err != ESP_OK) {
		httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to start prompt send");
		return err;
	}

	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, "{\"status\":\"sending\"}");
	return ESP_OK;
}

static esp_err_t debug_prompt_status_get_handler(httpd_req_t *req) {
	set_cors_headers(req);

	const char *state_str;
	switch (audio_debug_get_prompt_state()) {
	case AUDIO_DEBUG_PROMPT_SENDING: state_str = "sending"; break;
	case AUDIO_DEBUG_PROMPT_DONE:    state_str = "done";    break;
	case AUDIO_DEBUG_PROMPT_ERROR:   state_str = "error";   break;
	case AUDIO_DEBUG_PROMPT_IDLE:
	default:                         state_str = "idle";    break;
	}

	char json_response[32];
	snprintf(json_response, sizeof(json_response), "{\"state\":\"%s\"}", state_str);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, json_response);
	return ESP_OK;
}

static esp_err_t debug_prompt_response_get_handler(httpd_req_t *req) {
	set_cors_headers(req);

	const int16_t *pcm = NULL;
	size_t samples = 0;
	esp_err_t err = audio_debug_get_last_response(&pcm, &samples);
	if (err != ESP_OK) {
		httpd_resp_send_404(req);
		return ESP_OK;
	}

	uint8_t header[AUDIO_DEBUG_WAV_HEADER_SIZE];
	size_t pcm_bytes = samples * sizeof(int16_t);
	audio_debug_build_wav_header(header, (uint32_t)pcm_bytes, AUDIO_SAMPLE_RATE_HZ, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);

	httpd_resp_set_type(req, "audio/wav");
	httpd_resp_send_chunk(req, (const char *)header, sizeof(header));
	httpd_resp_send_chunk(req, (const char *)pcm, pcm_bytes);
	httpd_resp_send_chunk(req, NULL, 0);
	return ESP_OK;
}

