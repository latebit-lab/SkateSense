/*
 * wifi_app.h
 *
 *  Created on: Oct 17, 2025
 *      Author: majorBien
 */

#ifndef MAIN_WIFI_APP_H_
#define MAIN_WIFI_APP_H_

#ifdef __cplusplus
extern "C" {
#endif


#include <stdbool.h>
#include "esp_netif.h"
#include "esp_wifi_types.h"
#include "freertos/FreeRTOS.h"

#include "tasks_common.h"
#include "http_server.h"

/**
 * @brief Callback invoked on every Wi-Fi STA connectivity transition.
 *
 * Kept intentionally identical in shape to net_manager_status_cb_t from
 * the previous net_manager component, so main.c's FSM integration needs
 * only a single call-site change (see wifi_app_register_status_cb()).
 *
 * @param connected  true once the STA interface has obtained an IP address,
 *                    false on disconnect (before any reconnect attempt).
 * @param user_ctx    Opaque context pointer supplied at registration time.
 */
typedef void (*wifi_connected_event_callback_t)(bool connected, void *user_ctx);

// WiFi application settings
#define WIFI_AP_SSID				"SkateSense-Setup"	// AP name
#define WIFI_AP_PASSWORD			"skate1234"			// AP password (min. 8 chars - WPA2 requirement)
#define WIFI_AP_CHANNEL				1					// AP channel
#define WIFI_AP_SSID_HIDDEN			0					// AP visibility
#define WIFI_AP_MAX_CONNECTIONS		5					// AP max clients
#define WIFI_AP_BEACON_INTERVAL		100					// AP beacon: 100 milliseconds recommended
#define WIFI_AP_IP					"192.168.111.1"	// AP default IP
#define WIFI_AP_GATEWAY				"192.168.111.1"	// AP default Gateway (should be the same as the IP)
#define WIFI_AP_NETMASK				"255.255.255.0"		// AP netmask
#define WIFI_AP_BANDWIDTH			WIFI_BW20			// AP bandwidth 20 MHz (40 MHz is the other option)
#define WIFI_STA_POWER_SAVE			WIFI_PS_NONE		// Power save not used
#define MAX_SSID_LENGTH				32					// IEEE standard maximum
#define MAX_PASSWORD_LENGTH			64					// IEEE standard maximum
#define MAX_CONNECTION_RETRIES		5					// Retry number on disconnect

// netif object for the Station and Access Point
extern esp_netif_t* esp_netif_sta;
extern esp_netif_t* esp_netif_ap;

/**
 * Message IDs for the WiFi application task
 * @note Expand this based on your application requirements.
 */
typedef enum wifi_app_message
{
	WIFI_APP_MSG_START_HTTP_SERVER = 0,
	WIFI_APP_MSG_CONNECTING_FROM_HTTP_SERVER,
	WIFI_APP_MSG_STA_CONNECTED_GOT_IP,
	WIFI_APP_MSG_USER_REQUESTED_STA_DISCONNECT,
	WIFI_APP_MSG_LOAD_SAVED_CREDENTIALS,
	WIFI_APP_MSG_STA_DISCONNECTED,
} wifi_app_message_e;

/**
 * Structure for the message queue
 * @note Expand this based on application requirements e.g. add another type and parameter as required
 */
typedef struct wifi_app_queue_message
{
	wifi_app_message_e msgID;
} wifi_app_queue_message_t;

/**
 * Sends a message to the queue
 * @param msgID message ID from the wifi_app_message_e enum.
 * @return pdTRUE if an item was successfully sent to the queue, otherwise pdFALSE.
 * @note Expand the parameter list based on your requirements e.g. how you've expanded the wifi_app_queue_message_t.
 */
BaseType_t wifi_app_send_message(wifi_app_message_e msgID);

/**
 * Starts the WiFi RTOS task
 */
void wifi_app_start(void);

/**
 * @brief Query the current STA connectivity state.
 *
 * Mirrors net_manager_is_connected() from the original PoC skeleton, so
 * main.c / the FSM can query connectivity synchronously in addition to
 * reacting to APP_EVENT_WIFI_CONNECTED / APP_EVENT_WIFI_DISCONNECTED.
 *
 * @return true if the STA interface currently holds a valid IP address.
 */
bool wifi_app_is_connected(void);

/**
 * @brief Register a callback for STA connectivity status changes.
 *
 * @param cb        Callback invoked on connect/disconnect.
 * @param user_ctx  Opaque pointer forwarded to @p cb.
 */
void wifi_app_register_status_cb(wifi_connected_event_callback_t cb, void *user_ctx);

#ifdef __cplusplus
}
#endif

#endif /* MAIN_WIFI_APP_H_ */


























