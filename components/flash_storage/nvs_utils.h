/*
 * @file nvs_utils.h
 * @brief NVS menagement configuration
 *  Created on: 12 lip 2025
 *      Author: majorBien
 */

#ifndef MAIN_SYSTEM_NVS_UTILS_H_
#define MAIN_SYSTEM_NVS_UTILS_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "esp_err.h"

#define NVS_NAMESPACE "device_storage"
#define NVS_KEY_WIFI_CONFIG "wifi_config"
#define NVS_KEY_WAKE_WORD_ENGINE "wake_word_eng"
#define NVS_KEY_SPEAKER_VOLUME "spk_volume"
#define NVS_KEY_EI_THRESHOLD "ei_threshold"

/**
 * @brief User WiFi configuration structure
 *
 * This structure holds the WiFi network credentials that will be stored
 * in non-volatile storage (NVS) and used for WiFi connection.
 */
typedef struct {
    char ssid[33];            /**< WiFi SSID (network name), 32 characters max + null terminator */
    char password[65];        /**< WiFi password, 64 characters max + null terminator */
} nvs_network_data_t;

/**
 * @brief Persisted wake word engine choice.
 *
 * @note `engine` holds a wake_word_engine_kind_t value (see wake_word.h).
 *       Kept as a plain uint8_t here (instead of including wake_word.h)
 *       so flash_storage stays free of dependencies on application
 *       modules; callers cast to/from wake_word_engine_kind_t.
 */
typedef struct {
    uint8_t engine;
} nvs_wake_word_data_t;

/**
 * @brief Persisted speaker (ES8311 DAC) volume, set from the web panel's
 *        Debug tab and re-applied at boot by main.c.
 */
typedef struct {
    uint8_t volume; /**< 0-100 %, see es8311_set_volume() */
} nvs_speaker_data_t;

/**
 * @brief Persisted Edge Impulse wake word threshold, set from the web
 *        panel's Wake Word tab and re-applied at boot by main.c.
 */
typedef struct {
    uint8_t percent; /**< threshold x 100, i.e. 50-99 for 0.50-0.99 */
} nvs_ei_threshold_data_t;

/**
 * @brief Initialize NVS (Non-Volatile Storage) storage
 *
 * This function initializes the NVS flash storage subsystem. Must be called
 * before any other NVS read/write operations.
 *
 * @return
 *     - ESP_OK: NVS initialized successfully
 *     - ESP_ERR_NVS_NOT_INITIALIZED: Internal storage driver is not initialized
 *     - ESP_ERR_NVS_NO_FREE_PAGES: NVS partition contains no free pages
 *     - ESP_ERR_NVS_NEW_VERSION_FOUND: NVS partition contains data in newer format
 *     - Other error codes from underlying NVS initialization
 *
 */
esp_err_t nvs_init_storage(void);

/**
 * @brief Save data to NVS (Non-Volatile Storage)
 *
 * Stores arbitrary binary data in NVS under the specified key.
 *
 * @param[in] key String identifier for the stored data (max 15 characters)
 * @param[in] data Pointer to the data buffer to be saved
 * @param[in] data_size Size of the data buffer in bytes
 *
 * @return
 *     - ESP_OK: Data saved successfully
 *     - ESP_ERR_NVS_NOT_INITIALIZED: NVS not initialized (call nvs_init_storage first)
 *     - ESP_ERR_NVS_INVALID_HANDLE: Invalid handle
 *     - ESP_ERR_NVS_INVALID_NAME: Key name is invalid
 *     - ESP_ERR_NVS_NOT_ENOUGH_SPACE: Not enough space in NVS partition
 *     - ESP_ERR_NVS_VALUE_TOO_LONG: Data size exceeds maximum allowed

 */
esp_err_t nvs_save_data(const char *key, const void *data, size_t data_size);

/**
 * @brief Load data from NVS (Non-Volatile Storage)
 *
 * Retrieves previously stored binary data from NVS using the specified key.
 *
 * @param[in] key String identifier for the stored data (max 15 characters)
 * @param[out] data Pointer to buffer where loaded data will be stored
 * @param[in] data_size Size of the destination buffer in bytes
 *
 * @return
 *     - ESP_OK: Data loaded successfully
 *     - ESP_ERR_NVS_NOT_INITIALIZED: NVS not initialized (call nvs_init_storage first)
 *     - ESP_ERR_NVS_NOT_FOUND: Key not found in NVS
 *     - ESP_ERR_NVS_INVALID_NAME: Key name is invalid
 *     - ESP_ERR_NVS_INVALID_LENGTH: Stored data size doesn't match requested size
 */
esp_err_t nvs_load_data(const char *key, void *data, size_t data_size);

#ifdef __cplusplus
}
#endif
#endif /* MAIN_SYSTEM_NVS_UTILS_H_ */
