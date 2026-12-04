idf_component_register(
    SRCS "recorder.c" "dataset_store.c" "labels.c" "sense_base64.c" "test_log.c"
    INCLUDE_DIRS "include"
    REQUIRES imu freertos esp_common
    PRIV_REQUIRES
        app_common
        classifier
        flash_storage
        esp_timer
        heap
        log
        vfs
        esp_rom
)
