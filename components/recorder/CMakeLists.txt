idf_component_register(
    SRCS "recorder.c" "dataset_store.c" "labels.c" "sense_base64.c"
    INCLUDE_DIRS "include"
    REQUIRES imu freertos esp_common
    PRIV_REQUIRES
        app_common
        flash_storage
        esp_timer
        heap
        log
        vfs
        esp_rom
)
