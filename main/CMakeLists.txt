idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        app_common
        flash_storage
        server
        imu
        recorder
        esp_netif
        esp_app_format
        esp_system
        esp_timer
        heap
        log
)
