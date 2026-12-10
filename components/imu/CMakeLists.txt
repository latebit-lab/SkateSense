idf_component_register(
    SRCS "imu.c" "mpu6050.c" "lsm6dsv32x.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_common
    PRIV_REQUIRES
        esp_driver_i2c
        esp_driver_gpio
        esp_timer
        heap
        log
        app_common
        flash_storage
)
