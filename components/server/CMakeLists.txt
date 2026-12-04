idf_component_register(
    SRCS "http_server.c" "wifi_app.c" "skate_api.c"
    INCLUDE_DIRS "."
    EMBED_FILES
        "webpage/favicon.ico"
        "webpage/index.html"
        "webpage/app.js"
        "webpage/board3d.js"
        "webpage/app.css"
        "webpage/icons.svg"
    REQUIRES
    	esp_wifi
    	esp_http_server
    	nvs_flash
    	flash_storage
    	lwip
    	esp_netif
    	cjson
    	esp_timer
    	app_update
    	esp_partition
    	app_common
    	imu
    	recorder
    	classifier
    	esp_app_format
)
