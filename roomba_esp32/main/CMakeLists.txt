idf_component_register(
    SRCS "server_bridge.cpp" "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES 
        lidar 
        roomba
        log 
        freertos 
        nvs_flash 
        esp_wifi 
        esp_http_client 
        esp_https_ota 
        bootloader_support
        app_update
        esp_app_format
)
