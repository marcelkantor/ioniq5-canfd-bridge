idf_component_register(
    SRCS "main.c" "hyundai_canfd_mdps.c" "bridge_web_ota.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_twai esp_driver_gpio esp_timer freertos log
             esp_wifi esp_event esp_netif nvs_flash esp_http_server esp_app_format
)