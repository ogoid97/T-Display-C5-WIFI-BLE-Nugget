idf_component_register(
    SRCS "main.c" "wifi_monitor.c" "ble_monitor.c"
    INCLUDE_DIRS "."
    REQUIRES esp_lcd heap log esp_wifi nvs_flash esp_event esp_netif bt
)
