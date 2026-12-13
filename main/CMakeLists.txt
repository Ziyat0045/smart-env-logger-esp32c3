idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        ssd1306
        nvs_flash
        esp_event
        esp_netif
        esp_wifi
        esp_driver_gpio
)