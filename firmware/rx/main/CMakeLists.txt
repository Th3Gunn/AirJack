idf_component_register(
    SRCS "rx.c"
    PRIV_REQUIRES esp_driver_i2s esp_driver_gpio esp_wifi esp_netif esp_event nvs_flash
    INCLUDE_DIRS "."
)