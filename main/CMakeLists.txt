idf_component_register(SRCS "app_main.c"
                       PRIV_REQUIRES spi_flash driver esp_adc lwip esp_netif esp_eth esp_timer esp_event
                       INCLUDE_DIRS "")
