idf_component_register(SRCS "hello_world_main.c" "ds3231.c"
                       PRIV_REQUIRES spi_flash
                       REQUIRES
                            nvs_flash
                            esp_wifi
                            esp_event
                            esp_netif
                            driver
                            lwip
                       INCLUDE_DIRS "")
