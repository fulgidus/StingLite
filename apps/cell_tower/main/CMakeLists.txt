idf_component_register(SRCS "app_main.c"
                       INCLUDE_DIRS "."
                       REQUIRES enb esp_sdr sdr_os esp_timer board_xtal nvs_flash)
