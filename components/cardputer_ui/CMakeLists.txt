# cardputer_ui: the M5Stack Cardputer ADV screen (ST7789 240x135 over SPI2), the TCA8418 keyboard over the
# system I2C, the battery indicator (ADC1 ch 10) and the screen state machine. The pure part (ui_layout.c,
# ui_logo.c, ui_png.c, ui_state.c) is also built by the host tests; the drivers are ESP-IDF only (#if defined(ESP_PLATFORM)).
idf_component_register(SRCS "ui_layout.c" "ui_logo.c" "ui_png.c" "ui_state.c" "kbd_decode.c" "cardputer_display.c" "cardputer_kbd.c"
                            "cardputer_batt.c" "cardputer_sound.c" "sound_tones.c" "cardputer_sd.c" "serial_tail.c" "cardputer_sleep.c" "cardputer_ui.c"
                       INCLUDE_DIRS "." "include"
                       REQUIRES esp_lcd esp_driver_spi esp_driver_gpio esp_driver_i2c esp_driver_i2s esp_driver_sdspi esp_driver_ledc esp_hw_support fatfs sdmmc
                                esp_adc esp_timer
                       PRIV_REQUIRES driver)
