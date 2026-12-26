/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* M5Stack Cardputer ADV (ESP32-S3FN8) pins: ST7789V2 240x135 on SPI2, TCA8418 keyboard on the system I2C,
 * battery voltage divider on ADC1 channel 10. From M5Stack's Cardputer ADV pin chart and the xiaozhi-esp32
 * board file (see docs/getting-started.md). G8/G9 are the shared system I2C (keyboard, IMU, ES8311): never
 * drive them as GPIO. G38 is the display backlight and the RGB LED's power enable (left high). */
#ifndef CARDPUTER_PINS_H_
#define CARDPUTER_PINS_H_

#define CP_LCD_MOSI 35
#define CP_LCD_SCK  36
#define CP_LCD_CS   37
#define CP_LCD_DC   34
#define CP_LCD_RST  33
#define CP_LCD_BL   38   /* backlight; also the RGB-LED power enable on StampS3A */

#define CP_LCD_W    240
#define CP_LCD_H    135
#define CP_LCD_PCLK_HZ 40000000

#define CP_KBD_SDA  8
#define CP_KBD_SCL  9
#define CP_KBD_INT  11
#define CP_KBD_ADDR 0x34

/* The ES8311 codec (address on the system I2C) and its I2S; from M5Unified and M5Cardputer, as the microSD's pins. */
#define CP_CODEC_ADDR 0x18
#define CP_I2S_BCLK 41
#define CP_I2S_WS   43
#define CP_I2S_DOUT 42

#define CP_SD_SCK   40
#define CP_SD_MISO  39
#define CP_SD_MOSI  14
#define CP_SD_CS    12

#define CP_BTN_G0   0    /* the side button, low when pressed; the boot strap at reset only */

#define CP_BATT_ADC 10   /* battery voltage divider (ADC1 ch 10) */

#endif
