/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The verdict LED: an addressable WS2812 RGB LED on the ESP32-S3 SuperMini (data in on GPIO48, GRB order,
 * 3.3 V powered) that shows the last scan's verdict so the board tells by itself, no serial console.
 * A plain red LED shares GPIO48 on many SuperMini batches (1k resistor to GND), so it lights red too.
 * No LED when CONFIG_VERDICT_LED_GPIO is negative or the board has no LED: the console line stays the
 * surface. Host-buildable decision: verdict_led_rgb() (the colour for a scan result), no ESP-IDF. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "scan_verdict.h"

/* 0xRRGGBB the LED shows for a scan: red for prefers legacy, amber for legacy only or a soft hint
 * (incomplete SIB1, an anomaly, an identity mismatch), green for a clean scan with cells, off for no cells. */
uint32_t verdict_led_rgb(bool any_cell, bool flagged, bool pref_legacy);

#if defined(ESP_PLATFORM)
/* Create the LED's RMT channel (once; no-op if disabled) and show a colour (0xRRGGBB). */
int verdict_led_init(void);
void verdict_led_show(uint32_t rgb);
#endif
