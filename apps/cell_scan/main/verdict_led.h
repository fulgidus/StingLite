/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The verdict LED: an addressable WS2812 RGB LED on the ESP32-S3 SuperMini (data in on GPIO48, GRB order,
 * 3.3 V powered) that shows the last scan's verdict so the board tells by itself, no serial console.
 * A plain red LED shares GPIO48 on many SuperMini batches (1k resistor to GND), so it lights red too.
 * No LED when CONFIG_VERDICT_LED_GPIO is negative or the board has no LED: the console line stays the
 * surface. Host-buildable decisions: verdict_led_rgb() (the colour for a scan result) and the animation
 * steps (verdict_led_plan / verdict_led_rainbow), no ESP-IDF. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "scan_verdict.h"

/* The LED states (0xRRGGBB):
 *   green   clean scan: every cell heard was read, nothing odd
 *   white   nothing odd, but at least one cell was heard and not read (no SIB1): no all-clear
 *   amber   a possible problem: a soft hint (incomplete SIB1, an anomaly, an identity mismatch) or
 *           legacy only (legacy advertised, no LTE priority)
 *   red     a problem: prefers legacy, or a captured handshake with a stripped cipher
 *   blue    a clean handshake was captured (worn for a few seconds, then the verdict shows again)
 *   off     no cells heard */
enum verdict_led_state {
	VERDICT_LED_OFF = 0x000000,
	VERDICT_LED_GREEN = 0x00ff00,
	VERDICT_LED_WHITE = 0x404040, /* three LEDs in one: a quarter of the level, no glare */
	VERDICT_LED_AMBER = 0xffa000,
	VERDICT_LED_RED = 0xff0000,
	VERDICT_LED_BLUE = 0x0000ff,
};

/* A handshake seen on the air, from the downlink capture (no SIM, no TX):
 *   HS_NONE         none this scan
 *   HS_CLEAN        a UE connected (RRC connection set-up) and encryption was turned on
 *   HS_NULL_CIPHER  SecurityModeCommand with EEA0: encryption turned off (alarming) */
enum verdict_handshake {
	VERDICT_HS_NONE = 0,
	VERDICT_HS_CLEAN,
	VERDICT_HS_NULL_CIPHER,
};

/* 0xRRGGBB the LED holds for a scan, from the detection engine's verdict (scan_verdict.h):
 *   cipher_stripped / identity_asked / redirect / downgrade -> red
 *   legacy_only / hint                                      -> amber
 *   not_read                                                -> white (blue as for clean)
 *   clean (with cells)                                      -> green (blue for a clean handshake pulse)
 *   no cells                                                -> off
 * A null cipher handshake (hs) is red too, a clean one is shown as the blue pulse. */
uint32_t verdict_led_rgb(enum scan_cell_verdict v, bool any_cell, enum verdict_handshake hs);

/* The animation shown by the firmware, one step at a time (a step is a colour and how long to keep it):
 *   startup    a fast rainbow sweep once (before the first scan)
 *   verdict    green / white / amber / red / off, steady
 *   handshake  a short blue pulse after a capture, then back to the verdict */
enum {
	VERDICT_STEP_MS = 120,         /* one rainbow step */
	VERDICT_STEP_STARTUP = 12,     /* the rainbow: 12 * 120 ms = 1.44 s */
	VERDICT_STEP_BLUE_SECONDS = 5, /* the blue pulse after a clean handshake */
};

struct verdict_step {
	uint32_t rgb;
	unsigned ms;
};

/* One step of the startup rainbow (i, 0..VERDICT_STEP_STARTUP-1). */
struct verdict_step verdict_led_rainbow(int i);
/* The steps after a scan: one verdict step, and, if a clean handshake was captured, the blue pulse with
 * its return to the verdict. Returns the number of steps (1 without the pulse, 2 with). */
int verdict_led_plan(enum scan_cell_verdict v, bool any_cell, enum verdict_handshake hs,
		     struct verdict_step out[2]);

#if defined(ESP_PLATFORM)
/* Create the LED's RMT channel (once; no-op if disabled) and show a colour (0xRRGGBB). */
int verdict_led_init(void);
void verdict_led_show(uint32_t rgb);
/* Run the startup rainbow once (blocking about 1.4 s), then leave the LED off. */
void verdict_led_startup(void);
/* Show the steps of verdict_led_plan() (blocking the blue pulse when present). */
void verdict_led_run(enum scan_cell_verdict v, bool any_cell, enum verdict_handshake hs);
#endif
