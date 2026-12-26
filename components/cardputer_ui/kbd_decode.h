/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* TCA8418 key events of the Cardputer ADV -> screen keys. Pure C, host-testable (tests/kbd_decode_test.c). */
#ifndef KBD_DECODE_H_
#define KBD_DECODE_H_

#include <stdbool.h>
#include <stdint.h>

#include "ui_state.h"

struct kbd_mods { bool fn, shift; };	/* held now */

/* One KEY_EVENT byte: bit 7 pressed, bits 6..0 the key, 1 + matrix row * 10 + matrix column. UI_KEY_NONE for a
 * release, a modifier (kept in *mods) or a key the screens do not use. */
struct ui_event kbd_decode(struct kbd_mods *mods, uint8_t ev);

/* A push button read on each edge of its pin: true for a press, not for the contacts' bounce. */
struct btn { uint32_t up_ms; bool down; };
bool btn_edge(struct btn *b, uint32_t now_ms, bool down);

#endif
