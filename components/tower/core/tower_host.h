/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Internet through the PC: IPv4 packets between the cell's phones and scripts/lab/internet.py, over the console's USB
 * port. Only in a build with TOWER_HOST (the lab builds). Shared by the 4G and the 5G cell; no task, no queue: all of it
 * runs in the cell's task, inside tower_host_up() and tower_host_down().
 *
 *   board -> PC, console lines: "ip+" and up to 24 bytes of a phone's packet in hex, "ip-" and the next ones; and "ip? 1020":
 *       a packet for a phone may come, of at most so many bytes
 *   PC -> board, one answer to each question: the size (2 bytes), the packet; size 0: there is none, but I am here
 * A silent PC costs no connection: the phones' packets are dropped. After 30 questions without an answer, one a second, the
 * path is off and the cell refuses them as it always did (tower_answer_ip). */
#ifndef TOWER_HOST_H_
#define TOWER_HOST_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The largest packet, told to the phone in the attach and to the PC in every question: what the RLC takes behind two bytes
 * of PDCP (1020 in the 4G cell, seven of its blocks). */
#include "s3_lte_dl.h"
enum { TOWER_HOST_MTU = S3_LTE_RLC_SDU_BYTES - 2 };

/* on: the PC forwards. up: a phone's packet for the PC. down: a packet from the PC for the phone with address ue, into
 * ip; its size, 0 for none. Call it every frame or so while the phone has nothing else to get. */
bool tower_host_on(void);
void tower_host_up(const uint8_t *ip, size_t size);
size_t tower_host_down(const uint8_t ue[4], uint8_t *ip, size_t capacity);

/* What the PC sends outside of these answers (a line typed at the console), byte by byte; NULL: dropped. */
extern void (*tower_host_console)(uint8_t c);

#endif
