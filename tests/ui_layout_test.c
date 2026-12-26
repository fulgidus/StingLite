#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "ui_layout.h"
int main(void) { int fail = 0;
  char row[UI_COLS + 1];
  if (UI_CONTENT_ROWS != 9) fail++;
  if (ui_pages(0) != 1 || ui_pages(9) != 1 || ui_pages(10) != 2 || ui_pages(18) != 2 || ui_pages(19) != 3) fail++;
  int first = -1; if (ui_page_lines(19, 2, &first) != 1 || first != 18) fail++;
  if (ui_top_row("cell_scan", 72, false, row) != 0) fail++;
  if (strlen(row) != UI_COLS || strcmp(row + UI_COLS - 3, "72%") != 0) fail++;
  if (ui_top_row("cell_scan", 7, true, row) != 0 || strcmp(row + UI_COLS - 3, "7%+") != 0) fail++;
  struct ui_batt b = ui_batt_icon(72, false); if (b.cells != 2 || b.bolt) fail++;
  b = ui_batt_icon(7, true);                   if (b.cells != 0 || !b.bolt) fail++;
  b = ui_batt_icon(100, false);                if (b.cells != 3) fail++;
  /* The battery: noise and a slow fall are no charge; a slow rise is, until it is unplugged; the recovery after a scan is not. */
  { struct batt_trend t = {0}; int64_t s = 100; int up = -1;
    for (int i = 0; i < 600; i++, s += 2) { batt_trend_add(&t, 3900 - i / 30 + (i * 7 % 9 - 4), s); if (t.rising) { fail++; break; } }
    for (int i = 0; i < 600; i++, s += 2) { batt_trend_add(&t, 3880 + i / 15 + (i * 7 % 9 - 4), s); if (t.rising && up < 0) up = i * 2; }
    if (up < 0 || up > 480 || !t.rising) { printf("FAIL: a slow rise %d s\n", up); fail++; }
    for (int i = 0; i < 60; i++, s += 2) batt_trend_add(&t, 3880, s);
    if (t.rising) { printf("FAIL: unplugged\n"); fail++; }
    s += 600;
    for (int i = 0; i < 300; i++, s += 2) batt_trend_add(&t, i < 10 ? 3820 + i * 4 : 3860, s);
    if (t.rising) { printf("FAIL: after a scan\n"); fail++; } }
  ui_hint_row("<> page  enter act  ? help", row);
  if (row[UI_COLS] != 0) fail++;
  printf(fail ? "%d FAILED\n" : "ui layout ok\n", fail);
  return fail ? 1 : 0; }
