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
  ui_hint_row("<> page  enter act  ? help", row);
  if (row[UI_COLS] != 0) fail++;
  printf(fail ? "%d FAILED\n" : "ui layout ok\n", fail);
  return fail ? 1 : 0; }
