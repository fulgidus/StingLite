# Host-side tests (no ESP-IDF, no radio). Run from the repo root: `make -C tests` or `make -C tests test`.
CC ?= cc
CFLAGS ?= -std=c11 -O0 -Wall -Wextra -fno-strict-aliasing
INC := -I . -I ../components/common/lte_phy/include -I ../components/common/lte_phy -I ../components/common/esp_sdr/include
LTE_PHY := ../components/common/lte_phy/system_info.c
SCAN_VERDICT := ../apps/cell_scan/main/scan_verdict.c
SIB1_APP := ../apps/cell_scan/main/sib1.c

TESTS := sib_golden sib1_golden sib1_app_golden scan_verdict_test sib1_incomplete_test sib1_anomaly_test si_schedule_test priority_hint_test identity_check_test verdict_led_test mib_combine_test rnti_chase_test foreign_dl_test imsi_request_test sib1_wide_test sib1_tdd_test mib_accept_test si_reader_test ui_layout_test ui_logo_test ui_png_test ui_state_test kbd_decode_test scan_log_test sound_tones_test serial_tail_test known_test busy_line_test

all: $(TESTS)

sib_golden: sib_golden_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

si_reader_test: si_reader_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

sib1_golden: sib1_golden_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

sib1_app_golden: sib1_app_golden_test.c $(SIB1_APP)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

scan_verdict_test: scan_verdict_test.c $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

sib1_incomplete_test: sib1_incomplete_test.c $(SIB1_APP) $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

sib1_anomaly_test: sib1_anomaly_test.c $(SIB1_APP) $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

si_schedule_test: si_schedule_test.c $(SIB1_APP) $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

priority_hint_test: priority_hint_test.c $(LTE_PHY) $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

identity_check_test: identity_check_test.c $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

verdict_led_test: verdict_led_test.c $(SCAN_VERDICT) ../apps/cell_scan/main/verdict_led.c
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

mib_combine_test: mib_combine_test.c $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

rnti_chase_test: rnti_chase_test.c $(SCAN_VERDICT) $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

foreign_dl_test: foreign_dl_test.c ../components/modem/lte_ue/s3_lte_dl.c
	$(CC) $(CFLAGS) -I ../components/modem/lte_ue -I ../components/common/lte_sec/include $^ -o $@

imsi_request_test: imsi_request_test.c $(SCAN_VERDICT) ../components/modem/lte_ue/s3_lte_dl.c ../components/modem/lte_ue/s3_lte_nas.c ../components/common/lte_sec/s3_lte_sec.c
	$(CC) $(CFLAGS) -I ../apps/cell_scan/main -I ../components/modem/lte_ue -I ../components/common/lte_sec/include $^ -o $@

sib1_wide_test: sib1_wide_test.c $(SIB1_APP) $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

sib1_tdd_test: sib1_tdd_test.c $(SIB1_APP)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

mib_accept_test: mib_accept_test.c $(SCAN_VERDICT)
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

ui_layout_test: ui_layout_test.c ../components/cardputer_ui/ui_layout.c
	$(CC) $(CFLAGS) -I ../components/cardputer_ui $^ -o $@

ui_logo_test: ui_logo_test.c ../components/cardputer_ui/ui_logo.c
	$(CC) $(CFLAGS) -I ../components/cardputer_ui $^ -o $@

ui_png_test: ui_png_test.c ../components/cardputer_ui/ui_png.c
	$(CC) $(CFLAGS) -I ../components/cardputer_ui $^ -o $@

ui_state_test: ui_state_test.c ../components/cardputer_ui/ui_state.c
	$(CC) $(CFLAGS) -I ../components/cardputer_ui $^ -o $@

busy_line_test: busy_line_test.c ../apps/cell_scan/main/busy_line.c
	$(CC) $(CFLAGS) -I ../apps/cell_scan/main $^ -o $@

known_test: known_test.c ../apps/cell_scan/main/known.c ../apps/cell_scan/main/wall_clock.c
	$(CC) $(CFLAGS) -I ../apps/cell_scan/main $^ -o $@

kbd_decode_test: kbd_decode_test.c ../components/cardputer_ui/kbd_decode.c
	$(CC) $(CFLAGS) -I ../components/cardputer_ui $^ -o $@

scan_log_test: scan_log_test.c ../apps/cell_scan/main/scan_log.c $(SCAN_VERDICT) ../apps/cell_scan/main/wall_clock.c
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

serial_tail_test: serial_tail_test.c ../components/cardputer_ui/serial_tail.c
	$(CC) $(CFLAGS) -I ../components/cardputer_ui $^ -o $@

sound_tones_test: sound_tones_test.c ../components/cardputer_ui/sound_tones.c
	$(CC) $(CFLAGS) $(INC) -I ../components/cardputer_ui $^ -o $@ -lm

test: $(TESTS)
	./sib1_golden
	./sib_golden
	./sib1_app_golden
	./scan_verdict_test
	./sib1_incomplete_test
	./sib1_anomaly_test
	./si_schedule_test
	./priority_hint_test
	./identity_check_test
	./verdict_led_test
	./mib_combine_test
	./rnti_chase_test
	./foreign_dl_test
	./imsi_request_test
	./sib1_wide_test
	./sib1_tdd_test
	./mib_accept_test
	./si_reader_test
	./ui_layout_test
	./ui_logo_test
	./ui_png_test
	./ui_state_test
	./kbd_decode_test
	./known_test
	./busy_line_test
	./scan_log_test
	./sound_tones_test
	./serial_tail_test

clean:
	rm -f $(TESTS)

.PHONY: all test clean
