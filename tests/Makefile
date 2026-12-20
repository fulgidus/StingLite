# Host-side tests (no ESP-IDF, no radio). Run from the repo root: `make -C tests` or `make -C tests test`.
CC ?= cc
CFLAGS ?= -std=c11 -O0 -Wall -Wextra -fno-strict-aliasing
INC := -I . -I ../components/lte_phy/include -I ../components/lte_phy
LTE_PHY := ../components/lte_phy/system_info.c

all: sib_golden sib1_golden sib1_app_golden scan_verdict_test sib1_incomplete_test

sib_golden: sib_golden_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

sib1_golden: sib1_golden_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

sib1_app_golden: sib1_app_golden_test.c ../apps/cell_scan/main/sib1.c
	$(CC) $(CFLAGS) -I ../apps/cell_scan/main $^ -o $@

scan_verdict_test: scan_verdict_test.c ../apps/cell_scan/main/scan_verdict.c
	$(CC) $(CFLAGS) -I ../apps/cell_scan/main $^ -o $@

sib1_incomplete_test: sib1_incomplete_test.c ../apps/cell_scan/main/sib1.c ../apps/cell_scan/main/scan_verdict.c
	$(CC) $(CFLAGS) -I ../apps/cell_scan/main $^ -o $@

test: sib_golden sib1_golden sib1_app_golden scan_verdict_test sib1_incomplete_test
	./sib1_golden
	./sib_golden
	./sib1_app_golden
	./scan_verdict_test
	./sib1_incomplete_test

clean:
	rm -f sib_golden sib1_golden sib1_app_golden scan_verdict_test sib1_incomplete_test

.PHONY: all test clean
