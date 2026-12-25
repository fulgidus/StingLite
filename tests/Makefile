# Host-side tests (no ESP-IDF, no radio). Run from the repo root: `make -C tests` or `make -C tests test`.
CC ?= cc
CFLAGS ?= -std=c11 -O0 -Wall -Wextra -fno-strict-aliasing
INC := -I . -I ../components/common/lte_phy/include -I ../components/common/lte_phy -I ../components/common/esp_sdr/include
LTE_PHY := ../components/common/lte_phy/system_info.c

all: sib_golden sib1_golden sib1_app_golden si_reader_test

sib_golden: sib_golden_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

sib1_golden: sib1_golden_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

sib1_app_golden: sib1_app_golden_test.c ../apps/cell_scan/main/sib1.c
	$(CC) $(CFLAGS) $(INC) -I ../apps/cell_scan/main $^ -o $@

si_reader_test: si_reader_test.c $(LTE_PHY)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

test: sib_golden sib1_golden sib1_app_golden si_reader_test
	./sib1_golden
	./sib_golden
	./sib1_app_golden
	./si_reader_test

clean:
	rm -f sib_golden sib1_golden sib1_app_golden si_reader_test

.PHONY: all test clean
