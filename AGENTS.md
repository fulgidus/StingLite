# StingLite

## 1. Purpose and non-goals
StingLite is a fork of `jonathanmuller/NoModem`: an ESP32-S3 LTE receiver turned into a cheap,
passive cell-site auditor. It finds LTE cells and judges them from the broadcast: the SIB3/5/6/7
cell-reselection priorities (a legacy priority above LTE = 2G downgrade), SIB1 anomalies, null
cipher, redirect, IMSI request, a per-cell verdict and a summary line.
- Not a modem, not a phone: no SIM, no attach, no transmit, no lab, nothing from `private/`.
- The fork's own goal is ~half of EFF Rayhunter on ~10 EUR of hardware (SuperMini + antenna).
- Upstream NoModem wants a modem (phone/cell/lab); do not import that work into this fork.
- Work on `main` unless you are building a specific feature; upstream PRs come from their own
  branch and must stay fork-neutral.

## 2. Hardware: board, pin, variants
Base is ESP32-S3 only. Two boards are supported through one Kconfig choice:
- `CONFIG_CELL_SCAN_BOARD_SUPERMINI` (default): WS2812 RGB LED on GPIO48 (`VERDICT_LED_GPIO=48`).
- `CONFIG_CELL_SCAN_BOARD_CARDPUTER` (M5Stack Cardputer ADV, ESP32-S3FN8, 8 MB, **no PSRAM**):
  display ST7789 240x135 on SPI2 (MOSI 35, SCK 36, CS 37, DC 34, RST 33, BL 38); TCA8418 keyboard
  on the system I2C at 0x34 (SDA 8, SCL 9, INT 11); battery on ADC1 ch10. `VERDICT_LED_GPIO=-1`
  (no WS2812; G38 only powers the LED). Pins live in `components/cardputer_ui/include/cardputer_pins.h`.
- Do not drive G8/G9 as GPIO (IMU and ES8311 share that bus).
- 15/20 MHz cells need PSRAM, so the Cardputer reads only 10 MHz cells at `details` level.
- Both boards run on real hardware: the SuperMini and the Cardputer ADV have been tested on the
  board (scans, screen and keys on the Cardputer).

## 3. Toolchain: version and path of ESP-IDF, setup
- ESP-IDF **v6.1.1**, the version CI builds with (`espressif/idf:v6.1.1`). Set `$IDF_PATH` to that
  checkout (no fixed path: `export IDF_PATH=<your esp-idf-v6.1.1 checkout>`) and run
  `. "$IDF_PATH/export.sh"` once per shell.
- Everything is vendored: `IDF_COMPONENT_MANAGER=0`, no network at configure, no component manager.
- Host tests need only `cc` (and `make`); no ESP-IDF, no radio.
- Regenerating SIB golden vectors needs `asn1tools` (`scripts/gen_sib_vectors.py`,
  `RRC_ASN=tests/vectors/rrc_8_6_0.asn`); not needed to build or run the tests.

## 4. Commands
```sh
# once per shell (from the repo root)
export IDF_PATH=<your esp-idf-v6.1.1 checkout>
. "$IDF_PATH/export.sh"
# host tests
make -C tests test && make -C tests clean
# scanner, SuperMini (4 MB)
cd apps/cell_scan && idf.py -B build set-target esp32s3 && idf.py -B build build
# scanner, Cardputer ADV app bin for the M5 Launcher -> cell_scan-cardputer.bin at the repo root
sh scripts/make_cardputer_bin.sh
# console on UART0 instead of native USB (CH343/CP2102 boards), new sdkconfig needed
idf.py -D CONSOLE_UART=1 -B build set-target esp32s3 build
idf.py -B build -p /dev/ttyACM0 flash monitor
```
`no_tx.cmake` runs as POST_BUILD on every `cell_scan` link and fails if a TX symbol is present.

## 5. Code map
- `apps/cell_scan/main/scan.c` — the scan loop, SI-window sweep, table/JSON output, `scan_prio`.
- `apps/cell_scan/main/sib1.c` — SIB1 parser of the scanner; `sib1_cell(b, size, out, sched)`.
- `apps/cell_scan/main/scan_verdict.c` — all verdict rules; host-buildable, no ESP-IDF deps.
- `apps/cell_scan/main/verdict_led.c` — the LED surface (`-1` = off).
- `components/common/lte_phy/system_info.c` — `esp_sdr_si_scan`, SIB3/5/6/7 parsers.
- `components/modem/phy10/phy10_si.c` — SI read on the wire (period guard, 320-byte buffer).
- `components/cardputer_ui/` — display, keyboard, battery, UI state (`ui_layout`, `ui_state`).
- `tests/` — host tests (`Makefile` lists them); golden vectors are hex constants.
- `scripts/gen_sib_vectors.py` — regenerates the golden vectors from the TS 36.331 ASN.1.

## 6. Hard constraints
- Receive-only: `no_tx.cmake` must pass; no SIM, no softsim, no TX anywhere in `cell_scan`.
- Base ESP32-S3; the radio reaches ~1840-2780 MHz, so bands 8/20/28 are out of reach.
- Verdict rules stay in `scan_verdict.c` and are host-tested.
- **Never weaken a host test to make a feature pass.** Change the test when the spec changes, not
  to close the feature.
- Upstream PRs stay fork-neutral (no README.it, no fork roadmap/CI, no fork packaging, no
  `tests/vectors/rrc_8_6_0.asn`); fork-only files live on this fork's `main`.
- Docs go in the same commit as the code. Conventional commits, no AI attribution.
- The golden vectors are generated with `asn1tools`, never hand-written.

## 7. Known pitfalls: symptom -> cause -> solution
- `SIB1 schedulingInfoList` with an unknown SIB (SIB19+): parse loses PLMN/TAC -> the SIB-Type
  extension was read as 6 bits -> read it as a normally small whole number (X.691 11.4) and skip it
  (`norm_small` in `sib1.c` and `system_info.c`).
- Cardputer build claims GPIO33-37 / display dead -> `sdkconfig.defaults` enables octal PSRAM,
  which claims the display pins -> `sdkconfig.cardputer.defaults` disables `CONFIG_SPIRAM` (kept).
- Cardputer screen and keys eat internal RAM the radio needs -> driver code in IRAM ->
  `CONFIG_SPI_MASTER_ISR_IN_IRAM=n`, `CONFIG_I2C_MASTER_ISR_HANDLER_IN_IRAM=n` in the cardputer defaults.
- No console on a CH343/CP2102 board -> console went to native USB -> build with `-D CONSOLE_UART=1`
  (new sdkconfig, so `set-target` after it).
- Board doesn't start the radio after a change -> internal RAM misaligned for the PLL -> the
  Cardputer build runs `iram_align.cmake` and links `iram_align.S`.
- It builds but nothing happens on the board -> a build log does not test hardware; a hardware
  claim needs the owner's board run.

## 8. Definition of done
- `make -C tests test` all pass (0 FAIL), `make -C tests clean` done.
- `cell_scan` builds 0 warnings for both SuperMini and Cardputer; `no_tx.cmake` passes.
- Other apps still build: `lte_sockets`, `mhz20`, `cell_tower` (CI matrix).
- A new feature has a host test; a changed behaviour has the golden vector updated from ASN.1.
- `git status --short` clean; worktree temp dirs removed; docs updated in the same commit.
- A build is not a board test: do not report hardware behaviour you have not run on the board.
