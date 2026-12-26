# Getting started

Two ways in: **with just a board** (the cell scanner: receive only, no SIM, works anywhere), then **with a lab**
(signing in, sockets, 20 MHz, the test cell: transmits, lab only).

## With just a board: the cell scanner

`apps/cell_scan` lists the LTE cells the board hears and measures the board's crystal. It contains no transmit
code (the build checks the image and stops if any is linked), so an antenna is fine here. Receiving the broadcast
part of LTE is allowed in most countries; check your local rules.

You need any ESP32-S3 board with 4 MB flash or more (a WROOM dev kit is the easiest) and its native USB port (often marked "USB"). The PCB
antenna hears strong cells; a "-1U" kit with an external antenna hears more.

**Flash it** from the browser: open the [flash page](https://jonathanmuller.github.io/NoModem/) in
Chrome or Edge, plug the board in, press Install (leave "erase" unticked to keep a stored crystal value). Or build
it with ESP-IDF v6.1.1:

```sh
. ~/esp/esp-idf-v6.1.1/export.sh
cd apps/cell_scan
idf.py set-target esp32s3
idf.py build flash monitor
```

If the board's only USB port goes through a USB-UART chip (CH343, CP2102) instead of the S3's native USB, use
`idf.py -D CONSOLE_UART=1 set-target esp32s3`: the console then runs on UART0 (115200 baud), the port that chip
gives you.

**Commands** at the `lte>` prompt:

| Command | What |
|---|---|
| `scan` | Every 100 kHz of the FDD downlink bands the radio reaches (1840-1880, 1930-2020, 2110-2200, 2350-2360, 2620-2690 MHz); `stop` (or Ctrl-C) ends it (every `scan` form), the table then shows what it found so far |
| `scan <band>` | One band, e.g. `scan 1` |
| `scan <from> <to>` | A range in MHz, e.g. `scan 2110 2170` |
| `monitor <from> <to>` / `monitor` | The same scan again and again until `stop`: the table stays, each pass reads its cells again. `monitor on` / `monitor off` makes every full `scan` do this (kept in flash) |
| `known` / `known clear` | The cells and frequencies a scan listens to first: where a cell was read, and those its SIB5 names as neighbours, with the date each was last heard and how many scans in a row missed it. Kept in flash (Cardputer: on the SD card), so they show where the board was; `clear` forgets them. A cell goes 7 days after it was last heard, or, where no date can tell, after 10 scans that listened there and did not hear it |
| `settime <time>` / `settime` | Sets the clock (UTC, or with the hours ahead of it): `settime 2026-12-25 11:22 +1`; from a computer `echo "settime $(date +%s)" > /dev/ttyACM0` in a second terminal. Without a time: what it is and how to set it. A cell that broadcasts SIB16 sets it too. Lost when the power goes |
| `pause <seconds> [deep\|light]` / `pause off` / `pause` | Cardputer: a monitor's pause after each scan, 5 seconds to a day, and the chip's sleep in it; alone: what is set and how the last pause went |
| `screen dim <seconds>` / `screen off <seconds>` / `screen` | Cardputer: when the screen dims and when it goes off without a key: 5, 10, 15, 20, 30, 60, 120, 180, 300 or `never` |
| `stop` | Ends a scan, a monitor or a lock; so do Ctrl-C and the Cardputer's G0. Other keys do nothing. While it runs, `status`, `cells`, `known`, `logs`, `settime`, `xtal`, `heap`, `version`, `help`, `screenshot`, `screen`, `pause` and `monitor on`/`off` answer between two groups of points (a cell being read is finished first); the rest asks for `stop` |
| `status` | What runs and how far it is, the cells so far, the clock |
| `cells` | The table of the last scan, or of the running one so far |
| `screenshot` | Cardputer: the screen as a PNG in base64; `scripts/screenshot.py` asks for it and saves it |
| `logs` / `logs <file> [lines]` | Cardputer: the files on the SD card / the last 40 lines of one, or that many (0: all). A key stops it |
| `help` | The commands, a line each |
| `nr` / `nr <band>` / `nr <MHz>` | 5G NR cells (n1, n3 above 1840 MHz, n7, n25, n30, n34, n38-n41, n66, n70): SSB frequency, PCI, signal and the MIB. Faster after an LTE `scan` has stored the crystal. No SIB1, so no operator name |
| `lock <MHz> [PCI]` | Signal meter for the strongest cell there (or that PCI), a line about every second until `stop` |
| `xtal` / `xtal set <ppb>` / `xtal clear` | Show / store by hand (a value you measured, e.g. with `ppb` below and `lock`) / forget the crystal correction |
| `selftest` | Made-up cells through the detector: should end with `0 wrong` and `0 phantoms` |
| `diag <MHz>` | One raster point with every step of the search printed (the crystal value is not stored) |
| `ppb <value>` | Sets the crystal correction (ppb, positive when the board's clock runs high) until the next reset, without storing it: for a board whose cells never give a MIB. A steady `lock` offset of +46.9 kHz at 2137.5 MHz is `ppb -21941` |
| `gain <index>` | Fixed receive gain, an index into the radio's gain table, not dB (the start sets 40; `-1` hands it to the radio's AGC) |
| `heap` | Free internal RAM, its low point, the unused stack of the scan task, and how full the flash store (NVS) is |

**How it listens:** each capture holds 16 MHz, so one is searched for 91 raster points at once, and each point is heard
twice in each of the 6 slots that cover the PSS. Two weak traces at the same place are followed up at once: the board tunes there and
adds up to 20 synchronization signals until they give a cell number or nothing. A signal that gives no cell is tried up to
four more times, and so is the place an image points to (16, 32 or 48 MHz away). The first cell with a MIB is also measured
3 MHz off the tuning; a board that hears badly there goes back to one point per capture. A signal that is dropped is
printed with its reason. On made-up cells that fade, with the chip's computing times (36 for each level, SNR in the 1 MHz
of the search), a scan finds 36 at 0 dB, 32 at -3 dB and 26 at -5 dB.

**The table:** frequency, band, cell number (PCI), FDD or TDD, width and antenna ports (from the cell's MIB),
signal (dB, relative to this board's input) and SNR. For 10, 15 and 20 MHz FDD cells with 2 or 4 ports, `details`
shows the cell's SIB1: its operators (PLMN, MCC/MNC), area code (TAC) and 28-bit cell identity. 15 and 20 MHz need
a board with PSRAM (`details: 15/20 MHz cells need a board with PSRAM`). Other widths say `details: 10, 15 and 20
MHz cells only for now`; 1-port cells say `details: 2- and 4-port cells only for now`. TDD cells are listed as not
supported; extended-CP cells (rare) may be missed. Every cell also gets one `JSON` line.

On the fork (2G-downgrade detector), `details` also carries what the fork adds: the cell reselection priorities
`prio lte <n> legacy <n> (<verdict>)` (verdict from `scan_verdict.c`; `prefers legacy` = 2G-downgrade), the
hints `sib1 incomplete`, `multi-plmn`, `barred with SI`, `si window overlaps`, `announced SIB unseen`,
`legacy prio 0`, `lte prio 0 with legacy`, `band mismatch (SIB1 N)`, `pci out of range`, `ra-rnti`,
`null cipher`, `redirect <rat>`, `imsi request` — each also in the JSON line; and the scan closes with a
`verdict:` summary line and the WS2812 LED on GPIO48 (`VERDICT_LED_GPIO`, `-1` off). TDD cells show the
SIB1's tdd-Config (`sa`/`ssp`), and out-of-reach cells (1-port, extended CP) are named by reason
(`scan_mib_accept()`, `tests/mib_accept_test.c`).
A very strong cell (for example one cabled to the board) also reaches the radio 16, 32 or 48 MHz away from its
frequency, because the 16 MS/s capture folds them onto each other. The scanner re-checks every cell it finds with a
40 MS/s capture, where such copies land elsewhere, and lists only the real one.

> **Privacy:** a scan tells where you are. The cell identity, TAC and operator together point to the towers near
> you. Hide them before you post a scan (the issue template reminds you).

**Crystal:** each scan measures the board's crystal on the strongest cell it decoded, and stores the value in the
board's flash (NVS) when it is new or moved by more than 1 ppm. The connecting firmwares use it automatically
(below, "Crystal correction"). Flashing another firmware keeps it; erasing the whole flash removes it. A scan
starts with a ±50 kHz search (any board), then narrows to ±15 kHz once the crystal is known.

### Cardputer ADV

The same scanner also runs on the **M5Stack Cardputer ADV** (ESP32-S3FN8, 8 MB flash, no PSRAM: a 240x135
ST7789V2 screen, a TCA8418 keyboard on the system I²C, a battery on ADC1). The screen becomes the verdict
surface and the keys drive it; the USB console stays as it is.

- **Board choice:** `CONFIG_CELL_SCAN_BOARD_CARDPUTER` (menuconfig → cell_scan → Board → "M5Stack Cardputer
  ADV"), or build with `CARDPUTER=1`. `sdkconfig.cardputer.defaults` sets 8 MB flash, QIO and
  `VERDICT_LED_GPIO=-1`: the ADV has no WS2812 data pin (GPIO38 only powers the RGB LED, left high for the
  backlight), so the RGB LED path is off on this board.
- **Pins** (`components/cardputer_ui/include/cardputer_pins.h`): display ST7789 on SPI2 — MOSI G35, SCK G36,
  CS G37, DC G34, RST G33, BL G38; keyboard TCA8418 at 0x34 on the system I²C — SDA G8, SCL G9, INT G11
  (never drive G8/G9 as GPIO: the IMU and the audio codec share the bus); battery ADC1 channel 10 (GPIO10).
- **Build:** `sh scripts/make_cardputer_bin.sh` (needs ESP-IDF v6.1.1, writes `cell_scan-cardputer.bin` at the
  repo root), or `cd apps/cell_scan && idf.py -B <dir> -DCARDPUTER=1 set-target esp32s3 build`. The artifact is
  the app `.bin` (starts with `0xE9`), not a merged image.
- **Install from the M5 Launcher:** copy `cell_scan-cardputer.bin` to the SD card (or upload it through the
  launcher's WebUI), open **Install** in the launcher and pick the file. The launcher writes it to an app slot
  it manages; the stored crystal value lives in NVS and survives an install (erasing the flash removes it).
- **Screens** (left/right cycle, wrapping): **Overview** (progress, cells, verdict), **Cells** (one row per cell;
  up/down selects, `Enter` opens it, `o` changes the order: last seen, frequency or channel (EARFCN), up or down), **Capture** (prach-ConfigIndex/RA-RNTI, null cipher, redirect, IMSI request, seen SIBs),
  **Meter** (the strongest cells during a scan, or the followed cell's level), **Settings**, **Diag** (clock
  correction, gain, memory, stack left, build stamp, battery voltage), **Serial** (the last lines on the USB port).
  **Details** opens only from the list; there up/down go to the next cell in the list's order. Rows all in grey are known cells
  that this run has not heard, with the date they were last heard (UTC). Green is
  clean, amber a hint, red suspicious, grey not read. The title bar shows an icon while a scan runs, is stopped, or a
  cell is followed, and a plug while commands come in on the USB port.
- **Keys:** the **G0** button on the edge, or `s`, starts the scan, stops it, and goes on from where it stopped; `n`
  starts from the beginning. The scan goes on while the pages change. The arrow keys (`;` up, `.` down, `,` left, `/`
  right, with or without Fn) move, `Enter` acts (opens a cell, follows it on Meter, changes a setting), `ESC` (the
  top-left `` ` `` key) goes back to Overview, `l` follows the strongest cell, `x` measures the clock, `d` opens Diag,
  `r` restarts, `?` or `h` shows the keys, `c` takes a screenshot. On **Serial**, `Enter` starts
  typing a command (`scan 3`), `Enter` sends it and `ESC` stops typing; there `;` `,` `.` `/` are characters. The commands are those of
  the USB console, also during a scan. What came in, typed there or on the computer, is blue; the answers are white. 
- **Screenshots:** `c` saves the screen on the SD card as `shot-261226-190310.png` (UTC), or `shot-0001.png` while the clock is
  not set, in the folder `shots` beside the logs. Over USB, `python3 scripts/screenshot.py --port /dev/ttyACM0` saves it on the computer (no other
  program may have the port open). Both work during a scan. A picture of the cells **tells where you were**.
- **After a restart** a full scan that was not finished can go on (G0): its cells and place are kept in `scan.bin` on the
  SD card (in flash without one), for the same firmware build only. It does not start by itself. A finished scan, or a new one, removes them.
- **Known cells** are kept in `known.csv` on the SD card, whatever *log on SD* says: frequency, PCI, date last heard (UTC),
  scans that missed it. **It tells where you were.** What was read of each is in `cells/`, one file per cell, and goes when the cell is
  forgotten; `known <MHz> <PCI>` prints it. `known clear` deletes all of it. Without a card they go to flash, without dates, and when that
  is full they last until the power goes. The flash store is 20 KB shared with M5Launcher and its programs; this one never
  erases what is not its own.
- **Version:** the splash screen and the Diag page show the UTC date and time of the code, year first (`26-12-26 (18:56:19)`);
  `version` on the USB port adds the git commit.
- **Date and time:** the board forgets them when the power goes. `settime` on the USB port sets them (a blue clock in the title
  bar), or a cell that broadcasts the time (SIB16, not all do; green clock). Any transmitter can send a wrong date, so
  one cell alone never makes the board forget others by date: that takes the USB port, or two frequencies that
  agree. A date with a `?` in the list came from one cell.
- **Settings** (kept in flash): *sound* (default on: a tune with the splash screen, a coin for a cell that is not in the known list
  yet, two groups of three beeps for a hint, a rising "whoop whoop" for a serious verdict); *screen dims* and *screen off* (default never: after 5 to 300 seconds without a key; a key pressed while it is off only wakes it, the G0 button too; the scan and the sounds go on); *log on SD* (default off); *serial on SD* (default off); *log folder*; *15/20 MHz* (default read; "skip" leaves these cells at their MIB); *monitor* (default off), its *pause* (default none) and *sleep* (default deep); *forget after* (7 days) *or after* (10 scans without it): when a known cell goes.
  *audio test* plays all four, also with the sounds off or during a scan. The page says when a sound could not
  play, and why.
- **Monitor** (Settings, off until switched on): G0 or `n` starts a full scan that begins again when it ends, until G0. The
  cells stay in the list, with the time since they were last heard in place of the signal bar once that is two minutes, and each pass reads them again. A sound comes only for
  a new cell, one whose verdict gets worse, or one that shows another identity on the same frequency and PCI. It does not
  start by itself after a restart, and uses more battery.
- **Pause** (Settings, or `pause` on the console): the monitor waits after each scan with the chip asleep, on its own timer.
  It says so for 3 seconds first, in which `stop` still works; then the screen is off, the USB port is gone and only G0
  wakes it, which ends the monitor. *light* sleep (the default) goes on where it was. *deep* sleep uses less, and starts the
  program again: the cells wait in `scan.bin` on the SD card (in flash without one; with no room there it sleeps lightly),
  and the date goes on, a little less exact. `serial.txt` and `status` say which sleep it was, how long, and what ended it.
  M5Launcher starts first after a deep sleep, waits a few seconds and then starts the scanner, which looks like a restart
  at every pause and hides that G0 woke it: press G0 again once the scan runs. Its newer versions have
  *DeepSleep starts Launcher* in the settings to switch that off.
- **Log on the SD card** (FAT, folder `stinglite` unless you type another name in *log folder*; the card is never formatted).
  *serial on SD* writes all the console's text to `serial.txt`; it holds cell ids, so it shows where you were even when
  the scan log is on *anon*. *anon* adds one line per scan to
  `anon.csv` with counts of verdicts only: no cell, network, frequency, time or signal. *full* adds a line per cell to
  `full.csv` the followed cell's levels to `follow.csv`, and a line per scan to `scans.csv` (points
  searched, not tunable, not heard, listened to again, weak signals not confirmed, signals
  without a cell number, images of strong cells): **it tells where you were**, so do not share it. The
  columns `sib1`, `sib1_tries` and `sib1_rc` say if SIB1 was read, in how many captures, and why not.
  A cell too weak to be confirmed is not in `full.csv`; its line in `serial.txt` ends with its SNR.
  A 10 MHz cell whose SIB1 is not read also gets a line in `serial.txt`: why, and how well the whole band was heard.
  `sibs_scheduled` has bit n set for SIB n; 0x10000 is SIB16: the cell broadcasts the time (`sends the time` in the table).
  With the clock set, the last column `utc` has the date and time, and `serial.txt` gets a line with them once a minute. A
  file begun by an older build keeps its old heading, without `utc`.
- **15 and 20 MHz cells without PSRAM:** the decoder works in memory the scan and the capture already own, so it needs
  no free heap. Tried on this board with a 20 MHz cell of 4 ports (SIB1, SIB3, SIB5-7). A cell that is not read shows "not read", never "clean".
- **Battery icon:** three cells at the top right, and a bolt when the board has power from outside. The board
  [cannot read its charger](https://docs.m5stack.com/en/arduino/m5cardputer/battery), so the bolt means one of two things, and Diag says which: a computer
  is on the USB port (certain; the battery charges only with the side switch on), or the battery voltage rises (a guess, for a plain charger: it
  takes a few minutes, and a full battery does not rise). The voltage is not read during a scan. The percentage is a linear 3.3–4.2 V map of the divider voltage; the divider ratio
  (`BATT_RATIO_X2`) is a board constant to measure.
- **Untested on hardware:** the orientation (mirror_x + swap_xy, gap 40/53), the keymap, the divider ratio, the
  speaker, the SD card and the charging guess come from M5Stack's docs and the xiaozhi-esp32 board file; not all were tried
  on a board. If the picture is rotated, flip the two calls in `cardputer_display.c`; if a key is wrong,
  the map is `keys` in `kbd_decode.c`.

## With a lab

> **Lab use only.** Everything below assumes a shielded lab: the board cabled (through attenuators) to a test
> LTE cell you are authorized to use, with permission to transmit on its frequencies. Never connect an antenna.

### What you need

| What | Notes |
|---|---|
| An ESP32-S3 board | Any ESP32-S3 dev kit with 4 MB flash or more, and USB. A version with an antenna connector (e.g. "-1U" kits with U.FL) is easiest to cable. |
| A Monogoto SoftSIM | A software SIM: you get its profiles from Monogoto / Onomondo (see "The SIM" below). No SIM card slot is needed. |
| A test LTE cell | A lab eNodeB (for example srsRAN) that fits this code (see "The cell"), whose core network accepts your SIM. |
| RF cable + attenuators | Between the S3's antenna port and the cell, sized for the S3's maximum output. |
| A PC | Linux or macOS, with ESP-IDF **v6.1.1** and Python 3 (nothing else to install). |

### The cell

A 10 MHz build signs in on one frequency only (the 20 MHz console looks for its cell itself). Out of the box that is a
made-up **example cell** at the band centre: it builds and starts, but finds no cell. Put your cell's frequency in
first ("Your cell" below).

| | 10 MHz (example `apps/lte_sockets`) | 20 MHz (`apps/mhz20`, experimental) |
|---|---|---|
| Band | band 1 (example: 2140 / 1950 MHz, EARFCN 300) | any FDD band the S3 tunes (lab: band 7); downlink found by a scan or given on the console, uplink from SIB1's band |
| Cell number (PCI) | any: found on the chip (reference signals), tables made on the chip | any: found on the chip (PSS/SSS), tables made on the chip |
| Bandwidth | 50 PRB (10 MHz) | 100 PRB (20 MHz) |
| Ports, PHICH | two ports, normal CP, PHICH normal, Ng = 1 | two ports, normal CP, PHICH normal, any Ng (from the MIB) |
| Network code (PLMN) | read from the cell | read from the cell |
| Random access | read from the cell: preamble made on the chip for its root sequence and zone (any), kept in the `prach` flash partition; PRACH configurations 0-15 (format 0) | the same; SIB2 read again when SIB1's valueTag changes |

On the 10 MHz cell the preamble follows the cell: the first sign-in after a change makes it (about a second,
once; the console says "preamble made for the tower's settings") and the next sign-in uses it.

### The `private/` folder

Everything about your own lab stays in one folder, `private/`, at the top of the repo. The repo ships it with
**example values** (the example cell, a SoftSIM of zeros), so you can see exactly what goes where. Replace them with
yours, and **never commit or publish your real ones** (`git update-index --skip-worktree private/...` helps).

```
private/
├── lab_cell/                your cell (next section)
│   └── sdkconfig.cell       its values: frequencies, crystal
├── sim/profile.txt          your SoftSIM profile, one line of hex ("The SIM" below)
├── board_mac                optional: your board's MAC, so the lab scripts find its port
└── privacy_terms.txt        optional: words scripts/lab/privacy_scan.sh must never find in public files
```

Steps:

1. Open the files in `private/`: each holds an example of what goes there.
2. Run the scanner on your cell (`scan`, or `lock <MHz>`): it gives the downlink frequency for `sdkconfig.cell` and
   stores the board's crystal value.
3. Write `sdkconfig.cell` ("Your cell" below).
4. Put the SoftSIM profile in `private/sim/profile.txt` ("The SIM" below).
5. Build with `LTE_SOCKETS_LAB=1` ("Build and flash the example" below).

### Your cell

The 10 MHz cell's frequencies are build settings (`menuconfig` → "LTE cell and board"; `apps/mhz20` needs none of this).
Keep yours in `private/lab_cell/sdkconfig.cell`, unpublished (whole MHz; one setting per line, no comments after a value):

```
CONFIG_LTE_CELL_DL_MHZ=2140
CONFIG_LTE_CELL_UL_MHZ=1950
```

Only if you need them:

| Setting | What |
|---|---|
| `CONFIG_LTE_CELL_PCI` | Sign in to this cell number only; without it the board takes the cell it finds on the frequency |
| `CONFIG_LTE_BOARD_XTAL_PPB` | The crystal correction, instead of the scanner's stored value |

Then build with `LTE_SOCKETS_LAB=1` in the environment, in a new build folder: the build adds `sdkconfig.lab` (the
radio may transmit) and `private/lab_cell/sdkconfig.cell`, and stops without them (`MHZ20_LAB=1` for `apps/mhz20`
adds only `sdkconfig.lab`).
`scripts/lab/build.sh` does this for the lab builds.

### The SIM

Order SoftSIMs from Monogoto. They come as a CSV file (columns ICCID, IMSI, MSISDN, profile). The `profile`
column is the SIM in hex: copy it for one SIM into a one-line text file, `private/sim/profile.txt`. It holds the SIM's
identity and keys: keep it secret. (Onomondo's own SoftSIMs give the same hex with the
[Onomondo SoftSIM CLI](https://github.com/onomondo/onomondo-softsim-cli): `softsim next --format=hex`.)

Your cell's core network must know this SIM (IMSI, K, OPc). The code asks for no APN: the network's default
APN is used.

In your own app you can also pass the SIM directly: `lte_netif_set_sim()` (IMSI, K, OPc) or
`lte_netif_set_sim_profile()` (the hex text). Both keep it in RAM only.

### Build and flash the example

```sh
# ESP-IDF v6.1.1, installed once with ./install.sh esp32s3 (see Espressif's guide)
. ~/esp/esp-idf-v6.1.1/export.sh
cd apps/lte_sockets
export LTE_SOCKETS_LAB=1                     # your cell (private/lab_cell, "Your cell") and transmit on
idf.py set-target esp32s3
idf.py menuconfig                            # check the settings below
idf.py build flash
```

Without `LTE_SOCKETS_LAB` the build is for the example cell, with transmit off. Two settings in `menuconfig` →
"Component config":

- **"The radio may transmit"** (`LTE_NETIF_ALLOW_TX`, in "LTE network interface"). Off by default: then the
  library refuses to start and sends nothing. `LTE_SOCKETS_LAB=1` turns it on: only in the lab setup described
  above.
- **"Board: crystal correction"** (`LTE_BOARD_XTAL_PPB`, in "LTE cell and board"). The default 0 means auto:
  the value the scanner stored on this board. See "Crystal correction" below.

For the 20 MHz test console: the same steps in `apps/mhz20` with `MHZ20_LAB=1`; its transmit setting is in
`menuconfig` → "mhz20" → "The radio may transmit".

### Run it

From the repository root:

```sh
python3 scripts/load_sim.py --port /dev/ttyACM0 private/sim/profile.txt
```

This loads the SIM into the board's RAM and then shows the board's output (Ctrl-C to quit). Run it again after
every reset or flash: the board forgets the SIM. Don't use `idf.py monitor` for this: opening the port the usual
way resets the S3 and erases the SIM again.

The example then signs in, prints the address, does a DNS lookup, one UDP and one TCP exchange with the
network's DNS server, stops the library and starts it again, sends UDP on the new link, and stops. A good run prints, near the end:

```
lte_sockets: done: lookup OK, udp OK, tcp OK, after link loss OK
```

Typical: an address after 5 to 10 s. Failed sign-ins in between are normal; the library retries by itself.

20 MHz: in `apps/mhz20`, after loading the SIM, type `a20 attach 8 4 10000 i-am-cabled` in the same window (8 tries per
cell; the last word confirms the board is cabled). It starts on the last cell that worked, else it scans (about half a
minute, or some 5 minutes when no carrier is on a whole MHz) and tries the 20 MHz cells it hears, the strongest first. It
reads each cell's settings by itself and prints how far each try got. To name the cell, put its downlink in MHz before
the last word: `a20 attach 8 4 10000 2650 i-am-cabled`.

### Crystal correction

The radio's frequency comes from the board's 40 MHz crystal, which is off by some ppm on every board.

**Auto (the default).** Leave `LTE_BOARD_XTAL_PPB` (and `MHZ20_XTAL_PPB` for the 20 MHz console) at 0. Run the
scanner once on the board, near any LTE cell or in the lab: it stores the board's value. `lte_sockets`, your own
app on `lte_netif`, and `mhz20` then start from it. With nothing stored they use 0.

**Manual.** Any other value wins over the stored one. To find it by hand, if sign-ins never get past "no tower
found" or "the tower gave no uplink turn":

1. Run the example and look for `lte: sync CFO=<n> Hz` lines (the frequency error seen on the cell).
2. New value = old value - n × 1000 / f, with f the cell's downlink in MHz. Example at 2140 MHz: CFO = +2000 Hz
   with -10000 → -10000 - 935 = -10935.
3. Rebuild and check again. A few kHz is fine (the lab board shows +1 to +3 kHz as it warms up).

The line only appears when the error is under about 5 kHz (2.4 ppm). If it never appears, the value is too far
off: try values 2000 apart (2000, -2000, 4000, -4000, ... up to about ±20000) until it does, then use the rule
above.

The 20 MHz console adjusts by itself within about ±2 ppm of its starting value (stored, or `MHZ20_XTAL_PPB`).

### When it does not work

| You see | Usually |
|---|---|
| `ESP_ERR_NOT_ALLOWED` at start | "The radio may transmit" is off |
| `waiting for the SIM` forever | Load the profile with `scripts/load_sim.py` (after every reset) |
| Only "no tower found" | Cell off, the build's cell values ("Your cell"), cable, or crystal value far off |
| "the tower gave no uplink turn" most of the time | Crystal value, or uplink attenuation too high or too low |
| "access not confirmed by the tower" | Radio: the cell's answer to the first message never came (crystal, attenuation) |
| "the SIM keys were not accepted" / "the network refused the subscriber" | The core network doesn't know the SIM |
| "attached, but no data connection" | The core network has no default APN for this SIM |

## The test cell

`apps/cell_tower` makes one ESP32-S3 a small LTE test cell. It is experimental: what works and what does not is in the
[README](../README.md#a-test-cell-on-one-board-lab).

> **Shielded lab or licence only.** The board sends nothing until it is built with `CELL_TOWER_LAB=1` **and** gets a
> start command. Cable it first. Phones on this cell cannot
> make calls, **also no emergency calls**: use only test phones, and keep all others out of its reach.

You need:

| What | Notes |
|---|---|
| An ESP32-S3 board | As for the phone side. Run the scanner on it once near a real cell first: the test cell uses the stored crystal value, and phones ignore a cell that is too far off frequency. |
| A cable and attenuators | Between the board's antenna port and the phone or modem under test, inside the shielded lab. |
| A test device with LTE band 1 | Tested with one Android phone. |
| A test SIM whose keys you know | A programmable SIM with IMSI, K and OPc. The network code must be a test or private one (MCC 001 or 999); with any other the cell refuses to start. |

Build and flash it (no files in `private/` are needed; the cell is fixed: 2140 MHz down, 1950 MHz up, 10 MHz wide):

```sh
cd apps/cell_tower
export CELL_TOWER_LAB=1      # transmit allowed: lab only
idf.py set-target esp32s3
idf.py build flash
```

This standard build is made for a normal phone. Our own S3 phone (`apps/lte_sockets`) cannot sign in to it yet: that
worked only with a special lab build of the cell ([Roadmap](roadmap.md)).

Without `CELL_TOWER_LAB=1` the board refuses to start the cell. Set it before the first `set-target`, in a new build
folder. The cell stops by itself after 30 minutes; reset the board and start it again for more.

Start it: open the board's serial port in a terminal and send one line with the card's values, separated by spaces (a second card can follow on the same line):

```
r <IMSI> <K, 32 hex digits> <OPc, 32 hex digits>
```

The board does not print the values and keeps them in RAM only, so send the line again after every reset. Your terminal
program may keep a log: these are your SIM's keys. The cell takes its network code from the first card, and stays
silent until it gets the line. `x` with a number
right behind it (`x-5000`) stores a crystal value in ppb by hand.

On the phone, add an APN for the test network (any name): some phones never try to sign in without one. Then turn
airplane mode off and wait: finding the cell can take more than a minute. A good sign-in prints:

```
auth: subscriber matched, STATUS then Authentication Request (1), frame ...
auth: RES verified (1), frame ...
attach: complete, the UE has its address (1), frame ...
```

The checks that need no radio run on a Linux PC: `components/tower/core/host/build.sh run` (sign-in) and
`components/tower/enb/host/run.sh` (radio side).
