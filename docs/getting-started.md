# Getting started

Two ways in: **with just a board** (the cell scanner: receive only, no SIM, works anywhere), then **with a lab**
(signing in, sockets, 20 MHz: transmits, lab only).

## With just a board: the cell scanner

`apps/cell_scan` lists the LTE cells the board hears and measures the board's crystal. It contains no transmit
code (the build checks the image and stops if any is linked), so an antenna is fine here. Receiving the broadcast
part of LTE is allowed in most countries; check your local rules.

You need any ESP32-S3 board with 4 MB flash or more (a WROOM dev kit is the easiest) and its native USB port (often marked "USB"). The PCB
antenna hears strong cells; a "-1U" kit with an external antenna hears more.

**Flash it** from the browser: open the project's flash page (`docs/flash/`, published with the releases) in
Chrome or Edge, plug the board in, press Install (leave "erase" unticked to keep a stored crystal value). Or build
it with ESP-IDF v6.1.1:

```sh
. ~/esp/esp-idf-v6.1.1/export.sh
cd apps/cell_scan
idf.py set-target esp32s3
idf.py build flash monitor
```

**Commands** at the `lte>` prompt:

| Command | What |
|---|---|
| `scan` | Every 100 kHz of the FDD downlink bands the radio reaches (1840-1880, 1930-2020, 2110-2200, 2350-2360, 2620-2690 MHz) |
| `scan <band>` | One band, e.g. `scan 1` |
| `scan <from> <to>` | A range in MHz, e.g. `scan 2110 2170` |
| `lock <MHz> [PCI]` | Signal meter for the strongest cell there (or that PCI), a line about every second; any key stops |
| `xtal` / `xtal clear` | Show / forget the stored crystal correction |
| `selftest` | Made-up cells through the detector: should end with `0 wrong` and `0 phantoms` |

**The table:** frequency, band, cell number (PCI), FDD or TDD, width and antenna ports (from the cell's MIB),
signal (dB, relative to this board's input) and SNR. For 10 MHz cells with 2 ports, `details` shows the cell's
SIB1: its operators (PLMN, MCC/MNC), area code (TAC) and 28-bit cell identity, followed by the cell reselection
priorities the cell broadcasts (`prio lte <n> legacy <n> (<verdict>)`: `prefers legacy` when a legacy 3G/2G
neighbour is given a higher priority than the best LTE one, `legacy only` when only legacy neighbours are
advertised, `none` otherwise). A SIB1 with a single entry in `schedulingInfoList` adds ` | sib1 incomplete`:
an informational hint (Rayhunter's `incomplete_sib`), not a standard violation — 36.331 allows one entry.
Two more SIB1 hints: ` | multi-plmn` (more than one PLMN in the same SIB1) and ` | barred with SI` (a barred
cell that still schedules SI). The SI schedule is checked too: ` | si window overlaps` (a window that
spills past its period) and ` | announced SIB unseen` (a SIB announced in SIB1 but not decoded during the
SI window sweep). Other widths say `details: 10 MHz cells only for now` — the SIB1 parser takes a
wide (15/20 MHz) payload (up to `SCAN_SIB1_MAX_BYTES` = 320 bytes, golden vectors in
`tests/sib1_wide_test.c`), but the capture path is still the 10 MHz one. A 1- or 4-port cell says
`details: 2-port cells only for now`; the reason decision is `scan_mib_accept()` (`tests/mib_accept_test.c`),
so an out-of-reach cell is named instead of reading `no SIB1 (weak?)`. TDD cells are listed as
not supported, with the SIB1's `tdd-Config` (sa/ssp) shown when decoded (`tests/sib1_tdd_test.c`);
extended-CP cells (rare) are named `extended CP: not supported`. Every cell also gets one `JSON` line, with
`lte_prio`, `legacy_prio` and `downgrade` when the priorities were decoded; `sib1_incomplete`,
`sib1_multi_plmn`, `sib1_barred_si`, `si_window_overlap` and `si_unseen` when the hints apply.
Soft priority hints: ` | legacy prio 0` (a legacy priority of 0) and ` | lte prio 0 with legacy` (LTE
priority 0 while a legacy one is present > 0) — JSON `legacy_prio_zero` / `lte_prio_zero`. Cell identity:
` | band mismatch (SIB1 N)` (the SIB1 band does not match the frequency's band) and ` | pci out of range`
(a PCI outside 0..503) — JSON `band_mismatch` / `pci_out_of_range`. When SIB2 decodes, ` | ra-rnti 5,10`
and JSON `ra_rnti` list the RA-RNTIs the cell's `prach-ConfigIndex` answers (the RNTI chase start).
` | null cipher` / `"null_cipher":true` is a SecurityModeCommand or securityConfigHO asking EEA0 (no
ciphering). ` | redirect geran` / `"redirect":"geran"` is an RRCConnectionRelease redirecting the UE to
GERAN/UTRA. ` | imsi request` / `"imsi_request":"high"` is a NAS Identity Request for IMSI/IMEI outside
a valid attach sequence.

The scan closes with `verdict: N cells, clean C, hint H, legacy only L, downgrade D, redirect R,
identity asked I, cipher stripped S (worst: <verdict>)` from the detection engine (`scan_detect()`, worst
finding first); the SuperMini's WS2812 RGB LED on GPIO48 (`VERDICT_LED_GPIO`, `-1` off) mirrors it: a fast
rainbow at startup, red for cipher stripped / identity asked / redirect / downgrade (or a stripped cipher
handshake), amber for hint / legacy only, green clean, a 5 s blue pulse on a clean handshake, off no cells. If the board is another SuperMini batch with the LED elsewhere, set the pin.
A very strong cell (for example one cabled to the board) also reaches the radio 16, 32 or 48 MHz away from its
frequency, because the 16 MS/s capture folds them onto each other. The scanner re-checks every cell it finds with a
40 MS/s capture, where such copies land elsewhere, and lists only the real one.

> **Privacy:** a scan tells where you are. The cell identity, TAC and operator together point to the towers near
> you. Hide them before you post a scan (the issue template reminds you).

**Crystal:** each scan measures the board's crystal on the strongest cell it decoded, and stores the value in the
board's flash (NVS) when it is new or moved by more than 1 ppm. The connecting firmwares use it automatically
(below, "Crystal correction"). Flashing another firmware keeps it; erasing the whole flash removes it. A scan
starts with a ±50 kHz search (any board), then narrows to ±15 kHz once the crystal is known.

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

A build signs in to one cell only. Out of the box that is an **example cell** with made-up values (cell numbers,
network code and SIB2 from srsRAN's example settings, frequencies at the band centres, below): it builds and
starts, but finds no cell. Put your cell's values in
first ("Your cell" below).

| | 10 MHz (example `apps/lte_sockets`) | 20 MHz (`apps/mhz20`, experimental) |
|---|---|---|
| Band | band 1 (example: 2140 / 1950 MHz, EARFCN 300) | band 7 (example: 2655 / 2535 MHz, EARFCN 3100) |
| Cell number (PCI) | any (example 1), tables made for it | any (example 2), tables made for it |
| Bandwidth | 50 PRB (10 MHz) | 100 PRB (20 MHz) |
| Ports, PHICH | two ports, normal CP, PHICH normal, Ng = 1 | the same |
| Network code (PLMN) | read from the cell | a build setting, for the keys only (example 001/01) |
| Random access | read from the cell: preamble made on the chip for its root sequence and zone (any), kept in the `prach` flash partition; PRACH configurations 0-15 (format 0) | PRACH configuration 3; `prach20.bin` made for the cell's root sequence and zone (example 128 and 5); the other SIB2 values are build settings |

On the 10 MHz cell the preamble follows the cell: the first sign-in after a change makes it (about a second,
once; the console says "preamble made for the tower's settings") and the next sign-in uses it.

### The `private/` folder

Everything about your own lab stays in one folder, `private/`, at the top of the repo. The repo ships it with
**example values** (the example cell, a SoftSIM of zeros), so you can see exactly what goes where. Replace them with
yours, and **never commit or publish your real ones** (`git update-index --skip-worktree private/...` helps).

```
private/
├── lab_cell/                your cell (next section)
│   ├── sdkconfig.cell       its values: frequencies, cell number, network code, crystal
│   ├── pdcch_regs.h         10 MHz tables for its cell number
│   ├── l20_tables.h         20 MHz tables (only for apps/mhz20)
│   └── prach20.bin          20 MHz preamble (only for apps/mhz20)
├── sim/profile.txt          your SoftSIM profile, one line of hex ("The SIM" below)
├── board_mac                optional: your board's MAC, so the lab scripts find its port
└── privacy_terms.txt        optional: words scripts/lab/privacy_scan.sh must never find in public files
```

Steps:

1. Open the files in `private/`: each holds an example of what goes there.
2. Run the scanner on your cell (`scan`, or `lock <MHz>`): it gives the downlink frequency, the cell number
   (PCI) and the network code (PLMN) for `sdkconfig.cell`, and stores the board's crystal value.
3. Write `sdkconfig.cell` and make the tables ("Your cell" below).
4. Put the SoftSIM profile in `private/sim/profile.txt` ("The SIM" below).
5. Build with `LTE_SOCKETS_LAB=1` ("Build and flash the example" below).

### Your cell

The cell's values are build settings (`menuconfig` → "LTE cell and board", and "LTE 20 MHz cell" for
`apps/mhz20`), and a few tables are made for its cell number. Keep them together in one folder,
`private/lab_cell/` (your values stay unpublished):

| File | What |
|---|---|
| `sdkconfig.cell` | The values (template below) |
| `pdcch_regs.h` | 10 MHz tables: `cell_tables regs <PCI> 50` |
| `l20_tables.h` | 20 MHz tables: `cell_tables regs <PCI> 100` |
| `prach20.bin` | 20 MHz preamble: `cell_tables prach <rootSequenceIndex> <zeroCorrelationZoneConfig>` (the cell's SIB2) |

`sdkconfig.cell` (the example cell's values; frequencies in whole MHz; one setting per line, no comments after a
value):

```
CONFIG_LTE_CELL_DIR="private/lab_cell"
CONFIG_LTE_CELL_DL_MHZ=2140
CONFIG_LTE_CELL_UL_MHZ=1950
CONFIG_LTE_CELL_PCI=1
CONFIG_LTE_CELL_N1_PUCCH_AN=12
CONFIG_LTE_CELL_NRB_CQI=1
CONFIG_LTE_CELL_DELTA_SHIFT=1
CONFIG_LTE_CELL_MCC=1
CONFIG_LTE_CELL_MNC=1
CONFIG_LTE_CELL_MNC_DIGITS=2
CONFIG_LTE_BOARD_XTAL_PPB=0
CONFIG_LTE20_CELL_DL_MHZ=2655
CONFIG_LTE20_CELL_UL_MHZ=2535
CONFIG_LTE20_CELL_PCI=2
CONFIG_LTE20_CELL_PRACH_RB=4
CONFIG_LTE20_CELL_NRB_CQI=1
CONFIG_LTE20_CELL_N1_PUCCH_AN=12
CONFIG_LTE20_CELL_DELTA_SHIFT=1
CONFIG_MHZ20_XTAL_PPB=0
```

The PLMN (MCC, MNC) must be exact for the 20 MHz path: it never reads the cell's SIB1 and puts this value in
the keys. `PRACH_RB`, `NRB_CQI`, `N1_PUCCH_AN` and `DELTA_SHIFT` are the cell's SIB2 values (prach-FreqOffset,
nRB-CQI, n1PUCCH-AN, deltaPUCCH-Shift); the 10 MHz ones (`LTE_CELL_N1_PUCCH_AN`, `NRB_CQI`, `DELTA_SHIFT`) are only
used until the cell's SIB2 is read.

The tables come from `scripts/cell_tables.c`, built once on the PC against srsRAN 4G (built in its `build/`
folder; the command is at the top of the file):

```sh
./cell_tables regs 1 50 > private/lab_cell/pdcch_regs.h
./cell_tables regs 2 100 > private/lab_cell/l20_tables.h
./cell_tables prach 128 5 > private/lab_cell/prach20.bin
```

Then build with `LTE_SOCKETS_LAB=1` (or `MHZ20_LAB=1` for `apps/mhz20`) in the environment, in a new build
folder: the build adds `sdkconfig.lab` (the radio may transmit) and `private/lab_cell/sdkconfig.cell`, and stops
without them. A table that is missing, or made for another cell number, stops the build too.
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
network's DNS server, waits for a link to end and a new sign-in, sends UDP again, and stops. A good run prints, near the end:

```
lte_sockets: done: lookup OK, udp OK, tcp OK, after link loss OK
```

Typical: an address after 5 to 10 s. Failed sign-ins in between are normal; the library retries by itself.

20 MHz: in `apps/mhz20`, after loading the SIM, type `a20 attach 8 4 10000 i-am-cabled` in the same window
(8 tries; the last word confirms the board is cabled). It prints how far each try got.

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
