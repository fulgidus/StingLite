<div align="center">

# NoModem: 4G and 5G on a $5 ESP32-S3

### Need 4G in your project? Add a library, not a modem.

No modem chip. No SIM card. No extra hardware. Just an ESP32-S3.

![chip](https://img.shields.io/badge/chip-any_ESP32--S3-blue)
![framework](https://img.shields.io/badge/ESP--IDF-6.1.1-blue)
![licence](https://img.shields.io/badge/licence-AGPL--3.0-lightgrey)
[![sponsor](https://img.shields.io/badge/sponsor-%E2%9D%A4-ff69b4)](https://github.com/sponsors/jonathanmuller)

<img src="docs/img/devkitc-1.jpg" alt="ESP32-S3-DevKitC-1, a simple ESP32-S3 dev board" height="240">&nbsp;&nbsp;&nbsp;<img src="docs/img/s3-board.jpg" alt="Our development board, built around an ESP32-S3-WROOM-1U module" height="240">

<sub><b>Any ESP32-S3 should do.</b> Left: a plain dev kit (photo: Espressif). Right: our own board; its extra parts only helped debugging.</sub>

</div>

## The goal

**📦 4G as easy as Wi-Fi.** Your project needs to go online where there is no Wi-Fi? Add NoModem to your ESP-IDF project. Three calls,
then your sockets work as they always did:

```c
esp_netif_t *lte = lte_netif_create(&config);
lte_netif_set_sim_profile(hex, strlen(hex));    /* your SIM, as a file */
lte_netif_start(lte);                           /* online, and back online by itself */
```

**📡 One $5 chip for 3G, 4G and 5G, both ways.** An ESP32 can join a Wi-Fi network (**STA**) or be one (**AP**). NoModem brings the
same to mobile networks: the chip is a phone that joins the network, or the cell that phones join.

**This is real 4G, not a simulation.** The chip signs in to real base stations with a real mobile subscription, gets its IP address
from the operator and talks to the internet, with the same standard and the same encryption as your phone.

## Progress

**🎯 The target: 100 % in all six columns.** Then one $5 chip can sign in, go online, text and call on 3G, 4G and 5G, as the
phone and as the cell. This is where it stands today:

| | 3G phone | 3G cell | 4G phone | 4G cell | 5G phone | 5G cell |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| **Find the network** | ⬜ | ⬜ | ✅ | ✅ | ✅ | ✅ |
| **Sign in with a SIM** | ⬜ | ⬜ | ✅ | ✅ | 🟡 | ✅ |
| **Get data** | ⬜ | ⬜ | ✅ | ✅ | ⬜ | ✅ |
| **SMS (send, receive)** | ⬜ | ⬜ | ⬜ | ⬜ | ⬜ | ✅ |
| **Phone call** | ⬜ | ⬜ | ⬜ | ⬜ | 🟡 | 🟡 |
| **All features** | **0 %** | **0 %** | **77 %** | **71 %** | **14 %** | **80 %** |

✅ works with equipment we did not build · 🟡 partly, or only between our own boards · ⬜ not yet

**Phone** (STA) = the chip joins a network. **Cell** (AP) = phones join the chip. [Help it reach 100 %](#help-it-reach-100-).

<details>
<summary><b>Every feature, one by one</b></summary>
<br>

✅ confirmed · 🟡 partly, or only between our own boards · ⬜ not yet · – does not apply

| | 4G phone | 4G cell | 5G phone | 5G cell |
|---|:---:|:---:|:---:|:---:|
| **Confirmed** | **10 of 13** | **10 of 14** | **2 of 14** | **12 of 15** |
| Find the cell / be found | ✅ | ✅ | ✅ | ✅ |
| Read / send the cell's settings | ✅ | ✅ | ✅ | ✅ |
| Sign in with a SIM | ✅ | ✅ | 🟡 | ✅ |
| Encryption | ✅ | ✅ | 🟡 | ✅ |
| IP address | ✅ | ✅ | 🟡 | ✅ |
| Ping and DNS | ✅ | ✅ | 🟡 | ✅ |
| Internet (UDP, TCP) | ✅ | ✅ | ⬜ | ✅ |
| SMS | ⬜ | ⬜ | ⬜ | ✅ |
| Phone calls | ⬜ | ⬜ | 🟡 | 🟡 |
| Comes back after a lost link | ✅ | ✅ | 🟡 | ✅ |
| Stable for 10 minutes | 🟡 | ✅ | 🟡 | ✅ |
| 10 MHz wide | ✅ | ✅ | 🟡 | ✅ |
| 20 MHz wide | ✅ | ⬜ | 🟡 | 🟡 |
| 30 MHz wide | – | – | 🟡 | 🟡 |
| Several phones at once | – | 🟡 | – | ✅ |

- **4G phone:** on a lab's 20 MHz base station the example passed all its steps in 10 of 10 runs. Over longer times links still end
  now and then and the phone signs in again: 90 % of 299 name lookups were answered. The 10 MHz code changed a lot since its
  last run on a lab's cell.
- **4G cell:** one Android phone at a time, about 6 kB/s down and 4 kB/s up; 600 of 600 pings in 10 minutes.
- **5G phone:** on two tries a lab's network refused our card before the SIM check. On our own cell everything up to a test
  call works, with a made-up voice and a program on a PC at the other end.
- **5G cell:** the modem held a link for 12 minutes, 726 of 726 pings, 3 to 5 kB/s down. 20 and 30 MHz are only announced: all
  it sends and hears fits in 10 MHz.
- **3G:** its code is not published yet.

</details>

## How it works

1. **The radio:** the S3's Wi-Fi radio becomes a software-defined radio, based on
   [esp-sdr](https://github.com/ESPARGOS/esp-sdr). It reads the raw radio wave as numbers, and plays computed waves back out.
2. **The modem:** everything a modem chip does, in software on the two 240 MHz cores: signal processing, protocols, encryption.
   Parts come from [srsRAN](https://github.com/srsran/srsRAN_4G). The hard part is time: when a cell asks, the answer
   must leave exactly 4 ms later.
3. **The SIM:** a file instead of a card, a [SoftSIM](#the-sim-is-a-file-softsim).
4. **For your app:** a normal ESP-IDF network interface. Your sockets work as on Wi-Fi.

More in [How it works](docs/how-it-works.md).

## Try it in 5 minutes

The **cell scanner** shows the 4G and 5G cells around you. You need an ESP32-S3 and a USB cable, no SIM and no lab: it only
listens, and has no transmit code at all.

**1. Flash it** from Chrome or Edge on the [flash page](https://jonathanmuller.github.io/NoModem/), or
[build it](docs/getting-started.md#with-just-a-board-the-cell-scanner).

**2. Scan** (about a minute per band; the first scan on a new board takes longer):

```
lte> scan 1
   MHz   band  PCI  type  width   ports  signal (dB, relative)  SNR (dB)  details
  2140.0    1   37  FDD   10 MHz      2                  -47.8       9.6  PLMN 001/01 TAC 4321 cell 26113
  2145.0    1  211  FDD   10 MHz      2                  -55.2       4.1  no SIB1 (weak?)
```
<sub>(example values)</sub>

**No cells?** Go near a window and try `scan 3`, `scan 7` or `scan` for all bands. `selftest` tells you if the board is fine, `nr` looks
for 5G cells, `lock 2140.0` is a live signal meter. [All commands](docs/getting-started.md#with-just-a-board-the-cell-scanner)

> **Privacy:** a scan tells where you are. Hide the cell identity and area code before you post one.

## Connect to a real network (lab)

The chip speaks the same 4G as any phone, so technically a base station is a base station. **Legally it is different:** mobile
frequencies belong to the operators, and transmitting on them without permission is **illegal** almost everywhere and can disturb
real phones. So we connect in a shielded lab, over a cable, to base stations we are allowed to use, and that is the only way we
support. Transmitting is **off by default** in every build.

### The SIM is a file (SoftSIM)

A SIM card keeps your identity and a secret key. When a phone signs in, the network asks a question that only this key can
answer. A **SoftSIM** is the same thing as a file: here the ESP32-S3 gives the answer.

- **Where to get one:** from a provider, with a data plan, for example [Monogoto](https://monogoto.io) (the one we test with)
  or [Onomondo](https://onomondo.com). You get one long line of hex.
- **You cannot copy your own SIM card or eSIM into it:** they are built so that the key never comes out.
- **It is not free internet:** a network lets in only the SIMs it knows, and the data goes on that SIM's plan.
- **Keep the file secret:** whoever has it has your SIM.

### In four steps

1. **Find your cell** with the scanner and note its MHz. This also measures your board's crystal, which connecting needs.
2. **Write its frequencies** into `private/lab_cell/sdkconfig.cell`; in band 1, up is down minus 190. The board finds the
   rest by itself. (For a 20 MHz cell it is [another file](docs/getting-started.md#your-cell).)

   ```
   CONFIG_LTE_CELL_DL_MHZ=2140
   CONFIG_LTE_CELL_UL_MHZ=1950
   ```
3. **Put your SoftSIM** into `private/sim/profile.txt`. Never publish the `private/` folder with your own values.
4. **Build, flash, load the SIM:**

   ```sh
   cd apps/lte_sockets
   export LTE_SOCKETS_LAB=1        # transmit allowed: lab only
   idf.py set-target esp32s3
   idf.py build flash
   python3 ../../scripts/load_sim.py --port /dev/ttyACM0 ../../private/sim/profile.txt
   ```

About 10 seconds later you are online:

```
lte_sockets: LTE connected: address 192.0.2.17, DNS server 198.51.100.53
lte_sockets: getaddrinfo(example.com): 203.0.113.10
lte_sockets: done: lookup OK, udp OK, tcp OK, after link loss OK
```
<sub>(example values)</sub>

Now [use it in your own app](docs/sockets.md).

Hardware, cabling, 20 MHz cells and troubleshooting: **[Getting started](docs/getting-started.md#with-a-lab)**.

## Be the network (lab)

One ESP32-S3 can also be the cell, with just enough core network behind it to check a test SIM and give out an IP address.
A PC on its USB cable brings the internet.

| | 4G cell | 5G cell |
|---|---|---|
| **App** | `apps/cell_tower` | `apps/nr_cell` |
| **Tested with** | one Android phone | one commercial 5G modem |
| **Frequencies** | band 1, 10 MHz wide | band n1, 10 MHz wide |
| **How to** | [The test cell](docs/getting-started.md#the-test-cell) | [The 5G cell and phone](docs/getting-started.md#the-5g-cell-and-phone) |

Same rules as above: a shielded lab or a licence, cables, your own test devices. Both take only test SIMs (network code
001 or 999). **Nobody can make a call on these cells, not even an emergency call.**

## Good to know

- **Made for small data:** a few kilobytes per second, and small packets on the way up. Right for sensors and messages, not for
  video.
- **Work in progress:** it has no radio certification. A product you sell today needs a certified modem.
- **It cannot listen to calls or messages.** The scanner reads only what a cell announces to every phone.
- **ESP32-S3 only.** It has the speed and the vector instructions this needs; other ESP32s are not supported.
- **Frequencies:** about 1840 to 2780 MHz, where many 4G and 5G networks are. [All bands](docs/bands.md)

## Help it reach 100 %

**Pull requests are very welcome.** You do not need a lab:

- **[Pick a roadmap item](docs/roadmap.md)**: good first issues are marked.
- **[Report your board](../../issues/new?template=board-report.yml)** or **[post a scan](../../issues/new?template=scan-report.yml)**.
- **[Propose an idea](../../issues/new)**, even a wild one.

**What I lack is test equipment.** NoModem is a side project, and I have access to a lab only a few days at a time. With my own
equipment I could test every evening. Sponsors make that possible:

- ✅ **Bought, thanks to sponsors:** a Samsung Galaxy phone. It joins the S3's own cell, so that side is tested with a real phone.
- 🎯 **Next big target:** two bladeRF 2.0 radios, one as a reference cell and one as a reference phone.

## Broadcast cell reselection priorities (SIB3/5/6/7)

Besides SIB1 (PLMN, TAC, cell identity), the scanner decodes the cell reselection priorities broadcast in
**SIB3** (serving frequency), **SIB5** (inter-frequency LTE neighbours), **SIB6** and **SIB7** (legacy 3G/2G
neighbours). They are read from the broadcast (no SIM, no attach) and printed with the scan:

The sweep is off by default (`prio on` at the console turns it on): it reads up to 16 extra SI captures per
cell, so a scan is much slower with it.

A `legacy` priority higher than `lte` in the same cell is the 2G-downgrade indicator. The scanner prints both
numbers and leaves the verdict to the reader: it is a passive observer, not a detector with an opinion.
Each cell's JSON line carries the same two values (`lte_prio`, `legacy_prio`). A SIB-Type in SIB1's
schedulingInfoList that this version does not know (SIB19 and newer, an extension addition) is skipped: the SIB1
is still read (PLMN, TAC, band).

The decoders (`esp_sdr_sib3_parse` and the same for 5, 6 and 7) are in
`components/common/lte_phy/system_info.c`, the scanner read in
`apps/cell_scan/main/scan.c`, and the schedule mask from SIB1's `schedulingInfoList` in `apps/cell_scan/main/sib1.c`.
Golden-vector host tests (no radio or ESP-IDF; `make -C tests test`) feed the parsers UPER payloads generated with
`scripts/gen_sib_vectors.py` (`asn1tools` plus the 3GPP TS 36.331 ASN.1, not vendored here).

**[❤️ Sponsor NoModem](https://github.com/sponsors/jonathanmuller)**

Thank you to everyone who sponsored, and a big thank you to the professor who lets me use the lab's test cell between their own
experiments.

<sub>NoModem has no token or coin. Any crypto using its name isn't mine.</sub>

## Docs and licence

[Getting started](docs/getting-started.md) · [How it works](docs/how-it-works.md) · [Sockets over LTE](docs/sockets.md) · [Roadmap](docs/roadmap.md)

**GNU AGPL-3.0** ([LICENSE](LICENSE)): use it, change it, share it; keep the credits, and publish the source of anything you
build on it, even when it is only used over a network. Built on [srsRAN 4G](https://github.com/srsran/srsRAN_4G),
[esp-sdr](https://github.com/ESPARGOS/esp-sdr), [onomondo-uicc](https://github.com/onomondo/onomondo-uicc) and
[esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr), the port this project started from. Details:
[third_party/README.md](third_party/README.md).
