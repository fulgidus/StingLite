# How it works

## The idea

An LTE phone has a modem chip. Here the ESP32-S3 does the modem's job itself:

- **Radio:** the S3's 2.4 GHz Wi-Fi radio is driven directly (registers, from the
  [esp-sdr](https://github.com/ESPARGOS/esp-sdr) project) and tuned to the LTE frequencies. It records raw
  samples of the cell's signal and plays back uplink samples the software has computed. `components/common/esp_sdr`.
- **Signal processing (PHY):** finding the cell, decoding the control and data channels, building the uplink
  signals. `components/common/lte_phy` (shared), `components/modem/phy10` (10 MHz), `components/modem/lte20` (20 MHz). Parts come from srsRAN.
- **Protocol stack:** MAC, RLC, PDCP, RRC, NAS and the SIM's authentication (Milenage), in
  `components/modem/lte_ue`.
- **Network interface:** `components/modem/lte_netif` hands IP packets between lwIP (the ESP-IDF TCP/IP stack) and
  the LTE link, so apps use ordinary sockets.

The radio work runs on CPU core 1 in one task ("lte"); a helper task on core 0 does part of the signal
processing. LTE timing is strict (1 ms subframes, uplink answers due 4 ms after the cell asks), so the hot code
is hand-tuned and placed in fast internal RAM.

## A sign-in, step by step

| Step | What happens |
|---|---|
| 1. Find the cell | Record a few ms of signal, find the cell's sync signals, measure timing and frequency error. |
| 2. Read the cell's settings | Decode its broadcast messages (MIB, SIB1, SIB2). |
| 3. Knock | Send a random-access preamble (made on the chip for the cell's settings, once, and kept in flash). |
| 4. First answer | The cell answers with a temporary ID, a timing correction and an uplink slot. |
| 5. Ask to connect | Send "RRC connection request" in that slot; the cell answers with the connection set-up. |
| 6. Attach | NAS attach: the network checks the SIM (authentication with K/OPc), turns on encryption and integrity, and gives an IP address and a DNS server. |
| 7. Link | Packets flow: every 1 ms the S3 checks whether the cell has data or an uplink slot for it, receives data, acknowledges it, and sends queued packets. |
| 8. End | When the cell lets go, a packet is lost for good, or nothing comes back, the link ends; `lte_netif` signs in again by itself. |

A failed step just ends that try; the next try starts at once (with a pause after 10 failures in a row).

## Why the limits

- **One width per build, and at 10 MHz one frequency:** the cell's number, its tables and its settings are found, made and read on the
  chip; only the frequency is a build setting. A 20 MHz build looks for that too.
- **Slow uplink:** each packet usually needs a new request for an uplink slot.
- **Crystal correction:** the S3 has no precise clock; the error is corrected with a per-board value (measured and
  stored by the cell scanner, or a menuconfig setting), and the remaining error is measured on every sign-in.

## The test cell

`apps/cell_tower` turns the roles around: the S3 is the cell. The stored parts of the signal (sync signals, MIB, SIB1,
SIB2) are computed once at start-up and played out without gaps; the parts that change are mixed in while it runs. One
radio cannot send and listen at the same time, so the cell stops sending for short moments in every 10 ms frame and
listens to the phone then. It tells phones in its settings (as MBSFN subframes) not to expect a full signal there.

Behind the radio sits a very small core network: it checks the test SIM (Milenage, the same shared code as the phone
side), turns on encryption and integrity, and gives the phone an IP address. The cards' keys stay in RAM.

## 5G

The 5G cell (`apps/nr_cell`) and the 5G phone (`apps/nr_phone`) share most of their code: signal processing in
`components/common/nr`, messages, keys and the link in `components/common/nr_l3`. That layer also holds the cell's small core
network, so that phone and cell can be tested against each other on a PC. The radio sides differ: `components/tower/nr` (cell)
and `components/modem/nr_ue` (phone). Both work with 10 MHz: the S3's converters are no faster. A cell may announce 20 or
30 MHz, but all it sends and hears stays in the middle 10 MHz.

A 5G cell has no signal that is always on. So ours builds each piece of signal shortly before it is due, sends it, and listens or
stays silent in between, all on one radio.

## Where to look in the code

| You want to | Look at |
|---|---|
| Use LTE from your app | `components/modem/lte_netif/include/lte_netif.h`, `apps/lte_sockets/main/main.c` |
| Follow a sign-in | `components/modem/lte_netif/lte_netif.c` (`radio_task`: the retry loop), `components/modem/lte_ue/lte_ue_api.c` (one sign-in), `lte_ue_access.c`, `lte_ue_setup.c`, `lte_ue_session.c` |
| See the 10 MHz PHY steps | `components/modem/phy10/` |
| See the 20 MHz path | `components/modem/lte_ue/lte_ue_20.c` (sign-in and link), `lte_ue_20_find.c` (the cell search), `components/modem/lte20/` |
| See the test cell | `components/tower/enb/` (radio), `components/tower/core/` (sign-in), `apps/cell_tower/main/app_main.c` |
| See 5G | `components/tower/nr/nr_gnb.h` (cell), `components/modem/nr_ue/include/nr_connect.h` (phone), `components/common/nr_l3/include/` (messages, link, core) |
| See the radio driver | `components/common/esp_sdr/include/esp_sdr/` |
