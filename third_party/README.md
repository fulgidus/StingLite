# Third-party files

Copied unchanged from these projects (each folder's `UPSTREAM.txt` gives the exact commit and file list):

| Folder | Project | Licence | Used for |
|---|---|---|---|
| `esp-sdr/` | [esp-sdr](https://github.com/ESPARGOS/esp-sdr) | GPL-3.0 | Radio tuning tables |
| `onomondo-uicc/` | [onomondo-uicc](https://github.com/onomondo/onomondo-uicc) | GPL-3.0 (Milenage/AES also BSD-3-Clause) | SoftSIM profile parsing, Milenage authentication |

Not in this folder: the speech coder [opencore-amr](https://sourceforge.net/projects/opencore-amr) 0.1.6 (Apache-2.0),
for test calls on 5G. A build with `CONFIG_AMR_NB` downloads it and checks its SHA-256
(`components/common/amr/fetch.cmake`); no other build needs it.

The project's own code is AGPL-3.0-or-later, and the firmware as a whole is distributed under AGPL-3.0-or-later
(see the top-level `LICENSE`). The GPL-3.0 and Apache-2.0 files above keep their own licences: both may be combined
into an AGPL-3.0 program. Outside this folder, `components/common/esp_sdr` stays GPL-3.0-or-later (based on
[ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr), via the
[esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr) port this project started from), and the files of
`components/common/lte_phy`, `components/modem/lte20` and `components/tower/enb` that carry srsRAN's copyright line are derived from
[srsRAN 4G](https://github.com/srsran/srsRAN_4G) (AGPL-3.0, the top-level `LICENSE`).

The photo `docs/img/devkitc-1.jpg` (ESP32-S3-DevKitC-1) is from Espressif's
[esp-dev-kits](https://github.com/espressif/esp-dev-kits) documentation (Apache-2.0), cropped and resized.
