# Third-party files

Copied unchanged from these projects (each folder's `UPSTREAM.txt` gives the exact commit and file list):

| Folder | Project | Licence | Used for |
|---|---|---|---|
| `srsran/` | [srsRAN 4G](https://github.com/srsran/srsRAN_4G) | AGPL-3.0 | LTE PHY headers; parts of `components/common/lte_phy` are derived from srsRAN code |
| `esp-dsp/` | [esp-dsp](https://github.com/espressif/esp-dsp) | Apache-2.0 | Fast FFT kernels for the S3 |
| `esp-sdr/` | [esp-sdr](https://github.com/ESPARGOS/esp-sdr) | GPL-3.0 | Radio tuning tables |
| `onomondo-uicc/` | [onomondo-uicc](https://github.com/onomondo/onomondo-uicc) | GPL-3.0 (Milenage/AES also BSD-3-Clause) | SoftSIM profile parsing, Milenage authentication |

The project's own code is AGPL-3.0-or-later, and the firmware as a whole is distributed under AGPL-3.0-or-later
(see the top-level `LICENSE`). The GPL-3.0 and Apache-2.0 files above keep their own licences: both may be combined
into an AGPL-3.0 program. Outside this folder, `components/common/esp_sdr` stays GPL-3.0-or-later (based on
[ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr), via the
[esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr) port this project started from), and the files of
`components/common/lte_phy`, `components/modem/lte20` and `components/tower/enb` that carry srsRAN's copyright line are derived from srsRAN code
(AGPL-3.0).

The photo `docs/img/devkitc-1.jpg` (ESP32-S3-DevKitC-1) is from Espressif's
[esp-dev-kits](https://github.com/espressif/esp-dev-kits) documentation (Apache-2.0), cropped and resized.
