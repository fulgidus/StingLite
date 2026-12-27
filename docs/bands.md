# Bands

The S3's radio is made for 2.4 GHz Wi-Fi. It reaches about **1840 to 2780 MHz**. The scanner only listens, so it needs one direction in that range. A phone or a cell needs both.

| 4G band | Scanner | Phone | Cell | Why |
|---|:---:|:---:|:---:|---|
| **1** | ✅ | ✅ | ✅ | Both directions in reach |
| **7** | ✅ | 🟡 | ⬜ | In reach. Phone: 20 MHz wide cells only |
| 2, 23, 25, 30, 65 | ⬜ | ⬜ | ⬜ | In reach, not tried yet |
| 33 to 41 | ⬜ | ⬜ | ⬜ | In reach, but both directions share one frequency (TDD): not written yet |
| 3 | 🟡 | – | – | Phone to cell is too low (1710-1785 MHz). Scanner: only above 1840 MHz |
| 4, 66, 70 | ⬜ | – | – | Phone to cell is too low (1695-1780 MHz) |
| 5, 8, 12, 13, 20, 28, 71 | – | – | – | Too low (below 1000 MHz) |
| 42, 43, 48 | – | – | – | Too high (3400 MHz and up) |

**5G:** the scanner is tested on n1. It also searches n3 (part), n7, n25, n30, n34, n38 to n41, n66 and n70. The 5G phone and the 5G cell run on n1 only (2140 MHz down, 1950 MHz up). The common n78 (3300-3800 MHz) is too high and n28 (below 1000 MHz) too low.

<details>
<summary>Exact frequencies</summary>

| 4G band | Cell to phone (MHz) | Phone to cell (MHz) |
|---|---|---|
| 1 | 2110-2170 | 1920-1980 |
| 2 | 1930-1990 | 1850-1910 |
| 3 | 1805-1880 | 1710-1785 |
| 4 | 2110-2155 | 1710-1755 |
| 7 | 2620-2690 | 2500-2570 |
| 23 | 2180-2200 | 2000-2020 |
| 25 | 1930-1995 | 1850-1915 |
| 30 | 2350-2360 | 2305-2315 |
| 65 | 2110-2200 | 1920-2010 |
| 66 | 2110-2200 | 1710-1780 |
| 70 | 1995-2020 | 1695-1710 |
| 38 | 2570-2620 | the same |
| 39 | 1880-1920 | the same |
| 40 | 2300-2400 | the same |
| 41 | 2496-2690 | the same |

</details>
