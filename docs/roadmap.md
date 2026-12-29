# Roadmap (StingLite)

Upstream wants a modem. This fork wants a **cheap, passive cell-site auditor**: a few euros of hardware
(an ESP32-S3 supermini + antenna), no SIM, no transmit, and a verdict when the cell ecosystem looks
non-compliant — a 2G downgrade pushed, a SIB the standard does not allow, a cipher stripped.

Target: about **half of Rayhunter**, the money spent on hardware instead of on a laptop, and a red LED
when something is off. That is a win.

Marks: `[x]` done, `[ ]` to do, `[~]` needs a lab bench.

## Done

- [x] SIB3/5/6/7 priorities decoded (`components/common/lte_phy/system_info.c`) from the broadcast.
- [x] Review follow-up on upstream PR #23 — **ported into this fork's main** too: SIB3/SIB5 layouts
      fixed (optional bitmap before q-Hyst, q-OffsetCell 5 bits, PhysCellIdRange), every
      `sib-TypeAndInfo` entry walked (`esp_sdr_si_scan`), per-entry SI period/slot sweep,
      si-Periodicity 7 guard, 320-byte SI buffer, phy10 priority sweep opt-in. Board field-validation
      remains `[~]`.
- [x] SI schedule from SIB1 (`sib_schedule_mask`, `si_period_frames`, `si_window_ms`); the other SIBs
      read in the SI window (`read_other_sibs`).
- [x] 2G-downgrade verdict on the scan line and in the JSON: `prefers legacy` (legacy > LTE),
      `legacy only` (legacy advertised, no LTE priority) — `scan_verdict.c`, host-tested.
- [x] Host golden-vector tests, run in CI (`make -C tests test`).
- [x] **Incomplete SIB1** (Rayhunter `incomplete_sib`): `schedulingInfoList` with fewer than 2 entries
      flagged (`n_sched` in `sib1_info`; `scan_sib1_incomplete()` in `scan_verdict.c`; ` | sib1
      incomplete` on the scan line, `"sib1_incomplete":true` in JSON) — host-tested on two SIB1
      golden vectors (`tests/sib1_incomplete_test.c`).
- [x] **SIB1 anomalies**: more than one PLMN in the PLMN-IdentityList (` | multi-plmn`,
      `"sib1_multi_plmn":true`) and `barred` while still scheduling SI (` | barred with SI`,
      `"sib1_barred_si":true`) — `scan_sib1_anomalies()` + `tests/sib1_anomaly_test.c`.
- [x] **SI schedule oddities**: an SI window spilling past its period (`i*w + w > T_i`:
      ` | si window overlaps`, `"si_window_overlap":true`), and an announced SIB (3/5/6/7) that never
      decoded in the SI window sweep (` | announced SIB unseen`, `"si_unseen":true`) —
      `scan_si_schedule_anomalies()`, `scan_si_unseen()` + `tests/si_schedule_test.c`.
- [x] **Legacy-priority garbage** (soft priority hints, never the verdict): legacy (SIB6/7) priority
      decoded as 0 (` | legacy prio 0`, `"legacy_prio_zero":true`) and LTE priority 0 while a legacy
      one is present > 0 (` | lte prio 0 with legacy`, `"lte_prio_zero":true`) —
      `scan_priority_hints()` + `tests/priority_hint_test.c`. "LTE priority set with legacy unset and
      vice versa" is not flagged: it is the normal shape of most cells.
- [x] **Cell identity checks**: SIB1 `freqBandIndicator` vs the band the downlink frequency implies
      (` | band mismatch (SIB1 N)`, `"band_mismatch":true`) and PCI outside 0..503 (` | pci out of
      range`, `"pci_out_of_range":true`) — `scan_cell_identity_anomalies()`, `scan_band_of_khz()`
      (the band table moved there) + `tests/identity_check_test.c`.
- [x] **Verdict surface**: the `verdict:` summary line and the SuperMini's onboard WS2812 RGB LED
      (GPIO48, Kconfig `VERDICT_LED_GPIO`) — red prefers legacy, amber a soft hint, white a cell not read, green clean, off
      no cells — so a supermini in a pocket tells without a serial console.
- [x] **Weak cells: MIB over several frames**: a strong cell (sure CRS sync) is taken on one frame;
      otherwise `scan_mib_combine()` accepts a MIB only when two frames agree on the cell identity
      (nprb, ports, phich_res, phich_ext) — `tests/mib_combine_test.c`.

## Now: more detectors from the broadcast alone (no connection, no SIM)

Passive, nothing beyond what the scanner already hears.

- [~] **Cardputer ADV screen + launcher**: `components/cardputer_ui` (ST7789 240x135 strip display, TCA8418
      keyboard, battery ADC on GPIO10) and the `apps/cell_scan/main/board.c` hooks: the six screens (Overview,
      Cells, Details, Capture, Meter, Diag) with key navigation, the battery icon with a charging bolt, the
      quick-action letters and `?` legend; `scripts/make_cardputer_bin.sh` builds the `.bin` for the M5
      Launcher (`CARDPUTER=1`). Host-tested layout/state (`tests/ui_layout_test.c`, `tests/ui_state_test.c`);
      the display orientation, the keymap and the battery divider are untested on a board.
- [x] **TAC anomaly (special values)**: flag SIB1 TAC 0x0000 or 0xffff as a soft SIB1 hint —
      ` | tac anomaly`, JSON `sib1_tac_anomaly`, host-tested. **Still open:** identifying a TAC
      that belongs to another area needs a known TAC list/expected area; no offline data today.

## Next: sniff the downlink of a UE (still no connection of our own)

The stiff part of Rayhunter, and the base for null cipher, redirect and IMSI request. No softsim: we
follow someone else's handshake.

- [x] **RNTI chase**: RA-RNTI (known) -> RAR (T-CRNTI + grant) -> RRCConnectionSetup (C-RNTI in clear) ->
      follow that UE's DL-DCCH. No brute force. The pure steps (`scan_rnti_ra_rnti`,
      `scan_rnti_rar_tcrnti`, `scan_rnti_ra_list` from SIB2) are host-tested; the scan prints the cell's
      RA-RNTIs (` | ra-rnti`, JSON `ra_rnti`).
- [x] **DL chain for a foreign UE**: PDCCH -> DCI -> PDSCH -> CRC -> MAC -> RLC -> RRC. The host-testable
      framing (DL-CCCH, DL-DCCH header, MAC -> RLC AM free-running VR(R) -> PDCP -> RRC) is in
      `s3_lte_dl.c` and tested (`tests/foreign_dl_test.c`); the PHY paths exist
      (`esp_sdr_dl_crnti_decode`, PDSCH, turbo) but are still wired for our own UE only.
- [x] **Null cipher** (Rayhunter `null_cipher`): `SecurityModeCommand` and
      `RRCConnectionReconfiguration` (`securityConfigHO`) carrying `EEA0`, sent in clear before
      security is on. Host parsers + rule in `s3_lte_dl.c` / `scan_verdict.c` (`s3_lte_rrc_reconfig_security`,
      `s3_lte_foreign_null_cipher`, `scan_null_cipher`), golden vectors from the ASN.1, JSON
      `null_cipher`, LED red; the capture side is still own-UE only. `nas_null_cipher` (NAS EEA0) not
      wired yet.
- [x] **Connection redirect** (Rayhunter `connection_redirect_2g_downgrade`): `RRCConnectionRelease`
      with `redirectedCarrierInfo` at GERAN/UTRA. Parser `s3_lte_rrc_release_redirect()` + rule
      `scan_redirect_downgrade()` (geran/utra-fdd/utra-tdd), golden vectors from the ASN.1, scan line
      ` | redirect`, JSON `redirect`; the capture side is still own-UE only.
- [x] **IMSI request** (Rayhunter `imsi_requested`): NAS `IdentityRequest` outside a valid attach
      sequence. NAS `identity_type` in `s3_lte_nas_parse`; tracker `scan_imsi_on()` in
      `scan_verdict.c` (HIGH: identity after auth/after disconnect/disconnect after identity without
      auth; INFO: no auth within 50 messages), `scan_imsi_event_for_nas()`, host-tested; scan line
      ` | imsi request`, JSON `imsi_request`. The capture side is the PHY's (own-UE only today).
- [x] **Detection engine**: the small state machine that turns the above into one verdict per cell
      ("clean", "not read", "hint", "legacy only", "downgrade", "redirect", "identity asked", "cipher stripped") —
      `scan_detect()` in `scan_verdict.c`, worst finding first; the LED colours, the scan summary line
      and the per-cell JSON `verdict` are driven by it (host-tested).

## Later: our own UE (needs a lab)

- [~] **SoftSIM attach** (`lte_sockets`, lab build): we are the UE, and what the UE sees (RRC/NAS) is
      readable without chasing anyone. Lab bench only.
- [~] **Bench for the downgrade**: srsENB with SIB6/7 preferring 2G, cabled through attenuators in a
      shield, to verify the decoder end to end.
- [ ] **Upstream the generic parts**: the SIB decoders are already in upstream PR #23.

## Non-goals (deliberate)

- Transmit. The scanner image is receive-only (`no_tx.cmake` fails the link on any TX symbol).
- A modem / a SIM slot / 5G NR.
- A web UI: serial console first, LED second.
- Anything needing a licensed band in the air: lab only, cabled and shielded.

## What is left of the NoModem roadmap

Not ours to drive, but a few items are on the path to a working detector. Ranked by what blocks detection:

| Upstream item | Do we need it | Why |
|---|---|---|
| SIB1 details for 15 / 20 MHz cells | **done upstream** (lte20, PSRAM; merged in) | Italian cells are 10/15/20 MHz: without SIB1 on 15/20 the detector sees no priorities there. Today `scan.c` reads SIB1 only for `nprb == 50 && ports == 2`; `esp_sdr_si_from_capture` is 50-PRB hard-wired (`NCRS`), `lte20` has no SIB parser. Parser + buffer done (`SCAN_SIB1_MAX_BYTES` 320, wide SIB1 golden vectors, `tests/sib1_wide_test.c`); the capture part needs a wide cell |
| Weak cells: MIB over several frames | **done** | low SNR (trains, indoors) gave `no MIB (weak?)`; two agreeing frames now confirm the MIB (`scan_mib_combine()`) |
| TDD cells (B38/41 in Italy) | medium | TDD is only named today; the SIB1 `tdd-Config` is parsed now (sa/ssp, `tests/sib1_tdd_test.c`); the TDD capture path needs a TDD cell |
| SIB1 for 1 / 4-port cells | **done upstream** (4-port SFBC-FSTD; merged in) | 4-port MIMO cells exist; the MIB path is 2-port only. The accept decision is done (`scan_mib_accept()`, `tests/mib_accept_test.c`: a 4-port cell is named `2-port cells only for now`); the 4-port CRS capture is the PHY's |
| SIB1 details for 5 / 3 / 1.4 MHz | upstream: 15 MHz done, 5/3/1.4 still open | same path as 15/20; the width decision is in `scan_mib_accept()` (named `10 MHz cells only for now`), the PRB loop still needs generalising |
| Faster full scan | low | about 3000 points; UX only, not detection |
| Extended CP cells | low | rare; `scan_mib_accept()` names them (`extended CP: not supported`, `tests/mib_accept_test.c`), the PHY path stays out |
| More bands | **not ours** | the S3 radio stops at 1.84–2.69 GHz (B1, 3, 7, 30, …); bands 8/20/28 — the Italian coverage layer — need another board |
| The "Connecting" table (20 MHz DNS/sockets, longer links, IPv6, …) | **not ours** | lab modem work, does not touch the detector |

Upstream's roadmap is the place for their own list; the table above is only what we have to borrow.

Reports still help: a [scan report](../.github/ISSUE_TEMPLATE/scan-report.yml) or a
[board report](../.github/ISSUE_TEMPLATE/board-report.yml) tells which boards, antennas and bands work.
