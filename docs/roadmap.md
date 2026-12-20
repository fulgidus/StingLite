# Roadmap (StingLite)

Upstream wants a modem. This fork wants a **cheap, passive cell-site auditor**: a few euros of hardware
(an ESP32-S3 supermini + antenna), no SIM, no transmit, and a verdict when the cell ecosystem looks
non-compliant — a 2G downgrade pushed, a SIB the standard does not allow, a cipher stripped.

Target: about **half of Rayhunter**, the money spent on hardware instead of on a laptop, and a red LED
when something is off. That is a win.

Marks: `[x]` done, `[ ]` to do, `[~]` needs a lab bench.

## Done

- [x] SIB3/5/6/7 priorities decoded (`components/lte_phy/system_info.c`) from the broadcast.
- [x] SI schedule from SIB1 (`sib_schedule_mask`, `si_period_frames`, `si_window_ms`); the other SIBs
      read in the SI window (`read_other_sibs`).
- [x] 2G-downgrade verdict on the scan line and in the JSON: `prefers legacy` (legacy > LTE),
      `legacy only` (legacy advertised, no LTE priority) — `scan_verdict.c`, host-tested.
- [x] Host golden-vector tests, run in CI (`make -C tests test`).

## Now: more detectors from the broadcast alone (no connection, no SIM)

Passive, nothing beyond what the scanner already hears.

- [ ] **Incomplete SIB1** (Rayhunter `incomplete_sib`): `schedulingInfoList` with fewer than 2 entries is
      malformed. We parse it already; keep the entry count in `sib1_info` and raise the flag.
- [ ] **SIB1 anomalies**: a TAC that belongs to another area; more than one network in the PLMN list;
      `barred` set while broadcasting full SI.
- [ ] **SI schedule oddities**: `si-Periodicity`/`si-WindowLength` inconsistent with the announced SIB
      types; a SIB announced but never sent.
- [ ] **Legacy-priority garbage**: SIB6/7 priorities that are 0 or duplicated; an LTE cell advertising
      GSM/UTRA carriers when there is no 2G around.
- [ ] **Cell identity checks**: a PCI outside the expected range for the band; EARFCN/band mismatch in
      SIB1.
- [ ] **Verdict surface**: red LED (and optionally OLED/buzzer) on the "something is off" flag, so a
      supermini in a pocket tells without a serial console.

## Next: sniff the downlink of a UE (still no connection of our own)

The stiff part of Rayhunter, and the base for null cipher, redirect and IMSI request. No softsim: we
follow someone else's handshake.

- [ ] **RNTI chase**: RA-RNTI (known) -> RAR (T-CRNTI + grant) -> RRCConnectionSetup (C-RNTI in clear) ->
      follow that UE's DL-DCCH. No brute force.
- [ ] **DL chain for a foreign UE**: PDCCH -> DCI -> PDSCH -> CRC -> MAC -> RLC -> RRC. The PHY paths
      exist (`esp_sdr_dl_crnti_decode`, PDSCH, turbo); today they are wired for our own UE only.
- [ ] **Null cipher** (Rayhunter `null_cipher`, `nas_null_cipher`): `SecurityModeCommand` and
      `RRCConnectionReconfiguration` carrying `EEA0`, sent in clear before security is on.
- [ ] **Connection redirect** (Rayhunter `connection_redirect_2g_downgrade`): `RRCConnectionRelease`
      with `redirectedCarrierInfo` at GERAN/UTRA.
- [ ] **IMSI request** (Rayhunter `imsi_requested`): NAS `IdentityRequest` outside a valid attach
      sequence.
- [ ] **Detection engine**: the small state machine that turns the above into one verdict per cell
      ("clean", "downgrade", "cipher stripped", "identity asked") instead of log lines.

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

Not ours to drive: 20 MHz SIB1, 5/15 MHz SIB1 details, 1/4-port cells, TDD cells, weak-cell multi-frame
MIB, extended CP, faster full scan, the whole "Connecting" table. Upstream's roadmap is the place for
those; the list above is ours.

Reports still help: a [scan report](../.github/ISSUE_TEMPLATE/scan-report.yml) or a
[board report](../.github/ISSUE_TEMPLATE/board-report.yml) tells which boards, antennas and bands work.
