# Overnight work queue, tier 2: downlink sniff and the missing SIB1 shapes (for /goal)

One item per turn, top to bottom. Each item: implement, add or extend a host test (`make -C tests test`),
build (`idf.py -B /opt/data/build_cell_scan build` from `apps/cell_scan`, after
`source /opt/data/home/esp-idf-v6.1.1/export.sh`), commit with a conventional message, push to
`origin main`. Mark the item `[x]` here in the same commit. When every item below is `[x]`, the goal is
done.

Context: the passive broadcast detectors are done (the first queue, removed after completion). This tier has two
parts:

1. **Downlink of a UE**: receive-only, no SIM, no connection of our own — we follow someone else's
   handshake the way Rayhunter does, across a passive LTE downlink capture. The PHY paths already exist
   (`esp_sdr_dl_crnti_decode`, PDSCH, turbo, `dl_rar.c` / `dl_crnti.c`); they are wired only for our own
   UE today (`phy10_rach.c`).
2. **The SIB1/MIB shapes the scanner refuses today** (15/20 MHz cells, TDD cells, 4-port cells, the
   1.4/3/5 MHz widths, extended CP): the decode side is PHY code, but the *parsing and the decision* are
   plain C and host-testable with golden vectors from the ASN.1 (`tests/vectors/rrc_8_6_0.asn`,
   `scripts/gen_sib_vectors.py`). Everything host-testable goes in and is tested in CI
   (`.github/workflows/tests.yml`). Only what needs a real capture/board to be *believed* is left out.

Do NOT add transmit, do NOT add a softsim, do NOT weaken a host test.

Hard rule: a rule that decides a verdict from captured bits lives in `scan_verdict.c` (host-buildable,
host-tested with golden vectors, never ESP-IDF); the ESP code only feeds it. If an item turns out to
need a board or a lab bench to be believed, leave it `[ ]` with a note and stop.

## 1. Downlink sniff

- [x] **RNTI chase**: from a captured cell, list the RNTIs it addresses. An RA-RNTI is known
      (`1 + t_id + 10*f_id`, t_id 0..9, f_id 0..5; FDD: f_id 0), predicted from the PRACH resources in
      SIB2; a RAR (MAC PDU, 36.321 6.2.2) addressed to it carries the T-CRNTI and a grant. The UE then
      answers on the UL-CCCH and RRCConnectionSetup (DL-CCCH, in clear) is decoded with that T-CRNTI:
      after contention resolution the UE's C-RNTI **is** that T-CRNTI (36.321 5.1.5) — the setup payload
      has no RNTI field of its own, the PDCCH address is the RNTI. Implemented: `scan_rnti_ra_rnti(t_id,
      f_id)`, `scan_rnti_rar_tcrnti(pdu, len, rapid)` from a RAR MAC PDU, `scan_rnti_ra_list(prach_index,
      sfn_parity, ...)` from SIB2's prach-ConfigIndex (FDD format 0, cross-checked against
      `esp_sdr_prach_format0_opportunity`), all host-tested on RAR golden vectors
      (`tests/rnti_chase_test.c`). SIB2 is decoded in `read_other_sibs()` (`c->prach_index`); the scan
      line prints ` | ra-rnti 5,10` and JSON `"ra_rnti":[...]`. No brute force over 65536 RNTIs.
- [x] **DL chain for a foreign UE**: PDCCH -> DCI -> PDSCH -> CRC -> MAC -> RLC -> RRC for a C-RNTI that
      is NOT ours. Host-testable framing added in `components/modem/lte_ue/s3_lte_dl.c` (own-UE path intact):
      `s3_lte_rrc_dl_ccch` (DL-CCCH: RRCConnectionSetup etc. + transaction), `s3_lte_rrc_dl_dcch_header`
      (any DL-DCCH message type + transaction), `s3_lte_foreign_dl_mac` (MAC demux -> CCCH as RLC-less
      RRC, or SRB1 as RLC AM with a free-running VR(R) set by the first AMD PDU -> 1-byte PDCP SRB header
      -> RRC DL-DCCH header). Host-tested on golden RRC payloads from the ASN.1 (`tests/foreign_dl_test.c`).
- [x] **Null cipher** (Rayhunter `null_cipher`): `SecurityModeCommand` and
      `RRCConnectionReconfiguration` (`securityConfigHO`) carrying `EEA0` (cipheringAlgorithm 0 = no
      ciphering), sent in clear before security is on. Host parsers in `s3_lte_dl.c`:
      `s3_lte_rrc_security_mode_command` (existing, EEA field), `s3_lte_rrc_reconfig_security`
      (new: securityConfigHO), `s3_lte_sec_null_cipher` and `s3_lte_foreign_null_cipher` (a decoded
      foreign DL-DCCH message is a null cipher when its algorithm is EEA0); `scan_null_cipher()` in
      `scan_verdict.c`. Golden vectors from the ASN.1 (eea0/eea2 for both messages) in
      `tests/foreign_dl_test.c` / `tests/verdict_led_test.c`; scan line ` | null cipher`, JSON
      `"null_cipher":true`, LED `VERDICT_HS_NULL_CIPHER` (red). The capture side that fills the flag is
      the PHY's (still own-UE only) — the `null_cipher` field is set by the DL chain when it runs.
      `nas_null_cipher` (NAS SecurityModeCommand EEA0): the NAS parser `s3_lte_nas_parse` already
      exposes `eea`; not wired into the scan yet (no foreign NAS capture).
- [x] **Connection redirect** (Rayhunter `connection_redirect_2g_downgrade`):
      `RRCConnectionRelease` with `redirectedCarrierInfo` set to GERAN / UTRA. Host parser in
      `s3_lte_dl.c`: `s3_lte_rrc_release_redirect()` (release cause, optional preamble, the
      RedirectedCarrierInfo CHOICE -> RAT) and `s3_lte_foreign_redirect()`; verdict rule
      `scan_redirect_downgrade()` in `scan_verdict.c` (geran / utra-fdd / utra-tdd, not eutra);
      `scan_redirect_name()` for the tag. Golden vectors from the ASN.1 (eutra, geran, utra-FDD,
      utra-TDD, no redirect) in `tests/foreign_dl_test.c`. Per-cell `redirect_rat` in `scan.h`; scan
      line ` | redirect geran` and JSON `"redirect":"geran"`. The ARFCN is not decoded yet and the
      capture side that fills the flag is the PHY's (own-UE only today).
- [x] **IMSI request** (Rayhunter `imsi_requested`): NAS `IdentityRequest` (type "imsi") outside a
      valid attach sequence. NAS parser: `s3_lte_nas_parse` now exposes `identity_type` (TS 24.301
      9.9.3.4: 1 IMSI, 2 IMEI, 3 IMEISV). State machine in `scan_verdict.c`: `scan_imsi_tracker` /
      `scan_imsi_on()` (HIGH: identity after auth, identity after a disconnect, disconnect after
      identity without auth; INFO: no auth within SCAN_IMSI_TIMEOUT = 50 messages — Rayhunter's
      chain), `scan_imsi_is_imsi_type()` (IMSI/IMEI only; IMEISV routine),
      `scan_imsi_event_for_nas()` (EMM type byte -> event). Host-tested (`tests/imsi_request_test.c`)
      on a golden DL-DCCH dlInformationTransfer carrying `07 55 01` and a hand-built 24.301
      Authentication Request. Per-cell `imsi_verdict`; scan line ` | imsi request`, JSON
      `"imsi_request":"high"` / `"info"`. The capture side is the PHY's (own-UE only today).
- [x] **Detection engine**: one verdict per cell, worst finding first — `scan_detect()` in
      `scan_verdict.c` (`enum scan_cell_verdict`: `cipher stripped` > `identity asked` > `redirect` >
      `downgrade` > `legacy only` > `hint` > `not read` > `clean`; `scan_cell_verdict_name()`, `scan_detect_worst()`,
      `struct scan_signals`). The LED colours (`verdict_led_rgb` / `verdict_led_plan` /
      `verdict_led_run` now take the verdict), the scan summary line (`verdict: N cells, clean C, not read U, hint H,
      legacy only L, downgrade D, redirect R, identity asked I, cipher stripped S (worst: ...)`) and the
      per-cell JSON `"verdict"` are driven by it. Host-tested (`tests/verdict_led_test.c`).

## 2. The SIB1 / MIB shapes still refused today

Host-testable parts, on golden vectors from the ASN.1 in `tests/vectors/rrc_8_6_0.asn` (generate with
`scripts/gen_sib_vectors.py`). The capture side (`esp_sdr_si_from_capture`, `pdsch_decode`) stays the
PHY's job; the parser must accept the shape and the scanner must not skip the cell.

- [x] **15 / 20 MHz cells**: `scan.c` reads SIB1 only for `nprb == 50 && ports == 2`; a 100-PRB
      (20 MHz) or 75-PRB (15 MHz) cell shows `details: 10 MHz cells only for now` (`payload[128]` was
      sized for a 10 MHz SIB1). The SIB1 ASN.1 layout is the same; the payload grows with
      `schedulingInfoList`. Done host-side: `SCAN_SIB1_MAX_BYTES` (320) in `scan.h`, the SIB1 buffer in
      `read_sib1()` now that size; golden wide SIB1 vectors from the ASN.1 (`scripts/gen_sib_vectors.py`:
      `sib1_wide8` 57 B, `sib1_wide32` 226 B — 32 SI messages x 9 SIB types) parsed by `sib1_cell()` and
      checked with `scan_sib1_*` in `tests/sib1_wide_test.c`. The capture path
      (`esp_sdr_si_from_capture`, still 50-PRB) is the PHY's and needs a wide cell.
- [x] **TDD cells**: `sib1.c` sets `out->tdd` from the SIB1 optional bit and then skipped the 7-bit
      `tdd-Config`. Now parsed: `sib1_info.tdd_sa` (subframeAssignment sa0..sa6) and `sib1_info.tdd_ssp`
      (specialSubframePatterns ssp0..ssp8), -1 when the SIB1 carries no TDD-Config. Golden TDD SIB1
      vector from the ASN.1 (band 38, sa1/ssp7) in `scripts/gen_sib_vectors.py` (`sib1_tdd`) and
      `tests/sib1_tdd_test.c` (plus an FDD SIB1 with no tdd-Config). The scan line keeps naming TDD
      cells (`TDD: not supported (sa1 ssp7)` when decoded) until the PHY path exists.
- [x] **4-port cells**: the MIB `antennaPorts` is 1, 2 or 4; `read_mib()` keeps a MIB only when
      `mib.nprb == 50 && mib.ports == 2` for details. Done: `scan_mib_accept(nprb, ports, layout)` in
      `scan_verdict.c` returns the reason (`SCAN_DETAILS_PORTS` for 1 or 4 ports) and `scan_details_text()`
      the scan line's sentence (`details: 2-port cells only for now`), so a 4-port cell is *named* with
      the right reason; `tests/mib_accept_test.c` covers 4/1 port and the precedence. The 4-port CRS
      capture stays the PHY's.
- [x] **1.4 / 3 / 5 MHz cells**: the MIB `nprb` can be 6, 15, 25 too. The same `scan_mib_accept()` names
      them (`SCAN_DETAILS_WIDTH` -> `details: 10 MHz cells only for now`); the SIB1 ASN.1 does not depend
      on the width (the golden `sib1` vector already parses at any nprb; the width is in the MIB), tested
      in `tests/mib_accept_test.c` for nprb 6/15/25/75/100.
- [x] **Extended CP cells**: `layout == CS_FDD_EXT` is named but nothing more; the SIB1 parse does not
      depend on the CP length. Now in the same decision function (`SCAN_DETAILS_EXT_CP` -> `extended CP:
      not supported`; a TDD layout outranks it), `tests/mib_accept_test.c`.

## Not host-testable (needs a board or a lab bench — do not start unprompted)

- SoftSIM attach (`lte_sockets`, lab build): needs a SIM/softsim and a bench cell.
- The capture side of 15/20 MHz and TDD (PHY `pdsch_decode`/`esp_sdr_si_from_capture` on a real
  wide/TDD cell): needs a wide or TDD cell, or a public LTE capture dump (srsRAN sample captures)
  wired into an optional test.
- Anything needing a licensed band in the air: lab only, cabled and shielded.

## Verification (the goal contract)

- `make -C tests test` exits 0 (from `/opt/data/repos/StingLite`).
- `idf.py -B /opt/data/build_cell_scan build` ends with `Project build complete` and 0 warnings,
  and `no_tx.cmake` still passes (no TX symbols in the image).
- every `[ ]` above is `[x]` (or left `[ ]` with a note that it needs a bench) and the tree is clean
  (`git status --short` empty, `origin/main == HEAD`).
