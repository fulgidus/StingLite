# Overnight work queue, tier 2: downlink sniff (for /goal)

One item per turn, top to bottom. Each item: implement, add or extend a host test (`make -C tests test`),
build (`idf.py -B /opt/data/build_cell_scan build` from `apps/cell_scan`, after
`source /opt/data/home/esp-idf-v6.1.1/export.sh`), commit with a conventional message, push to
`origin main`. Mark the item `[x]` here in the same commit. When every item below is `[x]`, the goal is
done.

Context: the passive broadcast detectors are done (docs/work-queue.md, all `[x]`). This tier is the
**downlink of a UE**: receive-only, no SIM, no connection of our own — we follow someone else's
handshake the way Rayhunter does, across a passive LTE downlink capture. The PHY paths already exist
(`esp_sdr_dl_crnti_decode`, PDSCH, turbo, `dl_rar.c` / `dl_crnti.c`); they are wired only for our own UE
today (`phy10_rach.c`). Do NOT add transmit, do NOT add a softsim, do NOT weaken a host test.

Hard rule: a rule that decides a verdict from captured bits lives in `scan_verdict.c` (host-buildable,
host-tested with golden vectors, never ESP-IDF); the ESP code only feeds it. If an item turns out to
need a board or a lab bench to be believed, leave it `[ ]` with a note and stop.

- [ ] **RNTI chase**: from a captured cell, list the RNTIs it addresses. An RA-RNTI is known
      (`1 + t_id + 10*f_id`, t_id 0..9, f_id 0..5), predicted from the PRACH resources in SIB2; a
      RAR addressed to it carries the T-CRNTI and a grant. Then RRCConnectionSetup (in clear) carries
      the C-RNTI. Implement `scan_rnti_ra_rnti(t_id, f_id)` and the T-CRNTI / C-RNTI extraction from a
      decoded RAR / RRC payload as host-testable pure functions + golden vectors; no brute force scan
      of all 65536 RNTIs on the air. Log what is found (console line, JSON).
- [ ] **DL chain for a foreign UE**: PDCCH -> DCI -> PDSCH -> CRC -> MAC -> RLC -> RRC for a C-RNTI that
      is NOT ours. Reuse `esp_sdr_dl_crnti_decode`; add the RLC/PDCP demux that turns the decoded TB
      into an RRC message (host-testable framing: RLC UM/AM header parse, segmentation, reassembly).
      Keep the existing own-UE path intact.
- [ ] **Null cipher** (Rayhunter `null_cipher`, `nas_null_cipher`): `SecurityModeCommand` and
      `RRCConnectionReconfiguration` carrying `EEA0` (ciphering algorithm 0 = no ciphering), sent in
      clear before security is on. A host-side ASN.1 parser for the DL-DCCH SecurityModeCommand (the
      cipheringAlgorithm field) + golden vectors from the ASN.1; wire it into the chain; a null cipher
      sets `VERDICT_HS_NULL_CIPHER` (LED red) and a JSON `null_cipher` field.
- [ ] **Connection redirect** (Rayhunter `connection_redirect_2g_downgrade`):
      `RRCConnectionRelease` with `redirectedCarrierInfo` set to GERAN / UTRA (directions 45/65,
      ARFCN). A host parser for the release message + golden vector, then it is a verdict `redirect`
      on the scan line and in JSON.
- [ ] **IMSI request** (Rayhunter `imsi_requested`): NAS `IdentityRequest` (type "imsi") outside a
      valid attach sequence. Host state machine (attach sequence tracker) + NAS parser; a verdict
      `imsi request`.
- [ ] **Detection engine**: the small state machine that turns the above into one verdict per cell
      ("clean", "downgrade", "cipher stripped", "identity asked", "redirect") instead of log lines —
      `scan_verdict.c`, host-tested, the LED colours and the scan summary line driven by it.

Blocked for now (do not start unprompted): 15/20 MHz SIB1 (100-PRB SI path), TDD cells, 4-port cells,
softsim bench. Those need a board or a lab bench.

## Verification (the goal contract)

- `make -C tests test` exits 0 (from `/opt/data/repos/StingLite`).
- `idf.py -B /opt/data/build_cell_scan build` ends with `Project build complete` and 0 warnings,
  and `no_tx.cmake` still passes (no TX symbols in the image).
- every `[ ]` above is `[x]` (or left `[ ]` with a note that it needs a bench) and the tree is clean
  (`git status --short` empty, `origin/main == HEAD`).
