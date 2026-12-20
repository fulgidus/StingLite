# Overnight work queue (for /goal or /loop)

One item per turn, top to bottom. Each item: implement, add or extend a host test (`make -C tests test`),
build (`idf.py -B /opt/data/build_cell_scan build` from `apps/cell_scan`, after
`source /opt/data/home/esp-idf-v6.1.1/export.sh`), commit with a conventional message, push to
`origin main`. Mark the item `[x]` here in the same commit. When every item below is `[x]`, the goal is
done (a `/loop` stops with `LOOP_COMPLETE`).

Ground rules: receive-only (no TX symbols in `cell_scan`, `no_tx.cmake` enforces it); no SIM; host tests
must not be weakened to make a feature pass; docs (`docs/roadmap.md`, `README.md`, `docs/getting-started.md`,
`README.it.md`) updated in the same commit when behaviour changes. If the working tree is dirty from an
earlier run, finish and commit that first.

- [x] **Incomplete SIB1** (`incomplete_sib`, Rayhunter parity): `sib1_info` keeps the number of
      `schedulingInfoList` entries (`n_sched`); a SIB1 with fewer than 2 is flagged via
      `scan_sib1_incomplete()` in `scan_verdict.c`. Host test on two SIB1 golden vectors
      (`tests/sib1_incomplete_test.c`).
- [x] **SIB1 anomalies**: multiple PLMNs in a single-SIB1 cell (more than 1 entry in plmn list);
      `barred` set while full SI is broadcast. `scan_sib1_anomalies()` in `scan_verdict.c`; host
      test per rule with golden SIB1 vectors (`tests/sib1_anomaly_test.c`).
- [x] **SI schedule oddities**: announced SIB types vs `si_period_frames`/`si_window_ms` ranges
      (`scan_si_schedule_anomalies()`: `i*w + w > T_i` -> ` | si window overlaps`); a SIB announced
      but never decoded across the window (`read_other_sibs` records `sib_seen_mask`,
      `scan_si_unseen()` -> ` | announced SIB unseen`). Host test on golden SIB1 vectors
      (`tests/si_schedule_test.c`).
- [x] **Legacy-priority garbage**: legacy (SIB6/7) priority 0, and LTE priority 0 with a legacy
      priority > 0 — soft hints (`scan_priority_hints()`), never the downgrade verdict; host test on
      golden SIB vectors incl. the priority-0 variants (`tests/priority_hint_test.c`). "LTE set with
      legacy unset and vice versa" deliberately not flagged (it is the normal shape of most cells).
- [x] **Cell identity checks**: SIB1 band vs the frequency's band (`scan_band_of_khz()`, now in
      `scan_verdict.c`; mismatch -> ` | band mismatch (SIB1 N)`, `"band_mismatch":true`) and PCI
      sanity 0..503 (`"pci_out_of_range":true`). Host test
      (`tests/identity_check_test.c`) on the band table edges and the rules.
- [x] **Verdict surface**: a `verdict:` summary line (cells, none / legacy only / prefers legacy,
      flagged) and the pocket LED: WS2812 RGB on the SuperMini's GPIO48 (Kconfig `VERDICT_LED_GPIO`,
      -1 off) — red prefers legacy, amber a soft hint, green clean, off no cells;
      `verdict_led_rgb()` + `scan_cell_flagged()` host-tested (`tests/verdict_led_test.c`).
- [x] **Weak cells: MIB over several frames**: `read_mib()` takes a decode at once when the CRS sync
      is sure (strong cells, the one-frame path unchanged); otherwise it collects the attempts' decodes
      and `scan_mib_combine()` accepts only when at least two frames agree on the cell identity
      (nprb, ports, phich_res, phich_ext; the SFN comes from the agreeing frame).
      Host test `tests/mib_combine_test.c`.
- [x] **Docs**: after the above, reconcile `docs/roadmap.md` marks (moved what landed to Done: incomplete
      SIB1, SIB1 anomalies, SI schedule, priority hints, identity checks, verdict surface, weak-cell MIB;
      the ranking table marks the weak-cell row done and keeps 15/20 MHz as first).

Blocked for now: 15/20 MHz SIB1 (needs the 100-PRB SI path — big), TDD cells, 4-port cells,
sniffing a foreign UE (separate design), softsim bench. Do not start those unprompted.

## Verification (the goal contract)

- `make -C tests test` exits 0 (from `/opt/data/repos/StingLite`).
- `idf.py -B /opt/data/build_cell_scan build` ends with `Project build complete` and 0 warnings.
- every `[ ]` above is `[x]` and the tree is clean (`git status --short` empty, `origin/main == HEAD`).
