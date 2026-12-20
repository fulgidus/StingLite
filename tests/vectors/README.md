# Test vectors

`rrc_8_6_0.asn` is the 3GPP TS 36.331 ASN.1 (version 8.12.0, LTE RRC) module, taken from the
`eerimoq/asn1tools` test corpus (`tests/files/3gpp/rrc_8_6_0.asn`). It is the reference the
SIB3/5/6/7 parsers in `components/lte_phy/system_info.c` were checked against, field by field.

It is checked in so the golden vectors can be regenerated offline, with no download:

    python3 -m venv /tmp/asn1 && /tmp/asn1/bin/pip install asn1tools==0.169.0
    /tmp/asn1/bin/python scripts/gen_sib_vectors.py

The script prints the hex payloads and the expected `cellReselectionPriority` that
`tests/sib_golden_test.c` asserts (the priority-0 SIB5/6/7 variants are in `tests/priority_hint_test.c`),
plus the SIB1 payloads (`sib1`, `sib1_two_si`, `sib1_two_plmn`,
`sib1_barred`, `sib1_si_five`, `sib1_si_four`, `sib1_si_two`) used by `tests/sib1_app_golden_test.c`,
`tests/sib1_incomplete_test.c`, `tests/sib1_anomaly_test.c` and `tests/si_schedule_test.c`.
`asn1tools` is needed only to regenerate the vectors, not to build the firmware or run the tests
(the payloads are constants in the test source).
