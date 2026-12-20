#!/usr/bin/env python3
"""Generate the SIB3/5/6/7 golden vectors in tests/sib_golden_test.c.

Needs asn1tools (pip install asn1tools) and tests/vectors/rrc_8_6_0.asn (3GPP TS 36.331 V8.12.0,
fetched from asn1tools' own 3gpp test corpus). Run from the repo root:

    python3 scripts/gen_sib_vectors.py

It encodes one SystemInformation PDU per SIB, prepends the 2-bit BCCH-DL-SCH wrapper (c1,
SystemInformation) exactly as the SI payload from esp_sdr_si_from_capture() carries it, and prints the
hex + the expected cellReselectionPriority for tests/sib_golden_test.c.
"""
import asn1tools

ASN = 'tests/vectors/rrc_8_6_0.asn'
SPEC = asn1tools.compile_files(ASN, 'uper')


def wrap(pdu: bytes) -> str:
    """Prepend the 2-bit BCCH-DL-SCH wrapper (c1=0, systemInformation) and pad to a byte boundary."""
    bits = '00' + ''.join(f'{b:08b}' for b in pdu)
    bits += '0' * ((8 - len(bits) % 8) % 8)
    return ''.join(f'{int(bits[i:i + 8], 2):02x}' for i in range(0, len(bits), 8))


def encode(kind: str, value: dict) -> str:
    msg = {'criticalExtensions': ('systemInformation-r8', {'sib-TypeAndInfo': [(kind, value)]})}
    return wrap(SPEC.encode('SystemInformation', msg))


CASES = [
    ('sib3', {
        'cellReselectionInfoCommon': {'q-Hyst': 'dB0'},
        'cellReselectionServingFreqInfo': {'threshServingLow': 3, 'cellReselectionPriority': 7},
        'intraFreqCellReselectionInfo': {'q-RxLevMin': -60, 'presenceAntennaPort1': True,
                                          'neighCellConfig': (b'\xc0', 2), 't-ReselectionEUTRA': 1},
    }, 7),
    ('sib5', {'interFreqCarrierFreqList': [
        {'dl-CarrierFreq': 2000, 'q-RxLevMin': -60, 't-ReselectionEUTRA': 1, 'threshX-High': 4,
         'threshX-Low': 2, 'allowedMeasBandwidth': 'mbw6', 'presenceAntennaPort1': True,
         'cellReselectionPriority': 5, 'neighCellConfig': (b'\xc0', 2)}]}, 5),
    ('sib6', {'carrierFreqListUTRA-FDD': [
        {'carrierFreq': 1000, 'cellReselectionPriority': 4, 'threshX-High': 4, 'threshX-Low': 2,
         'q-RxLevMin': -50, 'p-MaxUTRA': -10, 'q-QualMin': -10}],
        't-ReselectionUTRA': 1}, 4),
    ('sib7', {'t-ReselectionGERAN': 1, 'carrierFreqsInfoList': [
        {'carrierFreqs': {'startingARFCN': 1, 'bandIndicator': 'dcs1800',
                          'followingARFCNs': ('equallySpacedARFCNs',
                                              {'arfcn-Spacing': 1, 'numberOfFollowingARFCNs': 1})},
         'commonInfo': {'cellReselectionPriority': 6, 'ncc-Permitted': (b'\xff', 8),
                        'q-RxLevMin': 10, 'threshX-High': 4, 'threshX-Low': 2}}]}, 6),
]

# Priority-0 variants for tests/priority_hint_test.c: the same SIBs with cellReselectionPriority 0
# (a legal value: 0 = lowest priority; the "priority garbage" hint fires on the legacy ones).
ZERO_CASES = [
    ('sib5', {'interFreqCarrierFreqList': [
        {'dl-CarrierFreq': 2000, 'q-RxLevMin': -60, 't-ReselectionEUTRA': 1, 'threshX-High': 4,
         'threshX-Low': 2, 'allowedMeasBandwidth': 'mbw6', 'presenceAntennaPort1': True,
         'cellReselectionPriority': 0, 'neighCellConfig': (b'\xc0', 2)}]}, 0),
    ('sib6', {'carrierFreqListUTRA-FDD': [
        {'carrierFreq': 1000, 'cellReselectionPriority': 0, 'threshX-High': 4, 'threshX-Low': 2,
         'q-RxLevMin': -50, 'p-MaxUTRA': -10, 'q-QualMin': -10}],
        't-ReselectionUTRA': 1}, 0),
    ('sib7', {'t-ReselectionGERAN': 1, 'carrierFreqsInfoList': [
        {'carrierFreqs': {'startingARFCN': 1, 'bandIndicator': 'dcs1800',
                          'followingARFCNs': ('equallySpacedARFCNs',
                                              {'arfcn-Spacing': 1, 'numberOfFollowingARFCNs': 1})},
         'commonInfo': {'cellReselectionPriority': 0, 'ncc-Permitted': (b'\xff', 8),
                        'q-RxLevMin': 10, 'threshX-High': 4, 'threshX-Low': 2}}]}, 0),
]

SIB1 = {'cellAccessRelatedInfo': {'plmn-IdentityList': [{'plmn-Identity': {'mcc': [2, 2, 2], 'mnc': [0, 1]},
                                                    'cellReservedForOperatorUse': 'notReserved'}],
                                 'trackingAreaCode': (b'\x10\xe1', 16), 'cellIdentity': (b'\x00\x00\x00\x01', 28),
                                 'cellBarred': 'notBarred', 'intraFreqReselection': 'allowed',
                                 'csg-Indication': False},
        'cellSelectionInfo': {'q-RxLevMin': -60}, 'freqBandIndicator': 1,
        'schedulingInfoList': [{'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType3']}],
        'si-WindowLength': 'ms1', 'systemInfoValueTag': 0}


def sib1_wrapped(value=None) -> str:
    """SIB1 carries the 2-bit BCCH-DL-SCH wrapper with c1 = systemInformationBlockType1 (01)."""
    pdu = SPEC.encode('SystemInformationBlockType1', SIB1 if value is None else value)
    bits = '01' + ''.join(f'{b:08b}' for b in pdu)
    bits += '0' * ((8 - len(bits) % 8) % 8)
    return ''.join(f'{int(bits[i:i + 8], 2):02x}' for i in range(0, len(bits), 8))


# SIB1 with two scheduling entries: the "not incomplete" side of tests/sib1_incomplete_test.c.
SIB1_TWO_SI = dict(SIB1, schedulingInfoList=[
    {'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType3']},
    {'si-Periodicity': 'rf16', 'sib-MappingInfo': ['sibType5']}])


# SIB1 with two PLMNs / a barred cell: the anomaly vectors of tests/sib1_anomaly_test.c.
SIB1_TWO_PLMN = dict(SIB1, cellAccessRelatedInfo=dict(
    SIB1['cellAccessRelatedInfo'], **{'plmn-IdentityList': [
        {'plmn-Identity': {'mcc': [2, 2, 2], 'mnc': [0, 1]}, 'cellReservedForOperatorUse': 'notReserved'},
        {'plmn-Identity': {'mcc': [2, 2, 2], 'mnc': [0, 2]}, 'cellReservedForOperatorUse': 'notReserved'}]}))
SIB1_BARRED = dict(SIB1, cellAccessRelatedInfo=dict(
    SIB1['cellAccessRelatedInfo'], **{'cellBarred': 'barred'}))

# SI schedule vectors of tests/si_schedule_test.c: five SI messages with a 20 ms window spill past
# their 80 ms period; four fit exactly; two with a 10 ms window are well inside.
def _with_window(win: str, entries: int) -> dict:
    return dict(SIB1, **{'si-WindowLength': win},
                schedulingInfoList=[{'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType3']}
                                    for _ in range(entries)])


SIB1_SI_FIVE = _with_window('ms20', 5)
SIB1_SI_FOUR = _with_window('ms20', 4)
SIB1_SI_TWO = dict(SIB1, **{'si-WindowLength': 'ms10'}, schedulingInfoList=[
    {'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType3']},
    {'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType5']}])


# Wide SIB1 (the width comes from the MIB; the payload grows with schedulingInfoList): a 20 MHz SIB1
# can carry up to 32 SI messages with up to 32 SIB types each. Vectors for tests/sib1_wide_test.c:
#   8 entries x 7 SIBs (57 bytes) and the biggest shape, 32 entries x 9 SIBs (226 bytes) — both
#   larger than the 128-byte buffer that only fit a 10 MHz SIB1.
SIB1_WIDE_SIBS = ['sibType3', 'sibType4', 'sibType5', 'sibType6', 'sibType7', 'sibType8', 'sibType9']


def _sib1_many(entries: int, sibs, period: str, window: str) -> dict:
    return dict(SIB1, **{'si-WindowLength': window},
                schedulingInfoList=[{'si-Periodicity': period, 'sib-MappingInfo': list(sibs)}
                                    for _ in range(entries)])


SIB1_WIDE8 = _sib1_many(8, SIB1_WIDE_SIBS, 'rf64', 'ms1')
SIB1_WIDE32 = _sib1_many(32, SIB1_WIDE_SIBS + ['sibType10', 'sibType11'], 'rf64', 'ms1')

# TDD SIB1 (band 38): tdd-Config subframeAssignment sa1, specialSubframePatterns ssp7 — the 7 bits that
# sib1.c used to skip (tests/sib1_tdd_test.c).
SIB1_TDD = dict(SIB1, freqBandIndicator=38,
                **{'tdd-Config': {'subframeAssignment': 'sa1', 'specialSubframePatterns': 'ssp7'}})


if __name__ == '__main__':
    for kind, value, prio in CASES:
        print(f'("{kind}", "{encode(kind, value)}", {prio}),')
    print('sib1', sib1_wrapped())
    print('sib1_two_si', sib1_wrapped(SIB1_TWO_SI))
    print('sib1_two_plmn', sib1_wrapped(SIB1_TWO_PLMN))
    print('sib1_barred', sib1_wrapped(SIB1_BARRED))
    print('sib1_si_five', sib1_wrapped(SIB1_SI_FIVE))
    print('sib1_si_four', sib1_wrapped(SIB1_SI_FOUR))
    print('sib1_si_two', sib1_wrapped(SIB1_SI_TWO))
    print('sib1_wide8', sib1_wrapped(SIB1_WIDE8))
    print('sib1_wide32', sib1_wrapped(SIB1_WIDE32))
    print('sib1_tdd', sib1_wrapped(SIB1_TDD))
    for kind, value, prio in ZERO_CASES:
        print(f'("{kind}_zero", "{encode(kind, value)}", {prio}),')
