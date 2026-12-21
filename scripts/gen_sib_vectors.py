#!/usr/bin/env python3
"""Generate the SIB3/5/6/7 golden vectors in tests/sib_golden_test.c.

Needs asn1tools (pip install asn1tools) and the 3GPP TS 36.331 V8.12.0 ASN.1 (RRC ASN.1, not vendored
here: pass its path in the RRC_ASN environment variable, default tests/vectors/rrc_8_6_0.asn; a copy of
it ships with asn1tools under its 3gpp test corpus). Run from the repo root:

    python3 scripts/gen_sib_vectors.py

It encodes one SystemInformation PDU per SIB, prepends the 2-bit BCCH-DL-SCH wrapper (c1,
SystemInformation) exactly as the SI payload from esp_sdr_si_from_capture() carries it, and prints the
hex + the expected cellReselectionPriority for tests/sib_golden_test.c.
"""
import os

import asn1tools

ASN = os.environ.get('RRC_ASN', 'tests/vectors/rrc_8_6_0.asn')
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
    # SIB3 with the optional fields present (speedStateReselectionPars before q-Hyst, s-NonIntraSearch):
    # the presence bit of cellReselectionInfoCommon precedes q-Hyst in UPER. Regression for the layout.
    (('sib3', 'sib3_opt'), {
        'cellReselectionInfoCommon': {'q-Hyst': 'dB4', 'speedStateReselectionPars': {
            'mobilityStateParameters': {'t-Evaluation': 's30', 't-HystNormal': 's30',
                                        'n-CellChangeMedium': 5, 'n-CellChangeHigh': 5},
            'q-HystSF': {'sf-Medium': 'dB-2', 'sf-High': 'dB0'}}},
        'cellReselectionServingFreqInfo': {'s-NonIntraSearch': 20, 'threshServingLow': 5,
                                           'cellReselectionPriority': 4},
        'intraFreqCellReselectionInfo': {'q-RxLevMin': -60, 'presenceAntennaPort1': True,
                                         'neighCellConfig': (b'\xc0', 2), 't-ReselectionEUTRA': 1},
    }, 4),
    ('sib3', {
        'cellReselectionInfoCommon': {'q-Hyst': 'dB0'},
        'cellReselectionServingFreqInfo': {'threshServingLow': 3, 'cellReselectionPriority': 7},
        'intraFreqCellReselectionInfo': {'q-RxLevMin': -60, 'presenceAntennaPort1': True,
                                          'neighCellConfig': (b'\xc0', 2), 't-ReselectionEUTRA': 1},
    }, 7),
    # Two carriers, the first with an interFreqNeighCellList member (q-OffsetCell is 5 bits: Q-OffsetRange
    # has 31 values), so a 4-bit read desyncs the second carrier and loses its priority 6.
    (('sib5', 'sib5_2carriers'), {'interFreqCarrierFreqList': [
        {'dl-CarrierFreq': 2000, 'q-RxLevMin': -60, 't-ReselectionEUTRA': 1, 'threshX-High': 4,
         'threshX-Low': 2, 'allowedMeasBandwidth': 'mbw6', 'presenceAntennaPort1': True,
         'cellReselectionPriority': 1, 'neighCellConfig': (b'\xc0', 2),
         'interFreqNeighCellList': [{'physCellId': 1, 'q-OffsetCell': 'dB24'}]},
        {'dl-CarrierFreq': 3000, 'q-RxLevMin': -60, 't-ReselectionEUTRA': 1, 'threshX-High': 4,
         'threshX-Low': 2, 'allowedMeasBandwidth': 'mbw6', 'presenceAntennaPort1': True,
         'cellReselectionPriority': 6, 'neighCellConfig': (b'\xc0', 2)}]}, 6),
    # One carrier with an interFreqBlackCellList member: PhysCellIdRange = ext bit, start (9), range
    # OPTIONAL ENUM(16) (presence bit, then 4 bits). The old reader skipped 9 + 3 with no flags.
    (('sib5', 'sib5_black'), {'interFreqCarrierFreqList': [
        {'dl-CarrierFreq': 2000, 'q-RxLevMin': -60, 't-ReselectionEUTRA': 1, 'threshX-High': 4,
         'threshX-Low': 2, 'allowedMeasBandwidth': 'mbw6', 'presenceAntennaPort1': True,
         'cellReselectionPriority': 5, 'neighCellConfig': (b'\xc0', 2),
         'interFreqBlackCellList': [{'start': 10, 'range': 'n8'}]}]}, 5),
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

SIB1 = {'cellAccessRelatedInfo': {'plmn-IdentityList': [{'plmn-Identity': {'mcc': [2, 2, 2], 'mnc': [0, 1]},
                                                    'cellReservedForOperatorUse': 'notReserved'}],
                                 'trackingAreaCode': (b'\x10\xe1', 16), 'cellIdentity': (b'\x00\x00\x00\x01', 28),
                                 'cellBarred': 'notBarred', 'intraFreqReselection': 'allowed',
                                 'csg-Indication': False},
        'cellSelectionInfo': {'q-RxLevMin': -60}, 'freqBandIndicator': 1,
        'schedulingInfoList': [{'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType3']}],
        'si-WindowLength': 'ms1', 'systemInfoValueTag': 0}


def sib1_wrapped() -> str:
    """SIB1 carries the 2-bit BCCH-DL-SCH wrapper with c1 = systemInformationBlockType1 (01)."""
    pdu = SPEC.encode('SystemInformationBlockType1', SIB1)
    bits = '01' + ''.join(f'{b:08b}' for b in pdu)
    bits += '0' * ((8 - len(bits) % 8) % 8)
    return ''.join(f'{int(bits[i:i + 8], 2):02x}' for i in range(0, len(bits), 8))


if __name__ == '__main__':
    for case in CASES:
        if isinstance(case[0], tuple):
            (kind, name), value, prio = case
        else:
            kind, value, prio = case
            name = kind
        print(f'("{name}", "{encode(kind, value)}", {prio}),')
    print('sib1', sib1_wrapped())
