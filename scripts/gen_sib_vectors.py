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

def _fill(node):
    """Smallest valid value for an asn1tools compiled type (all OPTIONAL fields absent)."""
    cn = type(node).__name__
    if cn == 'Sequence':
        return {m.name: _fill(m) for m in node.root_members if not m.optional}
    if cn == 'Choice':
        names = list(node.root_name_to_index.keys())
        return (names[0], _fill(node.root_index_to_member[0]))
    if cn == 'Enumerated':
        return node.root_index_to_data[0]
    if cn == 'Integer':
        return 0 if node.minimum is None else max(node.minimum, 0)
    if cn == 'Boolean':
        return False
    if cn == 'BitString':
        return (b'\x00', node.size if getattr(node, 'size', None) else 8)
    if cn == 'OctetString':
        return b'\x00' * (node.size if getattr(node, 'size', None) else 8)
    if cn == 'SequenceOf':
        return [_fill(node.element_type)]
    if cn == 'Null':
        return None
    raise NotImplementedError((cn, getattr(node, 'name', None)))


def _bundle(entries):
    msg = {'criticalExtensions': ('systemInformation-r8', {'sib-TypeAndInfo': entries})}
    return wrap(SPEC.encode('SystemInformation', msg))


def sib2_sib3_bundle() -> str:
    """A real cell's entry-0 SI message: SIB2 followed by SIB3 (priority 4) in the same sib-TypeAndInfo
    (field capture, KuriGohan). The SIB2 carries ac-BarringInfo and preamblesGroupAConfig like a live cell."""
    sib2 = _fill(SPEC.types['SystemInformationBlockType2']._type)
    sib2['ac-BarringInfo'] = {'ac-BarringForEmergency': False}
    sib2['radioResourceConfigCommon']['rach-ConfigCommon']['preambleInfo']['preamblesGroupAConfig'] = {
        'sizeOfRA-PreamblesGroupA': 'n4', 'messageSizeGroupA': 'b56',
        'messagePowerOffsetGroupB': 'minusinfinity'}
    sib3 = _fill(SPEC.types['SystemInformationBlockType3']._type)
    sib3['cellReselectionServingFreqInfo']['cellReselectionPriority'] = 4
    sib3['intraFreqCellReselectionInfo']['neighCellConfig'] = (b'\x00', 2)
    return _bundle([('sib2', sib2), ('sib3', sib3)])


def sib3_sib5_bundle() -> str:
    """SIB3 (all optional fields of intraFreqCellReselectionInfo present, so the optional bitmap order is
    exercised) followed by SIB5 in the same sib-TypeAndInfo list: the walk must land on SIB5 after SIB3 and
    report the max LTE priority (SIB5's 6)."""
    sib3 = _fill(SPEC.types['SystemInformationBlockType3']._type)
    sib3['cellReselectionServingFreqInfo']['cellReselectionPriority'] = 4
    sib3['intraFreqCellReselectionInfo'].update({
        'p-Max': -10, 's-IntraSearch': 12, 'allowedMeasBandwidth': 'mbw25',
        'neighCellConfig': (b'\x00', 2),
        't-ReselectionEUTRA-SF': {'sf-Medium': 'oDot5', 'sf-High': 'lDot0'}})
    sib5 = _fill(SPEC.types['SystemInformationBlockType5']._type)
    sib5['interFreqCarrierFreqList'][0].update({
        'dl-CarrierFreq': 3000, 'cellReselectionPriority': 6, 'neighCellConfig': (b'\xc0', 2)})
    return _bundle([('sib3', sib3), ('sib5', sib5)])


def sib2_mbsfn_sib3_bundle() -> str:
    """SIB2 with an mbsfn-SubframeConfigList (a real cell can send it) followed by SIB3: the SIB2 walk must
    consume the MBSFN list and still reach SIB3 (was returning -ENOTSUP and losing the rest of the list)."""
    sib2 = _fill(SPEC.types['SystemInformationBlockType2']._type)
    sib2['mbsfn-SubframeConfigList'] = [{'radioframeAllocationPeriod': 'n4',
                                         'radioframeAllocationOffset': 1,
                                         'subframeAllocation': ('oneFrame', (b'\x04', 6))}]
    sib3 = _fill(SPEC.types['SystemInformationBlockType3']._type)
    sib3['cellReselectionServingFreqInfo']['cellReselectionPriority'] = 4
    return _bundle([('sib2', sib2), ('sib3', sib3)])


SIB1 = {'cellAccessRelatedInfo': {'plmn-IdentityList': [{'plmn-Identity': {'mcc': [2, 2, 2], 'mnc': [0, 1]},
                                                    'cellReservedForOperatorUse': 'notReserved'}],
                                 'trackingAreaCode': (b'\x10\xe1', 16), 'cellIdentity': (b'\x00\x00\x00\x01', 28),
                                 'cellBarred': 'notBarred', 'intraFreqReselection': 'allowed',
                                 'csg-Indication': False},
        'cellSelectionInfo': {'q-RxLevMin': -60}, 'freqBandIndicator': 1,
        'schedulingInfoList': [{'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType3']}],
        'si-WindowLength': 'ms1', 'systemInfoValueTag': 0}


# SIB1 with two schedulingInfoList entries: entry 0 rf8 + SIB3, entry 1 rf64 + SIB5. Real cells put
# SIB5 in a later entry with its own (longer) period: tests/sib1_app_golden_test.c checks the per-entry
# period and mask (sched_period_frames[1] == 64, sched_mask[1] == 1 << 5).
SIB1_TWO_ENTRIES = dict(SIB1, schedulingInfoList=[
    {'si-Periodicity': 'rf8', 'sib-MappingInfo': ['sibType3']},
    {'si-Periodicity': 'rf64', 'sib-MappingInfo': ['sibType5']}],
    **{'si-WindowLength': 'ms10'})


def sib1_wrapped(value=None) -> str:
    """SIB1 carries the 2-bit BCCH-DL-SCH wrapper with c1 = systemInformationBlockType1 (01)."""
    pdu = SPEC.encode('SystemInformationBlockType1', SIB1 if value is None else value)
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
    print('sib2_sib3_bundle', sib2_sib3_bundle())
    print('sib3_sib5_bundle', sib3_sib5_bundle())
    print('sib2_mbsfn_sib3_bundle', sib2_mbsfn_sib3_bundle())
    print('sib1', sib1_wrapped())
    print('sib1_two_entries', sib1_wrapped(SIB1_TWO_ENTRIES))
