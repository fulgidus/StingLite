#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""asn_table.py <38.331 as text (pdftotext -layout)> > nr_asn.h: the ASN.1 of 38.331 as the word table nr_asn.c walks (unaligned PER,
X.691), only the types reachable from ROOTS. TAGS: the fields nr_rrc.c wants to see. Everything else is only stepped over; after STOP's field
nothing is wanted any more (--all: to the end, for the comparison with srsRAN)."""
import re, sys

ROOTS = {'SETUP': 'RRCSetup-IEs', 'SETUP_COMPLETE': 'RRCSetupComplete-IEs', 'SMC': 'SecurityModeCommand-IEs', 'RECONF': 'RRCReconfiguration-IEs',
         'CAPABILITY_ENQUIRY': 'UECapabilityEnquiry-IEs', 'DL_INFO': 'DLInformationTransfer-IEs', 'UL_INFO': 'ULInformationTransfer-IEs',
         'CELL_GROUP': 'CellGroupConfig', 'SETUP_REQUEST': 'RRCSetupRequest-IEs', 'RELEASE': 'RRCRelease-IEs', 'PAGING': 'Paging', 'SIB1': 'SIB1'}
STOP = {'RRCSetup-IEs': 'masterCellGroup', 'RRCSetupComplete-IEs': 'ng-5G-S-TMSI-Value', 'SecurityModeCommand-IEs': 'securityConfigSMC',  # the last field read
        'RRCReconfiguration-v1530-IEs': 'dedicatedNAS-MessageList', 'UECapabilityEnquiry-IEs': 'ue-CapabilityRAT-RequestList',
        'DLInformationTransfer-IEs': 'dedicatedNAS-Message', 'ULInformationTransfer-IEs': 'dedicatedNAS-Message', 'RRCRelease-IEs': 'suspendConfig',
        'CellGroupConfig': 'spCellConfig', 'SpCellConfig': 'spCellConfigDedicated', 'ServingCellConfig': 'csi-MeasConfig', 'CSI-MeasConfig': 'reportTriggerSize', 'Paging': 'pagingRecordList', 'SIB1': 'servingCellConfigCommon', 'ServingCellConfigCommonSIB': 'tdd-UL-DL-ConfigurationCommon'}
if '--all' in sys.argv:  # as far as srsRAN's Release 15 goes
    STOP = {'RRCSetup-IEs': 'lateNonCriticalExtension', 'RRCSetupComplete-IEs': 'lateNonCriticalExtension', 'DLInformationTransfer-IEs': 'lateNonCriticalExtension',
            'ULInformationTransfer-IEs': 'lateNonCriticalExtension', 'RRCReconfiguration-v1560-IEs': 'sk-Counter', 'RRCRelease-v1540-IEs': 'waitTime'}
TAGS = '''CellGroupConfig.rlc-BearerToAddModList[]=BEARER RLC-BearerConfig.logicalChannelIdentity=LCID
RLC-BearerConfig.servedRadioBearer.srb-Identity=BEARER_SRB RLC-BearerConfig.servedRadioBearer.drb-Identity=BEARER_DRB
RLC-BearerConfig.rlc-Config=RLC_MODE UL-AM-RLC.sn-FieldLength=UL_SN_AM DL-AM-RLC.sn-FieldLength=DL_SN_AM UL-AM-RLC.t-PollRetransmit=T_POLL
DL-AM-RLC.t-Reassembly=T_REASSEMBLY DL-UM-RLC.t-Reassembly=T_REASSEMBLY DL-AM-RLC.t-StatusProhibit=T_PROHIBIT UL-UM-RLC.sn-FieldLength=UL_SN_UM
DL-UM-RLC.sn-FieldLength=DL_SN_UM LogicalChannelConfig.ul-SpecificParameters.logicalChannelGroup=LCG SRB-ToAddMod.srb-Identity=SRB
DRB-ToAddModList[]=DRB DRB-ToAddMod.drb-Identity=DRB_ID DRB-ToAddMod.cnAssociation.sdap-Config=SDAP SDAP-Config.pdu-Session=SESSION
SDAP-Config.sdap-HeaderDL=SDAP_DL SDAP-Config.sdap-HeaderUL=SDAP_UL SDAP-Config.mappedQoS-FlowsToAdd[]=QFI PDCP-Config.drb.pdcp-SN-SizeUL=PDCP_UL
PDCP-Config.drb.pdcp-SN-SizeDL=PDCP_DL PDCP-Config.drb.integrityProtection=UP_INTEGRITY RRCSetup-IEs.masterCellGroup=CELL_GROUP
RRCReconfiguration-v1530-IEs.masterCellGroup=CELL_GROUP RRCReconfiguration-v1530-IEs.dedicatedNAS-MessageList[]=NAS
RRCSetupComplete-IEs.dedicatedNAS-Message=NAS DLInformationTransfer-IEs.dedicatedNAS-Message=NAS ULInformationTransfer-IEs.dedicatedNAS-Message=NAS
SecurityAlgorithmConfig.cipheringAlgorithm=NEA SecurityAlgorithmConfig.integrityProtAlgorithm=NIA UE-CapabilityRAT-Request.rat-Type=RAT
RRCRelease-IEs.suspendConfig=SUSPEND RRCSetupComplete-IEs.ng-5G-S-TMSI-Value.ng-5G-S-TMSI=TMSI
RRCSetupComplete-IEs.ng-5G-S-TMSI-Value.ng-5G-S-TMSI-Part2=TMSI2 PhysicalCellGroupConfig.pdsch-HARQ-ACK-Codebook=CODEBOOK
SchedulingRequestToAddMod.sr-TransMax=SR_MAX SpCellConfig.spCellConfigDedicated=DEDICATED ServingCellConfig.downlinkBWP-ToAddModList[]=BWP_DOWN
UplinkConfig.uplinkBWP-ToAddModList[]=BWP_UP UplinkConfig.pusch-ServingCellConfig=PUSCH_CELL ServingCellConfig.pdsch-ServingCellConfig=PDSCH_CELL
BWP-DownlinkDedicated.pdcch-Config=PDCCH PDCCH-Config.controlResourceSetToReleaseList[]=CORESET_GONE
PDCCH-Config.searchSpacesToReleaseList[]=SPACE_GONE ControlResourceSet.controlResourceSetId=CORESET
ControlResourceSet.frequencyDomainResources=C_BLOCKS ControlResourceSet.duration=C_SYMBOLS
ControlResourceSet.cce-REG-MappingType.interleaved.interleaverSize=C_INTERLEAVER ControlResourceSet.tci-PresentInDCI=C_TCI
ControlResourceSet.pdcch-DMRS-ScramblingID=C_DMRS_ID SearchSpace.searchSpaceId=SPACE SearchSpace.controlResourceSetId=S_CORESET
SearchSpace.monitoringSlotPeriodicityAndOffset=S_EVERY SearchSpace.monitoringSymbolsWithinSlot=S_SYMBOLS SearchSpace.nrofCandidates=S_CANDIDATES
SearchSpace.nrofCandidates.*=S_LEVEL SearchSpace.searchSpaceType=S_TYPE SearchSpace.searchSpaceType.ue-Specific.dci-Formats=S_FORMATS
BWP-DownlinkDedicated.pdsch-Config=PDSCH PDSCH-Config.dataScramblingIdentityPDSCH=D_ID PDSCH-Config.dmrs-DownlinkForPDSCH-MappingTypeA=D_DMRS_A
PDSCH-Config.dmrs-DownlinkForPDSCH-MappingTypeB=D_DMRS_B PDSCH-Config.vrb-ToPRB-Interleaver=D_INTERLEAVER PDSCH-Config.resourceAllocation=D_ALLOCATION
PDSCH-Config.pdsch-TimeDomainAllocationList=D_TIMES PDSCH-Config.rateMatchPatternGroup1=D_RATE PDSCH-Config.rateMatchPatternGroup2=D_RATE
PDSCH-Config.maxNrofCodeWordsScheduledByDCI=D_WORDS PDSCH-Config.prb-BundlingType=D_BUNDLING
PDSCH-Config.aperiodic-ZP-CSI-RS-ResourceSetsToAddModList[]=D_ZP ZP-CSI-RS-ResourceSet.zp-CSI-RS-ResourceSetId=D_ZP_ID
RRCReconfiguration-v1530-IEs.fullConfig=FULL PDSCH-TimeDomainResourceAllocationList[]=TIME PDSCH-TimeDomainResourceAllocation.k0=T_K
PDSCH-TimeDomainResourceAllocation.mappingType=T_TYPE PDSCH-TimeDomainResourceAllocation.startSymbolAndLength=T_SLIV
PUSCH-TimeDomainResourceAllocationList[]=TIME PUSCH-TimeDomainResourceAllocation.k2=T_K PUSCH-TimeDomainResourceAllocation.mappingType=T_TYPE
PUSCH-TimeDomainResourceAllocation.startSymbolAndLength=T_SLIV DMRS-DownlinkConfig.dmrs-Type=M_TYPE DMRS-DownlinkConfig.dmrs-AdditionalPosition=M_POS
DMRS-DownlinkConfig.maxLength=M_LENGTH DMRS-DownlinkConfig.scramblingID0=M_ID0 DMRS-DownlinkConfig.scramblingID1=M_ID1
DMRS-UplinkConfig.dmrs-Type=M_TYPE DMRS-UplinkConfig.dmrs-AdditionalPosition=M_POS DMRS-UplinkConfig.maxLength=M_LENGTH
DMRS-UplinkConfig.transformPrecodingDisabled.scramblingID0=M_ID0 DMRS-UplinkConfig.transformPrecodingDisabled.scramblingID1=M_ID1
PDSCH-CodeBlockGroupTransmission.maxCodeBlockGroupsPerTransportBlock=D_CBG PDSCH-CodeBlockGroupTransmission.codeBlockGroupFlushIndicator=D_CBG_FLUSH
PUSCH-CodeBlockGroupTransmission.maxCodeBlockGroupsPerTransportBlock=U_CBG BWP-UplinkDedicated.pusch-Config=PUSCH PUSCH-Config.txConfig=U_TX
PUSCH-Config.dmrs-UplinkForPUSCH-MappingTypeA=U_DMRS_A PUSCH-Config.dmrs-UplinkForPUSCH-MappingTypeB=U_DMRS_B PUSCH-Config.frequencyHopping=U_HOPPING
PUSCH-Config.resourceAllocation=U_ALLOCATION PUSCH-Config.pusch-TimeDomainAllocationList=U_TIMES PUSCH-Config.transformPrecoder=U_DFT
PUSCH-Config.maxRank=U_RANK UCI-OnPUSCH.betaOffsets=U_BETA BWP-UplinkDedicated.pucch-Config=PUCCH PUCCH-Config.resourceToReleaseList[]=P_GONE
PUCCH-ResourceSet.pucch-ResourceSetId=P_SET PUCCH-ResourceSet.resourceList[]=P_SET_ONE PUCCH-Resource.pucch-ResourceId=P_ID
PUCCH-Resource.startingPRB=P_BLOCK PUCCH-Resource.intraSlotFrequencyHopping=P_HOP PUCCH-Resource.secondHopPRB=P_BLOCK2 PUCCH-Resource.format=P_FORMAT
PUCCH-format0.initialCyclicShift=P_SHIFT PUCCH-format0.nrofSymbols=P_SYMBOLS0 PUCCH-format0.startingSymbolIndex=P_START
PUCCH-format1.initialCyclicShift=P_SHIFT PUCCH-format1.nrofSymbols=P_SYMBOLS1 PUCCH-format1.startingSymbolIndex=P_START
PUCCH-format1.timeDomainOCC=P_OCC SchedulingRequestResourceConfig.periodicityAndOffset=SR_EVERY
SchedulingRequestResourceConfig.periodicityAndOffset.*=SR_OFFSET SchedulingRequestResourceConfig.resource=SR_RESOURCE
PUCCH-Config.schedulingRequestResourceToAddModList[]=SR PUCCH-Config.schedulingRequestResourceToReleaseList[]=SR_GONE PUCCH-Config.dl-DataToUL-ACK=K1
PUCCH-Config.dl-DataToUL-ACK[]=K1_ONE BWP-UplinkDedicated.srs-Config=SRS SRS-Config.srs-ResourceSetToAddModList[]=SRS_SET
SRS-ResourceSet.srs-ResourceIdList[]=SRS_ONE SRS-ResourceSet.usage=SRS_USAGE SRS-Resource.nrofSRS-Ports=SRS_PORTS
CSI-MeasConfig.reportTriggerSize=CSI_REQUEST
PDSCH-Config.mcs-Table=D_MCS PUSCH-Config.mcs-Table=U_MCS PUSCH-Config.dataScramblingIdentityPUSCH=U_ID PDSCH-Config.prb-BundlingType.staticBundling.bundleSize=D_BUNDLE BetaOffsets.betaOffsetACK-Index1=U_BETA0 BetaOffsets.betaOffsetACK-Index2=U_BETA1 BetaOffsets.betaOffsetACK-Index3=U_BETA2
BetaOffsets.betaOffsetCSI-Part1-Index1=U_BETA3 BetaOffsets.betaOffsetCSI-Part1-Index2=U_BETA4 BetaOffsets.betaOffsetCSI-Part2-Index1=U_BETA5 BetaOffsets.betaOffsetCSI-Part2-Index2=U_BETA6
 PagingUE-Identity.ng-5G-S-TMSI=PAGED
PLMN-IdentityInfoList[]=SIB_NET PLMN-IdentityInfo.plmn-IdentityList[]=SIB_PLMN MCC[]=SIB_MCC PLMN-Identity.mnc=SIB_MNC MNC[]=SIB_DIGIT PLMN-IdentityInfo.trackingAreaCode=SIB_TAC
PLMN-IdentityInfo.cellReservedForOperatorUse=SIB_RESERVED DownlinkConfigCommonSIB.frequencyInfoDL=SIB_DOWN UplinkConfigCommonSIB.frequencyInfoUL=SIB_UP FrequencyInfoDL-SIB.offsetToPointA=SIB_POINT_A
SCS-SpecificCarrier.offsetToCarrier=SIB_CARRIER SCS-SpecificCarrier.subcarrierSpacing=SIB_SCS SCS-SpecificCarrier.carrierBandwidth=SIB_WIDTH BWP.locationAndBandwidth=SIB_PLACE BWP.subcarrierSpacing=SIB_BWP_SCS
PDCCH-ConfigCommon.ra-SearchSpace=SIB_RA_SPACE PDSCH-ConfigCommon.pdsch-TimeDomainAllocationList=SIB_DTIMES PUSCH-ConfigCommon.pusch-TimeDomainAllocationList=SIB_UTIMES
FrequencyInfoUL-SIB.absoluteFrequencyPointA=SIB_UP_ARFCN FrequencyInfoUL-SIB.frequencyShift7p5khz=SIB_BAD ServingCellConfigCommonSIB.supplementaryUplink=SIB_BAD ServingCellConfigCommonSIB.tdd-UL-DL-ConfigurationCommon=SIB_BAD
RACH-ConfigGeneric.prach-ConfigurationIndex=SIB_PRACH RACH-ConfigGeneric.msg1-FDM=SIB_FDM RACH-ConfigGeneric.msg1-FrequencyStart=SIB_PRACH_START RACH-ConfigGeneric.zeroCorrelationZoneConfig=SIB_ZONE
RACH-ConfigGeneric.ra-ResponseWindow=SIB_WINDOW RACH-ConfigCommon.totalNumberOfRA-Preambles=SIB_PREAMBLES RACH-ConfigCommon.ssb-perRACH-OccasionAndCB-PreamblesPerSSB=SIB_SSBS
RACH-ConfigCommon.ssb-perRACH-OccasionAndCB-PreamblesPerSSB.one=SIB_CB RACH-ConfigCommon.ra-ContentionResolutionTimer=SIB_CONTENTION RACH-ConfigCommon.prach-RootSequenceIndex=SIB_SHORT
RACH-ConfigCommon.prach-RootSequenceIndex.l839=SIB_ROOT RACH-ConfigCommon.restrictedSetConfig=SIB_FDM RACH-ConfigCommon.msg3-transformPrecoder=SIB_DFT PUCCH-ConfigCommon.pucch-ResourceCommon=SIB_PUCCH
PUCCH-ConfigCommon.pucch-GroupHopping=SIB_HOPPING PUCCH-ConfigCommon.hoppingId=SIB_HOP_ID BWP-DownlinkCommon.pdcch-ConfigCommon=SIB_PDCCH PDCCH-ConfigCommon.commonControlResourceSet=SIB_BAD'''
TAGS = dict(t.split('=') for t in TAGS.split())

text = re.sub(r'^.*(ETSI$|3GPP TS 38\.331 version).*$', '', open(sys.argv[1]).read().replace('\f', '\n'), flags=re.M)
text = '\n'.join(re.findall(r'-- ASN1START(.*?)-- ASN1STOP', text, re.S))
text = re.sub(r'-- Cond *\n\s*[\w-]+\s*\n', '\n', text)
text = re.sub(r'--.*?(--|$)', ' ', text, flags=re.M)
tok = re.findall(r'::=|\.\.\.|\.\.|\[\[|\]\]|[\w-]+|[{}()\[\],:]', text)
types, consts, start = {}, {}, {}
for i, t in enumerate(tok):
    if t == '::=':
        if tok[i - 1] == 'INTEGER' and re.match(r'-?\d+$', tok[i + 1]): consts[tok[i - 2]] = int(tok[i + 1])
        elif tok[i - 1] == '}': start.setdefault(tok[i - 4], i + 1)  # SetupRelease { ElementTypeParam }
        else: start.setdefault(tok[i - 1], i + 1)
pos = 0

def eat(*want):
    global pos
    t = tok[pos]; pos += 1
    if want and t not in want: raise SystemExit('expected %s, got %s: %s' % (want, t, ' '.join(tok[pos - 12:pos + 6])))
    return t
def num(t): return int(t) if re.match(r'-?\d+$', t) else consts[t]
def bits(n): return (n - 1).bit_length()  # of n values
def size():
    """( SIZE ( a [.. b] ) ) or (a..b): (low, high)"""
    n = 0
    while tok[pos] in ('(', 'SIZE'): n += eat() == '('
    a = b = num(eat())
    if tok[pos] == '..': eat(); b = num(eat())
    for _ in range(n): eat(')')
    return a, b
def braces():
    d = 0
    while True:
        d += {'{': 1, '}': -1}.get(eat(), 0)
        if not d: return
def parse():
    """One type, as a tree."""
    t = eat()
    if t == 'NULL': return ('bits', 0)
    if t == 'BOOLEAN': return ('bits', 1)
    if t == 'INTEGER': a, b = size(); return ('bits', bits(b - a + 1))
    if t in ('BIT', 'OCTET'):
        eat('STRING'); unit = 1 if t == 'BIT' else 8
        if tok[pos] != '(' or tok[pos + 1] == 'CONTAINING':
            if tok[pos] == '(':
                while eat() != ')': pass
            return ('open',)
        a, b = size()
        return ('bits', a * unit) if a == b else ('string', a, bits(b - a + 1), unit)
    if t == 'ENUMERATED':
        eat('{'); n, ext = 0, False
        while True:
            x = eat()
            if x == '...': ext = True
            elif x == '}': break
            elif x != ',' and not ext: n += 1
        return ('enum', bits(n)) if ext else ('bits', bits(n))
    if t in ('SEQUENCE', 'CHOICE') and tok[pos] == '{':
        eat(); fields, ext = [], False
        while tok[pos] != '}':
            if tok[pos] == '...':
                ext = True; d = 0
                while d or tok[pos] != '}': d += {'{': 1, '}': -1}.get(eat(), 0)  # additions carry their length: not needed
                break
            if tok[pos] == ',': eat(); continue
            name = eat(); body = parse(); opt = False
            if tok[pos] == 'OPTIONAL': eat(); opt = True
            elif tok[pos] == 'DEFAULT': eat(); braces() if tok[pos] == '{' else eat(); opt = True
            fields.append((name, body, opt))
        eat('}'); return (t.lower(), ext, fields)
    if t == 'SEQUENCE':
        a, b = size() if tok[pos] in ('(', 'SIZE') else (0, 0)
        eat('OF'); return ('list', a, bits(b - a + 1), parse())
    if tok[pos] == '{' and t == 'SetupRelease':
        eat(); x = parse(); eat('}'); return ('choice', False, [('release', ('bits', 0), False), ('setup', x, False)])
    while tok[pos] == '(': size()
    return ('ref', t)
def named(t):
    global pos
    if t not in types: pos = start[t]; types[t] = parse()
    return types[t]

table, where, tagged = [0], {}, {}
OPT, TAG, REF, END = 0x8000, 0x4000, 0x100, 0x3fff
def word(node, path):
    """The type's word: a number of bits, or where its description starts."""
    while node[0] == 'ref': path = node[1]; node = named(path)
    if node[0] == 'bits' and node[1] < REF: return node[1]
    if path not in where: where[path] = None; where[path] = emit(node, path)
    if where[path] is None: raise SystemExit('a type inside itself: ' + path)
    return where[path] + REF
def field(node, path, opt=False):
    key = path if path in TAGS else path.rsplit('.', 1)[0] + '.*'  # .*: any of a choice or a sequence
    tag = TAGS.get(key)
    if tag: tagged[key] = tag
    w = word(node, path)
    return [w | (OPT if opt else 0) | (TAG if tag else 0)] + ([tag] if tag else [])
def emit(node, path):
    kind = node[0]
    if kind == 'bits': out = [0x4000, node[1], 0x0001]  # a long string of a fixed size
    elif kind == 'open': out = [0x5000]
    elif kind == 'string': out = [0x4000, node[1], node[2] << 8 | node[3]]
    elif kind == 'enum': out = [0x3000 | node[1]]
    elif kind == 'list': out = [0x2000, node[2] << 8 | node[1]] + field(node[3], path + '[]')
    else:
        out = [(0 if kind == 'sequence' else 0x1000) | node[1] << 11 | len(node[2])]
        last, dead = STOP.get(path), False
        for name, body, opt in node[2]:
            out += [END | (OPT if opt else 0)] if dead else field(body, path + '.' + name, opt)
            dead = dead or name == last
        if last and not dead: raise SystemExit('no %s in %s' % (last, path))
    for i in range(1, len(table) - len(out) + 1):
        if table[i:i + len(out)] == out: return i
    table.extend(out); return len(table) - len(out)

roots = {k: word(('ref', v), v) for k, v in ROOTS.items()}
if set(TAGS) - set(tagged): raise SystemExit('never met: %s' % sorted(set(TAGS) - set(tagged)))
names = list(dict.fromkeys(TAGS.values()))
print('/* SPDX-License-Identifier: AGPL-3.0-or-later */\n/* Generated by host/asn_table.py from the ASN.1 of TS 38.331; words: nr_asn.c. */')
print('enum {\n\t' + ',\n\t'.join(', '.join('NR_T_' + n for n in names[i:i + 8]) for i in range(0, len(names), 8)).replace('NR_T_BEARER,', 'NR_T_BEARER = 1,', 1) + ',\n};')
print('enum {\n\t' + ',\n\t'.join('NR_ASN_%s = %d' % (k, v) for k, v in roots.items()) + ',\n};')
print('#ifdef NR_ASN_TABLE\nstatic const uint16_t nr_asn[%d] = {' % len(table))
out = [str(names.index(w) + 1) if isinstance(w, str) else str(w) for w in table]
line = ''
for w in out:
    if len(line) + len(w) > 138: print('\t' + line.rstrip()); line = ''
    line += w + ', '
print('\t' + line.rstrip() + '\n};\n#endif')
print('%d types, %d words' % (len(where), len(table)), file=sys.stderr)
