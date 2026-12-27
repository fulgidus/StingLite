/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 5G's RRC messages of a sign-in (TS 38.331), written and read; one codec for the phone and the cell. */
#ifndef NR_RRC_H_
#define NR_RRC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nr_sib1.h"		/* struct nr_time */

/* Downlink messages by their number on DL-DCCH, uplink ones on UL-DCCH + 16; the common channel's from 32. */
enum nr_rrc_kind {
	NR_RRC_RECONFIGURATION = 0, NR_RRC_RELEASE = 2, NR_RRC_SECURITY_COMMAND = 4, NR_RRC_DL_INFORMATION, NR_RRC_CAPABILITY_ENQUIRY,
	NR_RRC_RECONFIGURATION_COMPLETE = 16 + 1, NR_RRC_SETUP_COMPLETE, NR_RRC_SECURITY_COMPLETE = 16 + 5, NR_RRC_SECURITY_FAILURE,
	NR_RRC_UL_INFORMATION, NR_RRC_CAPABILITY = 16 + 9,
	NR_RRC_REJECT = 32, NR_RRC_SETUP, NR_RRC_SETUP_REQUEST = 48,
};
enum { NR_DL_DCCH = 0, NR_UL_DCCH = 16, NR_DL_CCCH = 32, NR_UL_CCCH = 48 };

/* A bearer as the network sets it up. Sequence numbers in bits. */
struct nr_bearer_cfg {
	uint8_t id;		/* SRB 1 or 2; the DRB's identity */
	uint8_t lcid;		/* 0: none */
	uint8_t um;		/* 1: RLC UM; else AM */
	uint8_t rlc_tx, rlc_rx, pdcp_tx, pdcp_rx;	/* as the phone sees them: tx up, rx down */
	uint8_t session, qfi, lcg;
	bool sdap_tx, sdap_rx, integrity;
	uint16_t poll_ms, reassembly_ms, prohibit_ms;
};
struct nr_rrc {
	uint8_t kind, transaction;
	uint8_t nea, nia;		/* SecurityModeCommand; 0xff: one we do not know */
	uint8_t rats;			/* enquiry: bit k: RAT k (0: nr) */
	uint8_t srbs, drbs;		/* bit k: SRB k added; how many DRBs added */
	uint8_t release;		/* 0x40, and what else the release holds: 0x20 a redirection (0x80 more: to LTE), 0x10 priorities of cells, 8 "inactive", 4 this one
					 * least, 3 later additions */
	bool suspend, by_tmsi;		/* release to "inactive"; request with a TMSI */
	bool full;			/* fullConfig: all earlier settings are void */
	uint64_t identity;		/* request: 39 bits; SetupComplete: the TMSI (48) or its second part (9) */
	struct nr_bearer_cfg srb[2], drb, drb2;	/* the first DRB only */
	uint8_t nas_count;
	struct { uint16_t bit, size; } nas[4];
	uint16_t group_bit, group_size;	/* CellGroupConfig */
};
/* channel: NR_DL_DCCH ... 0, -ENOTSUP (kind is set, nothing else) or -EBADMSG. Fields nobody here needs are stepped over. */
int nr_rrc_read(unsigned channel, const uint8_t *msg, size_t size, struct nr_rrc *r);
/* The i-th NAS message, moved in place to a byte border of msg (what lies before it is overwritten: take them in order). */
uint8_t *nr_rrc_nas(uint8_t *msg, const struct nr_rrc *r, unsigned i);

/* The phone's own radio settings, from RRCSetup and every later RRCReconfiguration (which only says what changes): what somebody here uses. Of
 * what the network leaves out: the standard's default; -1: "as the cell" (its number, or SIB1's value). */
enum { NR_CORESETS = 3, NR_SPACES = 6, NR_PUCCHS = 10, NR_TIMES = 16 };
struct nr_dmrs {
	uint8_t pos;			/* additional positions: 0 to 3 */
	bool type2, two;		/* DMRS type 2; two symbols possible (maxLength) */
	int32_t id[2];			/* scramblingID0, 1; -1: the cell's number */
};
struct nr_coreset {
	uint8_t id, symbols, interleaver;	/* interleaver 0: none */
	bool tci;			/* DCI 1_1 has the TCI field */
	int32_t dmrs_id;		/* -1: the cell's number */
	uint64_t groups;		/* bit k: blocks 6k to 6k + 5 of the bandwidth part */
};
struct nr_space {
	uint8_t id, coreset;
	bool own;			/* the phone's own; else common */
	bool formats11;			/* DCI 0_1 and 1_1; else 0_0 and 1_0 */
	uint16_t every;			/* slots */
	uint16_t symbols;		/* bit 13: symbol 0, bit 12: symbol 1 ... as in the message */
	uint8_t candidates[5];		/* for 1, 2, 4, 8, 16 CCEs */
};
struct nr_pucch {
	uint8_t id, format;		/* 0 to 4; the rest only for 0 and 1 */
	bool hop;
	uint16_t prb, prb2;		/* prb2: after the hop */
	uint8_t shift, symbols, start, occ;
};
struct nr_ded {
	bool there;			/* a spCellConfigDedicated came */
	bool codebook_dynamic;		/* HARQ-ACK codebook; else semi-static */
	uint8_t csi_request;		/* bits of DCI 0_1's CSI request */
	uint8_t bwps_down, bwps_up;	/* other bandwidth parts named; theirs is mixed into the rest then */
	uint8_t coresets, spaces, pucchs;
	struct nr_coreset coreset[NR_CORESETS];
	struct nr_space space[NR_SPACES];
	struct {
		struct nr_dmrs a, b;	/* by mapping type */
		int16_t id;		/* data scrambling; -1: the cell's number */
		uint8_t times;		/* 0: SIB1's list */
		struct nr_time time[NR_TIMES];
		uint8_t allocation;	/* 0, 1; 2: the DCI says */
		uint8_t mcs_table;	/* 0: 64QAM, 1: 256QAM, 2: 64QAM low */
		uint8_t bundle;		/* blocks with one precoder: 2, 4, 0: all */
		uint8_t words;		/* code words a DCI */
		uint8_t interleaver;	/* VRB to PRB: 0 none, 2, 4 */
		bool bundle_dynamic;	/* DCI 1_1 has the bundling bit */
		uint8_t rate_groups;	/* rate matching groups */
		uint16_t zp_sets;	/* bit k: aperiodic ZP CSI-RS set k */
		uint8_t cbg;		/* code block groups, 0: none */
		bool cbg_flush;
	} pdsch;
	struct {
		struct nr_dmrs a, b;
		int16_t id;		/* as above */
		uint8_t times;		/* 0: SIB1's list */
		struct nr_time time[NR_TIMES];
		int8_t tx;		/* -1: one antenna, 0: codebook, 1: non-codebook */
		int8_t dft;		/* transform precoder: 0, 1; -1: as SIB1 (msg3-transformPrecoder) */
		uint8_t rank, allocation, mcs_table;
		bool hopping, beta_dynamic;	/* DCI 0_1 has the beta offset field */
		uint8_t beta[7];	/* index: ACK up to 2, up to 11, more bits; CSI part 1 up to 11, more; part 2 the same (dynamic: the last set) */
		uint8_t cbg;
		uint8_t srs, srs_ports;	/* SRS resources in the set for (non-)codebook use; ports of the largest */
	} pusch;
	struct nr_pucch pucch[NR_PUCCHS];
	uint8_t set0, set[8];		/* resource set 0: how many (0: SIB1's common set), their identities */
	uint8_t k1s, k1[8];		/* slots from data to ACK for DCI 1_1; for 1_0 always 1 to 8 */
	struct {
		uint16_t every, offset;	/* slots; every 0: no scheduling request, use random access. Every 1 also stands for less than a slot */
		uint8_t resource;	/* a pucch[] identity */
		uint8_t tries;
	} sr;
};
void nr_ded_init(struct nr_ded *d);
/* What msg's cell group changes in *d. r: nr_rrc_read()'s of the same message (before nr_rrc_nas()). 0 or -EBADMSG (*d is then half new). */
int nr_rrc_ded(const uint8_t *msg, const struct nr_rrc *r, struct nr_ded *d);

/* Writers: the bytes, or -ENOSPC. nas may not lie in out. */
int nr_rrc_setup_request(bool by_tmsi, uint64_t identity39, unsigned cause, uint8_t out[6]);
enum { NR_CAUSE_MT = 2, NR_CAUSE_SIGNALLING = 3, NR_CAUSE_DATA = 4 };
/* SRB1 and the phone's own radio settings: a control region (48 blocks from 6 * group on), an answer's place and a scheduling request with this shift, every 10 slots in slot 1 (components/tower/nr). */
int nr_rrc_setup(unsigned transaction, unsigned group, unsigned shift, uint8_t *out, size_t capacity);
int nr_rrc_setup_complete(unsigned transaction, unsigned network, const uint8_t *nas, size_t size, int tmsi_part2, uint8_t *out, size_t capacity);	/* -1: none */
int nr_rrc_security_command(unsigned transaction, unsigned nea, uint8_t *out, size_t capacity);
/* The paging channel's message: one phone, by its 5G-S-TMSI (48 bits). 8 bytes. */
int nr_rrc_paging(uint64_t tmsi, uint8_t *out, size_t capacity);
bool nr_rrc_paged(const uint8_t *msg, size_t size, uint64_t tmsi);	/* whether it calls this one, among up to 32 */
/* ReconfigurationComplete, SecurityModeComplete, SecurityModeFailure, Release */
int nr_rrc_simple(enum nr_rrc_kind kind, unsigned transaction, uint8_t *out, size_t capacity);
int nr_rrc_information(bool uplink, unsigned transaction, const uint8_t *nas, size_t size, uint8_t *out, size_t capacity);
/* The bearers of one RRCReconfiguration: SRB2 (LCID 2), DRB 1 and 2 (LCID NR_DRB_LCID and the next, 12 bit numbers, an SDAP header only uplink)
 * with their sessions, 0: not in this message. um: DRB 1 without acknowledgements. size 0: no NAS message. */
enum { NR_DRB_LCID = 4 };
struct nr_bearers { bool srb2, um; uint8_t session[2]; };
int nr_rrc_reconfiguration(unsigned transaction, const struct nr_bearers *add, const uint8_t *nas, size_t size, uint8_t *out, size_t capacity);
/* rats of the enquiry: a small Release 15 phone, band: one FDD band. */
int nr_rrc_capability(unsigned transaction, unsigned rats, unsigned band, uint8_t *out, size_t capacity);
#endif
