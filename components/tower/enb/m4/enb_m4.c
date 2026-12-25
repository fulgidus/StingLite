/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_m4.h. */
#include "enb_m4.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "enb_beacon.h"
#include "enb_ctrl.h"
#include "enb_tpc.h"
#include "enb_msg4.h"
#include "enb_pbch_live.h"
#include "enb_prach.h"
#include "enb_pusch.h"
#include "enb_rar.h"
#include "enb_sib1.h"
#include "enb_stream.h"
#include "esp_sdr/esp_sdr.h"
#include "esp_sdr/esp_sdr_rx.h"
#include "esp_sdr/esp_sdr_tx.h"
#include "esp_sdr/msg3_real.h"
#include "lte_phy_internal.h"
#include "sdr_os.h"
#include "esp_heap_caps.h"
#include "s3_lte_sec.h"
#include "tower_conn.h"

#define M4_LEAD_US   0U       /* capture at once: the turn (200..250 us, from 143 us before subframe 1) sets the start */
#define M4_LATE_LEAD_US 40U   /* a subframe-2 capture starts this long before the subframe */
#define M4_TRIG_US   7.5      /* trigger to first sample (phy10.c rx_bias_cycles) */
#define M4_SETTLE_US 20U      /* fast-lock settle of each retune */
#define M4_REPORT    500U     /* captures between summaries */
#define M4_PREAMBLES 4U       /* numberOfRA-Preambles: few enough for one stored RAR to answer them all */
#define M4_SEARCH    32U      /* the shifts searched, the first root's (no more memory), from M4_FIND_MIN up: a stronger
			       * peak among the other 28 is an image or a neighbour's preamble, and then nobody is answered */
#define M4_FIND_MIN  10.0f
#define M4_THRESHOLD 40.0f    /* the noise-only metric reaches ~30 (late windows); a modem's preambles are 1e3..1e5 */
#ifndef M4_PRACH_LOG
#define M4_PRACH_LOG 0        /* lab (TOWER_DEFS, any value but 0): each uplink block's MAC subheaders, the detect task's
			       * time per kind of capture, who has the cores; only prints, the answers are the same */
#endif
#define M4_TC_RNTI   0x0100U  /* every RAR entry's: one stored Msg4 DCI */
#define M4_MSG3_RB   4        /* Msg3 on PRBs 4..6, MCS 0 (TBS 56) */
#define M4_MSG3_NPRB 3
#define M4_SR_SF     1U       /* the UE's SR occasions (period 10): the subframe captured every frame */
#define M4_SR_HOLD   3U       /* frames the SR capture stays on after the last Msg4 frame or SR */
#define M4_DELAY_US  8.3      /* our TX + RX pipeline: a UE next to the tower arrives this late (over a cable) */
#define M4_WORDS     13000U   /* the 800 us window from the capture start, + the front end's 6 words lead */
/* The uplink grant: DCI 0 in subframe 2 (C-RNTI 0x0100), the UE's block four subframes later in subframe 6 (the Msg3
 * capture). 8 PRBs at I_MCS 10 (QPSK) = TBS 1384, the decoder's largest (enb_pusch_decode_iq). 8, not 7: a PUSCH
 * allocation must be 2/3/5-smooth (SC-FDMA DFT). PRBs 20..27: mid-band, clear of the PRACH PRBs (prach_rb 4, 6 PRBs)
 * and the band-edge PUCCH. */
#define M4_SETUP_RB   20
#define M4_SETUP_NPRB 8
#define M4_SETUP_IMCS 10
#define M4_SETUP_TBS  1384U
/* Power control keeps a granted block's SNR in a window (dB; it decodes from about 5), and its capture below full
 * scale / 4 in any case. The SR has no loop yet: its metric is at its maximum (132) for any SR 20 dB or more above
 * the noise, which is where a phone sends it; a loop needs the detector's absolute level. */
#define M4_BLOCK_LO 10.0f
#define M4_BLOCK_HI 20.0f
#define M4_LOUD     128U
#ifndef TOWER_PHONES
#define TOWER_PHONES 1        /* tower_cell.h's, once the core has places */
#endif
#define M4_SF2_CFI    2       /* subframe 2 is MBSFN (SIB2 mask 0x3f): the control region is <= 2 symbols (36.211
			       * Table 6.7-1), so CFI 2, not the SI's CFI 3 (a commercial modem rejects PCFICH 3 there) */
ENB_PUSCH_SMOOTH_ASSERT(M4_SETUP_NPRB);   /* the uplink grant size must be a valid SC-FDMA DFT (not 7) */
ENB_PUSCH_SMOOTH_ASSERT(M4_MSG3_NPRB);    /* likewise the Msg3's */

/* The subframe-5 overlay carries the Msg4 and every SRB / DRB block of the connection (tower_conn.h) at one DCI --
 * I_TBS 4 = TBS 408 (51 bytes) on the 6 centre PRBs, QPSK (a single size for all; the 8-byte Msg4 just pads). A block
 * stays tower_conn_copies frames (blind repeats, chase-combined on the C-RNTI process; the RLC STATUS is the real ACK).
 * Its DCI is built with it (enb_stream_ctrl) and toggles the NDI, so it is new data; the frames between carry none. */
#define M4_DCCH_IMCS   4
#define M4_DCCH_TBS    408
_Static_assert(M4_DCCH_TBS / 8 == TOWER_CONN_TBS, "one block size");
#ifndef M4_MSG3_THIRD
#define M4_MSG3_THIRD 0       /* 1 (lab, the S3 phone): also capture a Msg3's third transmission; costs the next subframe 5 */
#endif

static struct {
	struct enb_prach det;
	struct enb_pusch_cfg msg3_cfg, late_cfg;   /* a Msg3's first transmission (subframe 6); its third (subframe 2, RV 3) */
	uint32_t dl_mhz, ul_mhz;
	sdr_atomic_t busy;        /* the detection task owns det.y */
	uint32_t now;             /* the subframe after the latest burst (gap) */
	uint32_t frame, captures, skipped, late, front_max, peak;
#if M4_PRACH_LOG
	uint32_t work_us[4], work_n[4], work_max[4];   /* the detect task's time per capture kind (core 0) */
	uint32_t gap_us[3];       /* a block's capture, latest after its subframe's start: back, downlink on, front end done */
#endif
	sdr_atomic_t msg3_frame;  /* capture subframe 6 of this frame (a Msg3 is due), or -1 */
	sdr_atomic_t late_frame;  /* ... subframe 2 of this frame: the Msg3 again, 16 ms on (the S3 phone sends only that), or -1 */
	bool third;               /* the capture in det.y is that one */
	sdr_atomic_t sr_until;    /* subframe 1 is the SR's, not the PRACH's, in the frames below this */
	int kind;                 /* what det.y holds: PRACH, or (struct enb_pusch_iq) a Msg3 / SR; det.c is the scratch */
	/* Per phone (one until the core has places, tower_cell.h): its SR and granted block (subframe 6, M4_SETUP_*) with
	 * its delay and carrier, and the block's power, steered by the grant. */
	struct {
		struct enb_pusch_cfg sr, block;
		struct esp_sdr_pucch1a_config pucch;
		struct enb_tpc tpc;
	} ue[TOWER_PHONES];
	uint32_t srs;
	float best;
	struct enb_phich phich;   /* ACK for every Msg3 (its decode ends after the PHICH subframe) */
	struct enb_dl1a_grant msg4_g;
	struct enb_rrc_setup rrc;
	struct enb_pbch_live *msg4;   /* subframe 5's Msg4 PDSCH overlay, or NULL */
	uint32_t msg4_until;      /* the overlay is on air in the frames below this */
	uint32_t cr_frames;       /* frames from a Msg3's to the last subframe 5 inside its contention resolution timer */
	sdr_atomic_t setup_frame;         /* subframe 2 of this frame carries the grant, subframe 6 the response, or -1 */
	uint32_t grants, setups;          /* DCI 0 grants sent, SetupCompletes decoded */
	/* The connected UE: authentication, attach, ping and DNS answers, release (tower_conn.h). */
	struct tower_sub subs[2];         /* the test cards (console, never logged) */
	uint8_t sub_loaded;               /* how many */
	struct tower_conn conn;
	uint8_t dl_ndi;                   /* the last block's NDI; each block toggles it */
	bool grant_wanted;                /* a grant waits for the control region: a block's frames were still ahead */
	struct enb_dl1a_grant grant0;     /* the subframe-2 DCI 0 */
	uint32_t frame_us;                /* esp_timer's time when the frame of now began (gap) */
	uint8_t ul_ndi;                   /* its last NDI, a bit for each UL HARQ process a subframe 6 can have (frame mod 4) */
	uint32_t last_grant_frame;        /* the previous grant's frame: the next one takes a different UL HARQ process */
	uint32_t blocks;                  /* connection blocks sent */
} g;
/* The connection's tower_link (3.5 KB) in RTC slow memory, not the internal heap or .bss: the internal RAM is the
 * subframe-5 overlay's, and the link is a slow control structure. */
static SDR_RTC_NOINIT struct tower_link g_link;
/* What the UE gets: its address, ours (ping target and DNS server), the TAC of SIB1 (enb_beacon.c), its GUTI. */
static struct tower_net g_net = {.plmn = {0x00, 0xf1, 0x10} /* 001-01, or the first card's (enb_m4_set_sub) */,
				 .ue_ip = {10, 45, 0, 2}, .ip = {10, 45, 0, 1}, .tac = {0, 1}, .mme = {0, 1, 1},
				 .tmsi = {0xc0, 0, 0, 1}, .t3412 = 0xe0, .cipher = true, .apn = "\3lab",
				 .host = "\5tower\3lab"};
static SDR_SEM_DEFINE(g_found, 0, 1);

static struct enb_dl1a *g_rar, *g_msg4;   /* stored RAR; a block's DCI, for the cell's gain; freed in enb_m4_init */

static int phich_more(const void *ctx, int l, float *grid) { (void)ctx; return enb_phich_symbol(&g.phich, l, grid); }
static int rar_more(const void *ctx, int l, float *grid) { return enb_dl1a_symbol(g_rar, l, grid) | phich_more(ctx, l, grid); }
static int msg4_dci(const void *ctx, int l, float *grid) { (void)ctx; return l < ENB_SI_CFI && enb_dl1a_symbol(g_msg4, l, grid); }
/* The subframe-5 overlay DCI + PDSCH at I_TBS 4 (TBS 408, 51 bytes), so one DCI format serves both the Msg4 and the
 * SRB1 DCCH blocks. */
static int prepare_overlay(struct enb_dl1a *s, uint32_t pci, const struct enb_rrc_setup *r)
{
	static const uint8_t none[6];
	uint8_t sdu[ENB_RRC_SETUP_BYTES], pdu[ENB_SI_TBS_MAX / 8];
	const int n = enb_rrc_setup_message(r, sdu);
	const struct enb_dl1a_grant gg = {.rnti = M4_TC_RNTI, .rb_start = ENB_MSG4_RB_START, .nprb = ENB_MSG4_NPRB,
					  .cce = ENB_MSG4_CCE, .agg = 8, .cfi = ENB_SI_CFI, .itbs = M4_DCCH_IMCS,
					  .pcfich = 0, .tpc = 1};   /* 0 dB of PUCCH power with each block */
	if (n < 0 || enb_msg4_pdu(none, sdu, n, pdu, M4_DCCH_TBS / 8) != 0) return -1;
	return enb_dl1a_prepare(s, pci, ENB_PHICH_RES, ENB_PHICH_EXT, ENB_MSG4_SF, pdu, M4_DCCH_TBS, &gg);
}

/* Lay a 51-byte MAC PDU of the connection into the subframe-5 overlay as a new transport block, on air for the next
 * tower_conn_copies subframes 5 (and this frame's, when it is not staged yet). Called from the detect task after a
 * decode (det.c/det.y free), like send_msg4, with the overlay off. */
static void send_dcch(const uint8_t mac[M4_DCCH_TBS / 8])
{
	const uint32_t c0 = sdr_cycles32();
	struct enb_dl1a *m = (struct enb_dl1a *)g.det.c;
	*m = (struct enb_dl1a){.pci = g.msg3_cfg.pci, .sf = ENB_MSG4_SF, .g = g.msg4_g};
	m->g.ndi = !g.dl_ndi;   /* new data */
	if (enb_dl1a_pdsch(m, mac, M4_DCCH_TBS, m + 1) != 0 || enb_live_set(g.msg4, enb_dl1a_band, m, g.det.y) != 0 ||
	    enb_stream_ctrl(5, &m->g, g.det.y) != 0)
		return;
	g.dl_ndi = m->g.ndi;
	g.msg4_until = g.now / 10U + 1U + tower_conn_copies(mac);
	enb_stream_sf5_live_until(g.msg4_until);   /* the block and its DCI ride only these frames */
	g.blocks++;
	sdr_console_printf("dl: block %lu, LCID %u, NDI %u, until frame %lu, RLC %02x%02x, %lu us\n", (unsigned long)g.blocks,
			   mac[0] & 0x1fU, g.dl_ndi, (unsigned long)g.msg4_until, mac[3], mac[4],
			   (unsigned long)((sdr_cycles32() - c0) / SDR_CYCLES_PER_US));
}

int enb_m4_setup(struct enb_cell *cell)
{
	/* Every preamble answered: RAPID i, TC-RNTI M4_TC_RNTI, TA 0 (the UE is next to us); Msg3 on 3 PRBs, MCS 0,
	 * TPC +8 dB (36.213 table 6.2-1). RA-RNTI of a subframe-1 preamble. Subframe 0 carries the PHICH ACK of
	 * a subframe-6 Msg3 in every frame, subframe 5 the DCI of a Msg4 (its PDSCH: enb_stream_sf5_live). */
	struct enb_rar_entry e[M4_PREAMBLES];
	for (unsigned i = 0; i < M4_PREAMBLES; i++)
		e[i] = (struct enb_rar_entry){.rapid = i, .ul_grant = (uint32_t)enb_rar_ul_grant(50, M4_MSG3_RB, 3, 0, 7, 0, 0),
					      .tc_rnti = M4_TC_RNTI};
	cell->ra_preambles = M4_PREAMBLES;
	const uint32_t pci = (uint32_t)cell->pci;
	const struct enb_sib2_info sib2 = ENB_SIB2_INFO_DEFAULT;
	g.msg3_cfg.pci = pci;
	g.conn.link = &g_link;
	g.conn.net = &g_net;
	g.conn.subs = g.subs;
	g.conn.count = g.sub_loaded;
	g.rrc = (struct enb_rrc_setup){.transaction = 0, .dsr_trans_max = 64};
	g.ue[0].pucch = (struct esp_sdr_pucch1a_config){.pci = (uint16_t)pci, .bandwidth_prbs = 50,
		.cqi_prbs = (uint8_t)sib2.n_rb_cqi, .cyclic_shifts = (uint8_t)sib2.n_cs_an,
		.delta_shift = (uint8_t)sib2.delta_pucch_shift, .subframe = M4_SR_SF, .group_hopping = sib2.group_hopping};
	g_rar = malloc(sizeof(*g_rar));
	g_msg4 = malloc(sizeof(*g_msg4));
	g.cr_frames = (6U + (uint32_t)sib2.contention_timer_sf) / 10U;   /* Msg3 in subframe 6 */
	/* The subframe-2 DCI 0 (no PDSCH): common search space CCE 8 L8 (the Msg4 DCI's), CFI 2 (MBSFN). Every grant is
	 * for new data (schedule_grant toggles the NDI of its UL HARQ process). */
	g.grant0 = (struct enb_dl1a_grant){.rnti = M4_TC_RNTI, .rb_start = M4_SETUP_RB, .nprb = M4_SETUP_NPRB,
					   .cce = ENB_MSG4_CCE, .agg = 8, .cfi = M4_SF2_CFI, .itbs = M4_SETUP_IMCS,
					   .pcfich = 1, .tpc = 1, .ul = 1};
	if (!g_rar || !g_msg4 || enb_rrc_sr(sib2.n1_pucch_an, 0, 10, M4_SR_SF, &g.rrc) != 0 ||
	    enb_rar_prepare(g_rar, pci, ENB_PHICH_RES, ENB_PHICH_EXT, 0, enb_ra_rnti(1), e, M4_PREAMBLES,
			    ENB_RAR_RB_START, ENB_RAR_NPRB, ENB_RAR_CCE, 0) != 0 ||
	    enb_phich_prepare(&g.phich, pci, ENB_PHICH_RES, 0, M4_MSG3_RB, 1) != 0 ||
	    prepare_overlay(g_msg4, pci, &g.rrc) != 0)
		return -1;
	g.msg4_g = g_msg4->g;
	g.ue[0].pucch.resource = (uint16_t)g.rrc.sr_resource;
	enb_stream_set_more(rar_more, msg4_dci, NULL);
	enb_stream_set_sf5_live(ENB_MSG4_LIVE_L0, ENB_MSG4_LIVE_N, ENB_MSG4_LIVE_MASK);
	return 0;
}

int enb_m4_set_sub(const struct tower_sub *sub)
{
	/* The first card names the tower's PLMN, the one place SIB1, K_ASME, the TAI and the GUTI take it from; every
	 * card must be of a test or private PLMN (tower_plmn). */
	uint8_t plmn[3];
	if (tower_plmn(sub->imsi, g.sub_loaded ? plmn : g_net.plmn) != 0) return -EACCES;
	if (g.sub_loaded == sizeof(g.subs) / sizeof(g.subs[0]) || (g.sub_loaded && memcmp(plmn, g_net.plmn, 3))) return -ENOSPC;
	if (g.sub_loaded == 0) enb_beacon_set_plmn(g_net.plmn);
	g.subs[g.sub_loaded++] = *sub;
	return 0;
}

enum { M4_PRACH, M4_MSG3, M4_SR, M4_SETUP };

/* A DCI 0 grant is out and its subframe 6 not yet over. */
static bool grant_due(uint32_t cur)
{
	const uint32_t at = (uint32_t)sdr_atomic_get(&g.setup_frame);
	return at != (uint32_t)-1 && (int32_t)(at - cur) >= 0;
}

/* Core 0: schedule a DCI 0 uplink grant (subframe 2 of a near frame) for a connected UE that has signalled it has
 * uplink data (an SR, a BSR, or a C-RNTI RACH). Only one grant is outstanding at a time, and none while a block's
 * frames are ahead: its DCI has the control region (enb_stream_ctrl), so the grant waits for the next wake after
 * them (pump). In the detect task, with det.y free. */
static void schedule_grant(void)
{
	const uint32_t t = g.frame_us, f = g.now / 10U, in = (uint32_t)esp_timer_get_time() - t;   /* in this order: gap() */
	if (grant_due(f)) return;
	g.grant_wanted = (int32_t)(f - g.msg4_until) < 0;
	if (g.grant_wanted) return;
	/* Subframe 2 of the next frame, when its control region is built before that frame's subframe 0 is over (a grant
	 * set later never airs), else of the one after. Its UL HARQ process (2 * frame + 6 mod 8) gets the NDI its last
	 * decoded block did not have: new data, or the same block again when the last grant brought none (a phone that
	 * missed that grant takes this one for new data too). A frame later the region is built again when that process
	 * has the other NDI. */
	uint32_t grant = f + in / 10000U, out;
	g.grant0.ndi = -1;
	g.grant0.tpc = (uint8_t)enb_tpc_next(&g.ue[0].tpc, M4_BLOCK_LO, M4_BLOCK_HI);
	do {
		grant = tower_conn_grant_frame(grant + TOWER_CONN_GRANT_LEAD, g.last_grant_frame);
		const int ndi = ~g.ul_ndi >> (grant & 3U) & 1;
		if (ndi != g.grant0.ndi && (g.grant0.ndi = ndi, enb_stream_ctrl(2, &g.grant0, g.det.y)) != 0) return;
		out = (uint32_t)esp_timer_get_time() - t;
	} while (out + 300U >= (grant - f) * 10000U + 1000U);
	g.last_grant_frame = grant;
	enb_stream_sf2_frame(grant);
	sdr_atomic_set(&g.setup_frame, (sdr_atomic_val_t)grant);
	sdr_console_printf("grant: DCI 0 to C-RNTI 0x%04x, subframe 2 of frame %lu, response in subframe 6 (%lu), %lu us from %lu, "
			   "process %lu NDI %d TPC %d\n", M4_TC_RNTI, (unsigned long)grant, (unsigned long)++g.grants,
			   (unsigned long)(out - in), (unsigned long)in, (unsigned long)(grant & 3U), g.grant0.ndi, g.grant0.tpc - ENB_TPC_HOLD);
}

/* Radio core, in the gap after subframe 0 (5): capture subframe 1 (6, when a Msg3 is due; 2 for a Msg3's third
 * transmission) on the uplink, run the front end (the PRACH's, or a PUSCH's / the SR's while one is due). */
static unsigned gap(void *user, uint32_t sf, uint32_t next, uint64_t t_sf)
{
	(void)user;
	(void)next;
	const uint32_t frame = sf / 10U;
	g.now = sf;   /* first: schedule_grant may pair an old time with the new frame, never a new time with the old */
	g.frame_us = (uint32_t)esp_timer_get_time() - sf % 10U * 1000U;
	/* Subframe 6 answers a DCI 0 grant (RRCConnectionSetupComplete) in the grant frame, else a Msg3 when one is due. */
	const int setup = sf % 10U == 6U && (uint32_t)sdr_atomic_get(&g.setup_frame) == frame;
	const int msg3 = sf % 10U == 6U && !setup && (uint32_t)sdr_atomic_get(&g.msg3_frame) == frame;
	const int late = sf % 10U == 1U && (uint32_t)sdr_atomic_get(&g.late_frame) == frame;
	const int sf6 = setup || msg3, whole = sf6 || late;
	const uint64_t t = late ? t_sf + sdr_us_to_cycles(1000U) : t_sf;   /* the captured subframe's first sample */
	/* No subframe-1 capture before a subframe 5 with the Msg4 overlay (staging it takes the whole gap), nor in the
	 * grant frame (the extra subframe-2 burst needs the gap to stage, or it is missed and the grant never airs): the
	 * UE waits for the Msg4 / grant and repeats an SR lost here. */
	if (!sf6 && (sf % 10U != 1U || (int32_t)(g.msg4_until - frame) > 0 ||
		     (uint32_t)sdr_atomic_get(&g.setup_frame) == frame)) return 0;
	/* A connected UE sends SRs, not preambles, until it goes quiet: tower_conn_preamble. */
	const int kind = setup ? M4_SETUP : msg3 || late ? M4_MSG3 :
			 (int32_t)((uint32_t)sdr_atomic_get(&g.sr_until) - frame) > 0 || !tower_conn_preamble(&g.conn, frame) ? M4_SR : M4_PRACH;
	if (sdr_atomic_get(&g.busy)) {
		g.skipped++;
		return 0;
	}
	struct esp_sdr_rx_burst burst = {0};
	uint64_t t0 = 0;
	(void)esp_sdr_tx_loop_end_on(g.ul_mhz);
	const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, whole ? ESP_SDR_SAMPLES_MAX : M4_WORDS, &burst,
					     late ? t - sdr_us_to_cycles(M4_LATE_LEAD_US) : t_sf + sdr_us_to_cycles(M4_LEAD_US),
					     2000, &t0);
#if M4_PRACH_LOG
	const uint32_t g0 = (uint32_t)((sdr_cycles64() - t_sf) / SDR_CYCLES_PER_US);
#endif
	(void)esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, g.dl_mhz);
#if M4_PRACH_LOG
	const uint32_t g1 = (uint32_t)((sdr_cycles64() - t_sf) / SDR_CYCLES_PER_US);
#endif
	enb_stream_gap_release();   /* the next burst's banks 1 and 2 meanwhile: the turns are done */
	if (rc != 0) return 1U;
	const uint32_t c0 = sdr_cycles32();
	/* Subframe 1's start in capture words (negative: the capture starts after it). */
	const double sf_start = -((double)(int64_t)(t0 - t) / (double)SDR_CYCLES_PER_US + M4_TRIG_US) * 16.0;
	const double w_min = (7.0 - sf_start) / 16.0;   /* the front end starts 6 words before its window */
	double w = whole ? w_min : enb_prach_window_nominal_us(&g.det);   /* a PUSCH fills its subframe */
	if (w < w_min) {
		w = w_min;
		if (w > ENB_PRACH_CP_US + M4_DELAY_US) g.late++;   /* the window misses the preamble's end */
	}
	uint32_t pk = 0;   /* the peak without the receiver's DC offset (the capture before's): for the log */
	static int dc_i, dc_q;
	int si = 0, sq = 0;
	for (size_t i = 0; i < burst.count; i += 16) {
		const int vi = esp_sdr_rx_i(burst.words[i]), vq = esp_sdr_rx_q(burst.words[i]);
		const uint32_t a = (uint32_t)abs(vi - dc_i), b = (uint32_t)abs(vq - dc_q);
		if (a > pk) pk = a;
		if (b > pk) pk = b;
		si += vi;
		sq += vq;
	}
	dc_i = si * 16 / (int)burst.count;
	dc_q = sq * 16 / (int)burst.count;
	struct enb_pusch_cfg *pc = kind == M4_SR ? &g.ue[0].sr : kind == M4_SETUP ? &g.ue[0].block : late ? &g.late_cfg : &g.msg3_cfg;
	pc->dc_i = g.det.dc_i = si * 256 / (int)burst.count;   /* this capture's, 1/16 LSB: the front ends take it out */
	pc->dc_q = g.det.dc_q = sq * 256 / (int)burst.count;
	if ((kind == M4_PRACH ? enb_prach_front(&g.det, burst.words, (int)burst.count, sf_start, w)
			      : enb_pusch_front(pc, burst.words, (int)burst.count, sf_start, (struct enb_pusch_iq *)g.det.y)) == 0) {
		g.frame = frame;
		g.peak = pk;
#if M4_PRACH_LOG
		if (kind == M4_SETUP) {
			const uint32_t v[3] = {g0, g1, (uint32_t)((sdr_cycles64() - t_sf) / SDR_CYCLES_PER_US)};
			for (int i = 0; i < 3; i++) if (v[i] > g.gap_us[i]) g.gap_us[i] = v[i];
		}
#endif
		g.kind = kind;
		g.third = late;
		sdr_atomic_set(&g.busy, 1);
		sdr_sem_give(&g_found);
	}
	const uint32_t us = (sdr_cycles32() - c0) / SDR_CYCLES_PER_US;
	if (us > g.front_max) g.front_max = us;
	g.captures++;
	return 1U;
}

/* Core 0, after a Msg3 (frame g.frame) decoded: its Msg4 into subframe 5's overlay, on air until the UE's
 * contention resolution timer expires; none while an earlier one is (the stager may still be mixing it). The PDSCH is
 * encoded in det.c, synthesized with det.y as IDFT work (both free once the Msg3 is decoded). */
static void send_msg4(const uint8_t identity[6])
{
	if (!g.msg4 || (int32_t)(g.frame - g.msg4_until) < 0) return;
	const uint32_t c0 = sdr_cycles32();
	struct enb_dl1a *m = (struct enb_dl1a *)g.det.c;
	_Static_assert(sizeof(*m) + ENB_DL1A_WORK <= sizeof(float) * 2 * ENB_PRACH_NFFT, "Msg4 in det.c");
	_Static_assert(ENB_CTRL_WORK <= sizeof(float) * 2 * ENB_PRACH_NFFT, "the control region's work in det.y");
	*m = (struct enb_dl1a){.pci = g.msg3_cfg.pci, .sf = ENB_MSG4_SF, .g = g.msg4_g};
	enb_stream_sf2_frame(UINT32_MAX);    /* a grant of the last connection is void: the control region is the Msg4's */
	sdr_atomic_set(&g.setup_frame, -1);
	g.grant_wanted = false;
	if (enb_msg4_pdsch(m, identity, &g.rrc, m + 1) != 0 || enb_live_set(g.msg4, enb_dl1a_band, m, g.det.y) != 0 ||
	    enb_stream_ctrl(5, &m->g, g.det.y) != 0)
		return;
	g.dl_ndi = 0;                        /* a new connection: Msg4 is the NDI-0 anchor; the first block toggles to 1 */
	g.ul_ndi = 0;                        /* ... and its uplink starts anew (36.321 5.9) */
	g.msg4_until = g.frame + g.cr_frames;
	enb_stream_sf5_live_until(g.msg4_until);
	tower_conn_start(&g.conn);           /* ... and the last one is forgotten */
	sdr_atomic_set(&g.sr_until, (sdr_atomic_val_t)(g.msg4_until + M4_SR_HOLD));
	/* No identity in the log (a phone's temporary or random one): the count tells the attempts apart. */
	static uint32_t count;
	sdr_console_printf("msg4: TC-RNTI 0x%04x, attempt %lu, subframe 5 until frame %lu, %lu us, at %lu\n", M4_TC_RNTI,
			   (unsigned long)++count, (unsigned long)g.msg4_until,
			   (unsigned long)((sdr_cycles32() - c0) / SDR_CYCLES_PER_US), (unsigned long)g.now);
}

/* A decoded uplink block of the connected UE: through the connection (subscriber choice, authentication, attach,
 * user plane), and another grant when its BSR says more is waiting. Neither the block nor its NAS is logged. */
#if M4_PRACH_LOG
/* Lab: an uplink block's MAC subheaders and, per SDU, its two RLC header bytes (no payload): "lcid:size hh hh". */
static void ul_log(const uint8_t *p, int len, int rc)
{
	static const uint8_t ce[6] = {1, 2, 1, 1, 3, 0};   /* LCID 26..31: PHR, C-RNTI, BSRs, padding */
	char line[120];
	uint8_t lcid[8];
	int size[8], n = 0, i = 0, o = 0;
	for (bool e = true; e && i < len && n < 8; n++) {
		e = p[i] & 0x20U;
		lcid[n] = p[i++] & 0x1fU;
		size[n] = lcid[n] >= 26U ? ce[lcid[n] - 26U] : -1;
		if (e && lcid[n] < 26U && i + 1 < len) {
			size[n] = p[i] & 0x7f;
			if (p[i++] & 0x80U && i < len) size[n] = size[n] << 8 | p[i++];
		}
	}
	for (int k = 0; k < n && i < len && o < (int)sizeof(line) - 24; i += size[k++]) {
		if (size[k] < 0) size[k] = len - i;
		o += snprintf(line + o, sizeof(line) - (size_t)o, " %u:%d", lcid[k], size[k]);
		if (size[k] >= 1 && (lcid[k] < 26U || size[k] == 1))   /* RLC header, or the one-byte BSR / PHR */
			o += snprintf(line + o, sizeof(line) - (size_t)o, " %02x%02x", p[i],
				      lcid[k] < 26U && size[k] > 1 && i + 1 < len ? p[i + 1] : 0);
	}
	line[o] = 0;
	sdr_console_printf("ul:%s, rc %d, link state %u\n", line, rc, g_link.state);
}
#else
#define ul_log(p, len, rc) ((void)0)
#endif

/* The connection's next block, when subframe 5 is free and no uplink block is due (the grant's frame has no room for
 * the overlay, and the UE's block may change what is next). Called before the detect task gives det.c/det.y back. */
static void pump(void)
{
	uint8_t mac[TOWER_CONN_TBS];
	const uint32_t cur = g.now / 10U;
	if (g.grant_wanted && tower_conn_live(&g.conn)) schedule_grant();
	if (!g.msg4 || !tower_conn_live(&g.conn) || (int32_t)(cur - g.msg4_until) < 0 || grant_due(cur) ||
	    (int32_t)((uint32_t)sdr_atomic_get(&g.msg3_frame) - cur) >= 0) return;   /* a Msg3 is due: its Msg4 needs the overlay */
	if (tower_conn_dl(&g.conn, cur, mac) > 0) {
		send_dcch(mac);
		/* A data block with the RLC poll bit: the UE's STATUS needs a grant, and the UE may not ask for one (no new
		 * regular BSR, so no SR, while its reported buffer stands: retxBSR-Timer, 2.56 s by default). Grant it
		 * unasked, right after the block's copies. */
		if ((mac[3] & 0xa0U) == 0xa0U) schedule_grant();
	} else if (!tower_conn_live(&g.conn)) {
		sdr_console_printf("conn: over, link state %u cause %u, detect stack free %u B\n", g_link.state, g_link.cause,
				   (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
		tower_attach_init(&g_link, &g_net, 1, 0, 1, 0);   /* its keys do not stay in RTC memory */
	}
}

static void uplink(const uint8_t *pdu, int len)
{
	static const char *const what[] = {
		[TOWER_CONN_CHALLENGE] = "auth: subscriber matched, STATUS then Authentication Request",
		[TOWER_CONN_RES_OK] = "auth: RES verified",
		[TOWER_CONN_RES_BAD] = "auth: RES MISMATCH -- release",
		[TOWER_CONN_RESYNC] = "auth: AUTS synch failure -- second challenge",
		[TOWER_CONN_ATTACHED] = "attach: complete, the UE has its address",
		[TOWER_CONN_BADMSG] = "auth: unexpected NAS -- release",
	};
	static uint32_t count[sizeof(what) / sizeof(what[0])];
	uint8_t rand16[16];
	sdr_random_fill(rand16, sizeof(rand16));
	const enum tower_conn_event ev = tower_conn_ul(&g.conn, g.now / 10U, pdu, (size_t)len, rand16);
	if (g.conn.more) {
		pump();   /* the downlink's turn first: in a burst of the UE's, grant after grant, its answers would wait */
		schedule_grant();
	}
	ul_log(pdu, len, g.conn.ul_rc);
	if (ev == TOWER_CONN_BADMSG)   /* say why we hang up: the outer header and inner type, no identity */
		sdr_console_printf("auth: unexpected NAS, header 0x%02x inner 0x%02x 0x%02x, %u bytes -- release (%lu), frame %lu\n",
				   g.conn.bad_hdr, g.conn.bad_m0, g.conn.bad_m1, g.conn.bad_len, (unsigned long)++count[ev],
				   (unsigned long)g.frame);
	else if (ev == TOWER_CONN_REFUSED)
		sdr_console_printf("auth: %s (%lu), header 0x%02x, %u bytes, last failure cause %u, k %u, failed %u, frame %lu\n",
				   tower_conn_refusal(&g.conn), (unsigned long)++count[ev], g.conn.bad_hdr, g.conn.bad_len,
				   g.conn.last_cause, g.conn.k, g.conn.failed, (unsigned long)g.frame);
	else if (ev)
		sdr_console_printf("%s (%lu), frame %lu\n", what[ev], (unsigned long)++count[ev], (unsigned long)g.frame);
}

#if M4_PRACH_LOG && configGENERATE_RUN_TIME_STATS   /* lab, with the build's sdkconfig: who has the cores */
static void cpu_report(void)
{
	static TaskStatus_t st[20];
	static uint32_t was[48], was_total;
	uint32_t total = 0;
	sdr_console_printf("gap: capture back %lu us after the subframe's start, downlink on %lu, front end done %lu (latest)\n",
			   (unsigned long)g.gap_us[0], (unsigned long)g.gap_us[1], (unsigned long)g.gap_us[2]);
	memset(g.gap_us, 0, sizeof(g.gap_us));
	const unsigned n = uxTaskGetSystemState(st, 20, &total);
	const uint32_t dt = total - was_total;
	was_total = total;
	for (unsigned i = 0; i < n; i++) {
		const unsigned id = st[i].xTaskNumber % 48U;
		const uint32_t d = st[i].ulRunTimeCounter - was[id];
		was[id] = st[i].ulRunTimeCounter;
		if (dt >= 1000U && d / (dt / 1000U) >= 10U)
			sdr_console_printf("cpu: %s %lu.%lu %% of %lu ms\n", st[i].pcTaskName, (unsigned long)(d / (dt / 1000U) / 10U),
					   (unsigned long)(d / (dt / 1000U) % 10U), (unsigned long)(dt / 1000U));
	}
}
#else
#define cpu_report() ((void)0)
#endif

/* Core 0, at the PBCH builder's priority (round robin with it): a Msg3 decode and its Msg4 must be on air within the
 * UE's contention resolution timer. Correlate and report. */
static void detect_task(void *arg)
{
	(void)arg;
	if (g.sub_loaded) {
		/* Boot self-test on this stack, so that its high-water mark counts: one Milenage + KDF, then the first
		 * protected message of an attach (NAS keys, EIA2) for a UE as the S3 phone, into the link's RTC memory. */
		static const uint8_t req[] = {0x07, 0x41, 0x71, 8, 0x09, 0x10, 0x10, 0, 0, 0, 0, 0x10, 2, 0xa0, 0x20,
					      0, 5, 0x02, 0x01, 0xd0, 0x11, 0xd1};
		uint8_t rand16[16], mac[TOWER_CONN_TBS];
		struct tower_av av;
		struct tower_sub sub = g.subs[0];   /* a copy: the test must not use up a sequence number */
		sdr_random_fill(rand16, sizeof(rand16));
		const uint32_t c0 = sdr_cycles32();
		tower_attach_init(&g_link, &g_net, 1, 0, 1, 0);
		const int rc = tower_hss_vector(&sub, 0, rand16, g_net.plmn, &av) || tower_attach_begin(&g_link, req, sizeof(req), &av) ||
			       tower_attach_dl(&g_link, mac, sizeof(mac)) != sizeof(mac);
		const uint32_t us = (sdr_cycles32() - c0) / SDR_CYCLES_PER_US;
		tower_attach_init(&g_link, &g_net, 1, 0, 1, 0);   /* wiped, as the copies on this stack */
		memset(&sub, 0, sizeof(sub));
		memset(&av, 0, sizeof(av));
		sdr_console_printf("m4: HSS + attach self-test %s, %lu us, detect stack free %u B, tower_link %u B in RTC memory, "
				   "heap int free %lu, largest %lu B\n", rc == 0 ? "ok" : "FAIL", (unsigned long)us,
				   (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)), (unsigned)sizeof(g_link),
				   (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
				   (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
	}
#if M4_PRACH_LOG
	uint32_t w0 = 0;
	unsigned wk = 0;
#endif
	for (;;) {
#if M4_PRACH_LOG   /* the work since the last capture, by its kind; a line every 500 SR captures */
		if (w0) {
			const uint32_t us = (sdr_cycles32() - w0) / SDR_CYCLES_PER_US;
			g.work_us[wk] += us;
			if (us > g.work_max[wk]) g.work_max[wk] = us;
			if (++g.work_n[wk] % 500U == 0U && wk == M4_SR) cpu_report();
			if (g.work_n[wk] % 500U == 0U && wk == M4_SR)
				sdr_console_printf("cpu0: detect work us mean/max (n): prach %lu/%lu (%lu) msg3 %lu/%lu (%lu) sr %lu/%lu (%lu) "
						   "setup %lu/%lu (%lu)\n",
						   (unsigned long)(g.work_us[0] / (g.work_n[0] ? g.work_n[0] : 1U)), (unsigned long)g.work_max[0],
						   (unsigned long)g.work_n[0],
						   (unsigned long)(g.work_us[1] / (g.work_n[1] ? g.work_n[1] : 1U)), (unsigned long)g.work_max[1],
						   (unsigned long)g.work_n[1],
						   (unsigned long)(g.work_us[2] / (g.work_n[2] ? g.work_n[2] : 1U)), (unsigned long)g.work_max[2],
						   (unsigned long)g.work_n[2],
						   (unsigned long)(g.work_us[3] / (g.work_n[3] ? g.work_n[3] : 1U)), (unsigned long)g.work_max[3],
						   (unsigned long)g.work_n[3]);
		}
#endif
		sdr_sem_take(&g_found);
#if M4_PRACH_LOG
		w0 = sdr_cycles32() | 1U;
		wk = (unsigned)g.kind & 3U;
#endif
		struct enb_prach_det d[4];
		if (g.kind == M4_SR) {   /* the UE's SR after its Msg4: the reference REs and the work in det.c */
			struct lte_pucch1a_frame *ref = (struct lte_pucch1a_frame *)g.det.c;
			_Static_assert(sizeof(*ref) + 4 * (2 * 133 + 72) <= sizeof(float) * 2 * ENB_PRACH_NFFT, "SR in det.c");
			float metric = 0.0f;
			const int sr = lte_pucch1a_build(&g.ue[0].pucch, false, ref) == 0 &&
				       enb_pusch_sr(&g.ue[0].sr, (const struct enb_pusch_iq *)g.det.y, (const float *)ref->symbols,
						    ref + 1, &metric) == 1;
			if (sr) {
				sdr_atomic_set(&g.sr_until, (sdr_atomic_val_t)(g.frame + M4_SR_HOLD));
				schedule_grant();   /* the connected UE has uplink data: give it a grant (subframe 2) */
			}
			pump();
			sdr_atomic_set(&g.busy, 0);
			if (sr)
				sdr_console_printf("sr: frame %lu metric %.0f (%lu)\n", (unsigned long)g.frame, (double)metric,
						   (unsigned long)++g.srs);
			continue;
		}
		if (g.kind == M4_SETUP) {   /* the RRCConnectionSetupComplete answering a DCI 0 grant, in the big-TB decoder */
			static uint8_t pdu[M4_SETUP_TBS / 8U];
			struct enb_pusch_res r = {0};
			const uint32_t c0 = sdr_cycles32();
			const int len = enb_pusch_decode_iq(&g.ue[0].block, (struct enb_pusch_iq *)g.det.y, g.det.c,
							    (int)(sizeof(float) * 2 * ENB_PRACH_NFFT), pdu, sizeof(pdu), &r);
			const uint32_t us = (sdr_cycles32() - c0) / SDR_CYCLES_PER_US;
			sdr_atomic_set(&g.setup_frame, -1);
			if (len > 0) {   /* follow the UE: its time base and carrier walk, and its level */
				g.setups++;
				g.ul_ndi ^= (uint8_t)(1U << (g.frame & 3U));   /* this process has its block: new data next */
				g.ue[0].sr.delay_us = r.ta_us;
				g.ue[0].sr.cfo_hz = g.ue[0].block.cfo_hz += (double)r.cfo_hz;
			}
			/* The level also without a CRC: an empty capture reads -6 dB and less, a phone too weak 0 to 6 dB. */
			enb_tpc_heard(&g.ue[0].tpc, r.snr_db, g.peak > M4_LOUD);
			if (len > 0 && g.sub_loaded) uplink(pdu, len);
			pump();   /* while det.c/det.y are still ours (send_dcch) */
			sdr_atomic_set(&g.busy, 0);
			sdr_console_printf("setup: frame %lu C-RNTI 0x%04x %s %d bytes, SNR %.1f dB, TA %.2f us, CFO %.0f Hz, "
					   "now told %.0f Hz, peak %lu, decode %lu us (%lu)\n", (unsigned long)g.frame, g.ue[0].block.rnti,
					   len > 0 ? "CRC ok" : "no CRC", len > 0 ? len : 0, (double)r.snr_db, (double)r.ta_us,
					   (double)r.cfo_hz, g.ue[0].block.cfo_hz, (unsigned long)g.peak, (unsigned long)us,
					   (unsigned long)g.setups);
			continue;
		}
		if (g.kind == M4_MSG3) {
			uint8_t pdu[16];
			struct enb_pusch_res r = {0};
			const uint32_t c0 = sdr_cycles32();
			const int len = enb_pusch_decode(g.third ? &g.late_cfg : &g.msg3_cfg, (const struct enb_pusch_iq *)g.det.y,
							 g.det.c, (int)(sizeof(float) * 2 * ENB_PRACH_NFFT), pdu, sizeof(pdu), &r);
			const uint32_t us = (sdr_cycles32() - c0) / SDR_CYCLES_PER_US;
			if (!g.third) sdr_atomic_set(&g.msg3_frame, -1);
			if (g.third || len > 0) sdr_atomic_set(&g.late_frame, -1);   /* decoded: no later capture */
			/* A new connection only for an RRCConnectionRequest (its SDU is the Msg4's identity; a re-establishment
			 * request would take the Setup for no answer, 36.331 5.3.7, and must not end the live connection); a
			 * grant only for the connected UE's own access, its C-RNTI. The arrival times the SR. Msg4 before the
			 * console line: its first subframe 5 is 1 ms away. */
			const int kind = len > 0 ? tower_conn_msg3(pdu, (size_t)len, M4_TC_RNTI) : 0;
			if (kind) {
				g.ue[0].tpc = (struct enb_tpc){0};   /* a RAR: its power starts anew (36.213 5.1.1.1) */
				g.ue[0].sr.delay_us = r.ta_us;   /* the UE's timing and carrier, for its SRs and granted blocks */
				g.ue[0].sr.cfo_hz = g.ue[0].block.cfo_hz = (g.third ? g.late_cfg : g.msg3_cfg).cfo_hz + (double)r.cfo_hz;
				if (kind == TOWER_MSG3_REQUEST) send_msg4(pdu + 1);
				else schedule_grant();
			}
			sdr_console_printf("msg3%s: frame %lu TC-RNTI 0x%04x %s, %s, SNR %.1f dB, TA %.2f us, CFO %.0f Hz, %lu us\n",
					   g.third ? " (third)" : "", (unsigned long)g.frame, g.msg3_cfg.rnti, len > 0 ? "CRC ok" : "no CRC",
					   len <= 0 ? "-" : kind == TOWER_MSG3_REQUEST ? "CCCH" : kind ? "C-RNTI" : "ignored", (double)r.snr_db,
					   (double)r.ta_us, (double)r.cfo_hz, (unsigned long)us);
			sdr_atomic_set(&g.busy, 0);
			continue;
		}
		const uint32_t c0 = sdr_cycles32();
		int n = enb_prach_find(&g.det, d, 4);
		const uint32_t us = (sdr_cycles32() - c0) / SDR_CYCLES_PER_US;
		float best = 0.0f;
		for (unsigned v = 0; v < g.det.cfg.n_preambles; v++)
			if (g.det.metric[v] > best) best = g.det.metric[v];
		if (best > g.best) g.best = best;
		const uint32_t frame = g.frame, peak = g.peak;
		const double window = g.det.window_us;
		if (n > 0 && (d[0].metric < M4_THRESHOLD || d[0].rapid >= M4_PREAMBLES)) n = 0;   /* not ours: M4_SEARCH */
		if (n > 0) {   /* the next subframe 0 sends the RAR's DCI; its Msg3 comes in that frame's subframe 6 */
			enb_stream_sf0_more(frame + 1U);
			sdr_atomic_set(&g.msg3_frame, (sdr_atomic_val_t)(frame + 1U));
			if (M4_MSG3_THIRD) sdr_atomic_set(&g.late_frame, (sdr_atomic_val_t)(frame + 3U));   /* 6 + 16 after the RAR */
		}
		pump();
		sdr_atomic_set(&g.busy, 0);
		/* One short line (the strongest): console output stalls the radio core's turns. */
		if (n > 0)
			sdr_console_printf("prach: frame %lu RAPID %u metric %.0f delay %.2f us TA %u (+%d, peak %lu, window %.0f us)\n",
					   (unsigned long)frame, d[0].rapid, (double)d[0].metric, d[0].delay_us, d[0].ta, n - 1,
					   (unsigned long)peak, window);
		if (g.captures % M4_REPORT == 0U)
			sdr_console_printf("prach: %lu captures, %lu skipped, %lu late, front max %lu us, find %lu us, best metric %.1f, "
					   "peak %lu, window %.1f us, DC %d %d%s\n", (unsigned long)g.captures, (unsigned long)g.skipped, (unsigned long)g.late,
					   (unsigned long)g.front_max, (unsigned long)us, (double)g.best, (unsigned long)peak, window,
					   g.det.dc_i / 16, g.det.dc_q / 16, abs(g.det.dc_i) > 160 || abs(g.det.dc_q) > 160 ? " (large)" : "");
	}
}

static SDR_TASK_STACK_DEFINE(detect_stack, 4096);
static sdr_task_t detect;

int enb_m4_init(uint32_t dl_mhz, uint32_t ul_mhz, int rx_gain)
{
	enb_stream_set_more(NULL, NULL, NULL);   /* subframes 0 and 5 are built */
	free(g_rar);
	free(g_msg4);
	g_rar = g_msg4 = NULL;
	struct enb_prach_cfg cfg = ENB_PRACH_CFG_DEFAULT;
	/* The UE locks its uplink to our downlink: what is left is the two LOs' rounding (36.101 duplex scaling). */
	cfg.cfo_hz = (double)esp_sdr_lo_residual_at_hz(dl_mhz) * ul_mhz / dl_mhz - esp_sdr_lo_residual_at_hz(ul_mhz);
	cfg.delay_offset_us = M4_DELAY_US;
	cfg.n_preambles = M4_SEARCH;
	cfg.threshold = M4_FIND_MIN;
	g.dl_mhz = dl_mhz;
	sdr_atomic_set(&g.msg3_frame, -1);
	sdr_atomic_set(&g.late_frame, -1);
	sdr_atomic_set(&g.sr_until, 0);
	g.ul_mhz = ul_mhz;
	g.msg3_cfg = (struct enb_pusch_cfg){.pci = g.msg3_cfg.pci, .nprb_ul = cfg.nprb, .rb_start = M4_MSG3_RB, .nprb = M4_MSG3_NPRB,
					    .tbs = 56, .sf = 6, .rnti = M4_TC_RNTI, .cfo_hz = cfg.cfo_hz, .delay_us = M4_DELAY_US};
	g.late_cfg = g.msg3_cfg;
	g.late_cfg.sf = 2;
	g.late_cfg.rv = 3;
	g.ue[0].block = (struct enb_pusch_cfg){.pci = g.msg3_cfg.pci, .nprb_ul = cfg.nprb, .rb_start = M4_SETUP_RB,
					     .nprb = M4_SETUP_NPRB, .tbs = M4_SETUP_TBS, .sf = 6, .rnti = M4_TC_RNTI,
					     .cfo_hz = cfg.cfo_hz, .delay_us = M4_DELAY_US};
	sdr_atomic_set(&g.setup_frame, -1);
	unsigned prb[2];
	g.ue[0].pucch.bandwidth_prbs = (uint8_t)cfg.nprb;
	if (esp_sdr_pucch1a_prb(&g.ue[0].pucch, prb) != 0) return -1;
	g.ue[0].sr = g.msg3_cfg;
	g.ue[0].sr.rb_start = prb[0];
	g.ue[0].sr.nprb = 1;
	g.ue[0].sr.hop = (int)prb[1] - (int)prb[0];
	g.ue[0].sr.sf = M4_SR_SF;
	/* The detector takes two 8 KB blocks and one of 4 KB out of what the stream's build scratch left: the second
	 * 8 KB block has about 500 bytes to spare, and code that runs from RAM (enb_prach.c HOT) comes off the same
	 * heap. If this fails after a change ("radio start failed"), the change grew RAM code or static data. */
	if (enb_prach_init(&g.det, &cfg) != 0 || esp_sdr_rx_set_gain(rx_gain) != 0) return -1;
	g.msg4 = enb_stream_sf5_live();   /* its per-symbol buffers (~1.2 KB each) tile the heap left after PRACH */
	esp_sdr_fastlock_reset();
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(M4_SETTLE_US);
	(void)esp_sdr_set_freq(ul_mhz);
	(void)esp_sdr_set_freq(dl_mhz);
	/* Below the stager, above the PBCH builder (enb_stream.c): a control region is built in 4 ms and its grant goes
	 * out in the next frame; at the builder's priority it took 7 to 10 ms and a frame more. */
	if (sdr_task_start_pinned(&detect, detect_stack, sizeof(detect_stack), detect_task, SDR_TASK_PRIO_WORKER + 2, 0,
				  "enb_prach") != 0)
		return -1;
	sdr_console_printf("m4: PRACH root %u zcz %u PRB %u, UL %lu MHz, cfo %.0f Hz, RX gain %d, Msg4 %s, grant DCI 0 "
			   "C-RNTI 0x%04x PRBs %u..%u TBS %u\n", cfg.root, cfg.zcz, cfg.prach_rb, (unsigned long)ul_mhz,
			   cfg.cfo_hz, rx_gain, g.msg4 ? "on" : "off (no heap)", M4_TC_RNTI, M4_SETUP_RB,
			   M4_SETUP_RB + M4_SETUP_NPRB - 1U, M4_SETUP_TBS);
	/* 4 and 9: the CRS a UE expects outside the MBSFN subframes, where the build had the heap for them. */
	enb_stream_set_tx((1U << 0) | (1U << 5) | (1U << 4) | (1U << 9), gap, NULL, 2U * ENB_ST_SYM_WORDS);
	return 0;
}
