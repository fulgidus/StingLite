/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The one context, the public calls (lte_ue.h), the sign-in (lte_ue_connect) and the held link (lte_ue_hold: one
 * sign-in, packets from the hold's source, downlink to its sink). */
#include <string.h>

#include "lte_phy_internal.h"
#include "lte_ue_priv.h"
#if CONFIG_LTE_CELL_20MHZ
#include "lte20.h"
#endif
#if CONFIG_LTE_BOARD_XTAL_PPB == 0
#include "board_xtal.h"

int32_t lte_ue_board_xtal_ppb(int32_t fallback)
{
	const bool stored = board_xtal_load(&fallback) == 0;
	sdr_console_printf("lte: crystal %ld ppb (%s)\n", (long)fallback, stored ? "stored by the scanner" : "nothing stored");
	return fallback;
}
#endif

/* lte_phy, no header: warm sequence tables (else the first Msg3 or decode stalls about 4 ms). */
void esp_sdr_seq_pregen(void);

/* The 10 MHz build knows one cell (menuconfig "LTE cell and board"); the 20 MHz build signs in to any one named. */
enum { lab_dl_khz = cell_dl_mhz * 1000 };

static struct rach_dl_state dl_state;
static struct lte_ue lte_ue_instance;

struct lte_ue *lte_ue_get(void)
{
	return &lte_ue_instance;
}

int lte_wrong_width(int nprb)
{
	lte_error(&lte_ue_instance, "lte: this cell is %d MHz wide, this build signs in to %d MHz cells%s", nprb / 5, LTE_UE_CELL_MHZ,
		  nprb != 50 && nprb != 100 ? "" : LTE_UE_CELL_MHZ == 10 ? ": build with LTE_CELL_20MHZ" : ": build without LTE_CELL_20MHZ");
	return -ENOTSUP;
}

/* Without a trace callback: to the console. */
static void console(void *arg, int level, const char *fmt, ...)
{
	va_list ap;
	(void)arg;
	(void)level;
	va_start(ap, fmt);
	(void)sdr_console_vprintf(fmt, ap);
	va_end(ap);
}

/* The radio (once per boot) and the PHY worker on core 0. */
static int radio_up(struct lte_ue *ue)
{
	if (ue->state != LTE_UE_STATE_OFF) return 0;
	/* Decoder boot values and fast-lock profiles (not all zero). */
	esp_sdr_dl_set_cfo(0.0f);
	esp_sdr_fastlock_reset();
	int ret = 0;
#if CONFIG_LTE_CELL_20MHZ
	/* The encoder's and the receiver's large blocks before the driver splits the heap. */
	ret = lte_phy_mem_init();
	if (ret == 0) ret = lte20_init();
#endif
	if (ret == 0) ret = esp_sdr_init();
	/* Every filter wide open: the PHY's own settings are narrower than the LTE carrier. */
	if (ret == 0) ret = esp_sdr_rx_set_lpf(0);
	if (ret == 0) ret = esp_sdr_tx_set_lpf(0, 0);
	if (ret == 0) ret = lte_phy_mem_init();
	if (ret == 0) ret = sdr_phy_worker_start_on(0);
	if (ret != 0) lte_error(ue, "lte: radio start failed (%d)", ret);
	return ret;
}

static bool started(const struct lte_ue *ue)
{
	return ue && ue->state != LTE_UE_STATE_OFF;
}

lte_ue_err_t lte_ue_start(const struct lte_ue_config *config, lte_ue_t **handle)
{
	struct lte_ue *ue = lte_ue_get();

	if (!config || !handle) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (ue->busy) return LTE_UE_ERR_RADIO_BUSY;
	ue->dl_state = &dl_state;
	ue->config = *config;
	ue->out = config->trace ? config->trace : console;
	ue->out_arg = config->trace_arg;
	if (radio_up(ue) != 0) return LTE_UE_ERR_RADIO_FAILED;
	esp_sdr_seq_pregen();
	(void)esp_sdr_tx_set_gain(0);
	(void)esp_sdr_rx_set_gain(40);
	ue->state = LTE_UE_STATE_IDLE;
	*handle = ue;
	return LTE_UE_OK;
}

lte_ue_err_t lte_ue_load_sim(lte_ue_t *ue, const struct lte_ue_sim *sim)
{
	if (!ue) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (ue->busy) return LTE_UE_ERR_RADIO_BUSY;
	if (!sim) {
		s3_softsim_clear();
		return LTE_UE_OK;
	}
	const size_t digits = strnlen(sim->imsi, sizeof(sim->imsi));
	if (digits < 6 || digits >= sizeof(sim->imsi) || strspn(sim->imsi, "0123456789") != digits) {
		return LTE_UE_ERR_INVALID_ARGUMENT;
	}
	struct s3_softsim_profile profile = {0};
	memcpy(profile.imsi, sim->imsi, digits);
	memcpy(profile.key, sim->k, sizeof(profile.key));
	memcpy(profile.opc, sim->opc, sizeof(profile.opc));
	s3_softsim_set(&profile);
	s3_softsim_profile_clear(&profile);
	return LTE_UE_OK;
}

lte_ue_err_t lte_ue_disconnect(lte_ue_t *ue)
{
	if (!started(ue)) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (ue->busy) return LTE_UE_ERR_RADIO_BUSY;
	(void)esp_sdr_tx_set_gain(0);
	ue->state = LTE_UE_STATE_IDLE;
	return LTE_UE_OK;
}

void lte_ue_status(const lte_ue_t *ue, struct lte_ue_status *out)
{
	if (!out) return;
	if (!ue) {
		memset(out, 0, sizeof(*out));
		return;
	}
	*out = ue->status;
	out->state = ue->state;
}

/* One attempt: its facts in, one result out */

static lte_ue_stage_t reached(const struct lte_facts *f)
{
	const unsigned si = f->notes & LTE_NOTE_SI_MASK;
	lte_ue_stage_t s = LTE_UE_STAGE_IDLE;
	if (f->notes & LTE_NOTE_RADIO) s = LTE_UE_STAGE_RADIO;
	if (f->notes & LTE_NOTE_SYNC) s = LTE_UE_STAGE_SYNC;
	if (si == LTE_NOTE_SI_SIB1 || si == LTE_NOTE_SI_SIB2) s = LTE_UE_STAGE_SYSTEM_INFO;
	if (f->notes & LTE_NOTE_PRACH) s = LTE_UE_STAGE_ACCESS;
	if (f->notes & LTE_NOTE_MSG4) s = LTE_UE_STAGE_SETUP;
	if (!(f->notes & LTE_NOTE_MSG4) || !f->session) return s;
	if (f->auth) s = LTE_UE_STAGE_AUTH;
	if (f->smc) s = LTE_UE_STAGE_SECURITY;
	if (f->attach_accepted) s = LTE_UE_STAGE_ATTACH;
	if (f->bearer_ip) s = f->answered ? LTE_UE_STAGE_REPLY : f->query_sent ? LTE_UE_STAGE_MESSAGE : LTE_UE_STAGE_BEARER;
	return s;
}

/* Before Msg4: the access return code, read with the notes. */
static lte_ue_err_t access_error(const struct lte_facts *f)
{
	const int r = f->access_ret;
	const unsigned si = f->notes & LTE_NOTE_SI_MASK;
	if (f->notes & LTE_NOTE_PREAMBLE) return LTE_UE_ERR_PREAMBLE_MADE;
	if (r == -EBUSY) return LTE_UE_ERR_RADIO_BUSY;
	if (r == -EINVAL && !(f->notes & LTE_NOTE_PRACH)) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (r == -ENOTSUP) return LTE_UE_ERR_TOWER_NOT_SUPPORTED;
	if (r == -ENOSPC) return LTE_UE_ERR_RADIO_FAILED;
	if (si == LTE_NOTE_SI_MIB) return LTE_UE_ERR_NO_TOWER;
	if (si) return LTE_UE_ERR_NO_SYSTEM_INFO;
	if (!(f->notes & LTE_NOTE_PRACH)) {
		return (f->notes & LTE_NOTE_SYNC) && r == -ENOMSG ? LTE_UE_ERR_NO_TOWER : LTE_UE_ERR_RADIO_FAILED;
	}
	if (!(f->notes & LTE_NOTE_RAR)) return LTE_UE_ERR_NO_ACCESS_RESPONSE;
	if (!(f->notes & LTE_NOTE_MSG3)) return r == -ETIME ? LTE_UE_ERR_ACCESS_LOST : LTE_UE_ERR_RADIO_FAILED;
	return LTE_UE_ERR_ACCESS_LOST;	/* Msg3 sent, no Msg4 for us */
}

/* The error (OK exactly with an address) and how far it got. */
static lte_ue_err_t lte_outcome(const struct lte_facts *f, lte_ue_stage_t *stage)
{
	*stage = reached(f);
	if (!(f->notes & LTE_NOTE_MSG4)) return access_error(f);
	if (!f->session) {	/* a setup refusal, or the SetupComplete never went out, or not listened */
		if (f->notes & LTE_NOTE_NO_PAYLOAD) return LTE_UE_ERR_NO_SIM;
		if (f->notes & LTE_NOTE_SETUP_UNSUPPORTED) return LTE_UE_ERR_TOWER_NOT_SUPPORTED;
		return f->setup_submitted ? LTE_UE_ERR_NO_ANSWER : LTE_UE_ERR_NO_UPLINK_GRANT;
	}
	if (f->bearer_ip) return LTE_UE_OK;
	if (f->setup_acked < f->setup_total && !f->auth && !f->rejected && !f->attach_accepted) return LTE_UE_ERR_NO_UPLINK_GRANT;
	if (f->auth_failed || f->smc_failed) return LTE_UE_ERR_SIM_AUTH_FAILED;
	if (f->rejected) return LTE_UE_ERR_NETWORK_REJECTED;
	if (f->attach_accepted) return LTE_UE_ERR_NO_BEARER;
	/* No bearer: the link dropped, or the network went quiet. */
	return f->rrc_release || f->knock_failed || (f->unacked && f->noseed2) ? LTE_UE_ERR_LINK_LOST : LTE_UE_ERR_NO_ANSWER;
}

lte_ue_err_t lte_ue_connect(lte_ue_t *ue, const struct lte_ue_tower *tower)
{
	if (!started(ue) || !ue->config.allow_tx || !tower) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (!s3_softsim_loaded()) return LTE_UE_ERR_NO_SIM;
	if (tower->bandwidth_mhz != LTE_UE_CELL_MHZ || (LTE_UE_CELL_MHZ == 10 && tower->dl_khz != lab_dl_khz)) {
		return LTE_UE_ERR_TOWER_NOT_SUPPORTED;
	}
	if (ue->busy) return LTE_UE_ERR_RADIO_BUSY;
#if !CONFIG_LTE_CELL_20MHZ
	if (tower->pci < 504U) esp_sdr_dl_set_pci(tower->pci);	/* else found, or kept from the last sign-in (read_mib) */

	struct rach_options options = {.rapid = LTE_PRACH_RAPID_DEFAULT, .prach_subframe = 1};	/* the rest: SIB2's */
#endif
	/* steps 0..17; a refused value keeps the previous step */
	if (esp_sdr_tx_set_gain(ue->config.tx_gain) != 0) return LTE_UE_ERR_INVALID_ARGUMENT;

	const uint8_t state = ue->state;
	ue->busy = true;
	ue->state = LTE_UE_STATE_CONNECTING;
	ue->abort_run.retries = 0;
#if CONFIG_LTE_CELL_20MHZ
	memset(&ue->facts, 0, sizeof(ue->facts));
	const int ret = ue20_sign_in(ue, (int32_t)tower->dl_khz, tower->pci);
#else
	const struct rach_options given = options;	/* every try starts from the given */
	int ret;
	/* A try found dead before the bearer is followed by a new RACH, up to abort_retries; the last try is judged. */
	for (;;) {
		ue->abort_run.dead = false;
		memset(&ue->facts, 0, sizeof(ue->facts));
		uint8_t random_id[5];
		sdr_random_fill(random_id, sizeof(random_id));
		esp_sdr_msg3_request(options.ccch, random_id);
		memset(&ue->knock, 0, sizeof(ue->knock));
		ue->knock.options = &options;
		ret = rach_run(ue, &options);
		ue->knock.options = NULL;
		if (!ue->abort_run.dead || ue->abort_run.retries >= abort_retries) break;
		ue->abort_run.retries++;
		options = given;
		lte_print(ue, "lte: link silent, new RACH (try %u)", ue->abort_run.retries + 1U);
	}
#endif
	(void)esp_sdr_tx_set_gain(0);

	ue->facts.access_ret = (int16_t)CLAMP(ret, INT16_MIN, INT16_MAX);
	ue->status.last_error = lte_outcome(&ue->facts, &ue->status.stage);
	ue->state = state;
	ue->busy = false;
	return ue->status.last_error;
}

/* The held link */

static void hold_sink(void *arg, const uint8_t *ip, size_t size)
{
	const struct lte_ue_hold *h = arg;
	h->dl(h->arg, ip, size);
}

lte_ue_err_t lte_ue_hold(lte_ue_t *ue, const struct lte_ue_tower *tower, const struct lte_ue_hold *hold)
{
	if (!hold || !hold->next_ul || !hold->dl || !hold->up) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (!ue || ue->busy) return ue ? LTE_UE_ERR_RADIO_BUSY : LTE_UE_ERR_INVALID_ARGUMENT;
	s3_softsim_hold_set(hold);
	s3_lte_up_set_sink(hold_sink, (void *)hold);
	/* Zero the gate so a sign-in that fails early does not show the last link's. */
	memset(&ue->attach_gate, 0, sizeof(ue->attach_gate));
	lte_ue_err_t err = lte_ue_connect(ue, tower);
	/* The eNodeB never acknowledged the Attach Complete: the link was not started. */
	if (ue->attach_gate.state == ac_dead) err = ue->status.last_error = LTE_UE_ERR_NOT_CONFIRMED;
	s3_lte_up_set_sink(NULL, NULL);
	s3_softsim_hold_set(NULL);
	return err;
}

_Static_assert((int)LTE_UE_HOLD_MTU + (int)S3_LTE_PDCP_DRB_HEADER <= UINT8_MAX, "the resend record's 8-bit offsets");

const char *lte_ue_err_text(lte_ue_err_t err)
{
	static const char *const text[] = {
		[LTE_UE_OK] = "ok",
		[LTE_UE_ERR_INVALID_ARGUMENT] = "bad argument, or radio not started",
		[LTE_UE_ERR_RADIO_BUSY] = "the radio is in use",
		[LTE_UE_ERR_RADIO_FAILED] = "radio or internal fault",
		[LTE_UE_ERR_NO_SIM] = "no SIM loaded",
		[LTE_UE_ERR_NO_TOWER] = "no tower found on this frequency",
		[LTE_UE_ERR_TOWER_NOT_SUPPORTED] = "this tower type is not supported",
		[LTE_UE_ERR_NO_SYSTEM_INFO] = "tower found, but its settings could not be read",
		[LTE_UE_ERR_NO_ACCESS_RESPONSE] = "the tower did not answer the access request",
		[LTE_UE_ERR_ACCESS_LOST] = "access not confirmed by the tower",
		[LTE_UE_ERR_NO_UPLINK_GRANT] = "the tower gave no uplink turn",
		[LTE_UE_ERR_SIM_AUTH_FAILED] = "the SIM keys were not accepted",
		[LTE_UE_ERR_NETWORK_REJECTED] = "the network refused the subscriber",
		[LTE_UE_ERR_NO_ANSWER] = "the network stopped answering",
		[LTE_UE_ERR_NO_BEARER] = "attached, but no data connection",
		[LTE_UE_ERR_REPLY_TIMEOUT] = "message sent, no reply",
		[LTE_UE_ERR_LINK_LOST] = "the link to the tower was lost",
		[LTE_UE_ERR_NOT_CONFIRMED] = "the tower did not confirm the sign-in",
		[LTE_UE_ERR_PREAMBLE_MADE] = "preamble made for the tower's settings; the next sign-in uses it",
	};
	const unsigned i = (unsigned)err;
	return i < sizeof(text) / sizeof(text[0]) && text[i] ? text[i] : "unknown error";
}
