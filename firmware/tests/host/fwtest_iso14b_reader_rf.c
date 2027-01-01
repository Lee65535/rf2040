// SPDX-License-Identifier: MIT
/* Host test (docs/m2c-iso14b-design.md §10, §13, slice S4): the REAL src/iso14b/iso14b_reader_rf.c
 * (+ iso14b_pcd, iso14b_codec, iso14b_picc, iso14b_china2) against a mock rf_engine_reader_xfer that
 *  - validates the descriptor like the real engine (unit 32/fc, RF_TX_MOD_ASK, RF_RX_METER_ENV, the env
 *    gap range, every action > 0 units, last level 1, TX + delay + window <= RF_ENGINE_MAX_XFER_NFC) and
 *    that the gap requested is RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC);
 *  - independently decodes the action list (synth14b_actions_q, one level per 32/fc unit): SOF 10..11
 *    etu low + 2..3 etu high, characters [start 0, 8 bits LSB first, stop 1] of 4 units per bit with an
 *    EGT of at most 6 etu, EOF 10..11 etu low, then exactly ONE level-1 terminator unit; CRC_B checked
 *    with the bit-serial reference synth14b_crc;
 *  - runs iso14b_picc cards on the decoded frame (CRC stripped, prepare / commit as the tag engine does)
 *    or a forced answer, encodes each answer with the REFERENCE chip encoder synth14b_picc_chips, places
 *    its first chip TR0 (ISO14B_PICC_TR0_NFC) + a per-card lateness after T_end (= the end of the
 *    actions - 32/fc, the EOF rise), on the capture axis: enable at the end of the actions + 32 *
 *    floor(rx_delay / 32), length 32 * ceil(window / 32); same-instant answers OR (a collision);
 *  - synthesises the reader env words (synth14b_rd_words, the meter formula of rf_rx_env.pio and the
 *    EFFECTIVE gap of the mock rf_capture_env_gap_eff_cycles, written here from the PIO's own
 *    RF_RX_ENV_GAP_* constants) into x->rx_buf, at most x->rx_max (overflow beyond).
 * Checked: rx_delay 864 (TR0min - 32 - 128), the window rule (ATQB: FWT_ATQB + a 15-byte frame; else
 * min(wait, 10 ms) + the rx_max-byte frame) and its clamp to the engine bound (a 256-byte frame, FWI 14),
 * the status precedence (engine status, no word -> RF_NORESP, capture overflow -> RF_OVERFLOW with
 * *rx_len 0, decode status: OK / OVERFLOW with rx_max bytes / NORESP, CRC passed through unchecked),
 * argument errors (RF_PARAM, nothing sent), the diag (O-S4.3 times after T_end), and the full
 * iso14b_pcd flow (1..3 cards in slots, a collision slot, ATTRIB, the CHINA_II UID command, HLTB) through
 * iso14b_reader_rf_pcd(). run.sh builds it at both ratios, and once more with ISO14B_ENV_GAP_NFC = 5
 * (G != G_eff, so a swap of the two is visible). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "air14b.h"   /* air14b_seed_for_slot only */
#include "iso14b_china2.h"
#include "iso14b_codec.h"
#include "iso14b_frame.h"
#include "iso14b_pcd.h"
#include "iso14b_picc.h"
#include "iso14b_reader_rf.h"
#include "app/rf_arena.h"
#include "rf_engine.h"
#include "rf_ratio.h"
#include "hal/rf_capture.h"
#include "rf_rx_env_defs.h"
#include "synth14b.h"
#include "rd_capture.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 40) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define CPF ((uint32_t)RF_SYS_PER_FC)

/* ---- capture HAL mock (the formula of rf_rx_env.pio, as capture.c reports it) ---- */
uint32_t rf_capture_env_count_cycles(void) { return RF_RX_ENV_COUNT_CYCLES; }
uint32_t rf_capture_env_offset_start(void) { return RF_RX_ENV_OFFSET_START; }
uint32_t rf_capture_env_offset_end(void) { return RF_RX_ENV_OFFSET_END; }
uint32_t rf_capture_env_gap_eff_cycles(uint32_t gap_cyc)
{
    /* nearest representable G_eff = BASE + STEP * g, g >= 0 (independent of rf_rx_env_gap_counts) */
    uint32_t best = RF_RX_ENV_GAP_BASE_CYCLES;
    for (uint32_t g = 0; g < 1000u; g++) {
        const uint32_t e = RF_RX_ENV_GAP_BASE_CYCLES + RF_RX_ENV_GAP_STEP_CYCLES * g;
        const uint32_t d = e > gap_cyc ? e - gap_cyc : gap_cyc - e;
        const uint32_t db = best > gap_cyc ? best - gap_cyc : gap_cyc - best;
        if (d < db) best = e;
    }
    return best;
}

/* ---- cards ---- */
#define MAXC 4
typedef struct {
    iso14b_card_t card;
    iso14b_picc_t picc;
    int32_t late_nfc;   /* answer this much after TR0 */
} card_t;
static card_t g_c[MAXC];
static uint32_t g_nc;

/* forced answer (instead of the cards): data bytes, CRC xor, or raw chips */
static uint8_t g_force_data[128];
static uint32_t g_force_n;
static uint16_t g_force_crc_xor;
static uint32_t g_force_zero_chips;   /* nonzero: that many load-off chips (a plain carrier, no subcarrier) */

/* ---- engine mock state ---- */
static bool g_field = true;
static rf_status_t g_force = RF_OK;
static bool g_zero_words;
static uint32_t g_xfers;
static rf_xfer_t g_x;                  /* last descriptor */
static uint32_t g_nq;                  /* last TX length in 32/fc units */
static uint8_t g_cmd[ISO14B_FRAME_MAX];/* last decoded command, CRC included */
static uint32_t g_cmd_n;
static bool g_cmd_ok;
static uint32_t g_words_made, g_answers, g_early;
static uint32_t g_ans_chips;           /* chips of the (first) answer, tail included */

#define MAXQ  (ISO14B_PCD_ACTIONS_MAX * 8u)
#define MAXCH 20000u
static uint8_t s_q[MAXQ];
static uint8_t s_ch[MAXC][MAXCH];
static uint8_t s_merged[MAXCH];
static uint32_t s_words[65536];

/* run of `level` at i; returns its length */
static uint32_t run_len(const uint8_t *q, uint32_t nq, uint32_t i, uint8_t level)
{
    uint32_t k = 0;
    while (i + k < nq && q[i + k] == level) k++;
    return k;
}

static bool decode_cmd(const uint8_t *q, uint32_t nq)
{
    uint32_t i = 0, n = 0;
    const uint32_t sl = run_len(q, nq, 0, 0);
    if (sl < 40u || sl > 44u) return false;   /* SOF low 10..11 etu */
    i = sl;
    const uint32_t sh = run_len(q, nq, i, 1);
    if (sh < 8u || sh > 12u) return false;    /* SOF high 2..3 etu */
    i += sh;
    for (;;) {
        if (i >= nq) return false;
        const uint32_t z = run_len(q, nq, i, 0);
        if (z >= 40u) {                        /* EOF 10..11 etu, then ONE terminator unit, last */
            if (z > 44u || i + z != nq - 1u || q[nq - 1u] != 1u) return false;
            break;
        }
        if (i + 40u > nq) return false;
        uint8_t bits[10];
        for (uint32_t b = 0; b < 10u; b++) {
            const uint8_t v = q[i + 4u * b];
            for (uint32_t k = 1; k < 4u; k++)
                if (q[i + 4u * b + k] != v) return false;
            bits[b] = v;
        }
        if (bits[0] != 0u || bits[9] != 1u || n >= sizeof g_cmd) return false;
        uint8_t v = 0;
        for (uint32_t b = 0; b < 8u; b++) v |= (uint8_t)(bits[1u + b] << b);
        g_cmd[n++] = v;
        i += 40u;
        const uint32_t egt = run_len(q, nq, i, 1);
        if (egt > 24u) return false;          /* EGT <= 6 etu */
        i += egt;
    }
    if (n < 3u) return false;
    const uint16_t crc = synth14b_crc(g_cmd, n - 2u);
    if (g_cmd[n - 2u] != (uint8_t)crc || g_cmd[n - 1u] != (uint8_t)(crc >> 8)) return false;
    g_cmd_n = n;
    return true;
}

static const synth14b_picc_fmt_t FMT = { ISO14B_PICC_TR1_CHIPS, ISO14B_PICC_SOF0_CHIPS, ISO14B_PICC_SOF1_CHIPS,
                                         ISO14B_PICC_EGT_CHIPS, ISO14B_PICC_EOF_CHIPS, ISO14B_PICC_TAIL_CHIPS };

static uint32_t encode_answer(const uint8_t *data, uint32_t n, uint16_t crc_xor, uint8_t *chips)
{
    uint8_t w[ISO14B_FRAME_MAX + 2u];
    const uint32_t wn = synth14b_frame(data, n, crc_xor, w, sizeof w);
    CHECK(wn == n + 2u, "answer frame");
    const uint32_t nc = synth14b_picc_chips(w, wn, &FMT, chips, NULL, MAXCH);
    CHECK(nc != 0u, "answer chips fit");
    return nc;
}

rf_status_t rf_engine_reader_xfer(const rf_xfer_t *x, rf_xfer_result_t *r)
{
    g_xfers++;
    r->rx_count = 0;
    r->rx_start_nfc = 0;
    r->overflow = false;
    g_cmd_ok = false;
    g_words_made = g_answers = g_early = g_ans_chips = 0;
    if (!x || !x->tx || !x->tx_len || x->unit_nfc != 32u) return RF_PARAM;
    g_x = *x;
    if (x->tx_mod != RF_TX_MOD_ASK || x->rx_meter != RF_RX_METER_ENV) return RF_PARAM;
    if (x->rx_max && (x->rx_env_gap_cyc < RF_ENGINE_ENV_GAP_MIN_CYC || x->rx_env_gap_cyc > RF_ENGINE_ENV_GAP_MAX_CYC))
        return RF_PARAM;
    uint64_t total = (uint64_t)x->rx_delay_nfc + x->rx_window_nfc;
    for (uint32_t i = 0; i < x->tx_len; i++) {
        if (x->tx[i].ticks == 0u) return RF_PARAM;
        total += (uint64_t)x->tx[i].ticks * 32u;
    }
    if (total > RF_ENGINE_MAX_XFER_NFC || x->tx[x->tx_len - 1u].level != 1u) return RF_PARAM;
    if (!g_field) return RF_FIELD_OFF;
    if (g_force != RF_OK) return g_force;
    const uint32_t nq = synth14b_actions_q(x->tx, x->tx_len, s_q, MAXQ);
    g_nq = nq;
    g_cmd_ok = nq != 0u && decode_cmd(s_q, nq);
    r->rx_start_nfc = 32u * (x->rx_delay_nfc / 32u);
    if (!g_cmd_ok) return RF_OK;

    /* the cards (or the forced answer) */
    uint32_t nch[MAXC] = { 0 };
    int64_t at_nfc[MAXC];   /* first chip, 1/fc after T_end */
    uint32_t na = 0;
    if (g_force_n || g_force_zero_chips) {
        if (g_force_zero_chips) {
            memset(s_ch[0], 0, g_force_zero_chips);
            nch[0] = g_force_zero_chips;
        } else {
            nch[0] = encode_answer(g_force_data, g_force_n, g_force_crc_xor, s_ch[0]);
        }
        at_nfc[0] = ISO14B_PICC_TR0_NFC;
        na = 1;
    } else {
        for (uint32_t i = 0; i < g_nc; i++) {
            iso14b_ans_t ans;
            iso14b_picc_prepare(&g_c[i].picc, g_cmd, g_cmd_n - 2u, &ans);
            if (ans.kind == ISO14B_ANS_NONE) {
                iso14b_picc_commit(&g_c[i].picc, &ans, false);
                continue;
            }
            iso14b_picc_commit(&g_c[i].picc, &ans, true);
            nch[na] = encode_answer(ans.buf, ans.len, 0, s_ch[na]);
            at_nfc[na] = (int64_t)ISO14B_PICC_TR0_NFC + g_c[i].late_nfc;
            na++;
        }
    }
    g_answers = na;
    g_ans_chips = na ? nch[0] : 0u;
    if (na == 0u || x->rx_max == 0u || x->rx_window_nfc == 0u || g_zero_words) return RF_OK;

    /* the capture axis (cycles after the enable = the end of the actions + rx_start = T_end + 32 + rx_start) */
    const int64_t en_nfc = 32 + (int64_t)r->rx_start_nfc;
    const int64_t cap_cyc = 32 * (((int64_t)x->rx_window_nfc + 31) / 32) * CPF;
    const int64_t chip_cyc = (int64_t)ISO14B_CHIP_NFC * CPF;
    int64_t first = INT64_MAX;
    for (uint32_t j = 0; j < na; j++)
        if ((at_nfc[j] - en_nfc) * CPF < first) first = (at_nfc[j] - en_nfc) * CPF;
    if (first < 0) { g_early++; return RF_OK; }
    if (first >= cap_cyc) return RF_OK;
    memset(s_merged, 0, sizeof s_merged);
    uint32_t nm = 0;
    for (uint32_t j = 0; j < na; j++) {
        const uint32_t off = (uint32_t)(((at_nfc[j] - en_nfc) * CPF - first) / chip_cyc);
        for (uint32_t k = 0; k < nch[j] && off + k < MAXCH; k++) s_merged[off + k] |= s_ch[j][k];
        if (off + nch[j] > nm) nm = off + nch[j];
    }
    const uint32_t fit = (uint32_t)((cap_cyc - first) / chip_cyc);
    const uint32_t nuse = nm < fit ? nm : fit;
    synth14b_rd_cfg_t rd;
    synth14b_rd_defaults(&rd);
    rd.m.gap_cyc = rf_capture_env_gap_eff_cycles(x->rx_env_gap_cyc);
    rd.lead_cyc = (uint32_t)first;
    const int64_t tail = cap_cyc - first - (int64_t)nuse * chip_cyc;
    rd.tail_cyc = tail > 0 ? (uint32_t)tail : 0u;
    const uint32_t nw = synth14b_rd_words(&rd, s_merged, nuse, s_words, 65536u, NULL, NULL);
    g_words_made = nw;
    const uint32_t k = nw < x->rx_max ? nw : x->rx_max;
    memcpy(x->rx_buf, s_words, k * sizeof(uint32_t));
    r->rx_count = k;
    r->overflow = nw > x->rx_max;
    rd_cap_note(x, r);   /* M3-S7a decode-bench capture (armed by t_decode_capture only) */
    return RF_OK;
}

/* ---- transport wrapper: records what iso14b_pcd asked for ---- */
static uint32_t g_wait, g_rxmax;
static rf_status_t g_last_st;
static rf_status_t wrap_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                             uint32_t rx_max, uint32_t *rx_len)
{
    (void)ctx;
    g_wait = wait_nfc;
    g_rxmax = rx_max;
    const iso14b_pcd_t *p = iso14b_reader_rf_pcd();
    g_last_st = p->xfer(p->ctx, wire, n, wait_nfc, rx, rx_max, rx_len);
    return g_last_st;
}
static const iso14b_pcd_t g_pcd = { wrap_xfer, NULL };

static void reset(void)
{
    g_nc = 0;
    g_force_n = 0;
    g_force_crc_xor = 0;
    g_force_zero_chips = 0;
    g_field = true;
    g_force = RF_OK;
    g_zero_words = false;
}

static card_t *add_card(const iso14b_card_t *card, uint32_t seed, int32_t late)
{
    card_t *c = &g_c[g_nc++];
    memset(c, 0, sizeof *c);
    c->card = *card;
    iso14b_picc_init(&c->picc, &c->card, seed);
    c->late_nfc = late;
    return c;
}

static void generic(iso14b_card_t *c, uint8_t k)
{
    const uint8_t pupi[4] = { (uint8_t)(0xB0 + k), 0x42, (uint8_t)(0x13 * k), 0x77 };
    iso14b_generic_card(c, pupi);
}

/* The wait cap this build expects: the demos' 10 ms; the M3 app variant (fwtest_iso14b_reader_rf_app,
 * -DT_APP_CAP=1 with the app's -DISO14B_RD_WAIT_CAP_NFC) the 50 ms engine cap (O-18, S1 review fix). */
#if defined(T_APP_CAP) && T_APP_CAP
#define T_CAP 678000u
#else
#define T_CAP 135600u
#endif
_Static_assert(ISO14B_RD_WAIT_CAP_NFC == T_CAP, "the build's 14B wait cap");

/* the test's own window rule (§2.4), from the ISO numbers: frame(n) = (14 + 12 n + 11) etu */
static uint32_t want_window(uint32_t wait, uint32_t rx_max, uint32_t tx_nfc)
{
    uint32_t w;
    if (wait == 0u) {
        w = 7680u + (14u + 12u * 15u + 11u) * 128u;
    } else {
        const uint32_t n = rx_max < 256u ? rx_max : 256u;
        w = (wait < T_CAP ? wait : T_CAP) + (14u + 12u * n + 11u) * 128u;
    }
    if (tx_nfc + 864u + w > 678000u) w = 678000u - tx_nfc - 864u;
    return w;
}

static void check_descriptor(const char *what, const uint8_t *wire, uint32_t n)
{
    const iso14b_reader_rf_diag_t *d = iso14b_reader_rf_last();
    CHECK(g_cmd_ok, "%s: the actions decode to SOF + characters + EOF + one terminator unit, CRC_B", what);
    CHECK(!wire || (g_cmd_n == n && memcmp(g_cmd, wire, n) == 0), "%s: the decoded frame is the one sent", what);
    CHECK(g_x.unit_nfc == 32u && g_x.tx_mod == RF_TX_MOD_ASK && g_x.rx_meter == RF_RX_METER_ENV &&
              g_x.rx_env_gap_cyc == RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC),
          "%s: unit %u mod %u meter %u gap %u", what, (unsigned)g_x.unit_nfc, g_x.tx_mod, g_x.rx_meter,
          (unsigned)g_x.rx_env_gap_cyc);
    CHECK(g_x.rx_delay_nfc == 864u && d->delay_nfc == 864u, "%s: rx_delay %u, want 864", what,
          (unsigned)g_x.rx_delay_nfc);
    CHECK(d->tx_nfc == g_nq * 32u, "%s: diag tx_nfc %u, units %u", what, (unsigned)d->tx_nfc, (unsigned)g_nq);
    const uint32_t ww = want_window(g_wait, g_rxmax, g_nq * 32u);
    CHECK(g_x.rx_window_nfc == ww && d->window_nfc == ww, "%s: window %u, want %u (wait %u rx_max %u)", what,
          (unsigned)g_x.rx_window_nfc, (unsigned)ww, (unsigned)g_wait, (unsigned)g_rxmax);
    CHECK(d->gap_eff_cyc == rf_capture_env_gap_eff_cycles(RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC)), "%s: G_eff", what);
    CHECK(g_x.rx_max == (ww ? ISO14B_RD_RX_WORDS : 0u), "%s: rx_max %u", what, (unsigned)g_x.rx_max);
    CHECK(d->rx_start_nfc == 32u * (864u / 32u), "%s: rx_start from the engine", what);
}

/* diag times after T_end (O-S4.3) vs the answer placement: first chip at TR0 (+ late) */
static void check_diag_times(const char *what, int32_t late)
{
    const iso14b_reader_rf_diag_t *d = iso14b_reader_rf_last();
    const int32_t t0 = (int32_t)ISO14B_PICC_TR0_NFC + late;
    const int32_t sof = t0 + (int32_t)(ISO14B_PICC_TR1_CHIPS * ISO14B_CHIP_NFC);
    const int32_t eof = t0 + (int32_t)((g_ans_chips - ISO14B_PICC_TAIL_CHIPS) * ISO14B_CHIP_NFC);
    CHECK(d->lock_nfc != 0u && (int32_t)d->lock_nfc >= t0 - 8 && (int32_t)d->lock_nfc < sof,
          "%s: lock %u after T_end, first chip %d", what, (unsigned)d->lock_nfc, (int)t0);
    CHECK((int32_t)d->sof_nfc >= sof - 16 && (int32_t)d->sof_nfc <= sof + 16, "%s: SOF %u, want %d", what,
          (unsigned)d->sof_nfc, (int)sof);
    CHECK((int32_t)d->eof_nfc >= eof - 32 && (int32_t)d->eof_nfc <= eof + 32, "%s: EOF end %u, want %d", what,
          (unsigned)d->eof_nfc, (int)eof);
}

static void t_flow(void)
{
    static const uint8_t slots[3][3] = { { 1, 0, 0 }, { 3, 2, 0 }, { 4, 1, 2 } };
    for (uint32_t nc = 1; nc <= 3; nc++) {
        reset();
        for (uint32_t i = 0; i < nc; i++) {
            iso14b_card_t c;
            generic(&c, (uint8_t)i);
            add_card(&c, air14b_seed_for_slot(&c, 2, slots[nc - 1][i], 100u * (i + 1u)), (int32_t)(i * 5u) - 4);
        }
        iso14b_found_t f[4];
        uint32_t n = 0, coll = 9;
        const uint32_t x0 = g_xfers;
        const rf_status_t st = iso14b_pcd_detect(&g_pcd, 0x00, 2, true, f, 4, &n, &coll);
        CHECK(st == RF_OK && n == nc && coll == 0, "detect %u cards: %s n %u coll %u", (unsigned)nc,
              rf_status_str(st), (unsigned)n, (unsigned)coll);
        CHECK(g_xfers - x0 == 4u, "WUPB + 3 Slot-MARKERs");
        check_descriptor("slot marker", NULL, 0);
        CHECK(g_wait == ISO14B_WAIT_ATQB, "ATQB wait");
        for (uint32_t k = 0; k < n; k++) {
            uint32_t m = 0;
            while (m < nc && memcmp(f[k].atqb.pupi, g_c[m].card.pupi, 4) != 0) m++;
            CHECK(m < nc && f[k].slot == slots[nc - 1][m], "card %u slot %u", (unsigned)m, (unsigned)f[k].slot);
        }
    }

    /* a single card: the diag of its ATQB */
    reset();
    iso14b_card_t c;
    generic(&c, 7);
    add_card(&c, 1u, 0);
    iso14b_found_t f[4];
    uint32_t n = 0, coll = 0;
    rf_status_t st = iso14b_pcd_detect(&g_pcd, 0x00, 0, false, f, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1, "REQB 1 card: %s", rf_status_str(st));
    check_descriptor("reqb", NULL, 0);
    check_diag_times("atqb", 0);
    const iso14b_reader_rf_diag_t *d = iso14b_reader_rf_last();
    CHECK(d->xfer == RF_OK && d->decode == RF_OK && d->len == 14u && !d->overflow && d->rx_words > 0u,
          "atqb diag: xfer %s decode %s len %u", rf_status_str(d->xfer), rf_status_str(d->decode), (unsigned)d->len);

    /* a late card (+300/fc): still inside the window, the diag follows it */
    reset();
    add_card(&c, 1u, 300);
    st = iso14b_pcd_detect(&g_pcd, 0x00, 0, true, f, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1, "late card: %s", rf_status_str(st));
    check_diag_times("late atqb", 300);

    /* a collision slot: two cards in slot 1 of 2, one in slot 2 */
    reset();
    for (uint32_t i = 0; i < 3; i++) {
        iso14b_card_t cc;
        generic(&cc, (uint8_t)(i + 3u));
        add_card(&cc, air14b_seed_for_slot(&cc, 1, i < 2u ? 1u : 2u, 40u * (i + 1u)), 0);
    }
    st = iso14b_pcd_detect(&g_pcd, 0x00, 1, true, f, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && coll == 1 && f[0].slot == 2 && memcmp(f[0].atqb.pupi, g_c[2].card.pupi, 4) == 0,
          "collision slot: %s n %u coll %u", rf_status_str(st), (unsigned)n, (unsigned)coll);

    /* CHINA_II: ATTRIB, the UID command, HLTB */
    static const uint8_t uid[ISO14B_CHINA2_UID_LEN] = { 0xF0, 0xE1, 0xD2, 0xC3, 0xB4, 0xA5, 0x96, 0x87 };
    reset();
    iso14b_card_t cn;
    iso14b_china2_card(&cn, uid);
    add_card(&cn, 5u, 0);
    st = iso14b_pcd_detect(&g_pcd, 0x00, 0, true, f, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && f[0].atqb.fwi == 8, "CHINA_II ATQB: %s", rf_status_str(st));
    uint8_t mc = 0xFF;
    st = iso14b_pcd_attrib(&g_pcd, &f[0].atqb, 0, &mc);
    CHECK(st == RF_OK && mc == 0 && g_c[0].picc.state == ISO14B_ST_ACTIVE, "ATTRIB: %s", rf_status_str(st));
    check_descriptor("attrib", NULL, 0);
    CHECK(g_wait == iso14b_fwt_nfc(8) && g_x.rx_window_nfc == want_window(iso14b_fwt_nfc(8), g_rxmax, g_nq * 32u),
          "ATTRIB: FWT(8) capped (window %u rx_max %u)", (unsigned)g_x.rx_window_nfc, (unsigned)g_rxmax);
#if defined(T_APP_CAP) && T_APP_CAP
    CHECK(g_nq * 32u + 864u + g_x.rx_window_nfc == 678000u, "app: FWT(8) 77 ms -> the window ends at the engine cap");
#else
    CHECK(g_x.rx_window_nfc == 135600u + (25u + 12u * g_rxmax) * 128u, "demo: FWT(8) capped at 10 ms");
#endif
    static const uint8_t get_uid[5] = { 0x00, 0x36, 0x00, 0x00, 0x08 };
    uint8_t rx[ISO14B_PCD_FSD];
    uint32_t rn = 0;
    st = iso14b_pcd_raw(&g_pcd, &f[0].atqb, get_uid, sizeof get_uid, rx, sizeof rx, &rn);
    CHECK(st == RF_OK && rn == 10u && memcmp(rx, uid, 8) == 0 && rx[8] == 0x90 && rx[9] == 0x00, "UID: %s n %u",
          rf_status_str(st), (unsigned)rn);
    check_descriptor("uid", NULL, 0);
    check_diag_times("uid", 0);
    st = iso14b_pcd_hltb(&g_pcd, &f[0].atqb);
    CHECK(st == RF_OK && g_c[0].picc.state == ISO14B_ST_HALT, "HLTB: %s", rf_status_str(st));
    st = iso14b_pcd_detect(&g_pcd, 0x00, 0, false, f, 4, &n, &coll);
    CHECK(st == RF_NORESP && n == 0 && g_last_st == RF_NORESP && iso14b_reader_rf_last()->rx_words == 0u,
          "REQB after HLTB: %s", rf_status_str(st));
}

static void t_window_and_status(void)
{
    const iso14b_reader_rf_diag_t *d = iso14b_reader_rf_last();
    uint8_t rx[300];
    uint32_t rn = 99;
    static const uint8_t cmd_data[3] = { 0x0A, 0x00, 0x33 };
    uint8_t cmd[5];
    CHECK(synth14b_frame(cmd_data, 3, 0, cmd, sizeof cmd) == 5u, "cmd");

    /* forced answer: OK with CRC included, decode from the mocked words */
    reset();
    for (uint32_t i = 0; i < 20u; i++) g_force_data[i] = (uint8_t)(0x30 + 7u * i);
    g_force_n = 20;
    rf_status_t st = iso14b_rf_xfer(NULL, cmd, 5, 5000u, rx, 64, &rn);
    CHECK(st == RF_OK && rn == 22u && memcmp(rx, g_force_data, 20) == 0, "forced 20 B: %s n %u", rf_status_str(st),
          (unsigned)rn);
    g_wait = 5000u;
    g_rxmax = 64u;
    check_descriptor("forced", cmd, 5);
    check_diag_times("forced", 0);
    /* a bad CRC is passed through (iso14b_pcd checks it) */
    g_force_crc_xor = 0x0101;
    st = iso14b_rf_xfer(NULL, cmd, 5, 5000u, rx, 64, &rn);
    CHECK(st == RF_OK && rn == 22u && synth14b_crc(rx, 20) != (uint16_t)(rx[20] | rx[21] << 8), "bad CRC kept: %s",
          rf_status_str(st));
    g_force_crc_xor = 0;
    /* decode overflow: rx_max 8 < 22 bytes -> RF_OVERFLOW, *rx_len = 8, the bytes kept */
    st = iso14b_rf_xfer(NULL, cmd, 5, 135600u, rx, 8, &rn);
    CHECK(st == RF_OVERFLOW && rn == 8u && memcmp(rx, g_force_data, 8) == 0 && d->decode == RF_OVERFLOW &&
              !d->overflow,
          "decode overflow: %s n %u", rf_status_str(st), (unsigned)rn);
    /* capture overflow: a 100-byte answer is more than ISO14B_RD_RX_WORDS words -> RF_OVERFLOW, *rx_len 0 */
    for (uint32_t i = 0; i < 100u; i++) g_force_data[i] = (uint8_t)(i * 37u + 1u);
    g_force_n = 100;
    rn = 99;
    st = iso14b_rf_xfer(NULL, cmd, 5, 1000u, rx, 128, &rn);
    printf("  capture overflow: %u words made, %u captured, decode %s (%u bytes)\n", (unsigned)g_words_made,
           (unsigned)d->rx_words, rf_status_str(d->decode), (unsigned)d->len);
    CHECK(st == RF_OVERFLOW && rn == 0u && d->overflow && d->rx_words == ISO14B_RD_RX_WORDS &&
              g_words_made > ISO14B_RD_RX_WORDS,
          "capture overflow: %s n %u words %u", rf_status_str(st), (unsigned)rn, (unsigned)d->rx_words);
    /* words but no subcarrier (a plain carrier): decode NORESP */
    reset();
    g_force_zero_chips = 600;
    st = iso14b_rf_xfer(NULL, cmd, 5, 5000u, rx, 64, &rn);
    CHECK(st == RF_NORESP && rn == 0u && d->rx_words > 0u && d->decode == RF_NORESP,
          "carrier only: %s words %u decode %s", rf_status_str(st), (unsigned)d->rx_words, rf_status_str(d->decode));
    /* a truncated answer (window too short for it): not RF_OK, *rx_len 0 */
    reset();
    g_force_n = 60;
    st = iso14b_rf_xfer(NULL, cmd, 5, 1u, rx, 4, &rn);
    CHECK(st != RF_OK && st != RF_OVERFLOW && rn == 0u && d->decode == st, "truncated: %s", rf_status_str(st));

    /* no card: no word -> NORESP (decode not run) */
    reset();
    st = iso14b_rf_xfer(NULL, cmd, 5, 5000u, rx, 64, &rn);
    CHECK(st == RF_NORESP && rn == 0u && d->rx_words == 0u && d->xfer == RF_OK && d->decode == RF_NORESP,
          "no card: %s", rf_status_str(st));
    /* engine statuses pass through, before anything else */
    g_force_n = 20;
    g_field = false;
    st = iso14b_rf_xfer(NULL, cmd, 5, 5000u, rx, 64, &rn);
    CHECK(st == RF_FIELD_OFF && rn == 0u && d->xfer == RF_FIELD_OFF, "field off: %s", rf_status_str(st));
    g_field = true;
    g_force = RF_TIMEOUT;
    st = iso14b_rf_xfer(NULL, cmd, 5, 5000u, rx, 64, &rn);
    CHECK(st == RF_TIMEOUT && rn == 0u, "timeout: %s", rf_status_str(st));
    g_force = RF_OK;
    g_zero_words = true;
    st = iso14b_rf_xfer(NULL, cmd, 5, 5000u, rx, 64, &rn);
    CHECK(st == RF_NORESP && rn == 0u && d->rx_words == 0u, "zero words: %s", rf_status_str(st));
    g_zero_words = false;

    /* argument errors: RF_PARAM, nothing sent */
    const uint32_t x0 = g_xfers;
    CHECK(iso14b_rf_xfer(NULL, NULL, 5, 0, rx, 64, &rn) == RF_PARAM, "NULL wire");
    CHECK(iso14b_rf_xfer(NULL, cmd, 5, 0, rx, 64, NULL) == RF_PARAM, "NULL rx_len");
    CHECK(iso14b_rf_xfer(NULL, cmd, 5, 0, NULL, 64, &rn) == RF_PARAM, "NULL rx with rx_max");
    CHECK(iso14b_rf_xfer(NULL, cmd, 0, 0, rx, 64, &rn) == RF_PARAM, "n 0");
    static uint8_t big[ISO14B_WIRE_MAX + 1u];
    CHECK(iso14b_rf_xfer(NULL, big, ISO14B_WIRE_MAX + 1u, 0, rx, 64, &rn) == RF_PARAM && rn == 0u, "n 257");
    CHECK(g_xfers == x0, "nothing sent on argument errors");
    CHECK(d->xfer == RF_PARAM && d->decode == RF_NORESP, "diag on RF_PARAM");

    /* window rule and clamp */
    reset();
    static const uint32_t waits[] = { 0u, 1u, 4096u, 70000u, 135600u, 135601u, 262144u, 524288u, 677000u, 4949000u };
    static const uint32_t rxm[] = { 0u, 16u, 64u, 256u, 300u };
    for (size_t i = 0; i < sizeof waits / sizeof waits[0]; i++)
        for (size_t j = 0; j < sizeof rxm / sizeof rxm[0]; j++) {
            g_wait = waits[i];
            g_rxmax = rxm[j];
            st = iso14b_rf_xfer(NULL, cmd, 5, waits[i], rx, rxm[j], &rn);
            CHECK(st == RF_NORESP, "window case: %s", rf_status_str(st));
            check_descriptor("window", cmd, 5);
            const uint32_t nb = rxm[j] < 256u ? rxm[j] : 256u;
            const uint32_t raw = waits[i] == 0u ? want_window(0u, 0u, 0u)
                                                : (waits[i] < T_CAP ? waits[i] : T_CAP) + (25u + 12u * nb) * 128u;
            CHECK(iso14b_rd_window_nfc(waits[i], rxm[j]) == raw, "pure window rule (before the clamp)");
        }
    /* FWI 7 (524288/fc = 38.7 ms, a common ISO-DEP 14B card): reaches the transport in the app (O-18) */
    g_wait = iso14b_fwt_nfc(7);
    g_rxmax = 16u;
    st = iso14b_rf_xfer(NULL, cmd, 5, iso14b_fwt_nfc(7), rx, 16u, &rn);
    check_descriptor("FWI 7", cmd, 5);
#if defined(T_APP_CAP) && T_APP_CAP
    CHECK(iso14b_fwt_nfc(7) == 524288u && g_x.rx_window_nfc == 524288u + (25u + 12u * 16u) * 128u,
          "app: FWI 7 waits the full 38.7 ms (window %u)", (unsigned)g_x.rx_window_nfc);
#else
    CHECK(g_x.rx_window_nfc == 135600u + (25u + 12u * 16u) * 128u, "demo: FWI 7 cut to 10 ms");
#endif
    /* the longest frame (256 bytes) with a long wait: clamped to the engine bound exactly */
    static uint8_t lf[ISO14B_WIRE_MAX];
    for (uint32_t i = 0; i < ISO14B_WIRE_MAX - 2u; i++) lf[i] = (uint8_t)(i * 13u + 5u);
    CHECK(synth14b_frame(lf, ISO14B_WIRE_MAX - 2u, 0, lf, sizeof lf) == ISO14B_WIRE_MAX, "long frame");
    g_wait = iso14b_fwt_nfc(14);
    g_rxmax = 256u;
    st = iso14b_rf_xfer(NULL, lf, ISO14B_WIRE_MAX, iso14b_fwt_nfc(14), rx, 256, &rn);
    CHECK(st == RF_NORESP, "long frame: %s", rf_status_str(st));
    check_descriptor("long frame", lf, ISO14B_WIRE_MAX);
    CHECK(d->tx_nfc + d->delay_nfc + d->window_nfc == RF_ENGINE_MAX_XFER_NFC && d->window_nfc < iso14b_rd_window_nfc(iso14b_fwt_nfc(14), 256u),
          "long frame: tx %u + delay %u + window %u == the engine bound", (unsigned)d->tx_nfc, (unsigned)d->delay_nfc,
          (unsigned)d->window_nfc);
    /* the pure clamp: TX + delay over the bound -> false, window untouched */
    uint32_t w = 1234u;
    CHECK(!iso14b_rd_clamp_window(677500u, 864u, 678000u, &w) && w == 1234u, "clamp refuses");
    CHECK(iso14b_rd_clamp_window(677000u, 864u, 678000u, &w) && w == 136u, "clamp to the room");
    CHECK(iso14b_rd_clamp_window(677136u, 864u, 678000u, &w) && w == 0u, "clamp to zero");
}

/* Arena (§3.5, review fix S1 finding 16): A/B/A -- a 2-card detect, another reader owner claims the arena
 * and scribbles all of it (0x5A), the same detect again: identical results (no reader keeps arena state
 * across calls). Then the refused claim: a session owner (sniff / FILE_PROGRAM) holds the arena -> RF_PARAM,
 * no engine transfer, rf_arena_conflicts() + 1; after the release the detect works again. */
static rf_status_t aba_run(iso14b_found_t *f, uint32_t *n)
{
    static const uint8_t slots[2] = { 3, 2 };
    reset();
    for (uint32_t i = 0; i < 2u; i++) {
        iso14b_card_t c;
        generic(&c, (uint8_t)i);
        add_card(&c, air14b_seed_for_slot(&c, 2, slots[i], 100u * (i + 1u)), (int32_t)(i * 5u) - 4);
    }
    memset(f, 0, 4u * sizeof *f);
    uint32_t coll = 9;
    *n = 0;
    const rf_status_t st = iso14b_pcd_detect(&g_pcd, 0x00, 2, true, f, 4, n, &coll);
    return st == RF_OK && coll != 0u ? RF_COLLISION : st;
}

/* The event array grows into the raw words after half capacity. Compare
 * with single-word conversion using a source that cannot be overwritten. */
static void t_arena_expand(void)
{
    const unsigned cap = ISO14B_RD_RX_WORDS;
    const unsigned sizes[] = {0, 1, cap/2, cap/2+1, cap-1, cap};
    CHECK(rf_arena_claim(RF_ARENA_B14), "14B owns the scratch buffer");
    for (unsigned k = 0; k < sizeof sizes / sizeof sizes[0]; ++k) {
        const unsigned n = sizes[k];
        iso14b_env_acc_t batch, ref;
        iso14b_env_acc_init(&batch, rf_capture_env_count_cycles(), rf_capture_env_offset_start(),
                           rf_capture_env_offset_end());
        ref = batch;
        for (unsigned i = 0; i < n; ++i) rf_arena.b14.rx[i] = (i+1u) * 0x9e3779b9u;
        iso14b_env_events(&batch, rf_arena.b14.rx, n, rf_arena.b14.ev);
        for (unsigned i = 0; i < n; ++i) {
            iso14b_env_ev_t expected;
            iso14b_env_acc_step(&ref, (i+1u) * 0x9e3779b9u, &expected);
            CHECK(rf_arena.b14.ev[i].t == expected.t && rf_arena.b14.ev[i].start == expected.start,
                  "in-place event %u of %u", i, n);
        }
        CHECK(batch.sum == ref.sum, "in-place sum after %u words", n);
    }
}

static void t_arena_aba(void)
{
    iso14b_found_t f1[4], f2[4];
    uint32_t n1 = 0, n2 = 0;
    const rf_status_t s1 = aba_run(f1, &n1);
    CHECK(rf_arena_owner() == RF_ARENA_B14, "14B owns the arena after a detect");
    CHECK(rf_arena_claim(RF_ARENA_FEL), "another reader takes the arena");
    memset(&rf_arena, 0x5A, sizeof rf_arena);
    const rf_status_t s2 = aba_run(f2, &n2);
    CHECK(s1 == RF_OK && s2 == s1 && n1 == 2u && n2 == n1 && memcmp(f1, f2, sizeof f1) == 0,
          "A/B/A: %s / %s n %u / %u", rf_status_str(s1), rf_status_str(s2), (unsigned)n1, (unsigned)n2);

    for (int k = 0; k < 2; k++) {
        const rf_arena_owner_t holder = k ? RF_ARENA_FLASH : RF_ARENA_SNIFF;
        CHECK(rf_arena_claim(holder), "session owner %d claims", (int)holder);
        const uint32_t x0 = g_xfers, c0 = rf_arena_conflicts();
        uint32_t n = 99;
        const rf_status_t st = aba_run(f2, &n);
        CHECK(st == RF_PARAM && g_xfers == x0 && rf_arena_conflicts() == c0 + 1u && rf_arena_owner() == holder,
              "refused claim (holder %d): %s xfers %u conflicts +%u", (int)holder, rf_status_str(st),
              (unsigned)(g_xfers - x0), (unsigned)(rf_arena_conflicts() - c0));
        rf_arena_release(holder);
        const rf_status_t s3 = aba_run(f2, &n2);
        CHECK(s3 == RF_OK && n2 == 2u && memcmp(f1, f2, sizeof f1) == 0, "after release: %s", rf_status_str(s3));
    }
}

/* M3-S7a (docs/m3-design.md §2.2 "binding decode <= 5 ms at ratio 10, measured in S7", §15.15): the captures
 * tools/m0sim/check_decode.py replays on the app ELF. Each call is the one rf_reader.c xfer_14b makes for the job
 * written with it (flags 0: the wire carries its CRC, EGT 0 -> iso14b_pcd_tx_t all 0, the explicit wait, rx_max
 * 128): the longest forced answer the capture holds without overflow (searched down from 100 bytes) and a
 * 100-byte answer that fills all ISO14B_RD_RX_WORDS (RF_OVERFLOW after a decode over the full buffer). Only the
 * default gap build writes them (the gap-5 variant's descriptor is not the app's). */
static void t_decode_capture(void)
{
#if ISO14B_ENV_GAP_NFC == 4
    const iso14b_reader_rf_diag_t *d = iso14b_reader_rf_last();
    static const uint8_t cmd_data[3] = { 0x0A, 0x00, 0x33 };
    static uint8_t cmd[5];
    CHECK(synth14b_frame(cmd_data, 3, 0, cmd, sizeof cmd) == 5u, "cmd");
    const iso14b_pcd_tx_t cfg = { 0u, 0u, 0u, 0u };
    uint8_t rx[300];
    uint32_t rn = 0;
    for (int ovf = 0; ovf < 2; ovf++) {
        reset();
        uint32_t n = 100u;   /* the mock encodes at most MAXCH chips: 100 bytes fit */
        for (uint32_t i = 0; i < 128u; i++) g_force_data[i] = (uint8_t)(i * 29u + 3u);
        const uint32_t wait = ovf ? 1000u : 5000u;
        rf_status_t st;
        for (;;) {
            g_force_n = n;
            st = iso14b_rf_xfer_ex(NULL, cmd, 5, wait, rx, 128, &rn, &cfg);
            if (ovf || st == RF_OK || n <= 8u) break;
            n--;
        }
        if (ovf) {
            CHECK(st == RF_OVERFLOW && rn == 0u && d->overflow && d->rx_words == ISO14B_RD_RX_WORDS,
                  "decode capture: overflow %s words %u", rf_status_str(st), (unsigned)d->rx_words);
        } else {
            CHECK(st == RF_OK && rn == n + 2u && !d->overflow && !memcmp(rx, g_force_data, n),
                  "decode capture: %u-byte answer %s", (unsigned)n, rf_status_str(st));
        }
        printf("  decode capture 14B %s: %u-byte answer, %u words, %s\n", ovf ? "overflow" : "longest", (unsigned)n,
               (unsigned)d->rx_words, rf_status_str(st));
        /* re-run armed (the search above made several transfers) */
        rd_cap_arm();
        const rf_status_t s2 = iso14b_rf_xfer_ex(NULL, cmd, 5, wait, rx, 128, &rn, &cfg);
        CHECK(s2 == st, "decode capture: rerun");
        const rd_cap_job_t j = { .proto = 0x05, .flags = 0, .tx = cmd, .tx_len = 5, .rx_max = 128, .wait_nfc = wait };
        CHECK(rd_cap_write(ovf ? "14b_overflow" : "14b", &j, (int32_t)s2, rn, rx, rn) >= 0, "decode capture written");
    }
    reset();
#endif
}

int main(void)
{
    const uint32_t g = RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC), ge = rf_capture_env_gap_eff_cycles(g);
    printf("  env gap: G %u clk, G_eff %u clk (ISO14B_ENV_GAP_NFC %u)\n", (unsigned)g, (unsigned)ge,
           (unsigned)ISO14B_ENV_GAP_NFC);
    CHECK(ISO14B_ENV_GAP_NFC == 4u || g != ge, "non-default gap build: G %u must differ from G_eff %u", (unsigned)g,
          (unsigned)ge);
    t_flow();
    t_window_and_status();
    t_arena_expand();
    t_arena_aba();
    t_decode_capture();
    printf("fwtest_iso14b_reader_rf (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
