// SPDX-License-Identifier: MIT
/* Host test (docs/m2c-felica-design.md §10, §13, slice S4): the REAL src/felica/felica_reader_rf.c
 * (+ felica_pcd, felica_codec, felica_card) against a mock rf_engine_reader_xfer that
 *  - validates the descriptor like the real engine (unit 32/fc, RF_TX_MOD_ASK, RF_RX_METER_ENV, the
 *    env gap range, last level 1, RF_ENGINE_MAX_XFER_NFC) and that the gap requested is
 *    RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC);
 *  - independently Manchester-decodes the action list (reader: 1 = (H,L), 0 = (L,H)), checks the
 *    6-byte preamble, B2 4D and the CRC (synthfelica_crc, bit-serial reference) and the terminating
 *    H half;
 *  - runs real felica_card images (felica_process), places each answer's first half at the §2.2
 *    instant after the COMMAND END (= the end of the actions - 32/fc): Polling SLOT0 + slot * SLOT
 *    (+ an optional per-test lateness), others MIN_TURN + a processing time; the capture enable is
 *    at 32 * floor(rx_delay / 32) after the end of the actions, its length 32 * ceil(window / 32);
 *  - synthesises rf_rx_env words (synthfelica_env_words, the meter formula of rf_rx_env.pio and the
 *    EFFECTIVE gap of the mock rf_capture_env_gap_eff_cycles, written here from the PIO's own
 *    RF_RX_ENV_GAP_* constants) into x->rx_buf, at most x->rx_max (overflow beyond).
 * Checked: rx_delay = rx_open - 32 (O-S4.1) and 0 below 32, the window cap, slots of 1..4 cards,
 * Read / Write through felica_pcd, the status precedence (engine status, no word -> NORESP,
 * overflow -> RF_OVERFLOW with the frames kept, no frame -> NORESP), per-frame CRC errors, the
 * 4096-word capture holding ~9 Polling answers (D-S4.1). run.sh builds it at both ratios, and once more
 * with FELICA_ENV_GAP_NFC = 5 (G != G_eff, review fix §15.5). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "felica_reader_rf.h"
#include "app/rf_arena.h"
#include "felica_card.h"
#include "felica_codec.h"
#include "felica_frame.h"
#include "felica_pcd.h"
#include "rf_engine.h"
#include "rf_ratio.h"
#include "hal/rf_capture.h"
#include "rf_rx_env_defs.h"
#include "synthfelica.h"
#include "rd_capture.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 40) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define CPF ((uint32_t)RF_SYS_PER_FC)
static uint8_t g_present_load_on;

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
#define MAXC 16
typedef struct {
    felica_card_t card;
    felica_session_t sess;
    uint8_t slot;
    int32_t late_nfc;   /* answer this much after its nominal instant */
} card_t;
static card_t g_c[MAXC];
static uint32_t g_nc;
static int g_corrupt_slot = -1;

/* ---- engine mock state ---- */
static bool g_field = true;
static rf_status_t g_force = RF_OK;
static bool g_zero_words;
static uint32_t g_xfers;
static rf_xfer_t g_x;                 /* last descriptor */
static uint32_t g_tx_halves;
static uint8_t g_cmd[FELICA_PKT_MAX]; /* last decoded command (LEN..data) */
static bool g_cmd_ok;
static uint32_t g_words_made, g_early;
static uint32_t g_ans_nfc[MAXC];      /* answer starts after the command end, per answering card */

static uint8_t s_h[2u * 8u * (FELICA_WIRE_MAX + 16u)];
static uint8_t s_th[MAXC][FELICA_PICC_HALVES_MAX];
static uint32_t s_hw[FELICA_PICC_WORDS_MAX];
static uint8_t s_resp[FELICA_RESP_MAX];
static uint32_t s_words[65536];

static bool decode_cmd(const uint8_t *h, uint32_t nh)
{
    if (nh < 2u || (nh - 1u) % 16u != 0u || h[nh - 1u] != 1u) return false;   /* bytes + terminating H */
    const uint32_t nb = (nh - 1u) / 16u;
    uint8_t b[FELICA_WIRE_MAX + 8u];
    if (nb > sizeof b) return false;
    for (uint32_t i = 0; i < nb; i++) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 8u; k++) {
            const uint8_t a = h[16u * i + 2u * k], c = h[16u * i + 2u * k + 1u];
            if (a == 1u && c == 0u) v = (v << 1) | 1u;
            else if (a == 0u && c == 1u) v <<= 1;
            else return false;
        }
        b[i] = (uint8_t)v;
    }
    for (uint32_t i = 0; i < FELICA_PREAMBLE_BYTES; i++)
        if (b[i] != 0u) return false;
    const uint8_t *p = b + FELICA_PREAMBLE_BYTES;
    if (p[0] != FELICA_SYNC0 || p[1] != FELICA_SYNC1) return false;
    const uint32_t len = p[2];
    if (len < 2u || FELICA_PREAMBLE_BYTES + 2u + len + 2u != nb) return false;
    const uint16_t crc = synthfelica_crc(p + 2, len);
    if (p[2u + len] != (uint8_t)(crc >> 8) || p[3u + len] != (uint8_t)crc) return false;
    memcpy(g_cmd, p + 2, len);
    return true;
}

rf_status_t rf_engine_reader_xfer(const rf_xfer_t *x, rf_xfer_result_t *r)
{
    g_xfers++;
    r->rx_count = 0;
    r->rx_start_nfc = 0;
    r->overflow = false;
    g_cmd_ok = false;
    g_words_made = g_early = 0;
    if (!x || !x->tx || !x->tx_len || (x->unit_nfc != 32u && x->unit_nfc != 16u)) return RF_PARAM;
    g_x = *x;
    if (x->tx_mod != RF_TX_MOD_ASK || x->rx_meter != RF_RX_METER_ENV) return RF_PARAM;
    if (x->rx_max && (x->rx_env_gap_cyc < RF_ENGINE_ENV_GAP_MIN_CYC || x->rx_env_gap_cyc > RF_ENGINE_ENV_GAP_MAX_CYC))
        return RF_PARAM;
    uint64_t total = (uint64_t)x->rx_delay_nfc + x->rx_window_nfc;
    for (uint32_t i = 0; i < x->tx_len; i++) {
        if (x->tx[i].ticks == 0u) return RF_PARAM;
        total += (uint64_t)x->tx[i].ticks * x->unit_nfc;
    }
    if (total > RF_ENGINE_MAX_XFER_NFC || x->tx[x->tx_len - 1u].level != 1u) return RF_PARAM;
    if (!g_field) return RF_FIELD_OFF;
    if (g_force != RF_OK) return g_force;
    const uint32_t nh = synthfelica_actions_halves(x->tx, x->tx_len, s_h, sizeof s_h);
    g_tx_halves = nh;
    g_cmd_ok = decode_cmd(s_h, nh);
    r->rx_start_nfc = 32u * (x->rx_delay_nfc / 32u);
    if (!g_cmd_ok || x->rx_max == 0u || x->rx_window_nfc == 0u) return RF_OK;
    if (g_zero_words) return RF_OK;

    /* the capture axis: enable at command end + half + rx_start, length 32 * ceil(window / 32) */
    const uint32_t en_nfc = x->unit_nfc + r->rx_start_nfc;
    const uint32_t cap_cyc = 32u * ((x->rx_window_nfc + 31u) / 32u) * CPF;
    const bool poll = g_cmd[1] == 0x00u;
    const uint8_t tsn = poll ? g_cmd[5] : 0u;
    synthfelica_burst_t b[MAXC];
    uint32_t nb = 0;
    for (uint32_t i = 0; i < g_nc; i++) {
        felica_init(&g_c[i].card);
        const uint8_t rl = felica_process(g_cmd, s_resp, &g_c[i].sess);
        (void)felica_take_events();
        if (rl == 0u) continue;
        const uint32_t slot = poll ? (uint32_t)g_c[i].slot % ((uint32_t)tsn + 1u) : 0u;
        const int64_t at = (int64_t)(poll ? FELICA_SLOT0_NFC + slot * FELICA_SLOT_NFC : FELICA_TAG_MIN_TURN_NFC + 300u) +
                           g_c[i].late_nfc;
        const uint32_t nhw = felica_picc_halves(s_resp, FELICA_PICC_PREAMBLE_BITS, s_hw, FELICA_PICC_WORDS_MAX);
        CHECK(nhw != 0u, "card answer encodes");
        synthfelica_unpack(s_hw, nhw, s_th[nb]);
        if (poll && (int)slot == g_corrupt_slot) {
            const uint32_t k = 2u * (FELICA_PICC_PREAMBLE_BITS + 16u + 8u * 4u + 1u);
            const uint8_t t = s_th[nb][k];
            s_th[nb][k] = s_th[nb][k + 1u];
            s_th[nb][k + 1u] = t;
        }
        const int64_t start = (at - (int64_t)en_nfc) * CPF;
        if (start < 0) { g_early++; continue; }
        if ((uint64_t)start >= cap_cyc) continue;
        g_ans_nfc[nb] = (uint32_t)at;
        b[nb].start_cyc = (uint32_t)start;
        b[nb].halves = s_th[nb];
        const uint32_t fit = (cap_cyc - (uint32_t)start) / (x->unit_nfc * CPF);
        b[nb].nhalves = nhw < fit ? nhw : fit;
        nb++;
    }
    /* sort by start (slots distinct in these tests: no overlap) */
    for (uint32_t i = 1; i < nb; i++)
        for (uint32_t j = i; j > 0 && b[j].start_cyc < b[j - 1].start_cyc; j--) {
            synthfelica_burst_t t = b[j]; b[j] = b[j - 1]; b[j - 1] = t;
        }
    synthfelica_env_cfg_t ec;
    synthfelica_env_defaults(&ec);
    ec.half_nfc = x->unit_nfc;
    ec.present_load_on = g_present_load_on;
    ec.gap_cyc = rf_capture_env_gap_eff_cycles(x->rx_env_gap_cyc);
    uint32_t endc = 0;
    const uint32_t nw = nb ? synthfelica_env_words(&ec, b, nb, s_words, 65536u, &endc, NULL) : 0u;
    g_words_made = nw;
    const uint32_t k = nw < x->rx_max ? nw : x->rx_max;
    memcpy(x->rx_buf, s_words, k * sizeof(uint32_t));
    r->rx_count = k;
    r->overflow = nw > x->rx_max;
    rd_cap_note(x, r);   /* M3-S7a decode-bench capture (armed by t_overflow only) */
    return RF_OK;
}

/* ---- transport wrapper: records the request felica_pcd made ---- */
static felica_pcd_req_t g_rq;
static rf_status_t g_last_st;
static rf_status_t wrap_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp, uint32_t max,
                             uint32_t *n)
{
    (void)ctx;
    g_rq = *rq;
    g_last_st = felica_reader_rf_pcd()->xfer(NULL, rq, resp, max, n);
    return g_last_st;
}
static const felica_pcd_t g_pcd = { wrap_xfer, NULL, rf_arena.fel.poll_resp };

static void reset(void)
{
    g_nc = 0;
    g_present_load_on = 0;
    g_corrupt_slot = -1;
    g_field = true;
    g_force = RF_OK;
    g_zero_words = false;
}

static void add_card(uint8_t id0, uint8_t slot, int32_t late)
{
    card_t *c = &g_c[g_nc++];
    memset(c, 0, sizeof *c);
    const uint8_t idm[8] = { id0, 0x2E, 0x10, 0x20, 0x30, 0x40, 0x50, (uint8_t)(0x60 + g_nc) };
    felica_defaults(&c->card, idm);
    c->card.flags &= (uint8_t)~FELICA_IMG_PROTECT;
    c->slot = slot;
    c->late_nfc = late;
}

static void check_descriptor(const char *what)
{
    const felica_reader_rf_diag_t *d = felica_reader_rf_last();
    CHECK(g_cmd_ok, "%s: the actions decode to preamble + B2 4D + packet + CRC + terminating H", what);
    CHECK(g_x.unit_nfc == 32u && g_x.tx_mod == RF_TX_MOD_ASK && g_x.rx_meter == RF_RX_METER_ENV &&
              g_x.rx_env_gap_cyc == RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC),
          "%s: unit %u mod %u meter %u gap %u", what, (unsigned)g_x.unit_nfc, g_x.tx_mod, g_x.rx_meter,
          g_x.rx_env_gap_cyc);
    const uint32_t want_delay = g_rq.rx_open_nfc > 32u ? g_rq.rx_open_nfc - 32u : 0u;
    CHECK(g_x.rx_delay_nfc == want_delay && d->delay_nfc == want_delay,
          "%s: rx_delay %u, want rx_open %u - 32 (O-S4.1)", what, (unsigned)g_x.rx_delay_nfc,
          (unsigned)g_rq.rx_open_nfc);
    CHECK(d->tx_nfc == g_tx_halves * FELICA_HALF_NFC, "%s: diag tx_nfc", what);
    CHECK(d->gap_eff_cyc == rf_capture_env_gap_eff_cycles(RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC)), "%s: G_eff", what);
    CHECK(g_x.rx_max == FELICA_RD_RX_WORDS, "%s: rx_max", what);
}

static void t_single(void)
{
    reset();
    add_card(0x01, 0, 0);
    felica_card_info_t ci[4];
    uint32_t n = 0, coll = 0;
    rf_status_t st = felica_pcd_poll(&g_pcd, 0xFFFF, 1, 0, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && coll == 0, "poll 1 card: %s n %u coll %u", rf_status_str(st), (unsigned)n,
          (unsigned)coll);
    check_descriptor("poll");
    CHECK(g_rq.polling == 1u && g_rq.rx_open_nfc == FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC, "poll request");
    CHECK(n != 1 || (memcmp(ci[0].idm, g_c[0].card.idm, 8) == 0 && ci[0].slot == 0 && ci[0].has_sc &&
                     ci[0].sc[0] == FELICA_SC_AIC_HI && ci[0].sc[1] == FELICA_SC_AIC_LO),
          "poll: IDm, slot 0, system code");
    const felica_reader_rf_diag_t *d = felica_reader_rf_last();
    /* first transition: the answer start +- a meter quantum (a few 1/fc) */
    const int32_t fe = (int32_t)d->first_nfc - (int32_t)g_ans_nfc[0];
    CHECK(d->frames == 1 && fe >= -8 && fe <= 72, "poll: first_nfc %u vs answer start %u", (unsigned)d->first_nfc,
          (unsigned)g_ans_nfc[0]);
    CHECK(d->rx_start_nfc == 32u * (d->delay_nfc / 32u), "rx_start from the engine");

    uint8_t out[32], sf1 = 0xFF, sf2 = 0xFF;
    const uint8_t b82[1] = { FELICA_BLK_ID };
    st = felica_pcd_read(&g_pcd, &ci[0], 0x000B, b82, 1, out, &sf1, &sf2);
    CHECK(st == RF_OK && sf1 == 0 && sf2 == 0 && memcmp(out, g_c[0].card.idm, 8) == 0, "read 82: %s",
          rf_status_str(st));
    check_descriptor("read");
    CHECK(g_rq.polling == 0u, "read: not polling");
    const uint8_t data[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
    st = felica_pcd_write(&g_pcd, &ci[0], 0x0009, 3, data, &sf1, &sf2);
    CHECK(st == RF_OK && sf1 == 0 && memcmp(g_c[0].card.block[3], data, 16) == 0, "write 03: %s",
          rf_status_str(st));
    const uint8_t b3[1] = { 3 };
    st = felica_pcd_read(&g_pcd, &ci[0], 0x0009, b3, 1, out, NULL, NULL);
    CHECK(st == RF_OK && memcmp(out, data, 16) == 0, "read back 03: %s", rf_status_str(st));

    /* no card: words? none -> NORESP */
    reset();
    st = felica_pcd_poll(&g_pcd, 0xFFFF, 0, 0, ci, 4, &n, &coll);
    CHECK(st == RF_NORESP && n == 0 && g_last_st == RF_NORESP, "no card: %s", rf_status_str(st));
}

static void t_multi(void)
{
    static const uint8_t slots[4] = { 0, 1, 3, 2 };
    for (uint32_t nc = 2; nc <= 4; nc++) {
        reset();
        for (uint32_t i = 0; i < nc; i++)
            add_card((uint8_t)(0x01 + i), slots[i], (int32_t)(i * 7u) - 8);   /* -8..+13/fc off nominal */
        felica_card_info_t ci[8];
        uint32_t n = 0, coll = 0;
        const rf_status_t st = felica_pcd_poll(&g_pcd, 0xFFFF, 0, 3, ci, 8, &n, &coll);
        CHECK(st == RF_OK && n == nc && coll == 0, "poll %u cards: %s n %u coll %u", (unsigned)nc, rf_status_str(st),
              (unsigned)n, (unsigned)coll);
        uint32_t seen = 0;
        for (uint32_t k = 0; k < n; k++)
            for (uint32_t i = 0; i < nc; i++)
                if (memcmp(ci[k].idm, g_c[i].card.idm, 8) == 0) {
                    CHECK(ci[k].slot == g_c[i].slot, "card %u in slot %u, want %u", (unsigned)i, ci[k].slot,
                          g_c[i].slot);
                    seen |= 1u << i;
                }
        CHECK(seen == (1u << nc) - 1u, "every card found (%x)", (unsigned)seen);
        check_descriptor("poll multi");
    }

    /* a CRC error in slot 1: the entry stays, with st RF_CRCERR (felica_pcd counts a collision) */
    reset();
    add_card(0x01, 0, 0);
    add_card(0x02, 1, 0);
    g_corrupt_slot = 1;
    felica_card_info_t ci[4];
    uint32_t n = 0, coll = 0;
    felica_pcd_resp_t resp[4];
    uint32_t nr = 0;
    static uint8_t poll[6] = { 6, 0x00, 0xFF, 0xFF, 0x00, 0x01 };
    const felica_pcd_req_t rq = { poll, FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC,
                                  FELICA_RD_EARLY_NFC + 2u * FELICA_SLOT_NFC + FELICA_RD_TAIL_NFC, 1, false };
    g_rq = rq;
    rf_status_t st = felica_rf_xfer(NULL, &rq, resp, 4, &nr);
    CHECK(st == RF_OK && nr == 2 && resp[0].st == RF_OK && resp[0].slot == 0 && resp[1].st == RF_CRCERR &&
              resp[1].slot == 1 && resp[1].len == 0,
          "crc slot: %s n %u st %s/%s", rf_status_str(st), (unsigned)nr, rf_status_str(resp[0].st),
          nr > 1 ? rf_status_str(resp[1].st) : "-");
    st = felica_pcd_poll(&g_pcd, 0xFFFF, 0, 1, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && coll == 1, "crc slot via felica_pcd: %s n %u coll %u", rf_status_str(st),
          (unsigned)n, (unsigned)coll);
}

static void t_424(void)
{
    const uint8_t poll[] = { 6, 0x00, 0xFF, 0xFF, 0x00, 0x03 };
    const felica_pcd_req_t rq = {
        .pkt = poll, .rx_open_nfc = FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC,
        .rx_window_nfc = FELICA_RD_EARLY_NFC + 4u * FELICA_SLOT_NFC + FELICA_RD_TAIL_NFC,
        .polling = 1, .rate424 = true,
    };
    for (unsigned polarity = 0; polarity <= 1; ++polarity) {
        reset();
        g_present_load_on = (uint8_t)polarity;
        add_card(0x01, 0, 0);
        add_card(0x02, 1, 0);
        add_card(0x03, 3, 25);
        g_corrupt_slot = 1;
        felica_pcd_resp_t r[4];
        uint32_t n;
        const rf_status_t st = felica_rf_xfer(NULL, &rq, r, 4, &n);
        const felica_reader_rf_diag_t *d = felica_reader_rf_last();
        CHECK(g_cmd_ok && !memcmp(g_cmd, poll, sizeof poll) && g_x.unit_nfc == 16u &&
                  d->tx_nfc == g_tx_halves * 16u && g_x.rx_delay_nfc == rq.rx_open_nfc - 16u &&
                  d->rx_start_nfc == (g_x.rx_delay_nfc & ~31u), "424 ASK TX and capture grid");
        CHECK(st == RF_OK && n == 3 && r[0].st == RF_OK && r[0].slot == 0 && r[0].len == 18 &&
                  !memcmp(r[0].pkt + 2, g_c[0].card.idm, 8) &&
                  r[1].st == RF_CRCERR && r[1].slot == 1 && r[1].len == 0 &&
                  r[2].st == RF_OK && r[2].slot == 3 && !memcmp(r[2].pkt + 2, g_c[2].card.idm, 8),
              "424 kbit/s slots, CRC and polarity %u: %s n=%u", polarity, rf_status_str(st), (unsigned)n);
    }
}

static void t_window_and_status(void)
{
    reset();
    add_card(0x01, 0, 0);
    static uint8_t poll[6] = { 6, 0x00, 0xFF, 0xFF, 0x00, 0x00 };
    felica_pcd_resp_t resp[16];
    uint32_t n = 99;
    const felica_reader_rf_diag_t *d = felica_reader_rf_last();

    /* window cap: TX + delay + window <= RF_ENGINE_MAX_XFER_NFC */
    felica_pcd_req_t rq = { poll, FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC, 0xFFFFFFFFu, 1, false };
    g_rq = rq;
    rf_status_t st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_OK && n == 1, "capped window: %s n %u", rf_status_str(st), (unsigned)n);
    CHECK(d->window_nfc == RF_ENGINE_MAX_XFER_NFC - d->tx_nfc - d->delay_nfc &&
              g_x.rx_window_nfc == d->window_nfc,
          "window capped to %u (tx %u delay %u)", (unsigned)d->window_nfc, (unsigned)d->tx_nfc, (unsigned)d->delay_nfc);
    /* rx_open below one half: delay 0 */
    rq.rx_open_nfc = 20u;
    rq.rx_window_nfc = 40000u;
    g_rq = rq;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(g_x.rx_delay_nfc == 0u && d->delay_nfc == 0u && st == RF_OK && n == 1, "rx_open 20: delay %u, %s",
          (unsigned)g_x.rx_delay_nfc, rf_status_str(st));
    /* rx_open not a multiple of 32: the engine floors, the slot still right */
    rq.rx_open_nfc = FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC + 45u;
    g_rq = rq;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_OK && n == 1 && resp[0].slot == 0 && d->rx_start_nfc == 32u * (d->delay_nfc / 32u),
          "rx_open +45: %s slot %u", rf_status_str(st), resp[0].slot);
    /* TX + delay beyond the engine bound: RF_PARAM before anything is sent */
    const uint32_t x0 = g_xfers;
    rq.rx_open_nfc = RF_ENGINE_MAX_XFER_NFC;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_PARAM && n == 0 && g_xfers == x0, "delay too long: %s", rf_status_str(st));
    /* argument errors */
    rq.rx_open_nfc = 1000u;
    CHECK(felica_rf_xfer(NULL, NULL, resp, 16, &n) == RF_PARAM, "NULL rq");
    CHECK(felica_rf_xfer(NULL, &rq, NULL, 16, &n) == RF_PARAM, "NULL resp with max");
    CHECK(felica_rf_xfer(NULL, &rq, resp, 16, NULL) == RF_PARAM, "NULL n");
    static uint8_t bad[1] = { 1 };
    const felica_pcd_req_t rb = { bad, 1000u, 1000u, 0, false };
    CHECK(felica_rf_xfer(NULL, &rb, resp, 16, &n) == RF_PARAM && g_xfers == x0, "LEN 1 packet refused");
    /* engine statuses pass through */
    rq.rx_open_nfc = FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC;
    rq.rx_window_nfc = 40000u;
    g_field = false;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_FIELD_OFF && n == 0 && d->xfer == RF_FIELD_OFF, "field off: %s", rf_status_str(st));
    g_field = true;
    g_force = RF_TIMEOUT;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_TIMEOUT && n == 0, "timeout: %s", rf_status_str(st));
    g_force = RF_OK;
    /* no word captured -> NORESP */
    g_zero_words = true;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_NORESP && n == 0 && d->rx_words == 0, "no words: %s", rf_status_str(st));
    g_zero_words = false;
    /* window 0: TX only (rx_max 0), NORESP */
    rq.rx_window_nfc = 0;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_NORESP && n == 0 && g_x.rx_max == 0u, "window 0: %s rx_max %u", rf_status_str(st),
          (unsigned)g_x.rx_max);
    /* the card answers before the capture opens (rx_open past the slot): nothing seen */
    rq.rx_open_nfc = FELICA_SLOT0_NFC + 3000u;
    rq.rx_window_nfc = 10000u;
    st = felica_rf_xfer(NULL, &rq, resp, 16, &n);
    CHECK(st == RF_NORESP && n == 0 && g_early == 1, "capture opens after the answer: %s early %u",
          rf_status_str(st), (unsigned)g_early);
}

static void t_overflow(void)
{
    /* 16 cards in 16 slots: more words than FELICA_RD_RX_WORDS [D-S4.1] -> RF_OVERFLOW, frames kept */
    reset();
    for (uint32_t i = 0; i < 16; i++)
        add_card((uint8_t)(0x01 + (i & 7u)), (uint8_t)i, 0);
    static uint8_t poll[6] = { 6, 0x00, 0xFF, 0xFF, 0x00, 0x0F };
    const felica_pcd_req_t rq = { poll, FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC,
                                  FELICA_RD_EARLY_NFC + 16u * FELICA_SLOT_NFC + FELICA_RD_TAIL_NFC, 1, false };
    g_rq = rq;
    felica_pcd_resp_t resp[FELICA_PCD_MAX_SLOTS];
    uint32_t n = 0;
    rd_cap_arm();
    const rf_status_t st = felica_rf_xfer(NULL, &rq, resp, FELICA_PCD_MAX_SLOTS, &n);
    const felica_reader_rf_diag_t *d = felica_reader_rf_last();
#if FELICA_ENV_GAP_NFC == 4
    /* M3-S7a (docs/m3-design.md §2.2, §15.15): the decode-bench capture tools/m0sim/check_decode.py replays on the
     * app ELF -- this call is the one rf_reader.c xfer_felica makes for a Polling job with TxCrcEn and TSN 15
     * (flags RF_XF_TX_CRC, slot 15): the full FELICA_RD_RX_WORDS buffer decoded, RF_OVERFLOW, rx_len 0. Only the
     * default gap build writes it (the gap-5 variant's descriptor is not the app's). */
    {
        const rd_cap_job_t j = { .proto = 0x09, .flags = 0x01, .slot = 15, .tx = poll, .tx_len = 6, .rx_max = 64 };
        CHECK(rd_cap_write("felica_overflow", &j, (int32_t)st, 0u, NULL, 0u) >= 0, "decode capture written");
    }
#else
    g_rdcap.armed = 0;   /* the gap-5 variant: disarm, write nothing */
#endif
    uint32_t ok = 0;
    for (uint32_t k = 0; k < n; k++) {
        if (resp[k].st == RF_OK) {
            CHECK(resp[k].slot == ok, "overflow: frame %u in slot %u", (unsigned)k, resp[k].slot);
            ok++;
        }
    }
    printf("  overflow: %u words made, %u captured, %u frames (%u OK) from 16 Polling answers\n",
           (unsigned)g_words_made, (unsigned)d->rx_words, (unsigned)n, (unsigned)ok);
    CHECK(st == RF_OVERFLOW && d->overflow && d->rx_words == FELICA_RD_RX_WORDS, "16 answers: %s", rf_status_str(st));
    CHECK(ok >= 8u && ok < 16u, "D-S4.1: about 9 answers fit (%u)", (unsigned)ok);
    CHECK(g_words_made > FELICA_RD_RX_WORDS, "more words than the buffer");
}

/* Arena (§3.5, review fix S1 finding 16): A/B/A -- a poll + read, another reader owner claims the arena and
 * scribbles all of it (0x5A), the same poll + read again: identical results (no reader keeps arena state across
 * calls). Then the refused claim: a session owner (sniff / FILE_PROGRAM) holds the arena -> RF_PARAM, no engine
 * transfer, rf_arena_conflicts() + 1; after the release the poll works again. */
static rf_status_t aba_run(felica_card_info_t *ci, uint32_t *n, uint8_t out[16])
{
    reset();
    add_card(0x01, 0, 0);
    uint32_t coll = 0;
    rf_status_t st = felica_pcd_poll(&g_pcd, 0xFFFF, 1, 0, ci, 4, n, &coll);
    memset(out, 0, 16);
    if (st == RF_OK && *n == 1u) {
        const uint8_t b82[1] = { FELICA_BLK_ID };
        uint8_t sf1 = 0xFF, sf2 = 0xFF;
        st = felica_pcd_read(&g_pcd, &ci[0], 0x000B, b82, 1, out, &sf1, &sf2);
        if (st == RF_OK && (sf1 != 0u || sf2 != 0u)) st = RF_NAK;
    }
    return st;
}

static void t_arena_aba(void)
{
    felica_card_info_t c1[4], c2[4];
    uint32_t n1 = 0, n2 = 0;
    uint8_t o1[16], o2[16];
    memset(c1, 0, sizeof c1);
    memset(c2, 0, sizeof c2);
    const rf_status_t s1 = aba_run(c1, &n1, o1);
    CHECK(rf_arena_owner() == RF_ARENA_FEL, "FeliCa owns the arena after a poll");
    CHECK(rf_arena_claim(RF_ARENA_B14), "another reader takes the arena");
    memset(&rf_arena, 0x5A, sizeof rf_arena);
    const rf_status_t s2 = aba_run(c2, &n2, o2);
    CHECK(s1 == RF_OK && s2 == s1 && n1 == 1u && n2 == n1 && memcmp(c1, c2, sizeof c1) == 0 &&
              memcmp(o1, o2, sizeof o1) == 0,
          "A/B/A: %s / %s n %u / %u", rf_status_str(s1), rf_status_str(s2), (unsigned)n1, (unsigned)n2);

    for (int k = 0; k < 2; k++) {
        const rf_arena_owner_t holder = k ? RF_ARENA_FLASH : RF_ARENA_SNIFF;
        CHECK(rf_arena_claim(holder), "session owner %d claims", (int)holder);
        reset();
        add_card(0x01, 0, 0);
        const uint32_t x0 = g_xfers, c0 = rf_arena_conflicts();
        felica_card_info_t ci[4];
        uint32_t n = 99, coll = 0;
        const rf_status_t st = felica_pcd_poll(&g_pcd, 0xFFFF, 1, 0, ci, 4, &n, &coll);
        CHECK(st == RF_PARAM && g_xfers == x0 && rf_arena_conflicts() == c0 + 1u && rf_arena_owner() == holder,
              "refused claim (holder %d): %s xfers %u conflicts +%u", (int)holder, rf_status_str(st),
              (unsigned)(g_xfers - x0), (unsigned)(rf_arena_conflicts() - c0));
        rf_arena_release(holder);
        const rf_status_t s3 = aba_run(c2, &n2, o2);
        CHECK(s3 == RF_OK && n2 == 1u && memcmp(c1, c2, sizeof c1) == 0, "after release: %s", rf_status_str(s3));
    }
}

int main(void)
{
    /* run.sh also builds this test with -DFELICA_ENV_GAP_NFC=5 (review fix, §15.5): there the requested
     * gap G (125 | 50 clk) is not a meter step, G_eff (124 | 48) differs from it, so the descriptor /
     * diag checks (G to the engine, G_eff to the decoder) fail if the two are swapped. At the default
     * 4/fc G == G_eff at both ratios and a swap would be invisible. */
    const uint32_t g = RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC), ge = rf_capture_env_gap_eff_cycles(g);
    printf("  env gap: G %u clk, G_eff %u clk (FELICA_ENV_GAP_NFC %u)\n", (unsigned)g, (unsigned)ge,
           (unsigned)FELICA_ENV_GAP_NFC);
    CHECK(FELICA_ENV_GAP_NFC == 4u || g != ge, "non-default gap build: G %u must differ from G_eff %u", (unsigned)g,
          (unsigned)ge);
    t_single();
    t_multi();
    t_424();
    t_window_and_status();
    t_overflow();
    t_arena_aba();
    printf("fwtest_felica_reader_rf (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
