// SPDX-License-Identifier: MIT
/* Host test (docs/m2c-iso15693-design.md §10, §13 S4): the REAL src/iso15693/iso15693_reader_rf.c (+ the real
 * iso15693 codec, frame, cmd, vcd, vicc and generic card) against a mock rf_engine_reader_xfer that
 *  - validates the descriptor like the real engine (unit 32/fc, every action > 0 units, last level 1,
 *    TX + delay + window <= RF_ENGINE_MAX_XFER_NFC, the env gap range) and requires what §10 asks of the
 *    15693 binding: RF_TX_MOD_OOK, RF_RX_METER_ENV, gap RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC), the full
 *    ISO15693_RD_RX_WORDS arena on a waiting xfer and rx_delay = rx_window = rx_max = 0 on a TX-only one;
 *  - independently decodes the actions (synth15693_actions_pauses): 1-of-4 frames (SOF falls 0 / 640, symbol
 *    j at 1024 + 1024 j, pause at + 256 v + 128, EOF at + 256, every pause ISO15693_PCD_PAUSE_Q units) with
 *    the bit-serial CRC (synth15693_crc), or a lone EOF (one pause after ISO15693_PCD_EOF_LEAD_Q units of
 *    carrier); T_end = the EOF pause's rise;
 *  - runs real iso15693_vicc cards (generic personality) on the decoded frame (CRC checked, prepare,
 *    commit(sent) for every frame, as the §11 engine does), or a forced answer, encodes each high-rate answer
 *    with the REFERENCE chip encoder (synth15693_vicc_ref) and places its first chip at T_end + t1 (4352/fc)
 *    + a per-card lateness on the capture axis (enable = the end of the actions + 32 floor(rx_delay / 32),
 *    length 32 ceil(window / 32), chips past the end cut); same-instant answers sum their load (collision);
 *  - synthesises the reader env words (synth15693_rd_words: the rf_rx_env.pio formula, both comparator
 *    polarities) into x->rx_buf, at most min(x->rx_max, a test cap) (overflow beyond).
 * Checked: capture opens at T_end + 4192/fc at both pause widths, the window per wait kind (T1: 4384 - 4192 +
 * 4096 (min(rx_max, 56) + 1) + 128; WRITE: 271232 - 4192 + ...) and the rx_max clamp, lone-EOF xfers,
 * TX-only xfers (stay quiet: RF_OK, *rx_len 0, nothing captured), the WRITE window clamped to the engine
 * bound (iso15693_rd_window_fit, >= 4-byte answer; an iso15693_vcd_raw Write Multiple) [R-2], argument
 * errors, the status precedence (engine status, no word -> RF_NORESP, capture full -> RF_OVERFLOW with
 * *rx_len 0, the decode status; CRC passed through), the diag (O-S4.3 times after T_end), the field guard,
 * and the full iso15693_vcd flow (1..3 cards, a collision slot split by a mask, sysinfo, chunked read, write
 * option 0 / 1 with the 20 ms delay, lock, stay quiet / select / reset to ready) through
 * iso15693_reader_rf_vcd(). run.sh builds both pause widths at both ratios. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso15693_cmd.h"
#include "iso15693_codec.h"
#include "iso15693_frame.h"
#include "iso15693_generic.h"
#include "iso15693_reader_rf.h"
#include "app/rf_arena.h"
#include "iso15693_vcd.h"
#include "iso15693_vicc.h"
#include "rf_engine.h"
#include "rf_ratio.h"
#include "hal/rf_capture.h"
#include "hal/rf_carrier.h"
#include "rf_rx_env_defs.h"
#include "synth15693.h"
#include "rd_capture.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 40) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define CPF ((uint32_t)RF_SYS_PER_FC)

/* ---- capture / carrier / timer mocks ---- */
uint32_t rf_capture_env_count_cycles(void) { return RF_RX_ENV_COUNT_CYCLES; }
uint32_t rf_capture_env_offset_start(void) { return RF_RX_ENV_OFFSET_START; }
uint32_t rf_capture_env_offset_end(void) { return RF_RX_ENV_OFFSET_END; }

static bool g_field = true, g_field_ok = true;
static uint32_t g_field_ons, g_waits, g_last_wait, g_wait_sum;
void rf_field_on(void) { g_field_ons++; g_field = g_field_ok; }
bool rf_field_is_on(void) { return g_field; }
void busy_wait_us_32(uint32_t us) { g_waits++; g_last_wait = us; g_wait_sum += us; }

/* ---- cards ---- */
#define MAXC 4
typedef struct {
    iso15693_card_t card;
    uint8_t mem[ISO15693_GENERIC_MEM];
    iso15693_vicc_t v;
    bool present;
    int32_t late_nfc;          /* answer this much after t1 */
} card_t;
static card_t g_c[MAXC];

/* forced answer (instead of the cards): wire bytes before the CRC, CRC xor */
static uint8_t g_force_data[64];
static uint32_t g_force_n;
static uint16_t g_force_crc_xor;
static int32_t g_force_late_nfc;

/* ---- engine mock state ---- */
static rf_status_t g_force = RF_OK;
static bool g_zero_words;
static uint32_t g_cap_words = UINT32_MAX;   /* a smaller capture buffer (overflow) */
static uint8_t g_pol;                      /* comparator polarity: present_load_on */
static uint32_t g_xfers;
static rf_xfer_t g_x;                      /* last descriptor */
static uint32_t g_tx_total, g_tend;        /* action length, T_end (EOF rise) from the action start, 1/fc */
static uint8_t g_cmd[ISO15693_WIRE_MAX];
static uint32_t g_cmd_n;
static bool g_cmd_ok, g_crc_ok, g_eof_only;
static uint32_t g_answers, g_low_answers, g_early, g_cut, g_words_made;
static uint32_t g_ans_start_nfc;           /* first answer's first chip after T_end */
static uint32_t g_ans_len;                 /* first answer's wire bytes (CRC included) */

#define MAXP 1200u
#define MAXCH 20000u
static uint32_t s_fl[MAXP], s_wd[MAXP];
static uint8_t s_ch[MAXC][MAXCH];
static uint8_t s_ans[MAXC][ISO15693_VICC_WIRE_MAX + 2u];
static uint32_t s_words[65536];

/* 1-of-4 frame or lone EOF from the pauses (independent of the encoder) */
static bool decode_cmd(uint32_t np, uint32_t total)
{
    const uint32_t pw = ISO15693_PCD_PAUSE_Q * 32u;
    g_cmd_n = 0;
    g_eof_only = false;
    g_crc_ok = false;
    for (uint32_t i = 0; i < np; i++)
        if (s_wd[i] != pw) return false;
    if (np == 1u) {
        /* lone EOF: carrier lead, one pause, the terminator */
        if (s_fl[0] != ISO15693_PCD_EOF_LEAD_Q * 32u) return false;
        g_eof_only = true;
        g_tend = s_fl[0] + pw;
        return total == g_tend + 128u + (128u - pw);
    }
    if (np < 3u || s_fl[0] != 0u || s_fl[1] != 640u) return false;
    uint32_t j = 0, n = 0;
    uint8_t cur = 0;
    for (uint32_t i = 2; i < np; i++, j++) {
        const uint32_t org = 1024u + 1024u * j;
        if (s_fl[i] < org) return false;
        const uint32_t off = s_fl[i] - org;
        if (i == np - 1u) {
            if (off != 256u || (j & 3u) != 0u) return false;   /* EOF after whole bytes */
            g_tend = s_fl[i] + pw;
            break;
        }
        if (off < 128u || (off - 128u) % 256u != 0u || (off - 128u) / 256u > 3u) return false;
        cur |= (uint8_t)(((off - 128u) / 256u) << (2u * (j & 3u)));
        if ((j & 3u) == 3u) {
            if (n >= sizeof g_cmd) return false;
            g_cmd[n++] = cur;
            cur = 0;
        }
    }
    if (total != g_tend + 128u + (128u - pw) || n < 3u) return false;
    const uint16_t crc = synth15693_crc(g_cmd, n - 2u);
    g_crc_ok = g_cmd[n - 2u] == (uint8_t)crc && g_cmd[n - 1u] == (uint8_t)(crc >> 8);
    g_cmd_n = n;
    return true;
}

/* reference wire (CRC by the bit-serial model) -> reference chips */
static uint32_t ref_chips(const uint8_t *data, uint32_t n, uint16_t crc_xor, uint8_t *wire, uint8_t *chips)
{
    const uint32_t wn = synth15693_frame(data, n, crc_xor, wire, ISO15693_VICC_WIRE_MAX + 2u);
    CHECK(wn == n + 2u, "answer frame");
    const uint32_t nc = synth15693_vicc_ref(wire, wn, 0, ISO15693_VICC_TAIL_CHIPS, chips, MAXCH);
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
    g_answers = g_low_answers = g_early = g_cut = g_words_made = 0;
    g_ans_start_nfc = g_ans_len = 0;
    if (!x || !x->tx || !x->tx_len || x->unit_nfc != 32u) return RF_PARAM;
    g_x = *x;
    if (x->tx_mod > 1u || x->rx_meter > 1u) return RF_PARAM;
    if (x->rx_meter == RF_RX_METER_ENV && x->rx_max &&
        (x->rx_env_gap_cyc < RF_ENGINE_ENV_GAP_MIN_CYC || x->rx_env_gap_cyc > RF_ENGINE_ENV_GAP_MAX_CYC))
        return RF_PARAM;
    uint64_t total = (uint64_t)x->rx_delay_nfc + x->rx_window_nfc;
    for (uint32_t i = 0; i < x->tx_len; i++) {
        if (x->tx[i].ticks == 0u) return RF_PARAM;
        total += (uint64_t)x->tx[i].ticks * 32u;
    }
    if (total > RF_ENGINE_MAX_XFER_NFC || x->tx[x->tx_len - 1u].level != 1u) return RF_PARAM;
    /* §10 requirements of the 15693 binding */
    CHECK(x->tx_mod == RF_TX_MOD_OOK && x->rx_meter == RF_RX_METER_ENV, "OOK + ENV descriptor");
    CHECK(x->rx_env_gap_cyc == RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC), "env gap %u", (unsigned)x->rx_env_gap_cyc);
    CHECK(x->rx_max == 0u || (x->rx_max == ISO15693_RD_RX_WORDS && x->rx_buf != NULL), "RX arena");
    CHECK(x->rx_max != 0u || (x->rx_delay_nfc == 0u && x->rx_window_nfc == 0u), "TX only: no delay / window");
    if (!g_field) return RF_FIELD_OFF;
    if (g_force != RF_OK) return g_force;

    uint32_t tot = 0;
    const uint32_t np = synth15693_actions_pauses(x->tx, x->tx_len, s_fl, s_wd, MAXP, &tot);
    g_tx_total = tot;
    g_cmd_ok = np != 0u && decode_cmd(np, tot);
    CHECK(g_cmd_ok, "the actions decode as a 1-of-4 frame or a lone EOF (%u pauses)", (unsigned)np);
    r->rx_start_nfc = 32u * (x->rx_delay_nfc / 32u);
    if (!g_cmd_ok || (!g_eof_only && !g_crc_ok)) return RF_OK;   /* a bad CRC: no VICC answers */

    /* the cards (or the forced answer): commit for every frame, as the §11 engine */
    synth15693_src_t src[MAXC];
    uint32_t na = 0;
    int64_t at[MAXC];   /* first chip, 1/fc after the action start */
    if (g_force_n) {
        const uint32_t nc = ref_chips(g_force_data, g_force_n, g_force_crc_xor, s_ans[0], s_ch[0]);
        src[0].chips = s_ch[0];
        src[0].nchips = nc;
        at[0] = (int64_t)g_tend + ISO15693_VICC_T1_NFC + g_force_late_nfc;
        g_ans_len = g_force_n + 2u;
        na = 1;
    } else {
        for (uint32_t c = 0; c < MAXC; c++) {
            if (!g_c[c].present) continue;
            iso15693_ans_t ans;
            if (g_eof_only) iso15693_vicc_prepare_eof(&g_c[c].v, &ans);
            else iso15693_vicc_prepare(&g_c[c].v, g_cmd, g_cmd_n - 2u, &ans);
            const bool now = ans.kind == ISO15693_ANS_NOW;
            if (now && ans.low_rate) {
                g_low_answers++;   /* the reader has no low-rate RX (§0): not put on the air */
            } else if (now) {
                const uint32_t nc = ref_chips(ans.buf, ans.len, 0, s_ans[na], s_ch[na]);
                src[na].chips = s_ch[na];
                src[na].nchips = nc;
                at[na] = (int64_t)g_tend + ISO15693_VICC_T1_NFC + g_c[c].late_nfc;
                if (na == 0u) g_ans_len = ans.len + 2u;
                na++;
            }
            if (g_eof_only) iso15693_vicc_commit_eof(&g_c[c].v, &ans, now);
            else iso15693_vicc_commit(&g_c[c].v, g_cmd, g_cmd_n - 2u, &ans, now);
        }
    }
    g_answers = na;
    if (x->rx_max == 0u) {
        CHECK(na == 0u, "a TX-only xfer never draws an answer");
        return RF_OK;
    }
    if (g_zero_words) return RF_OK;

    /* the capture axis: enable at the end of the actions + rx_start, 32 ceil(window / 32) long */
    const int64_t en = (int64_t)tot + r->rx_start_nfc;
    const int64_t cap = 32 * (((int64_t)x->rx_window_nfc + 31) / 32);
    int64_t first = INT64_MAX;
    for (uint32_t i = 0; i < na; i++) first = at[i] < first ? at[i] : first;
    if (na) g_ans_start_nfc = (uint32_t)(first - (int64_t)g_tend);
    int64_t lead = na ? first - en : 0;
    if (lead < 0) { g_early++; lead = 0; }
    synth15693_rd_cfg_t rs;
    synth15693_rd_defaults(&rs);
    rs.present_load_on = g_pol;
    rs.m.gap_cyc = synth15693_geff(x->rx_env_gap_cyc);
    rs.lead_cyc = (uint32_t)(lead * CPF);
    int64_t last = rs.lead_cyc;
    for (uint32_t i = 0; i < na; i++) {
        src[i].offset_cyc = (int32_t)((at[i] - first) * CPF);
        const int64_t room = cap * CPF - (int64_t)rs.lead_cyc - src[i].offset_cyc;
        const int64_t need = (int64_t)src[i].nchips * ISO15693_VICC_CHIP_NFC * CPF;
        if (need > room) {
            g_cut++;
            src[i].nchips = room > 0 ? (uint32_t)(room / (ISO15693_VICC_CHIP_NFC * CPF)) : 0u;
        }
        const int64_t e = (int64_t)rs.lead_cyc + src[i].offset_cyc +
                          (int64_t)src[i].nchips * ISO15693_VICC_CHIP_NFC * CPF;
        last = e > last ? e : last;
    }
    rs.tail_cyc = (uint32_t)(cap * CPF - last);
    const uint32_t nw = synth15693_rd_words(&rs, src, na, s_words, 65536u, NULL, NULL);
    CHECK(nw > 0u || (na == 0u && g_pol == 1u), "reader words");   /* quiet polarity, no load: no word */
    g_words_made = nw;
    uint32_t lim = x->rx_max < g_cap_words ? x->rx_max : g_cap_words;
    const uint32_t k = nw < lim ? nw : lim;
    memcpy(x->rx_buf, s_words, k * sizeof(uint32_t));
    r->rx_count = k;
    r->overflow = nw > lim;
    rd_cap_note(x, r);   /* M3-S7a decode-bench capture (armed by t_decode_capture only) */
    return RF_OK;
}

/* ---------------- harness ---------------- */

static const uint8_t FID[8] = { 0x10, 0x20, 0x30, 0x41, 0x52, 0x63, 0x74, 0x85 };

static void reset_world(uint32_t ncards)
{
    memset(g_c, 0, sizeof g_c);
    for (uint32_t c = 0; c < MAXC; c++) {
        uint8_t fid[8];
        memcpy(fid, FID, 8);
        fid[3] = (uint8_t)(fid[3] + 0x11u * c);
        iso15693_generic_card(&g_c[c].card, g_c[c].mem, fid);
        CHECK(iso15693_vicc_init(&g_c[c].v, &g_c[c].card), "vicc init");
        g_c[c].present = c < ncards;
    }
    g_force_n = 0;
    g_force_crc_xor = 0;
    g_force_late_nfc = 0;
    g_force = RF_OK;
    g_zero_words = false;
    g_cap_words = UINT32_MAX;
    g_field = g_field_ok = true;
    g_waits = g_wait_sum = 0;
}

enum { EXPECTED_RX_DELAY_NFC = ISO15693_PCD_PAUSE_Q == 3u ? 4032u : 4064u };

static uint32_t window_t1(uint32_t rx_max)
{
    const uint32_t n = rx_max < 56u ? rx_max : 56u;
    return (4384u - 4192u) + 4096u * (n + 1u) + 128u;
}

static uint32_t window_write(uint32_t rx_max)
{
    const uint32_t n = rx_max < 56u ? rx_max : 56u;
    return (271200u + 32u - 4192u) + 4096u * (n + 1u) + 128u;
}

static uint32_t wire_of(uint8_t *w, uint8_t flags, uint8_t cmd, const uint8_t *uid, const uint8_t *d, uint32_t dn)
{
    uint8_t q[64];
    const size_t n = iso15693_build_req(q, sizeof q, flags, cmd, uid, d, dn);
    CHECK(n > 0u, "build");
    return synth15693_frame(q, (uint32_t)n, 0, w, ISO15693_WIRE_MAX);
}

static void t_rules(void)
{
    /* the pure rules against literal §2.4 numbers */
    CHECK(ISO15693_RD_RX_DELAY_NFC == EXPECTED_RX_DELAY_NFC && ISO15693_RD_OPEN_NFC == 4192u &&
              ISO15693_RD_EOF_TAIL_NFC == (ISO15693_PCD_PAUSE_Q == 3u ? 160u : 128u),
          "RX delay and EOF tail for the selected width");
    CHECK(iso15693_rd_window_nfc(ISO15693_WAIT_T1, 12u) == 192u + 4096u * 13u + 128u, "T1 window, 12 B");
    CHECK(iso15693_rd_window_nfc(ISO15693_WAIT_T1, 56u) == 192u + 4096u * 57u + 128u, "T1 window, 56 B");
    CHECK(iso15693_rd_window_nfc(ISO15693_WAIT_T1, 300u) == iso15693_rd_window_nfc(ISO15693_WAIT_T1, 56u), "clamp");
    CHECK(iso15693_rd_window_nfc(ISO15693_WAIT_WRITE, 4u) == 271232u - 4192u + 4096u * 5u + 128u, "WRITE window");
    CHECK(iso15693_rd_window_nfc(ISO15693_WAIT_NONE, 56u) == 0u && iso15693_rd_window_nfc(7u, 56u) == 0u, "NONE");
    CHECK(iso15693_rd_window_nfc(ISO15693_WAIT_T1, 0u) == 192u + 4096u + 128u, "rx_max 0: SOF + EOF");
    CHECK(iso15693_rd_fits(678000u, 0u, 0u) && !iso15693_rd_fits(678000u, 1u, 0u) &&
              !iso15693_rd_fits(0xFFFFFFFFu, 0xFFFFFFFFu, 2u),
          "fits: bound and no wrap");
}

static void t_windows(void)
{
    /* sysinfo (addressed, T1) with several rx_max: compensated delay, window per rule, the answer decoded */
    reset_world(1);
    const card_t *c = &g_c[0];
    uint8_t w[ISO15693_WIRE_MAX], rx[300];
    const uint32_t wn = wire_of(w, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS, ISO15693_CMD_SYSINFO,
                                c->card.uid, NULL, 0);
    static const uint32_t rmax[] = { 17u, 30u, 56u, 57u, 200u };
    for (int pol = 0; pol < 2; pol++) {
        g_pol = (uint8_t)pol;
        for (size_t i = 0; i < sizeof rmax / sizeof rmax[0]; i++) {
            uint32_t len = 99;
            const uint32_t x0 = g_xfers;
            const rf_status_t st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, rmax[i], &len);
            CHECK(g_xfers == x0 + 1u, "one engine xfer");
            CHECK(g_x.rx_delay_nfc == EXPECTED_RX_DELAY_NFC && g_x.rx_window_nfc == window_t1(rmax[i]),
                  "rx_max %u: delay %u window %u", (unsigned)rmax[i], (unsigned)g_x.rx_delay_nfc,
                  (unsigned)g_x.rx_window_nfc);
            /* the capture opens at T_end + 4192/fc */
            CHECK(g_tx_total - g_tend + 32u * (g_x.rx_delay_nfc / 32u) == 4192u, "open at T_end + 4192");
            CHECK(st == RF_OK && len == 17u && g_cut == 0u && g_early == 0u, "sysinfo: %s len %u cut %u",
                  rf_status_str(st), (unsigned)len, (unsigned)g_cut);
            CHECK(memcmp(rx, s_ans[0], 17u) == 0 && rx[0] == 0x00u && rx[1] == 0x0Fu, "sysinfo bytes");
            const iso15693_reader_rf_diag_t *d = iso15693_reader_rf_last();
            CHECK(d->xfer == RF_OK && d->decode == RF_OK && d->len == 17u && d->viol_bit == UINT32_MAX &&
                      !d->overflow && d->rx_words == g_words_made && d->starts > 0u,
                  "diag");
            CHECK(d->tx_nfc == g_tx_total && d->delay_nfc == EXPECTED_RX_DELAY_NFC && d->window_nfc == g_x.rx_window_nfc &&
                      d->rx_start_nfc == EXPECTED_RX_DELAY_NFC,
                  "diag descriptor");
            /* O-S4.3: SOF anchor ~ t1 after T_end, EOF ~ t1 + the frame (+-1 subcarrier period) */
            CHECK(d->sof_nfc + 40u >= 4352u && d->sof_nfc <= 4352u + 40u + 768u, "diag sof %u", (unsigned)d->sof_nfc);
            CHECK(d->eof_nfc > d->sof_nfc + 4096u * 17u && d->eof_nfc <= 4352u + 4096u * 18u + 64u, "diag eof %u",
                  (unsigned)d->eof_nfc);
        }
    }
    g_pol = 0;
    /* WRITE wait (option 0): the 20 ms window */
    reset_world(1);
    static const uint8_t blk[5] = { 3, 0xDE, 0xAD, 0xBE, 0xEF };
    uint32_t len = 0;
    const uint32_t wn2 = wire_of(w, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS, ISO15693_CMD_WRITE1,
                                 c->card.uid, blk, 5);
    rf_status_t st = iso15693_rf_xfer(NULL, w, wn2, ISO15693_WAIT_WRITE, rx, 4u, &len);
    CHECK(g_x.rx_delay_nfc == EXPECTED_RX_DELAY_NFC && g_x.rx_window_nfc == window_write(4u), "WRITE window %u",
          (unsigned)g_x.rx_window_nfc);
    CHECK(wn2 == 17u && g_tx_total + g_x.rx_delay_nfc + g_x.rx_window_nfc ==
                           (ISO15693_PCD_PAUSE_Q == 3u ? 362848u : 362880u),
          "§2.4: total WRITE exchange length for the selected width");
    CHECK(st == RF_OK && len == 3u && rx[0] == 0x00u && memcmp(g_c[0].mem + 12, blk + 1, 4) == 0, "write: %s %u",
          rf_status_str(st), (unsigned)len);
    /* a late answer (t1 + 32: t1max) still lies inside the T1 window */
    reset_world(1);
    g_c[0].late_nfc = 32;
    st = iso15693_rf_xfer(NULL, w, wire_of(w, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS, ISO15693_CMD_SYSINFO,
                                           c->card.uid, NULL, 0),
                          ISO15693_WAIT_T1, rx, 17u, &len);
    CHECK(st == RF_OK && len == 17u && g_cut == 0u, "t1max answer: %s cut %u", rf_status_str(st), (unsigned)g_cut);
    /* an answer far too late is cut at the window end: never RF_OK */
    g_c[0].late_nfc = 4096 * 3;
    st = iso15693_rf_xfer(NULL, w, wire_of(w, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS, ISO15693_CMD_SYSINFO,
                                           c->card.uid, NULL, 0),
                          ISO15693_WAIT_T1, rx, 17u, &len);
    CHECK(g_cut == 1u && st != RF_OK && len == 0u, "late beyond the window: %s", rf_status_str(st));
}

static void t_eof_and_tx_only(void)
{
    /* lone EOF: one pause after 131 units of carrier, compensated delay, T1 window */
    reset_world(1);
    uint8_t rx[64];
    uint32_t len = 7;
    rf_status_t st = iso15693_rf_xfer(NULL, NULL, 0, ISO15693_WAIT_T1, rx, 12u, &len);
    CHECK(g_eof_only && g_x.rx_delay_nfc == EXPECTED_RX_DELAY_NFC && g_x.rx_window_nfc == window_t1(12u) &&
              g_tx_total == ISO15693_PCD_EOF_LEAD_Q * 32u + 256u &&
              g_tx_total - g_tend + g_x.rx_delay_nfc == 4192u,
          "lone EOF xfer: delay %u window %u tx %u", (unsigned)g_x.rx_delay_nfc, (unsigned)g_x.rx_window_nfc,
          (unsigned)g_tx_total);
    CHECK(st == RF_NORESP && len == 0u && g_answers == 0u, "lone EOF outside a round: no answer (%s)",
          rf_status_str(st));
    /* TX only (stay quiet): rx_delay = window = rx_max = 0, RF_OK, *rx_len 0, the card goes QUIET */
    uint8_t w[ISO15693_WIRE_MAX];
    const uint32_t wn = wire_of(w, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS, ISO15693_CMD_STAY_QUIET,
                                g_c[0].card.uid, NULL, 0);
    len = 7;
    st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_NONE, NULL, 0u, &len);
    CHECK(st == RF_OK && len == 0u && g_x.rx_max == 0u && g_x.rx_delay_nfc == 0u && g_x.rx_window_nfc == 0u,
          "TX only: %s rx_max %u delay %u window %u", rf_status_str(st), (unsigned)g_x.rx_max,
          (unsigned)g_x.rx_delay_nfc, (unsigned)g_x.rx_window_nfc);
    CHECK(g_c[0].v.state == ISO15693_ST_QUIET, "stay quiet applied");
    const iso15693_reader_rf_diag_t *d = iso15693_reader_rf_last();
    CHECK(d->xfer == RF_OK && d->decode == RF_NORESP && d->delay_nfc == 0u && d->window_nfc == 0u &&
              d->rx_words == 0u,
          "TX-only diag");
    /* TX only with rx / rx_max given: still nothing captured */
    st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_NONE, rx, sizeof rx, &len);
    CHECK(st == RF_OK && len == 0u && g_x.rx_max == 0u, "TX only ignores rx_max");
    /* an engine error on a TX-only xfer is passed through */
    g_force = RF_TIMEOUT;
    st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_NONE, NULL, 0u, &len);
    CHECK(st == RF_TIMEOUT, "TX only, engine timeout");
    g_force = RF_OK;
}

static void t_params(void)
{
    reset_world(1);
    uint8_t w[ISO15693_WIRE_MAX + 1u], rx[64];
    memset(w, 0x5A, sizeof w);
    uint32_t len = 5;
    const uint32_t x0 = g_xfers;
    CHECK(iso15693_rf_xfer(NULL, w, 3, ISO15693_WAIT_T1, rx, 10, NULL) == RF_PARAM, "NULL rx_len");
    CHECK(iso15693_rf_xfer(NULL, w, 3, ISO15693_WAIT_NONE + 1u, rx, 10, &len) == RF_PARAM && len == 0u, "bad wait");
    CHECK(iso15693_rf_xfer(NULL, NULL, 3, ISO15693_WAIT_T1, rx, 10, &len) == RF_PARAM, "NULL wire");
    CHECK(iso15693_rf_xfer(NULL, w, 3, ISO15693_WAIT_T1, NULL, 10, &len) == RF_PARAM, "NULL rx");
    CHECK(iso15693_rf_xfer(NULL, w, ISO15693_WIRE_MAX + 1u, ISO15693_WAIT_T1, rx, 10, &len) == RF_PARAM, "n = 65");
    CHECK(iso15693_rf_xfer(NULL, w, UINT32_MAX, ISO15693_WAIT_T1, rx, 10, &len) == RF_PARAM, "n = UINT32_MAX");
    CHECK(g_xfers == x0, "nothing sent on a parameter error");
    /* [R-2] cap: a 64-byte request with the WRITE window and a 56-byte answer exceeds 678000/fc; the window is
     * clamped to the largest answer that fits (33 B) and sent (was RF_PARAM before the review fix) */
    const uint32_t tx64 = iso15693_pcd_tx_nfc(64u);
    CHECK((uint64_t)tx64 + EXPECTED_RX_DELAY_NFC + window_write(56u) > 678000u, "the case exceeds the bound");
    CHECK((uint64_t)tx64 + EXPECTED_RX_DELAY_NFC + window_write(33u) <= 678000u && (uint64_t)tx64 + EXPECTED_RX_DELAY_NFC + window_write(34u) > 678000u,
          "33 B is the largest WRITE answer after a 64-byte request");
    const rf_status_t sc = iso15693_rf_xfer(NULL, w, 64u, ISO15693_WAIT_WRITE, rx, 56u, &len);
    CHECK(sc == RF_NORESP && g_xfers == x0 + 1u && g_x.rx_window_nfc == window_write(33u) &&
              iso15693_reader_rf_last()->window_nfc == window_write(33u),
          "cap: %s, window %u (clamped to 33 B)", rf_status_str(sc), (unsigned)g_x.rx_window_nfc);
    /* the clamp rule itself: never for T1, never below ISO15693_RD_WRITE_ANS_MIN */
    uint32_t win = 0;
    CHECK(iso15693_rd_window_fit(ISO15693_WAIT_WRITE, 4u, iso15693_pcd_tx_nfc(17u), EXPECTED_RX_DELAY_NFC, &win) &&
              win == window_write(4u), "fit: 17 B write, 4 B answer unclamped");
    CHECK(iso15693_rd_window_fit(ISO15693_WAIT_WRITE, 54u, iso15693_pcd_tx_nfc(46u), EXPECTED_RX_DELAY_NFC, &win) &&
              win == window_write(51u), "fit: 46 B Write Multiple, 54 B answer -> 51 B");
    const uint32_t tx_edge = 678000u - EXPECTED_RX_DELAY_NFC - window_write(ISO15693_RD_WRITE_ANS_MIN);
    CHECK(iso15693_rd_window_fit(ISO15693_WAIT_WRITE, 56u, tx_edge, EXPECTED_RX_DELAY_NFC, &win) &&
              win == window_write(ISO15693_RD_WRITE_ANS_MIN), "fit: exactly the 4-byte floor");
    CHECK(!iso15693_rd_window_fit(ISO15693_WAIT_WRITE, 56u, tx_edge + 1u, EXPECTED_RX_DELAY_NFC, &win), "fit: below the floor");
    CHECK(iso15693_rd_window_fit(ISO15693_WAIT_WRITE, 3u, tx_edge + 4096u, EXPECTED_RX_DELAY_NFC, &win) && win == window_write(3u),
          "fit: rx_max 3 fits unclamped");
    CHECK(!iso15693_rd_window_fit(ISO15693_WAIT_T1, 56u, 678000u - EXPECTED_RX_DELAY_NFC - window_t1(56u) + 1u, EXPECTED_RX_DELAY_NFC, &win),
          "fit: T1 never clamped");
    CHECK(iso15693_rd_window_fit(ISO15693_WAIT_NONE, 56u, 700000u, 0u, &win) == false && win == 0u, "fit: NONE");
    /* the largest T1 xfer fits */
    CHECK((uint64_t)tx64 + EXPECTED_RX_DELAY_NFC + window_t1(56u) <= 678000u, "64 B + T1 56 B fits");
    (void)iso15693_rf_xfer(NULL, w, 64u, ISO15693_WAIT_T1, rx, 56u, &len);
    CHECK(g_xfers == x0 + 2u && g_x.rx_window_nfc == window_t1(56u), "64-byte request with the T1 window sent");
    /* rx NULL on a waiting xfer, even with rx_max 0: RF_PARAM, nothing sent; rx_max 0 with a buffer: the
     * SOF + EOF window */
    const uint32_t x1 = g_xfers;
    CHECK(iso15693_rf_xfer(NULL, NULL, 0, ISO15693_WAIT_T1, NULL, 0, &len) == RF_PARAM && g_xfers == x1,
          "rx NULL, rx_max 0");
    const rf_status_t s0 = iso15693_rf_xfer(NULL, NULL, 0, ISO15693_WAIT_T1, rx, 0, &len);
    CHECK(s0 == RF_NORESP && g_x.rx_window_nfc == window_t1(0u) && len == 0u, "rx_max 0: %s", rf_status_str(s0));
}

static void t_precedence(void)
{
    reset_world(1);
    uint8_t w[ISO15693_WIRE_MAX], rx[64];
    const uint32_t wn = wire_of(w, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS, ISO15693_CMD_SYSINFO,
                                g_c[0].card.uid, NULL, 0);
    uint32_t len = 0;
    /* 1. engine status */
    g_field = false;
    CHECK(iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 17, &len) == RF_FIELD_OFF && len == 0u, "field off");
    g_field = true;
    g_force = RF_TIMEOUT;
    CHECK(iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 17, &len) == RF_TIMEOUT, "timeout");
    CHECK(iso15693_reader_rf_last()->xfer == RF_TIMEOUT && iso15693_reader_rf_last()->decode == RF_NORESP, "diag");
    g_force = RF_OK;
    /* 2. no word */
    g_zero_words = true;
    CHECK(iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 17, &len) == RF_NORESP && len == 0u, "no word");
    g_zero_words = false;
    /* words but no answer (carrier only, both polarities) -> the decoder's RF_NORESP */
    g_c[0].present = false;
    for (int pol = 0; pol < 2; pol++) {
        g_pol = (uint8_t)pol;
        const rf_status_t st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 17, &len);
        CHECK(st == RF_NORESP && len == 0u, "pol %d, no answer: %s", pol, rf_status_str(st));
    }
    g_pol = 0;
    g_c[0].present = true;
    /* 3. capture full: RF_OVERFLOW with *rx_len 0, although the captured words still decode (diag) */
    g_cap_words = 600;
    rf_status_t st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 17, &len);
    const iso15693_reader_rf_diag_t *d = iso15693_reader_rf_last();
    CHECK(st == RF_OVERFLOW && len == 0u && d->overflow && d->rx_words == 600u && d->decode != RF_OK,
          "capture full: %s len %u words %u decode %s", rf_status_str(st), (unsigned)len, (unsigned)d->rx_words,
          rf_status_str(d->decode));
    g_cap_words = UINT32_MAX;
    /* 4. decode status: CRC passed through unchecked (iso15693_vcd checks it) */
    static const uint8_t fa[10] = { 0x00, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0xE0 };
    memcpy(g_force_data, fa, sizeof fa);
    g_force_n = 10;
    g_force_crc_xor = 0x0101;
    st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 12, &len);
    CHECK(st == RF_OK && len == 12u && memcmp(rx, fa, 10) == 0 && !iso14b_crc_ok(rx, 12), "bad CRC passed: %s",
          rf_status_str(st));
    /* decode overflow: an answer longer than rx_max -> RF_OVERFLOW with *rx_len = rx_max, or (cut by the
     * window sized for rx_max) a framing status with *rx_len 0 */
    g_force_crc_xor = 0;
    st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 8, &len);
    d = iso15693_reader_rf_last();
    CHECK(st == d->decode && st != RF_OK && (st == RF_OVERFLOW ? len == 8u : len == 0u),
          "answer > rx_max: %s len %u", rf_status_str(st), (unsigned)len);
    CHECK(st == RF_OVERFLOW && memcmp(rx, fa, 8) == 0, "rx_max 8, 12-byte answer: RF_OVERFLOW, %u bytes (%s)",
          (unsigned)len, rf_status_str(st));
    /* a collision (two answers summed, 8/fc apart) is never RF_OK */
    g_force_n = 0;
    reset_world(2);
    g_c[1].late_nfc = 8;
    st = iso15693_rf_xfer(NULL, NULL, 0, ISO15693_WAIT_T1, rx, 12, &len);   /* lone EOF: no round, silent */
    CHECK(st == RF_NORESP, "no round");
    const uint32_t wa = wire_of(w, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_SYSINFO, NULL, NULL, 0);  /* unaddressed */
    st = iso15693_rf_xfer(NULL, w, wa, ISO15693_WAIT_T1, rx, 17, &len);
    CHECK(g_answers == 2u && st != RF_OK && st == iso15693_reader_rf_last()->decode, "two answers: %s",
          rf_status_str(st));
    /* a low-rate request draws a low-rate answer the reader cannot decode (not on the air here) */
    reset_world(1);
    const uint32_t wl = wire_of(w, 0x00, ISO15693_CMD_SYSINFO, NULL, NULL, 0);
    st = iso15693_rf_xfer(NULL, w, wl, ISO15693_WAIT_T1, rx, 17, &len);
    CHECK(g_low_answers == 1u && st == RF_NORESP, "low rate: %s", rf_status_str(st));
}

static void t_field(void)
{
    reset_world(0);
    g_field = false;
    const uint32_t f0 = g_field_ons;
    CHECK(iso15693_rf_field_on() && g_field_ons == f0 + 1u && g_waits == 1u &&
              g_last_wait == ISO15693_RD_FIELD_GUARD_US,
          "field on + 2 ms guard");
    g_field_ok = false;
    CHECK(!iso15693_rf_field_on(), "field on failed");
    g_field_ok = true;
    reset_world(0);
    iso15693_rf_delay(NULL, 1234u);
    CHECK(g_waits == 1u && g_last_wait == 1234u, "delay -> busy wait");
}

/* the iso15693_vcd flow through iso15693_reader_rf_vcd() */
static void t_vcd_flow(void)
{
    iso15693_vcd_t *V = iso15693_reader_rf_vcd();
    CHECK(V != NULL && V->xfer == iso15693_rf_xfer && V->delay == iso15693_rf_delay, "bound instance");
    for (uint32_t nc = 1; nc <= 3; nc++) {
        reset_world(nc);
        iso15693_inv_t inv[8];
        uint32_t n = 0, coll = 0;
        const uint32_t x0 = g_xfers;
        rf_status_t st = iso15693_vcd_inventory(V, false, 0, 2, inv, 8, &n, &coll);
        CHECK(st == RF_OK && n == nc && coll == 0u, "%u cards: %s n %u coll %u", (unsigned)nc, rf_status_str(st),
              (unsigned)n, (unsigned)coll);
        CHECK(g_xfers == x0 + 16u, "16 slots (%u xfers)", (unsigned)(g_xfers - x0));
        for (uint32_t c = 0; c < nc; c++) {
            bool f = false;
            for (uint32_t i = 0; i < n && i < 8u; i++) f |= memcmp(inv[i].uid, g_c[c].card.uid, 8) == 0;
            CHECK(f, "card %u found", (unsigned)c);
        }
    }
    /* collision in slot 8 split by a 4-bit mask (§13 S2 UIDs) */
    reset_world(2);
    static const uint8_t u0[8] = { 0xD8, 0xC3, 0xB2, 0xA1, 0x00, 0x00, 0x07, 0xE0 };
    static const uint8_t u1[8] = { 0x78, 0xC3, 0xB2, 0xA1, 0x00, 0x00, 0x07, 0xE0 };
    memcpy(g_c[0].card.uid, u0, 8);
    memcpy(g_c[1].card.uid, u1, 8);
    iso15693_inv_t inv[8];
    uint32_t n = 0, coll = 0;
    uint32_t x0 = g_xfers;
    rf_status_t st = iso15693_vcd_inventory(V, false, 0, 2, inv, 8, &n, &coll);
    CHECK(st == RF_OK && n == 2u && coll == 0u && g_xfers == x0 + 32u, "collision split: %s n %u xfers %u",
          rf_status_str(st), (unsigned)n, (unsigned)(g_xfers - x0));

    /* one card: sysinfo, chunked read, writes, lock, stay quiet / select / reset */
    reset_world(1);
    card_t *c = &g_c[0];
    iso15693_sysinfo_t si;
    memset(&si, 0, sizeof si);
    st = iso15693_vcd_sysinfo(V, c->card.uid, &si);
    CHECK(st == RF_OK && si.nblocks == ISO15693_GENERIC_BLOCKS && si.bsize == ISO15693_GENERIC_BSIZE &&
              memcmp(si.uid, c->card.uid, 8) == 0,
          "sysinfo: %s", rf_status_str(st));
    uint8_t rd[ISO15693_GENERIC_MEM], sec[ISO15693_GENERIC_BLOCKS];
    x0 = g_xfers;
    st = iso15693_vcd_read(V, c->card.uid, 0, ISO15693_GENERIC_BLOCKS, ISO15693_GENERIC_BSIZE, true, rd, sizeof rd,
                           sec);
    CHECK(st == RF_OK && memcmp(rd, c->mem, sizeof rd) == 0, "read: %s", rf_status_str(st));
    CHECK(g_xfers - x0 == (ISO15693_GENERIC_BLOCKS + ISO15693_VCD_READ_CHUNK - 1u) / ISO15693_VCD_READ_CHUNK,
          "read chunks %u", (unsigned)(g_xfers - x0));
    static const uint8_t d5[4] = { 1, 2, 3, 4 }, d6[4] = { 5, 6, 7, 8 };
    st = iso15693_vcd_write(V, c->card.uid, 5, d5, 4, false);
    CHECK(st == RF_OK && memcmp(c->mem + 20, d5, 4) == 0 && g_x.rx_window_nfc == window_write(4u),
          "write opt 0: %s window %u", rf_status_str(st), (unsigned)g_x.rx_window_nfc);
    x0 = g_xfers;
    g_waits = 0;
    st = iso15693_vcd_write(V, c->card.uid, 6, d6, 4, true);
    CHECK(st == RF_OK && memcmp(c->mem + 24, d6, 4) == 0 && g_xfers == x0 + 2u && g_waits == 1u &&
              g_last_wait == ISO15693_VCD_OPT_EOF_DELAY_US && g_eof_only,
          "write opt 1: %s xfers %u waits %u", rf_status_str(st), (unsigned)(g_xfers - x0), (unsigned)g_waits);
    /* [R-2] iso15693_vcd_raw: an addressed option-0 Write Multiple of 8 x 4 B (46 wire bytes) with a 54-byte
     * rx buffer (window for 56) exceeds the engine bound unclamped (n_tx + n_rx > 97): the WRITE window is
     * clamped to a 51-byte answer and the write succeeds (was RF_PARAM, nothing sent) */
    uint8_t wm[2u + 32u], q[64], ra[54];
    wm[0] = 8;
    wm[1] = 7;
    for (uint32_t i = 0; i < 32u; i++) wm[2u + i] = (uint8_t)(0xC0u + i);
    const size_t qn = iso15693_build_req(q, sizeof q, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS,
                                         ISO15693_CMD_WRITEN, c->card.uid, wm, sizeof wm);
    uint32_t rl = 99;
    x0 = g_xfers;
    st = iso15693_vcd_raw(V, q, (uint32_t)qn, ISO15693_WAIT_WRITE, ra, sizeof ra, &rl);
    CHECK(qn == 44u && st == RF_OK && rl == 1u && ra[0] == 0x00u && g_xfers == x0 + 1u &&
              memcmp(c->mem + 32, wm + 2, 32) == 0 && g_x.rx_window_nfc == window_write(51u),
          "raw Write Multiple 8 x 4 B: %s len %u window %u", rf_status_str(st), (unsigned)rl,
          (unsigned)g_x.rx_window_nfc);
    st = iso15693_vcd_lock(V, c->card.uid, 6, false);
    CHECK(st == RF_OK && (c->card.lock[0] & 0x40u) != 0u, "lock");
    st = iso15693_vcd_write(V, c->card.uid, 6, d5, 4, false);
    CHECK(st == RF_NAK && V->last_err == ISO15693_ERR_LOCKED, "write locked: %s", rf_status_str(st));
    st = iso15693_vcd_simple(V, ISO15693_CMD_STAY_QUIET, c->card.uid);
    CHECK(st == RF_OK && c->v.state == ISO15693_ST_QUIET && g_x.rx_max == 0u, "stay quiet: %s", rf_status_str(st));
    st = iso15693_vcd_inventory(V, false, 0, 2, inv, 8, &n, &coll);
    CHECK(st == RF_NORESP && n == 0u, "quiet card invisible");
    st = iso15693_vcd_simple(V, ISO15693_CMD_SELECT, c->card.uid);
    CHECK(st == RF_OK && c->v.state == ISO15693_ST_SELECTED, "select");
    st = iso15693_vcd_simple(V, ISO15693_CMD_RESET_RDY, c->card.uid);
    CHECK(st == RF_OK && c->v.state == ISO15693_ST_READY, "reset to ready");
}

/* Arena (§3.5, review fix S1 finding 16): A/B/A -- an inventory with a collision split (two cards in
 * slot 8), another reader owner claims the arena and scribbles all of it (0x5A), the same inventory again:
 * identical results (no reader keeps arena state across calls). Then the refused claim: a session owner
 * (sniff / FILE_PROGRAM) holds the arena -> RF_PARAM, no engine transfer, rf_arena_conflicts() + 1; after
 * the release the inventory works again. */
static rf_status_t aba_run(iso15693_inv_t *inv, uint32_t *n)
{
    static const uint8_t u0[8] = { 0xD8, 0xC3, 0xB2, 0xA1, 0x00, 0x00, 0x07, 0xE0 };
    static const uint8_t u1[8] = { 0x78, 0xC3, 0xB2, 0xA1, 0x00, 0x00, 0x07, 0xE0 };
    reset_world(2);
    memcpy(g_c[0].card.uid, u0, 8);
    memcpy(g_c[1].card.uid, u1, 8);
    memset(inv, 0, 8u * sizeof *inv);
    uint32_t coll = 9;
    *n = 0;
    const rf_status_t st = iso15693_vcd_inventory(iso15693_reader_rf_vcd(), false, 0, 2, inv, 8, n, &coll);
    return st == RF_OK && coll != 0u ? RF_COLLISION : st;
}

static void t_arena_aba(void)
{
    iso15693_inv_t i1[8], i2[8];
    uint32_t n1 = 0, n2 = 0;
    const rf_status_t s1 = aba_run(i1, &n1);
    CHECK(rf_arena_owner() == RF_ARENA_V15, "15693 owns the arena after an inventory");
    CHECK(rf_arena_claim(RF_ARENA_A14), "another reader takes the arena");
    memset(&rf_arena, 0x5A, sizeof rf_arena);
    const rf_status_t s2 = aba_run(i2, &n2);
    CHECK(s1 == RF_OK && s2 == s1 && n1 == 2u && n2 == n1 && memcmp(i1, i2, sizeof i1) == 0,
          "A/B/A: %s / %s n %u / %u", rf_status_str(s1), rf_status_str(s2), (unsigned)n1, (unsigned)n2);

    for (int k = 0; k < 2; k++) {
        const rf_arena_owner_t holder = k ? RF_ARENA_FLASH : RF_ARENA_SNIFF;
        CHECK(rf_arena_claim(holder), "session owner %d claims", (int)holder);
        const uint32_t x0 = g_xfers, c0 = rf_arena_conflicts();
        uint32_t n = 99;
        const rf_status_t st = aba_run(i2, &n);
        CHECK(st == RF_PARAM && n == 0u && g_xfers == x0 && rf_arena_conflicts() == c0 + 1u &&
                  rf_arena_owner() == holder,
              "refused claim (holder %d): %s xfers %u conflicts +%u", (int)holder, rf_status_str(st),
              (unsigned)(g_xfers - x0), (unsigned)(rf_arena_conflicts() - c0));
        rf_arena_release(holder);
        const rf_status_t s3 = aba_run(i2, &n2);
        CHECK(s3 == RF_OK && n2 == 2u && memcmp(i1, i2, sizeof i1) == 0, "after release: %s", rf_status_str(s3));
    }
}

/* M3-S7a (docs/m3-design.md §2.2 "binding decode <= 5 ms at ratio 10, measured in S7", §15.15): the capture
 * tools/m0sim/check_decode.py replays on the app ELF -- the longest answer the T1 window takes (54 data bytes +
 * CRC = rx_max 56, the window rule's clamp), called as rf_reader.c xfer_15693 calls the binding for the job
 * written with it (ASK100, flags 0: the wire carries its CRC, a non-write command -> ISO15693_WAIT_T1). */
static void t_decode_capture(void)
{
    reset_world(1);
    static uint8_t w[ISO15693_WIRE_MAX];
    uint8_t rx[300];
    const uint32_t wn = wire_of(w, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS, ISO15693_CMD_SYSINFO,
                                g_c[0].card.uid, NULL, 0);
    for (uint32_t i = 0; i < 54u; i++) g_force_data[i] = (uint8_t)(i * 41u + 7u);
    g_force_data[0] = 0x00;   /* response flags: no error */
    g_force_n = 54;
    uint32_t len = 0;
    rd_cap_arm();
    const rf_status_t st = iso15693_rf_xfer(NULL, w, wn, ISO15693_WAIT_T1, rx, 56u, &len);
    const iso15693_reader_rf_diag_t *d = iso15693_reader_rf_last();
    CHECK(st == RF_OK && len == 56u && !d->overflow && memcmp(rx, g_force_data, 54) == 0,
          "decode capture: 54-byte answer %s len %u", rf_status_str(st), (unsigned)len);
    printf("  decode capture 15693: 54-byte answer, %u words, %s\n", (unsigned)d->rx_words, rf_status_str(st));
    const rd_cap_job_t j = { .proto = 0x0B, .flags = 0, .tx = w, .tx_len = (uint16_t)wn, .rx_max = 56 };
    CHECK(rd_cap_write("15693", &j, (int32_t)st, len, rx, len) >= 0, "decode capture written");
    reset_world(1);
}

int main(void)
{
    t_rules();
    t_windows();
    t_eof_and_tx_only();
    t_params();
    t_precedence();
    t_field();
    t_vcd_flow();
    t_arena_aba();
    t_decode_capture();
    printf("fwtest_iso15693_reader_rf (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
