// SPDX-License-Identifier: MIT
/* Cross-slice integration checks for ISO/IEC 15693 (docs/m2c-iso15693-design.md
 * §15 Integration (S1+S2+S3)):
 *  - the caps and units S1 (iso15693_codec.h, codec-local), S2
 *    (iso15693_frame.h, _vicc.h, _vcd.h) and S3 (rf_ratio.h) each define for
 *    themselves must agree (the §7.1 / §10 static asserts S4 would otherwise
 *    be the first to see), and the S2 / S1 function types the §10 binding and
 *    the §11 engine call must have the signatures those sections use;
 *  - the real S2 reader transactions run against one or two real S2 VICCs
 *    through the real S1 codecs: S2 vcd -> S1 reader TX encoder -> synth15693
 *    (tag env words) -> rf_env_acc -> S1 streaming tag decoder (fed as the
 *    §11 loop) -> CRC -> S2 vicc prepare / commit -> S1 chip encoder ->
 *    synth15693 (reader env words, window per §2.4 from the decoded
 *    t_eof_rise + t1) -> S1 START extractor + decoder -> S2 vcd. Ideal air
 *    (synth defaults, dense meter, both comparator polarities); impairments
 *    are test_iso15693_codec's, the full engine / binding timing is S4's
 *    air15693. */
#include <stdio.h>
#include <string.h>

#include "iso15693_codec.h"
#include "iso15693_frame.h"
#include "iso15693_cmd.h"
#include "iso15693_vicc.h"
#include "iso15693_generic.h"
#include "iso15693_vcd.h"
#include "rf_env_acc.h"
#include "rf_ratio.h"
#include "rf_tag_engine.h"   /* RF_TAG_TX_MIN_AHEAD_TICKS (pure header) */
#include "synth15693.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* ======================= S1 <-> S2 <-> S3 constants ======================= */

/* §7.1 / C6 / Feas 4: S1's codec-local wire caps are S2's answer caps + CRC */
_Static_assert(ISO15693_VICC_WIRE_MAX == ISO15693_VICC_TX_MAX + 2u, "S1 VICC_WIRE_MAX != S2 VICC_TX_MAX + 2");
_Static_assert(ISO15693_VICC_WIRE_MAX_LOW == ISO15693_VICC_TX_MAX_LOW + 2u,
               "S1 VICC_WIRE_MAX_LOW != S2 VICC_TX_MAX_LOW + 2");
_Static_assert(sizeof(((iso15693_ans_t *)0)->buf) == ISO15693_VICC_WIRE_MAX,
               "iso15693_ans_t.buf != the S1 high-rate wire cap (answer + CRC in place)");
_Static_assert(ISO15693_VICC_TX_MAX_LOW <= ISO15693_VICC_TX_MAX, "low-rate cap above the buffer");
_Static_assert(ISO15693_VICC_TX_MAX + 2u <= 0xFFFFu, "iso15693_ans_t.len is uint16_t");
/* §10: the reader request cap (S1 encoder) == the S2 request cap; the tag RX
 * buffer (S2) fits a decoded request (S1 tag decoder max) */
_Static_assert(ISO15693_WIRE_MAX == ISO15693_VCD_TX_MAX, "S1 WIRE_MAX != S2 VCD_TX_MAX");
_Static_assert(ISO15693_VICC_RX_MAX == ISO15693_WIRE_MAX, "S2 VICC_RX_MAX != S1 WIRE_MAX (tag RX buffer)");
_Static_assert(ISO15693_PCD_ACTIONS_MAX == 8u * ISO15693_VCD_TX_MAX + 8u, "action arena vs the S2 request cap");
/* §7.1: the longest answers fit the S3 HAL (nchips <= 65535) and the
 * ISO15693_VICC_WORDS_MAX arena; the masked stretch (t1 + TX + 128 + 500/fc
 * slack) stays <= 50 ms = 678000/fc */
_Static_assert(ISO15693_VICC_CHIPS(ISO15693_VICC_TX_MAX + 2u, 0) <= 65535u &&
                   ISO15693_VICC_CHIPS(ISO15693_VICC_TX_MAX_LOW + 2u, 1) <= 65535u,
               "longest answer exceeds rf_tag_tx_chip16_at's 65535 chips");
_Static_assert(ISO15693_VICC_WORDS(ISO15693_VICC_TX_MAX + 2u, 0) <= ISO15693_VICC_WORDS_MAX &&
                   ISO15693_VICC_WORDS(ISO15693_VICC_TX_MAX_LOW + 2u, 1) <= ISO15693_VICC_WORDS_MAX,
               "ISO15693_VICC_WORDS_MAX below the S2 answer caps");
_Static_assert(ISO15693_VICC_T1_NFC + ISO15693_VICC_CHIP_NFC * ISO15693_VICC_CHIPS(ISO15693_VICC_TX_MAX + 2u, 0) +
                       128u + 500u <= 678000u &&
                   ISO15693_VICC_T1_NFC +
                           ISO15693_VICC_CHIP_NFC * ISO15693_VICC_CHIPS(ISO15693_VICC_TX_MAX_LOW + 2u, 1) + 128u +
                           500u <= 678000u,
               "masked stretch at the caps > 50 ms");
/* S1 <-> S2 units */
_Static_assert(2u * ISO15693_VICC_CHIP_NFC == ISO15693_PHY_FS_NFC, "one fs period = 2 chips");
_Static_assert(ISO15693_PHY_HALF_PERIODS * ISO15693_PHY_FS_NFC * 2u * 8u == 4096u,
               "VICC high-rate byte = 4096/fc (§2.4 frame_nfc)");
_Static_assert(ISO15693_VICC_T1_NFC == 4352u && ISO15693_T1_MIN_NFC <= ISO15693_VICC_T1_NFC &&
                   ISO15693_VICC_T1_NFC <= ISO15693_T1_MAX_NFC,
               "tag t1 inside t1min..t1max");
/* §2.5: t1 in ticks fits the 16-bit HAL start (rf_tag_tx_chip16_at start16) */
_Static_assert(ISO15693_VICC_T1_NFC * RF_TAG_TICKS_PER_FC_RATIO < 32767u, "t1 ticks exceed the 16-bit TX start");
/* D-S1.3 vs §2.4 / S2: the rf2040 VCD's lone-EOF lead (131 Q) and ISO t2
 * give the tag decoder its LEAD carrier; the lone-EOF decision (f0 + QUIET +
 * G + lag) comes before t_tx - TX ahead (r0 >= f0 + 81/fc) */
_Static_assert(ISO15693_PCD_EOF_LEAD_Q * ISO15693_PCD_TX_UNIT_NFC >= ISO15693_T2_MIN_NFC,
               "VCD lone-EOF lead below t2");
_Static_assert(ISO15693_T2_MIN_NFC * RF_TAG_TICKS_PER_FC_RATIO >= ISO15693_TAG_LONE_LEAD_TICKS,
               "t2 below the tag's lone-EOF LEAD rule");
_Static_assert(ISO15693_TAG_LONE_QUIET_TICKS + ISO15693_TAG_ENV_GAP_TICKS + ISO15693_TAG_DEC_LAG_TICKS +
                       RF_TAG_TX_MIN_AHEAD_TICKS + 10000u <
                   81u * RF_TAG_TICKS_PER_FC_RATIO + ISO15693_VICC_T1_NFC * RF_TAG_TICKS_PER_FC_RATIO,
               "lone-EOF decision too close to t_tx");
/* S1 <-> S3 tick units (rf_tag.h needs pico.h; S4 asserts
 * 16 * RF_TAG_TICKS_PER_FC == RF_TAG_CHIP16_TICKS there) */
_Static_assert(ISO15693_VICC_CHIP_NFC * RF_TAG_TICKS_PER_FC_RATIO == 80u, "chip16 = 80 ticks");
_Static_assert(8u * RF_TX_CHIP16_CLKDIV == ISO15693_VICC_CHIP_NFC * RF_TAG_TICKS_PER_FC_RATIO * RF_SYS_PER_TAG_TICK,
               "chip SM at RF_TX_CHIP16_CLKDIV: 8 cycles = one 16/fc chip");
_Static_assert(RF_TAG_ENV_CLKDIV * RF_TAG_TICKS_PER_FC_RATIO == (uint32_t)RF_SYS_PER_FC, "tag env SM cycle != tag tick");
/* §2.4 / O-S2.6: the VCD answer cap fits the reader RX arena (8192 words,
 * words(n) = 128 (n + 1) + 2) and holds an inventory answer and one 32-byte
 * block + security */
_Static_assert(128u * (ISO15693_VCD_RX_MAX + 1u) + 2u <= 8192u, "VCD_RX_MAX exceeds the 8192-word RX arena");
_Static_assert(ISO15693_VCD_RX_MAX >= 12u, "inventory answer");
_Static_assert(ISO15693_VCD_RX_MAX <= ISO15693_VICC_TX_MAX + 2u, "VCD window above the VICC answer cap");

/* §10 / §11 call signatures (GCC builtins; the test build is GNU C) */
#define SAME_TYPE(f, T) _Static_assert(__builtin_types_compatible_p(__typeof__(&(f)), T), #f " signature")
typedef rf_status_t sig_xfer_t(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx,
                               uint32_t rx_max, uint32_t *rx_len);   /* §10 iso15693_rf_xfer */
typedef void sig_delay_t(void *ctx, uint32_t us);                    /* §10 iso15693_rf_delay */
_Static_assert(__builtin_types_compatible_p(sig_xfer_t *, iso15693_vcd_xfer_fn), "§10 xfer signature");
_Static_assert(__builtin_types_compatible_p(sig_delay_t *, iso15693_vcd_delay_fn), "§10 delay signature");
SAME_TYPE(iso15693_pcd_encode, size_t (*)(const uint8_t *, size_t, const iso15693_pcd_tx_t *, rf_action_t *, size_t));
SAME_TYPE(iso15693_pcd_encode_eof, size_t (*)(const iso15693_pcd_tx_t *, rf_action_t *, size_t));
SAME_TYPE(iso15693_rx_starts, uint32_t (*)(uint32_t *, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t));
SAME_TYPE(iso15693_rx_decode, rf_status_t (*)(const uint32_t *, uint32_t, const iso15693_rx_cfg_t *, uint8_t *,
                                              uint32_t, uint32_t *, iso15693_rx_info_t *));
SAME_TYPE(iso15693_tag_dec_start, void (*)(iso15693_tag_dec_t *, const iso15693_tag_dec_cfg_t *, uint8_t *, uint32_t));
SAME_TYPE(iso15693_tag_dec_edge, iso15693_dec_res_t (*)(iso15693_tag_dec_t *, uint32_t, bool));
SAME_TYPE(iso15693_tag_dec_idle, iso15693_dec_res_t (*)(iso15693_tag_dec_t *, uint32_t));
SAME_TYPE(iso15693_tag_dec_err_fall, bool (*)(const iso15693_tag_dec_t *, uint32_t *));
SAME_TYPE(iso15693_tag_dec_result,
          rf_status_t (*)(const iso15693_tag_dec_t *, uint32_t *, uint32_t *, uint8_t *));
SAME_TYPE(iso15693_vicc_chips, uint32_t (*)(const uint8_t *, size_t, bool, uint32_t *, uint32_t));
SAME_TYPE(iso14b_crc_ok, bool (*)(const uint8_t *, size_t));
SAME_TYPE(iso14b_crc_append, void (*)(uint8_t *, size_t));
SAME_TYPE(iso15693_vicc_init, bool (*)(iso15693_vicc_t *, iso15693_card_t *));
SAME_TYPE(iso15693_vicc_reset, void (*)(iso15693_vicc_t *));
SAME_TYPE(iso15693_vicc_prepare, void (*)(const iso15693_vicc_t *, const uint8_t *, uint32_t, iso15693_ans_t *));
SAME_TYPE(iso15693_vicc_commit,
          void (*)(iso15693_vicc_t *, const uint8_t *, uint32_t, const iso15693_ans_t *, bool));
SAME_TYPE(iso15693_vicc_prepare_eof, void (*)(const iso15693_vicc_t *, iso15693_ans_t *));
SAME_TYPE(iso15693_vicc_commit_eof, void (*)(iso15693_vicc_t *, const iso15693_ans_t *, bool));
SAME_TYPE(iso15693_vicc_frame_error, void (*)(iso15693_vicc_t *));
SAME_TYPE(iso15693_generic_card, void (*)(iso15693_card_t *, uint8_t *, const uint8_t *));
/* rf_env_acc_step returns the prefix-sum time the §11 loop turns into edges */
SAME_TYPE(rf_env_acc_step, uint32_t (*)(rf_env_acc_t *, uint32_t, bool *));

/* ======================= virtual air ======================= */

#define CPF     ((uint32_t)RF_SYS_PER_FC)
#define TPF     RF_TAG_TICKS_PER_FC_RATIO
#define ORIGIN  1000u            /* tag env prefix-sum origin (the decoder's first _idle) */
#define STEP    40u              /* _idle period while the FIFO is empty */
#define MAXW    32768u
#define MAXP    1200u
#define MAXC    (ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX_LOW, 1) + 64u)
#define NCARD   2

static rf_action_t g_act[ISO15693_PCD_ACTIONS_MAX];
static uint32_t g_fl[MAXP], g_wd[MAXP];
static uint32_t g_tw[MAXW], g_et[MAXW];
static uint8_t g_es[MAXW];
static uint32_t g_rw[MAXW];
static uint32_t g_cw[NCARD][ISO15693_VICC_WORDS_MAX];
static uint8_t g_ch[NCARD][MAXC], g_ref[MAXC];
static uint8_t g_ans[NCARD][ISO15693_VICC_WIRE_MAX];
static uint8_t g_load_on;

typedef struct {
    iso15693_dec_res_t res;
    rf_status_t st;
    uint32_t len, t_rise, fin_now;
    uint8_t coding;
    int eofs;
} tag_out_t;

/* §11 loop order: a fresh decoder per frame (the engine restarts the env
 * and the decoder after every TX / commit), _idle right after the start
 * (D-S1.3: the first call starts the carrier count), then words at their
 * push ticks (START prefix sum = push - 2, END = push + 3), _idle every STEP
 * ticks while the FIFO is empty. Fall = T_END - G_eff. */
static tag_out_t tag_decode(const synth15693_meter_t *m, uint32_t nw, uint32_t end, uint8_t *buf, uint32_t max)
{
    tag_out_t o;
    memset(&o, 0, sizeof o);
    rf_env_acc_t a;
    rf_env_acc_init(&a, m->count_cycles, m->off_start, m->off_end);
    a.sum = ORIGIN;
    for (uint32_t i = 0; i < nw; i++) {
        bool st;
        g_et[i] = rf_env_acc_step(&a, g_tw[i], &st);
        g_es[i] = st;
    }
    iso15693_tag_dec_t d;
    iso15693_tag_dec_start(&d, NULL, buf, max);
    uint32_t now = ORIGIN;
    iso15693_dec_res_t r = iso15693_tag_dec_idle(&d, now);
    int fin = 0;
#define NOTE(rr) do { iso15693_dec_res_t r_ = (rr); if (r_ == ISO15693_DEC_EOF) o.eofs++; \
        else if (r_ != ISO15693_DEC_MORE) { fin = 1; o.fin_now = now; r = r_; } } while (0)
    NOTE(r);
    for (uint32_t i = 0; i < nw && !fin; i++) {
        uint32_t push = g_es[i] ? g_et[i] + 2u : g_et[i] - 3u;
        while ((int32_t)(push - (now + STEP)) >= 0 && !fin) {
            now += STEP;
            NOTE(iso15693_tag_dec_idle(&d, now));
        }
        if (fin)
            break;
        if ((int32_t)(push - now) > 0)
            now = push;
        NOTE(iso15693_tag_dec_edge(&d, g_es[i] ? g_et[i] : g_et[i] - m->gap_cyc, g_es[i] != 0));
    }
    while ((int32_t)(end + ORIGIN + 20000u - now) > 0 && !fin) {
        now += STEP;
        NOTE(iso15693_tag_dec_idle(&d, now));
    }
#undef NOTE
    o.res = fin ? r : ISO15693_DEC_MORE;
    o.st = iso15693_tag_dec_result(&d, &o.len, &o.t_rise, &o.coding);
    return o;
}

typedef struct {
    iso15693_vicc_t v[NCARD];
    int ncard;
    int xfers, lone, answers, low_answers, frames_256;
    uint32_t delays, last_delay;
    uint8_t use256;               /* next request: 1-of-256 encoder (synth only) */
    uint8_t low_buf[ISO15693_VICC_WIRE_MAX];
    uint32_t low_len;             /* last low-rate answer (wire bytes), checked against the reference */
    uint32_t coll_st[16];         /* reader status per multi-answer slot */
    int waits_checked;
} air_t;

/* the S4 binding's window (§2.4) for a wait kind and rx_max, in 1/fc from W_end + rx_delay */
static uint32_t rx_window_nfc(uint32_t wait, uint32_t rx_max)
{
    uint32_t t_last = wait == ISO15693_WAIT_T1 ? ISO15693_T1_MAX_NFC : ISO15693_WRITE_MAX_NFC + 32u;
    return (t_last - ISO15693_T2_MIN_NFC) + 4096u * (rx_max + 1u) + 128u;
}

static rf_status_t air_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                            uint32_t *rx_len)
{
    air_t *a = ctx;
    *rx_len = 0;
    a->xfers++;
    CHECK(wait <= ISO15693_WAIT_NONE && n <= ISO15693_WIRE_MAX && rx_max <= ISO15693_VCD_RX_MAX);
    CHECK(wait != ISO15693_WAIT_NONE || rx_max == 0u);
    /* VCD -> tag: S1 reader TX encoder */
    size_t na;
    if (n == 0u)
        na = iso15693_pcd_encode_eof(NULL, g_act, ISO15693_PCD_ACTIONS_MAX);
    else if (a->use256)
        na = iso15693_pcd_encode256(wire, n, g_act, ISO15693_PCD_ACTIONS_MAX);
    else
        na = iso15693_pcd_encode(wire, n, NULL, g_act, ISO15693_PCD_ACTIONS_MAX);
    CHECK(na == (n == 0u ? 3u : a->use256 ? 2u * n + 6u : 8u * n + 6u));
    uint32_t total = 0;
    uint32_t np = synth15693_actions_pauses(g_act, (uint32_t)na, g_fl, g_wd, MAXP, &total);
    CHECK(np == (n == 0u ? 1u : a->use256 ? n + 3u : 4u * n + 3u));
    CHECK(a->use256 || total == iso15693_pcd_tx_nfc(n));
    if (np == 0u)
        return RF_PARAM;
    for (uint32_t i = 0; i < np; i++) {
        g_fl[i] *= TPF;
        g_wd[i] *= TPF;
    }
    synth15693_tag_cfg_t s;
    synth15693_tag_defaults(&s);
    uint32_t end = 0;
    uint32_t nw = synth15693_tag_words(&s, g_fl, g_wd, np, total * TPF, g_tw, MAXW, NULL, &end);
    CHECK(nw > 0u);
    uint8_t in[ISO15693_VICC_RX_MAX];
    tag_out_t o = tag_decode(&s.m, nw, end, in, sizeof in);
    const int64_t rise_true = synth15693_tag_time(&s, g_fl[np - 1u] + g_wd[np - 1u]);
    const int64_t fall0 = synth15693_tag_time(&s, g_fl[0]);
    if (n == 0u) {
        CHECK(o.res == ISO15693_DEC_LONE_EOF && o.st == RF_OK && o.len == 0u);
        /* D-S1.3: decided not before f0 + 10044, well before t_tx - ahead */
        CHECK((int64_t)(o.fin_now - ORIGIN) >= fall0 + ISO15693_TAG_LONE_QUIET_TICKS + ISO15693_TAG_ENV_GAP_TICKS);
        CHECK((int64_t)(o.fin_now - ORIGIN) + RF_TAG_TX_MIN_AHEAD_TICKS + 10000 <
              rise_true + (int64_t)(ISO15693_VICC_T1_NFC * TPF));
        a->lone++;
    } else {
        CHECK(o.res == ISO15693_DEC_DONE && o.st == RF_OK && o.eofs == 1 && o.len == n &&
              memcmp(in, wire, n) == 0 && o.coding == (a->use256 ? 0u : 4u));
        a->frames_256 += a->use256;
        /* §9.5: an option-0 write / lock waits up to 20 ms (WAIT_WRITE), an
         * option-1 one has a T1 window; stay quiet is TX only */
        iso15693_req_t q;
        if (o.len >= 4u && iso15693_parse_req(in, o.len - 2u, &q) && !q.inventory) {
            const int wr = q.cmd == ISO15693_CMD_WRITE1 || q.cmd == ISO15693_CMD_LOCK || q.cmd == ISO15693_CMD_WRITEN ||
                           (q.cmd >= ISO15693_CMD_WRITE_AFI && q.cmd <= ISO15693_CMD_LOCK_DSFID);
            if (wr)
                CHECK(wait == ((q.flags & ISO15693_REQ_OPTION) ? ISO15693_WAIT_T1 : ISO15693_WAIT_WRITE));
            else if (q.cmd == ISO15693_CMD_STAY_QUIET)
                CHECK(wait == ISO15693_WAIT_NONE);
            else
                CHECK(wait == ISO15693_WAIT_T1);
            a->waits_checked++;
        }
    }
    if (o.res != ISO15693_DEC_DONE && o.res != ISO15693_DEC_LONE_EOF)
        return RF_NORESP;
    /* t_eof_rise = the EOF pause rise (START, 0..3 ticks late + carrier edge) */
    const int64_t dr = (int64_t)(o.t_rise - ORIGIN) - rise_true;
    CHECK(dr >= -(int64_t)(TPF + 4u) && dr <= (int64_t)(TPF + 4u));
    const int64_t t_tx = (int64_t)(o.t_rise - ORIGIN) + ISO15693_VICC_T1_NFC * TPF;   /* §2.5, rise lag 0 */

    /* the VICCs: CRC, prepare, NOW -> chips (§11 steps 3..5), commit for every frame */
    synth15693_src_t src[NCARD];
    uint32_t k = 0, ans_len[NCARD] = { 0 }, nch_max = 0;
    for (int c = 0; c < a->ncard; c++) {
        iso15693_vicc_t *v = &a->v[c];
        iso15693_ans_t ans;
        if (n > 0u) {
            if (n < 3u || !iso14b_crc_ok(in, n)) {
                iso15693_vicc_frame_error(v);
                continue;
            }
            iso15693_vicc_prepare(v, in, n - 2u, &ans);
        } else {
            iso15693_vicc_prepare_eof(v, &ans);
        }
        if (ans.kind == ISO15693_ANS_NOW) {
            CHECK(ans.len >= 1u && ans.len <= (ans.low_rate ? ISO15693_VICC_TX_MAX_LOW : ISO15693_VICC_TX_MAX));
            iso14b_crc_append(ans.buf, ans.len);
            uint32_t nc = iso15693_vicc_chips(ans.buf, ans.len + 2u, ans.low_rate != 0, g_cw[c], ISO15693_VICC_WORDS_MAX);
            CHECK(nc == ISO15693_VICC_CHIPS(ans.len + 2u, ans.low_rate) && nc <= 65535u);
            if (ans.low_rate) {
                /* the reader has no low-rate RX (§0): check against the reference encoder */
                uint32_t nr = synth15693_vicc_ref(ans.buf, ans.len + 2u, 1, ISO15693_VICC_TAIL_CHIPS, g_ref, MAXC);
                synth15693_unpack(g_cw[c], nc, g_ch[c]);
                CHECK(nr == nc && memcmp(g_ref, g_ch[c], nc) == 0);
                memcpy(a->low_buf, ans.buf, ans.len + 2u);
                a->low_len = ans.len + 2u;
                a->low_answers++;
            } else {
                synth15693_unpack(g_cw[c], nc, g_ch[c]);
                src[k].chips = g_ch[c];
                src[k].nchips = nc;
                src[k].offset_cyc = 0;   /* same decoder output -> same t_tx */
                ans_len[k] = ans.len + 2u;
                memcpy(g_ans[k], ans.buf, ans.len + 2u);
                nch_max = nc > nch_max ? nc : nch_max;
                k++;
            }
            a->answers++;
        }
        if (n > 0u)
            iso15693_vicc_commit(v, in, n - 2u, &ans, true);
        else
            iso15693_vicc_commit_eof(v, &ans, true);
    }
    if (k == 0u)
        return RF_NORESP;
    CHECK(wait != ISO15693_WAIT_NONE);   /* a TX-only xfer (stay quiet) never gets an answer */
    if (wait == ISO15693_WAIT_NONE)
        return RF_NORESP;

    /* tag -> VCD: window opens at W_end + 4064/fc = EOF rise + 4192/fc
     * (§2.4); chip 0 at t_tx; capture ends at the §2.4 window end */
    synth15693_rd_cfg_t rs;
    synth15693_rd_defaults(&rs);
    rs.present_load_on = g_load_on;
    const int64_t lead_ticks = t_tx - (rise_true + (int64_t)((ISO15693_T2_MIN_NFC) * TPF));
    CHECK(lead_ticks >= 0 && lead_ticks <= (int64_t)((ISO15693_T1_MAX_NFC - ISO15693_T2_MIN_NFC) * TPF) + 8);
    if (lead_ticks < 0)
        return RF_NORESP;
    rs.lead_cyc = (uint32_t)lead_ticks * RF_SYS_PER_TAG_TICK;
    const int64_t tail = (int64_t)rx_window_nfc(wait, rx_max) * CPF - rs.lead_cyc -
                         (int64_t)nch_max * ISO15693_VICC_CHIP_NFC * CPF;
    /* the window covers every answer that fits rx_max, with the EOF's 24-nc
     * tail the decoder needs (O-S1.4: 768/fc - the 2 tail chips) */
    for (uint32_t i = 0; i < k; i++)
        CHECK(ans_len[i] <= rx_max);
    CHECK(tail >= (int64_t)(768u - 2u * ISO15693_VICC_CHIP_NFC) * CPF);
    rs.tail_cyc = tail > 0 ? (uint32_t)tail : 0u;
    uint32_t rw = synth15693_rd_words(&rs, src, k, g_rw, MAXW, NULL, NULL);
    CHECK(rw > 0u);
    uint32_t ns = iso15693_rx_starts(g_rw, rw, rs.m.count_cycles, rs.m.off_start, rs.m.off_end, RF_CYC_PER_NFC(2));
    const iso15693_rx_cfg_t rc = { CPF, 0, 0 };
    iso15693_rx_info_t info;
    rf_status_t st = iso15693_rx_decode(g_rw, ns, &rc, rx, rx_max, rx_len, &info);
    if (k == 1u) {
        CHECK(st == RF_OK && *rx_len == ans_len[0] && memcmp(rx, g_ans[0], ans_len[0]) == 0 &&
              info.viol_bit == UINT32_MAX);
    } else {
        /* a collision never decodes to RF_OK with a valid CRC and foreign bytes */
        int own = 0;
        for (uint32_t i = 0; i < k; i++)
            own |= *rx_len == ans_len[i] && memcmp(rx, g_ans[i], ans_len[i]) == 0;
        CHECK(st != RF_OK || !iso14b_crc_ok(rx, *rx_len) || own);
        a->coll_st[st < 16 ? st : 15]++;
    }
    return st;
}

static void air_delay(void *ctx, uint32_t us)
{
    air_t *a = ctx;
    a->delays++;
    a->last_delay = us;
}

/* ======================= scenarios ======================= */

static const uint8_t FID[8] = { 0x10, 0x20, 0x30, 0x41, 0x52, 0x63, 0x74, 0x85 };
static uint8_t g_mem[NCARD][ISO15693_GENERIC_MEM];
static iso15693_card_t g_card[NCARD];

static void air_setup(air_t *a, iso15693_vcd_t *vcd, int ncard)
{
    memset(a, 0, sizeof *a);
    a->ncard = ncard;
    for (int c = 0; c < ncard; c++) {
        uint8_t fid[8];
        memcpy(fid, FID, 8);
        fid[3] = (uint8_t)(fid[3] + 0x11u * (uint8_t)c);
        iso15693_generic_card(&g_card[c], g_mem[c], fid);
        CHECK(iso15693_card_ok(&g_card[c]));
        CHECK(iso15693_vicc_init(&a->v[c], &g_card[c]));
    }
    memset(vcd, 0, sizeof *vcd);
    vcd->xfer = air_xfer;
    vcd->delay = air_delay;
    vcd->ctx = a;
}

/* one generic card: inventory, sysinfo, read, writes (option 0 / 1), lock,
 * stay quiet / select / reset to ready, a dual-subcarrier request */
static void test_one_card(void)
{
    air_t a;
    iso15693_vcd_t V;
    air_setup(&a, &V, 1);
    const iso15693_card_t *c = &g_card[0];
    /* §9.3: UID E0 04 01 ..., uid[4] SLIX type bits */
    CHECK(c->uid[7] == 0xE0u && c->uid[6] == 0x04u && c->uid[5] == 0x01u && (c->uid[4] & 0x18u) == 0x10u);

    iso15693_inv_t inv[4];
    uint32_t nf = 0, coll = 0;
    rf_status_t st = iso15693_vcd_inventory(&V, false, 0, 2, inv, 4, &nf, &coll);
    CHECK(st == RF_OK && nf == 1u && coll == 0u && memcmp(inv[0].uid, c->uid, 8) == 0 && inv[0].dsfid == c->dsfid);
    CHECK(a.xfers == 16 && a.lone == 15 && a.answers == 1);

    iso15693_sysinfo_t si;
    memset(&si, 0, sizeof si);
    st = iso15693_vcd_sysinfo(&V, c->uid, &si);
    CHECK(st == RF_OK && memcmp(si.uid, c->uid, 8) == 0 && si.nblocks == ISO15693_GENERIC_BLOCKS &&
          si.bsize == ISO15693_GENERIC_BSIZE && si.ic_ref == ISO15693_GENERIC_IC_REF && si.has == 0x0Fu);

    uint8_t rd[ISO15693_GENERIC_MEM], sec[ISO15693_GENERIC_BLOCKS];
    for (int s = 0; s < 2; s++) {
        memset(rd, 0xA5, sizeof rd);
        memset(sec, 0xA5, sizeof sec);
        st = iso15693_vcd_read(&V, c->uid, 0, ISO15693_GENERIC_BLOCKS, ISO15693_GENERIC_BSIZE, s != 0, rd, sizeof rd,
                               s ? sec : NULL);
        CHECK(st == RF_OK && memcmp(rd, c->mem, sizeof rd) == 0);
        CHECK(rd[0] == 0xE1u && rd[1] == 0x40u && rd[2] == 0x0Du && rd[3] == 0x01u);
        if (s) {
            int z = 1;
            for (unsigned i = 0; i < ISO15693_GENERIC_BLOCKS; i++)
                z &= sec[i] == 0u;
            CHECK(z);
        }
    }

    static const uint8_t d5[4] = { 0x11, 0x22, 0x33, 0x44 }, d6[4] = { 0x55, 0x66, 0x77, 0x88 };
    st = iso15693_vcd_write(&V, c->uid, 5, d5, 4, false);
    CHECK(st == RF_OK && memcmp(c->mem + 20, d5, 4) == 0);
    int x0 = a.xfers;
    a.delays = 0;
    st = iso15693_vcd_write(&V, c->uid, 6, d6, 4, true);   /* option 1: request, delay, lone EOF */
    CHECK(st == RF_OK && memcmp(c->mem + 24, d6, 4) == 0 && a.xfers == x0 + 2 && a.delays == 1u &&
          a.last_delay == ISO15693_VCD_OPT_EOF_DELAY_US);
    st = iso15693_vcd_lock(&V, c->uid, 6, false);
    CHECK(st == RF_OK && (c->lock[0] & 0x40u) != 0u);
    st = iso15693_vcd_write(&V, c->uid, 6, d5, 4, false);
    CHECK(st == RF_NAK && V.last_err == ISO15693_ERR_LOCKED && memcmp(c->mem + 24, d6, 4) == 0);
    st = iso15693_vcd_lock(&V, c->uid, 6, true);            /* option 1 error on the EOF */
    CHECK(st == RF_NAK && V.last_err == ISO15693_ERR_LOCKED_ALR);
    memset(rd, 0, sizeof rd);
    st = iso15693_vcd_read(&V, c->uid, 4, 3, 4, true, rd, sizeof rd, sec);
    CHECK(st == RF_OK && memcmp(rd + 4, d5, 4) == 0 && memcmp(rd + 8, d6, 4) == 0 && sec[0] == 0u && sec[1] == 0u &&
          sec[2] == 1u);

    /* stay quiet (TX only) -> QUIET: invisible to inventory; select -> SELECTED: visible; reset -> READY */
    x0 = a.answers;
    st = iso15693_vcd_simple(&V, ISO15693_CMD_STAY_QUIET, c->uid);
    CHECK(st == RF_OK && a.v[0].state == ISO15693_ST_QUIET && a.answers == x0);
    st = iso15693_vcd_inventory(&V, false, 0, 2, inv, 4, &nf, &coll);
    CHECK(st == RF_NORESP && nf == 0u);
    st = iso15693_vcd_simple(&V, ISO15693_CMD_SELECT, c->uid);
    CHECK(st == RF_OK && a.v[0].state == ISO15693_ST_SELECTED);
    st = iso15693_vcd_inventory(&V, false, 0, 2, inv, 4, &nf, &coll);
    CHECK(st == RF_OK && nf == 1u);
    st = iso15693_vcd_simple(&V, ISO15693_CMD_RESET_RDY, c->uid);
    CHECK(st == RF_OK && a.v[0].state == ISO15693_ST_READY);
    /* AFI: the card's AFI 00 does not match a request for family 3 */
    st = iso15693_vcd_inventory(&V, true, 0x30, 2, inv, 4, &nf, &coll);
    CHECK(st == RF_NORESP && nf == 0u);

    /* raw: a dual-subcarrier sysinfo is silent (C1); a low-rate one answers at the low rate */
    uint8_t req[12], rx[ISO15693_VCD_RX_MAX];
    uint32_t rn = 0;
    size_t qn = iso15693_build_req(req, sizeof req, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_SUBCARRIER,
                                   ISO15693_CMD_SYSINFO, c->uid, NULL, 0);
    x0 = a.answers;
    st = iso15693_vcd_raw(&V, req, (uint32_t)qn, ISO15693_WAIT_T1, rx, sizeof rx, &rn);
    CHECK(qn == 10u && st == RF_NORESP && a.answers == x0);
    qn = iso15693_build_req(req, sizeof req, 0x00, ISO15693_CMD_SYSINFO, c->uid, NULL, 0);
    st = iso15693_vcd_raw(&V, req, (uint32_t)qn, ISO15693_WAIT_T1, rx, sizeof rx, &rn);
    CHECK(st == RF_NORESP && a.low_answers == 1 && a.low_len == 17u);
    iso15693_sysinfo_t ls;
    CHECK(iso15693_parse_sysinfo(a.low_buf, a.low_len - 2u, &ls) && memcmp(ls.uid, c->uid, 8) == 0);

    /* 1-of-256 coding (the tag decodes it, the reader never sends it: synth only) */
    qn = iso15693_build_inventory(req, ISO15693_VCD_FLAGS_BASE, true, false, 0, 0, NULL);
    a.use256 = 1;
    st = iso15693_vcd_raw(&V, req, (uint32_t)qn, ISO15693_WAIT_T1, rx, sizeof rx, &rn);
    a.use256 = 0;
    uint8_t dsfid = 0xFF, uid[8];
    CHECK(st == RF_OK && rn == 10u && iso15693_parse_inventory_rsp(rx, rn, &dsfid, uid) && memcmp(uid, c->uid, 8) == 0 &&
          a.frames_256 == 1);

    /* field off (§11): reset drops nothing visible here, READY afterwards */
    iso15693_vicc_reset(&a.v[0]);
    CHECK(a.v[0].state == ISO15693_ST_READY && a.v[0].pend_len == 0u && a.v[0].inv_slot == ISO15693_INV_NONE);
    CHECK(a.waits_checked >= 20);
}

/* two cards colliding in slot 8 at mask length 0 (§13 S2: E0070000A1B2C3D8 /
 * ...78): the reader sees the summed load, the VCD splits on a 4-bit mask */
static void test_two_cards(void)
{
    static const uint8_t u0[8] = { 0xD8, 0xC3, 0xB2, 0xA1, 0x00, 0x00, 0x07, 0xE0 };
    static const uint8_t u1[8] = { 0x78, 0xC3, 0xB2, 0xA1, 0x00, 0x00, 0x07, 0xE0 };
    air_t a;
    iso15693_vcd_t V;
    air_setup(&a, &V, 2);
    memcpy(g_card[0].uid, u0, 8);
    memcpy(g_card[1].uid, u1, 8);
    CHECK(iso15693_inv_slot(u0, 0) == 8u && iso15693_inv_slot(u1, 0) == 8u && iso15693_inv_slot(u0, 4) == 0xDu &&
          iso15693_inv_slot(u1, 4) == 0x7u);
    iso15693_inv_t inv[4];
    uint32_t nf = 0, coll = 0;
    rf_status_t st = iso15693_vcd_inventory(&V, false, 0, 2, inv, 4, &nf, &coll);
    CHECK(st == RF_OK && nf == 2u && coll == 0u);
    int s0 = 0, s1 = 0;
    for (uint32_t i = 0; i < nf && i < 4u; i++) {
        s0 |= memcmp(inv[i].uid, u0, 8) == 0;
        s1 |= memcmp(inv[i].uid, u1, 8) == 0;
    }
    CHECK(s0 && s1);
    CHECK(a.xfers == 32);   /* round at mask 0 (16) + one child round for slot 8 (16) */
    /* offset 0: RF_COLLISION (S1 test_rd_collision); RF_FRAMEERR also counts */
    CHECK(a.coll_st[RF_OK] == 0u && a.coll_st[RF_COLLISION] + a.coll_st[RF_FRAMEERR] == 1u);

    /* depth 0: the collision is counted, nothing resolved */
    st = iso15693_vcd_inventory(&V, false, 0, 0, inv, 4, &nf, &coll);
    CHECK(st == RF_COLLISION && nf == 0u && coll == 1u);

    /* addressed commands reach only their card; quiet one, the other remains */
    iso15693_sysinfo_t si;
    st = iso15693_vcd_sysinfo(&V, u1, &si);
    CHECK(st == RF_OK && memcmp(si.uid, u1, 8) == 0);
    st = iso15693_vcd_simple(&V, ISO15693_CMD_STAY_QUIET, u0);
    CHECK(st == RF_OK && a.v[0].state == ISO15693_ST_QUIET && a.v[1].state == ISO15693_ST_READY);
    st = iso15693_vcd_inventory(&V, false, 0, 2, inv, 4, &nf, &coll);
    CHECK(st == RF_OK && nf == 1u && memcmp(inv[0].uid, u1, 8) == 0 && coll == 0u);
}

int main(void)
{
    for (int pol = 0; pol < 2; pol++) {
        g_load_on = (uint8_t)pol;
        test_one_card();
        test_two_cards();
    }
    printf("test_iso15693_integ (ratio %u): %d checks, %d failures\n", (unsigned)RF_SYS_PER_FC, checks, fails);
    return fails ? 1 : 0;
}
