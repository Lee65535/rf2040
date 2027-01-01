// SPDX-License-Identifier: MIT
/* Host test (docs/m2c-iso14b-design.md §11, §13, slice S4): the REAL src/engine/iso14b_tag_engine.c
 * (with the real iso14b codec, frame, cmd, picc and CHINA_II) against a cycle-level mock of the 14B
 * tag HAL (src/hal/rf_tag.h):
 *   - the tag-RX comparator: HIGH except in "low intervals" (the reader's 10 % ASK lows from the real
 *     iso14b_pcd_encode actions, field gaps, injected glitches), on the clk_sys axis of the build's
 *     ratio;
 *   - the env meter on PIO0 SM2 (rf_rx_env.pio at one tick per SM cycle): START at the first high
 *     sample (quantised UP to the word grid: 0..3 ticks late), END at the last high + G_eff
 *     (quantised DOWN: -3..0), a low shorter than G_eff ends no run, the word formula of the PIO
 *     (RF_RX_ENV_COUNT_CYCLES / _OFFSET_START / _OFFSET_END), a word readable 1 tick after its event,
 *     8-deep FIFO with a sticky overrun (cleared by rf_tag_env_rx_start); e16 = the counter at tick 0
 *     (+ an optional anchor error);
 *   - the 16-bit time base (rf_tag_chip_session_start: counter 0), us timer, IRQ masking
 *     (tests/host/mock/hardware/sync.h) with optional injected interrupts while IRQs are enabled;
 *   - rf_tag_tx_chip_at(): the documented late rule (> 1 tick past -> RF_TIMEOUT, nothing sent),
 *     chip 0 at counter == start16, the frame lasts nchips * 40 ticks, the chips decoded back
 *     independently (logic per 16-chip bit, TR1 / SOF / EGT / EOF / tail counts, bytes, CRC_B with
 *     the synth14b bit-serial model); optional "self-reception" lows during the TX.
 * Checked (§13): TR0 timing (first chip = the true PCD EOF rise + TR0, never early, within the env
 * quantisation), the ATQB cache (the 12- and 13-byte forms come from their own buffers, other answers
 * from the encoder buffer), bad-CRC silence, late (a slow personality hook: past TR0 -> as soon as
 * possible but before FWT; past FWT -> dropped), the env restart after every TX (own load-modulation
 * words do not overrun the next frame), field-gap reset, overrun restart, slot draws with
 * Slot-MARKERs, noise, IRQ windows, the clock catch-up. Review fixes (contract §15 "Review fixes"):
 * every malformed-frame path (bad stop bit, EOF with < 3 bytes, an EOF low > 12 etu with an answer
 * pending, an EGT sweep across the decoder's GAP limit that hits the ERR raised at the fall and its
 * re-feed, checked against the decoder's edge times replayed from the pushed words), a 5.0 ms field
 * reset of an ACTIVE and a HALTed PICC, the 1 s idle env re-anchor and the clock-loss session restart.
 * run.sh builds it at both ratios. The engine reads no rf_board pin itself (the HAL does): one board. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14b_tag_engine.h"
#include "iso14b_china2.h"
#include "iso14b_cmd.h"
#include "iso14b_codec.h"
#include "iso14b_frame.h"
#include "iso14b_picc.h"
#include "hal/rf_tag.h"
#include "hal/rf_capture.h"
#include "rf_engine.h"
#include "rf_ratio.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"
#include "rf_rx_env_defs.h"
#include "synth14b.h"
#if RF2040_APP
#include "app/rf_arena.h"
#endif

#define CPF ((uint64_t)RF_SYS_PER_FC)
#define CPT ((uint64_t)RF_SYS_PER_TAG_TICK)
#define TPF 5u   /* ticks per 1/fc */
/* reader frame spacing after an answered frame: TR0 + the answer (ATQB 1.7 ms, 12 bytes 1.4 ms) + TR2 */
#define GAP_ATQB_US 2600u
#define GAP_ANS_US  2200u
static uint32_t cyc_us(uint64_t c) { return (uint32_t)(c * 1000u / RF_SYSCLK_KHZ_NOMINAL); }
static uint64_t us_cyc(uint64_t us) { return us * RF_SYSCLK_KHZ_NOMINAL / 1000u; }

int g_irq_depth, g_irq_errors;
static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 40) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------- simulated hardware ---------------- */
static uint64_t g_cyc;
static sim_timer_t g_timer;

static uint64_t g_irq_at = UINT64_MAX, g_irq_dur;
static uint32_t g_irqs_taken;
static uint64_t g_irq_taken_cyc;
static void tick_cost(uint32_t c)
{
    g_cyc += c;
    if (g_irq_depth == 0 && g_cyc >= g_irq_at) {
        g_irq_taken_cyc = g_cyc;
        g_cyc += g_irq_dur;
        g_irq_at = UINT64_MAX;
        g_irqs_taken++;
    }
}

sim_timer_t *sim_timer(void)
{
    tick_cost(10);
    g_timer.timerawl = cyc_us(g_cyc);
    return &g_timer;
}

/* comparator LOW intervals [f, r) in cycles, sorted, disjoint (UINT64_MAX r = never rises) */
#define MAXL 8192
static uint64_t g_lf[MAXL], g_lr[MAXL];
static size_t g_nl;
static bool g_env_dirty;

static void add_low(uint64_t f, uint64_t r)
{
    if (g_nl >= MAXL || r <= f) { CHECK(g_nl < MAXL, "low table full"); return; }
    size_t i = g_nl;
    while (i > 0 && g_lf[i - 1] > f) { g_lf[i] = g_lf[i - 1]; g_lr[i] = g_lr[i - 1]; i--; }
    g_lf[i] = f;
    g_lr[i] = r;
    g_nl++;
    /* merge overlaps */
    size_t k = 0;
    for (size_t j = 1; j < g_nl; j++) {
        if (g_lf[j] <= g_lr[k]) { if (g_lr[j] > g_lr[k]) g_lr[k] = g_lr[j]; }
        else { k++; g_lf[k] = g_lf[j]; g_lr[k] = g_lr[j]; }
    }
    g_nl = k + 1;
    g_env_dirty = true;
}

/* time base + session */
static uint64_t g_sess_cyc;
static bool g_sess;
static uint32_t g_sess_starts, g_stops;
static uint32_t sess_tick(void) { return (uint32_t)((g_cyc - g_sess_cyc) / CPT); }

/* env meter */
#define GEFF ISO14B_TAG_ENV_GAP_TICKS
static bool g_env_on;
static uint64_t g_env_en;          /* enable cycle */
static uint32_t g_env_T;           /* prefix sum of the last generated word (env ticks) */
static uint32_t g_env_pos;         /* search position (env ticks) */
static bool g_env_run;             /* after a START */
static bool g_env_first;           /* no word yet */
static uint32_t g_fifo[8], g_fifo_t[8], g_fn, g_fh;
static bool g_env_ovr;
static uint64_t g_force_ovr_at = UINT64_MAX;
static uint32_t g_env_starts, g_env_words, g_env_err_ticks;
static int32_t g_e16_err;          /* anchor error injected into e16 (ticks) */
static bool g_next_ok;
static uint32_t g_next_T, g_next_w, g_next_f;   /* next word; its rise (START) / fall (END) tick */

/* every word the meter pushed (also one lost to an overrun), with the env start it belongs to (1 = the
 * first of the run): replayed through iso14b_env_acc_step by t_frame_errors to know the decoder's edge
 * times exactly */
#define WLOG 4096
static uint32_t g_wlog_w[WLOG], g_wlog_s[WLOG], g_nwlog;

static uint32_t tick_up(uint64_t c)   /* first env tick at/after cycle c */
{
    if (c <= g_env_en) return 0;
    return (uint32_t)((c - g_env_en + CPT - 1u) / CPT);
}

static uint32_t env_now(void) { return (uint32_t)((g_cyc - g_env_en) / CPT); }

/* the next word after the current state, or false (none: endless low / no more lows) */
static bool env_next(uint32_t *T, uint32_t *w)
{
    if (!g_env_run) {
        /* START at the first high sample at/after pos */
        uint32_t rise = g_env_pos;
        for (size_t i = 0; i < g_nl; i++) {
            if (g_lr[i] != UINT64_MAX && tick_up(g_lr[i]) <= g_env_pos) continue;
            if (tick_up(g_lf[i]) > g_env_pos) break;
            if (g_lr[i] == UINT64_MAX) return false;
            rise = tick_up(g_lr[i]);
            break;
        }
        const uint32_t base = g_env_first ? 0u : g_env_T;
        const uint32_t c = (rise - base + 3u) / 4u;
        *T = base + 4u * c;
        *w = RF_RX_ENV_KIND_START | c;
        g_next_f = rise;
        return true;
    }
    for (size_t i = 0; i < g_nl; i++) {
        const uint32_t f = tick_up(g_lf[i]);
        if (f < g_env_pos) continue;
        const uint32_t r = g_lr[i] == UINT64_MAX ? UINT32_MAX : tick_up(g_lr[i]);
        if (r - f < GEFF) continue;   /* too short to end a run */
        const uint32_t target = f - 1u + GEFF;
        const uint32_t c = (target - g_env_T - RF_RX_ENV_OFFSET_END) / 4u;
        *T = g_env_T + RF_RX_ENV_OFFSET_END + 4u * c;
        *w = c;
        g_next_f = f;
        return true;
    }
    return false;
}

static void env_gen(void)
{
    if (!g_env_on) return;
    const uint32_t now = env_now();
    for (;;) {
        if (!g_next_ok || g_env_dirty) {
            g_env_dirty = false;
            g_next_ok = env_next(&g_next_T, &g_next_w);
            if (!g_next_ok) return;
        }
        if (g_next_T + 1u > now) return;
        /* the word is pushed */
        if (g_fn >= 8u) {
            g_env_ovr = true;
        } else {
            g_fifo[(g_fh + g_fn) & 7u] = g_next_w;
            g_fifo_t[(g_fh + g_fn) & 7u] = g_next_T;
            g_fn++;
        }
        g_env_words++;
        if (g_nwlog < WLOG) {
            g_wlog_w[g_nwlog] = g_next_w;
            g_wlog_s[g_nwlog] = g_env_starts;
            g_nwlog++;
        }
        g_env_first = false;
        g_env_T = g_next_T;
        g_env_run = (g_next_w & RF_RX_ENV_KIND_START) != 0u;
        g_env_pos = g_next_f;   /* START: the rise; END: the fall (inside the low) */
        g_next_ok = false;
    }
}

/* ---- HAL mocks ---- */
bool rf_engine_init(void) { return true; }
bool rf_tag_init(void) { return true; }
/* M3 (docs/m3-design.md §3.6): the PIO1 SM2 owner / release model of tag.c */
static rf_tag_sm2_t g_sm2_owner;
static uint32_t g_sm2_releases, g_env_releases;
rf_tag_sm2_t rf_tag_sm2_owner(void) { return g_sm2_owner; }
void rf_tag_sm2_release(void) { g_sm2_owner = RF_TAG_SM2_NONE; g_sm2_releases++; }
void rf_tag_env_rx_release(void) { g_env_releases++; }
bool rf_tag_chip_init(void) { g_sm2_owner = RF_TAG_SM2_CHIP8; return true; }
bool rf_tag_env_rx_init(void) { return true; }
uint32_t rf_capture_env_count_cycles(void) { return RF_RX_ENV_COUNT_CYCLES; }
uint32_t rf_capture_env_offset_start(void) { return RF_RX_ENV_OFFSET_START; }
uint32_t rf_capture_env_offset_end(void) { return RF_RX_ENV_OFFSET_END; }
void rf_field_off(void) { tick_cost(20); }

void rf_tag_chip_session_start(void)
{
    tick_cost(60);
    g_sess_cyc = g_cyc;
    g_sess = true;
    g_sess_starts++;
}

void rf_tag_rx_stop(void) { tick_cost(30); g_sess = false; g_stops++; }

uint16_t rf_tag_env_rx_start(uint32_t gap_ticks)
{
    CHECK(gap_ticks == ISO14B_TAG_ENV_GAP_TICKS, "env gap %u", (unsigned)gap_ticks);
    CHECK(g_irq_depth > 0, "env start with IRQs masked");
    tick_cost(40);
    const uint16_t e16 = (uint16_t)(sess_tick() + (uint32_t)g_e16_err);
    g_env_en = g_sess_cyc + (uint64_t)sess_tick() * CPT;   /* SM tick 0 on the tick grid */
    g_env_on = true;
    g_env_T = 0;
    g_env_pos = 0;
    g_env_run = false;
    g_env_first = true;
    g_fn = g_fh = 0;
    g_env_ovr = false;
    g_next_ok = false;
    g_env_starts++;
    return e16;
}

void rf_tag_env_rx_stop(void) { tick_cost(10); g_env_on = false; }

bool rf_tag_env_rx_pop(uint32_t *word)
{
    tick_cost(8);
    env_gen();
    if (g_fn == 0u) return false;
    *word = g_fifo[g_fh];
    g_fh = (g_fh + 1u) & 7u;
    g_fn--;
    return true;
}

bool rf_tag_env_rx_overrun(void)
{
    tick_cost(4);
    env_gen();
    if (g_cyc >= g_force_ovr_at) { g_env_ovr = true; g_force_ovr_at = UINT64_MAX; }
    return g_env_ovr;
}

uint16_t rf_tag_now16(void) { tick_cost(6); return (uint16_t)sess_tick(); }

bool rf_tag_rx_level(void)
{
    tick_cost(4);
    for (size_t i = 0; i < g_nl; i++)
        if (g_cyc >= g_lf[i] && g_cyc < g_lr[i]) return false;
    return true;
}

/* ---- TX mock ---- */
typedef struct {
    uint64_t start_cyc;
    uint32_t nchips;
    const uint32_t *words;
    uint8_t  bytes[ISO14B_PICC_TX_MAX + 8u];
    uint32_t len;                     /* wire bytes incl. CRC (0: undecodable) */
    uint32_t tr1, sof0, sof1, eof, tail, egt_bad;
    bool     crc_ok, late, masked;
} txrec_t;
static txrec_t g_tx[64];
static uint32_t g_ntx;
static uint32_t g_self_lows;          /* inject this many 120-tick lows during each TX */
static uint8_t s_ch[ISO14B_PICC_CHIPS_MAX(ISO14B_PICC_TX_MAX + 2u) + 64u];

static bool logic_at(const uint8_t *ch, uint32_t k) { return ch[k] == ((k & 1u) == 0u); }

static void decode_tx(txrec_t *r, const uint8_t *ch, uint32_t n)
{
    uint32_t k = 0;
    r->len = 0;
    while (k < n && logic_at(ch, k)) k++;
    r->tr1 = k;
    uint32_t z = 0;
    while (k < n && !logic_at(ch, k)) { k++; z++; }
    r->sof0 = z;
    uint32_t o = 0;
    while (k < n && logic_at(ch, k)) { k++; o++; }
    r->sof1 = o;
    for (;;) {
        if (k + 160u > n) return;
        /* a character, or the EOF (all 0) */
        uint32_t v = 0;
        bool uni = true;
        for (uint32_t b = 0; b < 10u; b++) {
            const bool l = logic_at(ch, k + 16u * b);
            for (uint32_t j = 1; j < 16u; j++) uni &= logic_at(ch, k + 16u * b + j) == l;
            v |= (uint32_t)l << b;
        }
        if (!uni) { r->egt_bad++; return; }
        if (v == 0u) {
            /* the EOF (logic 0 from k, an even chip) up to the trailing load-off tail */
            uint32_t q = n;
            while (q > k && ch[q - 1u] == 0u) q--;
            r->tail = n - q;
            r->eof = q - k;
            for (uint32_t j = k; j < q; j++)
                if (logic_at(ch, j)) { r->egt_bad++; break; }
            break;
        }
        if ((v & 1u) || !(v & 0x200u)) { r->egt_bad++; return; }
        if (r->len < sizeof r->bytes) r->bytes[r->len++] = (uint8_t)(v >> 1);
        k += 160u;
        while (k < n && logic_at(ch, k) && k + 16u <= n) {
            /* EGT ones (none by default) */
            uint32_t j = 0;
            while (j < 16u && logic_at(ch, k + j)) j++;
            if (j < 16u) break;
            r->egt_bad++;
            k += 16u;
        }
    }
    r->crc_ok = r->len >= 3u && synth14b_crc(r->bytes, r->len - 2u) ==
                                    (uint16_t)(r->bytes[r->len - 2u] | (r->bytes[r->len - 1u] << 8));
}

rf_status_t rf_tag_tx_chip_at(uint16_t start16, const uint32_t *words, uint32_t nchips)
{
    tick_cost(120);   /* preload + late check */
    txrec_t *r = g_ntx < 64 ? &g_tx[g_ntx++] : &g_tx[63];
    memset(r, 0, sizeof *r);
    r->masked = g_irq_depth > 0;
    r->words = words;
    const uint32_t now = sess_tick();
    const int32_t ahead = (int16_t)(uint16_t)(start16 - (uint16_t)now);
    if (ahead < -1 || words == NULL || nchips == 0u || nchips > 65535u) {
        r->late = true;
        return RF_TIMEOUT;
    }
    const uint32_t st = ahead > 0 ? now + (uint32_t)ahead : now;
    r->start_cyc = g_sess_cyc + (uint64_t)st * CPT;
    r->nchips = nchips;
    synth14b_unpack(words, nchips, s_ch);
    decode_tx(r, s_ch, nchips);
    const uint64_t end = r->start_cyc + (uint64_t)nchips * ISO14B_CHIP_TICKS * CPT;
    for (uint32_t i = 0; i < g_self_lows; i++) {
        const uint64_t f = r->start_cyc + (uint64_t)(400u + 300u * i) * CPT;
        if (f + 120u * CPT < end) add_low(f, f + 120u * CPT);
    }
    if (g_cyc < end + 4u * CPT) g_cyc = end + 4u * CPT;
    env_gen();   /* the meter kept running during the TX */
    return RF_OK;
}

/* ---------------- reader frames ---------------- */

static rf_action_t s_act[ISO14B_PCD_ACTIONS_MAX];
static uint8_t s_q[16384];

/* Schedule the PCD frame data[n] (+ CRC_B ^ crc_xor) with its first unit at cycle c0 (tick grid of the
 * session start). Returns the true EOF rise (cycles). */
static uint64_t send(uint64_t c0, const uint8_t *data, uint32_t n, uint16_t crc_xor)
{
    uint8_t wire[ISO14B_FRAME_MAX];
    const uint32_t wn = synth14b_frame(data, n, crc_xor, wire, sizeof wire);
    const size_t na = iso14b_pcd_encode(wire, wn, NULL, s_act, ISO14B_PCD_ACTIONS_MAX);
    CHECK(na > 0, "encode");
    const uint32_t nq = synth14b_actions_q(s_act, (uint32_t)na, s_q, sizeof s_q);
    const uint64_t qc = (uint64_t)SYNTH14B_Q_TICKS * CPT;
    uint64_t rise = c0;
    for (uint32_t k = 0; k < nq;) {
        if (s_q[k]) { k++; continue; }
        uint32_t j = k;
        while (j < nq && !s_q[j]) j++;
        add_low(c0 + k * qc, c0 + j * qc);
        rise = c0 + j * qc;
        k = j;
    }
    CHECK(s_q[nq - 1u] == 1u && rise == c0 + (uint64_t)(nq - 1u) * qc, "EOF rise one unit before the end");
    return rise;
}

static uint64_t sendb(uint64_t c0, const uint8_t *d, uint32_t n) { return send(c0, d, n, 0); }

/* ---------------- harness ---------------- */

static const uint8_t UID[8] = { 0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE };
static iso14b_card_t g_card;
static iso14b_picc_t g_picc;
static const uint8_t WUPB1[3] = { 0x05, 0x00, 0x08 };
static const uint8_t REQB1[3] = { 0x05, 0x00, 0x00 };
static const uint8_t ATTRIB[9] = { 0x1D, 0, 0, 0, 0, 0x00, 0x02, 0x00, 0x00 };
static const uint8_t GETUID[5] = { 0x00, 0x36, 0x00, 0x00, 0x08 };
static const uint8_t HLTB[5] = { 0x50, 0, 0, 0, 0 };

static void reset_world(void)
{
    g_cyc = 1000;
    g_nl = 0;
    g_sess = false;
    g_env_on = false;
    g_force_ovr_at = UINT64_MAX;
    g_ntx = 0;
    g_self_lows = 0;
    g_irq_at = UINT64_MAX;
    g_irqs_taken = 0;
    g_sess_starts = g_stops = g_env_starts = g_env_words = 0;
    g_nwlog = 0;
    g_irq_depth = 0;
    g_irq_errors = 0;
    g_e16_err = 0;
    (void)g_env_err_ticks;
    iso14b_china2_card(&g_card, UID);
    iso14b_picc_init(&g_picc, &g_card, 0x1234u);
}

static iso14b_tag_stats_t run(uint32_t ms)
{
    iso14b_tag_stats_t st;
    const rf_status_t r = iso14b_tag_engine_run(&g_picc, ms * 1000u, &st);
    CHECK(r == RF_OK, "run: %s", rf_status_str(r));
    CHECK(g_irq_depth == 0 && g_irq_errors == 0, "IRQ nesting: depth %d errors %d", g_irq_depth, g_irq_errors);
    CHECK(g_stops >= 1 && !g_env_on, "session and env meter stopped at the end");
    return st;
}

/* the session starts right at the run start: frames are placed on its tick grid */
static uint64_t at_us(uint32_t us) { return g_cyc + 200u * CPT + (us_cyc(us) / CPT) * CPT; }

/* answer to a frame whose EOF rose at rise_cyc: first chip = rise + TR0 (+ the env quantisation and
 * the anchor error, never early), the expected bytes (no CRC) and the §2.3 chip counts */
static void check_tx(const txrec_t *r, uint64_t rise_cyc, const uint8_t *want, uint32_t wn, uint32_t extra_ticks,
                     const char *what)
{
    const int64_t d = ((int64_t)r->start_cyc - (int64_t)rise_cyc) / (int64_t)CPT;
    const int64_t lo = (int64_t)ISO14B_PICC_TR0_NFC * TPF;
    CHECK(!r->late && d >= lo && d <= lo + 4 + (int64_t)extra_ticks,
          "%s: first chip %+lld ticks after the EOF rise (TR0 %lld, +%u allowed)", what, (long long)d,
          (long long)lo, (unsigned)(4u + extra_ticks));
    CHECK(d >= (int64_t)(ISO14B_TR0_MIN_NFC + 128u) * TPF, "%s: TR0 >= TR0min + 128/fc", what);
    CHECK(r->len == wn + 2u && r->crc_ok && memcmp(r->bytes, want, wn) == 0, "%s: answer %u bytes crc %d", what,
          (unsigned)r->len, r->crc_ok);
    CHECK(r->tr1 == ISO14B_PICC_TR1_CHIPS && r->sof0 == ISO14B_PICC_SOF0_CHIPS && r->sof1 == ISO14B_PICC_SOF1_CHIPS &&
              r->tail == ISO14B_PICC_TAIL_CHIPS && r->egt_bad == 0u,
          "%s: chips tr1 %u sof %u/%u tail %u egt_bad %u", what, (unsigned)r->tr1, (unsigned)r->sof0,
          (unsigned)r->sof1, (unsigned)r->tail, (unsigned)r->egt_bad);
    CHECK(r->eof >= ISO14B_PICC_EOF_CHIPS - 1u && r->eof <= ISO14B_PICC_EOF_CHIPS + 1u, "%s: EOF %u chips", what,
          (unsigned)r->eof);
    CHECK(r->masked, "%s: TX with IRQs masked", what);
}

static void atqb_of(const iso14b_card_t *c, uint8_t *b, uint32_t *n, bool ext)
{
    b[0] = 0x50;
    memcpy(b + 1, c->pupi, 4);
    memcpy(b + 5, c->app, 4);
    const uint32_t pl = (c->proto_len == 4u && ext) ? 4u : 3u;
    memcpy(b + 9, c->proto, pl);
    *n = 9u + pl;
}

static void t_flow(void)
{
    reset_world();
    uint8_t aq[13];
    uint32_t an = 0;
    atqb_of(&g_card, aq, &an, false);
    const uint64_t e1 = sendb(at_us(300), WUPB1, 3);
    const uint64_t e2 = sendb(e1 + us_cyc(GAP_ATQB_US), ATTRIB, 9);
    const uint64_t e3 = sendb(e2 + us_cyc(GAP_ANS_US), GETUID, 5);
    const uint64_t e4 = sendb(e3 + us_cyc(GAP_ANS_US), HLTB, 5);
    const uint64_t e5 = sendb(e4 + us_cyc(GAP_ANS_US), REQB1, 3);   /* HALT: REQB ignored */
    const uint64_t e6 = sendb(e5 + us_cyc(GAP_ANS_US), WUPB1, 3);   /* HALT: WUPB wakes */
    iso14b_tag_stats_t st = run(18);
    CHECK(st.frames == 6 && st.crc_err == 0 && st.frame_err == 0, "flow: frames %u crc %u fe %u", st.frames,
          st.crc_err, st.frame_err);
    CHECK(st.answered == 5 && st.atqb == 2 && st.late == 0 && st.ignored == 1,
          "flow: answered %u atqb %u late %u ignored %u", st.answered, st.atqb, st.late, st.ignored);
    CHECK(g_ntx == 5, "flow: %u TX", g_ntx);
    CHECK(st.rx_overrun == 0 && st.field_resets == 0, "flow: no restarts");
    if (g_ntx >= 5) {
        static const uint8_t a0[1] = { 0x00 };
        uint8_t uid[10];
        memcpy(uid, UID, 8);
        uid[8] = 0x90;
        uid[9] = 0x00;
        check_tx(&g_tx[0], e1, aq, an, 0, "ATQB");
        check_tx(&g_tx[1], e2, a0, 1, 0, "ATTRIB answer");
        check_tx(&g_tx[2], e3, uid, 10, 0, "CHINA_II UID");
        check_tx(&g_tx[3], e4, a0, 1, 0, "HLTB answer");
        check_tx(&g_tx[4], e6, aq, an, 0, "ATQB after the wake-up");
        /* ATQB cache [O-S4.4]: both ATQBs from the cached buffer, the others from the encoder buffer */
        CHECK(g_tx[0].words == g_tx[4].words && g_tx[0].words != g_tx[1].words && g_tx[1].words == g_tx[2].words,
              "ATQB from the cache, other answers from the encoder buffer");
    }
    CHECK(g_picc.state == ISO14B_ST_READY_DECL, "flow: final state %u", g_picc.state);
    /* the env meter restarted after every TX (+ the session start) */
    CHECK(g_env_starts == 1u + 5u, "env starts %u (1 + one per TX)", g_env_starts);
}

static void t_ext_atqb(void)
{
    /* a 4-byte-ProtInfo card: the 13-byte form to a WUPB with b5 = 1, the 12-byte one to b5 = 0, each
     * from its own cache */
    reset_world();
    static const uint8_t pupi[4] = { 0xA1, 0xB2, 0xC3, 0xD4 };
    iso14b_generic_card(&g_card, pupi);
    g_card.proto[3] = 0x10;
    g_card.proto_len = 4;
    iso14b_picc_init(&g_picc, &g_card, 5u);
    static const uint8_t WUPB_EXT[3] = { 0x05, 0x00, 0x18 };
    uint8_t a12[13], a13[13];
    uint32_t n12 = 0, n13 = 0;
    atqb_of(&g_card, a12, &n12, false);
    atqb_of(&g_card, a13, &n13, true);
    const uint64_t e1 = sendb(at_us(300), WUPB_EXT, 3);
    const uint64_t e2 = sendb(e1 + us_cyc(GAP_ATQB_US), WUPB1, 3);
    const uint64_t e3 = sendb(e2 + us_cyc(GAP_ATQB_US), WUPB_EXT, 3);
    iso14b_tag_stats_t st = run(10);
    CHECK(st.answered == 3 && st.atqb == 3 && g_ntx == 3, "ext: answered %u atqb %u tx %u", st.answered, st.atqb,
          g_ntx);
    if (g_ntx >= 3) {
        check_tx(&g_tx[0], e1, a13, n13, 0, "13-byte ATQB");
        check_tx(&g_tx[1], e2, a12, n12, 0, "12-byte ATQB");
        check_tx(&g_tx[2], e3, a13, n13, 0, "13-byte ATQB again");
        CHECK(g_tx[0].words == g_tx[2].words && g_tx[0].words != g_tx[1].words, "one cache per form");
    }
#if RF2040_APP
    /* Another RF operation can overwrite both ATQB waveforms between runs. */
    memset(&rf_arena, 0xA5, sizeof rf_arena);
    const uint64_t e4 = sendb(at_us(300), WUPB1, 3);
    const uint64_t e5 = sendb(e4 + us_cyc(GAP_ATQB_US), WUPB_EXT, 3);
    st = run(8);
    CHECK(st.atqb == 2 && g_ntx == 5, "ATQB after arena reuse: %u answers", st.atqb);
    if (g_ntx >= 5) {
        check_tx(&g_tx[3], e4, a12, n12, 0, "12-byte ATQB after arena reuse");
        check_tx(&g_tx[4], e5, a13, n13, 0, "13-byte ATQB after arena reuse");
    }
#endif
    /* the ATTRIB answer comes from the encoder buffer: neither cache is that buffer */
    reset_world();
    iso14b_generic_card(&g_card, pupi);
    g_card.proto[3] = 0x10;
    g_card.proto_len = 4;
    iso14b_picc_init(&g_picc, &g_card, 5u);
    uint8_t att[9];
    memcpy(att, ATTRIB, sizeof att);
    memcpy(att + 1, pupi, 4);
    const uint64_t f1 = sendb(at_us(300), WUPB_EXT, 3);
    const uint64_t f2 = sendb(f1 + us_cyc(GAP_ATQB_US), att, 9);
    (void)f2;
    st = run(8);
    CHECK(st.answered == 2 && st.atqb == 1 && g_ntx == 2 && g_tx[1].len == 3u, "ext + ATTRIB: answered %u tx %u",
          st.answered, g_ntx);
    if (g_ntx >= 2)
        CHECK(g_tx[0].words != g_tx[1].words, "the 13-byte ATQB from its cache, not the encoder buffer");
}

static void t_slots(void)
{
    /* REQB with N = 16: the card draws R; it answers only the matching Slot-MARKER */
    reset_world();
    iso14b_picc_init(&g_picc, &g_card, 0xBEEFu);
    /* predict R with a host copy of the PICC */
    iso14b_picc_t ref;
    iso14b_picc_init(&ref, &g_card, 0xBEEFu);
    static const uint8_t REQB16[3] = { 0x05, 0x00, 0x04 };
    iso14b_ans_t a;
    iso14b_picc_prepare(&ref, REQB16, 3, &a);
    const uint32_t R = a.kind == ISO14B_ANS_ATQB ? 1u : a.slot;
    uint64_t c = at_us(300);
    const uint64_t e1 = sendb(c, REQB16, 3);
    uint64_t want = R == 1u ? e1 : 0;
    c = e1 + us_cyc(GAP_ATQB_US);
    for (uint32_t s = 2; s <= 16; s++) {
        uint8_t m;
        (void)iso14b_build_slot_marker(&m, (uint8_t)s);
        const uint64_t e = sendb(c, &m, 1);
        if (s == R) want = e;
        c = e + us_cyc(GAP_ATQB_US);
    }
    iso14b_tag_stats_t st = run((uint32_t)cyc_us(c - g_cyc) / 1000u + 3u);
    CHECK(st.frames == 16 && st.answered == 1 && st.atqb == 1 && st.ignored == 15,
          "slots (R = %u): frames %u answered %u ignored %u", (unsigned)R, st.frames, st.answered, st.ignored);
    uint8_t aq[13];
    uint32_t an = 0;
    atqb_of(&g_card, aq, &an, false);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], want, aq, an, 0, "ATQB in slot R");
}

static void t_crc_and_noise(void)
{
    reset_world();
    const uint64_t e1 = send(at_us(300), WUPB1, 3, 0x0100);    /* bad CRC: silent */
    const uint64_t e2 = sendb(e1 + us_cyc(1000), WUPB1, 3);
    /* noise: lone short lows (40..600 ticks, never an SOF) */
    uint64_t c = e2 + us_cyc(GAP_ANS_US);
    for (int i = 0; i < 30; i++) {
        const uint64_t len = (uint64_t)(40u + 19u * (uint32_t)i) * CPT;
        add_low(c, c + len);
        c += us_cyc(37);
    }
    /* a bare SOF (10.5 etu low, then high: no start bit follows): SOF_HI times out back to HUNT, which is
     * no frame (malformed frames: t_frame_errors) */
    add_low(c + us_cyc(100), c + us_cyc(100) + 6720u * CPT);   /* 10.5 etu low */
    iso14b_tag_stats_t st = run(6);
    CHECK(st.crc_err == 1 && st.answered == 1 && g_ntx == 1, "crc: crc %u answered %u tx %u", st.crc_err,
          st.answered, g_ntx);
    uint8_t aq[13];
    uint32_t an = 0;
    atqb_of(&g_card, aq, &an, false);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], e2, aq, an, 0, "the clean WUPB after a bad one");
    CHECK(st.frames == 2 && st.frame_err == 0 && st.field_resets == 0,
          "noise: frames %u (the bad and the good WUPB) frame_err %u field_resets %u", st.frames, st.frame_err,
          st.field_resets);
}

/* a personality that burns mock time (a slow flash hook) */
static uint64_t g_hook_cost;
static uint32_t slow_hook(void *ctx, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t max)
{
    g_cyc += g_hook_cost;
    return iso14b_china2_frame(ctx, in, n, out, max);
}

static void t_late(void)
{
    /* 200 us in the hook (> TR0 = 85 us, < FWT(FWI 8)): sent as soon as possible, after TR0; pass 2:
     * 400 us with FWI 4 (4.8 ms): sent (the ATQB deadline, 297 us, is not the one of other answers) */
    for (int pass = 0; pass < 3; pass++) {
        reset_world();
        g_card.on_frame = slow_hook;
        g_card.proto[2] = pass == 0 ? 0x80u : pass == 1 ? 0x00u : 0x40u;   /* FWI 8 (77 ms) / 0 (302 us) / 4 */
        g_hook_cost = pass == 0 ? us_cyc(200) : us_cyc(400);
        const uint64_t e1 = sendb(at_us(300), WUPB1, 3);
        const uint64_t e2 = sendb(e1 + us_cyc(GAP_ATQB_US), ATTRIB, 9);
        const uint64_t e3 = sendb(e2 + us_cyc(GAP_ANS_US), GETUID, 5);
        (void)e3;
        iso14b_tag_stats_t st = run(9);
        if (pass == 2) {
            CHECK(st.answered == 3 && st.late == 0 && g_ntx == 3, "FWI 4, 400 us: answered %u late %u tx %u",
                  st.answered, st.late, g_ntx);
        } else if (pass == 0) {
            CHECK(st.answered == 3 && st.late == 0 && g_ntx == 3, "slow hook: answered %u late %u tx %u",
                  st.answered, st.late, g_ntx);
            if (g_ntx >= 3) {
                const int64_t d = ((int64_t)g_tx[2].start_cyc - (int64_t)e3) / (int64_t)CPT;
                CHECK(d > (int64_t)ISO14B_PICC_TR0_NFC * TPF && d <= (int64_t)(us_cyc(260) / CPT),
                      "slow hook: answer %lld ticks after the EOF (> TR0, as soon as ready)", (long long)d);
                CHECK(g_tx[2].len == 12u && g_tx[2].crc_ok, "slow hook: the UID answer");
            }
            CHECK(g_picc.state == ISO14B_ST_ACTIVE, "state ACTIVE");
        } else {
            /* 400 us > FWT(FWI 0) = 4096/fc = 302 us: dropped, not sent late */
            CHECK(st.answered == 2 && st.late == 1 && g_ntx == 2, "past FWT: answered %u late %u tx %u",
                  st.answered, st.late, g_ntx);
            CHECK(g_picc.state == ISO14B_ST_ACTIVE, "commit(false) keeps ACTIVE");
        }
    }
}

static void t_env_restart(void)
{
    /* own load modulation: 120-tick lows during every TX (each pushes END + START: the 8-deep FIFO
     * overflows during a long answer). The env restart after the TX discards them: no overrun, the
     * next frames are answered. */
    reset_world();
    g_self_lows = 40;
    const uint64_t e1 = sendb(at_us(300), WUPB1, 3);
    const uint64_t e2 = sendb(e1 + us_cyc(GAP_ATQB_US), ATTRIB, 9);
    const uint64_t e3 = sendb(e2 + us_cyc(GAP_ANS_US), GETUID, 5);
    const uint64_t e4 = sendb(e3 + us_cyc(GAP_ANS_US), HLTB, 5);
    iso14b_tag_stats_t st = run(12);
    CHECK(st.answered == 4 && st.rx_overrun == 0 && st.frame_err == 0 && st.late == 0,
          "env restart: answered %u overrun %u fe %u late %u", st.answered, st.rx_overrun, st.frame_err, st.late);
    CHECK(g_env_starts == 5u, "env starts %u", g_env_starts);
    if (g_ntx >= 4)
        check_tx(&g_tx[3], e4, (const uint8_t[]){ 0x00 }, 1, 0, "HLTB after self-reception");
}

static void t_resets(void)
{
    /* field gap: ACTIVE, 8 ms without field -> IDLE: the UID command is ignored afterwards */
    for (int gap = 0; gap < 2; gap++) {
        reset_world();
        const uint64_t e1 = sendb(at_us(300), WUPB1, 3);
        const uint64_t e2 = sendb(e1 + us_cyc(GAP_ATQB_US), ATTRIB, 9);
        uint64_t c = e2 + us_cyc(GAP_ANS_US);
        if (gap) {
            add_low(c, c + us_cyc(8000));
            c += us_cyc(10000);
        }
        const uint64_t e3 = sendb(c, GETUID, 5);
        (void)e3;
        iso14b_tag_stats_t st = run(gap ? 20 : 10);
        CHECK(st.field_resets == (uint32_t)gap, "gap %d: field resets %u", gap, st.field_resets);
        CHECK(st.answered == (gap ? 2u : 3u), "gap %d: answered %u", gap, st.answered);
        CHECK(g_picc.state == (gap ? ISO14B_ST_IDLE : ISO14B_ST_ACTIVE), "gap %d: state %u", gap, g_picc.state);
        if (gap)
            CHECK(g_sess_starts >= 2, "gap: session restarted (%u)", g_sess_starts);
    }

    /* overrun: env restart, the next frame still answered */
    reset_world();
    g_force_ovr_at = g_cyc + us_cyc(500);
    const uint64_t f1 = sendb(at_us(2000), WUPB1, 3);
    iso14b_tag_stats_t st = run(5);
    CHECK(st.rx_overrun == 1 && st.answered == 1, "overrun: %u answered %u", st.rx_overrun, st.answered);
    uint8_t aq[13];
    uint32_t an = 0;
    atqb_of(&g_card, aq, &an, false);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], f1, aq, an, 0, "after the overrun");
}

static void t_anchor_and_irq(void)
{
    uint8_t aq[13];
    uint32_t an = 0;
    /* e16 anchor error +-1 tick (O-S3-1 bound): the answer moves with it, never more than 1 tick early */
    for (int err = -1; err <= 1; err++) {
        reset_world();
        g_e16_err = err;
        atqb_of(&g_card, aq, &an, false);
        const uint64_t e1 = sendb(at_us(300), WUPB1, 3);
        iso14b_tag_stats_t st = run(3);
        CHECK(st.answered == 1, "anchor %+d: answered %u", err, st.answered);
        if (g_ntx >= 1) {
            const int64_t d = ((int64_t)g_tx[0].start_cyc - (int64_t)e1) / (int64_t)CPT;
            const int64_t lo = (int64_t)ISO14B_PICC_TR0_NFC * TPF;
            CHECK(d >= lo + err && d <= lo + 4 + err, "anchor %+d: first chip %+lld ticks after the EOF", err,
                  (long long)(d - lo));
        }
    }
    /* a 1 ms interrupt while hunting: the 32-bit clock catches up, the answer is on time */
    reset_world();
    atqb_of(&g_card, aq, &an, false);
    g_irq_at = g_cyc + us_cyc(100);
    g_irq_dur = us_cyc(1000);
    const uint64_t e1 = sendb(at_us(1500), WUPB1, 3);
    iso14b_tag_stats_t st = run(4);
    CHECK(g_irqs_taken == 1 && st.clock_catchups >= 1, "irq: taken %u catch-ups %u", g_irqs_taken,
          st.clock_catchups);
    CHECK(st.answered == 1 && st.late == 0, "irq: answered %u late %u", st.answered, st.late);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], e1, aq, an, 0, "after a clock catch-up");
    /* an interrupt scheduled inside the frame is held off until the TX end (IRQs masked from the SOF) */
    reset_world();
    atqb_of(&g_card, aq, &an, false);
    const uint64_t h1 = sendb(at_us(300), WUPB1, 3);
    g_irq_at = h1 - us_cyc(200);
    g_irq_dur = us_cyc(500);
    st = run(3);
    CHECK(st.answered == 1 && st.late == 0, "masked: answered %u late %u", st.answered, st.late);
    if (g_ntx >= 1) {
        check_tx(&g_tx[0], h1, aq, an, 0, "interrupt held off");
        CHECK(g_irqs_taken == 1 && g_cyc > g_tx[0].start_cyc, "the interrupt ran after the TX");
    }
    /* a frame without an answer (HLTB to an IDLE card) unmasks at its end: an interrupt due 1 ms later
     * runs before the next frame starts */
    reset_world();
    atqb_of(&g_card, aq, &an, false);
    const uint64_t i1 = sendb(at_us(300), HLTB, 5);
    g_irq_at = i1 + us_cyc(1000);
    g_irq_dur = us_cyc(100);
    const uint64_t i2c = i1 + us_cyc(3000);
    const uint64_t i2 = sendb(i2c, WUPB1, 3);
    st = run(6);
    CHECK(st.answered == 1 && st.ignored == 1, "unmask: answered %u ignored %u", st.answered, st.ignored);
    CHECK(g_irqs_taken == 1 && g_irq_taken_cyc < i2c, "unmask: interrupt taken %lld us before the next frame",
          (long long)(((int64_t)i2c - (int64_t)g_irq_taken_cyc) / (int64_t)us_cyc(1)));
    if (g_ntx >= 1)
        check_tx(&g_tx[0], i2, aq, an, 0, "after the unmasked gap");
}

/* ---- malformed frames, field reset, long idle, clock loss (review fixes, contract §15 "Review fixes") ---- */

#define ETU_CYC ((uint64_t)ISO14B_ETU_TICKS * CPT)

/* comparator lows for a bit string from cycle c, one etu per digit ('0' low, '1' high, others skipped);
 * returns the cycle after the last digit */
static uint64_t bits(uint64_t c, const char *b)
{
    for (; *b; b++) {
        if (*b == '0') {
            add_low(c, c + ETU_CYC);
            c += ETU_CYC;
        } else if (*b == '1') {
            c += ETU_CYC;
        }
    }
    return c;
}

/* a raw PCD frame from cycle c: SOF 10 + 2 etu, the bytes as characters (no EGT, no CRC added), EOF 10 etu;
 * returns the EOF rise */
static uint64_t raw_frame(uint64_t c, const uint8_t *d, uint32_t n)
{
    c = bits(c, "0000000000 11");
    for (uint32_t i = 0; i < n; i++) {
        char ch[11];
        ch[0] = '0';
        for (uint32_t b = 0; b < 8u; b++) ch[1u + b] = (char)('0' + ((d[i] >> b) & 1u));
        ch[9] = '1';
        ch[10] = 0;
        c = bits(c, ch);
    }
    return bits(c, "0000000000");
}

/* the decoder's fall times (END - G_eff) of env start number sess (1 = the run's first), from the pushed
 * words replayed through the firmware's own accumulator; returns their count (at most max stored) */
static uint32_t falls_of(uint32_t sess, uint32_t *f, uint32_t max)
{
    iso14b_env_acc_t a;
    iso14b_env_acc_init(&a, RF_RX_ENV_COUNT_CYCLES, RF_RX_ENV_OFFSET_START, RF_RX_ENV_OFFSET_END);
    uint32_t n = 0;
    for (uint32_t i = 0; i < g_nwlog; i++) {
        if (g_wlog_s[i] != sess) continue;
        iso14b_env_ev_t ev;
        iso14b_env_acc_step(&a, g_wlog_w[i], &ev);
        if (!ev.start) {
            if (n < max) f[n] = ev.t - GEFF;
            n++;
        }
    }
    return n;
}

static void t_frame_errors(void)
{
    /* Every malformed-frame path of the engine (ISO14B_DEC_ERR, and an EOF with < 3 bytes), each followed
     * by a good frame that must be answered on TR0. */
    uint8_t aq[13];
    uint32_t an = 0;
    const uint32_t E = ISO14B_ETU_TICKS;
    const uint32_t egt_lim = ISO14B_TAG_RX_EGT_MAX_ETU * E + E / 2u;   /* the decoder's GAP limit, ticks */

    /* (a) bad stop bit: a character "0 11111111 0" (the stop-bit sample low, not all-0: no EOF) -> ERR, no
     * answer; the WUPB 500 us later is answered */
    reset_world();
    atqb_of(&g_card, aq, &an, false);
    const uint64_t a0 = bits(at_us(300), "0000000000 11 0 11111111 0 1");
    const uint64_t a1 = sendb(a0 + us_cyc(500), WUPB1, 3);
    iso14b_tag_stats_t st = run(4);
    CHECK(st.frames == 2 && st.frame_err == 1 && st.crc_err == 0 && st.answered == 1 && st.late == 0 &&
              st.ignored == 0 && g_ntx == 1,
          "bad stop bit: frames %u fe %u crc %u answered %u late %u tx %u", st.frames, st.frame_err, st.crc_err,
          st.answered, st.late, g_ntx);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], a1, aq, an, 0, "WUPB after a bad stop bit");
    CHECK(g_picc.state == ISO14B_ST_READY_DECL, "bad stop bit: state %u", g_picc.state);

    /* (c) a well-formed 2-byte frame (05 00, no CRC): EOF with len < 3 -> frame_err, no answer, no PICC
     * call; the WUPB after it is answered */
    reset_world();
    static const uint8_t two[2] = { 0x05, 0x00 };
    const uint64_t c0 = raw_frame(at_us(300), two, 2);
    const uint64_t c1 = sendb(c0 + us_cyc(300), WUPB1, 3);
    st = run(4);
    CHECK(st.frames == 2 && st.frame_err == 1 && st.crc_err == 0 && st.answered == 1 && st.ignored == 0 &&
              g_ntx == 1,
          "2-byte frame: frames %u fe %u crc %u answered %u ignored %u tx %u", st.frames, st.frame_err, st.crc_err,
          st.answered, st.ignored, g_ntx);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], c1, aq, an, 0, "WUPB after a 2-byte frame");

    /* (d) an EOF low > 12 etu after a frame that drew an answer (ATTRIB in READY_DECL): EOF (prepared, answer
     * pending), then ERR -> commit(false): no TX, not late, the PICC stays READY_DECL, so the UID command
     * after it is ignored (an ACTIVE card would answer it); a good ATTRIB then is answered -> ACTIVE */
    reset_world();
    const uint64_t d1 = sendb(at_us(300), WUPB1, 3);
    const uint64_t d2e = sendb(d1 + us_cyc(GAP_ATQB_US), ATTRIB, 9);
    add_low(d2e, d2e + 3u * ETU_CYC);                              /* EOF 10 + 3 etu */
    const uint64_t d3 = sendb(d2e + us_cyc(GAP_ANS_US), GETUID, 5);
    const uint64_t d4 = sendb(d3 + us_cyc(GAP_ANS_US), ATTRIB, 9);
    st = run(12);
    CHECK(st.frames == 4 && st.frame_err == 1 && st.crc_err == 0 && st.answered == 2 && st.atqb == 1 &&
              st.late == 0 && st.ignored == 1 && g_ntx == 2,
          "long EOF: frames %u fe %u crc %u answered %u atqb %u late %u ignored %u tx %u", st.frames, st.frame_err,
          st.crc_err, st.answered, st.atqb, st.late, st.ignored, g_ntx);
    if (g_ntx >= 2) {
        check_tx(&g_tx[0], d1, aq, an, 0, "ATQB before the long EOF");
        check_tx(&g_tx[1], d4, (const uint8_t[]){ 0x00 }, 1, 0, "ATTRIB after the long EOF");
    }
    CHECK(g_picc.state == ISO14B_ST_ACTIVE, "long EOF: final state %u", g_picc.state);

    /* (b, c, e) EGT sweep: a one-character frame (FF) whose stop bit is followed by a high of egt_lim + delta
     * ticks, then a WUPB, then (an answer gap later) a second WUPB. Per delta, from the replayed words:
     * g2 = the WUPB's first fall - the stop bit's nominal end, as the decoder sees them (END - G_eff).
     *   g2 <= egt_lim: the WUPB's SOF low is the next character (all 0: the EOF of a 1-byte frame ->
     *     len < 3, frame_err); that WUPB is lost;
     *   g2 >  egt_lim: ERR (EGT overrun), the WUPB answered on TR0: by a fresh decoder if an idle call saw
     *     the overrun first, or by the re-fed fall if the fall itself raised the ERR. For g2 <= egt_lim + 3
     *     it is always the fall (no idle call can have seen the high that long: its level is known only up
     *     to now - G_eff - lag, and the fall's word is readable at END + 1).
     * The second WUPB is answered on TR0 in every case. */
    uint32_t n_char = 0, n_fall = 0, n_late = 0;
    for (int32_t delta = -12; delta <= 24; delta++) {
        reset_world();
        const uint64_t cs = bits(at_us(300), "0000000000 11");   /* the start-bit fall */
        (void)bits(cs, "0 11111111 1");
        const uint64_t cw = cs + (uint64_t)((int64_t)(10u * E + egt_lim) + delta) * CPT;
        const uint64_t w1 = sendb(cw, WUPB1, 3);
        const uint64_t w2 = sendb(w1 + us_cyc(GAP_ATQB_US), WUPB1, 3);
        /* an interrupt due inside the WUPB's SOF low: after an ERR (at the fall: IRQs stay masked for the
         * re-fed SOF; earlier: the WUPB's fall masks them again) it is held off until the ATQB is sent */
        g_irq_at = cw + 2u * ETU_CYC;
        g_irq_dur = us_cyc(20);
        st = run(8);
        uint32_t f[8];
        const uint32_t nf = falls_of(1u, f, 8u);
        CHECK(nf >= 3u, "EGT %+d: %u falls in the first env session", (int)delta, (unsigned)nf);
        if (nf < 3u) continue;
        const int32_t g2 = (int32_t)(f[2] - (f[1] + 10u * E));
        CHECK(g2 >= (int32_t)egt_lim + delta - 4 && g2 <= (int32_t)egt_lim + delta + 4,
              "EGT %+d: decoder gap %d (quantisation only)", (int)delta, (int)g2);
        if (g2 <= (int32_t)egt_lim) {
            n_char++;
            CHECK(st.frames == 2 && st.frame_err == 1 && st.answered == 1 && g_ntx == 1,
                  "EGT gap %d <= %u: frames %u fe %u answered %u tx %u", (int)g2, (unsigned)egt_lim, st.frames,
                  st.frame_err, st.answered, g_ntx);
            if (g_ntx >= 1)
                check_tx(&g_tx[0], w2, aq, an, 0, "second WUPB (the first one was a character)");
        } else {
            if (g2 <= (int32_t)egt_lim + 3) n_fall++;
            else n_late++;
            CHECK(st.frames == 3 && st.frame_err == 1 && st.answered == 2 && g_ntx == 2,
                  "EGT gap %d > %u: frames %u fe %u answered %u tx %u", (int)g2, (unsigned)egt_lim, st.frames,
                  st.frame_err, st.answered, g_ntx);
            CHECK(g_irqs_taken == 1 && g_ntx >= 1 && g_irq_taken_cyc > g_tx[0].start_cyc,
                  "EGT gap %d: the interrupt held off through the re-fed frame's answer", (int)g2);
            if (g_ntx >= 2) {
                check_tx(&g_tx[0], w1, aq, an, 0, "WUPB right after an EGT overrun");
                check_tx(&g_tx[1], w2, aq, an, 0, "second WUPB after an EGT overrun");
            }
        }
        CHECK(st.crc_err == 0 && st.late == 0 && st.ignored == 0 && st.rx_overrun == 0,
              "EGT %+d: crc %u late %u ignored %u overrun %u", (int)delta, st.crc_err, st.late, st.ignored,
              st.rx_overrun);
    }
    CHECK(n_char > 0 && n_fall > 0 && n_late > 0,
          "EGT sweep covers: a character %u, ERR at the fall (re-fed) %u, ERR later %u", n_char, n_fall, n_late);
}

static void t_field_gap(void)
{
    /* ISO 14443-3 reset: the PCD turns the field off for >= 5 ms (t_RESET); the comparator is low for at
     * most that long (it falls when the tank has decayed, rises with the field). A 5.0 ms low must reset an
     * ACTIVE and a HALTed PICC to IDLE: REQB (which neither state answers) then draws the ATQB on TR0. */
    uint8_t aq[13];
    uint32_t an = 0;
    for (int halt = 0; halt < 2; halt++) {
        reset_world();
        atqb_of(&g_card, aq, &an, false);
        const uint64_t e1 = sendb(at_us(300), WUPB1, 3);
        uint64_t e = sendb(e1 + us_cyc(GAP_ATQB_US), ATTRIB, 9);
        if (halt)
            e = sendb(e + us_cyc(GAP_ANS_US), HLTB, 5);
        const uint64_t g0 = e + us_cyc(GAP_ANS_US);
        add_low(g0, g0 + us_cyc(5000));
        const uint64_t r = sendb(g0 + us_cyc(5000) + us_cyc(300), REQB1, 3);
        iso14b_tag_stats_t st = run(16);
        const uint32_t want = halt ? 4u : 3u;
        CHECK(st.field_resets == 1 && st.answered == want && st.atqb == 2 && g_ntx == want && st.late == 0,
              "%s, 5.0 ms field off: resets %u answered %u atqb %u tx %u late %u", halt ? "HALT" : "ACTIVE",
              st.field_resets, st.answered, st.atqb, g_ntx, st.late);
        if (g_ntx >= want)
            check_tx(&g_tx[want - 1u], r, aq, an, 0, "ATQB to REQB after a 5.0 ms field reset");
        CHECK(g_picc.state == ISO14B_ST_READY_REQ || g_picc.state == ISO14B_ST_READY_DECL,
              "after the reset + REQB: state %u", g_picc.state);
        CHECK(g_sess_starts == 2u, "field reset: session restarted once (%u starts)", g_sess_starts);
    }
    /* a low of half ISO14B_FIELD_GAP_US is no reset: ACTIVE kept, the UID command answered */
    reset_world();
    const uint64_t e1 = sendb(at_us(300), WUPB1, 3);
    const uint64_t e2 = sendb(e1 + us_cyc(GAP_ATQB_US), ATTRIB, 9);
    const uint64_t g0 = e2 + us_cyc(GAP_ANS_US);
    add_low(g0, g0 + us_cyc(ISO14B_FIELD_GAP_US / 2u));
    const uint64_t e3 = sendb(g0 + us_cyc(ISO14B_FIELD_GAP_US / 2u) + us_cyc(300), GETUID, 5);
    iso14b_tag_stats_t st = run(12);
    CHECK(st.field_resets == 0 && st.answered == 3 && g_ntx == 3, "short low: resets %u answered %u tx %u",
          st.field_resets, st.answered, g_ntx);
    if (g_ntx >= 3)
        CHECK(g_tx[2].len == 12u && g_tx[2].crc_ok && g_tx[2].start_cyc > e3, "short low: the UID answer");
    CHECK(g_picc.state == ISO14B_ST_ACTIVE, "short low: state %u", g_picc.state);
}

static void t_long_idle_and_clock_loss(void)
{
    uint8_t aq[13];
    uint32_t an = 0;
    /* no frame for 2.5 s: the env meter is restarted (re-anchored) once per ISO14B_TAG_IDLE_RESET_MS, the
     * session is not; the WUPB after that is answered on TR0 */
    reset_world();
    atqb_of(&g_card, aq, &an, false);
    const uint64_t w = sendb(at_us(2500000), WUPB1, 3);
    iso14b_tag_stats_t st = run(2510);
    const uint32_t idle_restarts = 2500u / ISO14B_TAG_IDLE_RESET_MS;
    CHECK(g_env_starts == 1u + idle_restarts + 1u && g_sess_starts == 1u,
          "long idle: env starts %u (1 + %u idle + 1 after the TX) session starts %u", g_env_starts,
          (unsigned)idle_restarts, g_sess_starts);
    CHECK(st.answered == 1 && st.late == 0 && st.frames == 1 && st.field_resets == 0,
          "long idle: answered %u late %u frames %u resets %u", st.answered, st.late, st.frames, st.field_resets);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], w, aq, an, 0, "WUPB after 2.5 s idle");

    /* a 250 ms interrupt while hunting (> ISO14B_TAG_CLOCK_MAX_US): the 32-bit clock is not trusted ->
     * session restart (time base + env meter); the next WUPB is answered on TR0, nothing early or late */
    reset_world();
    atqb_of(&g_card, aq, &an, false);
    g_irq_at = g_cyc + us_cyc(100);
    g_irq_dur = us_cyc(250000);
    const uint64_t w2 = sendb(at_us(251000), WUPB1, 3);
    st = run(254);
    CHECK(g_irqs_taken == 1 && g_irq_taken_cyc < w2 - us_cyc(500), "clock loss: interrupt taken %u",
          g_irqs_taken);
    CHECK(g_sess_starts == 2u && g_env_starts == 3u,
          "clock loss: session starts %u (1 + 1) env starts %u (1 + 1 + 1 after the TX)", g_sess_starts,
          g_env_starts);
    CHECK(st.answered == 1 && st.late == 0 && st.frames == 1 && st.frame_err == 0 && g_ntx == 1,
          "clock loss: answered %u late %u frames %u fe %u tx %u", st.answered, st.late, st.frames, st.frame_err,
          g_ntx);
    if (g_ntx >= 1)
        check_tx(&g_tx[0], w2, aq, an, 0, "WUPB after a 250 ms interrupt");
}

static void t_params(void)
{
    CHECK(iso14b_tag_tx_tick(1000u) == 1000u + ISO14B_PICC_TR0_NFC * 5u, "tx tick");
    CHECK(iso14b_tag_deadline_ticks(true, 9) == (4096u - 64u) * 5u, "ATQB deadline");
    CHECK(iso14b_tag_deadline_ticks(false, 4) == 4096u * 16u * 5u, "FWI 4");
    CHECK(iso14b_tag_deadline_ticks(false, 15) == 4096u * 16u * 5u, "FWI 15 -> 4");
    CHECK(iso14b_tag_deadline_ticks(false, 14) == (4096u << 14) * 5u, "FWI 14");
    uint32_t t = 0;
    CHECK(iso14b_tag_schedule(1000u, 1000u, 20000u, &t) && t == 1000u + ISO14B_PICC_TR0_NFC * 5u, "TR0");
    CHECK(iso14b_tag_schedule(1000u, 7000u, 20000u, &t) && t == 7000u + ISO14B_TAG_TX_AHEAD_TICKS, "asap");
    CHECK(!iso14b_tag_schedule(1000u, 30000u, 20000u, &t), "past the deadline");
    CHECK(iso14b_tag_schedule(0xFFFFF000u, 0xFFFFF000u, 20000u, &t) && t == 0xFFFFF000u + ISO14B_PICC_TR0_NFC * 5u,
          "wrap");
    /* not initialised / NULL arguments */
    reset_world();
    CHECK(iso14b_tag_engine_run(NULL, 1000u, NULL) == RF_PARAM, "NULL picc");
    CHECK(iso14b_tag_engine_run(&g_picc, 1000u, NULL) == RF_OK, "NULL stats");
}

/* M3 §3.6: iso14b_tag_engine_deinit releases the SM2 it owns (and the env RX SM), is idempotent and the
 * engine re-initialises after it; a SM2 held by another personality is left alone. */
static void t_deinit(void)
{
    g_sm2_releases = g_env_releases = 0;
    CHECK(g_sm2_owner == RF_TAG_SM2_CHIP8, "init took SM2");
    CHECK(iso14b_tag_engine_deinit(), "deinit after init");
    CHECK(g_sm2_owner == RF_TAG_SM2_NONE && g_sm2_releases == 1 && g_env_releases == 1, "SM2 released once");
    CHECK(!iso14b_tag_engine_deinit(), "second deinit -> false");
    CHECK(g_sm2_releases == 1 && g_env_releases == 1, "nothing released twice");
    CHECK(iso14b_tag_engine_init(), "re-init after deinit");
    CHECK(g_sm2_owner == RF_TAG_SM2_CHIP8, "re-init took SM2 again");
    g_sm2_owner = RF_TAG_SM2_FELICA;   /* another personality's program on SM2 (not ours to release) */
    CHECK(iso14b_tag_engine_deinit(), "deinit (SM2 not ours)");
    CHECK(g_sm2_owner == RF_TAG_SM2_FELICA && g_sm2_releases == 1 && g_env_releases == 2, "foreign SM2 left alone");
    g_sm2_owner = RF_TAG_SM2_NONE;
    CHECK(iso14b_tag_engine_init(), "init again");
}

int main(void)
{
    CHECK(iso14b_tag_engine_init(), "init");
    t_params();
    t_flow();
    t_ext_atqb();
    t_slots();
    t_crc_and_noise();
    t_late();
    t_env_restart();
    t_resets();
    t_anchor_and_irq();
    t_frame_errors();
    t_field_gap();
    t_long_idle_and_clock_loss();
    t_deinit();
    printf("fwtest_iso14b_tag_engine (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
