// SPDX-License-Identifier: MIT
/* Host test (docs/m2c-iso15693-design.md §11, §13 S4): the REAL src/engine/iso15693_tag_engine.c (with the
 * real iso15693 codec, frame, cmd, vicc and generic card, and the reused 14B CRC) against a cycle-level mock
 * of the tag HAL (src/hal/rf_tag.h), built as fwtest_iso14b_tag_engine.c:
 *   - the tag-RX comparator: HIGH except in "low intervals" (the VCD pauses from the REAL iso15693_pcd_encode /
 *     _encode_eof / _encode256 actions, field gaps), on the clk_sys axis of the build's ratio;
 *   - the env meter on PIO0 SM2 (rf_rx_env.pio at one tick per SM cycle, G_eff ISO15693_TAG_ENV_GAP_TICKS):
 *     START at the first high sample (quantised UP to the word grid: 0..3 ticks late), END at the last high
 *     + G_eff (quantised DOWN), a low shorter than G_eff ends no run, the PIO word formula, a word readable
 *     1 tick after its event, 8-deep FIFO with a sticky overrun (cleared by rf_tag_env_rx_start); e16 = the
 *     counter at tick 0 (+ an optional anchor error);
 *   - the 16-bit time base, the us timer, IRQ masking (tests/host/mock/hardware/sync.h) with an injected
 *     interrupt while IRQs are enabled (at any HAL call, or only between the "now" read and the pop);
 *   - rf_tag_tx_chip16_at(): the documented late rule (> 1 tick past -> RF_TIMEOUT, nothing sent), chip 0 at
 *     counter == start16, nchips x 80 ticks; the chips are compared with the REFERENCE encoder
 *     (synth15693_vicc_ref over synth15693_frame: CRC and chip shapes independent of src/iso15693);
 *     rf_tag_chip_init_ex(16) required, rf_tag_chip_init() never called (O-S3.1).
 * Checked (§13 S4): first chip = the true VCD EOF rise + t1 (21760 ticks) - ISO15693_TAG_RISE_LAG_TICKS, within
 * the env quantisation (0..3 ticks late, never early) and the anchor error; lone-EOF slot answers of a 16-slot
 * inventory (decided at f0 + 10044 ticks, D-S1.3) and the pending option-1 answer; bad-CRC silence and round
 * end; dual-subcarrier silence (stats.dual_sub, the round / pending answer still end); low-rate chips; late
 * (a slow on_custom hook in "flash"); env overrun in HUNT (plain restart, the 16-slot round kept) and in DATA
 * (frame_error: the pending answer dropped); an interrupt between the "now" read and the pop never makes a
 * false LONE_EOF; the clock catch-up (1 ms interrupt) and restart (250 ms) and no restart after a 49.2 ms
 * masked TX (the longest answer); the ERR fall re-fed as the next request's SOF (a 1-of-256 frame that lost
 * its EOF) and a complete 1-of-256 request; field reset (2 ms rule, D-S4.2) vs a 1 ms low; IRQ mask points
 * (enabled while receiving, masked from the EOF through the TX end, unmasked at once without an answer);
 * commit for every good-CRC frame (a late answer and an unparsed frame end the round); the 1 s idle env
 * re-anchor; no threshold recalibration call. Review fixes (contract §15 "Review fixes"): a decoder ERR frame
 * and a clean-tail DATA overrun (frame_err exactly 1) end a 16-slot round and drop a pending option-1 answer;
 * the answer-prepared drop paths (ERR at a stretched EOF rise, the EOF wait under a stalled time base, an
 * overrun between the EOF and its rise) commit the frame; too_long (a 70-byte request); the from_edge re-feed
 * after an EOF / a LONE_EOF without an answer and after an ERR (interrupt sweeps); run boundaries (a run ends
 * only outside a round / pending answer, and a new run never answers a slot counted across the gap); a
 * watchdog turns a run that never ends into a failure. run.sh builds it at both ratios. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso15693_tag_engine.h"
#include "iso15693_cmd.h"
#include "iso15693_codec.h"
#include "iso15693_frame.h"
#include "iso15693_generic.h"
#include "iso15693_reader_rf.h"   /* the binding's pure xfer timing (VCD spacing in the scenarios) */
#include "iso15693_vicc.h"
#include "hal/rf_tag.h"
#include "hal/rf_capture.h"
#include "hal/rf_thresh.h"
#include "rf_engine.h"
#include "rf_ratio.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"
#include "rf_rx_env_defs.h"
#include "synth15693.h"
#if RF2040_APP
#include "app/rf_arena.h"
#endif

#define CPF ((uint64_t)RF_SYS_PER_FC)
#define CPT ((uint64_t)RF_SYS_PER_TAG_TICK)
#define TPF 5u   /* ticks per 1/fc */
#define T1T ((int64_t)ISO15693_VICC_T1_NFC * TPF)
static uint32_t cyc_us(uint64_t c) { return (uint32_t)(c * 1000u / RF_SYSCLK_KHZ_NOMINAL); }
static uint64_t us_cyc(uint64_t us) { return us * RF_SYSCLK_KHZ_NOMINAL / 1000u; }
static uint64_t nfc_cyc(uint64_t n) { return n * CPF; }

int g_irq_depth, g_irq_errors;
static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------- simulated hardware ---------------- */
static uint64_t g_cyc;
static sim_timer_t g_timer;

static uint64_t g_irq_at = UINT64_MAX, g_irq_dur;
/* 0: the interrupt at any HAL call; 1: only in rf_tag_env_rx_overrun (the engine's call between the "now" read
 * and the pop); 2: only at the end of a pop that found the FIFO empty (between the pop and the decoder call) */
static int g_irq_in_ovr;
static uint32_t g_irqs_taken;
static uint64_t g_irq_taken_cyc;
static void take_irq(void)
{
    g_irq_taken_cyc = g_cyc;
    g_cyc += g_irq_dur;
    g_irq_at = UINT64_MAX;
    g_irqs_taken++;
}
/* watchdog (review fixes): a run that never ends (e.g. IRQs held masked by a dead env meter) fails instead of
 * hanging the suite; run() arms it at the run's duration + grace + 1 s */
static uint64_t g_wd = UINT64_MAX;
static void tick_cost(uint32_t c)
{
    g_cyc += c;
    if (g_cyc > g_wd) {
        printf("FAIL watchdog: the engine run did not end (cycle %llu)\n", (unsigned long long)g_cyc);
        exit(1);
    }
    if (!g_irq_in_ovr && g_irq_depth == 0 && g_cyc >= g_irq_at)
        take_irq();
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
#define GEFF ISO15693_TAG_ENV_GAP_TICKS
static bool g_env_on;
static uint64_t g_env_en;
static uint32_t g_env_T, g_env_pos;
static bool g_env_run, g_env_first;
static uint32_t g_fifo[8], g_fn, g_fh;
static bool g_env_ovr;
static uint64_t g_force_ovr_at = UINT64_MAX;
static uint32_t g_env_starts, g_env_words;
static int32_t g_e16_err;
static bool g_next_ok;
static uint32_t g_next_T, g_next_w, g_next_f;

static uint32_t tick_up(uint64_t c)
{
    if (c <= g_env_en) return 0;
    return (uint32_t)((c - g_env_en + CPT - 1u) / CPT);
}

static uint32_t env_now(void) { return (uint32_t)((g_cyc - g_env_en) / CPT); }

static bool env_next(uint32_t *T, uint32_t *w)
{
    if (!g_env_run) {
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
        if (r - f < GEFF) continue;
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
        if (g_fn >= 8u) {
            g_env_ovr = true;
        } else {
            g_fifo[(g_fh + g_fn) & 7u] = g_next_w;
            g_fn++;
        }
        g_env_words++;
        g_env_first = false;
        g_env_T = g_next_T;
        g_env_run = (g_next_w & RF_RX_ENV_KIND_START) != 0u;
        g_env_pos = g_next_f;
        g_next_ok = false;
    }
}

/* ---- HAL mocks ---- */
static uint32_t g_chip_init_calls, g_chip_init_ex_calls, g_chip_ex_arg, g_recal_calls;
bool rf_engine_init(void) { return true; }
bool rf_tag_init(void) { return true; }
bool rf_tag_chip_init(void) { g_chip_init_calls++; return true; }
/* M3 (docs/m3-design.md §3.6): the PIO1 SM2 owner / release model of tag.c */
static rf_tag_sm2_t g_sm2_owner;
static uint32_t g_sm2_releases, g_env_releases;
rf_tag_sm2_t rf_tag_sm2_owner(void) { return g_sm2_owner; }
void rf_tag_sm2_release(void) { g_sm2_owner = RF_TAG_SM2_NONE; g_sm2_releases++; }
void rf_tag_env_rx_release(void) { g_env_releases++; }
bool rf_tag_chip_init_ex(uint32_t chip_nfc)
{
    g_chip_init_ex_calls++;
    g_chip_ex_arg = chip_nfc;
    if (chip_nfc == 16u) {
        g_sm2_owner = RF_TAG_SM2_CHIP16;
    }
    return chip_nfc == 16u;
}
bool rf_tag_env_rx_init(void) { return true; }
uint32_t rf_capture_env_count_cycles(void) { return RF_RX_ENV_COUNT_CYCLES; }
uint32_t rf_capture_env_offset_start(void) { return RF_RX_ENV_OFFSET_START; }
uint32_t rf_capture_env_offset_end(void) { return RF_RX_ENV_OFFSET_END; }
void rf_field_off(void) { tick_cost(20); }
/* §8: never called by the engine (the demo recalibrates between runs) */
uint16_t rf_thresh_cal_tag_env(void) { g_recal_calls++; return 0; }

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
    CHECK(gap_ticks == ISO15693_TAG_ENV_GAP_TICKS, "env gap %u", (unsigned)gap_ticks);
    CHECK(g_irq_depth > 0, "env start with IRQs masked");
    tick_cost(40);
    const uint16_t e16 = (uint16_t)(sess_tick() + (uint32_t)g_e16_err);
    g_env_en = g_sess_cyc + (uint64_t)sess_tick() * CPT;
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
    if (g_fn == 0u) {
        if (g_irq_in_ovr == 2 && g_irq_depth == 0 && g_cyc >= g_irq_at)
            take_irq();
        return false;
    }
    *word = g_fifo[g_fh];
    g_fh = (g_fh + 1u) & 7u;
    g_fn--;
    return true;
}

bool rf_tag_env_rx_overrun(void)
{
    tick_cost(4);
    if (g_irq_in_ovr == 1 && g_irq_depth == 0 && g_cyc >= g_irq_at)
        take_irq();   /* an interrupt between the "now" read and the pop */
    env_gen();
    if (g_cyc >= g_force_ovr_at) { g_env_ovr = true; g_force_ovr_at = UINT64_MAX; }
    return g_env_ovr;
}

/* a stalled time base (review fixes: the [O-S4.6] EOF wait): in [g_freeze_from, g_freeze_to) the counter reads
 * its value at g_freeze_from (the engine's "now" stops; the env words and the us timer go on) */
static uint64_t g_freeze_from = UINT64_MAX, g_freeze_to = UINT64_MAX;
uint16_t rf_tag_now16(void)
{
    tick_cost(6);
    if (g_cyc >= g_freeze_from && g_cyc < g_freeze_to)
        return (uint16_t)((g_freeze_from - g_sess_cyc) / CPT);
    return (uint16_t)sess_tick();
}

bool rf_tag_rx_level(void)
{
    tick_cost(4);
    for (size_t i = 0; i < g_nl; i++)
        if (g_cyc >= g_lf[i] && g_cyc < g_lr[i]) return false;
    return true;
}

/* ---- TX mock ---- */
#define MAXCH (ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX_LOW, 1) + 64u)
typedef struct {
    uint64_t start_cyc;
    uint32_t nchips;
    uint32_t words[ISO15693_VICC_WORDS_MAX];
    bool     masked;
} txrec_t;
#define MAXTX 40
static txrec_t g_tx[MAXTX];
static uint32_t g_ntx, g_tx_late;
static uint8_t s_ch[MAXCH], s_ref[MAXCH];

rf_status_t rf_tag_tx_chip16_at(uint16_t start16, const uint32_t *words, uint32_t nchips)
{
    tick_cost(120);
    const uint32_t now = sess_tick();
    const int32_t ahead = (int16_t)(uint16_t)(start16 - (uint16_t)now);
    if (ahead < -1 || words == NULL || nchips == 0u || nchips > 65535u) {
        g_tx_late++;
        return RF_TIMEOUT;
    }
    txrec_t *r = g_ntx < MAXTX ? &g_tx[g_ntx++] : &g_tx[MAXTX - 1];
    r->masked = g_irq_depth > 0;
    const uint32_t st = ahead > 0 ? now + (uint32_t)ahead : now;
    r->start_cyc = g_sess_cyc + (uint64_t)st * CPT;
    r->nchips = nchips;
    const uint32_t nw = (nchips + 31u) / 32u;
    CHECK(nw <= ISO15693_VICC_WORDS_MAX, "TX words %u", (unsigned)nw);
    memcpy(r->words, words, 4u * (nw <= ISO15693_VICC_WORDS_MAX ? nw : ISO15693_VICC_WORDS_MAX));
    const uint64_t end = r->start_cyc + (uint64_t)nchips * RF_TAG_CHIP16_TICKS * CPT;
    if (g_cyc < end + 4u * CPT) g_cyc = end + 4u * CPT;
    env_gen();
    return RF_OK;
}

/* ---------------- reader frames ---------------- */

static rf_action_t s_act[ISO15693_PCD_ACTIONS_MAX + 600u];
static uint32_t s_fl[2048], s_wd[2048];

/* Schedule an action list from cycle c0 (its first unit). drop_last: leave out the last pause (a lost EOF).
 * Returns the true rise of the last pause placed (cycles). */
static uint64_t place(uint64_t c0, size_t na, bool drop_last)
{
    uint32_t total = 0;
    const uint32_t np = synth15693_actions_pauses(s_act, (uint32_t)na, s_fl, s_wd, 2048u, &total);
    CHECK(np > 0u, "pauses");
    uint64_t rise = c0;
    for (uint32_t i = 0; i + (drop_last ? 1u : 0u) < np; i++) {
        add_low(c0 + nfc_cyc(s_fl[i]), c0 + nfc_cyc(s_fl[i] + s_wd[i]));
        rise = c0 + nfc_cyc(s_fl[i] + s_wd[i]);
    }
    return rise;
}

/* A VCD request data[n] + CRC (^ crc_xor), 1-of-4 (coding 4) or 1-of-256 (coding 256), from cycle c0. Returns
 * the true EOF rise. */
static uint64_t send_x(uint64_t c0, const uint8_t *data, uint32_t n, uint16_t crc_xor, uint32_t coding, bool drop_eof)
{
    uint8_t wire[ISO15693_WIRE_MAX + 4u];
    const uint32_t wn = synth15693_frame(data, n, crc_xor, wire, sizeof wire);
    const size_t na = coding == 256u ? iso15693_pcd_encode256(wire, wn, s_act, sizeof s_act / sizeof s_act[0])
                                     : iso15693_pcd_encode(wire, wn, NULL, s_act, ISO15693_PCD_ACTIONS_MAX);
    CHECK(na > 0u, "encode %u bytes", (unsigned)wn);
    return place(c0, na, drop_eof);
}
static uint64_t send(uint64_t c0, const uint8_t *d, uint32_t n) { return send_x(c0, d, n, 0, 4u, false); }

/* A lone EOF xfer from c0 (lead 131 Q, pause, terminator). Returns the true EOF rise. */
static uint64_t send_eof(uint64_t c0)
{
    const size_t na = iso15693_pcd_encode_eof(NULL, s_act, ISO15693_PCD_ACTIONS_MAX);
    CHECK(na == 3u, "eof actions");
    return place(c0, na, false);
}

/* The binding's next xfer start after an EOF that rose at `rise` (§2.4: W_end = rise + 128/fc, rx_delay,
 * the window for (wait, rx_max)), + cpu_us of VCD processing. */
static uint64_t vcd_next(uint64_t rise, uint32_t wait, uint32_t rx_max, uint32_t cpu_us)
{
    return rise + nfc_cyc(ISO15693_RD_EOF_TAIL_NFC + ISO15693_RD_RX_DELAY_NFC + iso15693_rd_window_nfc(wait, rx_max)) +
           us_cyc(cpu_us);
}

/* After an answer of `wn` wire bytes (high / low rate) to an EOF that rose at `rise`: t1 + the answer + t2. */
static uint64_t after_answer(uint64_t rise, uint32_t wn, bool low)
{
    return rise + nfc_cyc(ISO15693_VICC_T1_NFC + 16u * ISO15693_VICC_CHIPS(wn, low) + ISO15693_T2_MIN_NFC + 300u);
}

/* ---------------- harness ---------------- */

static const uint8_t FID[8] = { 0x10, 0x20, 0x30, 0x49, 0x5A, 0x6B, 0x7C, 0x8D };
static uint8_t g_mem[ISO15693_GENERIC_MEM];
static iso15693_card_t g_card;
static iso15693_vicc_t g_v;

static void reset_world(void)
{
    g_cyc = 1000;
    g_nl = 0;
    g_sess = false;
    g_env_on = false;
    g_force_ovr_at = UINT64_MAX;
    g_ntx = 0;
    g_tx_late = 0;
    g_irq_at = UINT64_MAX;
    g_irq_in_ovr = 0;
    g_irqs_taken = 0;
    g_sess_starts = g_stops = g_env_starts = g_env_words = 0;
    g_irq_depth = 0;
    g_irq_errors = 0;
    g_e16_err = 0;
    g_freeze_from = g_freeze_to = UINT64_MAX;
    iso15693_generic_card(&g_card, g_mem, FID);
    for (uint32_t i = 0; i < ISO15693_GENERIC_MEM; i++) g_mem[i] = (uint8_t)(0xA0u + i);
    CHECK(iso15693_vicc_init(&g_v, &g_card), "vicc init");
}

/* our slot in a 16-slot round with mask length 0 = UID bits 0..3 */
static void set_slot(uint8_t s) { g_card.uid[0] = (uint8_t)((g_card.uid[0] & 0xF0u) | s); }

static iso15693_tag_stats_t run(uint32_t ms)
{
    iso15693_tag_stats_t st;
    g_wd = g_cyc + us_cyc((uint64_t)ms * 1000u + ISO15693_TAG_RUN_GRACE_US + 1000000u);
    const rf_status_t r = iso15693_tag_engine_run(&g_v, ms * 1000u, &st);
    g_wd = UINT64_MAX;
    CHECK(r == RF_OK, "run: %s", rf_status_str(r));
    CHECK(g_irq_depth == 0 && g_irq_errors == 0, "IRQ nesting: depth %d errors %d", g_irq_depth, g_irq_errors);
    CHECK(g_stops >= 1 && !g_env_on, "session and env meter stopped at the end");
    CHECK(g_recal_calls == 0 && g_chip_init_calls == 0, "no recalibration / rf_tag_chip_init call in the engine");
    return st;
}

static uint64_t at_us(uint32_t us) { return g_cyc + 200u * CPT + (us_cyc(us) / CPT) * CPT; }

/* the TX r answers the EOF that rose at rise_cyc with want[wn] (no CRC) at the low / high rate: first chip at
 * rise + t1 - lag, 0..3 ticks late (+ the anchor error), chips == the reference encoder */
static void check_tx(const txrec_t *r, uint64_t rise_cyc, const uint8_t *want, uint32_t wn, bool low, int32_t err,
                     const char *what)
{
    const int64_t d = ((int64_t)r->start_cyc - (int64_t)rise_cyc) / (int64_t)CPT;
    const int64_t lo = T1T - (int64_t)ISO15693_TAG_RISE_LAG_TICKS + err;
    CHECK(d >= lo && d <= lo + 4, "%s: first chip %+lld ticks after the EOF rise (t1 %lld)", what, (long long)d,
          (long long)T1T);
    CHECK(d >= (int64_t)ISO15693_T1_MIN_NFC * TPF - 4 && d <= (int64_t)ISO15693_T1_MAX_NFC * TPF,
          "%s: inside t1min..t1max", what);
    uint8_t wire[ISO15693_VICC_WIRE_MAX + 2u];
    const uint32_t ww = synth15693_frame(want, wn, 0, wire, sizeof wire);
    const uint32_t nr = synth15693_vicc_ref(wire, ww, low ? 1 : 0, ISO15693_VICC_TAIL_CHIPS, s_ref, MAXCH);
    CHECK(nr == r->nchips, "%s: %u chips, want %u", what, (unsigned)r->nchips, (unsigned)nr);
    if (nr == r->nchips) {
        synth15693_unpack(r->words, r->nchips, s_ch);
        CHECK(memcmp(s_ch, s_ref, nr) == 0, "%s: chips differ from the reference", what);
    }
    CHECK(r->masked, "%s: TX with IRQs masked", what);
}

/* requests (no CRC) */
static uint32_t inv_req(uint8_t *b, uint8_t flags_base, bool one_slot)
{
    return (uint32_t)iso15693_build_inventory(b, flags_base, one_slot, false, 0, 0, NULL);
}
static uint32_t inv_ans(uint8_t *a)
{
    a[0] = 0x00;
    a[1] = g_card.dsfid;
    memcpy(a + 2, g_card.uid, 8);
    return 10u;
}
static uint32_t read1_req(uint8_t *b, uint8_t blk, uint8_t extra_flags)
{
    return (uint32_t)iso15693_build_req(b, 32, (uint8_t)(ISO15693_VCD_FLAGS_BASE | extra_flags), ISO15693_CMD_READ1,
                                        g_card.uid, &blk, 1);
}
static uint32_t write1_opt_req(uint8_t *b, uint8_t blk, const uint8_t *data)
{
    uint8_t par[5] = { blk, data[0], data[1], data[2], data[3] };
    return (uint32_t)iso15693_build_req(b, 32, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_OPTION, ISO15693_CMD_WRITE1,
                                        g_card.uid, par, 5);
}
static uint32_t quiet_req(uint8_t *b)
{
    return (uint32_t)iso15693_build_req(b, 32, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_STAY_QUIET, g_card.uid, NULL, 0);
}

/* ================= scenarios ================= */

static void t_params(void)
{
    CHECK(iso15693_tag_tx_tick(1000u) == 1000u + 21760u - ISO15693_TAG_RISE_LAG_TICKS, "tx tick");
    uint32_t t = 0;
    CHECK(iso15693_tag_schedule(1000u, 1000u, &t) && t == 1000u + 21760u - ISO15693_TAG_RISE_LAG_TICKS, "on time");
    CHECK(iso15693_tag_schedule(1000u, t + 1u, &t), "1 tick past: still sent");
    CHECK(!iso15693_tag_schedule(1000u, t + 2u, &t), "2 ticks past: late");
    CHECK(iso15693_tag_schedule(0xFFFFF000u, 0xFFFFF000u, &t) && t == 0xFFFFF000u + 21760u - ISO15693_TAG_RISE_LAG_TICKS,
          "wrap");
    CHECK(g_chip_init_ex_calls >= 1 && g_chip_ex_arg == 16u, "rf_tag_chip_init_ex(16)");
    reset_world();
    CHECK(iso15693_tag_engine_run(NULL, 1000u, NULL) == RF_PARAM, "NULL vicc");
    iso15693_tag_stats_t st;
    g_card.nblocks = 0;
    CHECK(iso15693_tag_engine_run(&g_v, 1000u, &st) == RF_PARAM, "invalid card (nblocks 0)");
    g_card.nblocks = ISO15693_VICC_BLOCKS_MAX + 1u;
    CHECK(iso15693_tag_engine_run(&g_v, 1000u, &st) == RF_PARAM, "invalid card (nblocks 81)");
    reset_world();
    CHECK(iso15693_tag_engine_run(&g_v, 1000u, NULL) == RF_OK, "NULL stats");
}

/* 1-slot inventory, addressed read, stay quiet, then an inventory (QUIET: ignored) and an addressed read
 * (answered in QUIET) */
static void t_flow(void)
{
    reset_world();
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    const uint64_t e1 = send(at_us(300), q, ni);
    uint8_t r1[32];
    const uint32_t nr = read1_req(r1, 3, 0);
    const uint64_t e2 = send(after_answer(e1, 12, false), r1, nr);
    uint8_t sq[32];
    const uint32_t ns = quiet_req(sq);
    const uint64_t e3 = send(after_answer(e2, 7, false), sq, ns);
    const uint64_t e4 = send(e3 + us_cyc(1000), q, ni);
    const uint64_t e5 = send(vcd_next(e4, ISO15693_WAIT_T1, 12, 300), r1, nr);
    iso15693_tag_stats_t st = run(30);
    CHECK(st.frames == 5 && st.answered == 3 && st.ignored == 2 && st.late == 0 && st.crc_err == 0 &&
              st.frame_err == 0 && st.lone_eofs == 0 && g_ntx == 3,
          "flow: frames %u answered %u ignored %u late %u crc %u fe %u lone %u tx %u", st.frames, st.answered,
          st.ignored, st.late, st.crc_err, st.frame_err, st.lone_eofs, g_ntx);
    if (g_ntx >= 3) {
        check_tx(&g_tx[0], e1, a, inv_ans(a), false, 0, "inventory answer");
        uint8_t rb[5] = { 0x00, g_mem[12], g_mem[13], g_mem[14], g_mem[15] };
        check_tx(&g_tx[1], e2, rb, 5, false, 0, "read single");
        check_tx(&g_tx[2], e5, rb, 5, false, 0, "read single in QUIET");
    }
    CHECK(g_v.state == ISO15693_ST_QUIET, "stay quiet applied (state %u)", g_v.state);
    CHECK(g_env_starts == 1u + 3u, "env restarted after every TX (%u starts)", g_env_starts);
    CHECK(st.rx_overrun == 0 && st.field_resets == 0 && st.clock_gaps == 0, "no restarts");
    (void)e3;
#if RF2040_APP
    memset(&rf_arena, 0xA5, sizeof rf_arena);
    const uint64_t e6 = send(at_us(300), r1, nr);
    st = run(8);
    CHECK(st.answered == 1 && g_ntx == 4, "read after arena reuse: %u answers", st.answered);
    const uint8_t expected[5] = { 0x00, g_mem[12], g_mem[13], g_mem[14], g_mem[15] };
    if (g_ntx >= 4) check_tx(&g_tx[3], e6, expected, 5, false, 0, "read in QUIET after arena reuse");
#endif
}

/* the env anchor error +-1 tick moves the answer with it, never more than 1 tick early */
static void t_anchor(void)
{
    uint8_t q[32], a[32];
    for (int err = -1; err <= 1; err++) {
        reset_world();
        g_e16_err = err;
        const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
        const uint64_t e1 = send(at_us(300), q, ni);
        iso15693_tag_stats_t st = run(8);
        CHECK(st.answered == 1 && g_ntx == 1, "anchor %+d: answered %u", err, st.answered);
        if (g_ntx >= 1) check_tx(&g_tx[0], e1, a, inv_ans(a), false, err, "anchor");
    }
}

/* 16-slot inventory: the request, then 15 lone EOFs at the binding's spacing; the answer only in our slot,
 * t1 after that EOF's rise (lone EOF decided at f0 + 10044 ticks) */
static uint64_t round16(uint64_t c, uint8_t flags_base, uint64_t *eofs, int bad_crc_after, uint32_t ans_wn,
                        bool low, uint8_t slot)
{
    uint8_t q[32];
    const uint32_t ni = inv_req(q, flags_base, false);
    eofs[0] = send(c, q, ni);
    c = slot == 0 ? after_answer(eofs[0], ans_wn, low) : vcd_next(eofs[0], ISO15693_WAIT_T1, 12, 200);
    for (int s = 1; s < 16; s++) {
        if (s == bad_crc_after) {
            const uint64_t b = send_x(c, q, ni, 0x0100, 4u, false);
            c = vcd_next(b, ISO15693_WAIT_T1, 12, 200);
        }
        eofs[s] = send_eof(c);
        c = s == slot ? after_answer(eofs[s], ans_wn, low) : vcd_next(eofs[s], ISO15693_WAIT_T1, 12, 200);
    }
    return c;
}

static void t_slots(void)
{
    uint8_t a[32];
    static const uint8_t slots[4] = { 0, 1, 9, 15 };
    for (int i = 0; i < 4; i++) {
        reset_world();
        set_slot(slots[i]);
        uint64_t e[16];
        const uint64_t end = round16(at_us(300), ISO15693_VCD_FLAGS_BASE, e, -1, 12, false, slots[i]);
        iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
        CHECK(st.frames == 1 && st.lone_eofs == 15 && st.answered == 1 && g_ntx == 1 && st.late == 0 &&
                  st.frame_err == 0,
              "slot %u: frames %u lone %u answered %u tx %u late %u fe %u", slots[i], st.frames, st.lone_eofs,
              st.answered, g_ntx, st.late, st.frame_err);
        if (g_ntx >= 1) check_tx(&g_tx[0], e[slots[i]], a, inv_ans(a), false, 0, "slot answer");
        CHECK(g_v.inv_slot == ISO15693_INV_NONE, "round over");
    }
    /* low-rate round (Data_rate_flag 0): the slot-5 answer is low rate */
    reset_world();
    set_slot(5);
    uint64_t e[16];
    const uint64_t end = round16(at_us(300), 0x00, e, -1, 12, true, 5);
    iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.answered == 1 && st.low_rate == 1 && st.lone_eofs == 15 && g_ntx == 1,
          "low-rate round: answered %u low %u lone %u", st.answered, st.low_rate, st.lone_eofs);
    if (g_ntx >= 1) check_tx(&g_tx[0], e[5], a, inv_ans(a), true, 0, "low-rate slot answer");
}

/* a bad-CRC frame: silent (crc_err), and it ends the round (vicc_frame_error) */
static void t_bad_crc(void)
{
    reset_world();
    set_slot(9);
    uint64_t e[16];
    const uint64_t end = round16(at_us(300), ISO15693_VCD_FLAGS_BASE, e, 4, 12, false, 9);
    iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.crc_err == 1 && st.answered == 0 && g_ntx == 0 && st.lone_eofs == 15 && st.frames == 2,
          "bad CRC in the round: crc %u answered %u tx %u lone %u frames %u", st.crc_err, st.answered, g_ntx,
          st.lone_eofs, st.frames);
    /* a single bad-CRC request is silent; the clean one after it answered */
    reset_world();
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    const uint64_t b = send_x(at_us(300), q, ni, 0x8000, 4u, false);
    const uint64_t g = send(vcd_next(b, ISO15693_WAIT_T1, 12, 200), q, ni);
    st = run(15);
    CHECK(st.crc_err == 1 && st.answered == 1 && g_ntx == 1, "bad then good: crc %u answered %u", st.crc_err,
          st.answered);
    if (g_ntx >= 1) check_tx(&g_tx[0], g, a, inv_ans(a), false, 0, "inventory after a bad CRC");
}

/* option-1 write: memory written at the request, the 00 answer only on the next lone EOF */
static void t_pending(void)
{
    reset_world();
    uint8_t w[32];
    static const uint8_t D[4] = { 0x11, 0x22, 0x33, 0x44 };
    const uint32_t nw = write1_opt_req(w, 7, D);
    const uint64_t e1 = send(at_us(300), w, nw);
    const uint64_t e2 = send_eof(vcd_next(e1, ISO15693_WAIT_T1, 4, 20000));
    const uint64_t e3 = send_eof(after_answer(e2, 3, false));   /* no second answer */
    iso15693_tag_stats_t st = run(cyc_us(e3 - g_cyc) / 1000u + 4u);
    CHECK(st.frames == 1 && st.lone_eofs == 2 && st.answered == 1 && g_ntx == 1 && st.ignored == 0,
          "pending: frames %u lone %u answered %u tx %u ignored %u", st.frames, st.lone_eofs, st.answered, g_ntx,
          st.ignored);
    if (g_ntx >= 1) check_tx(&g_tx[0], e2, (const uint8_t[]){ 0x00 }, 1, false, 0, "option-1 answer on the EOF");
    CHECK(memcmp(g_mem + 28, D, 4) == 0, "block 7 written");
    CHECK(g_v.pend_len == 0, "pending answer consumed");

    /* option-1 write to a locked block: the error 01 12 also waits for the EOF (lead ruling 1) */
    reset_world();
    g_card.lock[0] = 0x80;   /* block 7 locked */
    const uint64_t f1 = send(at_us(300), w, nw);
    const uint64_t f2 = send_eof(vcd_next(f1, ISO15693_WAIT_T1, 4, 20000));
    st = run(cyc_us(f2 - g_cyc) / 1000u + 4u);
    CHECK(st.answered == 1 && g_ntx == 1, "pending error: answered %u", st.answered);
    if (g_ntx >= 1) check_tx(&g_tx[0], f2, (const uint8_t[]){ 0x01, 0x12 }, 2, false, 0, "option-1 error on the EOF");
    CHECK(g_mem[28] == (uint8_t)(0xA0u + 28u), "locked block not written");

    /* the pending answer is dropped by the next frame (here a dual-subcarrier inventory: no answer of its own,
     * but its commit ends the round / pending, O-S2.1) */
    reset_world();
    uint8_t q[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_SUBCARRIER, true);
    const uint64_t g1 = send(at_us(300), w, nw);
    const uint64_t g2 = send(vcd_next(g1, ISO15693_WAIT_T1, 4, 300), q, ni);
    const uint64_t g3 = send_eof(vcd_next(g2, ISO15693_WAIT_T1, 12, 300));
    st = run(cyc_us(g3 - g_cyc) / 1000u + 4u);
    CHECK(st.answered == 0 && g_ntx == 0 && st.dual_sub == 1 && st.lone_eofs == 1 && st.frames == 2,
          "dual-sub drops the pending answer: answered %u dual %u lone %u frames %u", st.answered, st.dual_sub,
          st.lone_eofs, st.frames);
    CHECK(memcmp(g_mem + 28, D, 4) == 0, "the write itself applied");
}

/* dual subcarrier: no answer, counted; the low-rate 1-slot inventory: low-rate chips */
static void t_dual_and_low(void)
{
    reset_world();
    uint8_t q[32], a[32];
    uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_SUBCARRIER, true);
    const uint64_t e1 = send(at_us(300), q, ni);
    ni = inv_req(q, 0x00, true);   /* low data rate, one subcarrier */
    const uint64_t e2 = send(vcd_next(e1, ISO15693_WAIT_T1, 12, 300), q, ni);
    ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    const uint64_t e3 = send(after_answer(e2, 12, true), q, ni);
    iso15693_tag_stats_t st = run(cyc_us(e3 - g_cyc) / 1000u + 8u);
    CHECK(st.dual_sub == 1 && st.answered == 2 && st.low_rate == 1 && g_ntx == 2 && st.ignored == 1,
          "dual / low: dual %u answered %u low %u tx %u ignored %u", st.dual_sub, st.answered, st.low_rate, g_ntx,
          st.ignored);
    if (g_ntx >= 2) {
        check_tx(&g_tx[0], e2, a, inv_ans(a), true, 0, "low-rate inventory answer");
        check_tx(&g_tx[1], e3, a, inv_ans(a), false, 0, "high-rate inventory answer after it");
    }
}

/* a slow custom hook (flash, 400 us > t1): the answer is dropped (late), commit(false) still ends the round;
 * an unparsed good-CRC frame also ends it */
static uint64_t g_hook_cost;
static uint32_t g_hook_calls;
static uint32_t slow_hook(void *ctx, const iso15693_req_t *r, uint8_t *out, uint32_t max)
{
    (void)ctx;
    (void)r;
    g_hook_calls++;
    g_cyc += g_hook_cost;
    if (max < 2u) return 0;
    out[0] = 0x00;
    out[1] = 0x5A;
    return 2u;
}

static void t_late_and_commit(void)
{
    uint8_t a[32];
    for (int pass = 0; pass < 2; pass++) {
        reset_world();
        g_card.on_custom = slow_hook;
        g_hook_calls = 0;
        g_hook_cost = pass == 0 ? us_cyc(400) : us_cyc(100);
        uint8_t cq[32];
        const uint8_t mfg = 0x04;
        const uint32_t nc = (uint32_t)iso15693_build_req(cq, 32, ISO15693_VCD_FLAGS_BASE, 0xA0, NULL, &mfg, 1);
        const uint64_t e1 = send(at_us(300), cq, nc);
        uint8_t q[32];
        const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
        const uint64_t e2 = send(vcd_next(e1, ISO15693_WAIT_T1, 12, 300), q, ni);
        iso15693_tag_stats_t st = run(15);
        CHECK(g_hook_calls == 1, "hook called once");
        if (pass == 0) {
            CHECK(st.late == 1 && st.answered == 1 && g_ntx == 1 && g_tx_late == 0,
                  "slow hook: late %u answered %u tx %u (the engine drops it before the HAL)", st.late, st.answered,
                  g_ntx);
            if (g_ntx >= 1) check_tx(&g_tx[0], e2, a, inv_ans(a), false, 0, "inventory after a late answer");
        } else {
            CHECK(st.late == 0 && st.answered == 2 && g_ntx == 2, "100 us hook: late %u answered %u", st.late,
                  st.answered);
            if (g_ntx >= 1) check_tx(&g_tx[0], e1, (const uint8_t[]){ 0x00, 0x5A }, 2, false, 0, "custom answer");
        }
    }
    /* commit(false) of the late answer ends a 16-slot round: slot 9 never answers */
    reset_world();
    g_card.on_custom = slow_hook;
    g_hook_cost = us_cyc(400);
    set_slot(9);
    uint8_t q[32], cq[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, false);
    const uint8_t mfg = 0x04;
    const uint32_t nc = (uint32_t)iso15693_build_req(cq, 32, ISO15693_VCD_FLAGS_BASE, 0xA0, NULL, &mfg, 1);
    uint64_t c = vcd_next(send(at_us(300), q, ni), ISO15693_WAIT_T1, 12, 200);
    for (int s = 1; s < 16; s++) {
        if (s == 3) c = vcd_next(send(c, cq, nc), ISO15693_WAIT_T1, 12, 200);
        c = vcd_next(send_eof(c), ISO15693_WAIT_T1, 12, 200);
    }
    iso15693_tag_stats_t st = run(cyc_us(c - g_cyc) / 1000u + 3u);
    CHECK(st.late == 1 && st.answered == 0 && st.lone_eofs == 15 && g_ntx == 0,
          "late frame ends the round: late %u answered %u lone %u", st.late, st.answered, st.lone_eofs);
    /* an unparsed good-CRC frame (one byte) ends it too */
    reset_world();
    set_slot(9);
    static const uint8_t junk[1] = { 0x02 };
    c = vcd_next(send(at_us(300), q, ni), ISO15693_WAIT_T1, 12, 200);
    for (int s = 1; s < 16; s++) {
        if (s == 5) c = vcd_next(send(c, junk, 1), ISO15693_WAIT_T1, 12, 200);
        c = vcd_next(send_eof(c), ISO15693_WAIT_T1, 12, 200);
    }
    st = run(cyc_us(c - g_cyc) / 1000u + 3u);
    /* ignored = 2: the 16-slot request (our slot is later: kind NONE at the request, O-S4.7) and the junk */
    CHECK(st.answered == 0 && st.ignored == 2 && st.frames == 2 && st.lone_eofs == 15 && st.crc_err == 0,
          "unparsed frame ends the round: answered %u ignored %u frames %u", st.answered, st.ignored, st.frames);
}

/* env overrun: in HUNT a plain restart (the round is kept), inside a frame a frame_error (pending dropped) */
static void t_overrun(void)
{
    uint8_t a[32];
    reset_world();
    set_slot(9);
    uint64_t e[16];
    const uint64_t end = round16(at_us(300), ISO15693_VCD_FLAGS_BASE, e, -1, 12, false, 9);
    g_force_ovr_at = e[5] + us_cyc(1500);   /* between the EOFs of slots 5 and 6 */
    iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.rx_overrun == 1 && st.frame_err == 0 && st.answered == 1 && g_ntx == 1 && st.lone_eofs == 15,
          "HUNT overrun: overrun %u fe %u answered %u lone %u", st.rx_overrun, st.frame_err, st.answered,
          st.lone_eofs);
    if (g_ntx >= 1) check_tx(&g_tx[0], e[9], a, inv_ans(a), false, 0, "slot 9 after a HUNT overrun");

    /* DATA overrun: the read request is lost, and so is the pending option-1 answer */
    reset_world();
    uint8_t w[32], r1[32];
    static const uint8_t D[4] = { 1, 2, 3, 4 };
    const uint32_t nw = write1_opt_req(w, 2, D);
    const uint32_t nr = read1_req(r1, 0, 0);
    const uint64_t f1 = send(at_us(300), w, nw);
    const uint64_t c2 = vcd_next(f1, ISO15693_WAIT_T1, 4, 300);
    const uint64_t f2 = send(c2, r1, nr);
    g_force_ovr_at = c2 + nfc_cyc(1024u + 4096u * 3u);   /* in the 4th byte */
    const uint64_t f3 = send_eof(vcd_next(f2, ISO15693_WAIT_T1, 5, 300));
    st = run(cyc_us(f3 - g_cyc) / 1000u + 4u);
    /* frame_err 1 for the lost frame; + 1 when the restarted decoder takes the frame tail for an SOF (last
     * data symbol 2 + the EOF = 640/fc, D-S1.3 residual (b): ERR, no TX) */
    CHECK(st.rx_overrun == 1 && st.frame_err >= 1 && st.frame_err <= 2 && st.answered == 0 && g_ntx == 0 &&
              st.lone_eofs == 1,
          "DATA overrun: overrun %u fe %u answered %u lone %u", st.rx_overrun, st.frame_err, st.answered,
          st.lone_eofs);
    CHECK(g_v.pend_len == 0, "pending dropped");
}

/* an interrupt of 100 us between the "now" read and the pop, or between an empty pop and the decoder call,
 * swept over the SOF of a 1-slot inventory (the second SOF fall's word arrives during it): never a false
 * LONE_EOF, always answered. (Reading "now" after the pop fails mode 2: a quiet stretch up to the late "now"
 * then hides the queued second SOF fall, LONE_EOF.) */
static void t_isr_race(void)
{
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    uint32_t n = 0;
    for (int mode = 1; mode <= 2; mode++)
    for (int32_t off = -2000; off <= 12000; off += off >= 2800 && off < 3600 ? 20 : 400) {
        reset_world();
        const uint64_t c0 = at_us(400);
        const uint64_t e1 = send(c0, q, ni);
        g_irq_in_ovr = mode;
        g_irq_at = c0 + (uint64_t)((int64_t)off * (int64_t)CPT);
        g_irq_dur = us_cyc(100);
        iso15693_tag_stats_t st = run(8);
        CHECK(st.lone_eofs == 0 && st.answered == 1 && st.frame_err == 0 && g_ntx == 1 && g_irqs_taken == 1,
              "ISR (mode %d) at SOF %+d ticks: lone %u answered %u fe %u irqs %u", mode, (int)off, st.lone_eofs, st.answered,
              st.frame_err, g_irqs_taken);
        if (g_ntx >= 1) check_tx(&g_tx[0], e1, a, inv_ans(a), false, 0, "answer after the ISR");
        n++;
    }
    CHECK(n > 80, "sweep size %u", n);
}

/* IRQ mask points (C5): enabled while receiving (an interrupt inside the frame runs at once), masked from the
 * EOF through the TX end (held off), unmasked at once when no answer is due */
static void t_irq_points(void)
{
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    reset_world();
    const uint64_t c0 = at_us(300);
    const uint64_t e1 = send(c0, q, ni);
    g_irq_at = c0 + us_cyc(200);
    g_irq_dur = us_cyc(20);
    iso15693_tag_stats_t st = run(8);
    CHECK(g_irqs_taken == 1 && g_irq_taken_cyc < c0 + us_cyc(210) && st.answered == 1,
          "IRQ inside the frame taken at once (%lld us late), answered %u",
          (long long)(((int64_t)g_irq_taken_cyc - (int64_t)(c0 + us_cyc(200))) / (int64_t)us_cyc(1)), st.answered);
    if (g_ntx >= 1) check_tx(&g_tx[0], e1, a, inv_ans(a), false, 0, "answer (IRQ in the frame)");

    reset_world();
    const uint64_t h1 = send(at_us(300), q, ni);
    g_irq_at = h1 + us_cyc(100);   /* between the EOF and the TX */
    g_irq_dur = us_cyc(500);
    st = run(8);
    CHECK(st.answered == 1 && st.late == 0, "masked: answered %u late %u", st.answered, st.late);
    if (g_ntx >= 1) {
        check_tx(&g_tx[0], h1, a, inv_ans(a), false, 0, "interrupt held off");
        CHECK(g_irqs_taken == 1 && g_irq_taken_cyc > g_tx[0].start_cyc, "the interrupt ran after the TX");
    }

    /* a frame without an answer (stay quiet): unmasked at its end, an interrupt 1 ms later runs before the
     * next frame */
    reset_world();
    uint8_t sq[32], r1[32];
    const uint32_t ns = quiet_req(sq);
    const uint32_t nr = read1_req(r1, 0, 0);
    const uint64_t i1 = send(at_us(300), sq, ns);
    g_irq_at = i1 + us_cyc(1000);
    g_irq_dur = us_cyc(100);
    const uint64_t i2c = i1 + us_cyc(3000);
    const uint64_t i2 = send(i2c, r1, nr);
    st = run(10);
    CHECK(st.answered == 1 && st.ignored == 1, "unmask: answered %u ignored %u", st.answered, st.ignored);
    CHECK(g_irqs_taken == 1 && g_irq_taken_cyc < i2c, "unmask: interrupt taken before the next frame");
    if (g_ntx >= 1) {
        uint8_t rb[5] = { 0x00, g_mem[0], g_mem[1], g_mem[2], g_mem[3] };
        check_tx(&g_tx[0], i2, rb, 5, false, 0, "read after the unmasked gap");
    }
}

/* clock: a 1 ms interrupt while hunting -> catch-up; 250 ms -> session restart; the longest answer (160 B,
 * 49.2 ms masked) -> no restart */
static void t_clock(void)
{
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    reset_world();
    g_irq_at = g_cyc + us_cyc(100);
    g_irq_dur = us_cyc(1000);
    const uint64_t e1 = send(at_us(1500), q, ni);
    iso15693_tag_stats_t st = run(8);
    CHECK(g_irqs_taken == 1 && st.clock_catchups >= 1 && st.clock_gaps == 0, "1 ms: taken %u catch-ups %u gaps %u",
          g_irqs_taken, st.clock_catchups, st.clock_gaps);
    CHECK(st.answered == 1 && st.late == 0, "1 ms: answered %u late %u", st.answered, st.late);
    if (g_ntx >= 1) check_tx(&g_tx[0], e1, a, inv_ans(a), false, 0, "after a clock catch-up");

    reset_world();
    g_irq_at = g_cyc + us_cyc(100);
    g_irq_dur = us_cyc(250000);
    const uint64_t e2 = send(at_us(251000), q, ni);
    st = run(258);
    CHECK(g_irqs_taken == 1 && st.clock_gaps == 1 && g_sess_starts == 2u, "250 ms: gaps %u session starts %u",
          st.clock_gaps, g_sess_starts);
    CHECK(st.answered == 1 && st.late == 0 && st.frames == 1 && g_ntx == 1, "250 ms: answered %u late %u",
          st.answered, st.late);
    if (g_ntx >= 1) check_tx(&g_tx[0], e2, a, inv_ans(a), false, 0, "after a 250 ms interrupt");

    /* 53 blocks x 3 B = the 160-byte cap at the high rate (41682 chips, 49.2 ms), then an inventory */
    reset_world();
    static uint8_t big[64 * 3];
    for (uint32_t i = 0; i < sizeof big; i++) big[i] = (uint8_t)(i * 7u + 1u);
    g_card.mem = big;
    g_card.nblocks = 64;
    g_card.bsize = 3;
    memset(g_card.lock, 0, sizeof g_card.lock);
    CHECK(iso15693_vicc_init(&g_v, &g_card), "big card");
    uint8_t rq[32];
    const uint8_t par[2] = { 0, 52 };
    const uint32_t nr = (uint32_t)iso15693_build_req(rq, 32, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_READN, g_card.uid,
                                                     par, 2);
    const uint64_t f1 = send(at_us(300), rq, nr);
    const uint64_t f2 = send(after_answer(f1, 162, false), q, ni);
    st = run(cyc_us(f2 - g_cyc) / 1000u + 8u);
    CHECK(st.answered == 2 && st.clock_gaps == 0 && st.late == 0 && g_ntx == 2,
          "49 ms TX: answered %u gaps %u late %u tx %u", st.answered, st.clock_gaps, st.late, g_ntx);
    if (g_ntx >= 2) {
        static uint8_t want[161];
        want[0] = 0x00;
        memcpy(want + 1, big, 159);
        check_tx(&g_tx[0], f1, want, 160, false, 0, "160-byte answer");
        CHECK(g_tx[0].nchips == 41682u, "41682 chips (%u)", g_tx[0].nchips);
        check_tx(&g_tx[1], f2, a, inv_ans(a), false, 0, "inventory after the 49 ms TX");
    }
}

/* O-S1.11: a 1-of-256 request whose EOF is lost; the next 1-of-4 request t2 after its last pause: the ERR fall
 * is re-fed as that request's SOF and it is answered. Also a complete 1-of-256 request. */
static void t_refeed_and_256(void)
{
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    uint32_t ok = 0;
    for (uint32_t d = 0; d <= 4000u; d += 500u) {
        reset_world();
        const uint64_t last = send_x(at_us(300), q, ni, 0, 256u, true);   /* returns the last data pause rise */
        const uint64_t e2 = send(last + nfc_cyc(ISO15693_T2_MIN_NFC) + d * CPT, q, ni);
        iso15693_tag_stats_t st = run(cyc_us(e2 - g_cyc) / 1000u + 8u);
        CHECK(st.frame_err == 1 && st.answered == 1 && g_ntx == 1 && st.lone_eofs == 0,
              "re-feed (+%u ticks): fe %u answered %u lone %u", (unsigned)d, st.frame_err, st.answered, st.lone_eofs);
        if (g_ntx >= 1) {
            check_tx(&g_tx[0], e2, a, inv_ans(a), false, 0, "request after a lost 1-of-256 EOF");
            ok++;
        }
    }
    CHECK(ok == 9, "re-feed sweep %u / 9", ok);
    reset_world();
    const uint64_t e1 = send_x(at_us(300), q, ni, 0, 256u, false);
    iso15693_tag_stats_t st = run(cyc_us(e1 - g_cyc) / 1000u + 8u);
    CHECK(st.coding256 == 1 && st.answered == 1 && g_ntx == 1, "1-of-256: coding256 %u answered %u", st.coding256,
          st.answered);
    if (g_ntx >= 1) check_tx(&g_tx[0], e1, a, inv_ans(a), false, 0, "1-of-256 inventory answer");
}

/* field: a 3 ms low resets a QUIET card (the inventory after it is answered); a 1 ms low does not */
static void t_field(void)
{
    uint8_t q[32], a[32], sq[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    const uint32_t ns = quiet_req(sq);
    for (int gap = 0; gap < 2; gap++) {
        reset_world();
        const uint64_t e1 = send(at_us(300), sq, ns);
        const uint64_t g0 = e1 + us_cyc(1000);
        const uint32_t low_us = gap ? 3000u : 1000u;
        add_low(g0, g0 + us_cyc(low_us));
        const uint64_t e2 = send(g0 + us_cyc(low_us) + us_cyc(1500), q, ni);
        iso15693_tag_stats_t st = run(cyc_us(e2 - g_cyc) / 1000u + 8u);
        CHECK(st.field_resets == (uint32_t)gap && st.answered == (uint32_t)gap && g_ntx == (uint32_t)gap,
              "%u us low: resets %u answered %u", low_us, st.field_resets, st.answered);
        if (gap && g_ntx >= 1) check_tx(&g_tx[0], e2, a, inv_ans(a), false, 0, "inventory after a field reset");
        CHECK(g_v.state == (gap ? ISO15693_ST_READY : ISO15693_ST_QUIET), "%u us low: state %u", low_us, g_v.state);
        if (gap) CHECK(g_sess_starts == 2u, "field reset: session restarted (%u)", g_sess_starts);
    }
}

/* 2.2 s without a frame: the env meter re-anchored every ISO15693_TAG_IDLE_RESET_MS, the session not */
static void t_long_idle(void)
{
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    reset_world();
    const uint64_t e1 = send(at_us(2200000), q, ni);
    iso15693_tag_stats_t st = run(2210);
    const uint32_t idle = 2200u / ISO15693_TAG_IDLE_RESET_MS;
    CHECK(g_env_starts == 1u + idle + 1u && g_sess_starts == 1u, "long idle: env starts %u (1 + %u + 1) sess %u",
          g_env_starts, (unsigned)idle, g_sess_starts);
    CHECK(st.answered == 1 && st.late == 0 && st.frames == 1, "long idle: answered %u", st.answered);
    if (g_ntx >= 1) check_tx(&g_tx[0], e1, a, inv_ans(a), false, 0, "inventory after 2.2 s idle");
}

/* ================= review fixes (contract §15 "Review fixes") ================= */

#define PAUSE_NFC ((uint64_t)ISO15693_PCD_PAUSE_Q * ISO15693_PCD_TX_UNIT_NFC)   /* VCD pause width (128/fc) */

/* the frame placed by an ins_* hook: its EOF pause fall / rise (the last data pause rise if no EOF) */
static uint64_t g_ins_fall, g_ins_rise;
static uint32_t g_stretch_us;
static uint8_t g_ins_blk = 3;
typedef uint64_t (*ins_fn)(uint64_t c);

/* A 16-slot round (our slot `slot`, binding spacing; 12-byte slot answer); ins(c) places one more VCD frame
 * from c before the lone EOF of slot `before` and returns the next xfer start. eofs[k] = the true EOF rise of
 * slot k (eofs[0]: the request). Returns the end of the round. */
static uint64_t round_ins(uint64_t c, uint8_t slot, int before, ins_fn ins, uint64_t *eofs)
{
    uint8_t q[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, false);
    eofs[0] = send(c, q, ni);
    c = slot == 0 ? after_answer(eofs[0], 12, false) : vcd_next(eofs[0], ISO15693_WAIT_T1, 12, 200);
    for (int k = 1; k < 16; k++) {
        if (k == before && ins != NULL) c = ins(c);
        eofs[k] = send_eof(c);
        c = k == slot ? after_answer(eofs[k], 12, false) : vcd_next(eofs[k], ISO15693_WAIT_T1, 12, 200);
    }
    return c;
}

/* an addressed read whose EOF never comes (decoder ERR: missing symbol, not a CRC error) */
static uint64_t ins_err(uint64_t c)
{
    uint8_t r1[32];
    const uint32_t nr = read1_req(r1, g_ins_blk, 0);
    g_ins_rise = send_x(c, r1, nr, 0, 4u, true);
    g_ins_fall = 0;
    return vcd_next(g_ins_rise, ISO15693_WAIT_T1, 12, 200);
}

/* an addressed read (a NOW answer) whose EOF pause is stretched to g_stretch_us */
static uint64_t ins_stretch(uint64_t c)
{
    uint8_t r1[32];
    const uint32_t nr = read1_req(r1, g_ins_blk, 0);
    const uint64_t e = send(c, r1, nr);
    g_ins_fall = e - nfc_cyc(PAUSE_NFC);
    g_ins_rise = g_ins_fall + us_cyc(g_stretch_us);
    add_low(g_ins_fall, g_ins_rise);
    if (g_stretch_us >= 700u) {   /* the time base stalls from 6 us after the fall to 700 us after it */
        g_freeze_from = g_ins_fall + us_cyc(6);
        g_freeze_to = g_ins_fall + us_cyc(700);
    }
    return g_ins_rise + us_cyc(3000);
}

/* an addressed read (a NOW answer) with an env overrun between its EOF (bytes final, answer prepared, IRQs
 * masked) and the EOF rise (DONE): the END word lands at fall + G_eff (40/fc), the rise at fall + 128/fc */
static uint64_t ins_ovr_eof(uint64_t c)
{
    uint8_t r1[32];
    const uint32_t nr = read1_req(r1, g_ins_blk, 0);
    const uint64_t e = send(c, r1, nr);
    g_ins_fall = e - nfc_cyc(PAUSE_NFC);
    g_ins_rise = e;
    g_force_ovr_at = g_ins_fall + nfc_cyc(PAUSE_NFC * 3u / 4u);
    return vcd_next(e, ISO15693_WAIT_T1, 12, 200);
}

/* an addressed read with an env overrun in its 4th byte (decoder in DATA). The block is chosen so that the
 * frame's last data symbol is 0 or 3: the restarted decoder then cannot take the tail for an SOF (only a last
 * symbol 2 + the EOF is 640/fc, the D-S1.3 residual (b); 1 + the EOF is 896/fc, a 1-of-256 SOF), so the
 * overrun's own frame_error is the only one (frame_err exactly 1). */
static uint8_t clean_tail_blk(void)
{
    for (uint8_t b = 0; b < ISO15693_GENERIC_BLOCKS; b++) {
        uint8_t r1[32], wire[40];
        const uint32_t nr = read1_req(r1, b, 0);
        const uint32_t wn = synth15693_frame(r1, nr, 0, wire, sizeof wire);
        const uint8_t last = (uint8_t)(wire[wn - 1u] >> 6);
        if (last == 0u || last == 3u) return b;
    }
    CHECK(0, "no block with a clean frame tail");
    return 0;
}
static uint64_t ins_ovr_data(uint64_t c)
{
    uint8_t r1[32];
    const uint32_t nr = read1_req(r1, clean_tail_blk(), 0);
    const uint64_t e = send(c, r1, nr);
    g_force_ovr_at = c + nfc_cyc(1024u + 4096u * 3u);
    g_ins_rise = e;
    return vcd_next(e, ISO15693_WAIT_T1, 12, 200);
}

/* a 70-byte request (> ISO15693_VICC_RX_MAX; built from the reference pause positions, the encoder stops at
 * ISO15693_WIRE_MAX): decoder ERR with RF_OVERFLOW (too_long). Clean tail as ins_ovr_data (a last symbol 1
 * would make the tail a 1-of-256 SOF for the restarted decoder, which then takes the next lone EOFs for
 * 1-of-256 data until a position error: the round is already over then, see §15 "Review fixes"). */
static uint64_t ins_long(uint64_t c)
{
    uint8_t d[68], wire[72];
    uint32_t wn = 0;
    for (uint32_t seed = 0; seed < 64u; seed++) {
        for (uint32_t i = 0; i < sizeof d; i++) d[i] = (uint8_t)(0x21u + 3u * i + seed);
        d[0] = ISO15693_VCD_FLAGS_BASE;
        d[1] = ISO15693_CMD_READ1;
        wn = synth15693_frame(d, sizeof d, 0, wire, sizeof wire);
        if ((wire[wn - 1u] >> 6) == 0u || (wire[wn - 1u] >> 6) == 3u) break;
    }
    CHECK((wire[wn - 1u] >> 6) == 0u || (wire[wn - 1u] >> 6) == 3u, "70-byte frame with a clean tail");
    uint32_t end = 0;
    const uint32_t nf = synth15693_vcd_falls(wire, wn, 4u, s_fl, 2048u, &end);
    CHECK(wn == 70u && nf == 2u + 4u * 70u + 1u, "70-byte frame: %u falls", (unsigned)nf);
    for (uint32_t i = 0; i < nf; i++) add_low(c + nfc_cyc(s_fl[i]), c + nfc_cyc(s_fl[i] + PAUSE_NFC));
    g_ins_rise = c + nfc_cyc(s_fl[nf - 1u] + PAUSE_NFC);
    return vcd_next(g_ins_rise, ISO15693_WAIT_T1, 12, 200);
}

/* the round ended by the inserted frame: no slot answer at all, round state cleared */
static void check_round_ended(const iso15693_tag_stats_t *st, const char *what)
{
    CHECK(st->answered == 0 && g_ntx == 0 && st->lone_eofs == 15 && g_v.inv_slot == ISO15693_INV_NONE,
          "%s: answered %u tx %u lone %u inv_slot %u (the round must end at that frame)", what, st->answered, g_ntx,
          st->lone_eofs, g_v.inv_slot);
}

/* option-1 write, then the inserted frame, then the lone EOF: the pending answer must be gone */
static iso15693_tag_stats_t pending_then(ins_fn ins, uint64_t *eof_rise)
{
    uint8_t w[32];
    static const uint8_t D[4] = { 0x5A, 0xA5, 0x0F, 0xF0 };
    const uint32_t nw = write1_opt_req(w, 7, D);
    const uint64_t e1 = send(at_us(300), w, nw);
    const uint64_t c = ins(vcd_next(e1, ISO15693_WAIT_T1, 4, 300));
    *eof_rise = send_eof(c);
    iso15693_tag_stats_t st = run(cyc_us(*eof_rise - g_cyc) / 1000u + 4u);
    CHECK(memcmp(g_mem + 28, D, 4) == 0, "the option-1 write itself applied");
    return st;
}

/* [R-4] a decoder ERR (not a CRC error) ends a 16-slot round and drops a pending option-1 answer (§11 step 6) */
static void t_err_frame(void)
{
    reset_world();
    set_slot(9);
    uint64_t e[16];
    const uint64_t end = round_ins(at_us(300), 9, 4, ins_err, e);
    iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.frame_err == 1 && st.crc_err == 0 && st.frames == 2, "ERR in the round: fe %u crc %u frames %u",
          st.frame_err, st.crc_err, st.frames);
    check_round_ended(&st, "ERR in the round");
    /* the same frame outside a round: an inventory after it is answered (the ERR does not lose the next frame) */
    reset_world();
    set_slot(9);
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    const uint64_t e2 = send(ins_err(at_us(300)), q, ni);
    st = run(cyc_us(e2 - g_cyc) / 1000u + 4u);
    CHECK(st.frame_err == 1 && st.answered == 1 && g_ntx == 1, "ERR then inventory: fe %u answered %u", st.frame_err,
          st.answered);
    if (g_ntx >= 1) check_tx(&g_tx[0], e2, a, inv_ans(a), false, 0, "inventory after an ERR frame");
    /* pending option-1 answer, an ERR frame, the lone EOF: no answer */
    reset_world();
    uint64_t r = 0;
    st = pending_then(ins_err, &r);
    CHECK(st.frame_err == 1 && st.lone_eofs == 1 && st.answered == 0 && g_ntx == 0 && g_v.pend_len == 0,
          "pending + ERR: fe %u lone %u answered %u pend %u", st.frame_err, st.lone_eofs, st.answered, g_v.pend_len);
}

/* [R-5] env overrun inside a frame (DATA) with a clean tail: exactly one frame_err, and that frame_error alone
 * ends the round / drops the pending answer */
static void t_overrun_data_exact(void)
{
    reset_world();
    set_slot(9);
    uint64_t e[16];
    const uint64_t end = round_ins(at_us(300), 9, 4, ins_ovr_data, e);
    iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.rx_overrun == 1 && st.frame_err == 1 && st.crc_err == 0, "DATA overrun in the round: ovr %u fe %u crc %u",
          st.rx_overrun, st.frame_err, st.crc_err);
    check_round_ended(&st, "DATA overrun in the round");
    reset_world();
    uint64_t r = 0;
    st = pending_then(ins_ovr_data, &r);
    CHECK(st.rx_overrun == 1 && st.frame_err == 1 && st.lone_eofs == 1 && st.answered == 0 && g_ntx == 0 &&
              g_v.pend_len == 0,
          "pending + DATA overrun: ovr %u fe %u lone %u answered %u", st.rx_overrun, st.frame_err, st.lone_eofs,
          st.answered);
}

/* [R-7] the answer-prepared drop paths commit the frame (round ended), and too_long is counted:
 *   - EOF pause stretched to 100 us: the decoder's ERR (pause > ISO15693_TAG_PAUSE_MAX_TICKS) with the answer
 *     prepared (commit(false)); any stretch takes this path while the time base runs (_idle times the pause);
 *   - stretched to 800 us with the time base stalled from 6 us after the fall to 700 us after it (the
 *     decoder's "now" stops, so only the us-timer bound can end the wait): the ISO15693_TAG_EOF_WAIT_US drop
 *     (commit(false), frame_err, IRQs unmasked after 500 us: an interrupt at fall + 600 us runs before the
 *     stall ends; with the wait bound removed the IRQs stay masked until the decoder ERRs after the stall);
 *   - an env overrun between the EOF and its rise (commit(false), late);
 *   - a 70-byte request (too_long, frame_err). */
static void t_drop_paths(void)
{
    static const uint32_t L[2] = { 100, 800 };
    for (int k = 0; k < 2; k++) {
        reset_world();
        set_slot(9);
        g_stretch_us = L[k];
        uint64_t e[16];
        const uint64_t end = round_ins(at_us(300), 9, 4, ins_stretch, e);
        if (k == 1) {
            g_irq_at = g_ins_fall + us_cyc(600);
            g_irq_dur = us_cyc(20);
        }
        iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
        CHECK(st.frame_err == 1 && st.frames == 2 && st.late == 0, "EOF stretched %u us: fe %u frames %u late %u",
              L[k], st.frame_err, st.frames, st.late);
        check_round_ended(&st, k ? "EOF stretched 800 us" : "EOF stretched 100 us");
        if (k == 1)
            CHECK(g_irqs_taken == 1 && g_irq_taken_cyc < g_ins_fall + us_cyc(610),
                  "EOF wait: IRQs unmasked by the us-timer bound, before the stall ends (taken %lld us after the fall)",
                  (long long)(((int64_t)g_irq_taken_cyc - (int64_t)g_ins_fall) / (int64_t)us_cyc(1)));
        /* ... and the same with a pending option-1 answer */
        reset_world();
        uint64_t r = 0;
        st = pending_then(ins_stretch, &r);
        CHECK(st.frame_err == 1 && st.lone_eofs == 1 && st.answered == 0 && g_ntx == 0 && g_v.pend_len == 0,
              "pending + EOF stretched %u us: fe %u lone %u answered %u", L[k], st.frame_err, st.lone_eofs,
              st.answered);
    }
    reset_world();
    set_slot(9);
    uint64_t e[16];
    uint64_t end = round_ins(at_us(300), 9, 4, ins_ovr_eof, e);
    iso15693_tag_stats_t st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.rx_overrun == 1 && st.late == 1 && st.frame_err == 0 && st.frames == 2,
          "overrun at the EOF: ovr %u late %u fe %u frames %u", st.rx_overrun, st.late, st.frame_err, st.frames);
    check_round_ended(&st, "overrun between the EOF and its rise");

    reset_world();
    set_slot(9);
    end = round_ins(at_us(300), 9, 4, ins_long, e);
    st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.too_long == 1 && st.frame_err >= 1 && st.crc_err == 0, "70-byte request: too_long %u fe %u crc %u",
          st.too_long, st.frame_err, st.crc_err);
    check_round_ended(&st, "70-byte request");
}

/* [R-6] the from_edge re-feed (O-S1.11, §11 step 6) for results that draw no answer:
 *   - EOF (a 16-slot request, our slot 1 later: kind NONE): an interrupt inside its EOF pause queues the fall
 *     and the rise, _edge(rise) returns the EOF, and that rise must start the new decoder's carrier: the
 *     first lone EOF comes at t3min (6432/fc after the rise) and needs ISO15693_TAG_LONE_LEAD_TICKS of it, so
 *     counted from "now" (the interrupt ends 400 us after the fall) it would be missed;
 *   - LONE_EOF (no round, no pending answer: NONE): decided 2048/fc + G after its fall; an interrupt over that
 *     instant that ends just after the next request's first SOF pause makes _edge(that fall) return the
 *     LONE_EOF, and the fall must be re-fed (the request is otherwise lost);
 *   - an interrupt swept over the EOF pause of a silent frame (stay quiet), then a read. */
static void t_refeed_edge(void)
{
    uint8_t q[32], a[32];
    reset_world();
    set_slot(1);
    uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, false);
    uint64_t e[16];
    e[0] = send(at_us(300), q, ni);
    uint64_t c = e[0] + nfc_cyc(ISO15693_T3_MIN_NFC - ISO15693_PCD_EOF_LEAD_Q * ISO15693_PCD_TX_UNIT_NFC);
    for (int k = 1; k < 16; k++) {
        e[k] = send_eof(c);   /* slot 1's EOF pause falls t3min after the request's EOF rise */
        c = k == 1 ? after_answer(e[k], 12, false) : vcd_next(e[k], ISO15693_WAIT_T1, 12, 200);
    }
    g_irq_at = e[0] - nfc_cyc(PAUSE_NFC) + us_cyc(2);   /* inside the request's EOF pause */
    g_irq_dur = us_cyc(400);
    iso15693_tag_stats_t st = run(cyc_us(c - g_cyc) / 1000u + 3u);
    CHECK(g_irqs_taken == 1 && st.answered == 1 && g_ntx == 1 && st.lone_eofs == 15 && st.frame_err == 0 &&
              st.ignored == 1,
          "EOF re-feed: irqs %u answered %u lone %u fe %u ignored %u", g_irqs_taken, st.answered, st.lone_eofs,
          st.frame_err, st.ignored);
    if (g_ntx >= 1) check_tx(&g_tx[0], e[1], a, inv_ans(a), false, 0, "slot 1 at t3min after an ISR");

    reset_world();
    ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    const uint64_t l1 = send_eof(at_us(300));
    const uint64_t lf = l1 - nfc_cyc(PAUSE_NFC);
    /* the request's first SOF pause falls t3min after the lone EOF's rise (the SOF pause is its first action) */
    const uint64_t c2 = l1 + nfc_cyc(ISO15693_T3_MIN_NFC);
    const uint64_t e2 = send(c2, q, ni);
    g_irq_at = lf + us_cyc(120);                         /* before the LONE_EOF decision (fall + ~148 us) */
    g_irq_dur = c2 + us_cyc(10) - g_irq_at;              /* ... until just after the request's first pause */
    st = run(cyc_us(e2 - g_cyc) / 1000u + 4u);
    CHECK(g_irqs_taken == 1 && st.lone_eofs == 1 && st.answered == 1 && g_ntx == 1 && st.frame_err == 0 &&
              st.rx_overrun == 0,
          "LONE_EOF re-feed: irqs %u lone %u answered %u fe %u ovr %u", g_irqs_taken, st.lone_eofs, st.answered,
          st.frame_err, st.rx_overrun);
    if (g_ntx >= 1) check_tx(&g_tx[0], e2, a, inv_ans(a), false, 0, "request whose first pause ended a LONE_EOF");

    /* stay quiet with an interrupt swept over its EOF pause, then a read: answered, no frame error */
    uint32_t bad = 0, n = 0;
    for (int32_t off = -300; off <= 300; off += 20) {
        reset_world();
        uint8_t sq[32], r1[32];
        const uint32_t ns = quiet_req(sq);
        const uint32_t nr = read1_req(r1, 0, 0);
        const uint64_t i1 = send(at_us(300), sq, ns);
        const uint64_t i2 = send(i1 + us_cyc(3000), r1, nr);
        g_irq_at = i1 + (uint64_t)((int64_t)off * (int64_t)CPF);
        g_irq_dur = us_cyc(20);
        iso15693_tag_stats_t st = run(cyc_us(i2 - g_cyc) / 1000u + 8u);
        n++;
        if (!(st.answered == 1 && st.ignored == 1 && st.frame_err == 0 && st.lone_eofs == 0)) bad++;
        CHECK(st.answered == 1 && st.ignored == 1 && st.frame_err == 0 && st.lone_eofs == 0,
              "ISR %+d/fc at the quiet EOF rise: answered %u ignored %u fe %u lone %u", (int)off, st.answered,
              st.ignored, st.frame_err, st.lone_eofs);
    }
    CHECK(n > 25u && bad == 0u, "quiet-EOF ISR sweep %u / %u", bad, n);
}

/* [R-1] run boundaries (the demo recalibrates between runs, the tag does not listen then):
 *   - a run whose duration ends inside a 16-slot round goes on until the round is over (our slot answered);
 *   - a run ending before a pending option-1 answer's EOF waits for it;
 *   - a round left open (the VCD stalls past ISO15693_TAG_RUN_GRACE_US) is ended at the next run's start:
 *     lone EOFs sent between the runs were never counted, so the card must not answer a later one. */
static void t_run_boundary(void)
{
    uint8_t a[32];
    reset_world();
    set_slot(9);
    uint64_t e[16];
    const uint64_t end = round16(at_us(300), ISO15693_VCD_FLAGS_BASE, e, -1, 12, false, 9);
    const uint64_t t_start = g_cyc;
    iso15693_tag_stats_t st = run(cyc_us(e[3] - g_cyc) / 1000u + 1u);   /* duration ends after slot 3's EOF */
    CHECK(st.answered == 1 && g_ntx == 1 && st.lone_eofs == 9 && g_v.inv_slot == ISO15693_INV_NONE,
          "run end deferred to the round's end: answered %u lone %u inv_slot %u", st.answered, st.lone_eofs,
          g_v.inv_slot);
    if (g_ntx >= 1) check_tx(&g_tx[0], e[9], a, inv_ans(a), false, 0, "slot 9 in a deferred run");
    CHECK(g_cyc > e[9] && g_cyc < e[10], "the run ended between slots 9 and 10 (%lld us after the start)",
          (long long)cyc_us(g_cyc - t_start));
    st = run(cyc_us(end - g_cyc) / 1000u + 3u);
    CHECK(st.answered == 0 && st.lone_eofs == 6 && g_ntx == 1, "next run: answered %u lone %u", st.answered,
          st.lone_eofs);

    /* pending option-1 answer: a 2 ms run waits for the EOF ISO15693_VCD_OPT_EOF_DELAY_US later */
    reset_world();
    uint8_t w[32];
    static const uint8_t D[4] = { 9, 8, 7, 6 };
    const uint32_t nw = write1_opt_req(w, 5, D);
    const uint64_t p1 = send(at_us(300), w, nw);
    const uint64_t p2 = send_eof(vcd_next(p1, ISO15693_WAIT_T1, 4, ISO15693_VCD_OPT_EOF_DELAY_US));
    st = run(cyc_us(p1 - g_cyc) / 1000u + 2u);
    CHECK(st.answered == 1 && g_ntx == 1 && st.lone_eofs == 1 && g_v.pend_len == 0,
          "run end deferred to the option-1 EOF: answered %u lone %u", st.answered, st.lone_eofs);
    if (g_ntx >= 1) check_tx(&g_tx[0], p2, (const uint8_t[]){ 0x00 }, 1, false, 0, "option-1 answer in a deferred run");

    /* the VCD stalls 450 ms after slot 3: run 1 ends at the grace with the round open; slots 4 and 5 are sent
     * while no run listens; run 2 hears slots 6..15 and must stay silent (the round ended at its start) */
    reset_world();
    set_slot(9);
    uint8_t q[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, false);
    e[0] = send(at_us(300), q, ni);
    uint64_t c = vcd_next(e[0], ISO15693_WAIT_T1, 12, 200);
    for (int k = 1; k <= 3; k++) {
        e[k] = send_eof(c);
        c = vcd_next(e[k], ISO15693_WAIT_T1, 12, 200);
    }
    const uint64_t r1_start = g_cyc;
    const uint32_t dur_ms = cyc_us(e[3] - g_cyc) / 1000u + 1u;
    st = run(dur_ms);
    CHECK(st.lone_eofs == 3 && st.answered == 0 && g_v.inv_slot == 9u &&
              cyc_us(g_cyc - r1_start) >= dur_ms * 1000u + ISO15693_TAG_RUN_GRACE_US,
          "run 1 ends at the grace with the round open: lone %u inv_slot %u after %u us", st.lone_eofs, g_v.inv_slot,
          cyc_us(g_cyc - r1_start));
    c = g_cyc + us_cyc(1000);
    for (int k = 4; k <= 5; k++) {   /* not heard: no run */
        e[k] = send_eof(c);
        c = vcd_next(e[k], ISO15693_WAIT_T1, 12, 200);
    }
    g_cyc = c;   /* the demo's recalibration time */
    c += us_cyc(500);
    for (int k = 6; k < 16; k++) {
        e[k] = send_eof(c);
        c = vcd_next(e[k], ISO15693_WAIT_T1, 12, 200);
    }
    st = run(cyc_us(c - g_cyc) / 1000u + 3u);
    CHECK(st.lone_eofs == 10 && st.answered == 0 && g_ntx == 0 && g_v.inv_slot == ISO15693_INV_NONE,
          "run 2 after a blind time: lone %u answered %u tx %u (no answer in a wrong slot)", st.lone_eofs,
          st.answered, g_ntx);
}

/* [R-6] the O-S1.11 re-feed of the final _edge call's own edge after an ERR: a 1-of-256 request lost its EOF,
 * the next 1-of-4 request comes t2 later; an interrupt (any HAL call) swept over that request's first SOF
 * pause queues its fall and rise, so the ERR comes from _edge(rise) and the rise must be re-fed. */
static void t_refeed_err_isr(void)
{
    uint8_t q[32], a[32];
    const uint32_t ni = inv_req(q, ISO15693_VCD_FLAGS_BASE, true);
    uint32_t fails = 0, n = 0;
    static const uint32_t durs[2] = { 20, 60 };
    for (int di = 0; di < 2; di++)
        for (int32_t off = -200; off <= 1200; off += 20) {   /* 1/fc from the second request's start */
            reset_world();
            const uint64_t last = send_x(at_us(300), q, ni, 0, 256u, true);
            const uint64_t c2 = last + nfc_cyc(ISO15693_T2_MIN_NFC);
            const uint64_t e2 = send(c2, q, ni);
            g_irq_at = c2 + (uint64_t)((int64_t)off * (int64_t)CPF);
            g_irq_dur = us_cyc(durs[di]);
            iso15693_tag_stats_t st = run(cyc_us(e2 - g_cyc) / 1000u + 8u);
            n++;
            const bool ok = st.answered == 1 && g_ntx == 1 && st.frame_err == 1;
            if (!ok) fails++;
            CHECK(ok, "ISR %u us at %+d/fc of the request after a lost 1-of-256 EOF: fe %u answered %u lone %u",
                  durs[di], (int)off, st.frame_err, st.answered, st.lone_eofs);
            if (g_ntx >= 1) check_tx(&g_tx[0], e2, a, inv_ans(a), false, 0, "request after the ERR + ISR");
        }
    CHECK(n == 142u && fails == 0u, "ERR re-feed ISR sweep: %u / %u failed", fails, n);
}

/* M3 §3.6: iso15693_tag_engine_deinit releases the SM2 it owns (and the env RX SM), is idempotent and the
 * engine re-initialises after it; a SM2 held by another personality is left alone. */
static void t_deinit(void)
{
    g_sm2_releases = g_env_releases = 0;
    CHECK(g_sm2_owner == RF_TAG_SM2_CHIP16, "init took SM2");
    CHECK(iso15693_tag_engine_deinit(), "deinit after init");
    CHECK(g_sm2_owner == RF_TAG_SM2_NONE && g_sm2_releases == 1 && g_env_releases == 1, "SM2 released once");
    CHECK(!iso15693_tag_engine_deinit(), "second deinit -> false");
    CHECK(g_sm2_releases == 1 && g_env_releases == 1, "nothing released twice");
    CHECK(iso15693_tag_engine_init(), "re-init after deinit");
    CHECK(g_sm2_owner == RF_TAG_SM2_CHIP16, "re-init took SM2 again");
    g_sm2_owner = RF_TAG_SM2_FELICA;   /* another personality's program on SM2 (not ours to release) */
    CHECK(iso15693_tag_engine_deinit(), "deinit (SM2 not ours)");
    CHECK(g_sm2_owner == RF_TAG_SM2_FELICA && g_sm2_releases == 1 && g_env_releases == 2, "foreign SM2 left alone");
    g_sm2_owner = RF_TAG_SM2_NONE;
    CHECK(iso15693_tag_engine_init(), "init again");
}

int main(void)
{
    CHECK(iso15693_tag_engine_init(), "init");
    CHECK(iso15693_tag_engine_init(), "init idempotent");
    t_params();
    t_flow();
    t_anchor();
    t_slots();
    t_bad_crc();
    t_pending();
    t_dual_and_low();
    t_late_and_commit();
    t_overrun();
    t_isr_race();
    t_irq_points();
    t_clock();
    t_refeed_and_256();
    t_field();
    t_long_idle();
    t_err_frame();
    t_overrun_data_exact();
    t_drop_paths();
    t_refeed_edge();
    t_refeed_err_isr();
    t_run_boundary();
    t_deinit();
    printf("fwtest_iso15693_tag_engine (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
