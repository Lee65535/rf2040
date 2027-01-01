// SPDX-License-Identifier: MIT
/* Host test (docs/m2c-felica-design.md §11, §13, slice S4): the REAL src/engine/felica_tag_engine.c
 * (with the real felica_codec tag decoder / TX encoder and felica_card) against a cycle-level mock
 * of the tag HAL (src/hal/rf_tag.h):
 *   - pause FIFO: one word per reader falling edge (a 10 % ASK dip), pushed RF_TAG_PUSH_LATENCY-ish
 *     (18 ticks) after the fall, quantised like rf_rx_pause.pio (2-tick grid, interval 2w + 5:
 *     the word's tick is 0..2 ticks after the fall, never before), 8 deep with a sticky overrun;
 *   - 16-bit time base (counter = session tick + RF_TAG_TB_OFFSET, floor), us timer from the
 *     clk_sys cycle axis of the build's ratio (cycles * 1000 / RF_SYSCLK_KHZ_NOMINAL);
 *   - rf_tag_tx_felica_at(): the documented late rule (> 1 tick past -> RF_TIMEOUT, nothing sent),
 *     start at counter == start16, each half lasts 160 ticks (80 at 424), pause words arriving during
 *     it are drained into rf_tag_rx_take_skipped(); optional self-reception dips (one edge per
 *     load-on half) during the TX and just after it;
 *   - tag-RX pin level (field present / gap), IRQ masking (tests/host/mock/hardware/sync.h) with
 *     optional injected interrupts that steal CPU time while IRQs are enabled.
 * Reader frames come from felica_pcd_encode() at scheduled cycles (true command end = the end of
 * the last CRC bit, one half before the end of the actions). Answers are decoded back from the TX
 * halves (preamble, B2 4D, LEN, CRC) and their start is checked against the §2.2 rule: Polling
 * [slot start, + 64/fc], never early; other commands >= T_end + FELICA_TAG_MIN_TURN_NFC.
 * Scenarios: Polling (TSN 0 and 3), Read after Polling, abandon-on-pause during the slot wait,
 * late (an IRQ across the guard), clock catch-up (a 1 ms IRQ early in the wait), self-reception
 * guard, CRC error, field-gap session reset, overrun, IRQ windows, random slot policy helper; review
 * fixes (§15.5): the guard deciding a frame, the MAC session across long chains and a field gap,
 * a slot wait stalled past T_tx by 0.5..1 ms, an IRQ inside the session restart, the O-S4.8 re-feed,
 * slot policy 1 (built with -DFELICA_TAG_SLOT_POLICY=1). run.sh builds it at both ratios, policy 0
 * and 1. The engine reads no rf_board pin itself (the HAL does), so the
 * board slice adds nothing here: one board. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "felica_tag_engine.h"
#include "felica_card.h"
#include "felica_codec.h"
#include "felica_frame.h"
#include "felica_pcd.h"
#include "hal/rf_tag.h"
#include "rf_engine.h"
#include "rf_ratio.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"
#include "synthfelica.h"
#if RF2040_APP
#include "app/rf_arena.h"
#endif

#define CPF ((uint64_t)RF_SYS_PER_FC)
#define CPT ((uint64_t)RF_SYS_PER_TAG_TICK)
static uint32_t cyc_us(uint64_t c) { return (uint32_t)(c * 1000u / RF_SYSCLK_KHZ_NOMINAL); }
static uint64_t us_cyc(uint64_t us) { return us * RF_SYSCLK_KHZ_NOMINAL / 1000u; }

int g_irq_depth, g_irq_errors;
static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 40) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------- simulated hardware ---------------- */
static uint64_t g_cyc;
static sim_timer_t g_timer;

/* injected interrupt: steals irq_dur cycles at the first mock call at/after irq_at with IRQs on */
static uint64_t g_irq_at = UINT64_MAX, g_irq_dur, g_irq_taken_at;
static uint32_t g_irqs_taken;
static void tick_cost(uint32_t c)
{
    g_cyc += c;
    if (g_irq_depth == 0 && g_cyc >= g_irq_at) {
        g_irq_taken_at = g_cyc;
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

#define MAXE 200000
static uint64_t g_e[MAXE];         /* falling edges (cycles), sorted */
static uint8_t g_eself[MAXE];      /* 1 = self-reception (inserted by TX) */
static size_t g_ne, g_pi;          /* count, next to produce */
static size_t g_delayed_pop;        /* model CPU work before reading this edge */
static uint64_t g_pop_ready;
static uint64_t g_sess_cyc;
static bool g_sess;
static uint32_t g_Q;               /* quantised tick of the last produced word */
static bool g_overrun;
static uint64_t g_force_overrun_at = UINT64_MAX;
static uint32_t g_skipped, g_starts, g_stops, g_self_words;
static bool g_self_rx;             /* inject self-reception dips during / after TX */
static uint64_t g_field_off_from = UINT64_MAX, g_field_off_to;
/* review fixes (§15.5): the tag-RX pin reads low for this many ticks after every TX end (the ENV
 * comparator's ring-down after our own load modulation; 0 = off) */
static uint32_t g_post_tx_low_ticks;
static uint64_t g_tx_end_cyc;
static bool g_tx_any;
/* hook: after TX number g_hook_tx ends, schedule a reader frame (see t_guard_matters) */
static int g_hook_tx = -1;
static void (*g_hook)(uint64_t end_cyc);

#define PUSH_LAT_CYC (18u * CPT)
#define FIFO_DEPTH 8u

static uint32_t sess_tick(void) { return (uint32_t)((g_cyc - g_sess_cyc) / CPT); }

static void insert_edge(uint64_t c, uint8_t self)
{
    if (g_ne >= MAXE) { CHECK(0, "edge table full"); return; }
    size_t i = g_ne++;
    while (i > g_pi && g_e[i - 1] > c) { g_e[i] = g_e[i - 1]; g_eself[i] = g_eself[i - 1]; i--; }
    g_e[i] = c;
    g_eself[i] = self;
}

/* the word of edge g_pi (quantised like the PIO, never before the fall) */
static uint32_t produce(void)
{
    uint32_t tk = (uint32_t)((g_e[g_pi] - g_sess_cyc + CPT - 1u) / CPT);
    int32_t iv = (int32_t)(tk - g_Q);
    uint32_t w = iv <= 5 ? 0u : (uint32_t)(iv - 4) / 2u;   /* ceil((iv - 5) / 2) */
    g_Q += 2u * w + 5u;
    if (g_eself[g_pi])
        g_self_words++;
    g_pi++;
    return w;
}

static void check_fifo(void)
{
    if (!g_sess) return;
    while (g_pi < g_ne && g_e[g_pi] < g_sess_cyc) g_pi++;   /* before the session: not seen */
    size_t k = g_pi, pend = 0;
    while (k < g_ne && g_e[k] + PUSH_LAT_CYC <= g_cyc) { pend++; k++; }
    if (pend > FIFO_DEPTH) g_overrun = true;
    if (g_cyc >= g_force_overrun_at) { g_overrun = true; g_force_overrun_at = UINT64_MAX; }
}

bool rf_engine_init(void) { return true; }
bool rf_tag_init(void) { return true; }
/* M3 (docs/m3-design.md §3.6): the PIO1 SM2 owner / release model of tag.c */
static rf_tag_sm2_t g_sm2_owner;
static uint32_t g_sm2_releases, g_env_releases;
static uint32_t tx_ticks = FELICA_HALF_TICKS;
static uint32_t rx_ticks = FELICA_HALF_TICKS;
#if RF2040_APP
void rf_tag_felica_rate(bool fast) { tx_ticks = FELICA_HALF_TICKS >> fast; }
#endif
rf_tag_sm2_t rf_tag_sm2_owner(void) { return g_sm2_owner; }
void rf_tag_sm2_release(void) { g_sm2_owner = RF_TAG_SM2_NONE; g_sm2_releases++; }
void rf_tag_env_rx_release(void) { g_env_releases++; }
bool rf_tag_felica_init(void) { g_sm2_owner = RF_TAG_SM2_FELICA; return true; }
void rf_field_off(void) { tick_cost(20); }

void rf_tag_rx_start(void)
{
    tick_cost(60);
    g_sess_cyc = g_cyc;
    g_sess = true;
    g_Q = 0;
    g_overrun = false;
    g_skipped = 0;
    g_starts++;
    while (g_pi < g_ne && g_e[g_pi] < g_sess_cyc) g_pi++;
}

void rf_tag_rx_stop(void) { tick_cost(30); g_sess = false; g_stops++; }

bool rf_tag_rx_pop(uint32_t *word)
{
    if (g_pi == g_delayed_pop && g_cyc < g_pop_ready)
        tick_cost((uint32_t)(g_pop_ready - g_cyc));
    tick_cost(8);
    check_fifo();
    if (!g_sess || g_overrun || g_pi >= g_ne || g_e[g_pi] + PUSH_LAT_CYC > g_cyc) return false;
    *word = produce();
    return true;
}

bool rf_tag_rx_overrun(void) { tick_cost(4); check_fifo(); return g_overrun; }

uint16_t rf_tag_now16(void) { tick_cost(6); return (uint16_t)(sess_tick() + (uint32_t)RF_TAG_TB_OFFSET); }

uint32_t rf_tag_rx_take_skipped(void) { uint32_t s = g_skipped; g_skipped = 0; return s; }

bool rf_tag_rx_level(void)
{
    tick_cost(4);
    if (g_tx_any && g_cyc >= g_tx_end_cyc && g_cyc < g_tx_end_cyc + (uint64_t)g_post_tx_low_ticks * CPT)
        return false;
    return !(g_cyc >= g_field_off_from && g_cyc < g_field_off_to);
}

typedef struct {
    uint32_t start_tick;      /* session tick of half 0 */
    uint64_t start_cyc;
    uint32_t nhalves;
    uint8_t  pkt[FELICA_PKT_MAX];
    uint32_t len;             /* decoded LEN (0: undecodable) */
    uint32_t preamble;
    bool     late;
    bool     masked;
} txrec_t;
static txrec_t g_tx[64];
static uint32_t g_ntx, g_tx_unmasked;

/* Manchester decode of the tag halves: 0 = (1,0), 1 = (0,1) */
static void decode_tx(txrec_t *r, const uint8_t *h, uint32_t nh)
{
    uint32_t k = 0, zeros = 0;
    r->len = 0;
    while (k + 1 < nh && h[k] == 1 && h[k + 1] == 0) { zeros++; k += 2; }
    r->preamble = zeros;
    uint8_t bytes[FELICA_PKT_MAX + 4];
    uint32_t nb = 0, need = 3;   /* SYNC0 SYNC1 LEN, then LEN - 1 + 2 more */
    while (nb < need && nb < sizeof bytes) {
        uint32_t v = 0;
        for (int b = 0; b < 8; b++) {
            if (k + 1 >= nh) return;
            if (h[k] == 1 && h[k + 1] == 0) v <<= 1;
            else if (h[k] == 0 && h[k + 1] == 1) v = (v << 1) | 1u;
            else return;
            k += 2;
        }
        bytes[nb++] = (uint8_t)v;
        if (nb == 3) need = 2u + bytes[2] + 2u;
    }
    if (bytes[0] != FELICA_SYNC0 || bytes[1] != FELICA_SYNC1) return;
    const uint32_t len = bytes[2];
    const uint16_t crc = felica_crc(bytes + 2, len);
    if (((uint16_t)bytes[2 + len] << 8 | bytes[3 + len]) != crc) return;
    memcpy(r->pkt, bytes + 2, len);
    r->len = len;
}

rf_status_t rf_tag_tx_felica_at(uint16_t start16, const uint32_t *words, uint32_t nhalves)
{
    tick_cost(120);   /* preload + late check */
    txrec_t *r = g_ntx < 64 ? &g_tx[g_ntx++] : &g_tx[63];
    memset(r, 0, sizeof *r);
    r->masked = g_irq_depth > 0;
    if (!r->masked) g_tx_unmasked++;
    const uint32_t now = sess_tick();
    const int32_t ahead = (int16_t)(uint16_t)(start16 - (uint16_t)(now + (uint32_t)RF_TAG_TB_OFFSET));
    if (ahead < -1 || words == NULL || nhalves == 0) {
        r->late = true;
        return RF_TIMEOUT;
    }
    const uint32_t st = ahead > 0 ? now + (uint32_t)ahead : now;
    r->start_tick = st;
    r->start_cyc = g_sess_cyc + (uint64_t)st * CPT;
    r->nhalves = nhalves;
    static uint8_t h[FELICA_PICC_HALVES_MAX + 64];
    synthfelica_unpack(words, nhalves, h);
    decode_tx(r, h, nhalves);
    const uint64_t end = r->start_cyc + (uint64_t)nhalves * tx_ticks * CPT;
    if (g_self_rx) {
        for (uint32_t k = 0; k < nhalves; k++)
            if (h[k] && (k == 0 || !h[k - 1]))
                insert_edge(r->start_cyc + (uint64_t)k * tx_ticks * CPT + 3u * CPT, 1);
        /* ring-down dips inside the guard (RF_TAG_TX_GUARD_TICKS = 640 ticks), one bit apart: a
         * preamble-like start the decoder would hunt on (frames / frame_err) if not ignored */
        for (uint32_t k = 0; k < 2u; k++)
            insert_edge(end + (20u + k * FELICA_BIT_TICKS) * CPT, 1);
    }
    g_tx_end_cyc = end;
    g_tx_any = true;
    if (g_hook != NULL && (int)(g_ntx - 1u) == g_hook_tx)
        g_hook(end);
    /* the frame: pauses during it are drained and summed (rf_tag_rx_take_skipped) */
    if (g_cyc < end + 4u * CPT) g_cyc = end + 4u * CPT;
    while (g_pi < g_ne && g_e[g_pi] + PUSH_LAT_CYC <= g_cyc) {
        uint32_t q0 = g_Q;
        (void)produce();
        g_skipped += g_Q - q0;
    }
    return RF_OK;
}

/* ---------------- reader frames ---------------- */

static rf_action_t s_act[FELICA_PCD_ACTIONS_MAX];
static uint8_t s_h[2u * 8u * (FELICA_WIRE_MAX + 8u)];

/* Schedule the reader frame pkt starting at cycle c0; returns the true command end (cycles).
 * flip_bit >= 0: the Manchester halves of that wire bit (after the 6-byte preamble) are swapped
 * (a valid-coding CRC error). */
static uint64_t send_pre(uint64_t c0, const uint8_t *pkt, int flip_bit, uint32_t pre_bytes, uint32_t drop);
static uint64_t send(uint64_t c0, const uint8_t *pkt, int flip_bit)
{
    return send_pre(c0, pkt, flip_bit, FELICA_PREAMBLE_BYTES, 0);
}

/* send() with a preamble of pre_bytes zero bytes whose first `drop` falling edges are left out (a
 * shorter preamble run: 8 * pre_bytes - drop edges before B2). */
static uint64_t send_pre(uint64_t c0, const uint8_t *pkt, int flip_bit, uint32_t pre_bytes, uint32_t drop)
{
    const size_t na = felica_pcd_encode(pkt, pre_bytes, s_act, FELICA_PCD_ACTIONS_MAX);
    CHECK(na > 0, "encode");
    const uint32_t nh = synthfelica_actions_halves(s_act, (uint32_t)na, s_h, sizeof s_h);
    if (flip_bit >= 0) {
        const uint32_t k = 2u * (8u * pre_bytes + (uint32_t)flip_bit);
        const uint8_t x = s_h[k];
        s_h[k] = s_h[k + 1];
        s_h[k + 1] = x;
    }
    int prev = 1;
    uint32_t ne = 0;
    for (uint32_t k = 0; k < nh; k++) {
        if (prev == 1 && s_h[k] == 0 && ne++ >= drop)
            insert_edge(c0 + (uint64_t)k * rx_ticks * CPT, 0);
        prev = s_h[k];
    }
    return c0 + (uint64_t)(nh - 1u) * rx_ticks * CPT;
}

/* ---------------- harness ---------------- */

static felica_card_t g_card;
static const uint8_t IDM[8] = { 0x01, 0x2E, 0x4C, 0x55, 0x66, 0x77, 0x88, 0x99 };
static const uint8_t POLL0[6] = { 0x06, 0x00, 0xFF, 0xFF, 0x00, 0x00 };   /* TSN 0 */
static const uint8_t POLL3[6] = { 0x06, 0x00, 0xFF, 0xFF, 0x01, 0x03 };   /* rc 1, TSN 3 */
static const uint8_t POLL_X[6] = { 0x06, 0x00, 0x12, 0x34, 0x00, 0x00 };  /* foreign system code */

static void reset_world(void)
{
    g_cyc = 1000;
    g_ne = g_pi = 0;
    g_delayed_pop = SIZE_MAX;
    g_sess = false;
    g_overrun = false;
    g_force_overrun_at = UINT64_MAX;
    g_ntx = 0;
    g_tx_unmasked = 0;
    g_self_rx = false;
    g_self_words = 0;
    g_field_off_from = UINT64_MAX;
    g_post_tx_low_ticks = 0;
    g_tx_any = false;
    g_hook = NULL;
    g_hook_tx = -1;
    g_irq_at = UINT64_MAX;
    g_irqs_taken = 0;
    g_starts = g_stops = 0;
    g_irq_depth = 0;
    g_irq_errors = 0;
    felica_defaults(&g_card, IDM);
    g_card.flags &= (uint8_t)~FELICA_IMG_PROTECT;
    felica_init(&g_card);
    felica_tag_engine_session_reset();
    (void)felica_tag_engine_take_events();
}

/* the run starts at g_cyc; frames are scheduled relative to it (the session starts right away) */
static felica_tag_stats_t run(uint32_t ms)
{
    felica_tag_stats_t st;
    const rf_status_t r = felica_tag_engine_run(ms * 1000u, &st);
    CHECK(r == RF_OK, "run: %s", rf_status_str(r));
    CHECK(g_irq_depth == 0 && g_irq_errors == 0, "IRQ nesting: depth %d errors %d", g_irq_depth, g_irq_errors);
    CHECK(g_stops >= 1, "session stopped at the end");
    return st;
}

/* Polling answer in slot `slot` of the command ending at end_cyc: [slot start, +64/fc], never early */
static void check_poll_tx(const txrec_t *r, uint64_t end_cyc, uint32_t slot, const char *what)
{
    const uint64_t want = end_cyc + (uint64_t)(FELICA_SLOT0_NFC + slot * FELICA_SLOT_NFC) * CPF;
    const int64_t d = (int64_t)r->start_cyc - (int64_t)want;
    CHECK(!r->late && d >= 0 && d <= (int64_t)(FELICA_BIT_NFC * CPF),
          "%s: Polling answer %+lld clk from the slot start (late=%d)", what, (long long)d, r->late);
    CHECK(r->len == 18u || r->len == 20u, "%s: answer LEN %u", what, (unsigned)r->len);
    CHECK(r->pkt[1] == 0x01 && memcmp(r->pkt + 2, g_card.idm, 8) == 0, "%s: SENSF_RES with our IDm", what);
    CHECK(r->preamble == FELICA_PICC_PREAMBLE_BITS, "%s: preamble %u zeros", what, (unsigned)r->preamble);
    CHECK(r->masked, "%s: TX with IRQs masked", what);
}

static void t_polling(void)
{
    reset_world();
    const uint64_t c0 = g_cyc + us_cyc(500);
    const uint64_t e1 = send(c0, POLL0, -1);
    const uint64_t e2 = send(e1 + us_cyc(8000), POLL3, -1);
    const uint64_t e3 = send(e2 + us_cyc(8000), POLL_X, -1);   /* foreign system code: silence */
    (void)e3;
    felica_tag_stats_t st = run(30);
    CHECK(st.frames == 3 && st.crc_err == 0 && st.frame_err == 0, "polling: frames %u crc %u fe %u",
          st.frames, st.crc_err, st.frame_err);
    CHECK(st.answered == 2 && st.late == 0 && st.abandoned == 0, "polling: answered %u late %u abandoned %u",
          st.answered, st.late, st.abandoned);
    CHECK(g_ntx == 2, "polling: %u TX", g_ntx);
    if (g_ntx >= 2) {
        check_poll_tx(&g_tx[0], e1, 0, "poll tsn 0");
#if FELICA_TAG_SLOT_POLICY == 1
        {
            const int64_t d0 = (int64_t)g_tx[1].start_cyc - (int64_t)(e2 + (uint64_t)FELICA_SLOT0_NFC * CPF);
            const int64_t sl = (d0 + (int64_t)(FELICA_SLOT_NFC * CPF) / 2) / (int64_t)(FELICA_SLOT_NFC * CPF);
            CHECK(sl >= 0 && sl <= 3, "poll tsn 3, policy 1: slot %lld", (long long)sl);
            check_poll_tx(&g_tx[1], e2, sl >= 0 && sl <= 3 ? (uint32_t)sl : 0u, "poll tsn 3, policy 1");
        }
#else
        check_poll_tx(&g_tx[1], e2, 0, "poll tsn 3, policy 0 -> slot 0");
#endif
        CHECK(g_tx[1].len == 20u && g_tx[1].pkt[18] == FELICA_SC_AIC_HI, "rc 1: system code in the answer");
    }
    CHECK(st.polls == 0, "different responses: no cache hit (%u)", st.polls);
    CHECK(st.rx_overrun == 0 && st.field_resets == 0, "no restarts");
}

static void t_cache_and_read(void)
{
    reset_world();
    uint64_t c = g_cyc + us_cyc(300);
    const uint64_t e1 = send(c, POLL0, -1);
    const uint64_t e2 = send(e1 + us_cyc(6000), POLL0, -1);
    /* Read Without Encryption, 1 block (0x82) of service 0x000B for our IDm */
    uint8_t rd[16] = { 16, 0x06 };
    memcpy(rd + 2, g_card.idm, 8);
    rd[10] = 1; rd[11] = 0x0B; rd[12] = 0x00; rd[13] = 1; rd[14] = 0x80; rd[15] = FELICA_BLK_ID;
    const uint64_t e3 = send(e2 + us_cyc(6000), rd, -1);
    felica_tag_stats_t st = run(25);
    CHECK(st.answered == 3 && st.late == 0, "cache/read: answered %u late %u", st.answered, st.late);
    CHECK(st.polls == 1, "second identical Polling from the cache (%u)", st.polls);
    if (g_ntx >= 3) {
        check_poll_tx(&g_tx[0], e1, 0, "poll 1");
        check_poll_tx(&g_tx[1], e2, 0, "poll 2 (cached)");
        const txrec_t *r = &g_tx[2];
        const uint64_t min = e3 + (uint64_t)FELICA_TAG_MIN_TURN_NFC * CPF;
        const int64_t d = (int64_t)r->start_cyc - (int64_t)min;
        /* as soon as ready: the mock's processing is fast, so right at the minimum turnaround */
        CHECK(!r->late && d >= 0 && d <= (int64_t)(4u * FELICA_BIT_NFC * CPF),
              "read: answer %+lld clk from T_end + min turn", (long long)d);
        const uint32_t deadline = felica_pmm_timeout_nfc(g_card.pmm[5], 1u);
        CHECK(r->start_cyc <= e3 + (uint64_t)deadline * CPF, "read: start within the advertised PMm deadline");
        CHECK(r->len == 13u + 16u && r->pkt[1] == 0x07 && r->pkt[10] == 0 && r->pkt[11] == 0 && r->pkt[12] == 1 &&
                  memcmp(r->pkt + 13, g_card.idm, 8) == 0,
              "read: response 07, status 00 00, block 82 = IDm (len %u)", (unsigned)r->len);
    }
#if RF2040_APP
    memset(&rf_arena, 0xA5, sizeof rf_arena);
    const uint64_t e4 = send(g_cyc + us_cyc(300), POLL0, -1);
    st = run(6);
    CHECK(st.answered == 1 && g_ntx == 4, "Polling after arena reuse: %u answers", st.answered);
    if (g_ntx >= 4) check_poll_tx(&g_tx[3], e4, 0, "Polling after arena reuse");
#endif
}

static void t_abandon(void)
{
    reset_world();
    g_post_tx_low_ticks = RF_TAG_TX_GUARD_TICKS;   /* review fix: the ~5.7 ms chain is no field gap */
    const uint64_t e1 = send(g_cyc + us_cyc(300), POLL0, -1);
    /* the reader starts another Polling 1 ms into our slot wait: the first answer is abandoned */
    const uint64_t e2 = send(e1 + us_cyc(1000), POLL0, -1);
    felica_tag_stats_t st = run(12);
    CHECK(st.abandoned == 1 && st.answered == 1 && st.late == 0, "abandon: abandoned %u answered %u late %u",
          st.abandoned, st.answered, st.late);
    CHECK(st.frames == 2 && st.field_resets == 0, "abandon: frames %u field resets %u", st.frames,
          st.field_resets);
    CHECK(g_ntx == 1, "abandon: %u TX", g_ntx);
    if (g_ntx >= 1)
        check_poll_tx(&g_tx[0], e2, 0, "the second Polling's answer");
}

/* m0sim app10: encoding an uncached Polling reply delays the first pop until
 * T_end + 40 us. At zero gap the first Read dip merges with the last CRC dip,
 * leaving eight queued words. At 2200 us the Read interrupts the TX guard
 * with an empty FIFO, so the pending IRQ should run before decoding resumes. */
static void t_abandon_irq(uint32_t gap_us)
{
    reset_world();
    const uint64_t end = send(g_cyc + us_cyc(300), POLL0, -1);
    g_delayed_pop = g_ne;
    g_pop_ready = end + us_cyc(40);
    const uint64_t start = end + us_cyc(gap_us);
    g_irq_at = start - us_cyc(30);
    g_irq_dur = us_cyc(33);
    uint8_t rd[16] = { 16, 0x06, [10] = 1, 0x0B, 0, 1, 0x80, FELICA_BLK_ID };
    memcpy(rd + 2, g_card.idm, 8);
    const uint64_t read_end = send_pre(start, rd, -1, FELICA_PREAMBLE_BYTES, gap_us == 0);
    felica_tag_stats_t st = run(8);
    CHECK(g_irqs_taken == 1 && g_starts == 1 && st.rx_overrun == 0,
          "gap %u us: IRQs %u starts %u overruns %u", gap_us, g_irqs_taken, g_starts, st.rx_overrun);
    CHECK((g_irq_taken_at < read_end) == (gap_us != 0), "gap %u us: pending IRQ timing", gap_us);
    CHECK(st.frames == 2 && st.abandoned == 1 && st.answered == 1 && st.late == 0,
          "gap %u us: frames %u abandoned %u answered %u late %u", gap_us, st.frames, st.abandoned,
          st.answered, st.late);
    CHECK(g_ntx == 1 && g_tx[0].len == 29 && g_tx[0].pkt[1] == 0x07 &&
          memcmp(g_tx[0].pkt + 13, g_card.idm, 8) == 0, "gap %u us: only the Read was answered", gap_us);
}

static void t_late(void)
{
    reset_world();
    const uint64_t e1 = send(g_cyc + us_cyc(300), POLL0, -1);
    /* an interrupt 0.31 ms before the slot (IRQs still enabled: guard 0.295 ms) lasting 0.35 ms */
    const uint64_t slot = e1 + (uint64_t)FELICA_SLOT0_NFC * CPF;
    g_irq_at = slot - (uint64_t)21000u * CPT;
    g_irq_dur = us_cyc(350);
    felica_tag_stats_t st = run(8);
    CHECK(g_irqs_taken == 1, "late: the interrupt was taken (IRQs enabled in the wait)");
    CHECK(st.late == 1 && st.answered == 0, "late: late %u answered %u", st.late, st.answered);
    CHECK(g_ntx <= 1 && (g_ntx == 0 || g_tx[0].late), "late: nothing transmitted");

    /* a 1 ms interrupt early in the wait: the clock catches up, the answer is on time */
    reset_world();
    const uint64_t f1 = send(g_cyc + us_cyc(300), POLL0, -1);
    g_irq_at = f1 + us_cyc(300);
    g_irq_dur = us_cyc(1000);
    st = run(8);
    CHECK(g_irqs_taken == 1, "catch-up: interrupt taken");
    CHECK(st.answered == 1 && st.late == 0 && st.clock_catchups >= 1, "catch-up: answered %u late %u catchups %u",
          st.answered, st.late, st.clock_catchups);
    if (g_ntx >= 1)
        check_poll_tx(&g_tx[0], f1, 0, "after the catch-up");

    /* an interrupt inside the guard cannot happen: IRQs are masked from T_tx - guard */
    reset_world();
    const uint64_t h1 = send(g_cyc + us_cyc(300), POLL0, -1);
    g_irq_at = h1 + (uint64_t)FELICA_SLOT0_NFC * CPF - (uint64_t)(FELICA_IRQ_GUARD_TICKS - 500u) * CPT;
    g_irq_dur = us_cyc(350);
    st = run(8);
    CHECK(st.answered == 1 && st.late == 0, "guard: answered %u late %u", st.answered, st.late);
    if (g_ntx >= 1) {
        check_poll_tx(&g_tx[0], h1, 0, "interrupt held off by the guard");
        CHECK(g_irqs_taken == 1 && g_cyc > g_tx[0].start_cyc, "guard: the interrupt ran after the TX");
    }
}

static void t_guard_and_crc(void)
{
    reset_world();
    g_self_rx = true;
    const uint64_t e1 = send(g_cyc + us_cyc(300), POLL0, -1);
    /* the next frame 6 ms later (our answer ends ~3.5 ms after e1) */
    const uint64_t e2 = send(e1 + us_cyc(6000), POLL0, -1);
    felica_tag_stats_t st = run(18);
    CHECK(g_self_words > 0, "self-reception dips were produced");
    CHECK(st.answered == 2 && st.frames == 2 && st.frame_err == 0 && st.crc_err == 0,
          "guard: answered %u frames %u frame_err %u crc %u (own dips ignored)", st.answered, st.frames,
          st.frame_err, st.crc_err);
    CHECK(st.late == 0 && st.abandoned == 0, "guard: late %u abandoned %u", st.late, st.abandoned);
    if (g_ntx >= 2) {
        check_poll_tx(&g_tx[0], e1, 0, "guard 1");
        check_poll_tx(&g_tx[1], e2, 0, "guard 2 (after own dips)");
    }

    /* coding-valid corruption: a LEN bit (frame error or CRC error), a data bit (CRC error); no answer */
    reset_world();
    const uint64_t f1 = send(g_cyc + us_cyc(300), POLL0, 20);
    const uint64_t f2 = send(f1 + us_cyc(6000), POLL0, 8 * 4 + 3);
    const uint64_t f3 = send(f2 + us_cyc(6000), POLL0, -1);
    st = run(18);
    CHECK(st.crc_err >= 1 && st.crc_err + st.frame_err >= 2, "corrupt: crc %u frame_err %u", st.crc_err,
          st.frame_err);
    CHECK(st.answered == 1 && g_ntx == 1, "corrupt: only the clean frame answered (%u, %u TX)", st.answered,
          g_ntx);
    if (g_ntx >= 1)
        check_poll_tx(&g_tx[0], f3, 0, "the clean frame after two corrupt ones");
}

static void t_resets(void)
{
    /* field gap: tag-RX low for 8 ms -> MAC session cleared, session restarted */
    reset_world();
    g_field_off_from = g_cyc + us_cyc(1000);
    g_field_off_to = g_cyc + us_cyc(9000);
    const uint64_t e1 = send(g_cyc + us_cyc(10000), POLL0, -1);
    felica_tag_stats_t st = run(16);
    CHECK(st.field_resets == 1, "field gap: resets %u", st.field_resets);
    CHECK(g_starts >= 2, "field gap: session restarted (%u starts)", g_starts);
    CHECK(st.answered == 1, "after the gap: answered %u", st.answered);
    if (g_ntx >= 1)
        check_poll_tx(&g_tx[0], e1, 0, "after the field gap");

    /* overrun: session restarted, the next frame still answered */
    reset_world();
    g_force_overrun_at = g_cyc + us_cyc(500);
    const uint64_t f1 = send(g_cyc + us_cyc(2000), POLL0, -1);
    st = run(8);
    CHECK(st.rx_overrun == 1 && g_starts >= 2, "overrun: %u (starts %u)", st.rx_overrun, g_starts);
    CHECK(st.answered == 1, "overrun: answered %u", st.answered);
    if (g_ntx >= 1)
        check_poll_tx(&g_tx[0], f1, 0, "after the overrun");

    /* noise: lone edges never make a valid frame (and never an answer) */
    reset_world();
    for (int i = 0; i < 20; i++)
        insert_edge(g_cyc + us_cyc(200 + 97u * (uint32_t)i), 0);
    st = run(5);
    CHECK(st.answered == 0 && g_ntx == 0 && st.crc_err == 0, "noise: answered %u tx %u crc %u", st.answered,
          g_ntx, st.crc_err);
}


/* ---------------- review fixes (docs/m2c-felica-design.md §15.5) ---------------- */

/* (a) The self-reception guard matters: the ring-down dips after our TX (end + 20, end + 340 ticks,
 * one bit apart, inside RF_TAG_TX_GUARD_TICKS) are followed, on the same bit lattice, by a reader
 * frame whose preamble run has only min_preamble_bits - 2 = 14 edges. With the guard the 14 are too
 * few and the frame is not accepted; without it the 2 own dips complete a 16-zero preamble and a
 * second (POLL3) answer goes out. */
static void hook_short_frame(uint64_t end)
{
    const uint32_t drop = 2;   /* 16 preamble edges - 2 */
    const uint64_t first = end + (20u + 2u * FELICA_BIT_TICKS) * CPT;
    (void)send_pre(first - (uint64_t)drop * FELICA_BIT_TICKS * CPT, POLL3, -1, 2, drop);
}

static void t_guard_matters(void)
{
    _Static_assert(RF_TAG_TX_GUARD_TICKS >= 20u + FELICA_BIT_TICKS + 2u &&
                       RF_TAG_TX_GUARD_TICKS < 20u + 2u * FELICA_BIT_TICKS,
                   "both ring-down dips inside the guard, the reader's first edge after it");
    reset_world();
    g_self_rx = true;
    g_hook = hook_short_frame;
    g_hook_tx = 0;
    const uint64_t e1 = send(g_cyc + us_cyc(300), POLL0, -1);
    felica_tag_stats_t st = run(10);
    CHECK(g_self_words >= 2, "guard matters: own dips produced (%u)", g_self_words);
    CHECK(st.answered == 1 && g_ntx == 1 && st.frames == 1,
          "guard matters: answered %u tx %u frames %u (own dips must not complete a preamble)", st.answered,
          g_ntx, st.frames);
    if (g_ntx >= 1)
        check_poll_tx(&g_tx[0], e1, 0, "guard matters: the Polling");

    /* control: the same short frame without the own dips (no self-reception) is not accepted either,
     * and with 2 more preamble edges of its own (16) it is */
    reset_world();
    const uint64_t f1 = send(g_cyc + us_cyc(300), POLL0, -1);
    (void)send_pre(f1 + us_cyc(5000), POLL3, -1, 2, 2);
    const uint64_t f3 = send_pre(f1 + us_cyc(9000), POLL3, -1, 2, 0);
    st = run(14);
    CHECK(st.answered == 2 && g_ntx == 2, "short preamble control: answered %u tx %u", st.answered, g_ntx);
    if (g_ntx >= 2) {
        check_poll_tx(&g_tx[0], f1, 0, "control poll");
        CHECK(g_tx[1].start_cyc > f3, "the 16-edge frame is the one answered");
    }
}

/* a command packet for our IDm: LEN, code, IDm, data */
static uint32_t mk_cmd(uint8_t *f, uint8_t code, const uint8_t *data, uint32_t n)
{
    f[0] = (uint8_t)(10u + n);
    f[1] = code;
    memcpy(f + 2, g_card.idm, 8);
    memcpy(f + 10, data, n);
    return 10u + n;
}

/* (b) MAC session vs field gaps: RC write -> MAC_A read (status 00 00, MAC_A != 0); a field gap
 * clears the session (the next MAC_A read is refused: SF1 1 << 1, SF2 B2), no gap keeps it. With the
 * pin reading low for 128/fc after every TX end and a 12-block read (~8 ms of answer) in between,
 * the session must survive (a long frame chain is not a field gap). */
static void t_mac_session(void)
{
    uint8_t wrc[32], rd12[38], rma[18];
    for (int gap = 0; gap <= 1; gap++) {
        reset_world();
        g_card.flags |= FELICA_IMG_MAC;
        felica_keys_seal(&g_card);
        g_post_tx_low_ticks = RF_TAG_TX_GUARD_TICKS;
        uint8_t d[22] = { 1, 0xFF, 0xFF, 1, 0x80, FELICA_BLK_RC };
        for (int i = 0; i < 16; i++) d[6 + i] = (uint8_t)(0x11 * (i + 1));
        mk_cmd(wrc, 0x08, d, sizeof d);
        uint8_t r[28] = { 1, 0x0B, 0x00, 12 };
        for (int i = 0; i < 12; i++) { r[4 + 2 * i] = 0x80; r[5 + 2 * i] = (uint8_t)i; }
        mk_cmd(rd12, 0x06, r, sizeof r);
        const uint8_t m[8] = { 1, 0xFF, 0xFF, 2, 0x80, FELICA_BLK_ID, 0x80, FELICA_BLK_MAC_A };
        mk_cmd(rma, 0x06, m, sizeof m);

        uint64_t c = g_cyc + us_cyc(300);
        c = send(c, wrc, -1) + us_cyc(4000);
        c = send(c, rd12, -1) + us_cyc(12000);
        c = send(c, rma, -1) + us_cyc(4000);
        if (gap) {
            g_field_off_from = c;
            g_field_off_to = c + us_cyc(8000);
            c += us_cyc(10000);
        }
        (void)send(c, rma, -1);
        felica_tag_stats_t st = run(gap ? 52 : 42);
        CHECK(st.answered == 4 && g_ntx == 4 && st.late == 0, "mac gap %d: answered %u tx %u late %u", gap,
              st.answered, g_ntx, st.late);
        CHECK(st.field_resets == (uint32_t)gap, "mac gap %d: field resets %u (the 12-block chain is no gap)", gap,
              st.field_resets);
        if (g_ntx < 4)
            continue;
        CHECK(g_tx[0].len == 12u && g_tx[0].pkt[10] == 0 && g_tx[0].pkt[11] == 0, "mac gap %d: RC written", gap);
        CHECK(g_tx[1].len == 13u + 16u * 12u && g_tx[1].pkt[10] == 0, "mac gap %d: 12 blocks read", gap);
        int nz = 0;
        for (int i = 0; i < 8; i++) nz |= g_tx[2].pkt[29 + i];
        CHECK(g_tx[2].len == 45u && g_tx[2].pkt[10] == 0 && g_tx[2].pkt[11] == 0 && nz,
              "mac gap %d: MAC_A read in the session (len %u sf %02x %02x)", gap, (unsigned)g_tx[2].len,
              g_tx[2].pkt[10], g_tx[2].pkt[11]);
        if (gap)
            CHECK(g_tx[3].len == 12u && g_tx[3].pkt[10] == 0x02 && g_tx[3].pkt[11] == 0xB2,
                  "after the field gap: MAC_A refused (len %u sf %02x %02x)", (unsigned)g_tx[3].len,
                  g_tx[3].pkt[10], g_tx[3].pkt[11]);
        else
            CHECK(g_tx[3].len == 45u && g_tx[3].pkt[10] == 0 && g_tx[3].pkt[11] == 0 &&
                      memcmp(g_tx[3].pkt + 29, g_tx[2].pkt + 29, 8) == 0,
                  "no gap: MAC_A again (len %u sf %02x %02x)", (unsigned)g_tx[3].len, g_tx[3].pkt[10],
                  g_tx[3].pkt[11]);
    }
}

/* A Polling answer whose slot wait is stalled 32769..65535 ticks past T_tx (an IRQ just before the
 * IRQ guard) is late, not sent one counter wrap (0.97 ms) after its slot. */
static void t_late_alias(void)
{
    static const uint32_t dur_us[] = { 700, 800, 900, 1000, 1100, 1200, 1300 };
    for (size_t i = 0; i < sizeof dur_us / sizeof dur_us[0]; i++) {
        reset_world();
        const uint64_t e1 = send(g_cyc + us_cyc(300), POLL0, -1);
        g_irq_at = e1 + (uint64_t)FELICA_SLOT0_NFC * CPF - (uint64_t)21000u * CPT;
        g_irq_dur = us_cyc(dur_us[i]);
        felica_tag_stats_t st = run(8);
        CHECK(g_irqs_taken == 1, "alias %u us: interrupt taken", (unsigned)dur_us[i]);
        CHECK(st.late == 1 && st.answered == 0, "alias %u us: late %u answered %u", (unsigned)dur_us[i], st.late,
              st.answered);
        CHECK(g_ntx == 0 || g_tx[0].late, "alias %u us: nothing transmitted (start %+lld clk)", (unsigned)dur_us[i],
              g_ntx ? (long long)g_tx[0].start_cyc - (long long)(e1 + (uint64_t)FELICA_SLOT0_NFC * CPF) : 0LL);
    }
}

/* A 1 ms interrupt at any point of a session restart (run start: rf_field_off, rf_tag_rx_start, the
 * two clock reads) must not leave the 32-bit clock a counter wrap off: the next Polling is answered
 * in its slot. */
static void t_restart_irq(void)
{
    for (uint32_t off = 0; off <= 140u; off += 2u) {
        reset_world();
        g_irq_at = g_cyc + off;
        g_irq_dur = us_cyc(1000);
        const uint64_t e1 = send(g_cyc + us_cyc(3000), POLL0, -1);
        felica_tag_stats_t st = run(8);
        CHECK(st.answered == 1 && st.late == 0, "restart irq +%u: answered %u late %u", (unsigned)off, st.answered,
              st.late);
        if (g_ntx >= 1)
            check_poll_tx(&g_tx[0], e1, 0, "after an IRQ in the session restart");
    }
}

/* O-S4.8 re-feed: a command A whose CRC ends in a 0 bit (foreign system code: silent) and, with no
 * gap, a Polling B whose first preamble edge is A's frame end. That edge completes A (DONE, not
 * consumed) and is fed again as B's first: B has exactly min_preamble_bits (16) preamble edges, so
 * losing it would leave B unanswered. */
static void t_refeed(void)
{
    uint8_t a[6] = { 0x06, 0x00, 0x12, 0x34, 0x00, 0x00 };
    for (uint32_t sc = 0x1234u; sc < 0x1334u; sc++) {
        a[2] = (uint8_t)(sc >> 8);
        a[3] = (uint8_t)sc;
        if ((felica_crc(a, 6) & 1u) == 0u)
            break;
    }
    CHECK((felica_crc(a, 6) & 1u) == 0u, "refeed: a foreign Polling whose CRC ends in 0");
    reset_world();
    const uint64_t ea = send(g_cyc + us_cyc(300), a, -1);
    const uint64_t eb = send_pre(ea, POLL0, -1, 2, 0);
    felica_tag_stats_t st = run(8);
    CHECK(st.frames == 2 && st.abandoned == 1 && st.answered == 1 && st.late == 0,
          "refeed: frames %u abandoned %u answered %u late %u", st.frames, st.abandoned, st.answered, st.late);
    if (g_ntx >= 1)
        check_poll_tx(&g_tx[0], eb, 0, "refeed: B answered from its own end");
}

#if FELICA_TAG_SLOT_POLICY == 1
/* (d) Slot policy 1: Pollings with TSN 3 are answered in pseudo-random slots 0..3, each start in
 * [slot start, + 64/fc]; more than one slot is used; the pin low after every TX (a slot-3 chain is
 * ~7 ms) never counts as a field gap. */
static void t_policy1(void)
{
    reset_world();
    g_post_tx_low_ticks = RF_TAG_TX_GUARD_TICKS;
    enum { N = 16 };
    uint64_t e[N];
    uint64_t c = g_cyc + us_cyc(300);
    for (int i = 0; i < N; i++) {
        e[i] = send(c, POLL3, -1);
        c = e[i] + us_cyc(9000);
    }
    felica_tag_stats_t st = run((uint32_t)(N * 10 + 5));
    CHECK(st.answered == N && g_ntx == N && st.late == 0 && st.field_resets == 0,
          "policy 1: answered %u tx %u late %u field resets %u", st.answered, g_ntx, st.late, st.field_resets);
    uint32_t used = 0;
    for (uint32_t i = 0; i < g_ntx && i < N; i++) {
        const int64_t d0 = (int64_t)g_tx[i].start_cyc - (int64_t)(e[i] + (uint64_t)FELICA_SLOT0_NFC * CPF);
        const int64_t slot = (d0 + (int64_t)(FELICA_SLOT_NFC * CPF) / 2) / (int64_t)(FELICA_SLOT_NFC * CPF);
        CHECK(slot >= 0 && slot <= 3, "policy 1: slot %lld", (long long)slot);
        if (slot >= 0 && slot <= 3) {
            used |= 1u << slot;
            check_poll_tx(&g_tx[i], e[i], (uint32_t)slot, "policy 1");
        }
    }
    CHECK(used != 1u && used != 0u, "policy 1: slots used %x (not only slot 0)", (unsigned)used);
}
#endif

static void t_params(void)
{
    /* the pure timing rules */
    CHECK(felica_tag_poll_tick(1000u, 0) == 1000u + 32768u * 5u, "poll tick slot 0");
    CHECK(felica_tag_poll_tick(1000u, 3) == 1000u + (32768u + 3u * 16384u) * 5u, "slot 3");
    const uint32_t turn = felica_tag_turn_tick(1000u, 1000u) - 1000u;
    CHECK(turn == 3072u * 5u, "turn: min turn");
    CHECK(turn < felica_pmm_timeout_nfc(0x00, 1u) * 5u, "turn: before the shortest PMm deadline");
    CHECK(felica_tag_turn_tick(1000u, 900000u) == 900000u + FELICA_TAG_TX_AHEAD_TICKS, "turn: as soon as ready");
    CHECK(felica_tag_turn_tick(0xFFFFF000u, 0xFFFFF000u) == 0xFFFFF000u + FELICA_TAG_MIN_TURN_NFC * 5u, "wrap");
    /* random slot policy helper: in range and every slot reached */
    for (uint32_t tsn = 0; tsn < 16; tsn++) {
        uint32_t rng = 12345u + tsn, seen = 0;
        bool ok = true;
        for (int i = 0; i < 2000; i++) {
            const uint32_t s = felica_tag_slot_rand(tsn, &rng);
            ok &= s <= tsn;
            seen |= 1u << (s & 31u);
        }
        CHECK(ok && seen == (tsn == 31u ? 0xFFFFFFFFu : (2u << tsn) - 1u), "slot_rand tsn %u: seen %08x",
              (unsigned)tsn, (unsigned)seen);
    }
    uint32_t r0 = 0;
#if FELICA_TAG_SLOT_POLICY == 1
    (void)r0;
#else
    CHECK(felica_tag_slot_pick(15, &r0) == 0, "default policy: slot 0");
#endif
    /* not initialised -> RF_PARAM is not reachable here (init is a mock); NULL stats are allowed */
    reset_world();
    CHECK(felica_tag_engine_run(1000u, NULL) == RF_OK, "NULL stats");
}

/* M3 §3.6: felica_tag_engine_deinit releases the SM2 it owns (and never the env RX SM), is idempotent and the
 * engine re-initialises after it; a SM2 held by another personality is left alone. */
static void t_deinit(void)
{
    g_sm2_releases = g_env_releases = 0;
    CHECK(g_sm2_owner == RF_TAG_SM2_FELICA, "init took SM2");
    CHECK(felica_tag_engine_deinit(), "deinit after init");
    CHECK(g_sm2_owner == RF_TAG_SM2_NONE && g_sm2_releases == 1 && g_env_releases == 0, "SM2 released once");
    CHECK(!felica_tag_engine_deinit(), "second deinit -> false");
    CHECK(g_sm2_releases == 1 && g_env_releases == 0, "nothing released twice");
    CHECK(felica_tag_engine_init(), "re-init after deinit");
    CHECK(g_sm2_owner == RF_TAG_SM2_FELICA, "re-init took SM2 again");
    g_sm2_owner = RF_TAG_SM2_CHIP8;   /* another personality's program on SM2 (not ours to release) */
    CHECK(felica_tag_engine_deinit(), "deinit (SM2 not ours)");
    CHECK(g_sm2_owner == RF_TAG_SM2_CHIP8 && g_sm2_releases == 1 && g_env_releases == 0, "foreign SM2 left alone");
    g_sm2_owner = RF_TAG_SM2_NONE;
    CHECK(felica_tag_engine_init(), "init again");
}

#if RF2040_APP
static unsigned target_polls, target_requests;

static uint8_t target_callback(const uint8_t *cmd, uint8_t *resp, bool fast)
{
    CHECK(rx_ticks == (FELICA_HALF_TICKS >> fast), "rate mismatch");
    if (!cmd[1]) {
        ++target_polls;
        memset(resp, 0, 18);
        resp[0] = 18;
        resp[1] = 1;
        memcpy(resp + 2, IDM, 8);
        return 18;
    }
    CHECK(cmd[0] == 10 && cmd[1] == 12 && !memcmp(cmd+2, IDM, 8), "delayed request");
    ++target_requests;
    return 0;
}

static void t_target(void)
{
    for (unsigned i = 0; i < 3; ++i) {
        reset_world();
        felica_tag_engine_target(target_callback);
        g_self_rx = true;
        rx_ticks = i == 1 ? 80u : 160u;
        const uint64_t end = send(g_cyc + us_cyc(500), POLL0, -1);
        uint8_t cmd[10] = {10, 12};
        memcpy(cmd + 2, IDM, 8);
        send(end + us_cyc(5000), cmd, -1);
        felica_tag_stats_t st;
        CHECK(felica_tag_engine_run(8000, &st) == RF_OK, "target listen");
        CHECK(st.frames == 2 && !st.late && !st.rx_overrun && st.answered == 1 && g_ntx == 1,
              "Tg frame count %u, TX %u, overrun %u", st.frames, g_ntx, st.rx_overrun);
        CHECK(tx_ticks == rx_ticks && target_requests == i*2+1 && target_polls == i+1, "Tg rate and routing");
        check_poll_tx(&g_tx[0], end, 0, "target poll");
        uint8_t packet[255] = {255, 7, [254]=0xBD};
        memcpy(packet+2, IDM, 8);
        CHECK(felica_tag_engine_send(packet, 254) == RF_PARAM, "reject malformed LEN");
        CHECK(felica_tag_engine_send(packet, 255) == RF_OK && g_ntx == 2 &&
              g_tx[1].len == 255 && !memcmp(g_tx[1].pkt, packet, 255), "delayed 255-byte reply with CRC");
        send(g_cyc + us_cyc(300), cmd, -1);
        CHECK(felica_tag_engine_run(600, &st) == RF_OK && st.frames == 1 && !st.rx_overrun &&
              target_requests == i*2+2, "next request after a delayed reply with self reception");
        CHECK(g_starts == 1 && g_stops == 0 && g_sess, "continuous F listen and reply");
        felica_tag_engine_target(NULL);
        CHECK(!g_sess && g_stops == 1, "stop F receiver on release");
    }
    /* The application's 600 us receive slices must still detect a 5 ms field gap. */
    reset_world();
    felica_tag_engine_target(target_callback);
    g_field_off_from = g_cyc;
    g_field_off_to = g_cyc + us_cyc(6500);
    unsigned resets = 0;
    for (unsigned i = 0; i < 13; ++i) {
        felica_tag_stats_t st;
        CHECK(felica_tag_engine_run(600, &st) == RF_OK, "target short listen");
        resets += st.field_resets;
    }
    CHECK(resets == 1, "target field gap resets %u", resets);
    felica_tag_engine_target(NULL);
    CHECK(felica_tag_engine_send(POLL0,6) == RF_PARAM, "no target, no delayed TX");
}
#endif

int main(void)
{
    CHECK(felica_tag_engine_init(), "init");
    t_params();
#if RF2040_APP
    t_target();
#endif
    t_polling();
    t_cache_and_read();
    t_abandon();
    t_abandon_irq(0);
    t_abandon_irq(2200);
    t_late();
    t_guard_and_crc();
    t_resets();
    t_guard_matters();
    t_mac_session();
    t_late_alias();
    t_restart_irq();
    t_refeed();
#if FELICA_TAG_SLOT_POLICY == 1
    t_policy1();
#endif
    t_deinit();
    printf("fwtest_felica_tag_engine (ratio %d, slot policy %d): %d checks, %d failures\n", RF_SYS_PER_FC,
           FELICA_TAG_SLOT_POLICY, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
