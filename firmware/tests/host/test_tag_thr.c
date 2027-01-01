// SPDX-License-Identifier: MIT
/* test_tag_thr (docs/c2-fix-contract.md §2 T4): the pure tag A / V threshold policy (src/app/rf_tag_thr.c).
 *   v4        RSSI unavailable == v4: a reference model transcribed from c2-v4-console rf_pers.c (thr_idle and
 *             the rf_pers_run evidence block, stepped kinds) and the module run side by side over random
 *             traces (all three modes, timer wrap, random RSSI that must be ignored); level, DAC step,
 *             counted switch and PICC reset compared at every step
 *   field     hysteresis: present at >= RF_TAG_RSSI_FIELD, absent below half, held in between
 *   scenarios (200 ms chunks as the app runs them; A_C2 and V):
 *             field off, silence -> LOW forever; a frame without a field reading is a field for RF_TAG_ABSENT_MS;
 *             field on, frames at LOW (A12 immediate) -> stays LOW;
 *             field on, no frames (A11 deaf) -> HIGH after RF_TAG_DEAF_MS, then frames at HIGH -> stays HIGH;
 *             field held 1.1 s without polls, then polls that only decode at LOW -> LOW within <= 2 deaf
 *             periods and the selection completes (HIGH deaf, and HIGH malformed);
 *             field flaps (every chunk, every 2 chunks, around the threshold) -> no switch storm;
 *             field loss at HIGH -> LOW after RF_TAG_ABSENT_MS, not counted; the A_C2 abandoned-READY reset on a
 *             deaf switch and without a field; coupling that rises after a good read -> HIGH
 *   readers   polls placed in time (held field every 100-500 ms, pulsed field every 330-1000 ms, all phases)
 *             against receivers that decode at one level only (A12-like: LOW, A11-like: HIGH), compared with v4 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app/rf_tag_thr.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 40) { printf("FAIL %s:%d: ", __FILE__, \
    __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define CHUNK_US 200000u
#define A_IDLE_US 300000u    /* RF_TAG_IDLE_RESET_MS */
#define V_IDLE_US 1000000u   /* ISO15693_TAG_IDLE_RESET_MS */

/* ---------------------------------------------------------------- v4 reference (c2-v4-console rf_pers.c) */
enum { GRACE_AVAILABLE, GRACE_PENDING, GRACE_USED };
typedef struct {
    uint32_t try_us;
    int grace;
    uint8_t stalls;
    bool high;            /* s_diag.duty != RF_DAC_DEFAULT */
} v4_t;

/* thr_idle, stepped kinds; c2 = c2_tag_a(). True: a switch (apply + counted). */
static bool v4_idle(v4_t *r, bool c2, uint32_t us, uint32_t now, bool picc_ready, bool *picc_reset)
{
    *picc_reset = false;
    if (now - r->try_us < us) return false;
    if (c2) {
        if (r->grace == GRACE_PENDING) {
            r->grace = GRACE_USED;
            return false;
        }
        r->grace = GRACE_AVAILABLE;
        if (picc_ready) *picc_reset = true;
        if (!r->high && r->stalls < 2u) return false;
        r->stalls = 0u;
    }
    r->high = !r->high;
    r->try_us = now;
    return true;
}

/* rf_pers_run after the engine: t = the chunk's counts, the PICC after it (ready / active / level > 1 /
 * halt / idle) and was_ready (READY at level 1 before); v: V's hold */
typedef struct {
    uint32_t frames, rx_errors, late, answered;
    bool v_valid, was_ready, ready, active, level_gt1, halt, idle;
} v4_chunk_t;
static void v4_chunk(v4_t *r, int mode, uint32_t now, const v4_chunk_t *t)
{
    bool hold = false;
    if (mode == RF_TAG_THR_A_C2) {
        const bool ready = t->ready;
        hold = t->answered && (t->active || (ready && t->level_gt1));
        if (hold) r->grace = GRACE_AVAILABLE;
        else if (r->grace != GRACE_USED)
            r->grace = t->answered && ready ? GRACE_PENDING : GRACE_AVAILABLE;
        const bool abandoned = t->was_ready && t->frames && t->idle;
        const uint32_t failures = t->rx_errors + t->late + (ready ? t->answered : 0u);
        if (r->high || hold || t->halt || (t->answered && !ready) || (!failures && !abandoned)) {
            r->stalls = 0u;
        } else {
            r->stalls = r->stalls || failures >= 2u ? 2u : 1u;
        }
    } else if (mode == RF_TAG_THR_A) {
        hold = t->answered || t->late;
    } else {
        hold = t->answered || t->v_valid;
    }
    if (hold) r->try_us = now;
}

static uint32_t g_rng = 0x12345678u;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static void t_v4_equivalence(void)
{
    static const uint32_t idle_of[3] = { A_IDLE_US, A_IDLE_US, V_IDLE_US };
    unsigned steps = 0u, switches = 0u, resets = 0u;
    for (int trace = 0; trace < 600; trace++) {
        const int mode = trace % 3;
        const uint32_t us = idle_of[mode];
        uint32_t now = (trace & 4) ? UINT32_MAX - (rnd() % 3000000u) : rnd();   /* wrap during the trace */
        rf_tag_thr_t s;
        rf_tag_thr_reset(&s, (rf_tag_thr_mode_t)mode, us, now);
        v4_t r = { now, GRACE_AVAILABLE, 0u, false };
        bool picc_ready = false;
        for (int i = 0; i < 400; i++) {
            /* before the chunk */
            rf_tag_thr_in_t in;
            memset(&in, 0, sizeof in);
            in.now_us = now;
            in.ready = picc_ready;
            in.rssi = (uint16_t)rnd();          /* ignored: rssi_valid false */
            rf_tag_thr_out_t o;
            bool ref_reset;
            const bool ref_sw = v4_idle(&r, mode == RF_TAG_THR_A_C2, us, now, picc_ready, &ref_reset);
            const bool ap = rf_tag_thr_step(&s, &in, &o);
            CHECK(ap == ref_sw && o.counted == ref_sw && !o.deaf && o.picc_reset == ref_reset &&
                      o.level == (r.high ? RF_TAG_THR_HIGH : RF_TAG_THR_LOW),
                  "trace %d step %d idle: apply %d/%d reset %d/%d level %d/%d", trace, i, ap, ref_sw, o.picc_reset,
                  ref_reset, o.level, r.high);
            switches += ref_sw;
            resets += ref_reset;
            if (ref_reset) picc_ready = false;
            /* the chunk: mostly short (stress the grace / stall rules), sometimes long gaps */
            now += (rnd() & 7u) == 0u ? rnd() % 2500000u : CHUNK_US + rnd() % 20000u;
            v4_chunk_t t;
            memset(&t, 0, sizeof t);
            const uint32_t k = rnd();
            if (k % 4u != 0u) {
                t.frames = rnd() % 4u;
                t.rx_errors = t.frames ? rnd() % (t.frames + 1u) : 0u;
                t.late = rnd() % 3u == 0u ? rnd() % 2u : 0u;
                t.answered = rnd() % 2u ? rnd() % 6u : 0u;
                t.v_valid = rnd() % 3u == 0u;
            }
            t.was_ready = picc_ready && (rnd() & 1u);
            const uint32_t st = rnd() % 5u;   /* 0 idle 1 ready 2 active 3 halt 4 ready past level 1 */
            t.idle = st == 0u;
            t.ready = st == 1u || st == 4u;
            t.active = st == 2u;
            t.halt = st == 3u;
            t.level_gt1 = st == 4u;
            picc_ready = t.ready;
            memset(&in, 0, sizeof in);
            in.now_us = now;
            in.chunk_end = true;
            in.frames = t.frames;
            in.rx_errors = t.rx_errors;
            in.late = t.late;
            in.answered = t.answered;
            in.valid = t.v_valid;
            in.was_ready1 = t.was_ready;
            in.ready = t.ready;
            in.progressed = t.active || (t.ready && t.level_gt1);
            in.halted = t.halt;
            in.idle = t.idle;
            in.rssi = (uint16_t)rnd();
            v4_chunk(&r, mode, now, &t);
            const bool ap2 = rf_tag_thr_step(&s, &in, &o);
            CHECK(!ap2 && !o.counted && !o.picc_reset && o.level == (r.high ? RF_TAG_THR_HIGH : RF_TAG_THR_LOW),
                  "trace %d step %d chunk: no switch at a chunk end, level %d/%d", trace, i, o.level, r.high);
            CHECK(s.try_us == r.try_us && s.stalls == r.stalls && s.grace == r.grace,
                  "trace %d step %d: dwell / stalls / grace %u/%u %u/%u %u/%d", trace, i, (unsigned)s.try_us,
                  (unsigned)r.try_us, s.stalls, r.stalls, s.grace, r.grace);
            steps++;
        }
    }
    CHECK(switches > 1000u && resets > 100u, "the traces exercise switches (%u) and PICC resets (%u)", switches, resets);
    printf("v4 equivalence: %u chunk steps, %u switches, %u PICC resets\n", steps, switches, resets);
}

static void t_field(void)
{
    CHECK(rf_tag_thr_field_next(false, RF_TAG_RSSI_FIELD) && !rf_tag_thr_field_next(false, RF_TAG_RSSI_FIELD - 1u),
          "present at the threshold, not below it");
    CHECK(rf_tag_thr_field_next(true, RF_TAG_RSSI_FIELD / 2u) && !rf_tag_thr_field_next(true, RF_TAG_RSSI_FIELD / 2u - 1u),
          "absent only below half");
    CHECK(!rf_tag_thr_field_next(false, RF_TAG_RSSI_FIELD - 1u) && rf_tag_thr_field_next(true, RF_TAG_RSSI_FIELD - 1u) &&
              !rf_tag_thr_field_next(false, 0u) && rf_tag_thr_field_next(true, 4095u),
          "held in between");
}

/* ---------------------------------------------------------------- scenario harness */
typedef struct {
    rf_tag_thr_t s;
    uint32_t now;
    unsigned counted, deaf, applies, resets;
    rf_tag_thr_level_t level;
} sim_t;

typedef struct {
    uint32_t frames, rx_errors, answered;
    bool ready, progressed, halted, idle, valid;
} chunk_t;

static void sim_start(sim_t *m, rf_tag_thr_mode_t mode, uint32_t t0)
{
    memset(m, 0, sizeof *m);
    m->now = t0;
    rf_tag_thr_reset(&m->s, mode, mode == RF_TAG_THR_V ? V_IDLE_US : A_IDLE_US, t0);
}

static void tally(sim_t *m, const rf_tag_thr_out_t *o, bool ap)
{
    m->applies += ap;
    m->counted += o->counted;
    m->deaf += o->deaf;
    m->resets += o->picc_reset;
    m->level = (rf_tag_thr_level_t)o->level;
}

/* one idle step + a chunk + its end step, at RSSI rssi; the chunk's counts are c_low or c_high by the level
 * the idle step left (the card hears per level) */
static void sim_chunk2(sim_t *m, uint16_t rssi, const chunk_t *c_low, const chunk_t *c_high)
{
    rf_tag_thr_in_t in;
    rf_tag_thr_out_t o;
    memset(&in, 0, sizeof in);
    in.now_us = m->now;
    in.rssi = rssi;
    in.rssi_valid = true;
    in.ready = false;
    tally(m, &o, rf_tag_thr_step(&m->s, &in, &o));
    const chunk_t *c = m->level == RF_TAG_THR_HIGH ? c_high : c_low;
    m->now += CHUNK_US;
    memset(&in, 0, sizeof in);
    in.now_us = m->now;
    in.chunk_end = true;
    in.rssi = rssi;
    in.rssi_valid = true;
    if (c != NULL) {
        in.frames = c->frames;
        in.rx_errors = c->rx_errors;
        in.answered = c->answered;
        in.ready = c->ready;
        in.progressed = c->progressed;
        in.halted = c->halted;
        in.idle = c->idle;
        in.valid = c->valid;
    }
    tally(m, &o, rf_tag_thr_step(&m->s, &in, &o));
}
static void sim_chunk(sim_t *m, uint16_t rssi, const chunk_t *c) { sim_chunk2(m, rssi, c, c); }

static const chunk_t k_select = { .frames = 4u, .answered = 3u, .progressed = true, .valid = true };   /* REQA..SELECT */
static const chunk_t k_noise = { .frames = 2u, .rx_errors = 2u };
#define FIELD 2000u
#define NOFIELD 30u

static void t_field_off(void)
{
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        sim_t m;
        sim_start(&m, (rf_tag_thr_mode_t)mode, UINT32_MAX - 1000000u);
        for (int i = 0; i < 200; i++) sim_chunk(&m, NOFIELD, NULL);
        CHECK(m.level == RF_TAG_THR_LOW && m.counted == 0u && m.applies == 0u,
              "mode %d: field off -> LOW forever (%u switches, %u applies)", mode, m.counted, m.applies);
        /* a frame proves a field for a while, whatever the sample says; then LOW again for good */
        sim_chunk(&m, NOFIELD, &k_noise);
        CHECK(m.s.present, "mode %d: a frame is a field", mode);
        for (uint32_t t = 0; t <= RF_TAG_ABSENT_MS * 1000u + CHUNK_US; t += CHUNK_US) sim_chunk(&m, NOFIELD, NULL);
        const unsigned c = m.counted;
        CHECK(!m.s.present && m.level == RF_TAG_THR_LOW, "mode %d: and expires", mode);
        for (int i = 0; i < 50; i++) sim_chunk(&m, NOFIELD, NULL);
        CHECK(m.counted == c && m.level == RF_TAG_THR_LOW, "mode %d: silence stays LOW", mode);
    }
}

static void t_a12_immediate(void)
{
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        sim_t m;
        sim_start(&m, (rf_tag_thr_mode_t)mode, 5000u);
        for (int i = 0; i < 60; i++) sim_chunk(&m, FIELD, &k_select);
        CHECK(m.level == RF_TAG_THR_LOW && m.counted == 0u, "mode %d: frames at LOW from the start -> LOW (%u)", mode,
              m.counted);
    }
}

static void t_a11_deaf(void)
{
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        sim_t m;
        sim_start(&m, (rf_tag_thr_mode_t)mode, UINT32_MAX - 300000u);
        sim_chunk(&m, NOFIELD, NULL);   /* reader not yet there */
        const uint32_t t_field = m.now;   /* the reading that shows the field */
        uint32_t t_high = 0u;
        for (int i = 0; i < 6 && m.level == RF_TAG_THR_LOW; i++) {
            const uint32_t before = m.now;
            sim_chunk(&m, FIELD, NULL);
            if (m.level == RF_TAG_THR_HIGH) t_high = before;
        }
        CHECK(m.level == RF_TAG_THR_HIGH && m.counted == 1u && m.deaf == 1u, "mode %d: A11 deaf -> HIGH (deaf switch)",
              mode);
        CHECK(t_high - t_field >= RF_TAG_DEAF_MS * 1000u && t_high - t_field < RF_TAG_DEAF_MS * 1000u + CHUNK_US,
              "mode %d: after %u us (>= RF_TAG_DEAF_MS, < + one chunk)", mode, (unsigned)(t_high - t_field));
        for (int i = 0; i < 40; i++) sim_chunk(&m, FIELD, &k_select);
        CHECK(m.level == RF_TAG_THR_HIGH && m.counted == 1u, "mode %d: frames at HIGH -> stays HIGH (%u)", mode,
              m.counted);
        /* one low sample is a pulsed reader's pause, not a loss; a lasting one is -> LOW, not counted */
        sim_chunk(&m, NOFIELD, NULL);
        CHECK(m.level == RF_TAG_THR_HIGH && m.counted == 1u, "mode %d: one low sample keeps HIGH", mode);
        uint32_t t_low = 0u;
        for (; t_low < 3000000u && m.level == RF_TAG_THR_HIGH; t_low += CHUNK_US) sim_chunk(&m, NOFIELD, NULL);
        CHECK(m.level == RF_TAG_THR_LOW && m.counted == 1u && t_low + CHUNK_US >= RF_TAG_ABSENT_MS * 1000u &&
              t_low <= RF_TAG_ABSENT_MS * 1000u + CHUNK_US, "mode %d: field loss -> LOW after %u us, uncounted", mode,
              t_low);
    }
}

/* the card decodes only at LOW: at HIGH it hears nothing (deaf_high) or noise */
static void t_held_then_poll(void)
{
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        for (int high_noise = 0; high_noise < 2; high_noise++) {
            for (uint32_t hold_ms = 1100u; hold_ms <= 1900u; hold_ms += 200u) {
                sim_t m;
                sim_start(&m, (rf_tag_thr_mode_t)mode, 77u);
                for (uint32_t t = 0; t < hold_ms; t += CHUNK_US / 1000u) sim_chunk(&m, FIELD, NULL);
                CHECK(m.deaf >= 1u, "mode %d: held field alternates (%u deaf switches)", mode, m.deaf);
                const unsigned c0 = m.counted;
                /* polls from here on */
                const uint32_t t_poll = m.now;
                bool selected = false;
                uint32_t t_sel = 0u;
                for (int i = 0; i < 30 && !selected; i++) {
                    sim_chunk2(&m, FIELD, &k_select, high_noise ? &k_noise : NULL);
                    if (m.level == RF_TAG_THR_LOW) {   /* chunk-end steps never switch: LOW during the chunk */
                        selected = true;
                        t_sel = m.now;
                    }
                }
                const uint32_t bound = 2u * (((RF_TAG_DEAF_MS * 1000u + CHUNK_US - 1u) / CHUNK_US) * CHUNK_US) + CHUNK_US;
                CHECK(selected && t_sel - t_poll <= bound,
                      "mode %d noise %d hold %u ms: LOW and selection %u us after the first poll (<= %u)", mode,
                      high_noise, hold_ms, (unsigned)(t_sel - t_poll), bound);
                const unsigned c1 = m.counted;
                for (int i = 0; i < 20; i++) sim_chunk2(&m, FIELD, &k_select, high_noise ? &k_noise : NULL);
                CHECK(m.level == RF_TAG_THR_LOW && m.counted == c1 && c1 - c0 <= 2u,
                      "mode %d noise %d hold %u: stays LOW once polls decode (level %d, %u switches to get there)",
                      mode, high_noise, hold_ms, m.level, c1 - c0);
            }
        }
    }
}

static void t_flaps(void)
{
    const uint32_t per = ((RF_TAG_DEAF_MS * 1000u + CHUNK_US - 1u) / CHUNK_US) * CHUNK_US;
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        /* every pattern whose field readings are closer than RF_TAG_ABSENT_MS is one present field */
        for (int pat = 0; pat < 4; pat++) {
            sim_t m;
            sim_start(&m, (rf_tag_thr_mode_t)mode, 1u);
            for (int i = 0; i < 300; i++) {
                const uint16_t v = pat == 0 ? ((i & 1) ? FIELD : NOFIELD) : pat == 1 ? ((i & 2) ? FIELD : NOFIELD)
                                 : pat == 2 ? ((i & 1) ? RF_TAG_RSSI_FIELD : RF_TAG_RSSI_FIELD / 2u + 10u)
                                 : ((i % 3) ? RF_TAG_RSSI_FIELD / 2u - 1u : RF_TAG_RSSI_FIELD);
                sim_chunk(&m, v, NULL);
            }
            CHECK(m.counted == m.deaf && m.counted <= m.now / per + 1u && m.counted >= m.now / (2u * per),
                  "mode %d pattern %d: at most one deaf switch per period (%u in %u us)", mode, pat, m.counted,
                  (unsigned)m.now);
        }
        /* a reading every 2 s: each is a new field, gone before a second one: bounded, LOW in between */
        sim_t m;
        sim_start(&m, (rf_tag_thr_mode_t)mode, 1u);
        unsigned low = 0u;
        for (int i = 0; i < 300; i++) {
            sim_chunk(&m, (i % 10) ? NOFIELD : FIELD, NULL);
            if (i % 10 == 9) low += m.level == RF_TAG_THR_LOW;
        }
        CHECK(low == 30u && m.counted <= 60u, "mode %d: rare readings end LOW (%u of 30), %u switches", mode, low,
              m.counted);
    }
}

/* a good read at LOW, then the coupling rises with the field held (A12-like -> A11-like): deaf at LOW */
static void t_rise(void)
{
    static const chunk_t one_bad = { .frames = 1u, .rx_errors = 1u };
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        for (int k = 0; k < 2; k++) {   /* a good read; one stray malformed frame */
            sim_t m;
            sim_start(&m, (rf_tag_thr_mode_t)mode, 9u);
            sim_chunk(&m, FIELD, k ? &one_bad : &k_select);
            const uint32_t t0 = m.now;
            while (m.level == RF_TAG_THR_LOW && m.now - t0 < 10000000u) sim_chunk(&m, FIELD, NULL);
            CHECK(m.level == RF_TAG_THR_HIGH && m.now - t0 <= (k ? RF_TAG_DEAF_MS : RF_TAG_HEARD_MS) * 1000u + 2u * CHUNK_US,
                  "mode %d case %d: HIGH %u us after the last frame at LOW", mode, k, (unsigned)(m.now - t0));
            for (int i = 0; i < 20; i++) sim_chunk2(&m, FIELD, NULL, &k_select);
            CHECK(m.level == RF_TAG_THR_HIGH && m.counted == 1u, "mode %d case %d: and stays (%u)", mode, k, m.counted);
        }
    }
}

/* ---------------------------------------------------------------- readers in continuous time */
enum { H_DEAF, H_NOISE, H_GOOD };   /* what the card makes of a poll at a level */
typedef struct { unsigned polls, ok; uint32_t first_us; } rd_res_t;

/* period per_us (on_us 0: the field is held; else each poll sits in a pulse of on_us that starts 5 ms before
 * it), phase ph_us; polls after settle_us are counted. gate false: v4 (no RSSI, fixed chunks). */
static rd_res_t reader_run(rf_tag_thr_mode_t mode, bool gate, uint32_t per_us, uint32_t on_us, uint32_t ph_us, int lo,
                           int hi, uint32_t settle_us, uint32_t dur_us)
{
    rf_tag_thr_t s;
    rd_res_t r = { 0u, 0u, UINT32_MAX };
    uint32_t now = 0u, next = ph_us + 5000u;
    uint16_t rssi = on_us == 0u ? FIELD : NOFIELD;
    rf_tag_thr_reset(&s, mode, mode == RF_TAG_THR_V ? V_IDLE_US : A_IDLE_US, 0u);
    while (now < dur_us) {
        rf_tag_thr_in_t in;
        rf_tag_thr_out_t o;
        memset(&in, 0, sizeof in);
        in.now_us = now;
        in.rssi = rssi;
        in.rssi_valid = gate;
        (void)rf_tag_thr_step(&s, &in, &o);
        const int h = o.level == RF_TAG_THR_HIGH ? hi : lo;
        now += rf_tag_thr_chunk_us(&s, CHUNK_US, gate);
        memset(&in, 0, sizeof in);
        in.chunk_end = true;
        for (; next < now; next += per_us) {
            const bool counted = next >= settle_us;
            r.polls += counted;
            if (h == H_GOOD) {
                r.ok += counted;
                if (r.first_us == UINT32_MAX) r.first_us = next;
                in.frames += 4u;
                in.answered += 3u;
                in.progressed = in.valid = true;
            } else if (h == H_NOISE) {
                in.frames += 2u;
                in.rx_errors += 2u;
            }
        }
        if (on_us != 0u) rssi = now >= ph_us && (now - ph_us) % per_us < on_us ? FIELD : NOFIELD;
        in.now_us = now;
        in.rssi = rssi;
        in.rssi_valid = gate;
        (void)rf_tag_thr_step(&s, &in, &o);
    }
    return r;
}

static void t_readers(void)
{
    static const struct { int lo, hi; const char *name; } win[] = {
        { H_GOOD, H_DEAF, "A12-like, deaf at HIGH" }, { H_GOOD, H_NOISE, "A12-like, noise at HIGH" },
        { H_DEAF, H_GOOD, "A11-like, deaf at LOW" }, { H_NOISE, H_GOOD, "A11-like, noise at LOW" },
    };
    static const uint32_t pulsed[] = { 330u, 400u, 500u, 650u, 750u, 1000u };
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        for (unsigned w = 0; w < 4u; w++) {
            /* a held field, polls every 100..500 ms: the right level within 1.7 s, then never lost */
            uint32_t worst = 0u;
            for (uint32_t per = 100u; per <= 500u; per += 10u) {
                for (uint32_t ph = 0u; ph < per; ph += 10u) {
                    const rd_res_t r = reader_run((rf_tag_thr_mode_t)mode, true, per * 1000u, 0u, ph * 1000u, win[w].lo,
                                                  win[w].hi, 1700000u, 30000000u);
                    CHECK(r.polls != 0u && r.ok == r.polls, "mode %d %s, held, every %u ms +%u: %u of %u", mode,
                          win[w].name, per, ph, r.ok, r.polls);
                    if (r.first_us > worst) worst = r.first_us;
                }
            }
            printf("mode %d %s: held field, polls every 100..500 ms: first good poll by %u ms\n", mode, win[w].name,
                   worst / 1000u);
            /* a pulsed field (80 ms on): every phase settles and is no worse than v4 */
            for (unsigned k = 0; k < sizeof pulsed / sizeof pulsed[0]; k++) {
                worst = 0u;
                for (uint32_t ph = 0u; ph < pulsed[k]; ph += 5u) {
                    const rd_res_t r = reader_run((rf_tag_thr_mode_t)mode, true, pulsed[k] * 1000u, 80000u, ph * 1000u,
                                                  win[w].lo, win[w].hi, 20000000u, 60000000u);
                    const rd_res_t v = reader_run((rf_tag_thr_mode_t)mode, false, pulsed[k] * 1000u, 80000u, ph * 1000u,
                                                  win[w].lo, win[w].hi, 20000000u, 60000000u);
                    CHECK(r.ok == r.polls && r.ok + 1u >= v.ok, "mode %d %s, pulsed every %u ms +%u: %u of %u (v4 %u)",
                          mode, win[w].name, pulsed[k], ph, r.ok, r.polls, v.ok);
                    if (r.first_us > worst) worst = r.first_us;
                }
                printf("mode %d %s: pulsed every %u ms: first good poll by %u ms\n", mode, win[w].name, pulsed[k],
                       worst / 1000u);
            }
        }
    }
    /* the chunk lengths: only shorter, only with the gate and before a frame */
    rf_tag_thr_t s;
    rf_tag_thr_reset(&s, RF_TAG_THR_V, V_IDLE_US, 0u);
    CHECK(rf_tag_thr_chunk_us(&s, CHUNK_US, false) == CHUNK_US, "v4: fixed chunks");
    uint32_t lo = UINT32_MAX, hi = 0u;
    for (int i = 0; i < 256; i++) {
        const uint32_t c = rf_tag_thr_chunk_us(&s, CHUNK_US, true);
        if (c < lo) lo = c;
        if (c > hi) hi = c;
    }
    CHECK(hi == CHUNK_US && lo == CHUNK_US - 15u * (CHUNK_US / 64u), "gate: %u..%u us", lo, hi);
    s.heard = true;
    CHECK(rf_tag_thr_chunk_us(&s, CHUNK_US, true) == CHUNK_US, "heard: fixed chunks");
}

/* A_C2, no field: a READY left behind returns to its origin (the next REQA must be answered) */
static void t_c2_ready_no_field(void)
{
    sim_t m;
    sim_start(&m, RF_TAG_THR_A_C2, 0u);
    for (int i = 0; i < 5; i++) sim_chunk(&m, NOFIELD, NULL);
    rf_tag_thr_in_t in;
    rf_tag_thr_out_t o;
    memset(&in, 0, sizeof in);
    in.now_us = m.now;
    in.rssi = NOFIELD;
    in.rssi_valid = in.ready = true;
    CHECK(!rf_tag_thr_step(&m.s, &in, &o) && o.picc_reset, "absent: reset without a DAC step");
    /* a pulsed reader that gets the ATQA and leaves: answered READY, then low samples. One grace chunk, then the
     * reset, no later than v4's */
    sim_start(&m, RF_TAG_THR_A_C2, 0u);
    v4_t v = { 0u, GRACE_AVAILABLE, 0u, false };
    unsigned at = 0u, v_at = 0u;
    for (unsigned i = 1; i <= 10u; i++) {
        memset(&in, 0, sizeof in);
        in.now_us = m.now;
        in.rssi = NOFIELD;
        in.rssi_valid = in.ready = true;
        if (i == 1u) in.ready = false;
        bool vr;
        (void)v4_idle(&v, true, A_IDLE_US, m.now, in.ready, &vr);
        if (vr && !v_at) v_at = i;
        (void)rf_tag_thr_step(&m.s, &in, &o);
        if (o.picc_reset && !at) at = i;
        m.now += CHUNK_US;
        in.now_us = m.now;
        in.chunk_end = in.ready = true;
        in.frames = in.answered = i == 1u;
        const v4_chunk_t t = { .frames = in.frames, .answered = in.answered, .ready = true };
        v4_chunk(&v, RF_TAG_THR_A_C2, m.now, &t);
        (void)rf_tag_thr_step(&m.s, &in, &o);
    }
    CHECK(at != 0u && at <= v_at + 1u, "abandoned READY reset at chunk %u (v4 %u)", at, v_at);
}

/* A_C2: a deaf switch returns an abandoned READY to its origin, as the v4 expiry does */
static void t_c2_ready_on_deaf(void)
{
    sim_t m;
    sim_start(&m, RF_TAG_THR_A_C2, 0u);
    sim_chunk(&m, FIELD, NULL);
    rf_tag_thr_in_t in;
    rf_tag_thr_out_t o;
    unsigned resets = 0u;
    bool sw = false;
    for (int i = 0; i < 6 && !sw; i++) {
        memset(&in, 0, sizeof in);
        in.now_us = m.now;
        in.rssi = FIELD;
        in.rssi_valid = true;
        in.ready = resets == 0u;   /* the caller resets the PICC; until the deaf switch when nothing did */
        sw = rf_tag_thr_step(&m.s, &in, &o);
        resets += o.picc_reset;
        m.now += CHUNK_US;
        memset(&in, 0, sizeof in);
        in.now_us = m.now;
        in.chunk_end = true;
        in.rssi = FIELD;
        in.rssi_valid = true;
        in.ready = resets == 0u;
        (void)rf_tag_thr_step(&m.s, &in, &o);
    }
    CHECK(sw && resets == 1u && m.s.level == RF_TAG_THR_HIGH && m.s.deaf_us == m.now - CHUNK_US,
          "deaf switch with READY: HIGH and one PICC reset (%u)", resets);
    CHECK(m.s.grace == RF_TAG_THR_GRACE_AVAILABLE && m.s.stalls == 0u, "grace and stalls cleared");
}

/* the reset / resume API */
static void t_resume(void)
{
    rf_tag_thr_t s;
    rf_tag_thr_reset(&s, RF_TAG_THR_V, V_IDLE_US, 10u);
    CHECK(s.level == RF_TAG_THR_LOW && !s.field && !s.heard && s.try_us == 10u, "reset: LOW, no field");
    rf_tag_thr_resume(&s, 5000000u);
    rf_tag_thr_in_t in;
    rf_tag_thr_out_t o;
    memset(&in, 0, sizeof in);
    in.now_us = 5000000u + V_IDLE_US - 1u;
    CHECK(!rf_tag_thr_step(&s, &in, &o), "resume restarts the dwell");
    in.now_us++;
    CHECK(rf_tag_thr_step(&s, &in, &o) && o.level == RF_TAG_THR_HIGH && o.counted, "then V alternates (v4)");
    /* with the gate: the stopped time is not deaf time, nor time without a field */
    for (int mode = RF_TAG_THR_A_C2; mode <= RF_TAG_THR_V; mode++) {
        sim_t m;
        sim_start(&m, (rf_tag_thr_mode_t)mode, 0u);
        sim_chunk(&m, FIELD, NULL);
        const uint32_t t0 = m.now += 3000000u;
        rf_tag_thr_resume(&m.s, t0);
        for (uint32_t t = t0; t - t0 < RF_TAG_DEAF_MS * 1000u; t += CHUNK_US) {
            sim_chunk(&m, FIELD, NULL);
            CHECK(m.level == RF_TAG_THR_LOW && m.deaf == 0u && m.s.present, "mode %d: resume restarts the deaf timer", mode);
        }
        sim_chunk(&m, FIELD, NULL);
        CHECK(m.level == RF_TAG_THR_HIGH && m.deaf == 1u, "mode %d: then it runs", mode);
    }
}

int main(void)
{
    t_v4_equivalence();
    t_field();
    t_field_off();
    t_a12_immediate();
    t_a11_deaf();
    t_held_then_poll();
    t_flaps();
    t_rise();
    t_readers();
    t_c2_ready_on_deaf();
    t_c2_ready_no_field();
    t_resume();
    printf("test_tag_thr: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
