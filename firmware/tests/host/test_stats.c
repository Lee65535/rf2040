// SPDX-License-Identifier: MIT
/* test_stats (docs/m3-design.md §15.17 D-S7c.2, M3-S7c): the pure part of "/stats" (src/app/rf_stats.c).
 *   keys      every key of core0's groups names its struct field: each field gets a distinct value through
 *             its NAME (the X lists below do not compile if a field is renamed), the formatted line must
 *             show "<field>=<value>" at the field's position; group order disp flash store sniff sdec reader tag tagrssi
 *   format    the exact line for a hand-made group; 0 and 4294967295; the bound: rf_stats_fmt_max is
 *             exact for all-max values, <= RF_STATS_LINE_MAX for every core0 group, a buffer one byte
 *             short writes nothing (returns 0), n > RF_STATS_N_MAX refused */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rf_stats.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

#define DISP_F(X) X(iters) X(reqs) X(aborted) X(rejected) X(deferred) X(cont_started) X(cont_steps) \
    X(cont_finished) X(cont_aborted) X(chunks) X(sess_started) X(sess_stopped) X(sess_paused) X(idles) X(alarm_armed)
#define FLASH_F(X) X(ops) X(lockouts) X(verify_fail) X(refused)
#define STORE_F(X) X(ops) X(errors) X(slot_programs) X(settings_saves) X(flushes) X(flushes_jrnl) X(formats) \
    X(boots) X(torn_reads) X(replays) X(file_reads) X(file_programs) X(file_dirty)
#define SNIFF_F(X) X(starts) X(stops) X(overruns) X(idle_restarts) X(rearms) X(auths) X(auth_lost) X(default_card)
#define SDEC_F(X) X(r_frames) X(t_frames) X(r_err) X(t_err) X(t_coll) X(t_noframe) X(r_noframe) X(restarts) \
    X(env_words) X(pw_words)

typedef struct { const char *name; uint32_t val; } kv_t;
static kv_t g_kv[5][RF_STATS_N_MAX];
static unsigned g_kn[5];
static uint32_t g_next = 1000000007u;

static rf_stats_c0_t g_c0;
static void fill(void)
{
    memset(&g_c0, 0, sizeof g_c0);
    g_c0.magic = RF_STATS_C0_MAGIC;
    unsigned gi;
#define SETF(s, f) do { g_next = g_next * 2654435761u + 12345u; g_c0.s.f = g_next; \
        g_kv[gi][g_kn[gi]].name = #f; g_kv[gi][g_kn[gi]].val = g_next; g_kn[gi]++; } while (0);
    gi = 0;
#define X(f) SETF(disp, f)
    DISP_F(X)
#undef X
    gi = 1;
#define X(f) SETF(flash, f)
    FLASH_F(X)
#undef X
    gi = 2;
#define X(f) SETF(store, f)
    STORE_F(X)
#undef X
    gi = 3;
#define X(f) SETF(sniff, f)
    SNIFF_F(X)
#undef X
    gi = 4;
#define X(f) SETF(sdec, f)
    SDEC_F(X)
#undef X
}

static void t_keys(void)
{
    fill();
    static const char *const names[5] = { "disp", "flash", "store", "sniff", "sdec" };
    rf_stats_vals_t v;
    char line[RF_STATS_LINE_MAX + 1];
    for (unsigned gi = 0; gi < 5u; gi++) {
        CHECK(rf_stats_c0_group(&g_c0, gi, &v), "group %u", gi);
        CHECK(strcmp(v.g->name, names[gi]) == 0, "group %u named %s (%s)", gi, names[gi], v.g->name);
        CHECK(v.g->n == g_kn[gi], "%s: %u keys (%u fields)", names[gi], (unsigned)v.g->n, g_kn[gi]);
        const uint32_t n = rf_stats_fmt(line, RF_STATS_LINE_MAX, &v);
        CHECK(n > 0u && n <= RF_STATS_LINE_MAX, "%s: formatted (%u)", names[gi], (unsigned)n);
        line[n] = 0;
        /* expected text, built here from the field names */
        char exp[RF_STATS_LINE_MAX + 64];
        int k = snprintf(exp, sizeof exp, "/stats %s", names[gi]);
        for (unsigned i = 0; i < g_kn[gi]; i++)
            k += snprintf(exp + k, sizeof exp - (size_t)k, " %s=%u", g_kv[gi][i].name, (unsigned)g_kv[gi][i].val);
        (void)snprintf(exp + k, sizeof exp - (size_t)k, "\r\n");
        CHECK(strcmp(line, exp) == 0, "%s line\n  got %s  exp %s", names[gi], line, exp);
        CHECK(rf_stats_fmt_max(v.g) <= RF_STATS_LINE_MAX, "%s: max %u <= RF_STATS_LINE_MAX", names[gi],
              (unsigned)rf_stats_fmt_max(v.g));
    }
}

static void t_diag(void)
{
    const rf_stats_c0_t c0 = {
        .reader = { .hits = UINT32_MAX, .misses = 2147483648u, .peak = 45001u, .duty = 65535u,
                    .proto = 250u, .index = 1u, .search_end = 5u, .search_n = 4000000000u, .search_steps = 64u,
                    .search_ms = 65535u, .search_lo = 244u, .search_hi = 260u, .search_centre = 252u,
                    .override = 8191u, .search_min = 179u, .search_max = 434u },
        .tag = { .switches = 3000000000u, .duty = 50007u, .kind = 254u, .active = true,
                 .session_switches = 20u, .start_us = 4u, .start_duty = 5u, .first_switch_us = 6u, .first_switch_duty = 7u,
                 .frame_chunk_end_us = 8u, .frame_duty = 9u, .decode_chunk_end_us = 10u, .decode_duty = 11u,
                 .reply_chunk_end_us = 12u, .reply_duty = 13u,
                 .rssi_now = 4095u, .rssi_start = 22u, .rssi_first_frame = 23u, .rssi_min = 0u, .rssi_max = 65535u,
                 .field_ms = 4294967295u, .deaf_switches = 26u },
        .tag_stats = { .chunks = 14u, .frames = 15u, .answered = 16u, .late = 17u,
                       .rx_overrun = 18u, .field_resets = 19u },
    };
    static const char *const expected[] = {
        "/stats reader hits=4294967295 misses=2147483648 peak=45001 duty=65535 proto=250 index=1"
        " search_n=4000000000 search_steps=64 search_ms=65535 search_lo=244 search_hi=260 search_centre=252"
        " override=8191 search_end=5 search_min=179 search_max=434\r\n",
        "/stats tag switches=3000000000 duty=50007 kind=254 active=1 start_us=4 start_duty=5"
        " first_switch_us=6 first_switch_duty=7 frame_chunk_end_us=8 frame_duty=9"
        " decode_chunk_end_us=10 decode_duty=11 reply_chunk_end_us=12 reply_duty=13"
        " chunks=14 frames=15 answered=16 late=17 rx_overrun=18 field_resets=19 session_switches=20\r\n",
        "/stats tagrssi rssi_now=4095 rssi_start=22 rssi_first_frame=23 rssi_min=0 rssi_max=65535"
        " field_ms=4294967295 deaf_switches=26\r\n",
    };
    rf_stats_vals_t v;
    char line[RF_STATS_LINE_MAX];
    for (unsigned i = 0; i < sizeof expected / sizeof expected[0]; i++) {
        const bool found = rf_stats_c0_group(&c0, 5u + i, &v);
        CHECK(found, "diagnostic group %u", i);
        if (!found) continue;
        CHECK(rf_stats_fmt_max(v.g) <= RF_STATS_LINE_MAX, "%s fits line bound", v.g->name);
        const uint32_t n = rf_stats_fmt(line, sizeof line, &v);
        CHECK(n == strlen(expected[i]) && memcmp(line, expected[i], n) == 0, "%s exact line", v.g->name);
    }
    CHECK(!rf_stats_c0_group(&c0, 8u, &v), "8 core0 groups");
}

static void t_format(void)
{
    static const char *const keys[] = { "a", "bb", "ccc" };
    const rf_stats_grp_t g = { "grp", keys, 3u };
    rf_stats_vals_t v = { &g, { 0u, 4294967295u, 42u } };
    char out[128];
    memset(out, 'X', sizeof out);
    const uint32_t mx = rf_stats_fmt_max(&g);
    CHECK(mx == 7u + 3u + 2u + (2u + 1u + 10u) + (2u + 2u + 10u) + (2u + 3u + 10u), "fmt_max %u", (unsigned)mx);
    uint32_t n = rf_stats_fmt(out, sizeof out, &v);
    static const char exp[] = "/stats grp a=0 bb=4294967295 ccc=42\r\n";
    CHECK(n == sizeof exp - 1u && memcmp(out, exp, n) == 0 && out[n] == 'X', "line (%u) %.*s", (unsigned)n, (int)n, out);
    /* all-max values: exactly fmt_max */
    v.v[0] = v.v[2] = 4294967295u;
    n = rf_stats_fmt(out, mx, &v);
    CHECK(n == mx, "all-max line = fmt_max (%u, %u)", (unsigned)n, (unsigned)mx);
    /* one byte short of the worst case: nothing written */
    memset(out, 'X', sizeof out);
    v.v[0] = v.v[1] = v.v[2] = 1u;
    n = rf_stats_fmt(out, mx - 1u, &v);
    CHECK(n == 0u && out[0] == 'X', "max - 1: refused, nothing written");
    n = rf_stats_fmt(out, mx, &v);
    CHECK(n == 7u + 3u + 4u + 5u + 6u + 2u, "short values at max (%u)", (unsigned)n);
    /* more values than a line holds */
    const rf_stats_grp_t too_many = { "g", keys, RF_STATS_N_MAX + 1u };
    const rf_stats_vals_t too_many_vals = { &too_many, { 0 } };
    static char big[2048];
    CHECK(rf_stats_fmt(big, sizeof big, &too_many_vals) == 0u, "n > RF_STATS_N_MAX refused");
}

int main(void)
{
    t_keys();
    t_diag();
    t_format();
    printf("test_stats: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail != 0;
}
