// SPDX-License-Identifier: MIT
/* /stats pure part (rf_stats.h; docs/m3-design.md §15.17, M3-S7c): the line formatter and core0's groups
 * over its snapshot. No SDK; runs on core1 in the app (thread, flash), host-tested (tests/host/test_stats.c).
 * Keys are the struct field names in declaration order. The all-uint32 tables are size-checked
 * against their structs, and mixed-width diagnostics are widened field by field. */
#include <stddef.h>
#include <string.h>

#include "rf_stats.h"

#define NKEYS(k) ((uint32_t)(sizeof(k) / sizeof((k)[0])))

/* ---------------------------------------------------------------- core0 groups */
static const char *const k_disp[] = {
    "iters", "reqs", "aborted", "rejected", "deferred",
    "cont_started", "cont_steps", "cont_finished", "cont_aborted",
    "chunks", "sess_started", "sess_stopped", "sess_paused", "idles", "alarm_armed",
};
static const char *const k_flash[] = { "ops", "lockouts", "verify_fail", "refused" };
static const char *const k_store[] = {
    "ops", "errors", "slot_programs", "settings_saves", "flushes", "flushes_jrnl", "formats", "boots",
    "torn_reads", "replays", "file_reads", "file_programs", "file_dirty",
};
static const char *const k_sniff[] = {
    "starts", "stops", "overruns", "idle_restarts", "rearms", "auths", "auth_lost", "default_card",
};
static const char *const k_sdec[] = {
    "r_frames", "t_frames", "r_err", "t_err", "t_coll", "t_noframe", "r_noframe", "restarts", "env_words",
    "pw_words",
};
_Static_assert(sizeof(rf_dispatch_stats_t) == sizeof k_disp / sizeof k_disp[0] * 4u, "disp keys = rf_dispatch_stats_t");
_Static_assert(sizeof(rf_flash_stats_t) == sizeof k_flash / sizeof k_flash[0] * 4u, "flash keys = rf_flash_stats_t");
_Static_assert(sizeof(rf_store_stats_t) == sizeof k_store / sizeof k_store[0] * 4u, "store keys = rf_store_stats_t");
_Static_assert(sizeof(rf_sniff_stats_t) == sizeof k_sniff / sizeof k_sniff[0] * 4u, "sniff keys = rf_sniff_stats_t");
_Static_assert(sizeof(rf_sniff_dec_stats_t) == sizeof k_sdec / sizeof k_sdec[0] * 4u, "sdec keys = rf_sniff_dec_stats_t");

static const rf_stats_grp_t g_c0[] = {
    { "disp", k_disp, NKEYS(k_disp) },
    { "flash", k_flash, NKEYS(k_flash) },
    { "store", k_store, NKEYS(k_store) },
    { "sniff", k_sniff, NKEYS(k_sniff) },
    { "sdec", k_sdec, NKEYS(k_sdec) },
};
static const uint16_t g_c0_off[] = {
    (uint16_t)offsetof(rf_stats_c0_t, disp), (uint16_t)offsetof(rf_stats_c0_t, flash),
    (uint16_t)offsetof(rf_stats_c0_t, store), (uint16_t)offsetof(rf_stats_c0_t, sniff),
    (uint16_t)offsetof(rf_stats_c0_t, sdec),
};
_Static_assert(sizeof g_c0 / sizeof g_c0[0] == sizeof g_c0_off / sizeof g_c0_off[0], "one offset per group");

/* "index" reports GP3 polarity on 1.0.0 and stays zero on DAC readers. */
static const char *const k_reader[] = {
    "hits", "misses", "peak", "duty", "proto", "index", "search_n", "search_steps", "search_ms", "search_lo",
    "search_hi", "search_centre", "override", "search_end", "search_min", "search_max",
};
static const char *const k_tag[] = {
    "switches", "duty", "kind", "active", "start_us", "start_duty",
    "first_switch_us", "first_switch_duty", "frame_chunk_end_us", "frame_duty",
    "decode_chunk_end_us", "decode_duty", "reply_chunk_end_us", "reply_duty",
    "chunks", "frames", "answered", "late", "rx_overrun", "field_resets", "session_switches",
};
/* c2-fix-contract.md §2 T3: the tag session's RSSI fields. Its own line: appended to "tag" they would make
 * that line 639 B at the worst case, over RF_STATS_LINE_MAX (512) and the CDC line buffer (608). */
static const char *const k_tagrssi[] = {
    "rssi_now", "rssi_start", "rssi_first_frame", "rssi_min", "rssi_max", "field_ms", "deaf_switches",
};
static const rf_stats_grp_t g_reader = { "reader", k_reader, NKEYS(k_reader) };
static const rf_stats_grp_t g_tag = { "tag", k_tag, NKEYS(k_tag) };
static const rf_stats_grp_t g_tagrssi = { "tagrssi", k_tagrssi, NKEYS(k_tagrssi) };

bool rf_stats_c0_group(const rf_stats_c0_t *c0, uint32_t i, rf_stats_vals_t *out)
{
    if (i < NKEYS(g_c0)) {
        out->g = &g_c0[i];
        memcpy(out->v, (const uint8_t *)c0 + g_c0_off[i], g_c0[i].n * 4u);
    } else if (i == NKEYS(g_c0)) {
        out->g = &g_reader;
        out->v[0] = c0->reader.hits;
        out->v[1] = c0->reader.misses;
        out->v[2] = c0->reader.peak;
        out->v[3] = c0->reader.duty;
        out->v[4] = c0->reader.proto;
        out->v[5] = c0->reader.index;
        out->v[6] = c0->reader.search_n;
        out->v[7] = c0->reader.search_steps;
        out->v[8] = c0->reader.search_ms;
        out->v[9] = c0->reader.search_lo;
        out->v[10] = c0->reader.search_hi;
        out->v[11] = c0->reader.search_centre;
        out->v[12] = c0->reader.override;
        out->v[13] = c0->reader.search_end;
        out->v[14] = c0->reader.search_min;
        out->v[15] = c0->reader.search_max;
    } else if (i == NKEYS(g_c0) + 1u) {
        out->g = &g_tag;
        out->v[0] = c0->tag.switches;
        out->v[1] = c0->tag.duty;
        out->v[2] = c0->tag.kind;
        out->v[3] = c0->tag.active;
        out->v[4] = c0->tag.start_us;
        out->v[5] = c0->tag.start_duty;
        out->v[6] = c0->tag.first_switch_us;
        out->v[7] = c0->tag.first_switch_duty;
        out->v[8] = c0->tag.frame_chunk_end_us;
        out->v[9] = c0->tag.frame_duty;
        out->v[10] = c0->tag.decode_chunk_end_us;
        out->v[11] = c0->tag.decode_duty;
        out->v[12] = c0->tag.reply_chunk_end_us;
        out->v[13] = c0->tag.reply_duty;
        out->v[14] = c0->tag_stats.chunks;
        out->v[15] = c0->tag_stats.frames;
        out->v[16] = c0->tag_stats.answered;
        out->v[17] = c0->tag_stats.late;
        out->v[18] = c0->tag_stats.rx_overrun;
        out->v[19] = c0->tag_stats.field_resets;
        out->v[20] = c0->tag.session_switches;
    } else if (i == NKEYS(g_c0) + 2u) {
        out->g = &g_tagrssi;
        out->v[0] = c0->tag.rssi_now;
        out->v[1] = c0->tag.rssi_start;
        out->v[2] = c0->tag.rssi_first_frame;
        out->v[3] = c0->tag.rssi_min;
        out->v[4] = c0->tag.rssi_max;
        out->v[5] = c0->tag.field_ms;
        out->v[6] = c0->tag.deaf_switches;
    } else {
        return false;
    }
    return true;
}

/* ---------------------------------------------------------------- formatter */
uint32_t rf_stats_fmt_max(const rf_stats_grp_t *g)
{
    uint32_t n = 7u + (uint32_t)strlen(g->name) + 2u;         /* "/stats " name ... "\r\n" */
    for (uint32_t i = 0; i < g->n; i++) n += 2u + (uint32_t)strlen(g->key[i]) + 10u;   /* " key=" 10 digits */
    return n;
}

static uint32_t put_s(char *o, uint32_t k, const char *s)
{
    while (*s != '\0') o[k++] = *s++;
    return k;
}

static uint32_t put_dec(char *o, uint32_t k, uint32_t v)
{
    char b[10];
    uint32_t n = 0u;
    do {
        b[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v != 0u);
    while (n != 0u) o[k++] = b[--n];
    return k;
}

uint32_t rf_stats_fmt(char *out, uint32_t max, const rf_stats_vals_t *s)
{
    const rf_stats_grp_t *g = s->g;
    if (g->n > RF_STATS_N_MAX || rf_stats_fmt_max(g) > max) return 0u;
    uint32_t k = put_s(out, 0u, "/stats ");
    k = put_s(out, k, g->name);
    for (uint32_t i = 0; i < g->n; i++) {
        out[k++] = ' ';
        k = put_s(out, k, g->key[i]);
        out[k++] = '=';
        k = put_dec(out, k, s->v[i]);
    }
    out[k++] = '\r';
    out[k++] = '\n';
    return k;
}
