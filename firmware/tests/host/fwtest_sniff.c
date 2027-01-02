// SPDX-License-Identifier: MIT
/* fwtest_sniff (docs/m3-design.md §8, §11 S6, §12; M3-S6): the sniff session through the REAL I2C slave
 * driver (i2c_slave.c on the DW_apb_i2c register model), regmap, core1 loop, dispatcher, status slot and
 * the REAL session module src/sniff/sniff14a.c with the decoder (sniff14a_dec.c, env_edges.c,
 * rx_decode.c, tag_rx_decode.c) and the record ring (sniff_rec.c).
 *
 * Faked: the capture HAL under sniff14a.c (rf_capture_*_ring_*, rf_sniff_meters_start: a "DMA" that
 * writes the synthetic capture's meter words into the arena rings as fake time passes, the time base
 * restarting at each meter enable; each poll costs 10 us of fake CPU time, charged after both positions
 * were read; push latency and enable offset modelled, see H), the field / load / threshold, the FAT record read (rf_hook_file_read: TagAddr 3 holds an MF1 1K image, every other
 * TagAddr is missing), and the personality runtime: rf_pers_start builds a REAL mf1_emul (mf1_card from
 * the image, as rf_pers.c load_mf1) on the virtual 14A air (air14a.c); rf_pers_run lets a scripted
 * reader (the REAL mf1_reader + crypto1 + iso14a_pcd over the air) authenticate; rf_pers_mf1_take_auth
 * reads the emulator's auth ring as rf_pers.c does. The synthetic tag-on capture is the decoder test's
 * own scenario generator (test_sniff14a_dec.c, included: reset_scn / reader_frame / card_frame /
 * make_words, the expected frames g_exp).
 *
 * Proves (both I2C and CDC fetch paths, BUSY, quit, overflow):
 *  1. Shortcut 0x0006 with TagAddr 3: Mode mirrors 0x0404, NFCStatus BUSY held for the whole session
 *     (G-50) and the data-port fetch works while BUSY; the MF1 image of the FILE record is emulated (the
 *     reader activates its UID); one proto-2 record per reader AUTH attempt with the command, block, OK /
 *     NESTED flags and nt / {nr} / {ar} exactly as the reader sent and saw them (nested: nt 0); a fetch
 *     delivers whole records (RxLen = bytes, <= 256); an empty ring answers RxLen 0;
 *  2. more than 8 AUTHs in one sub-chunk: the emulator's ring dropped attempts -> the next record carries
 *     OVERFLOW (bit3); a full 16 KB record ring drops records -> OVERFLOW on the next stored one;
 *  3. CDC: a SNIFF_FETCH from RF_SRC_CDC during the session answers whole records into the CDC buffer;
 *     after the quit it is rejected (rc < 0: "/sniff off" in usb_cdc.c);
 *  4. Shortcut 0x0008 quits: Mode 0, BUSY released, the session and the arena released, the field off;
 *  5. TagAddr 0x0100 (no FILE record): the §8.1 default card (UID 01 02 03 04, key A FF..FF works);
 *  6. Shortcut 0x0005 (both ratios): tag-on capture of a synthetic exchange (REQA / ATQA / ANTICOLL /
 *     SELECT / READ) -> one record per frame equal to the air frames (dir, data,
 *     parity, CRC_OK, t_nfc within 16/fc), fetched over I2C while the capture runs; a DMA overrun restarts
 *     the meters and the decoder (the next record carries OVERFLOW, t_nfc continues from the new enable);
 *     the same for an overrun seen only in the absolute DMA positions (the DMA lapped the decoder on the
 *     env ring, then on the pause ring, no RXSTALL: §8.2 "detected from absolute positions");
 *     an idle stretch > RF_SNIFF_IDLE_RESTART_MS restarts the meters; Shortcut 0x0007 quits;
 *     forced-deferred variant: Shortcut 0x0005 answers 0x0041, no session, BUSY released;
 *  7. MFKEY32 / other key recovery Shortcuts (0x0001..0x0004, 0x0009..0x000F) answer 0x0041 locally.
 * Variant fwtest_sniff_rearm (run.sh: -DFWTEST_SNIFF_REARM=1 -DRF_SNIFF_REARM_POS=1024, D-S6.13; the real
 * threshold 0xC0000000 is 3.2 G words away): once a ring position passes the threshold the session re-arms
 * the rings at a quiet moment (TRANS_COUNT reloaded: positions from 0 again, the meters restarted), only
 * after the open frame closed (every record before it exact), and keeps running.
 */
#ifndef FWTEST_SNIFF_REARM
#define FWTEST_SNIFF_REARM 0
#endif
#define main test_sniff14a_dec_main   /* the decoder test's scenario generator, its main unused */
#include "test_sniff14a_dec.c"
#undef main

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/i2c.h"

#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_board.h"
#include "rf_dispatch.h"
#include "rf_core1.h"
#include "rf_status.h"
#include "rf_mailbox.h"
#include "rf_log.h"
#include "rf_pers.h"
#include "rf_reader.h"
#include "rf_settings.h"
#include "rf_flash_park.h"
#include "rf_arena.h"
#include "rf_slot_img.h"
#include "nfcstatus.h"
#include "regmap.h"
#include "i2c_slave.h"
#include "sniff14a.h"
#include "sniff_rec.h"
#include "hal/rf_leds.h"
#include "hal/rf_capture.h"
#include "iso14a.h"
#include "iso14a_pcd.h"
#include "mf1_card.h"
#include "mf1_emul.h"
#include "mf1_reader.h"
#include "air14a.h"
#include "rf_stats.h"   /* rf_sniff_dec_stats (M3-S7c /stats) */

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

/* ---------------------------------------------------------------- clock / core hooks */
static uint64_t g_now = 1000u;
uint32_t time_us_32(void) { return (uint32_t)g_now; }
uint64_t time_us_64(void) { return g_now; }
void busy_wait_us_32(uint32_t us) { g_now += us; }
bool rf_dispatch_host_alarm_armed(void) { return false; }
void rf_dispatch_host_wfe(void) {}
void rf_core1_host_wfe(void) {}
void rf_core1_host_feed(void) {}
volatile bool rf_core1_host_stop;
void rf_flash_park_set_service(void (*svc)(void)) { (void)svc; }

/* exact clk_sys of the fake clock (13.56 MHz x ratio) */
static uint64_t now_cyc(void) { return g_now * (uint64_t)CPF * 1356u / 100u; }

/* ---------------------------------------------------------------- RF layer */
static bool g_field;
static uint32_t g_thresh_calls;
#if RF2040_CARRIER_V1_0_0
static bool g_high, g_led_hold;
static uint64_t g_bias_at;
void rf_capture_polarity(bool high) { g_high = high; g_bias_at = g_now; }
bool rf_leds_reader_hold(bool on) { g_led_hold = on; return true; }
#endif
void rf_reader_defer_probes(bool defer) { (void)defer; }
void rf_reader_set_cancel(bool (*cancel)(void)) { (void)cancel; }
rf_status_t rf_reader_field(rf_rd_proto_t p, bool on) { (void)p; g_field = on; return RF_OK; }
rf_status_t rf_reader_xfer(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    (void)j;
    memset(o, 0, sizeof *o);
    o->st = RF_NORESP;
    return RF_NORESP;
}
void rf_field_off(void) { g_field = false; }
void rf_load_off(void) {}
uint32_t rf_thresh_apply(uint16_t duty)
{
    (void)duty;
    g_thresh_calls++;
    g_now += 137u;   /* setup time must not move the first meter's timestamp origin */
    return 137u;
}
void rf_leds_set_speed(uint8_t percent) { (void)percent; }
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
    (void)effect; (void)r; (void)g; (void)b;
}
void rf_leds_selftest_start(void) {}
void rf_leds_brightness(uint8_t level) { (void)level; }
bool rf_leds_step(uint32_t now_us) { (void)now_us; return false; }

/* ---------------------------------------------------------------- capture HAL ("DMA" model) */
static struct {
    uint32_t *env_ring, *pw_ring;
    uint32_t env_words, pw_words;
    bool env_armed, pw_armed, pw_claimed, running;
    uint32_t env_pos, pw_pos;
    uint64_t en_cyc, en_us;
    uint64_t en_cyc0;       /* the session's first enable */
    uint64_t en_us0;        /* ... its time base (= the session's start: t_nfc 0) */
    const ev_t *env, *pw;   /* the capture of the current enable (NULL: silence) */
    uint32_t nenv, npw, ei, pi;
    bool stage;             /* the staged capture (g_env / g_pw) starts at the next enable */
    bool force_ovr;         /* rf_capture_env_overrun reports once */
    uint32_t lap_env, lap_pw;   /* the next position read jumps by this many words, nothing written, no
                                 * RXSTALL: the DMA lapped the decoder (an overrun seen only in positions) */
    unsigned starts, gap_bad, ring_bad;   /* ring_bad: a ring that is not its whole arena member */
    uint32_t pos_us;        /* fake CPU time per poll, charged after its pause position read (both positions
                             * are read at the instant the session sampled as "now": no hidden margin) */
    /* review fix (finding 9): the meters' push latency (a word reaches its ring this long after its event
     * time) and the enable's offset after the microsecond the session samples as its time base (the
     * enable happens inside a microsecond, time_us_64 floors) -- together inside RF_SNIFF_NOW_MARGIN_US */
    uint64_t lat_env_cyc, lat_pw_cyc, en_off_cyc;
    /* a capture of its own for the next enable (wins over stage), optionally with no env word at all */
    const ev_t *alt_env, *alt_pw;
    uint32_t alt_nenv, alt_npw;
    bool stage_alt, alt_pw_only;
    /* review fix (finding 7): a DMA lap seen only by the post-poll check. post_lap 1 = armed for the next
     * enable; 2 = that enable ran: the next pause position read lets the air run on (the CPU was away) until
     * post_b env words are in the ring (that poll saw none of them: its env position was read before); 3 =
     * the next env read (the following poll's pre-read, the decoder at 0) is P1; 4 = the env read after it
     * (that poll's post-read: the decoder consumed up to RF_SNIFF_POLL_WORDS words in between) jumps to 48
     * words past "ring - RF_SNIFF_OVR_MARGIN" from 0: only the post-poll check sees the overwritten words
     * (the next poll's pre-check measures from the decoder's new position, > 48 words on); 5 = done */
    unsigned post_lap;
    uint32_t post_b, post_p1, post_d, post_base;
    uint32_t last_env_ret, env_same;   /* the last env position returned, how many reads in a row it repeated */
} H;

static void pump(void)
{
    if (!H.running || now_cyc() < H.en_cyc) return;
    const uint64_t t = now_cyc() - H.en_cyc;
    while (H.env && H.ei < H.nenv && H.env[H.ei].t + H.lat_env_cyc <= t) {
        H.env_ring[H.env_pos & (H.env_words - 1u)] = H.env[H.ei].w;
        H.env_pos++;
        H.ei++;
    }
    while (H.pw && H.pi < H.npw && H.pw[H.pi].t + H.lat_pw_cyc <= t) {
        H.pw_ring[H.pw_pos & (H.pw_words - 1u)] = H.pw[H.pi].w;
        H.pw_pos++;
        H.pi++;
    }
}
bool rf_capture_env_ring_start(uint32_t *ring, uint32_t log2, uint32_t gap_cyc)
{
    if (gap_cyc != 4u * CPF) H.gap_bad++;
    if (ring != rf_arena.sniff.ring || (1u << log2) != sizeof rf_arena.sniff.ring) H.ring_bad++;
    H.env_ring = ring;
    H.env_words = (1u << log2) / 4u;
    H.env_pos = 0u;
    H.env_armed = true;
    return ((uintptr_t)ring & ((1u << log2) - 1u)) == 0u;   /* a DMA write ring must be aligned */
}
uint32_t rf_capture_env_ring_pos(void)
{
    pump();
    if (H.running && H.lap_env != 0u) {
        H.env_pos += H.lap_env;
        H.lap_env = 0u;
    }
    if (H.running && H.post_lap == 3u) {
        H.post_p1 = H.env_pos;   /* the pre-read: the decoder is at post_base (caught up before the jump) */
        H.post_d = H.post_base + RF_ARENA_SNIFF_RING_WORDS - RF_SNIFF_OVR_MARGIN + 48u - H.post_p1;
        H.post_lap = 4u;
    } else if (H.running && H.post_lap == 4u) {
        H.env_pos += H.post_d;   /* the DMA wrote this many words while the decoder ran */
        H.post_lap = 5u;
    }
    const uint32_t r = H.env_armed ? H.env_pos : 0u;
    H.env_same = r == H.last_env_ret ? H.env_same + 1u : 0u;
    H.last_env_ret = r;
    return r;
}
void rf_capture_env_ring_stop(void) { H.env_armed = false; H.running = false; }
bool rf_capture_pause_ring_start(uint32_t *ring, uint32_t log2)
{
    if (ring != rf_arena.sniff.pw || (1u << log2) != sizeof rf_arena.sniff.pw) H.ring_bad++;
    H.pw_ring = ring;
    H.pw_words = (1u << log2) / 4u;
    H.pw_pos = 0u;
    H.pw_armed = true;
    H.pw_claimed = true;
    return ((uintptr_t)ring & ((1u << log2) - 1u)) == 0u;
}
uint32_t rf_capture_pause_ring_pos(void)
{
    if (H.running && H.post_lap == 2u && H.env && H.post_b != 0u && H.post_b <= H.nenv && H.env_same >= 4u &&
        H.pw_pos == 0u) {
        /* only once the decoder is caught up: the env position repeated over the last 5 reads (> the "now"
         * margin of fake time, every word older than "now": consumed) and no pause word yet, so this poll
         * consumes nothing and the next env read is the next poll's pre-read */
        H.post_base = H.env_pos;
        /* the CPU was away: the air ran on until post_b env words are in the ring */
        const uint64_t x = H.en_cyc + H.env[H.post_b - 1u].t + H.lat_env_cyc;
        const uint64_t cpu = (uint64_t)CPF * 1356u;
        const uint64_t g = (x * 100u + cpu - 1u) / cpu;
        if (g > g_now) g_now = g;
        H.post_lap = 3u;
    }
    pump();
    g_now += H.pos_us;   /* the poll's CPU time, after both positions were read at the same instant */
    if (H.running && H.lap_pw != 0u) {
        H.pw_pos += H.lap_pw;
        H.lap_pw = 0u;
    }
    return H.pw_armed ? H.pw_pos : 0u;
}
void rf_capture_pause_ring_stop(void) { H.pw_armed = false; H.running = false; }
void rf_capture_pause_ring_release(void) { rf_capture_pause_ring_stop(); H.pw_claimed = false; }
bool rf_sniff_meters_start(void)
{
    if (!H.env_armed || !H.pw_armed) return false;
    H.running = true;
    H.starts++;
    H.env_same = 0u;
    H.en_cyc = now_cyc() + H.en_off_cyc;   /* the enable, inside the microsecond the session samples */
    H.en_us = g_now;
    if (H.starts == 1u) { H.en_cyc0 = H.en_cyc; H.en_us0 = H.en_us; }
    H.ei = H.pi = 0u;
    if (H.stage_alt) {
        H.env = H.alt_pw_only ? (const ev_t *)0 : H.alt_env;
        H.nenv = H.alt_pw_only ? 0u : H.alt_nenv;
        H.pw = H.alt_pw; H.npw = H.alt_npw;
        H.stage_alt = false;
        if (H.post_lap == 1u) H.post_lap = 2u;
    } else if (H.stage) {
        H.env = g_env; H.nenv = g_nenv;
        H.pw = g_pw; H.npw = g_npw;
        H.stage = false;
    } else {
        H.env = H.pw = (const ev_t *)0;
        H.nenv = H.npw = 0u;
    }
    return true;
}
bool rf_capture_env_overrun(void)
{
    const bool o = H.force_ovr;
    H.force_ovr = false;
    return o;
}
bool rf_capture_pause_overrun(void) { return false; }

/* ---------------------------------------------------------------- personality runtime (MF1 on the air) */
static air14a_t g_air;
static mf1_card_t g_card;
static mf1_emul_t g_emul;
static bool g_pers_mf1;
static unsigned g_pers_starts, g_pers_stops;
static uint64_t g_pers_start_us;   /* the last rf_pers_start (tag-off: = the session's start, t_nfc 0) */

static rf_status_t air_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    (void)ctx;
    g_now += 300u;
    return air14a_xfer(&g_air, tx, rx);
}
static iso14a_pcd_t g_pcd = { air_xfer, (void *)0 };

rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    rf_img_info_t info;
    g_pers_mf1 = false;
    if (d == (const rf_pers_desc_t *)0 || d->kind != RF_PERS_MF1 ||
        rf_img_mf1(img, len, d->tag_type, &info) != RF_IMG_OK)
        return RF_PARAM;
    if (!mf1_card_default(&g_card, MF1_TYPE_1K, info.uid, info.uid_len)) return RF_PARAM;
    memcpy(g_card.blocks, img, (size_t)64u * MF1_BLOCK_SIZE);
    g_card.atqa[0] = info.atqa[0];
    g_card.atqa[1] = info.atqa[1];
    g_card.sak = info.sak;
    mf1_emul_init(&g_emul, &g_card, 0xC0FFEEu + g_pers_starts);
    air14a_cfg_t c;
    memset(&c, 0, sizeof c);
    c.edge_phase_nfc = -1.0;
    c.gap_rand_nfc = 3000;
    air14a_init(&g_air, &c);
    iso14a_picc_cfg_t cfg;
    mf1_emul_picc_cfg(&g_emul, &cfg);
    if (air14a_add_tag(&g_air, &cfg, 0, 0x1000u) == (air14a_tag_t *)0) return RF_PARAM;
    air14a_field_reset(&g_air);
    g_pers_mf1 = true;
    g_pers_starts++;
    g_pers_start_us = g_now;
    return RF_OK;
}

/* the scripted reader: one entry per AUTH attempt */
typedef struct {
    uint8_t block, keytype;   /* MF1_KEY_A / MF1_KEY_B */
    uint8_t key[6];
    bool reactivate;          /* activate (REQA..SELECT) first; false: nested on the current session */
} auth_step_t;
typedef struct {
    auth_step_t s;
    bool ok, nested;
    uint32_t nt, nr_enc, ar_enc;
    uint8_t uid[10], uid_len;
    uint64_t at_us, drain_us;   /* fake time of the attempt's end, of the rf_pers_run sub-chunk's end */
} auth_done_t;
#define SCRIPT_MAX 1024
static auth_step_t g_script[SCRIPT_MAX];
static unsigned g_script_n, g_script_i, g_per_run = 2u;
static auth_done_t g_done[SCRIPT_MAX];
static unsigned g_done_n;
static mf1_reader_t g_rd;
static iso14a_card_t g_cur;

static void script_add(uint8_t block, uint8_t keytype, const uint8_t *key, bool react)
{
    auth_step_t *s = &g_script[g_script_n++];
    s->block = block;
    s->keytype = keytype;
    memcpy(s->key, key, 6);
    s->reactivate = react;
}

rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc)
{
    if (acc) acc->chunks++;
    if (!g_pers_mf1) return RF_PARAM;
    const unsigned d0 = g_done_n;
    for (unsigned k = 0; k < g_per_run && g_script_i < g_script_n; k++) {
        const auth_step_t *s = &g_script[g_script_i++];
        auth_done_t *d = &g_done[g_done_n++];
        memset(d, 0, sizeof *d);
        d->s = *s;
        if (s->reactivate) {
            air14a_field_reset(&g_air);
            CHECK(iso14a_pcd_activate(&g_pcd, false, &g_cur) == RF_OK, "reader activation");
            mf1_reader_init(&g_rd, &g_pcd, &g_cur);
        }
        memcpy(d->uid, g_cur.uid, sizeof d->uid);
        d->uid_len = g_cur.uid_len;
        const rf_status_t st = mf1_reader_auth(&g_rd, s->block, s->keytype, s->key);
        d->ok = st == RF_OK;
        d->nested = g_rd.last.nested;
        d->nt = g_rd.last.nt;
        d->nr_enc = g_rd.last.nr_enc;
        d->ar_enc = g_rd.last.ar_enc;
        d->at_us = g_now;
    }
    g_now += chunk_us;
    for (unsigned i = d0; i < g_done_n; i++) g_done[i].drain_us = g_now;   /* sniff14a.c drains right after */
    return RF_OK;
}
void rf_pers_stop(void) { if (g_pers_mf1) g_pers_stops++; g_pers_mf1 = false; }
rf_status_t rf_pers_resume(void) { return RF_OK; }
uint32_t rf_pers_export(uint8_t *img, uint32_t max) { (void)img; (void)max; return 0u; }
rf_pers_kind_t rf_pers_loaded(void) { return g_pers_mf1 ? RF_PERS_MF1 : RF_PERS_NONE; }
bool rf_pers_running(void) { return g_pers_mf1; }
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { (void)cancel; }
bool rf_pers_mf1_take_auth(void *out_rec, uint32_t *lost)   /* as rf_pers.c */
{
    if (lost) *lost = 0u;
    if (!g_pers_mf1 || out_rec == (void *)0) return false;
    const uint32_t n = g_emul.log_wr - g_emul.log_rd;
    if (lost && n > MF1_EMUL_AUTH_LOG) *lost = n - MF1_EMUL_AUTH_LOG;
    return mf1_emul_take_auth(&g_emul, (mf1_auth_rec_t *)out_rec);
}

/* ---------------------------------------------------------------- hooks of the other slices */
static const uint8_t g_file_uid[4] = { 0xA1u, 0xB2u, 0xC3u, 0xD4u };
static const uint8_t g_key_ff[6] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
static const uint8_t g_key_file_b[6] = { 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u };
static unsigned g_file_reads;
bool rf_hook_file_read(const rf_pers_desc_t *d, uint32_t tag_addr, uint8_t *dst, uint32_t len)
{
    g_file_reads++;
    CHECK(d != (const rf_pers_desc_t *)0 && d->kind == RF_PERS_MF1 && d->tag_type == 0x04u,
          "file read for FILE MF1 4B1K (Mode 0x0404)");
    if (tag_addr != 3u || len < 1024u) return false;
    mf1_card_t c;
    CHECK(mf1_card_default(&c, MF1_TYPE_1K, g_file_uid, 4u), "file card");
    for (uint32_t s = 0; s < 16u; s++) memcpy(c.blocks[s * 4u + 3u] + 10, g_key_file_b, 6);   /* key B */
    memset(dst, 0xFF, len);
    memcpy(dst, c.blocks, 1024u);
    return true;
}
bool rf_hook_slot_read(uint32_t tag_addr, uint8_t *dst, uint32_t len, bool *torn)
{
    (void)tag_addr; memset(dst, 0, len); *torn = false;
    return true;
}
int32_t rf_hook_flash_op(const rf_req_t *rq, uint16_t *nfc_status)
{
    (void)rq; *nfc_status = RM_ST_DONE;
    return (int32_t)RF_RC_OK;
}
bool rf_hook_flash_allowed(uint32_t now_ms) { (void)now_ms; return true; }
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    (void)j; *nfc_status = RM_ST_NOTEXEC; *rx_len = 0u;
    return (int32_t)RF_RC_OK;
}
const void *rf_hook_pn532_be(void **ctx) { *ctx = (void *)0; return (const void *)0; }
void rf_hook_core1_park_init(void) {}
bool rf_hook_settings_read(void *out) { (void)out; return false; }
void rf_hook_host_init(const void *settings) { (void)settings; }
void rf_hook_host_poll(uint32_t now_us) { (void)now_us; }
static rf_rsp_t g_cdc_rsp;
static unsigned g_cdc_rsps;
bool rf_hook_host_rsp(const rf_rsp_t *rs)   /* core1 routes RF_SRC_UART / RF_SRC_CDC here (host_link) */
{
    if (rs->src != (uint8_t)RF_SRC_CDC) return true;
    g_cdc_rsp = *rs;
    g_cdc_rsps++;
    return true;
}
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { (void)rs; return true; }
uint32_t rf_hook_stats_c0(void *dst, uint32_t max) { (void)dst; (void)max; return 0u; }   /* M3-S7c /stats (rf_stats_c0.c in the app) */
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n) { (void)b; return n; }
bool rf_hook_log_sink_on(void) { return true; }
void host_link_i2c_note(void) {}
void rf_hook_usb_init(void) {}
void rf_hook_usb_task(void) {}

/* ---------------------------------------------------------------- harness */
static void tick(unsigned ms)
{
    for (unsigned i = 0; i < ms; i++) {
        (void)rf_dispatch_iter();
        rf_core1_tick();
        (void)rf_core1_step((uint32_t)g_now);
        g_now += 1000u;
    }
}

static void power_on(void)
{
    rf_board_select(RF_BOARD_PICO, RF_BOARD_SRC_FORCED);
    mi2c_reset(339000000u);
    mi2c_cfg_isr_mode(MI2C_LAZY);
    memset(&H, 0, sizeof H);
    H.pos_us = 10u;
    /* push latency: pause words 6 us, env words 1 us; the enable 0.9 us into the microsecond the session
     * samples: 6.9 us, the most RF_SNIFF_NOW_MARGIN_US (8 us) is sized to absorb (the program's own pause
     * latency is ~17 ticks; the rest stands for DMA / bus delays). Below ~5 us the decoder's own slack (the
     * 2 us gate_pre before an env START, the EOF silence) hides a missing margin; at 6 us a pause word still
     * in flight lets a pause-end START through as a card edge without it (mutant MP) */
    H.lat_pw_cyc = (uint64_t)60u * CPF * 1356u / 1000u;
    H.lat_env_cyc = (uint64_t)10u * CPF * 1356u / 1000u;
    H.en_off_cyc = (uint64_t)9u * CPF * 1356u / 1000u;
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    rf_core1_boot_args.settings = (const rf_settings_t *)0;
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_hook_core1_park_init();
    rf_core1_init();
    tick(5u);
}

static unsigned bus_w(uint16_t reg, const uint8_t *d, unsigned n)
{
    mi2c_q_reg_write(reg, d, n);
    return mi2c_run();
}
static void bw16(uint16_t reg, uint16_t v)
{
    const uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    CHECK(bus_w(reg, b, 2u) == 0u, "write %04x", reg);
}
static void bw8(uint16_t reg, uint8_t v) { CHECK(bus_w(reg, &v, 1u) == 0u, "write %04x", reg); }
static void br(uint16_t reg, uint8_t *d, unsigned n)
{
    mi2c_q_reg_read(reg, d, n);
    CHECK(mi2c_run() == 0u, "read %04x", reg);
}
static uint16_t br16(uint16_t reg)
{
    uint8_t b[2] = { 0xEEu, 0xEEu };
    br(reg, b, 2u);
    return (uint16_t)(b[0] | (b[1] << 8));
}

/* ---- fetched records ---- */
typedef struct { rf_sniff_rec_t h; uint8_t data[300], par[40]; } frec_t;
static frec_t g_rec[4096];
static unsigned g_nrec;
static unsigned g_fetches, g_fetch_bytes_max;

static unsigned parse_into(const uint8_t *b, uint32_t n)
{
    uint32_t o = 0u;
    unsigned k = 0u;
    while (o < n) {
        rf_sniff_rec_t h;
        const uint8_t *d, *p;
        const uint32_t l = rf_sniff_rec_parse(b + o, n - o, &h, &d, &p);
        CHECK(l != 0u, "fetch holds whole records only (offset %u of %u)", o, n);
        if (l == 0u) break;
        if (g_nrec < sizeof g_rec / sizeof g_rec[0]) {
            frec_t *r = &g_rec[g_nrec++];
            memset(r, 0, sizeof *r);
            r->h = h;
            const uint32_t nb = (h.nbits + 7u) / 8u;
            memcpy(r->data, d, nb);
            memcpy(r->par, p, (nb + 7u) / 8u);
        }
        o += l;
        k++;
    }
    return k;
}

/* one I2C fetch: data-port byte 0x00 (Mode 0x0404, session active) -> RxLen -> read; returns RxLen */
static uint16_t fetch_i2c(void)
{
    bw8(RM_A_DATA, 0x00u);
    tick(3u);
    const uint16_t rl = br16(RM_A_RXLEN);
    CHECK(rl <= RM_DATA_MAX, "RxLen %u <= 256", rl);
    if (rl != 0u && rl <= RM_DATA_MAX) {
        uint8_t b[RM_DATA_MAX];
        br(RM_A_DATA, b, rl);
        (void)parse_into(b, rl);
        g_fetches++;
        if (rl > g_fetch_bytes_max) g_fetch_bytes_max = rl;
    }
    return rl;
}
static void fetch_all(void)
{
    for (unsigned i = 0; i < 2000u && fetch_i2c() != 0u; i++) {}
}

static bool busy(void) { return (br16(RM_A_NFCSTATUS) & RM_ST_BUSY) != 0u; }

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

static void script_reset(void) { g_script_n = g_script_i = g_done_n = 0u; g_per_run = 2u; }

/* The session's time base for an enable us after the start, as sniff14a.c defines it: clk_sys from
 * microseconds with a Q16 constant (exact at ratio 25; 135.6 rounded DOWN at ratio 10, 0.07 ppm, so the
 * converted time never runs ahead of the meters), then 1/fc. An exact us * 13.56 drifts from it by 23..34/fc
 * after the 25..40 s of fake time these tests reach at ratio 10. */
static uint32_t us_to_nfc(uint64_t us)
{
    const uint64_t q16 = ((uint64_t)CPF * 1356u * 65536u) / 100u;
    return (uint32_t)(((us * q16) >> 16) / CPF);
}

/* records g_rec[from..] vs the reader's view g_done[0..n) */
static void check_auths(unsigned from, unsigned n, const char *what)
{
    CHECK(g_nrec - from == n, "%s: %u AUTH records for %u attempts", what, g_nrec - from, n);
    for (unsigned i = 0; i < n && from + i < g_nrec; i++) {
        const frec_t *r = &g_rec[from + i];
        const auth_done_t *d = &g_done[i];
        CHECK(r->h.proto == RF_SNIFF_PROTO_MF1_AUTH && r->h.nbits == 120u, "%s %u: proto 2, 120 bits", what, i);
        CHECK(r->data[0] == (d->s.keytype == MF1_KEY_B ? 0x61u : 0x60u) && r->data[1] == d->s.block,
              "%s %u: command %02x block %u", what, i, r->data[0], r->data[1]);
        const uint8_t fl = (uint8_t)((d->ok ? RF_SNIFF_AUTH_OK : 0u) | (d->nested ? RF_SNIFF_AUTH_NESTED : 0u));
        CHECK(r->data[2] == fl, "%s %u: auth flags %02x want %02x", what, i, r->data[2], fl);
        CHECK(be32(r->data + 3) == (d->nested ? 0u : d->nt), "%s %u: nt %08x want %08x", what, i,
              be32(r->data + 3), d->nested ? 0u : d->nt);
        CHECK(be32(r->data + 7) == d->nr_enc && be32(r->data + 11) == d->ar_enc,
              "%s %u: {nr}{ar} %08x %08x want %08x %08x", what, i, be32(r->data + 7), be32(r->data + 11),
              d->nr_enc, d->ar_enc);
        CHECK((r->h.flags & (uint8_t)~RF_SNIFF_F_OVERFLOW) == 0u, "%s %u: flags %02x", what, i, r->h.flags);
        /* review fix (finding 6): D-S6.5 t_nfc = the drain time since the session start (1/fc): the end of
         * the rf_pers_run sub-chunk the attempt ran in, never before the attempt, at most a sub-chunk later */
        const uint32_t t_at = us_to_nfc(d->at_us - g_pers_start_us), t_dr = us_to_nfc(d->drain_us - g_pers_start_us);
        CHECK(r->h.t_nfc == t_dr && r->h.t_nfc >= t_at && t_at > 0u &&
                  r->h.t_nfc - t_at <= us_to_nfc((uint64_t)RF_SNIFF_TAGOFF_SUB_US + 10000u),
              "%s %u: t_nfc %u = the drain time %u (attempt at %u/fc since the start)", what, i, r->h.t_nfc, t_dr,
              t_at);
        if (i > 0u)
            CHECK(r->h.t_nfc >= g_rec[from + i - 1u].h.t_nfc, "%s %u: t_nfc in order", what, i);
    }
}

static void start_sniff(uint16_t code, uint16_t tag_addr)
{
    bw16(RM_A_TAGADDR, tag_addr);
    bw16(RM_A_SHORTCUT, code);
    tick(3u);
}

/* ---------------------------------------------------------------- 1-5: tag-off */
static void test_tagoff(void)
{
    power_on();
    script_reset();
    g_nrec = 0u;
    const unsigned ps0 = g_pers_starts, fr0 = g_file_reads;
    const rf_sniff_stats_t st0 = *rf_sniff_stats();
    /* AUTH A blk 4 (ok), AUTH B blk 8 with the file's key B (ok), nested AUTH A blk 12 (ok), AUTH A blk 1
     * with a wrong key (fails), AUTH B with key FF (wrong for this card) */
    const uint8_t bad[6] = { 0, 1, 2, 3, 4, 5 };
    script_add(4u, MF1_KEY_A, g_key_ff, true);
    script_add(8u, MF1_KEY_B, g_key_file_b, true);
    script_add(12u, MF1_KEY_A, g_key_ff, false);
    script_add(1u, MF1_KEY_A, bad, true);
    script_add(2u, MF1_KEY_B, g_key_ff, true);
    start_sniff(RM_SC_TAGOFFSNIFF, 3u);
    CHECK(br16(RM_A_MODE) == RM_MODE_SNIFF, "Mode mirrors 0x0404");
    CHECK(rf_sniff_active() && g_pers_starts == ps0 + 1u && g_file_reads == fr0 + 1u, "tag-off session runs");
    CHECK(rf_sniff_stats()->default_card == st0.default_card, "the FILE record's image, not the default card");
    CHECK(busy(), "BUSY held during the sniff (G-50)");
    tick(60u);
    CHECK(g_script_i == g_script_n, "script ran (%u of %u)", g_script_i, g_script_n);
    CHECK(g_done_n >= 1u && g_done[0].uid_len == 4u && memcmp(g_done[0].uid, g_file_uid, 4) == 0,
          "the reader sees the FILE image's UID");
    CHECK(g_done_n == 5u && g_done[0].ok && g_done[1].ok && g_done[2].ok && g_done[2].nested &&
          !g_done[3].ok && !g_done[4].ok, "reader outcomes (ok ok nested-ok fail fail)");
    CHECK(busy(), "BUSY still held");
    fetch_all();
    CHECK(busy(), "BUSY held across the fetches");
    check_auths(0u, g_done_n, "tag-off");
    CHECK(fetch_i2c() == 0u, "empty ring: RxLen 0");

    /* 2a: 12 AUTHs inside one sub-chunk: the emulator's 8-entry ring drops 4 -> OVERFLOW on the next */
    script_reset();
    g_per_run = 12u;
    for (unsigned i = 0; i < 12u; i++) script_add((uint8_t)(4u + (i & 3u)), MF1_KEY_A, g_key_ff, true);
    const unsigned n0 = g_nrec;
    tick(30u);
    fetch_all();
    CHECK(g_nrec - n0 == 8u, "8 of 12 AUTHs kept by the emulator ring (%u)", g_nrec - n0);
    CHECK(g_nrec > n0 && (g_rec[n0].h.flags & RF_SNIFF_F_OVERFLOW) != 0u, "lost AUTHs -> OVERFLOW (bit3)");
    for (unsigned i = n0 + 1u; i < g_nrec; i++)
        CHECK((g_rec[i].h.flags & RF_SNIFF_F_OVERFLOW) == 0u, "later records: no OVERFLOW");
    CHECK(rf_sniff_stats()->auth_lost >= st0.auth_lost + 4u, "auth_lost counted");

    /* 3: CDC fetch during the session */
    script_reset();
    script_add(4u, MF1_KEY_A, g_key_ff, true);
    tick(20u);
    static uint8_t cbuf[256];
    rf_req_t rq;
    memset(&rq, 0, sizeof rq);
    rq.op = (uint8_t)RF_OP_SNIFF_FETCH;
    rq.src = (uint8_t)RF_SRC_CDC;
    rq.seq = rf_mb_next_seq(RF_SRC_CDC);
    rq.a[0] = sizeof cbuf;
    rq.p = cbuf;
    const unsigned c0 = g_cdc_rsps;
    CHECK(rf_mb_req_push(RF_LANE_REQ, &rq), "CDC fetch posted");
    tick(5u);
    CHECK(g_cdc_rsps == c0 + 1u && g_cdc_rsp.op == (uint8_t)RF_OP_SNIFF_FETCH && g_cdc_rsp.rc >= 0 &&
          g_cdc_rsp.rx_len == 8u + 15u + 2u, "CDC fetch: one AUTH record (%u B, rc %d)", g_cdc_rsp.rx_len,
          (int)g_cdc_rsp.rc);
    const unsigned nc = g_nrec;
    CHECK(parse_into(cbuf, g_cdc_rsp.rx_len) == 1u && g_rec[nc].h.proto == RF_SNIFF_PROTO_MF1_AUTH &&
          g_rec[nc].data[0] == 0x60u && g_rec[nc].data[1] == 4u, "CDC record = the AUTH");

    /* 2b: a full 16 KB ring: records dropped, OVERFLOW on the next stored one after a fetch */
    script_reset();
    g_per_run = 8u;
    const unsigned many = 700u;   /* 700 x 25 B > 16384 */
    for (unsigned i = 0; i < many; i++) script_add(4u, MF1_KEY_A, g_key_ff, true);
    for (unsigned i = 0; i < 400u && g_script_i < g_script_n; i++) tick(10u);
    CHECK(g_script_i == g_script_n, "700 AUTHs ran");
    rf_status_slot_t sl;
    rf_status_get(&sl);
    const unsigned n1 = g_nrec;
    fetch_all();
    const unsigned kept = g_nrec - n1;
    CHECK(kept == 16384u / 25u, "a full ring keeps %u records (%u)", 16384u / 25u, kept);
    CHECK(g_fetch_bytes_max <= RM_DATA_MAX && g_fetches > 50u, "fetches <= 256 B (%u fetches)", g_fetches);
    script_reset();
    script_add(5u, MF1_KEY_A, g_key_ff, true);
    tick(20u);
    const unsigned n2 = g_nrec;
    fetch_all();
    CHECK(g_nrec == n2 + 1u && (g_rec[n2].h.flags & RF_SNIFF_F_OVERFLOW) != 0u,
          "after a full ring the next stored record carries OVERFLOW");

    /* 4: quit 0x0008 */
    const unsigned stops0 = g_pers_stops;
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF_Q);
    tick(5u);
    CHECK(br16(RM_A_MODE) == 0u, "quit: Mode 0");
    CHECK(!busy(), "quit: BUSY released");
    CHECK(!rf_sniff_active() && g_pers_stops == stops0 + 1u && rf_arena_owner() == RF_ARENA_FREE && !g_field,
          "quit: session, personality and arena released, field off");
    rq.seq = rf_mb_next_seq(RF_SRC_CDC);
    CHECK(rf_mb_req_push(RF_LANE_REQ, &rq), "CDC fetch posted after the quit");
    tick(5u);
    CHECK(g_cdc_rsp.seq == rq.seq && g_cdc_rsp.rc < 0, "CDC fetch without a session: rejected (/sniff off)");

    /* 5: no FILE record -> default card */
    script_reset();
    script_add(0u, MF1_KEY_A, g_key_ff, true);
    script_add(7u, MF1_KEY_B, g_key_ff, true);
    g_nrec = 0u;
    const unsigned dc0 = rf_sniff_stats()->default_card;
    start_sniff(RM_SC_TAGOFFSNIFF, 0x0100u);
    CHECK(rf_sniff_active() && rf_sniff_stats()->default_card == dc0 + 1u, "missing record: default card");
    tick(30u);
    static const uint8_t def_uid[4] = { 1, 2, 3, 4 };
    CHECK(g_done_n == 2u && g_done[0].uid_len == 4u && memcmp(g_done[0].uid, def_uid, 4) == 0 && g_done[0].ok &&
          g_done[1].ok, "default card: UID 01 02 03 04, keys A and B FF..FF");
    fetch_all();
    check_auths(0u, g_done_n, "default card");
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF_Q);
    tick(5u);
    CHECK(!busy() && !rf_sniff_active(), "quit");
}

/* ---------------------------------------------------------------- 6: tag-on */
static const uint8_t UIDX[5] = { 0x5Au, 0x11u, 0x22u, 0x33u, 0x5Au ^ 0x11u ^ 0x22u ^ 0x33u };


/* a reader/card dialogue from t (clk_sys since the enable); returns the end */
static uint64_t dialogue(uint64_t t, unsigned reads)
{
    const uint8_t reqa = 0x26u, atqa[2] = { 0x04u, 0x00u };
    uint64_t lp = reader_frame(t, &reqa, 7, 30);
    t = card_frame(lp + FC(1236), atqa, 16, 8, -1, 1, 0, 7) + FC(2000);
    const uint8_t ac[2] = { 0x93u, 0x20u };
    lp = reader_frame(t, ac, 16, 32);
    t = card_frame(lp + FC(1236), UIDX, 40, 8, -1, 1, 0, 8) + FC(2000);
    uint8_t sel[9] = { 0x93u, 0x70u };
    memcpy(sel + 2, UIDX, 5);
    uint16_t c = crc_a(sel, 7);
    sel[7] = (uint8_t)c; sel[8] = (uint8_t)(c >> 8);
    lp = reader_frame(t, sel, 72, 34);
    uint8_t sak[3] = { 0x08u };
    c = crc_a(sak, 1);
    sak[1] = (uint8_t)c; sak[2] = (uint8_t)(c >> 8);
    t = card_frame(lp + FC(1172), sak, 24, 8, -1, 1, 0, 9) + FC(2500);
    for (unsigned i = 0; i < reads; i++) {
        uint8_t r[4] = { 0x30u, (uint8_t)i };
        c = crc_a(r, 2);
        r[2] = (uint8_t)c; r[3] = (uint8_t)(c >> 8);
        lp = reader_frame(t, r, 32, 28 + i % 13);
        uint8_t d[18];
        for (unsigned k = 0; k < 16u; k++) d[k] = (uint8_t)(i * 16u + k);
        c = crc_a(d, 16);
        d[16] = (uint8_t)c; d[17] = (uint8_t)(c >> 8);
        t = card_frame(lp + FC(1172 + 64), d, 144, 8, -1, 1, 0, 10 + i) + FC(1500);
    }
    return t;
}

static unsigned match_from(unsigned from, uint32_t off_nfc, const char *what)
{
    unsigned bad = 0u;
    CHECK(g_nrec - from == g_nexp, "%s: %u records for %u frames", what, g_nrec - from, g_nexp);
    for (unsigned k = 0; k < g_nexp && from + k < g_nrec; k++) {
        got_t g;
        memcpy(&g.h, &g_rec[from + k].h, sizeof g.h);
        memcpy(g.data, g_rec[from + k].data, sizeof g.data);
        memcpy(g.par, g_rec[from + k].par, sizeof g.par);
        g.h.t_nfc -= off_nfc;
        g.h.flags &= (uint8_t)~RF_SNIFF_F_OVERFLOW;
        if (!rec_eq(&g, &g_exp[k], 16u)) {
            if (bad++ < 3u)
                printf("  %s: record %u t %u flags %02x nbits %u vs frame sof %llu nbits %u dir %u\n", what, k,
                       g.h.t_nfc, g.h.flags, g.h.nbits, (unsigned long long)(g_exp[k].sof / CPF), g_exp[k].nbits,
                       g_exp[k].dir);
        }
    }
    CHECK(bad == 0u, "%s: every record equals its air frame (%u bad)", what, bad);
    return bad;
}

static void test_tagon(void)
{
    power_on();
    g_nrec = 0u;
    if (RF_SNIFF_TAGON_DEFERRED) {
        start_sniff(RM_SC_TAGONSNIFF, 0u);
        const uint16_t st = br16(RM_A_NFCSTATUS);
        CHECK((st & 0x00FFu) == RM_ST_UNSUPPORTED && !(st & RM_ST_BUSY), "deferred tag-on (ratio %u): 0x0041, "
              "not BUSY (NFCStatus %04x)", CPF, st);
        CHECK(!rf_sniff_active() && rf_arena_owner() == RF_ARENA_FREE && H.starts == 0u,
              "deferred tag-on: no session, no meter, no arena");
        CHECK(br16(RM_A_MODE) == 0u, "deferred tag-on: no Mode mirror (Mode %04x)", br16(RM_A_MODE));
        bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF_Q);
        tick(3u);
        /* review fix (finding 3): answered like the other unsupported Shortcuts, so whatever runs keeps
         * running: (a) reader Mode with the field on: Mode and field kept */
        bw16(RM_A_MODE, RM_MODE_READER);
        bw8(RM_A_RFON, 1u);
        tick(3u);
        CHECK(g_field && br16(RM_A_MODE) == RM_MODE_READER, "reader Mode 0x0100, field on");
        bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF);
        tick(3u);
        CHECK((br16(RM_A_NFCSTATUS) & 0x00FFu) == RM_ST_UNSUPPORTED && br16(RM_A_MODE) == RM_MODE_READER && g_field &&
              !rf_sniff_active(), "deferred tag-on in reader Mode: 0x0041, Mode %04x kept, field kept",
              br16(RM_A_MODE));
        /* (b) a tag-off sniff: session, BUSY, records and Mode 0x0404 kept */
        script_reset();
        script_add(4u, MF1_KEY_A, g_key_ff, true);
        start_sniff(RM_SC_TAGOFFSNIFF, 0x0100u);
        CHECK(rf_sniff_active() && busy(), "tag-off sniff running");
        tick(30u);
        const unsigned ps = g_pers_stops;
        bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF);
        tick(3u);
        const uint16_t st2 = br16(RM_A_NFCSTATUS);
        CHECK((st2 & 0x00FFu) == RM_ST_UNSUPPORTED && (st2 & RM_ST_BUSY) && rf_sniff_active() && g_pers_mf1 &&
              g_pers_stops == ps && br16(RM_A_MODE) == RM_MODE_SNIFF,
              "deferred tag-on during a tag-off sniff: 0x0041, the session and BUSY kept (NFCStatus %04x)", st2);
        g_nrec = 0u;
        fetch_all();
        CHECK(g_nrec == 1u && g_rec[0].h.proto == RF_SNIFF_PROTO_MF1_AUTH, "its record still fetchable (%u)", g_nrec);
        bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF_Q);
        tick(3u);
        /* (c) an MF1 emulation (FILE Mode 0x0404, TagAddr 3): kept */
        bw16(RM_A_TAGADDR, 3u);
        bw16(RM_A_MODE, 0x0404u);
        tick(3u);
        CHECK(g_pers_mf1 && !rf_sniff_active(), "MF1 emulation running");
        const unsigned ps2 = g_pers_stops;
        bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF);
        tick(3u);
        CHECK((br16(RM_A_NFCSTATUS) & 0x00FFu) == RM_ST_UNSUPPORTED && g_pers_mf1 && g_pers_stops == ps2 &&
              br16(RM_A_MODE) == 0x0404u, "deferred tag-on during an emulation: 0x0041, the emulation kept");
        bw16(RM_A_MODE, 0u);
        tick(3u);
        return;
    }
    /* the scenario of the first enable */
    reset_scn();
    (void)dialogue(FC(3000), 6);
    make_words();
    H.stage = true;
    const rf_sniff_stats_t st0 = *rf_sniff_stats();
    /* review fix (finding 9): the host had the reader field on; the passive capture switches it off */
    bw16(RM_A_MODE, RM_MODE_READER);
    bw8(RM_A_RFON, 1u);
    tick(3u);
    CHECK(g_field, "reader Mode 0x0100, field on before the sniff");
#if RF2040_CARRIER_V1_0_0
    g_high = g_led_hold = true;
#endif
    start_sniff(RM_SC_TAGONSNIFF, 0u);
#if RF2040_CARRIER_V1_0_0
    CHECK(!g_high && !g_led_hold && H.en_us >= g_bias_at + 50u, "passive meters start at the settled boot bias");
#endif
    CHECK(br16(RM_A_MODE) == RM_MODE_SNIFF && busy(), "tag-on: Mode 0x0404, BUSY held");
    CHECK(rf_sniff_active() && H.starts == 1u && H.running && H.gap_bad == 0u && H.ring_bad == 0u &&
          g_thresh_calls != 0u &&
          !g_field && rf_arena_owner() == RF_ARENA_SNIFF, "tag-on: both meters started, field off, arena held");
    const uint64_t start_us = H.en_us;
    /* fetch while the capture runs (the capture is ~ 15 ms of air) */
    for (unsigned i = 0; i < 40u; i++) {
        tick(1u);
        (void)fetch_i2c();
    }
    fetch_all();
    CHECK(H.ei == H.nenv && H.pi == H.npw, "the whole capture went through the rings");
    CHECK(busy(), "BUSY held");
    (void)match_from(0u, 0u, "tag-on");
    /* M3-S7c /stats: the decoder counters core0 copies for "/stats sdec" (rf_sniff_dec_stats) are this
     * session's decoder's: frames of both directions, env and pause words consumed */
    {
        const rf_sniff_dec_stats_t *ds = rf_sniff_dec_stats();
        CHECK(ds->r_frames >= 6u && ds->t_frames >= 6u && ds->env_words != 0u && ds->pw_words != 0u,
              "/stats sdec: r_frames %u t_frames %u env_words %u pw_words %u", (unsigned)ds->r_frames,
              (unsigned)ds->t_frames, (unsigned)ds->env_words, (unsigned)ds->pw_words);
    }

    /* overrun -> meters + decoder restart, OVERFLOW on the next record; seen as the SM's RXSTALL flag (kind
     * 0), or only in the absolute positions: the DMA lapped the decoder on the env ring (1) / the pause
     * ring (2) with no RXSTALL (§8.2 "detected from absolute positions") */
    static const char *const ovr_what[3] = { "RXSTALL", "env ring lapped", "pause ring lapped" };
    for (unsigned kind = 0; kind < 3u; kind++) {
        reset_scn();
        (void)dialogue(FC(5000), 2);
        make_words();
        H.stage = true;
        H.force_ovr = kind == 0u;
        H.lap_env = kind == 1u ? H.env_words : 0u;
        H.lap_pw = kind == 2u ? H.pw_words : 0u;
        const unsigned n1 = g_nrec, s1 = H.starts;   /* (100 ms chunks of fake time: idle restarts happened) */
        const uint32_t ov0 = rf_sniff_stats()->overruns;
        tick(1u);
        CHECK(rf_sniff_stats()->overruns == ov0 + 1u && H.starts == s1 + 1u && !H.stage && H.lap_env == 0u &&
              H.lap_pw == 0u, "overrun (%s) -> meter restart (the staged capture starts at the new enable)",
              ovr_what[kind]);
        const uint32_t off = us_to_nfc(H.en_us - start_us);
        if (kind == 2u) printf("  (enable %llu us after the start)\n", (unsigned long long)(H.en_us - start_us));
        for (unsigned i = 0; i < 40u; i++) {
            tick(1u);
            (void)fetch_i2c();
        }
        fetch_all();
        (void)match_from(n1, off, ovr_what[kind]);
        CHECK(g_nrec > n1 && (g_rec[n1].h.flags & RF_SNIFF_F_OVERFLOW) != 0u,
              "first record after the overrun (%s): OVERFLOW", ovr_what[kind]);
        for (unsigned i = n1 + 1u; i < g_nrec; i++)
            CHECK((g_rec[i].h.flags & RF_SNIFF_F_OVERFLOW) == 0u, "later: no OVERFLOW (%s)", ovr_what[kind]);
    }
    CHECK(rf_sniff_stats()->overruns == st0.overruns + 3u, "three overruns");

    /* idle: no word for RF_SNIFF_IDLE_RESTART_MS -> the meters restart (re-arm) */
    const unsigned s2 = H.starts;
    H.pos_us = 200u;   /* a quicker fake clock for the idle stretch */
    for (unsigned i = 0; i < 300u && H.starts == s2; i++) tick(10u);
    H.pos_us = 10u;
    CHECK(H.starts > s2 && rf_sniff_stats()->idle_restarts > st0.idle_restarts, "idle restart");
    CHECK(rf_sniff_active() && busy(), "the session continues after the restart");

    /* quit 0x0007 */
    bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF_Q);
    tick(5u);
    CHECK(br16(RM_A_MODE) == 0u && !busy() && !rf_sniff_active() && !H.running && !H.pw_claimed &&
          rf_arena_owner() == RF_ARENA_FREE, "quit 0x0007: Mode 0, BUSY released, meters + pause DMA channel "
          "released, arena free");
}

#if FWTEST_SNIFF_REARM
/* ---------------------------------------------------------------- 6b: re-arm (variant) */
static void test_rearm(void)
{
    power_on();
    g_nrec = 0u;
    reset_scn();
    (void)dialogue(FC(3000), 2);
    make_words();
    CHECK(g_nenv > 2u * RF_SNIFF_REARM_POS, "the capture passes the re-arm position (%u env words)", g_nenv);
    H.stage = true;
    const rf_sniff_stats_t st0 = *rf_sniff_stats();
    start_sniff(RM_SC_TAGONSNIFF, 0u);
    CHECK(rf_sniff_active() && busy() && H.starts >= 1u, "tag-on started");
    for (unsigned i = 0; i < 40u && H.starts == 1u; i++) {
        tick(1u);
        (void)fetch_i2c();
    }
    fetch_all();
    const rf_sniff_stats_t *s = rf_sniff_stats();
    CHECK(s->rearms == st0.rearms + 1u && H.starts == 2u && s->overruns == st0.overruns &&
          s->idle_restarts == st0.idle_restarts, "one re-arm after the position passed %u (rearms %u starts %u)",
          (unsigned)RF_SNIFF_REARM_POS, s->rearms - st0.rearms, H.starts);
    CHECK(H.running && H.env_pos < RF_SNIFF_REARM_POS && H.pw_pos < RF_SNIFF_REARM_POS,
          "re-armed: positions from 0 again (TRANS_COUNT reloaded)");
    CHECK(rf_sniff_active() && busy() && br16(RM_A_MODE) == RM_MODE_SNIFF, "the session continues");
    /* the re-arm waited for a quiet moment: what was recorded before it is an exact prefix of the air */
    CHECK(g_nrec >= 1u && g_nrec < g_nexp, "records before the re-arm: %u of %u frames", g_nrec, g_nexp);
    unsigned bad = 0u;
    for (unsigned k = 0; k < g_nrec && k < g_nexp; k++) {
        got_t g;
        memcpy(&g.h, &g_rec[k].h, sizeof g.h);
        memcpy(g.data, g_rec[k].data, sizeof g.data);
        memcpy(g.par, g_rec[k].par, sizeof g.par);
        if (!rec_eq(&g, &g_exp[k], 16u)) bad++;
    }
    CHECK(bad == 0u, "every record before the re-arm equals its air frame (%u bad)", bad);
    /* ... and it waited for the frame that was on the air when a position passed the threshold: every frame
     * that had started by then is recorded (a re-arm while words still flow would cut that frame) */
    uint64_t t_cross = g_nenv > RF_SNIFF_REARM_POS ? g_env[RF_SNIFF_REARM_POS].t : UINT64_MAX;
    if (g_npw > RF_SNIFF_REARM_POS && g_pw[RF_SNIFF_REARM_POS].t < t_cross) t_cross = g_pw[RF_SNIFF_REARM_POS].t;
    unsigned started = 0u;
    for (unsigned k = 0; k < g_nexp; k++) started += g_exp[k].sof <= t_cross ? 1u : 0u;
    /* ... and no frame on the air before the re-arm was cut: every frame that started more than 50 us before
     * the re-arm's enable is recorded (the re-arm waits for a poll with no word and no open frame) */
    const uint64_t t_re = H.en_cyc - H.en_cyc0, margin = 50u * (uint64_t)CPF * 1356u / 100u;
    unsigned before = 0u;
    for (unsigned k = 0; k < g_nexp; k++) before += g_exp[k].sof + margin < t_re ? 1u : 0u;
    printf("  (threshold passed at %llu clk, re-arm at %llu clk; frames started by then %u / %u, recorded %u)\n",
           (unsigned long long)t_cross, (unsigned long long)t_re, started, before, g_nrec);
    CHECK(started >= 1u && g_nrec >= started, "the frame open at the threshold completed before the re-arm "
          "(%u frames started, %u recorded)", started, g_nrec);
    CHECK(H.starts == 2u && before >= started && g_nrec >= before, "no frame cut by the re-arm (%u frames "
          "started before it, %u recorded)", before, g_nrec);
    /* no second re-arm while the positions stay below the threshold */
    for (unsigned i = 0; i < 20u; i++) tick(1u);
    CHECK(rf_sniff_stats()->rearms == st0.rearms + 1u, "no re-arm below the threshold");
    bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF_Q);
    tick(5u);
    CHECK(!busy() && !rf_sniff_active() && !H.running && rf_arena_owner() == RF_ARENA_FREE, "quit 0x0007");
}
#endif

/* ---------------------------------------------------------------- review fixes (M3-S6) */
/* finding 4: the quit Shortcuts publish DONE (§5.7 rows 0x0007 / 0x0008: Mode 0, DONE), with or without a
 * session: a host that cleared NFCStatus before the quit sees 0x0001 */
static void test_quit_done(void)
{
    power_on();
    static const uint16_t quits[2] = { RM_SC_TAGOFFSNIFF_Q, RM_SC_TAGONSNIFF_Q };
    for (unsigned i = 0; i < 2u; i++) {
        script_reset();
        start_sniff(RM_SC_TAGOFFSNIFF, 0x0100u);
        CHECK(rf_sniff_active() && busy(), "quit %04x: session running", quits[i]);
        bw16(RM_A_NFCSTATUS, 0u);
        tick(2u);
        CHECK(br16(RM_A_NFCSTATUS) == RM_ST_BUSY, "quit %04x: NFCStatus cleared, BUSY (%04x)", quits[i],
              br16(RM_A_NFCSTATUS));
        bw16(RM_A_SHORTCUT, quits[i]);
        tick(5u);
        CHECK(br16(RM_A_NFCSTATUS) == RM_ST_DONE && br16(RM_A_RXLEN) == 0u && br16(RM_A_MODE) == 0u &&
              !rf_sniff_active(), "quit %04x: DONE 0x0001, RxLen 0, Mode 0 (NFCStatus %04x)", quits[i],
              br16(RM_A_NFCSTATUS));
        /* no session: DONE all the same (S11 answers the quit unconditionally) */
        bw16(RM_A_NFCSTATUS, 0u);
        tick(2u);
        bw16(RM_A_SHORTCUT, quits[i]);
        tick(5u);
        CHECK(br16(RM_A_NFCSTATUS) == RM_ST_DONE, "quit %04x without a session: DONE (%04x)", quits[i],
              br16(RM_A_NFCSTATUS));
    }
}

/* a copy of the current scenario (g_env / g_pw / g_exp) for the fake's alt stage */
typedef struct { ev_t *env, *pw; exp_t *exp; uint32_t nenv, npw, nexp; } scn_copy_t;
static void scn_copy(scn_copy_t *c)
{
    c->nenv = g_nenv; c->npw = g_npw; c->nexp = g_nexp;
    c->env = malloc(sizeof(ev_t) * (g_nenv + 1u));
    c->pw = malloc(sizeof(ev_t) * (g_npw + 1u));
    c->exp = malloc(sizeof(exp_t) * (g_nexp + 1u));
    CHECK(c->env && c->pw && c->exp, "scenario copy");
    if (!c->env || !c->pw || !c->exp) exit(1);
    memcpy(c->env, g_env, sizeof(ev_t) * g_nenv);
    memcpy(c->pw, g_pw, sizeof(ev_t) * g_npw);
    memcpy(c->exp, g_exp, sizeof(exp_t) * g_nexp);
}
static void scn_free(scn_copy_t *c) { free(c->env); free(c->pw); free(c->exp); }
static void stage_alt(const scn_copy_t *c, bool pw_only)
{
    H.alt_env = c->env; H.alt_nenv = c->nenv;
    H.alt_pw = c->pw; H.alt_npw = c->npw;
    H.alt_pw_only = pw_only;
    H.stage_alt = true;
}
/* records g_rec[from..from+n) equal the frames x[0..n) (t_nfc - off within 16/fc) */
static unsigned match_prefix(unsigned from, unsigned n, const exp_t *x, uint32_t off_nfc, const char *what)
{
    unsigned bad = 0u;
    for (unsigned k = 0; k < n && from + k < g_nrec; k++) {
        got_t g;
        memcpy(&g.h, &g_rec[from + k].h, sizeof g.h);
        memcpy(g.data, g_rec[from + k].data, sizeof g.data);
        memcpy(g.par, g_rec[from + k].par, sizeof g.par);
        g.h.t_nfc -= off_nfc;
        g.h.flags &= (uint8_t)~RF_SNIFF_F_OVERFLOW;
        if (!rec_eq(&g, &x[k], 16u) && bad++ < 3u)
            printf("  %s: record %u t %u nbits %u vs frame sof %llu nbits %u\n", what, k, g.h.t_nfc, g.h.nbits,
                   (unsigned long long)(x[k].sof / CPF), x[k].nbits);
    }
    CHECK(bad == 0u, "%s: %u records equal their air frames (%u bad)", what, n, bad);
    return bad;
}

/* finding 7: the DMA laps the words the decoder reads DURING a poll, from a backlog the pre-poll check
 * passed. Capture A: the decoder is caught up at 0, the CPU is away while ~3000 env words arrive; the next
 * poll passes the pre-check (backlog ~3000 < 4080), the decoder consumes up to RF_SNIFF_POLL_WORDS words,
 * and its post-poll read finds the env position 48 words past "ring - margin" from 0 (the DMA overwrote
 * slots the decoder read). Only the post-poll check sees it: the next pre-check would measure from the
 * decoder's new position. Required: one overrun, the meters restarted (capture B at the new enable), the
 * records before it an exact prefix of A, B's records exact with the first OVERFLOW. */
static void test_post_poll_overrun(void)
{
    power_on();
    g_nrec = 0u;
    scn_copy_t a;
    reset_scn();
    (void)dialogue(FC(40000), 6);   /* 2.9 ms after the enable: the first polls see an empty ring */
    make_words();
    scn_copy(&a);
    CHECK(a.nenv > 3600u, "capture A: %u env words", a.nenv);
    reset_scn();
    (void)dialogue(FC(5000), 2);
    make_words();                 /* B: g_env / g_pw / g_exp, at the enable after the overrun */
    H.stage = true;
    stage_alt(&a, false);         /* A: the session's first enable */
    H.post_lap = 1u;
    H.post_b = 3000u;
    const rf_sniff_stats_t st0 = *rf_sniff_stats();
    start_sniff(RM_SC_TAGONSNIFF, 0u);   /* its first 100 ms chunk runs A, the lap and B */
    const uint64_t start_us = H.en_us0, en_b = H.en_us;
    const rf_sniff_stats_t st1 = *rf_sniff_stats();
    const unsigned starts1 = H.starts;
    for (unsigned i = 0; i < 40u; i++) {
        tick(1u);
        (void)fetch_i2c();
    }
    fetch_all();
    CHECK(H.post_lap == 5u && H.post_p1 >= H.post_base + 3000u && H.post_p1 < H.post_base + 3600u,
          "the lap was injected at a post-poll read (state %u, base %u, P1 %u)", H.post_lap, H.post_base, H.post_p1);
    CHECK(st1.overruns == st0.overruns + 1u && st1.idle_restarts == st0.idle_restarts && starts1 == 2u && !H.stage,
          "a lap seen only after the poll -> overrun + meter restart (overruns %u, starts %u)",
          st1.overruns - st0.overruns, starts1);
    const uint32_t off = us_to_nfc(en_b - start_us);
    CHECK(g_nrec >= g_nexp, "%u records, %u frames of B", g_nrec, g_nexp);
    if (g_nrec >= g_nexp) {
        const unsigned na = g_nrec - g_nexp;
        CHECK(na >= 1u && na < a.nexp, "records of A before the overrun: %u of %u", na, a.nexp);
        (void)match_prefix(0u, na < a.nexp ? na : a.nexp, a.exp, 0u, "A before the post-poll overrun");
        (void)match_from(na, off, "B after the post-poll overrun");
        CHECK((g_rec[na].h.flags & RF_SNIFF_F_OVERFLOW) != 0u, "first record after the post-poll overrun: OVERFLOW");
        for (unsigned i = 0; i < na; i++)
            CHECK((g_rec[i].h.flags & RF_SNIFF_F_OVERFLOW) == 0u, "A record %u: no OVERFLOW", i);
    }
    bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF_Q);
    tick(5u);
    CHECK(!rf_sniff_active() && rf_arena_owner() == RF_ARENA_FREE, "quit");
    scn_free(&a);
}

/* finding 8: the idle restart is per channel. Reader REQAs every 100 ms keep the pause channel busy, the
 * env channel sees nothing (a capture of pause words only): the meters restart once the env channel was
 * idle RF_SNIFF_IDLE_RESTART_MS (its 31-bit count wraps after 25.3 s at ratio 25), not when both were */
static void test_idle_env_only(void)
{
    power_on();
    g_nrec = 0u;
    scn_copy_t a;
    reset_scn();
    const uint8_t reqa = 0x26u;
    const uint64_t period = (uint64_t)CPF * 1356000u;   /* 100 ms in clk_sys */
    const unsigned nreq = RF_SNIFF_IDLE_RESTART_MS / 100u + 30u;
    for (unsigned i = 0; i < nreq; i++) (void)reader_frame(FC(2000) + period * i, &reqa, 7, 30);
    make_words();
    scn_copy(&a);
    reset_scn();
    (void)dialogue(FC(5000), 2);
    make_words();
    H.stage = true;               /* B at the restart */
    stage_alt(&a, true);          /* the REQAs, pause words only */
    const rf_sniff_stats_t st0 = *rf_sniff_stats();
    start_sniff(RM_SC_TAGONSNIFF, 0u);
    const uint64_t en0 = H.en_us0;
    H.pos_us = 200u;
    const uint64_t limit = en0 + (uint64_t)RF_SNIFF_IDLE_RESTART_MS * 1000u + 2000000u;
    while (H.starts == 1u && g_now < limit) {
        tick(1u);
        (void)fetch_i2c();
    }
    const uint64_t t_re = H.en_us;
    const rf_sniff_stats_t st1 = *rf_sniff_stats();
    const unsigned starts1 = H.starts;
    H.pos_us = 10u;
    for (unsigned i = 0; i < 40u; i++) {
        tick(1u);
        (void)fetch_i2c();
    }
    fetch_all();
    CHECK(starts1 == 2u && st1.idle_restarts == st0.idle_restarts + 1u && st1.overruns == st0.overruns,
          "env idle, pause busy: one idle restart (starts %u, idle restarts %u)", starts1,
          st1.idle_restarts - st0.idle_restarts);
    CHECK(t_re - en0 >= (uint64_t)RF_SNIFF_IDLE_RESTART_MS * 1000u &&
              t_re - en0 <= (uint64_t)RF_SNIFF_IDLE_RESTART_MS * 1000u + 150000u,
          "restart %llu us after the enable (env idle %u ms)", (unsigned long long)(t_re - en0),
          (unsigned)RF_SNIFF_IDLE_RESTART_MS);
    CHECK(g_nrec >= g_nexp, "%u records, %u frames of B", g_nrec, g_nexp);
    if (g_nrec >= g_nexp) {
        const unsigned na = g_nrec - g_nexp;
        CHECK(na + 2u >= RF_SNIFF_IDLE_RESTART_MS / 100u && na <= RF_SNIFF_IDLE_RESTART_MS / 100u + 2u,
              "the REQAs before the restart recorded (%u)", na);
        (void)match_prefix(0u, na < a.nexp ? na : a.nexp, a.exp, 0u, "REQAs (pause words only)");
        (void)match_from(na, us_to_nfc(t_re - en0), "B after the env-idle restart");
    }
    bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF_Q);
    tick(5u);
    CHECK(!rf_sniff_active(), "quit");
    scn_free(&a);
}

/* ---------------------------------------------------------------- 7: key recovery shortcuts */
static void test_unsupported(void)
{
    power_on();
    static const uint16_t codes[] = { 0x0001u, 0x0002u, 0x0003u, 0x0004u, 0x0009u, 0x000Fu };
    for (unsigned i = 0; i < sizeof codes / sizeof codes[0]; i++) {
        bw16(RM_A_SHORTCUT, codes[i]);
        tick(2u);
        CHECK((br16(RM_A_NFCSTATUS) & 0x00FFu) == RM_ST_UNSUPPORTED, "Shortcut %04x -> 0x0041", codes[i]);
        CHECK(!rf_sniff_active(), "no session for %04x", codes[i]);
    }
}

int main(void)
{
#if FWTEST_SNIFF_REARM
    test_rearm();
    (void)test_tagoff;
    (void)test_tagon;
    (void)test_unsupported;
    (void)test_quit_done;
    (void)test_post_poll_overrun;
    (void)test_idle_env_only;
#else
    test_tagoff();
    test_tagon();
    test_unsupported();
    test_quit_done();
    if (!RF_SNIFF_TAGON_DEFERRED) {
        test_post_poll_overrun();
        test_idle_env_only();
    }
#endif
    printf("fwtest_sniff: %d checks, %d failures (ratio %u, tag-on %s)\n", g_checks, g_fail, CPF,
           RF_SNIFF_TAGON_DEFERRED ? "deferred" : "built");
    return g_fail != 0;
}
