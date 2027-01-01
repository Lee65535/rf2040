// SPDX-License-Identifier: MIT
/* Minimal 14A sniffer session (docs/m3-design.md §8; M3-S6): the dispatcher's sniff hooks
 * (rf_app_hooks.h) over the tag-off emulation (§8.1) and the tag-on capture (§8.2). See sniff14a.h.
 * core0, flash (the per-word decoder is in SRAM in the app, with rx_decode.c used at ratio 25).
 * Written fresh for rf2040.
 *
 * Resources while a session runs (§1.3, §1.4, §1.5, §3.5, §3.6):
 *  - the reader arena as RF_ARENA_SNIFF (env ring, pause ring, record ring, decoder buffers); reader
 *    requests are refused while it is held (rf_arena_claim); the dispatcher stops a session before any
 *    other RF request (sess_stop), so no reader runs during a sniff;
 *  - tag-off: the 14A tag engine through rf_pers (PIO1 SM0 pause meter + SM1 TX; no SM2: the previous
 *    personality's SM2 / PIO0 SM2 are released by rf_pers_start's switch sequence);
 *  - tag-on: PIO0 SM1 (rf_rx_env, RX_READER) on the existing env DMA channel in write-ring mode, PIO1 SM0
 *    (rf_rx_pause, RX_TAG) on a DMA write ring of its own (D-S6.1), the field and the load off. No SM2,
 *    no PIO instruction memory change (both programs are resident, §1.3). The pins come from rf_board
 *    through rf_capture_init (Pico RX_READER GP14 / RX_TAG GP15; Zero GP1 / GP0); with the field off
 *    the Zero carrier channel swap (§15.8) does not matter: rf_field_off forces both pads low.
 *  - NFCStatus BUSY: rf_status_hold(true) from the start until the stop (G-50).
 * Every stop path (SNIFF_STOP, TAG_STOP, RESET, Mode writes, another RF request, an abort) ends in
 * rf_sniff_stop: meters stopped, the pause channel unclaimed, the field / load off, the personality
 * stopped, the record ring closed (records are lost, as in S11), the arena released, BUSY released. */
#include "sniff14a.h"

#include <stddef.h>

#include "sniff14a_dec.h"
#include "rf_stats.h"     /* rf_sniff_dec_stats (M3-S7c /stats) */
#include "sniff_rec.h"
#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_arena.h"
#include "rf_dispatch.h"
#include "rf_mailbox.h"
#include "rf_pers.h"
#include "rf_status.h"
#include "rf_ratio.h"
#include "mf1_emul.h"

#include "hal/rf_capture.h"
#include "hal/rf_carrier.h"
#include "hal/rf_modulate.h"
#include "hal/rf_thresh.h"
#include "rf2040_pins.h"   /* RF_DAC_DEFAULT */

#include "pico/stdlib.h"   /* time_us_32 / time_us_64 (host: the fwtest's clock) */

/* rf_rx_env word format (rf_rx_env.pio c-sdk block, as capture.c uses it) */
#if defined(RF_FIRMWARE)
#include "rf_rx_env.pio.h"
#else
#include "rf_rx_env_defs.h"   /* tests/host/run.sh: the same #defines from the .pio file */
#endif

/* §8.2: env meter gap G = 4/fc (G_eff = 12 + 4g clk, rf_capture_env_gap_eff_cycles) */
#ifndef RF_SNIFF_ENV_GAP_NFC
#define RF_SNIFF_ENV_GAP_NFC 4u
#endif

#define ENV_RING_LOG2  14u                                   /* 16 KB, 4096 words (§1.4) */
#define PW_RING_LOG2   12u                                   /* 4 KB, 1024 words (D-S6.1) */
#define ENV_WORDS      RF_ARENA_SNIFF_RING_WORDS
#define PW_WORDS       RF_ARENA_SNIFF_PW_WORDS
/* re-arm once a ring position passes this (fewer than 2^30 transfers left); overridable only so the host
 * test can reach it (tests/host/run.sh fwtest_sniff_rearm, D-S6.13) */
#ifndef RF_SNIFF_REARM_POS
#define RF_SNIFF_REARM_POS 0xC0000000u
#endif
#define REARM_POS      RF_SNIFF_REARM_POS
_Static_assert((1u << ENV_RING_LOG2) == ENV_WORDS * 4u, "env ring = the arena member");
_Static_assert((1u << PW_RING_LOG2) == PW_WORDS * 4u, "pause ring = the arena member");
_Static_assert(sizeof(((rf_arena_t *)0)->sniff.pk_data) * 8u == RF_SNIFF_NBITS_MAX, "pack buffer");
_Static_assert(sizeof(((rf_arena_t *)0)->sniff.pk_par) * 64u == RF_SNIFF_NBITS_MAX, "parity buffer");
_Static_assert(sizeof(((rf_arena_t *)0)->sniff.edges) >= 4096u, "tag-off image in the edge buffer");

/* clk_sys per us in Q16 (339 exact at ratio 25; 135.6 rounded DOWN at ratio 10, so a converted elapsed
 * time never runs ahead of the meters) */
#define CYC_PER_US_Q16 ((uint32_t)(((uint64_t)RF_SYS_PER_FC * 1356u * 65536u) / 100u))

typedef enum { SN_NONE = 0, SN_TAGON, SN_TAGOFF } sn_mode_t;

static struct {
    sn_mode_t mode;
    uint64_t start_us;      /* the session start (t_nfc 0) */
    uint64_t en_us;         /* the current meter enable (sampled right after it) */
    uint64_t last_env_us;   /* last time a new env / pause word was seen */
    uint64_t last_pw_us;
    uint32_t last_ewr, last_pwr;
    rf_sniff_dec_t dec;
    rf_pers_stats_t pst;
} S6;

static rf_sniff_stats_t s_stats;

const rf_sniff_stats_t *rf_sniff_stats(void)
{
    return &s_stats;
}

/* M3-S7c /stats (rf_stats_c0.c): the tag-on decoder's counters of the current / last session (zero before the
 * first tag-on start; tag-off sessions do not use the decoder) */
const rf_sniff_dec_stats_t *rf_sniff_dec_stats(void)
{
    return &S6.dec.st;
}

bool rf_sniff_active(void)
{
    return S6.mode != SN_NONE;
}

static uint64_t us_to_cyc(uint64_t us)
{
    return (us * CYC_PER_US_Q16) >> 16;
}

/* t_nfc of "now" (tag-off AUTH records): 1/fc since the session start, = us * 13.56 (wraps 316 s) */
static uint32_t now_nfc(void)
{
    return rf_sniff_cyc_to_nfc(us_to_cyc(time_us_64() - S6.start_us), RF_SYS_PER_FC);
}

static bool req_waiting(void)
{
    return rf_mb_req_count(RF_LANE_FLASH) != 0u || rf_mb_req_count(RF_LANE_REQ) != 0u;
}

static void publish_bytes(void)
{
    const uint32_t n = rf_sniff_ring_used(rf_dispatch_sniff_ring());
    rf_status_sniff_bytes((uint16_t)(n > 0xFFFFu ? 0xFFFFu : n));
}

/* ---------------------------------------------------------------- tag-on (§8.2) */

/* The decoder over the arena (also the m0sim sniff bench's entry: tools/m0sim/check_sniff.py, D-S6.6;
 * noinline keeps the symbol). Positions 0, time base 0; NULL if the configuration is refused. */
__attribute__((noinline)) rf_sniff_dec_t *rf_sniff_tagon_dec(void)
{
    rf_sniff_dec_cfg_t c;
    c.cycles_per_fc = RF_SYS_PER_FC;
    c.cycles_per_tick = RF_SYS_PER_TAG_TICK;
    c.env_count_cycles = RF_RX_ENV_COUNT_CYCLES;
    c.env_off_start = RF_RX_ENV_OFFSET_START;
    c.env_off_end = RF_RX_ENV_OFFSET_END;
    c.env = rf_arena.sniff.ring;
    c.env_words = ENV_WORDS;
    c.pw = rf_arena.sniff.pw;
    c.pw_words = PW_WORDS;
    c.edges = rf_arena.sniff.edges;
    c.edges_max = RF_ARENA_SNIFF_EDGES;
    c.tbits = rf_arena.sniff.tbits;
    c.tbits_max = (uint32_t)sizeof rf_arena.sniff.tbits * 8u;
    c.rwords = rf_arena.sniff.rwords;
    c.rbits_max = (uint32_t)sizeof rf_arena.sniff.rwords * 8u;
    c.pk_data = rf_arena.sniff.pk_data;
    c.pk_par = rf_arena.sniff.pk_par;
    c.ring = rf_dispatch_sniff_ring();
    return rf_sniff_dec_init(&S6.dec, &c) ? &S6.dec : (rf_sniff_dec_t *)0;
}

static void meters_stop(void)
{
    rf_capture_env_ring_stop();
    rf_capture_pause_ring_stop();
}

/* Arm both rings, enable both SMs back to back, take the new time base. false: a ring refused. */
static bool meters_start(bool initial)
{
    meters_stop();
    if (!rf_capture_env_ring_start(rf_arena.sniff.ring, ENV_RING_LOG2, RF_SNIFF_ENV_GAP_NFC * RF_SYS_PER_FC) ||
        !rf_capture_pause_ring_start(rf_arena.sniff.pw, PW_RING_LOG2) || !rf_sniff_meters_start()) {
        meters_stop();
        return false;
    }
    S6.en_us = time_us_64();   /* after the enables: never earlier than them (+ 1 us clock, the margin) */
    /* Passive timestamps start at the first enable. Exclude threshold
     * and polarity settling, but keep elapsed time across later re-arms. */
    if (initial) S6.start_us = S6.en_us;
    S6.last_env_us = S6.last_pw_us = S6.en_us;
    S6.last_ewr = S6.last_pwr = 0u;
    rf_sniff_dec_restart(&S6.dec, us_to_cyc(S6.en_us - S6.start_us));
    return true;
}

/* §8.2 restart at a quiet moment, a re-arm or an overrun; false: the meters did not start again (the
 * session ends) */
static bool meters_restart(void)
{
    if (meters_start(false)) {
        return true;
    }
    S6.mode = SN_NONE;   /* rf_sniff_stop still releases everything */
    return false;
}

static bool overrun_now(uint32_t ewr, uint32_t pwr, uint32_t env_rd, uint32_t pw_rd)
{
    return ewr - env_rd > ENV_WORDS - RF_SNIFF_OVR_MARGIN || pwr - pw_rd > PW_WORDS - RF_SNIFF_OVR_MARGIN ||
           rf_capture_env_overrun() || rf_capture_pause_overrun();
}

static bool overrun(void)
{
    s_stats.overruns++;
    meters_stop();
    rf_sniff_ring_mark_overflow(rf_dispatch_sniff_ring());   /* bit3 on the next stored record */
    return meters_restart();
}

/* One poll round. Returns true when it was caught up (no word consumed). */
static bool tagon_poll(void)
{
    const uint64_t tn = time_us_64();   /* BEFORE the positions: both rings complete up to tn - margin */
    const uint32_t ewr = rf_capture_env_ring_pos();
    const uint32_t pwr = rf_capture_pause_ring_pos();
    const uint32_t erd = S6.dec.env_rd, prd = S6.dec.pw_rd;
    if (overrun_now(ewr, pwr, erd, prd)) {
        (void)overrun();
        return false;
    }
    if (ewr != S6.last_ewr) {
        S6.last_ewr = ewr;
        S6.last_env_us = tn;
    }
    if (pwr != S6.last_pwr) {
        S6.last_pwr = pwr;
        S6.last_pw_us = tn;
    }
    const uint64_t el = tn - S6.en_us;
    const uint64_t now = el > RF_SNIFF_NOW_MARGIN_US ? us_to_cyc(el - RF_SNIFF_NOW_MARGIN_US) : 0u;
    const uint32_t k = rf_sniff_dec_poll(&S6.dec, ewr, pwr, now, RF_SNIFF_POLL_WORDS);
    /* the DMA kept writing during the poll: the words read must not have been overwritten */
    if (k != 0u && overrun_now(rf_capture_env_ring_pos(), rf_capture_pause_ring_pos(), erd, prd)) {
        (void)overrun();
        return false;
    }
    publish_bytes();
    if (k != 0u || rf_sniff_dec_busy(&S6.dec)) {
        return k == 0u;
    }
    /* quiet: restarts (§8.2 Overrun / re-arm) */
    const uint64_t idle = (uint64_t)RF_SNIFF_IDLE_RESTART_MS * 1000u;
    if (tn - S6.last_env_us > idle || tn - S6.last_pw_us > idle) {
        s_stats.idle_restarts++;
        (void)meters_restart();
    } else if (ewr >= REARM_POS || pwr >= REARM_POS) {
        s_stats.rearms++;
        (void)meters_restart();
    }
    return true;
}

static rf_status_t tagon_start(void)
{
    rf_field_release();
    rf_load_off();
#if RF2040_CARRIER_V1_0_0
    /* A prior reader trial may have left GP3 high. Restore the boot bias
     * and GP1 normalization before starting the passive meters. */
    rf_capture_polarity(false);
    busy_wait_us_32(RF_V1_0_0_BIAS_SETTLE_US);
#endif
    (void)rf_thresh_apply((uint16_t)RF_DAC_DEFAULT);   /* the 14A tag threshold */
    if (rf_sniff_tagon_dec() == (rf_sniff_dec_t *)0) {
        return RF_PARAM;
    }
    S6.mode = SN_TAGON;
    if (!meters_start(true)) {
        S6.mode = SN_NONE;
        return RF_PARAM;
    }
    return RF_OK;
}

/* ---------------------------------------------------------------- tag-off (§8.1) */

/* The §8.1 default card: MF1 1K, UID 01 02 03 04 (BCC 04), SAK 08, ATQA 04 00 (rf_img_mf1 gives ATQA /
 * SAK from the type), every sector trailer FF..FF FF 07 80 69 FF..FF (transport configuration). */
static void default_card(uint8_t *img)
{
    for (uint32_t i = 0; i < 1024u; i++) {
        img[i] = 0u;
    }
    static const uint8_t b0[8] = { 0x01u, 0x02u, 0x03u, 0x04u, 0x04u, 0x08u, 0x04u, 0x00u };
    for (uint32_t i = 0; i < 8u; i++) {
        img[i] = b0[i];
    }
    static const uint8_t acc[4] = { 0xFFu, 0x07u, 0x80u, 0x69u };
    for (uint32_t s = 0; s < 16u; s++) {
        uint8_t *t = img + s * 64u + 48u;
        for (uint32_t i = 0; i < 6u; i++) {
            t[i] = 0xFFu;
            t[10u + i] = 0xFFu;
        }
        for (uint32_t i = 0; i < 4u; i++) {
            t[6u + i] = acc[i];
        }
    }
    for (uint32_t i = 1024u; i < 4096u; i++) {
        img[i] = 0xFFu;   /* the rest of a slot-sized image reads as erased (as rf_hook_file_read) */
    }
}

static void put_auth(const mf1_auth_rec_t *a, uint32_t lost)
{
    rf_sniff_ring_t *r = rf_dispatch_sniff_ring();
    s_stats.auths++;
    if (lost != 0u) {
        s_stats.auth_lost += lost;
        rf_sniff_ring_mark_overflow(r);   /* the emulator's 8-entry ring dropped attempts before this one */
    }
    uint8_t d[RF_SNIFF_AUTH_BYTES];
    d[0] = (uint8_t)(a->keytype == MF1_KEY_B ? 0x61u : 0x60u);
    d[1] = a->block;
    d[2] = (uint8_t)((a->ok ? RF_SNIFF_AUTH_OK : 0u) | (a->nested ? RF_SNIFF_AUTH_NESTED : 0u));
    /* nt as observed on air: clear for a first authentication; a nested one sends {nt} encrypted, which the
     * emulator does not keep, so the field is 0 there (D-S6.5: only what was observed is stored) */
    const uint32_t nt = a->nested ? 0u : a->nt;
    const uint32_t w[3] = { nt, a->nr_enc, a->ar_enc };
    for (uint32_t k = 0; k < 3u; k++) {
        for (uint32_t i = 0; i < 4u; i++) {
            d[3u + 4u * k + i] = (uint8_t)(w[k] >> (24u - 8u * i));
        }
    }
    rf_sniff_rec_t h;
    h.t_nfc = now_nfc();
    h.flags = 0u;
    h.proto = RF_SNIFF_PROTO_MF1_AUTH;
    h.nbits = (uint16_t)(RF_SNIFF_AUTH_BYTES * 8u);
    (void)rf_sniff_rec_put(r, &h, d, (const uint8_t *)0);
}

static void drain_auths(void)
{
    mf1_auth_rec_t a;
    uint32_t lost = 0u;
    while (rf_pers_mf1_take_auth(&a, &lost)) {
        put_auth(&a, lost);
    }
}

static rf_status_t tagoff_start(uint32_t tag_addr)
{
    rf_pers_desc_t d;
    if (!rf_pers_lookup(0x0404u, 0u, &d)) {   /* FILE MF1 4B1K: ISO14A/MF1_4B1K.BIN (§7.3) */
        return RF_PARAM;
    }
    uint8_t *img = (uint8_t *)rf_arena.sniff.edges;   /* scratch until the personality copied it */
    const bool file = tag_addr <= 0xFFFFu && rf_hook_file_read(&d, tag_addr, img, 4096u);
    rf_status_t st = file ? rf_pers_start(&d, img, 4096u) : RF_PARAM;
    if (st != RF_OK) {
        default_card(img);
        s_stats.default_card++;
        st = rf_pers_start(&d, img, 4096u);
    }
    if (st != RF_OK) {
        return RF_PARAM;
    }
    S6.pst = (rf_pers_stats_t){ 0 };
    S6.mode = SN_TAGOFF;
    return RF_OK;
}

/* ---------------------------------------------------------------- session */

rf_status_t rf_sniff_start(uint32_t code, uint32_t tag_addr)
{
    rf_sniff_stop();
    if (code != RF_SNIFF_SC_TAGON && code != RF_SNIFF_SC_TAGOFF) {
        return RF_PARAM;
    }
    if (!rf_sniff_mode_built(code)) {
        return RF_PARAM;   /* explicitly disabled tag-on build (the hook answers 0x0041) */
    }
    rf_pers_stop();   /* the dispatcher stopped any session; a paused personality must not resume */
    if (!rf_arena_claim(RF_ARENA_SNIFF) ||
        !rf_sniff_ring_init(rf_dispatch_sniff_ring(), rf_arena.sniff.rec, RF_ARENA_SNIFF_REC_BYTES)) {
        rf_arena_release(RF_ARENA_SNIFF);
        return RF_PARAM;
    }
    S6.start_us = time_us_64();
    /* The regression build disables tag-on at compile time. */
    const rf_status_t st = (code == RF_SNIFF_SC_TAGON && !RF_SNIFF_TAGON_DEFERRED) ? tagon_start()
                                                                                  : tagoff_start(tag_addr);
    if (st != RF_OK) {
        S6.mode = SN_NONE;
        rf_capture_pause_ring_release();
        rf_field_release();
        rf_load_off();
        rf_arena_release(RF_ARENA_SNIFF);
        return RF_PARAM;
    }
    rf_dispatch_sniff_ring_set(true);
    rf_status_hold(true);
    publish_bytes();
    s_stats.starts++;
    return RF_OK;
}

rf_status_t rf_sniff_run(uint32_t chunk_us)
{
    if (S6.mode == SN_NONE) {
        return RF_PARAM;
    }
    const uint32_t t0 = time_us_32();
    if (S6.mode == SN_TAGOFF) {
        do {
            uint32_t sub = RF_SNIFF_TAGOFF_SUB_US;
            const uint32_t el = time_us_32() - t0;
            if (el < chunk_us && chunk_us - el < sub) {
                sub = chunk_us - el;
            }
            (void)rf_pers_run(sub, &S6.pst);
            drain_auths();
            publish_bytes();
        } while ((uint32_t)(time_us_32() - t0) < chunk_us && !req_waiting());
        return RF_OK;
    }
    if (RF_SNIFF_TAGON_DEFERRED) {
        return RF_PARAM;   /* unreachable: tag-on never starts in this image */
    }
    for (;;) {
        const bool caught_up = tagon_poll();
        if (S6.mode == SN_NONE) {
            return RF_PARAM;   /* the meters did not restart */
        }
        if ((uint32_t)(time_us_32() - t0) >= chunk_us || (caught_up && req_waiting())) {
            return RF_OK;
        }
    }
}

void rf_sniff_stop(void)
{
    const bool was = S6.mode != SN_NONE || rf_arena_owner() == RF_ARENA_SNIFF;
    if (S6.mode == SN_TAGOFF) {
        rf_pers_stop();
    }
    S6.mode = SN_NONE;
    if (!was) {
        return;
    }
    meters_stop();
    rf_capture_pause_ring_release();
    rf_field_release();
    rf_load_off();
    rf_dispatch_sniff_ring_set(false);   /* the records are lost with the arena (S11) */
    rf_arena_release(RF_ARENA_SNIFF);
    rf_status_sniff_bytes(0u);
    rf_status_hold(false);
    s_stats.stops++;
}

/* ---------------------------------------------------------------- dispatcher hooks (rf_app_hooks.h) */

int32_t rf_hook_sniff_start(const rf_req_t *rq)
{
    if (!rf_sniff_mode_built(rq->a[0])) {
        /* 0x0041. The regmap answers a Shortcut for an unbuilt mode locally (review fix: no request, so a
         * running session is not stopped); a SNIFF_START that still gets here found it stopped already */
        return (int32_t)RF_HOOK_SNIFF_UNSUPPORTED;
    }
    return rf_sniff_start(rq->a[0], rq->a[1]) == RF_OK ? (int32_t)RF_RC_OK : (int32_t)RF_RC_REJECTED;
}

void rf_hook_sniff_stop(void)
{
    rf_sniff_stop();
}

bool rf_hook_sniff_active(void)
{
    return rf_sniff_active();
}

void rf_hook_sniff_step(uint32_t chunk_us)
{
    (void)rf_sniff_run(chunk_us);
}
