// SPDX-License-Identifier: MIT
/* Personality runtime (docs/m3-design.md §2.3, §3.6, §3.7, §4.4; M3-S1). Core0 starts, chunks,
 * stops and exports the engines. The engine loops and the chunk wrapper run in SRAM.
 *
 * Personalities and their engines (one engine initialised at a time; SM2 per §3.6):
 *   NTAG, MF1   rf_tag_engine_run       (PIO1 SM0/SM1 only; no SM2, nothing to release)
 *   FELICA      felica_tag_engine_run   SM2 FELICA
 *   CHINA2      iso14b_tag_engine_run   SM2 CHIP8  + PIO0 SM2 env RX
 *   ISO15       iso15693_tag_engine_run SM2 CHIP16 + PIO0 SM2 env RX
 *
 * As built (§15.7 S1a):
 *  - rf_pers_start validates the image (rf_pers_resolve) BEFORE touching the engines; the previous
 *    session is stopped (and field / load turned off) in every case, so an invalid image leaves no
 *    session running (S11 ignores an unknown Mode, but a supported Mode with a bad image stops the old
 *    card here: a host that wrote a new Mode never expects the old personality to keep answering).
 *  - Engine _deinit only on an engine change (step 3); restarting the same engine re-uses its init.
 *  - Own copies (§3.7 rf_pers_start): every personality's memory lives in this file's union (CHINA_II
 *    UID: iso14b_china2_card keeps the pointer; 15693 block memory up to ISO15693_VICC_BLOCKS_MAX x 4 B;
 *    NTAG pages, MF1 blocks, the FeliCa image); the caller's image (the staging window, a FILE record)
 *    is never live and may change after the start.
 *  - 15693 lock bits / AFI / DSFID locks are not in the §4.4 image: a start begins unlocked; IC ref 0x01.
 *  - FeliCa image <-> felica_card_t (rf2040-defined, [inf] §4.4): IDm, PMm from the header; the system
 *    code list from block 0x85 (SYS_C) with the header's code as entry 0 (a zero SYS_C block: the header
 *    code alone); service codes from 0x84 (SER_C; zero: the defaults 0009 / 000B); ID block 0x82 bytes
 *    8..15 = DFC + arbitrary; CKV 0x86 bytes 0..1, CK 0x87 (sealed: felica_keys_seal); user blocks
 *    0x00..0x0E; block 0x0F (not in the layout) stays zero; RC / MAC / D_ID / MC are derived. Flags as
 *    felica_defaults (write protection on, MAC off). Export writes the same layout back (CK included:
 *    the slot is the device's own storage).
 *  - Threshold (§3.6 step 5): NTAG, MF1 and ISO15 start at RF_DAC_DEFAULT. C2 Zero NFC-A stays
 *    there in silence. Try the alternate duty between chunks after repeated failed reception. The app
 *    targets deep ASK on ISO15. The standalone ISO15 demo retains the shallow-ASK probe.
 *    The A / V stepping is the pure src/app/rf_tag_thr.c (c2-fix-contract.md §2): this file feeds it
 *    one observation before and one after every chunk. On RF_CARRIER_TAG_STEPPED images with
 *    RF2040_TAG_RSSI (C2 Zero NFC-A, V) the RSSI field gate applies: the ADC is read at the session
 *    start and at every chunk end (also for F / B, diagnostics only: /stats tag rssi_*, field_ms).
 *    PN532 FeliCa and A/F discovery follow the envelope between listen slices.
 *    Image-backed FELICA rf_thresh_cal_tag_env(),
 *    CHINA2 rf_thresh_cal_tag_env_14b(), cached per kind after the first calibration that found a field.
 *    A start applies the cached duty (rf_thresh_apply, step-scaled settle <= 21.8 ms) or, uncached,
 *    calibrates (<= ~142 ms; no field: RF_DAC_DEFAULT applied, nothing cached).
 *    Dead-air recalibration (S1 review fix, §15.7): rf_pers_run recalibrates before a chunk once
 *    RF_PERS_RECAL_MS (2 s) passed without a frame AND since the last attempt, cached or not (the m2c
 *    2 s rule, restricted to dead air: a reader that moved leaves the card deaf, i.e. frameless, and the
 *    card recovers within 2 s + ~142 ms; while frames flow the card is never made deaf for a calibration).
 *    A success re-caches; no field keeps the cache and re-applies it. That calibration is cancellable
 *    (rf_pers_set_cal_cancel: the dispatcher's "a request is waiting"): a cancelled one returns from
 *    rf_pers_run without a chunk and the next rf_pers_run re-applies the cached duty / the default first.
 *  - Cross-chunk idle reset (§2.3): after a chunk with frames == 0, once the wall time since the end of
 *    the last chunk that had frames (or since the start) reaches the engine's idle constant
 *    (RF_TAG_IDLE_RESET_MS 300 for 14A, FELICA_TAG_IDLE_RESET_MS, ISO14B_TAG_IDLE_RESET_MS,
 *    ISO15693_TAG_IDLE_RESET_MS), the personality is reset once (iso14a_picc_reset,
 *    felica_tag_engine_session_reset, iso14b_picc_reset, iso15693_vicc_reset) and counted in
 *    field_resets; a later frame re-arms the rule.
 *  - rf_pers_stats_t: 14A rx_overrun = rf_tag_stats_t.overruns, field_resets = the idle resets only.
 *  - Nonce / RNG seeds (MF1, CHINA_II) = a hash of the UID xor the start time (time_us_32).
 *  - A FeliCa start resets the engine's MAC session (felica_tag_engine_session_reset; S1 review fix). */
#include <string.h>

#include "pico/stdlib.h"

#include "rf_pers.h"
#include "rf_pers_lookup.h"
#include "store/rf_slot_img.h"

#include "hal/rf_carrier.h"
#include "hal/rf_modulate.h"
#include "hal/rf_tag.h"
#include "hal/rf_thresh.h"
#include "rf_board.h"
#include "rf2040_pins.h"          /* RF_DAC_DEFAULT */
#include "rf_thresh_search.h"     /* RF_THRESH_NONE */
#include "hal/rf_rssi.h"
#include "rf_tag_thr.h"

#include "rf_tag_engine.h"
#include "felica_tag_engine.h"
#include "iso14b_tag_engine.h"
#include "iso15693_tag_engine.h"
#include "iso14a_picc.h"
#include "ntag21x.h"
#include "mf1_card.h"
#include "mf1_emul.h"
#include "felica_card.h"
#include "iso14b_china2.h"
#include "iso14b_picc.h"
#include "iso15693_vicc.h"
#include "iso15693_generic.h"     /* ISO15693_GENERIC_IC_REF */

_Static_assert(RF_PERS_SM2_NONE == (unsigned)RF_TAG_SM2_NONE && RF_PERS_SM2_FELICA == (unsigned)RF_TAG_SM2_FELICA &&
                   RF_PERS_SM2_CHIP8 == (unsigned)RF_TAG_SM2_CHIP8 && RF_PERS_SM2_CHIP16 == (unsigned)RF_TAG_SM2_CHIP16,
               "rf_pers_desc_t.sm2 uses the rf_tag_sm2_t values");
_Static_assert(RF_IMG_15693_BLOCKS_MAX == ISO15693_VICC_BLOCKS_MAX, "slot validator limit = the VICC's (O-17)");
_Static_assert(RF_IMG_CHINA2_LEN == ISO14B_CHINA2_UID_LEN, "CHINA_II image = its UID");
_Static_assert(RF_IMG_FEL_USER <= FELICA_USER_BLOCKS, "FeliCa image user blocks fit the card");
_Static_assert(sizeof(((ntag21x_t *)0)->pages) >= 231u * 4u, "NTAG216 pages");

#ifndef RF_PERS_RECAL_MS
#define RF_PERS_RECAL_MS 2000u   /* dead air (no frames) before a tag threshold is recalibrated, and between attempts */
#endif

typedef enum { ENG_NONE = 0, ENG_14A, ENG_FEL, ENG_14B, ENG_15693 } eng_t;

/* Personality memory: one at a time (SRAM, .bss; never the reader arena) */
static union {
    ntag21x_t ntag;
    struct {
        mf1_card_t card;
        mf1_emul_t emul;
    } mf1;
    felica_card_t fel;
    struct {
        uint8_t uid[ISO14B_CHINA2_UID_LEN];   /* own copy: iso14b_china2_card keeps the pointer */
        iso14b_card_t card;
        iso14b_picc_t picc;
    } b14;
    struct {
        uint8_t mem[ISO15693_VICC_BLOCKS_MAX * RF_IMG_15693_BLK];   /* own copy: the card keeps the pointer */
        iso15693_card_t card;
        iso15693_vicc_t vicc;
    } v15;
} s_p;
static iso14a_pers_ops_t s_ops;   /* RAM copy of the 14A personality ops (no flash .rodata in the PICC) */
static iso14a_picc_t s_picc;

static rf_pers_kind_t s_kind;     /* loaded personality */
static eng_t s_eng;               /* initialised engine */
static bool s_running;

/* idle rule (§2.3) */
static uint32_t s_act_us;         /* end of the last chunk with frames, or the start */
static bool s_idle_done;

/* threshold cache per kind */
#define KINDS ((unsigned)RF_PERS_PN532 + 1u)
static uint16_t s_thr[KINDS];
static uint32_t s_thr_ok;         /* bit k: s_thr[k] valid */
static uint32_t s_recal_us;       /* F / B: latest start, resume, frame chunk or calibration attempt */
static rf_tag_thr_t s_tt;         /* A / V stepping (rf_tag_thr.h) */
#if RF2040_TAG_RSSI
static uint16_t s_rssi;           /* the last reading (session start / chunk end) */
static uint32_t s_rssi_us;        /* its time */
static uint32_t s_field_rem_us;   /* field time below 1 ms not yet in field_ms */
static bool s_field;              /* diagnostics' field state (rf_tag_thr_field_next) */
static bool s_rssi_latched;       /* zero is a valid first-frame ADC sample */
#endif
static bool s_thr_dirty;          /* a cancelled calibration left the DAC unsettled at a probe duty */
static bool (*s_cal_cancel)(void);
static rf_pers_diag_t s_diag;

#if RF2040_APP
/* One search per TgInit, shared across both decoders. NFC-A's deep ASK
 * crosses the same threshold as the shallower FeliCa modulation. */
static struct {
    bool enabled;
    uint8_t samples, high;
    uint16_t peak, lo, hi;
    uint32_t since, wait;
} s_scan;
#endif

static bool target_tracks_env(void)
{
#if RF2040_APP
    return s_kind == RF_PERS_PN532 && s_scan.enabled;
#else
    return false;
#endif
}

void rf_pers_diag_get(rf_pers_diag_t *out)
{
    *out = s_diag;
    out->active = s_running;
}

static eng_t engine_of(rf_pers_kind_t k)
{
    switch (k) {
    case RF_PERS_PN532:
    case RF_PERS_NTAG:
    case RF_PERS_MF1: return ENG_14A;
    case RF_PERS_FELICA: return ENG_FEL;
    case RF_PERS_CHINA2: return ENG_14B;
    case RF_PERS_ISO15: return ENG_15693;
    default: return ENG_NONE;
    }
}

static bool eng_init(eng_t e)
{
    switch (e) {
    case ENG_14A: return rf_tag_engine_init();
    case ENG_FEL: return felica_tag_engine_init();
    case ENG_14B: return iso14b_tag_engine_init();
    case ENG_15693: return iso15693_tag_engine_init();
    default: return false;
    }
}

static void eng_deinit(eng_t e)
{
    switch (e) {
    case ENG_FEL: (void)felica_tag_engine_deinit(); break;
    case ENG_14B: (void)iso14b_tag_engine_deinit(); break;
    case ENG_15693: (void)iso15693_tag_engine_deinit(); break;
    default: break;   /* the 14A engine holds no SM2 / env SM */
    }
}

static uint32_t idle_ms(rf_pers_kind_t k)
{
    switch (engine_of(k)) {
    case ENG_14A: return RF_TAG_IDLE_RESET_MS;
    case ENG_FEL: return FELICA_TAG_IDLE_RESET_MS;
    case ENG_14B: return ISO14B_TAG_IDLE_RESET_MS;
    case ENG_15693: return ISO15693_TAG_IDLE_RESET_MS;
    default: return 0u;
    }
}

/* ---- threshold (§3.6 step 5) ---- */

/* One calibration for kind k (cancellable when a predicate is given). False = cancelled: the DAC is
 * unsettled (s_thr_dirty). No field with a cached duty: that duty is re-applied (kept). */
static bool thr_calibrate(rf_pers_kind_t k, bool (*cancel)(void))
{
    uint16_t d = RF_THRESH_NONE;
    rf_thresh_set_cancel(cancel);
    if (k == RF_PERS_CHINA2) {
        d = rf_thresh_cal_tag_env_14b();
    } else {
        d = rf_thresh_cal_tag_env();
    }
    const bool cancelled = cancel != NULL && rf_thresh_cancelled();
    rf_thresh_set_cancel(NULL);
    s_recal_us = time_us_32();
    if (cancelled) {
        s_diag.duty = 0u;
        s_thr_dirty = true;
        return false;
    }
    s_thr_dirty = false;
    if (d != RF_THRESH_NONE) {
        s_thr[k] = d;
        s_thr_ok |= 1u << k;
    } else if (s_thr_ok & (1u << k)) {
        (void)rf_thresh_apply(s_thr[k]);   /* no field now: keep the last good threshold applied */
    }
    s_diag.duty = (s_thr_ok & (1u << k)) ? s_thr[k] : RF_DAC_DEFAULT;
    return true;
}

/* re-apply after a cancelled calibration: the cached duty, else the default */
static void thr_restore(rf_pers_kind_t k)
{
    s_diag.duty = (s_thr_ok & (1u << k)) ? s_thr[k] : RF_DAC_DEFAULT;
    (void)rf_thresh_apply(s_diag.duty);
    s_thr_dirty = false;
}

void rf_pers_set_cal_cancel(bool (*cancel)(void))
{
    s_cal_cancel = cancel;
}

static uint16_t thr_high(bool v)
{
    return (uint16_t)((v ? 880u : 950u) * ((RF_DAC_TOP + 1u) / 4096u));
}

static bool c2_tag_a(void)
{
#if RF_CARRIER_TAG_STEPPED   /* RF2040_APP on carrier C2 (config/rf2040_carrier.h) */
    return s_eng == ENG_14A && rf_board.id == RF_BOARD_ZERO;
#else
    return false;
#endif
}

#if RF2040_TAG_RSSI
/* the reading as the A / V policy sees it: unavailable outside the C2 policy's scope (c2_tag_a, V) */
static bool rssi_gate(void)
{
#if RF_CARRIER_TAG_STEPPED
    return rf_rssi_ready() && s_tt.mode != (uint8_t)RF_TAG_THR_A;
#else
    return false;
#endif
}
#endif

static void thr_apply(rf_pers_kind_t k)
{
    s_thr_dirty = false;
    if (engine_of(k) == ENG_14A || k == RF_PERS_ISO15) {
        s_diag.duty = RF_DAC_DEFAULT;
        (void)rf_thresh_apply(s_diag.duty);
        rf_tag_thr_reset(&s_tt, k == RF_PERS_ISO15 ? RF_TAG_THR_V : c2_tag_a() ? RF_TAG_THR_A_C2 : RF_TAG_THR_A,
                         idle_ms(k) * 1000u, time_us_32());
        return;
    }
    if (s_thr_ok & (1u << k)) {
        s_diag.duty = s_thr[k];
        (void)rf_thresh_apply(s_thr[k]);
    } else {
        (void)thr_calibrate(k, NULL);   /* no field: the default applied, retried from rf_pers_run */
    }
}

/* A / V: apply what the policy decided (asynchronously: the receiver listens while the DAC slews). */
static void thr_step(const rf_tag_thr_out_t *o, uint32_t now)
{
    s_diag.duty = o->level == RF_TAG_THR_HIGH ? thr_high(s_kind == RF_PERS_ISO15) : RF_DAC_DEFAULT;
    rf_thresh_apply_async(s_diag.duty);
    if (!o->counted) return;   /* the field gate's return to low */
    if (s_diag.first_switch_duty == 0u) {
        s_diag.first_switch_us = now;
        s_diag.first_switch_duty = s_diag.duty;
    }
    s_diag.switches++;
    s_diag.session_switches++;
    if (o->deaf) s_diag.deaf_switches++;
}

/* C2 A12 failed at 950 despite ATQA replies. Stay at 480 in silence so
 * delayed readers find the same duty as immediate ones (x10 counts,
 * c2-auto-v3-console-results-2026-12-21.md). A completely deaf receiver
 * is indistinguishable from silence without another field indication:
 * the RSSI gate (rf_tag_thr.h) is that indication where the board has it.
 * V uses 480/880. F and B keep their existing dead-air calibration policy. */
static bool thr_idle(void)
{
    if (target_tracks_env()) return true;
    const bool stepped = s_kind == RF_PERS_ISO15 || s_eng == ENG_14A;
    const uint32_t now = time_us_32();
    const rf_pers_kind_t cal_kind = s_eng == ENG_FEL ? RF_PERS_FELICA : s_kind;
    if (s_thr_dirty) thr_restore(cal_kind);
    if (!stepped) {
        const uint32_t us = RF_PERS_RECAL_MS * 1000u;
        /* One clock for both limits. A separate last-frame or last-attempt
         * timestamp can be a full 32-bit timer period old and look recent. */
        if (now - s_recal_us < us) return true;
        return thr_calibrate(cal_kind, s_cal_cancel);
    }
    rf_tag_thr_in_t in = { .now_us = now, .ready = s_picc.state == ISO14A_PICC_READY };
#if RF2040_TAG_RSSI
    in.rssi = s_rssi;
    in.rssi_valid = rssi_gate();
#endif
    rf_tag_thr_out_t o;
    const bool apply = rf_tag_thr_step(&s_tt, &in, &o);
    if (o.picc_reset) {
        /* An abandoned activation would consume the next REQA. Return
         * to its origin without waking a previously halted card. */
        const bool halted = s_picc.from_halt;
        iso14a_picc_reset(&s_picc);
        if (halted) s_picc.state = ISO14A_PICC_HALT;
    }
    if (apply) thr_step(&o, now);
    return true;
}

/* RSSI at a chunk end (or the start: first): diagnostics, and the reading the A / V policy steps on */
static void rssi_sample(uint32_t now, bool first, bool frames)
{
#if RF2040_TAG_RSSI
    if (!rf_rssi_ready()) return;
    const uint16_t r = rf_rssi_read();
    s_rssi = r;
    s_diag.rssi_now = r;
    if (first) {
        s_diag.rssi_start = s_diag.rssi_min = s_diag.rssi_max = r;
        s_field = rf_tag_thr_field_next(false, r);
        s_field_rem_us = 0u;
    } else {
        if (r < s_diag.rssi_min) s_diag.rssi_min = r;
        if (r > s_diag.rssi_max) s_diag.rssi_max = r;
        if (frames && !s_rssi_latched) {
            s_diag.rssi_first_frame = r;
            s_rssi_latched = true;
        }
        s_field = rf_tag_thr_field_next(s_field, r);
        if (s_field) {
            s_field_rem_us += now - s_rssi_us;
            s_diag.field_ms += s_field_rem_us / 1000u;
            s_field_rem_us %= 1000u;
        }
    }
    s_rssi_us = now;
#else
    (void)now;
    (void)first;
    (void)frames;
#endif
}

/* ---- image -> personality (own copies) ---- */

static uint32_t seed_of(const uint8_t *uid, uint32_t n)
{
    uint32_t s = 0x9E3779B9u;
    for (uint32_t i = 0; i < n; i++) {
        s = (s << 5) ^ (s >> 27) ^ uid[i];
    }
    return s ^ time_us_32();
}

static bool picc14a_bind(iso14a_picc_cfg_t *cfg)
{
    if (cfg->ops) {
        s_ops = *cfg->ops;
        cfg->ops = &s_ops;
    }
    return iso14a_picc_init(&s_picc, cfg);
}

static bool load_ntag(const uint8_t *img, const rf_pers_desc_t *d)
{
    if (!ntag21x_load(&s_p.ntag, img, d->img_len)) {
        return false;
    }
    iso14a_picc_cfg_t cfg;
    ntag21x_picc_cfg(&s_p.ntag, &cfg);
    return picc14a_bind(&cfg);
}

static bool load_mf1(const uint8_t *img, const rf_pers_desc_t *d, const rf_img_info_t *info)
{
    const mf1_type_t t = d->blocks > 64u ? MF1_TYPE_4K : MF1_TYPE_1K;
    if (!mf1_card_default(&s_p.mf1.card, t, info->uid, info->uid_len)) {
        return false;
    }
    memcpy(s_p.mf1.card.blocks, img, (size_t)d->blocks * MF1_BLOCK_SIZE);
    s_p.mf1.card.atqa[0] = info->atqa[0];
    s_p.mf1.card.atqa[1] = info->atqa[1];
    s_p.mf1.card.sak = info->sak;
    mf1_emul_init(&s_p.mf1.emul, &s_p.mf1.card, seed_of(info->uid, info->uid_len));
    iso14a_picc_cfg_t cfg;
    mf1_emul_picc_cfg(&s_p.mf1.emul, &cfg);
    return picc14a_bind(&cfg);
}

static bool any_set(const uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (p[i] != 0u) {
            return true;
        }
    }
    return false;
}

static const uint8_t *fel_blk(const uint8_t *img, uint8_t blk)
{
    return img + rf_img_felica_block_off(blk);
}

static bool load_felica(const uint8_t *img)
{
    felica_card_t *c = &s_p.fel;
    felica_defaults(c, img);
    memcpy(c->idm, img, 8);          /* as stored (felica_defaults clears the IDm's upper nibble) */
    memcpy(c->pmm, img + 8, 8);
    const uint8_t *sys = fel_blk(img, FELICA_BLK_SYS_C);
    if (any_set(sys, 2u * FELICA_SYSTEM_MAX)) {
        memcpy(c->system_code, sys, 2u * FELICA_SYSTEM_MAX);
    } else {
        memset(c->system_code, 0, sizeof c->system_code);
    }
    c->system_code[0] = img[16];     /* the header's code is the card's first (Polling FFFF) */
    c->system_code[1] = img[17];
    const uint8_t *ser = fel_blk(img, FELICA_BLK_SER_C);
    if (any_set(ser, 2u * FELICA_SERVICE_MAX)) {
        memcpy(c->service_code, ser, 2u * FELICA_SERVICE_MAX);
    }
    memcpy(c->id_tail, fel_blk(img, FELICA_BLK_ID) + 8, 8);
    memcpy(c->ckv, fel_blk(img, FELICA_BLK_CKV), 2);
    memcpy(c->ck, fel_blk(img, FELICA_BLK_CK), 16);
    felica_keys_seal(c);
    for (uint8_t b = 0; b < RF_IMG_FEL_USER; b++) {
        memcpy(c->block[b], fel_blk(img, b), 16);
    }
    felica_init(c);
    /* S1 review fix: the engine's field-session MAC state (SK, IV, RC|AUTH) belongs to the previous card;
     * only a field gap or the idle reset would clear it, and a reader may stay in the field across the
     * switch (rf_pers_resume, the flash-op pause, keeps it: no load there) */
    felica_tag_engine_session_reset();
    return true;
}

static bool load_china2(const rf_img_info_t *info)
{
    memcpy(s_p.b14.uid, info->uid, ISO14B_CHINA2_UID_LEN);
    iso14b_china2_card(&s_p.b14.card, s_p.b14.uid);
    iso14b_picc_init(&s_p.b14.picc, &s_p.b14.card, seed_of(s_p.b14.uid, ISO14B_CHINA2_UID_LEN));
    return true;
}

static bool load_15693(const uint8_t *img, const rf_pers_desc_t *d, const rf_img_info_t *info)
{
    if (d->blocks == 0u || d->blocks > ISO15693_VICC_BLOCKS_MAX) {
        return false;
    }
    memcpy(s_p.v15.mem, img + RF_IMG_15693_HDR, (size_t)d->blocks * RF_IMG_15693_BLK);
    iso15693_card_t *c = &s_p.v15.card;
    memset(c, 0, sizeof *c);
    memcpy(c->uid, info->uid, 8);    /* image order = air order (LSB first, [7] = 0xE0) */
    c->afi = info->afi;
    c->dsfid = info->dsfid;
    c->ic_ref = ISO15693_GENERIC_IC_REF;
    c->nblocks = (uint8_t)d->blocks;
    c->bsize = RF_IMG_15693_BLK;
    c->mem = s_p.v15.mem;
    c->on_custom = NULL;
    return iso15693_vicc_init(&s_p.v15.vicc, c);
}

/* ---- API ---- */

void rf_pers_stop(void)
{
    s_running = false;
}

/* §3.3 "pause" (M3-S1b): the stopped personality runs again from its RAM state (no reload, no engine
 * init: the engine stays initialised across a stop); the idle clock restarts. */
rf_status_t rf_pers_resume(void)
{
    if (s_kind == RF_PERS_NONE || s_eng == ENG_NONE) {
        return RF_PARAM;
    }
    s_act_us = time_us_32();
    s_recal_us = s_act_us;
    if (s_eng == ENG_14A || s_eng == ENG_15693) rf_tag_thr_resume(&s_tt, s_act_us);
#if RF2040_TAG_RSSI
    s_rssi_us = s_act_us;   /* the stopped time is no field time */
    if (rf_rssi_ready()) s_diag.rssi_now = s_rssi = rf_rssi_read();   /* not the reading from before the stop */
#endif
    s_idle_done = false;
    s_running = true;
    return RF_OK;
}

#if RF2040_APP   /* app only: an extra function, even gc'd, renumbers a demo link's input sections (D-S6.8) */
bool rf_pers_mf1_take_auth(void *out_rec, uint32_t *lost)
{
    if (lost != NULL) {
        *lost = 0u;
    }
    if (s_kind != RF_PERS_MF1 || out_rec == NULL) {
        return false;
    }
    mf1_emul_t *e = &s_p.mf1.emul;
    const uint32_t n = e->log_wr - e->log_rd;
    if (lost != NULL && n > MF1_EMUL_AUTH_LOG) {
        *lost = n - MF1_EMUL_AUTH_LOG;
    }
    return mf1_emul_take_auth(e, (mf1_auth_rec_t *)out_rec);
}
#endif

rf_pers_kind_t rf_pers_loaded(void)
{
    return s_kind;
}

bool rf_pers_running(void)
{
    return s_running;
}

static bool pers_prepare(eng_t e, rf_pers_kind_t kind)
{
    /* 3. previous engine _deinit, 4. new engine _init */
    if (s_eng != e) {
        eng_deinit(s_eng);
        s_eng = ENG_NONE;
    }
    s_kind = RF_PERS_NONE;   /* the memory is about to change */
    if (!eng_init(e)) {
        return false;
    }
    s_eng = e;
    /* 5. threshold for the mode. Retain the last session's diagnostics
     * until a new start succeeds. */
#if RF2040_APP
    if (kind == RF_PERS_PN532 && s_scan.enabled) return true;
#endif
    thr_apply(kind);
    return true;
}

static rf_status_t pers_activate(rf_pers_kind_t kind, uint16_t prev_duty, bool ok)
{
    if (!ok) {
        s_diag.duty = prev_duty;
        return RF_PARAM;
    }
    s_kind = kind;
    s_act_us = time_us_32();
    s_recal_us = s_act_us;
#if RF2040_TAG_RSSI
    s_rssi_latched = false;
#endif
    s_diag = (rf_pers_diag_t){
        .switches = s_diag.switches,
        .kind = (uint8_t)s_kind,
        .duty = s_diag.duty,
        .start_duty = s_diag.duty,
        .start_us = s_act_us,
    };
    rssi_sample(s_act_us, true, false);
    s_idle_done = false;
    s_running = true;
    return RF_OK;
}

#if RF2040_APP
/* Changing the DAC must never stall a listen window. Only the comparator
 * fallback needs to wait for settling before it can trust a reading. */
static void target_duty(uint16_t duty, uint32_t now)
{
    const unsigned old = s_diag.duty;
    s_scan.since = now;
    s_scan.wait = rf_thresh_settle_us(old > duty ? old - duty : duty - old, RF_DAC_TOP + 1u);
    s_diag.duty = duty;
    rf_thresh_apply_async(duty);
}

void rf_pers_target_probe(void)
{
    if (!target_tracks_env() || !s_running) return;
    if (s_eng == ENG_14A && (s_picc.state == ISO14A_PICC_READY || s_picc.state == ISO14A_PICC_ACTIVE))
        return;
    const uint32_t now = time_us_32();
    const uint32_t age = now - s_scan.since;
#if RF2040_TAG_RSSI
    if (rf_rssi_ready()) {
        /* GP26 sees ENV through R11/C11. Use the peak over several slices
         * so a modulation dip doesn't pull the reference down. */
        if (s_rssi > s_scan.peak) s_scan.peak = s_rssi;
        if (age < 8000u) return;
        const uint16_t peak = s_scan.peak;
        s_scan.peak = 0u;
        s_scan.since = now;
        const uint16_t duty = peak < RF_TAG_RSSI_FIELD / 2u ? RF_DAC_DEFAULT :
            rf_thresh_below(peak * ((RF_DAC_TOP + 1u) / 4096u), FELICA_TAG_TH_PCT, 1u);
        const unsigned delta = duty > s_diag.duty ? duty - s_diag.duty : s_diag.duty - duty;
        if (delta > duty / 64u) target_duty(duty, now);
        return;
    }
#endif
    /* ADC disabled: one binary-search decision per settled duty. Keep
     * listening throughout. With no field park at the low detection level
     * instead of sweeping the entire range repeatedly. */
    if (age < s_scan.wait) return;
    const uint16_t floor = RF_DAC_DEFAULT / 4u;
    const uint16_t duty = s_diag.duty;
    /* A single sample can land in a modulation dip. Vote across slices
     * so no sampling loop blocks reception or a pending host command. */
    if (rf_tag_rx_level()) ++s_scan.high;
    if (++s_scan.samples < 3u) return;
    const bool high = s_scan.high >= 2u;
    s_scan.samples = s_scan.high = 0u;
    if (!s_scan.hi) {
        if (!high) {
            if (duty != floor) target_duty(floor, now);
            return;
        }
        s_scan.hi = RF_DAC_TOP + 1u;
    }
    if (high) s_scan.lo = duty;
    else s_scan.hi = duty;
    if (s_scan.hi - s_scan.lo > 1) {
        target_duty((s_scan.hi + s_scan.lo) / 2u, now);
    } else {
        target_duty(rf_thresh_below(s_scan.lo, FELICA_TAG_TH_PCT, floor), now);
        s_scan.hi = s_scan.lo = 0u;
        s_scan.wait = RF_PERS_RECAL_MS * 1000u;
    }
}

rf_status_t rf_pers_start_target(iso14a_picc_cfg_t *cfg, bool switching)
{
    rf_pers_stop();
    rf_field_release();
    rf_load_off();
    const uint16_t prev_duty = s_diag.duty;
    if (!switching) {
        /* F-only and dual discovery both start with the F engine. */
        memset(&s_scan, 0, sizeof s_scan);
        s_scan.enabled = !cfg;
    }
    if (!pers_prepare(cfg ? ENG_14A : ENG_FEL, RF_PERS_PN532)) return RF_PARAM;
    if (!switching && s_scan.enabled) {
        s_thr_dirty = false;
        target_duty(s_thr_ok & (1u << RF_PERS_FELICA) ? s_thr[RF_PERS_FELICA] : RF_DAC_DEFAULT, time_us_32());
        s_scan.wait = rf_thresh_settle_us(RF_DAC_TOP + 1u, RF_DAC_TOP + 1u);
    }
    return pers_activate(RF_PERS_PN532, prev_duty, !cfg || picc14a_bind(cfg));
}
#endif

rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    /* 1. stop the previous session; 2. field off, load off */
    rf_pers_stop();
    rf_field_release();
    rf_load_off();
    if (d == NULL) {
        return RF_PARAM;
    }
    if (d->kind == RF_PERS_NONE) {
        return RF_OK;   /* Mode 0x0000: stop only */
    }
    const eng_t e = engine_of(d->kind);
    if (e == ENG_NONE || img == NULL || (uint32_t)d->kind >= KINDS) {
        return RF_PARAM;   /* SNIFF_MF1 is S6's; unknown kinds */
    }
    rf_pers_desc_t dd = *d;
    rf_img_info_t info;
    if (rf_pers_resolve(&dd, img, len, &info) != RF_IMG_OK) {
        return RF_PARAM;
    }
    const uint16_t prev_duty = s_diag.duty;
    if (!pers_prepare(e, dd.kind)) return RF_PARAM;
    /* 6. the image, into the personality's own buffers */
    bool ok = false;
    switch (dd.kind) {
    case RF_PERS_NTAG: ok = load_ntag(img, &dd); break;
    case RF_PERS_MF1: ok = load_mf1(img, &dd, &info); break;
    case RF_PERS_FELICA: ok = load_felica(img); break;
    case RF_PERS_CHINA2: ok = load_china2(&info); break;
    case RF_PERS_ISO15: ok = load_15693(img, &dd, &info); break;
    default: break;
    }
    return pers_activate(dd.kind, prev_duty, ok);
}

static void idle_reset(void)
{
    switch (s_kind) {
    case RF_PERS_PN532:
        if (s_eng == ENG_14A) iso14a_picc_reset(&s_picc);
        break;
    case RF_PERS_NTAG:
    case RF_PERS_MF1: iso14a_picc_reset(&s_picc); break;
    case RF_PERS_FELICA: felica_tag_engine_session_reset(); break;
    case RF_PERS_CHINA2: iso14b_picc_reset(&s_p.b14.picc); break;
    case RF_PERS_ISO15: iso15693_vicc_reset(&s_p.v15.vicc); break;
    default: break;
    }
}

/* Keep the inter-engine path in SRAM. At r10 a cold flash fetch during a C2 DAC
 * switch plus the timer ISR can push the listening gap past 200 us. This is a
 * placement guarantee only. The wrapper still calls flash with XIP enabled. */
rf_status_t __time_critical_func(rf_pers_run)(uint32_t chunk_us, rf_pers_stats_t *acc)
{
    if (!s_running) {
        return RF_PARAM;
    }
    rf_pers_stats_t c = { 0 };
    /* dead-air recalibration (cached or not; see the header): cancelled -> no chunk this call */
    if (!thr_idle()) return RF_OK;
#if RF2040_TAG_RSSI
    if (!target_tracks_env() && (s_eng == ENG_14A || s_eng == ENG_15693))
        chunk_us = rf_tag_thr_chunk_us(&s_tt, chunk_us, rssi_gate());
#endif
    rf_status_t st = RF_PARAM;
    rf_tag_thr_in_t in;   /* A / V only (filled there: no struct init in the F / B gap) */
    bool stepped = false;
    bool a_frame_decoded = false;
    switch (s_eng) {
    case ENG_14A: {
        rf_tag_stats_t t;
        const bool was_ready = s_picc.state == ISO14A_PICC_READY && s_picc.level == 1u;
        st = rf_tag_engine_run(&s_picc, chunk_us, &t);
        /* the PICC as rf_tag_thr's A_C2 rules read it (selection progress, abandoned activations) */
        const bool ready = s_picc.state == ISO14A_PICC_READY;
        in = (rf_tag_thr_in_t){
            .chunk_end = true,
            .frames = t.frames,
            .rx_errors = t.rx_errors,
            .late = t.late,
            .answered = t.answered,
            .was_ready1 = was_ready,
            .ready = ready,
            .progressed = s_picc.state == ISO14A_PICC_ACTIVE || (ready && s_picc.level > 1u),
            .halted = s_picc.state == ISO14A_PICC_HALT,
            .idle = s_picc.state == ISO14A_PICC_IDLE,
        };
        stepped = !target_tracks_env();
        a_frame_decoded = t.frames > t.rx_errors;
        c.frames = t.frames;
        c.answered = t.answered;
        c.late = t.late;
        c.rx_overrun = t.overruns;
        break;
    }
    case ENG_FEL: {
        felica_tag_stats_t t;
        st = felica_tag_engine_run(chunk_us, &t);
        c.frames = t.frames;
        c.answered = t.answered;
        c.late = t.late;
        if (s_kind == RF_PERS_PN532) c.late += t.abandoned;
        c.rx_overrun = t.rx_overrun;
        c.field_resets = t.field_resets;
        break;
    }
    case ENG_14B: {
        iso14b_tag_stats_t t;
        st = iso14b_tag_engine_run(&s_p.b14.picc, chunk_us, &t);
        c.frames = t.frames;
        c.answered = t.answered;
        c.late = t.late;
        c.rx_overrun = t.rx_overrun;
        c.field_resets = t.field_resets;
        break;
    }
    case ENG_15693: {
        iso15693_tag_stats_t t;
        st = iso15693_tag_engine_run(&s_p.v15.vicc, chunk_us, &t);
        in = (rf_tag_thr_in_t){
            .chunk_end = true,
            .frames = t.frames,
            .answered = t.answered,
            .late = t.late,
            .rx_errors = t.crc_err + t.frame_err,
            .valid = t.ignored || t.frames > t.crc_err + t.frame_err,
        };
        stepped = true;
        c.frames = t.frames;
        c.answered = t.answered;
        c.late = t.late;
        c.rx_overrun = t.rx_overrun;
        c.field_resets = t.field_resets;
        break;
    }
    default: break;
    }
    /* §2.3 cross-chunk idle reset */
    const uint32_t now = time_us_32();
    if (s_eng == ENG_14A) {
        if (s_diag.frame_duty == 0u && c.frames != 0u) {
            s_diag.frame_chunk_end_us = now;
            s_diag.frame_duty = s_diag.duty;
        }
        if (s_diag.decode_duty == 0u && a_frame_decoded) {
            s_diag.decode_chunk_end_us = now;
            s_diag.decode_duty = s_diag.duty;
        }
        if (s_diag.reply_duty == 0u && (c.answered || c.late)) {
            s_diag.reply_chunk_end_us = now;
            s_diag.reply_duty = s_diag.duty;
        }
    }
    rssi_sample(now, false, c.frames != 0u);
    /* A/V count malformed frames in frames too. Preserve protocol idle
     * accounting below, but noise alone mustn't lock the threshold. */
    if (stepped) {
        in.now_us = now;
#if RF2040_TAG_RSSI
        in.rssi = s_rssi;
        in.rssi_valid = rssi_gate();
#endif
        rf_tag_thr_out_t o;
        if (rf_tag_thr_step(&s_tt, &in, &o)) thr_step(&o, now);
    }
    if (c.frames != 0u) {
        s_act_us = now;
        s_recal_us = now;
        s_idle_done = false;
    } else if (!(s_kind == RF_PERS_PN532 && s_eng == ENG_FEL) &&
               !s_idle_done && now - s_act_us >= idle_ms(s_kind) * 1000u) {
        idle_reset();
        s_idle_done = true;
        c.field_resets++;
    }
    c.chunks = 1u;
    if (acc != NULL) {
        acc->chunks += c.chunks;
        acc->frames += c.frames;
        acc->answered += c.answered;
        acc->late += c.late;
        acc->rx_overrun += c.rx_overrun;
        acc->field_resets += c.field_resets;
    }
    return st;
}

/* ---- export (§4.4) ---- */

static uint32_t export_felica(uint8_t *img, uint32_t max)
{
    static uint8_t user[RF_IMG_FEL_USER * 16u], sysb[RF_IMG_FEL_SYS * 16u];   /* flash export: not reentrant */
    const felica_card_t *c = &s_p.fel;
    for (uint32_t b = 0; b < RF_IMG_FEL_USER; b++) {
        memcpy(user + 16u * b, c->block[b], 16);
    }
    memset(sysb, 0, sizeof sysb);
    uint8_t *const id = sysb + 16u * (FELICA_BLK_ID - 0x80u);
    memcpy(id, c->idm, 8);
    memcpy(id + 8, c->id_tail, 8);
    uint8_t *const did = sysb + 16u * (FELICA_BLK_D_ID - 0x80u);
    memcpy(did, c->idm, 8);
    memcpy(did + 8, c->pmm, 8);
    memcpy(sysb + 16u * (FELICA_BLK_SER_C - 0x80u), c->service_code, 2u * FELICA_SERVICE_MAX);
    memcpy(sysb + 16u * (FELICA_BLK_SYS_C - 0x80u), c->system_code, 2u * FELICA_SYSTEM_MAX);
    memcpy(sysb + 16u * (FELICA_BLK_CKV - 0x80u), c->ckv, 2);
    memcpy(sysb + 16u * (FELICA_BLK_CK - 0x80u), c->ck, 16);
    uint8_t *const mc = sysb + 16u * (FELICA_BLK_MC - 0x80u);   /* as felica_card's read of block 88 */
    bool ndef = false;
    for (uint32_t i = 0; i < FELICA_SYSTEM_MAX; i++) {
        if (c->system_code[2u * i] == FELICA_SC_NDEF_HI && c->system_code[2u * i + 1u] == FELICA_SC_NDEF_LO) {
            ndef = true;
        }
    }
    mc[0] = mc[1] = mc[2] = 0xFFu;
    mc[3] = ndef ? 0x01u : 0x00u;
    mc[4] = 0xFFu;
    const uint16_t sc = (uint16_t)((uint16_t)c->system_code[0] << 8 | c->system_code[1]);
    return rf_img_felica_put(img, max, c->idm, c->pmm, sc, user, sysb);
}

uint32_t rf_pers_export(uint8_t *img, uint32_t max)
{
    if (img == NULL) {
        return 0u;
    }
    switch (s_kind) {
    case RF_PERS_NTAG:
        return rf_img_ntag_put(img, max, &s_p.ntag.pages[0][0], s_p.ntag.npages);
    case RF_PERS_MF1:
        return rf_img_mf1_put(img, max, &s_p.mf1.card.blocks[0][0], (uint16_t)mf1_card_nblocks(&s_p.mf1.card));
    case RF_PERS_FELICA:
        return export_felica(img, max);
    case RF_PERS_CHINA2:
        return rf_img_china2_put(img, max, s_p.b14.uid);
    case RF_PERS_ISO15:
        return rf_img_15693_put(img, max, s_p.v15.card.uid, s_p.v15.card.afi, s_p.v15.card.dsfid, s_p.v15.mem,
                                s_p.v15.card.nblocks);
    default:
        return 0u;
    }
}
