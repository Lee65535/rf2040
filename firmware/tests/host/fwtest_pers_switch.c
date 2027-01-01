// SPDX-License-Identifier: MIT
/* Host test (docs/m3-design.md §2.3, §3.6, §3.7, §4.4; M3-S1): the REAL src/app/rf_pers.c (+ rf_pers_lookup.c,
 * rf_slot_img.c and the real personality models: ntag21x, mf1_card / mf1_emul, felica_card, iso14b_china2 /
 * iso14b_picc, iso15693_vicc) against mocks of the four tag engines, the threshold HAL, the carrier / load
 * and the us timer. The engine mocks model the shared PIO resources as the real engines use them: PIO1 SM2
 * has ONE owner (FeliCa TX, chip8 TX for 14B, chip16 TX for 15693; each with its divider) and PIO0 SM2 (env
 * RX) one user; an engine init while another engine still holds a resource it needs FAILS (the real
 * rf_tag_sm2 claim and rf_tag_env_rx_init refuse it), so a missing _deinit in the switch shows up as a
 * failed start. (The SM2 program offsets / no instruction-memory growth across switches are the HAL's,
 * tested on the real tag.c by test_tag_14b_hal's test_sm2_switch.) Checked:
 *  - every personality -> every other personality, three rounds: RF_OK, the right engine initialised, the
 *    SM2 owner and divider and the env user of the new engine, the old engine deinitialised only on an
 *    engine change (NTAG <-> MF1 keeps the 14A engine, a restart of the same kind keeps its engine), field
 *    and load off at every start, rf_pers_run reaching the right engine with this file's live memory;
 *  - an invalid image / unknown kind / SNIFF_MF1 / NULL: RF_PARAM with no session running, the engines
 *    untouched (validation before the switch); Mode 0x0000 (kind NONE): stop only;
 *  - the §2.3 cross-chunk idle reset over 200 ms chunks (14A 300 ms, FeliCa / 14B / 15693 1000 ms): reset
 *    once after the idle time (PICC / VICC state back to idle, FeliCa session reset), counted in
 *    field_resets, re-armed by a frame; rf_pers_stats_t accumulation;
 *  - own copies: CHINA_II and 15693 (and every other kind) keep running on this file's memory after the
 *    caller's image changes; 15693 writes the engine makes land in the export;
 *  - export round trips for every kind (NTAG / MF1 / CHINA_II / 15693 byte-exact, FeliCa: user blocks,
 *    IDm, PMm, system code exact and export(start(export)) == export);
 *  - the threshold: 14A uses the configured startup duty, 15693 starts low, FeliCa rf_thresh_cal_tag_env, CHINA_II the 14B
 *    variant, cached per kind after a calibration that found a field; RF_THRESH_NONE not cached; the
 *    dead-air rule (S1 review fix): after RF_PERS_RECAL_MS (2 s) without frames and since the last attempt
 *    rf_pers_run recalibrates, cached or not, never while frames flow; a cancelled recalibration runs no
 *    chunk and the next rf_pers_run re-applies before its chunk.
 * Variant fwtest_pers_switch_app (run.sh: -DRF2040_APP=1, the app image's rf_pers.c; M3-S6 review fix): the
 * shipped rf_pers_mf1_take_auth (the tag-off sniffer's drain, D-S6.5) on the real MF1 personality: the
 * emulator's auth ring of the RUNNING personality (the instance the 14A engine was handed) read in order,
 * the attempts lost before the oldest kept one reported once (n - MF1_EMUL_AUTH_LOG), false when empty,
 * for another personality, after a stop and for NULL.
 * c2-fix §2 T4 (this variant with -DRF2040_TAG_RSSI=1; every test above runs with the RSSI unavailable, i.e.
 * the v4 expectations, and fwtest_pers_switch_app_norssi builds the image without the ADC code): the RSSI
 * field gate end to end through rf_pers.c on C2 Zero NFC-A and V: no field -> low (malformed frames, silence;
 * V no longer alternates), field without frames -> high after RF_TAG_DEAF_MS (a deaf switch, counted), a
 * selection at high holds it, field loss -> low uncounted, the held-field alternation then a selection at
 * low; the /stats tagrssi fields (rssi_start / now / min / max / first_frame, field_ms, deaf_switches); a
 * Pico NFC-A session and FeliCa outside the gate (v4 rules) but with the RSSI diagnostics. */
#include <stdio.h>
#include <stdlib.h>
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
#include "rf2040_pins.h"
#include "rf_thresh_search.h"
#include "rf_tag_engine.h"
#include "felica_tag_engine.h"
#include "iso14b_tag_engine.h"
#include "iso15693_tag_engine.h"
#include "iso14a_picc.h"
#include "mf1_card.h"
#include "mf1_emul.h"   /* the auth ring (variant fwtest_pers_switch_app) */
#include "felica_card.h"
#include "iso14b_picc.h"
#include "iso15693_vicc.h"
#include "hal/rf_rssi.h"   /* RF2040_TAG_RSSI: the host stub (rf_rssi_test_set) */
#include "rf_tag_thr.h"    /* RF_TAG_DEAF_MS */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---- timer, carrier, threshold mocks ---- */
static uint32_t g_now = 1000u;
uint32_t time_us_32(void) { return g_now; }
void busy_wait_us_32(uint32_t us) { g_now += us; }
static int g_field_off, g_load_off;
void rf_field_off(void) { g_field_off++; }
void rf_load_off(void) { g_load_off++; }
static int g_cal_env, g_cal_14b, g_applies, g_async;
static uint16_t g_cal_ret = 700, g_applied;
/* the cancel hook (rf_thresh.h): a set predicate that returns true cuts the calibration short after
 * g_cal_cut_us, leaving the DAC at a probe duty (g_applied = 1) */
static bool (*g_cancel)(void);
static bool g_cancelled;
static uint32_t g_cal_cut_us = 30000u;
void rf_thresh_set_cancel(bool (*cancel)(void)) { g_cancel = cancel; }
bool rf_thresh_cancelled(void) { return g_cancelled; }
static uint16_t cal_model(int *count)
{
    (*count)++;
    g_cancelled = false;
    if (g_cancel != NULL && g_cancel()) {
        g_now += g_cal_cut_us;
        g_cancelled = true;
        g_applied = 1u;
        return RF_THRESH_NONE;
    }
    g_now += 142000u;   /* the full search (rf_thresh.h: <= ~142 ms) */
    g_applied = g_cal_ret == RF_THRESH_NONE ? (uint16_t)RF_DAC_DEFAULT : g_cal_ret;
    return g_cal_ret;
}
uint16_t rf_thresh_cal_tag_env(void) { return cal_model(&g_cal_env); }
uint16_t rf_thresh_cal_tag_env_14b(void) { return cal_model(&g_cal_14b); }
uint32_t rf_thresh_apply(uint16_t duty) { g_applies++; g_applied = duty; return 0u; }
void rf_thresh_apply_async(uint16_t duty) { g_async++; g_applied = duty; }

/* ---- engine mocks: PIO1 SM2 (one owner + divider) and PIO0 SM2 (env RX, one user) ---- */
enum { E14A, EFEL, E14B, E15, NENG };
#define DIV_FEL 11u
#define DIV_CHIP8 8u
#define DIV_CHIP16 16u
static bool g_ready[NENG];
static int g_inits[NENG], g_deinits[NENG], g_runs[NENG], g_refused;
static int g_sm2_owner = RF_TAG_SM2_NONE;
static uint32_t g_sm2_div;
static int g_env_user = -1;
static int g_sess_reset;
/* run script: frames of the next chunk (default 0); state the mock puts the PICC / VICC in */
static uint32_t g_next_frames;
static bool g_noise;
static bool g_a_silent, g_a_late;
enum a_frame { A_NONE, A_REQA, A_WUPA, A_SELECT, A_REPEAT_REQA, A_END_IDLE, A_END_HALT };
static enum a_frame g_a_frame;

static bool sm2_claim(int owner, uint32_t div)
{
    if (g_sm2_owner != RF_TAG_SM2_NONE && g_sm2_owner != owner) {
        g_refused++;
        return false;
    }
    g_sm2_owner = owner;
    g_sm2_div = div;
    return true;
}
static bool env_claim(int e)
{
    if (g_env_user >= 0 && g_env_user != e) {
        g_refused++;
        return false;
    }
    g_env_user = e;
    return true;
}

bool rf_tag_engine_init(void)
{
    g_inits[E14A]++;
    g_ready[E14A] = true;
    return true;
}
bool felica_tag_engine_init(void)
{
    g_inits[EFEL]++;
    if (g_ready[EFEL]) {
        return true;
    }
    if (!sm2_claim(RF_TAG_SM2_FELICA, DIV_FEL)) {
        return false;
    }
    return g_ready[EFEL] = true;
}
bool felica_tag_engine_deinit(void)
{
    g_deinits[EFEL]++;
    if (!g_ready[EFEL]) {
        return false;
    }
    g_ready[EFEL] = false;
    if (g_sm2_owner == RF_TAG_SM2_FELICA) {
        g_sm2_owner = RF_TAG_SM2_NONE;
    }
    return true;
}
bool iso14b_tag_engine_init(void)
{
    g_inits[E14B]++;
    if (g_ready[E14B]) {
        return true;
    }
    if (!sm2_claim(RF_TAG_SM2_CHIP8, DIV_CHIP8) || !env_claim(E14B)) {
        return false;
    }
    return g_ready[E14B] = true;
}
bool iso14b_tag_engine_deinit(void)
{
    g_deinits[E14B]++;
    if (!g_ready[E14B]) {
        return false;
    }
    g_ready[E14B] = false;
    if (g_sm2_owner == RF_TAG_SM2_CHIP8) {
        g_sm2_owner = RF_TAG_SM2_NONE;
    }
    if (g_env_user == E14B) {
        g_env_user = -1;
    }
    return true;
}
bool iso15693_tag_engine_init(void)
{
    g_inits[E15]++;
    if (g_ready[E15]) {
        return true;
    }
    if (!sm2_claim(RF_TAG_SM2_CHIP16, DIV_CHIP16) || !env_claim(E15)) {
        return false;
    }
    return g_ready[E15] = true;
}
bool iso15693_tag_engine_deinit(void)
{
    g_deinits[E15]++;
    if (!g_ready[E15]) {
        return false;
    }
    g_ready[E15] = false;
    if (g_sm2_owner == RF_TAG_SM2_CHIP16) {
        g_sm2_owner = RF_TAG_SM2_NONE;
    }
    if (g_env_user == E15) {
        g_env_user = -1;
    }
    return true;
}
void felica_tag_engine_session_reset(void) { g_sess_reset++; }

static iso14a_picc_t *g_picc;
static iso14b_picc_t *g_b14;
static iso15693_vicc_t *g_vicc;
static uint32_t take_frames(uint32_t chunk_us)
{
    g_now += chunk_us;
    const uint32_t f = g_next_frames;
    g_next_frames = 0;
    return f;
}
rf_status_t rf_tag_engine_run(iso14a_picc_t *picc, uint32_t duration_us, rf_tag_stats_t *st)
{
    g_runs[E14A]++;
    g_picc = picc;
    memset(st, 0, sizeof *st);
    if (!g_ready[E14A] || g_sm2_owner != RF_TAG_SM2_NONE) {   /* the 14A engine never runs beside an SM2 user */
        return RF_PARAM;
    }
    st->frames = take_frames(duration_us);
    if (g_a_frame != A_NONE) {
        if (g_a_frame == A_END_IDLE || g_a_frame == A_END_HALT) {
            /* A complete activation and read followed by a silent command. */
            picc->state = g_a_frame == A_END_HALT ? ISO14A_PICC_HALT : ISO14A_PICC_IDLE;
            st->frames = 6u;
            st->answered = 5u;
            g_a_frame = A_NONE;
            return RF_OK;
        }
        /* Exercise the real ATQA / SAK commit path at receive boundaries. */
        const uint32_t cmd = g_a_frame == A_WUPA ? 0x52u : 0x26u;
        const bool sel = g_a_frame == A_SELECT;
        const uint32_t *bits = sel ? picc->fx_sel[picc->level - 1u] : &cmd;
        iso14a_picc_resp_t resp;
        const bool prepared = iso14a_picc_prepare_fast(picc, bits, sel ? 81u : 7u, &resp);
        if (g_a_frame == A_REPEAT_REQA) {
            const uint8_t reqa = 0x26u;
            iso14a_picc_prepare(picc, &reqa, 7u, RF_OK, &resp);
            CHECK(!prepared && !resp.nbits && picc->state == ISO14A_PICC_IDLE, "repeated REQA abandons READY");
        } else {
            CHECK(prepared, "PICC accepts scripted frame %u in state %u", g_a_frame, picc->state);
        }
        iso14a_picc_commit(picc, prepared && !g_a_late);
        st->answered = prepared && !g_a_late;
        st->late = prepared && g_a_late;
        g_a_frame = A_NONE;
        return RF_OK;
    }
    if (g_noise) { st->rx_errors = st->frames; return RF_OK; }
    if (g_a_silent) return RF_OK;
    if (g_a_late) { st->late = st->frames; return RF_OK; }
    if (st->frames) {
        picc->state = ISO14A_PICC_ACTIVE;
        st->answered = st->frames;
        st->overruns = 1;
    }
    return RF_OK;
}
rf_status_t felica_tag_engine_run(uint32_t duration_us, felica_tag_stats_t *st)
{
    g_runs[EFEL]++;
    memset(st, 0, sizeof *st);
    if (!g_ready[EFEL] || g_sm2_owner != RF_TAG_SM2_FELICA) {
        return RF_PARAM;
    }
    st->frames = take_frames(duration_us);
    st->answered = st->frames;
    return RF_OK;
}
rf_status_t iso14b_tag_engine_run(iso14b_picc_t *picc, uint32_t duration_us, iso14b_tag_stats_t *st)
{
    g_runs[E14B]++;
    g_b14 = picc;
    memset(st, 0, sizeof *st);
    if (!g_ready[E14B] || g_sm2_owner != RF_TAG_SM2_CHIP8 || g_sm2_div != DIV_CHIP8 || g_env_user != E14B) {
        return RF_PARAM;
    }
    st->frames = take_frames(duration_us);
    if (st->frames) {
        picc->state = ISO14B_ST_ACTIVE;
        st->late = 2;
    }
    return RF_OK;
}
static bool g_v_write;
rf_status_t iso15693_tag_engine_run(iso15693_vicc_t *v, uint32_t duration_us, iso15693_tag_stats_t *st)
{
    g_runs[E15]++;
    g_vicc = v;
    memset(st, 0, sizeof *st);
    if (!g_ready[E15] || g_sm2_owner != RF_TAG_SM2_CHIP16 || g_sm2_div != DIV_CHIP16 || g_env_user != E15) {
        return RF_PARAM;
    }
    st->frames = take_frames(duration_us);
    if (g_noise) { st->crc_err = st->frames; return RF_OK; }
    if (st->frames) {
        v->state = ISO15693_ST_QUIET;
        st->field_resets = 1;   /* an engine field gap: passed through */
        st->rx_overrun = 3;
    }
    if (g_v_write) {   /* a Write Single Block the VICC committed */
        v->card->mem[4] = 0xAB;
        g_v_write = false;
    }
    return RF_OK;
}

/* ---- images ---- */
enum { P_NTAG, P_MF1, P_MF1_4K, P_FEL, P_CHINA2, P_15693, P_15693_80, NP };
static const char *const pname[NP] = { "NTAG215", "MF1 1K", "MF1 4K 7B", "FeliCa", "CHINA_II", "15693", "iSLIX2" };
static uint8_t g_img[NP][RF_IMG_SLOT_MAX];
static uint32_t g_len[NP];
static rf_pers_desc_t g_desc[NP];
static const int eng_of[NP] = { E14A, E14A, E14A, EFEL, E14B, E15, E15 };
static const rf_pers_kind_t kind_of[NP] = { RF_PERS_NTAG, RF_PERS_MF1, RF_PERS_MF1, RF_PERS_FELICA, RF_PERS_CHINA2,
                                            RF_PERS_ISO15, RF_PERS_ISO15 };

static void build_images(void)
{
    static const uint16_t mode[NP] = { 0x0002, 0x0004, 0x0007, 0x0200, 0x0020, 0x000B, 0x000A };
    for (int p = 0; p < NP; p++) {
        CHECK(rf_pers_lookup(mode[p], p == P_FEL ? 0x0009 : 0, &g_desc[p]) && g_desc[p].kind == kind_of[p],
              "lookup %s", pname[p]);
        memset(g_img[p], 0xFF, RF_IMG_SLOT_MAX);
    }
    /* NTAG215 */
    uint8_t *n = g_img[P_NTAG];
    memset(n, 0, 135u * 4u);
    const uint8_t uid[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    n[0] = uid[0]; n[1] = uid[1]; n[2] = uid[2]; n[3] = (uint8_t)(0x88 ^ uid[0] ^ uid[1] ^ uid[2]);
    memcpy(n + 4, uid + 3, 4);
    n[8] = (uint8_t)(uid[3] ^ uid[4] ^ uid[5] ^ uid[6]);
    n[12] = 0xE1; n[13] = 0x10; n[14] = 0x3E; n[15] = 0x00;
    for (unsigned i = 16; i < 130u * 4u; i++) n[i] = (uint8_t)(i * 13u);
    g_len[P_NTAG] = 135u * 4u;
    /* MF1 */
    static mf1_card_t card;
    const uint8_t u4[4] = { 0xDE, 0xAD, 0xBE, 0xEF }, u7[7] = { 0x04, 1, 2, 3, 4, 5, 6 };
    CHECK(mf1_card_default(&card, MF1_TYPE_1K, u4, 4), "MF1 1K card");
    memcpy(g_img[P_MF1], card.blocks, 64u * 16u);
    g_img[P_MF1][16 + 3] = 0x5A;
    g_len[P_MF1] = 64u * 16u;
    CHECK(mf1_card_default(&card, MF1_TYPE_4K, u7, 7), "MF1 4K card");
    memcpy(g_img[P_MF1_4K], card.blocks, 256u * 16u);
    g_img[P_MF1_4K][200 * 16 + 1] = 0xA5;
    g_len[P_MF1_4K] = 256u * 16u;
    /* FeliCa */
    static uint8_t user[15 * 16], sysb[9 * 16];
    for (unsigned i = 0; i < sizeof user; i++) user[i] = (uint8_t)(i * 3u + 1u);
    memset(sysb, 0, sizeof sysb);
    sysb[2 * 16 + 8] = 0x00; sysb[2 * 16 + 9] = 0x7B;   /* ID block: DFC */
    sysb[6 * 16 + 0] = 0x12; sysb[6 * 16 + 1] = 0x34;   /* CKV */
    for (unsigned i = 0; i < 16; i++) sysb[7 * 16 + i] = (uint8_t)(0xC0 + i);   /* CK */
    const uint8_t idm[8] = { 0x01, 0x2E, 3, 4, 5, 6, 7, 8 }, pmm[8] = { 0x00, 0xF1, 0, 0, 0, 1, 0x43, 0 };
    g_len[P_FEL] = rf_img_felica_put(g_img[P_FEL], RF_IMG_SLOT_MAX, idm, pmm, 0x88B4, user, sysb);
    CHECK(g_len[P_FEL] == RF_IMG_FEL_LEN, "FeliCa image");
    /* CHINA_II */
    const uint8_t cu[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
    g_len[P_CHINA2] = rf_img_china2_put(g_img[P_CHINA2], RF_IMG_SLOT_MAX, cu);
    /* 15693: SLIX 28 blocks (E0 04 01 00), iSLIX2 80 blocks (E0 04 01 08) */
    static uint8_t mem[80 * 4];
    for (unsigned i = 0; i < sizeof mem; i++) mem[i] = (uint8_t)(i * 7u + 1u);
    const uint8_t vu[8] = { 0x10, 0x20, 0x30, 0x40, 0x00, 0x01, 0x04, 0xE0 };
    const uint8_t vu80[8] = { 0x10, 0x20, 0x30, 0x41, 0x08, 0x01, 0x04, 0xE0 };
    g_len[P_15693] = rf_img_15693_put(g_img[P_15693], RF_IMG_SLOT_MAX, vu, 0x5A, 0xA5, mem, 28);
    g_len[P_15693_80] = rf_img_15693_put(g_img[P_15693_80], RF_IMG_SLOT_MAX, vu80, 0x00, 0x01, mem, 80);
    CHECK(g_len[P_15693] == rf_img_15693_len(28) && g_len[P_15693_80] == rf_img_15693_len(80), "15693 images");
}

static int sm2_of(int e)
{
    return e == EFEL ? RF_TAG_SM2_FELICA : e == E14B ? RF_TAG_SM2_CHIP8 : e == E15 ? RF_TAG_SM2_CHIP16 : RF_TAG_SM2_NONE;
}

static uint8_t g_exp[RF_IMG_SLOT_MAX], g_exp2[RF_IMG_SLOT_MAX];

/* export of a loaded personality p vs its image */
static void check_export(int p)
{
    memset(g_exp, 0xEE, sizeof g_exp);
    const uint32_t n = rf_pers_export(g_exp, sizeof g_exp);
    if (p != P_FEL) {
        CHECK(n == g_len[p] && memcmp(g_exp, g_img[p], n) == 0, "%s: export = image (%u bytes, want %u)", pname[p],
              (unsigned)n, (unsigned)g_len[p]);
        return;
    }
    CHECK(n == RF_IMG_FEL_LEN && memcmp(g_exp, g_img[p], RF_IMG_FEL_HDR) == 0, "FeliCa export header");
    bool users = true;
    for (uint8_t b = 0; b < RF_IMG_FEL_USER; b++) {
        users = users && memcmp(g_exp + rf_img_felica_block_off(b), g_img[p] + rf_img_felica_block_off(b), 16) == 0;
    }
    CHECK(users, "FeliCa export user blocks");
    CHECK(memcmp(g_exp + rf_img_felica_block_off(0x87), g_img[p] + rf_img_felica_block_off(0x87), 16) == 0 &&
              memcmp(g_exp + rf_img_felica_block_off(0x86), g_img[p] + rf_img_felica_block_off(0x86), 2) == 0,
          "FeliCa export CK / CKV");
}

static void test_switch(void)
{
    int order[NP * 3 + 1];
    int k = 0;
    /* every (from, to) pair: p -> q for all p != q, three rounds */
    int prev = -1;
    for (int round = 0; round < 3; round++) {
        for (int p = 0; p < NP; p++) {
            for (int q = 0; q < NP; q++) {
                if (p == q) {
                    continue;
                }
                const int seq[2] = { p, q };
                for (int s = 0; s < 2; s++) {
                    const int x = seq[s];
                    int deinit_before[NENG];
                    memcpy(deinit_before, g_deinits, sizeof deinit_before);
                    const int fo = g_field_off, lo = g_load_off;
                    const rf_status_t st = rf_pers_start(&g_desc[x], g_img[x], g_len[x]);
                    CHECK(st == RF_OK, "%s -> %s: start %d (refused claims %d)", prev >= 0 ? pname[prev] : "-",
                          pname[x], st, g_refused);
                    CHECK(g_field_off == fo + 1 && g_load_off == lo + 1, "field + load off at the start");
                    CHECK(rf_pers_running() && rf_pers_loaded() == kind_of[x], "%s running", pname[x]);
                    const int e = eng_of[x];
                    CHECK(g_ready[e] && g_sm2_owner == sm2_of(e), "%s: engine ready, SM2 owner %d", pname[x],
                          g_sm2_owner);
                    if (e == E14B || e == E15) {
                        CHECK(g_env_user == e && g_sm2_div == (e == E14B ? DIV_CHIP8 : DIV_CHIP16), "%s: env, divider",
                              pname[x]);
                    } else {
                        CHECK(g_env_user < 0, "%s: env free", pname[x]);
                    }
                    if (e == EFEL) {
                        CHECK(g_sm2_div == DIV_FEL, "FeliCa divider");
                    }
                    for (int o = 0; o < NENG; o++) {
                        const bool changed = prev >= 0 && eng_of[prev] != e && o == eng_of[prev] && o != E14A;   /* 14A: nothing to release */
                        CHECK(g_deinits[o] == deinit_before[o] + (changed ? 1 : 0), "%s -> %s: deinit of engine %d",
                              prev >= 0 ? pname[prev] : "-", pname[x], o);
                        if (o != e) {
                            CHECK(!g_ready[o] || o == E14A, "%s: engine %d not ready", pname[x], o);
                        }
                    }
                    /* one chunk with a frame on the right engine */
                    int runs[NENG];
                    memcpy(runs, g_runs, sizeof runs);
                    rf_pers_stats_t acc = { 0 };
                    g_next_frames = 2;
                    CHECK(rf_pers_run(1000, &acc) == RF_OK && acc.chunks == 1 && acc.frames == 2, "%s: run", pname[x]);
                    for (int o = 0; o < NENG; o++) {
                        CHECK(g_runs[o] == runs[o] + (o == e ? 1 : 0), "%s: run reached engine %d", pname[x], o);
                    }
                    check_export(x);
                    prev = x;
                }
            }
        }
        order[k++] = round;
    }
    (void)order;
    CHECK(g_refused == 0, "no refused SM2 / env claim (%d)", g_refused);
    /* NTAG <-> MF1: the 14A engine is kept (no deinit), the 14A engine never ran beside an SM2 owner */
    const int d0 = g_deinits[EFEL] + g_deinits[E14B] + g_deinits[E15];
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "NTAG");
    const int d1 = g_deinits[EFEL] + g_deinits[E14B] + g_deinits[E15];
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK &&
              rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK &&
              g_deinits[EFEL] + g_deinits[E14B] + g_deinits[E15] == d1, "NTAG <-> MF1 keeps the engine");
    (void)d0;
    /* same kind again: no deinit */
    CHECK(rf_pers_start(&g_desc[P_15693], g_img[P_15693], g_len[P_15693]) == RF_OK, "15693");
    const int d15 = g_deinits[E15];
    CHECK(rf_pers_start(&g_desc[P_15693_80], g_img[P_15693_80], g_len[P_15693_80]) == RF_OK && g_deinits[E15] == d15,
          "15693 -> iSLIX2 keeps the engine");
}

static void test_refusals(void)
{
    CHECK(rf_pers_start(&g_desc[P_CHINA2], g_img[P_CHINA2], g_len[P_CHINA2]) == RF_OK, "CHINA_II");
    int inits[NENG], deinits[NENG];
    memcpy(inits, g_inits, sizeof inits);
    memcpy(deinits, g_deinits, sizeof deinits);
    /* a short MF1 image */
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], 100) == RF_PARAM && !rf_pers_running(), "short image");
    /* a blank NTAG slot */
    static uint8_t blank[RF_IMG_SLOT_MAX];
    memset(blank, 0xFF, sizeof blank);
    CHECK(rf_pers_start(&g_desc[P_NTAG], blank, sizeof blank) == RF_PARAM, "blank image");
    rf_pers_desc_t d = g_desc[P_NTAG];
    d.kind = RF_PERS_SNIFF_MF1;
    CHECK(rf_pers_start(&d, g_img[P_NTAG], g_len[P_NTAG]) == RF_PARAM, "SNIFF_MF1 is S6's");
    d.kind = (rf_pers_kind_t)99;
    CHECK(rf_pers_start(&d, g_img[P_NTAG], g_len[P_NTAG]) == RF_PARAM, "unknown kind");
    CHECK(rf_pers_start(NULL, g_img[P_NTAG], g_len[P_NTAG]) == RF_PARAM, "NULL desc");
    CHECK(rf_pers_start(&g_desc[P_NTAG], NULL, 0) == RF_PARAM, "NULL image");
    CHECK(memcmp(inits, g_inits, sizeof inits) == 0 && memcmp(deinits, g_deinits, sizeof deinits) == 0,
          "refused starts touch no engine");
    CHECK(rf_pers_run(1000, NULL) == RF_PARAM, "no session after a refused start");
    CHECK(rf_pers_loaded() == RF_PERS_CHINA2, "the loaded personality stays (export)");
    /* Mode 0x0000: stop only */
    CHECK(rf_pers_start(&g_desc[P_CHINA2], g_img[P_CHINA2], g_len[P_CHINA2]) == RF_OK && rf_pers_running(), "again");
    rf_pers_desc_t none;
    CHECK(rf_pers_lookup(0x0000, 0, &none) && rf_pers_start(&none, NULL, 0) == RF_OK && !rf_pers_running(), "stop row");
    rf_pers_stop();
    CHECK(!rf_pers_running() && rf_pers_run(10, NULL) == RF_PARAM, "stopped");
}

/* chunks of chunk_us (idle_run: 200 ms); frames[i] = frames of chunk i; want_reset[i]: an idle reset after it */
static void idle_run_us(int p, uint32_t chunk_us, const uint32_t *frames, int n, const int *want_reset,
                       const char *what)
{
    CHECK(rf_pers_start(&g_desc[p], g_img[p], g_len[p]) == RF_OK, "%s start", what);
    rf_pers_stats_t acc = { 0 };
    int resets = 0, sess0 = g_sess_reset;
    for (int i = 0; i < n; i++) {
        g_next_frames = frames[i];
        const uint32_t fr0 = acc.field_resets;
        CHECK(rf_pers_run(chunk_us, &acc) == RF_OK, "%s chunk %d", what, i);
        uint32_t engine_fr = 0;
        if (p >= P_15693 && frames[i]) {
            engine_fr = 1;   /* the mock's engine field gap */
        }
        const bool reset = acc.field_resets - fr0 - engine_fr == 1u;
        CHECK(reset == (want_reset[i] != 0), "%s chunk %d: idle reset %d, want %d", what, i, reset, want_reset[i]);
        if (reset) {
            resets++;
            switch (p) {
            case P_NTAG:
            case P_MF1: CHECK(g_picc->state == ISO14A_PICC_IDLE, "%s: PICC reset", what); break;
            case P_CHINA2: CHECK(g_b14->state == ISO14B_ST_IDLE, "%s: PICC reset", what); break;
            case P_15693: CHECK(g_vicc->state == ISO15693_ST_READY, "%s: VICC reset", what); break;
            case P_FEL: CHECK(g_sess_reset == sess0 + resets, "%s: session reset", what); break;
            default: break;
            }
        } else if (frames[i] && p != P_FEL) {
            const bool active = p == P_CHINA2 ? g_b14->state == ISO14B_ST_ACTIVE
                              : p == P_15693  ? g_vicc->state == ISO15693_ST_QUIET
                                              : g_picc->state == ISO14A_PICC_ACTIVE;
            CHECK(active, "%s chunk %d: state kept", what, i);
        }
    }
    CHECK(acc.chunks == (uint32_t)n, "%s: chunks", what);
}

static void idle_run(int p, const uint32_t *frames, int n, const int *want_reset, const char *what)
{
    idle_run_us(p, 200000u, frames, n, want_reset, what);
}

static void test_idle(void)
{
    /* 14A, 300 ms: frame, idle 200 (no), idle 400 (reset), idle (done), frame, idle, idle (reset) */
    const uint32_t f14a[] = { 1, 0, 0, 0, 1, 0, 0, 0 };
    const int r14a[] = { 0, 0, 1, 0, 0, 0, 1, 0 };
    idle_run(P_NTAG, f14a, 8, r14a, "NTAG");
    idle_run(P_MF1, f14a, 8, r14a, "MF1");
    /* 1000 ms engines: reset at the 5th idle chunk after the last frame */
    const uint32_t f1s[] = { 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0 };
    const int r1s[] = { 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1 };
    idle_run(P_FEL, f1s, 13, r1s, "FeliCa");
    idle_run(P_CHINA2, f1s, 13, r1s, "CHINA_II");
    idle_run(P_15693, f1s, 13, r1s, "15693");
    /* the start counts as activity: no frame at all -> reset once after the idle time */
    const uint32_t f0[] = { 0, 0, 0 };
    const int r0[] = { 0, 1, 0 };
    idle_run(P_NTAG, f0, 3, r0, "NTAG from the start");
    /* the exact limits: 150 ms chunks reach 300 ms at the 2nd idle chunk, 250 ms chunks 1000 ms at the 4th */
    const uint32_t f150[] = { 1, 0, 0, 0 };
    const int r150[] = { 0, 0, 1, 0 };
    idle_run_us(P_MF1, 150000u, f150, 4, r150, "MF1 150 ms chunks");
    const uint32_t f250[] = { 1, 0, 0, 0, 0, 0 };
    const int r250[] = { 0, 0, 0, 0, 1, 0 };
    idle_run_us(P_FEL, 250000u, f250, 6, r250, "FeliCa 250 ms chunks");
    idle_run_us(P_CHINA2, 250000u, f250, 6, r250, "CHINA_II 250 ms chunks");
    idle_run_us(P_15693, 250000u, f250, 6, r250, "15693 250 ms chunks");
    /* stats accumulation */
    CHECK(rf_pers_start(&g_desc[P_15693], g_img[P_15693], g_len[P_15693]) == RF_OK, "15693");
    rf_pers_stats_t acc = { 7, 0, 0, 0, 0, 0 };
    g_next_frames = 5;
    (void)rf_pers_run(1000, &acc);
    CHECK(acc.chunks == 8 && acc.frames == 5 && acc.rx_overrun == 3 && acc.field_resets == 1, "15693 stats");
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "NTAG");
    memset(&acc, 0, sizeof acc);
    g_next_frames = 4;
    (void)rf_pers_run(1000, &acc);
    CHECK(acc.frames == 4 && acc.answered == 4 && acc.rx_overrun == 1, "14A stats: overruns -> rx_overrun");
}

static void test_own_copies(void)
{
    static uint8_t tmp[RF_IMG_SLOT_MAX];
    for (int p = 0; p < NP; p++) {
        memcpy(tmp, g_img[p], g_len[p]);
        CHECK(rf_pers_start(&g_desc[p], tmp, g_len[p]) == RF_OK, "%s", pname[p]);
        for (uint32_t i = 0; i < g_len[p]; i++) {
            tmp[i] ^= 0x5Au;   /* the staging window / FILE buffer changes after the start */
        }
        check_export(p);
        if (p == P_CHINA2) {
            CHECK(g_b14 == NULL || g_b14->card != NULL, "CHINA_II card");
        }
    }
    /* 15693: the VICC memory is this file's; an engine write lands in the export */
    memcpy(tmp, g_img[P_15693], g_len[P_15693]);
    CHECK(rf_pers_start(&g_desc[P_15693], tmp, g_len[P_15693]) == RF_OK, "15693");
    g_v_write = true;
    (void)rf_pers_run(1000, NULL);
    CHECK(g_vicc->card->mem < tmp || g_vicc->card->mem >= tmp + sizeof tmp, "VICC memory is not the caller's");
    const uint32_t n = rf_pers_export(g_exp, sizeof g_exp);
    CHECK(n == g_len[P_15693] && g_exp[RF_IMG_15693_HDR + 4] == 0xAB &&
              memcmp(g_exp + RF_IMG_15693_HDR + 5, g_img[P_15693] + RF_IMG_15693_HDR + 5, n - RF_IMG_15693_HDR - 5) == 0,
          "15693 export carries the write");
    /* CHINA_II: the card's UID pointer is this file's */
    memcpy(tmp, g_img[P_CHINA2], 8);
    CHECK(rf_pers_start(&g_desc[P_CHINA2], tmp, 8) == RF_OK, "CHINA_II");
    g_next_frames = 0;
    (void)rf_pers_run(1000, NULL);
    memset(tmp, 0, 8);
    CHECK(rf_pers_export(g_exp, sizeof g_exp) == 8u && memcmp(g_exp, g_img[P_CHINA2], 8) == 0, "CHINA_II own UID");
    CHECK(rf_pers_export(g_exp, 7) == 0u && rf_pers_export(NULL, 100) == 0u, "export: small / NULL");
    /* FeliCa: export(start(export)) == export */
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK, "FeliCa");
    const uint32_t n1 = rf_pers_export(g_exp, sizeof g_exp);
    CHECK(rf_pers_start(&g_desc[P_FEL], g_exp, n1) == RF_OK, "FeliCa from its export");
    const uint32_t n2 = rf_pers_export(g_exp2, sizeof g_exp2);
    CHECK(n1 == n2 && memcmp(g_exp, g_exp2, n1) == 0, "FeliCa export is a fixed point");
}

static void test_threshold(void)
{
    /* a fresh process state is not available: the kinds were calibrated above with g_cal_ret 700.
     * 14A: the startup duty, no calibration */
    int e0 = g_cal_env, b0 = g_cal_14b;
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK && g_applied == RF_DAC_DEFAULT &&
              g_cal_env == e0 && g_cal_14b == b0, "14A startup duty");
    /* cached kinds: applied, no calibration */
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_applied == 700 && g_cal_env == e0,
          "FeliCa cached");
    CHECK(rf_pers_start(&g_desc[P_CHINA2], g_img[P_CHINA2], g_len[P_CHINA2]) == RF_OK && g_applied == 700 &&
              g_cal_14b == b0, "CHINA_II cached");
}

/* run first (a fresh threshold cache): NONE is not cached, retried every 2 s from rf_pers_run */
static void test_threshold_none(void)
{
    g_cal_ret = RF_THRESH_NONE;
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_cal_env == 1, "FeliCa calibrates");
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_cal_env == 2, "NONE not cached");
    for (int i = 0; i < 9; i++) {   /* 9 x 200 ms = 1.8 s: no retry yet */
        (void)rf_pers_run(200000u, NULL);
    }
    CHECK(g_cal_env == 2, "no retry before 2 s");
    (void)rf_pers_run(200000u, NULL);   /* 2.0 s */
    (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == 3, "retry after 2 s (%d)", g_cal_env);
    g_cal_ret = 700;
    for (int i = 0; i < 10; i++) {
        (void)rf_pers_run(200000u, NULL);
    }
    CHECK(g_cal_env == 4, "the retry that finds a field caches (%d)", g_cal_env);
    for (int i = 0; i < 20; i++) {   /* frames flow: no recalibration (dead air: test_threshold_recal) */
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
    }
    CHECK(g_cal_env == 4, "no retries once cached while frames flow (%d)", g_cal_env);
    const int a = g_applies;
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_cal_env == 4 && g_applies == a + 1 &&
              g_applied == 700, "cached: applied");
    /* 15693 starts low; CHINA_II keeps the 14B calibration. */
    CHECK(rf_pers_start(&g_desc[P_15693], g_img[P_15693], g_len[P_15693]) == RF_OK && g_cal_env == 4 &&
              g_applied == RF_DAC_DEFAULT, "15693 low even when calibrating above the reader drive would miss");
    CHECK(rf_pers_start(&g_desc[P_CHINA2], g_img[P_CHINA2], g_len[P_CHINA2]) == RF_OK && g_cal_14b == 1 &&
              g_cal_env == 4, "CHINA_II: the 14B calibration");
    /* MF1 / NTAG never calibrate */
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK && g_cal_env == 4 && g_cal_14b == 1 &&
              g_applied == RF_DAC_DEFAULT, "MF1 startup duty");
    (void)rf_pers_run(3000000u, NULL);
    CHECK(g_cal_env == 4 && g_cal_14b == 1, "14A: no retry");
}

static bool g_want_cancel;
static bool want_cancel(void) { return g_want_cancel; }

/* S1 review fix: a cached tag threshold is re-validated in dead air: after RF_PERS_RECAL_MS (2 s) without
 * frames (and 2 s after the last attempt) rf_pers_run recalibrates before the chunk; while frames flow it
 * never does (a 142 ms calibration would make the card deaf mid-transaction). */
static void test_threshold_recal(void)
{
    g_cal_ret = 700;
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK, "recal: FeliCa");
    const int e0 = g_cal_env;
    for (int i = 0; i < 30; i++) {          /* 6 s of traffic: frames in every chunk */
        g_next_frames = 3u;
        (void)rf_pers_run(200000u, NULL);
    }
    CHECK(g_cal_env == e0, "no recalibration while frames flow (%d)", g_cal_env - e0);
    g_cal_ret = 820;                        /* the reader moved: the card hears nothing any more */
    for (int i = 0; i < 9; i++) (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == e0, "not before 2 s of dead air");
    (void)rf_pers_run(200000u, NULL);
    (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == e0 + 1 && g_applied == 820, "2 s of dead air: recalibrated (%d, applied %u)", g_cal_env - e0,
          g_applied);
    for (int i = 0; i < 9; i++) (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == e0 + 1, "the next attempt waits 2 s");
    for (int i = 0; i < 2; i++) (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == e0 + 2, "and comes 2 s later (%d)", g_cal_env - e0);
    /* the reader left (no field): the last good threshold stays applied, the cache is kept */
    g_cal_ret = RF_THRESH_NONE;
    for (int i = 0; i < 11; i++) (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == e0 + 3 && g_applied == 820, "no field: the cached 820 re-applied (applied %u)", g_applied);
    g_cal_ret = 700;
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_applied == 820 && g_cal_env == e0 + 3,
          "a start applies the cache (cheap switch)");
    /* the dead-air recalibration is cancellable (the dispatcher: a request is waiting): no chunk then,
     * the next rf_pers_run re-applies the cached duty before its chunk */
    rf_pers_set_cal_cancel(want_cancel);
    for (int i = 0; i < 11; i++) {
        g_next_frames = 1u;   /* traffic: no recalibration due */
        (void)rf_pers_run(200000u, NULL);
    }
    g_want_cancel = true;
    int runs = g_runs[EFEL], cal = g_cal_env;
    rf_pers_stats_t acc = { 0 };
    for (int i = 0; i < 9; i++) (void)rf_pers_run(200000u, &acc);
    CHECK(g_cal_env == cal && g_runs[EFEL] == runs + 9, "cancel: nothing due before 2 s of dead air");
    const uint32_t t0 = g_now;
    CHECK(rf_pers_run(200000u, &acc) == RF_OK && rf_pers_run(200000u, &acc) == RF_OK, "cancel: RF_OK");
    CHECK(g_cal_env == cal + 1 && g_cancelled, "cancel: the due recalibration started and was cancelled");
    CHECK(g_runs[EFEL] == runs + 10 && acc.chunks == 10u, "cancel: no chunk ran in the cancelled call (runs %d, chunks %u)",
          g_runs[EFEL] - runs, acc.chunks);
    CHECK(g_now - t0 <= 200000u + g_cal_cut_us, "cancel: the call returned after the cut, not after ~142 ms");
    g_want_cancel = false;
    const int ap = g_applies;
    (void)rf_pers_run(200000u, &acc);
    CHECK(g_applies == ap + 1 && g_applied == 820 && g_runs[EFEL] == runs + 11, "after a cancel: cached re-applied, chunk ran");
    CHECK(g_cal_env == cal + 1, "after a cancel: the next attempt waits 2 s");
    rf_pers_set_cal_cancel(NULL);
    /* 14A uses two fixed steps without full recalibration. */
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "recal: NTAG");
    for (int i = 0; i < 30; i++) (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == e0 + 4 && g_cal_14b == 1, "14A: no recalibration");

    /* Each chunk with frames resets the dead-air interval. After 71.6 minutes,
     * the old calibration timestamp itself wraps back into the last 2 s. */
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK, "recal: long session");
    const int before_wrap = g_cal_env;
    for (unsigned i = 0; i < 21465u; i++) {
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
    }
    for (unsigned i = 0; i < 10u; i++) (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == before_wrap, "no premature calibration across timer wrap");
    (void)rf_pers_run(200000u, NULL);
    CHECK(g_cal_env == before_wrap + 1, "long session still recalibrates after 2 s without frames");
}

/* S1 review fix: a FeliCa start clears the engine's field-session MAC state (SK, IV, RC|AUTH), so a new
 * image (or FeliCa again after another kind) never inherits the previous card's session while a reader
 * stays in the field; the flash-op pause (stop + resume) keeps it. */
static void test_felica_session(void)
{
    g_cal_ret = 700;
    int r0 = g_sess_reset;
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_sess_reset == r0 + 1,
          "FeliCa start: session reset (%d)", g_sess_reset - r0);
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_sess_reset == r0 + 2,
          "FeliCa -> FeliCa: session reset");
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK &&
              rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK && g_sess_reset == r0 + 3,
          "FeliCa -> NTAG -> FeliCa: session reset");
    r0 = g_sess_reset;
    g_next_frames = 1u;
    (void)rf_pers_run(200000u, NULL);
    rf_pers_stop();
    CHECK(rf_pers_resume() == RF_OK && g_sess_reset == r0, "pause / resume keeps the session");
}

/* Use a synthetic FILE record to exercise the
 * actual Lite-S card bound by rf_pers_start, independent of the RF HAL. */
static void test_felica_file(void)
{
    const uint8_t hdr[18] = { 2, 'R', 'F', '2', '0', '4', 0, 2,
                              0, 0xF1, 0, 0, 0, 1, 0x43, 0, 0x88, 0xB4 };
    uint8_t img[402] = { 0 }, resp[FELICA_RESP_MAX];
    memcpy(img, hdr, sizeof hdr);
    memcpy(img + 18, "RF2040 TEST 0002", 16);
    memcpy(img + 290, hdr, 8);
    img[299] = 0x78;
    memcpy(img + 306, hdr, 16);
    img[322] = 9; img[324] = 11;
    memcpy(img + 338, hdr + 16, 2);
    img[386] = img[387] = img[388] = img[390] = 0xFF;
    rf_pers_desc_t d;
    CHECK(rf_pers_lookup(0x0430, 0, &d) && d.src == RF_PERS_SRC_FILE && d.rec_size == sizeof img,
          "FILE Lite-S descriptor");
    CHECK(rf_pers_start(&d, img, sizeof img) == RF_OK && rf_pers_loaded() == RF_PERS_FELICA,
          "FILE Lite-S selected");
    const uint8_t poll[] = { 6, 0, 0x88, 0xB4, 1, 0 };
    CHECK(felica_process(poll, resp, NULL) == 20 && resp[1] == 1 && memcmp(resp + 2, hdr, 18) == 0,
          "Polling returns the file's IDm, PMm and system code");
    uint8_t read[16] = { 16, 6, [10] = 1, 11, 0, 1, 0x80, 0 };
    memcpy(read + 2, hdr, 8);
    CHECK(felica_process(read, resp, NULL) == 29 && !resp[10] && !resp[11] &&
          memcmp(resp + 13, "RF2040 TEST 0002", 16) == 0, "read block zero");
    CHECK(rf_pers_export(g_exp, sizeof g_exp) == sizeof img && !memcmp(g_exp, img, sizeof img),
          "canonical Lite-S image round trips exactly");
    uint8_t write[32] = { 32, 8, [10] = 1, 9, 0, 1, 0x80, 13 };
    memcpy(write + 2, hdr, 8);
    memset(write + 16, 0xA5, 16);
    CHECK(felica_process(write, resp, NULL) == 12 && !resp[10] && !resp[11], "reader writes block 13");
    memcpy(img + 18 + 13 * 16, write + 16, 16);
    rf_pers_stop();
    CHECK(rf_pers_export(g_exp, sizeof g_exp) == sizeof img && !memcmp(g_exp, img, sizeof img),
          "explicit export captures a live block update and preserves the rest");
}

/* rf_pers_resume (§3.3 pause, review fix S1 finding 16). With nothing loaded: RF_PARAM, nothing runs (main
 * calls this first). After a stop: the same engine (no init / deinit), the same RAM state (PICC / VICC
 * state, FeliCa session, export bytes), no calibration, and the idle clock restarts: 5 s spent stopped do
 * not count as idle time (the first 200 ms chunk after the resume has no idle reset). */
static void test_resume_none(void)
{
    CHECK(rf_pers_loaded() == RF_PERS_NONE && rf_pers_resume() == RF_PARAM && !rf_pers_running(),
          "resume with nothing loaded: RF_PARAM");
    CHECK(rf_pers_run(1000, NULL) == RF_PARAM, "and nothing runs");
}

static void test_resume(void)
{
    static const int ps[] = { P_NTAG, P_MF1, P_FEL, P_CHINA2, P_15693 };
    g_cal_ret = 700;
    for (unsigned k = 0; k < sizeof ps / sizeof ps[0]; k++) {
        const int p = ps[k];
        CHECK(rf_pers_start(&g_desc[p], g_img[p], g_len[p]) == RF_OK, "%s start", pname[p]);
        g_next_frames = 1u;
        CHECK(rf_pers_run(200000u, NULL) == RF_OK, "%s run", pname[p]);
        const uint32_t n1 = rf_pers_export(g_exp, sizeof g_exp);
        int inits[NENG], deinits[NENG];
        memcpy(inits, g_inits, sizeof inits);
        memcpy(deinits, g_deinits, sizeof deinits);
        const int cal0 = g_cal_env + g_cal_14b, sess0 = g_sess_reset;
        rf_pers_stop();
        CHECK(!rf_pers_running() && rf_pers_run(200000u, NULL) == RF_PARAM, "%s stopped", pname[p]);
        g_now += 5000000u;   /* 5 s stopped: beyond every idle time and RF_PERS_RECAL_MS */
        CHECK(rf_pers_resume() == RF_OK && rf_pers_running() && rf_pers_loaded() == kind_of[p], "%s resume",
              pname[p]);
        rf_pers_stats_t acc = { 0 };
        g_next_frames = 0;
        CHECK(rf_pers_run(200000u, &acc) == RF_OK && acc.chunks == 1u, "%s runs after the resume", pname[p]);
        CHECK(acc.field_resets == 0u, "%s: idle clock restarted (no idle reset after 5 s stopped)", pname[p]);
        CHECK(memcmp(inits, g_inits, sizeof inits) == 0 && memcmp(deinits, g_deinits, sizeof deinits) == 0,
              "%s: same engine (no init / deinit)", pname[p]);
        CHECK(g_cal_env + g_cal_14b == cal0 && g_sess_reset == sess0, "%s: no calibration, session kept", pname[p]);
        const bool active = p == P_FEL      ? true
                          : p == P_CHINA2   ? g_b14->state == ISO14B_ST_ACTIVE
                          : p == P_15693    ? g_vicc->state == ISO15693_ST_QUIET
                                            : g_picc->state == ISO14A_PICC_ACTIVE;
        CHECK(active, "%s: RAM state kept", pname[p]);
        const uint32_t n2 = rf_pers_export(g_exp2, sizeof g_exp2);
        CHECK(n1 == n2 && memcmp(g_exp, g_exp2, n1) == 0, "%s: export unchanged", pname[p]);
    }
    rf_pers_stop();
}

#if RF2040_APP
/* the auth ring as the tag path writes it (mf1_emul.c log_auth), on the emulator the engine was handed */
static void log_attempts(mf1_emul_t *e, uint32_t n, uint32_t first)
{
    for (uint32_t i = 0; i < n; i++) {
        mf1_auth_rec_t *r = &e->log[e->log_wr & (MF1_EMUL_AUTH_LOG - 1u)];
        memset(r, 0, sizeof *r);
        r->nt = 0x01000000u + first + i;
        r->nr_enc = 0xA0000000u + first + i;
        r->ar_enc = 0xB0000000u + first + i;
        r->block = (uint8_t)(first + i);
        r->keytype = (uint8_t)(((first + i) & 1u) ? MF1_KEY_B : MF1_KEY_A);
        r->nested = ((first + i) % 3u) == 2u;
        r->ok = ((first + i) & 2u) != 0u;
        e->log_wr++;
    }
}

static void test_mf1_take_auth(void)
{
    mf1_auth_rec_t a;
    uint32_t lost = 77u;
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "NTAG");
    CHECK(!rf_pers_mf1_take_auth(&a, &lost) && lost == 0u, "take_auth: NTAG running -> false, lost 0");
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK, "MF1");
    g_picc = NULL;
    (void)rf_pers_run(1000, NULL);
    CHECK(g_picc != NULL && g_picc->cfg.ctx != NULL, "the 14A engine was handed the MF1 emulator");
    if (g_picc == NULL || g_picc->cfg.ctx == NULL) return;
    mf1_emul_t *e = (mf1_emul_t *)g_picc->cfg.ctx;
    lost = 77u;
    CHECK(!rf_pers_mf1_take_auth(&a, &lost) && lost == 0u, "take_auth: empty ring -> false, lost 0");
    CHECK(!rf_pers_mf1_take_auth(NULL, &lost) && lost == 0u, "take_auth: NULL record -> false");
    /* 3 attempts: in order, nothing lost */
    log_attempts(e, 3u, 0u);
    for (uint32_t i = 0; i < 3u; i++) {
        lost = 77u;
        const bool ok = rf_pers_mf1_take_auth(&a, &lost);
        CHECK(ok && lost == 0u && a.nt == 0x01000000u + i && a.nr_enc == 0xA0000000u + i &&
                  a.ar_enc == 0xB0000000u + i && a.block == i, "take_auth %u: in order, lost 0 (lost %u nt %08x)",
              i, lost, a.nt);
    }
    CHECK(!rf_pers_mf1_take_auth(&a, &lost), "take_auth: drained");
    /* 11 attempts before a drain: 3 lost (reported once, with the oldest kept one), then the last 8 */
    log_attempts(e, 11u, 100u);
    for (uint32_t i = 0; i < 8u; i++) {
        lost = 77u;
        const bool ok = rf_pers_mf1_take_auth(&a, &lost);
        const uint32_t k = 100u + 3u + i;
        CHECK(ok && lost == (i == 0u ? 3u : 0u) && a.nt == 0x01000000u + k && a.block == (uint8_t)k &&
                  a.keytype == ((k & 1u) ? MF1_KEY_B : MF1_KEY_A) && a.nested == ((k % 3u) == 2u) &&
                  a.ok == ((k & 2u) != 0u),
              "take_auth after 11: record %u = attempt %u, lost %u (want %u)", i, a.nt - 0x01000000u, lost,
              i == 0u ? 3u : 0u);
    }
    CHECK(!rf_pers_mf1_take_auth(&a, &lost) && lost == 0u, "take_auth: drained after the 8");
    /* exactly 8: nothing lost */
    log_attempts(e, 8u, 200u);
    CHECK(rf_pers_mf1_take_auth(&a, &lost) && lost == 0u && a.nt == 0x01000000u + 200u, "8 attempts: none lost");
    unsigned rest = 0u;
    while (rf_pers_mf1_take_auth(&a, &lost)) rest++;
    CHECK(rest == 7u && a.nt == 0x01000000u + 207u, "8 attempts: all 8 in order (%u more)", rest);
    /* a stop keeps the personality loaded (rf_pers.h): its ring still drains; another personality: false */
    rf_pers_stop();
    log_attempts(e, 1u, 300u);
    CHECK(rf_pers_mf1_take_auth(&a, &lost) && lost == 0u && a.nt == 0x01000000u + 300u,
          "take_auth after the stop: the loaded MF1's ring still drains");
    log_attempts(e, 1u, 301u);
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "NTAG after MF1");
    CHECK(!rf_pers_mf1_take_auth(&a, &lost) && lost == 0u, "take_auth with NTAG loaded: false");
    rf_pers_stop();
}
#endif

static void test_idle_thresholds(void)
{
    rf_pers_diag_t d;
    const uint16_t unit = (RF_DAC_TOP + 1u) / 4096u;
    const uint32_t a_idle = RF_TAG_IDLE_RESET_MS * 1000u;
    const uint32_t v_idle = ISO15693_TAG_IDLE_RESET_MS * 1000u;
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "A start");
    const int blocking = g_applies, async_start = g_async;
    const uint16_t alternate = 950u * unit;
    const uint32_t start = g_now;
    rf_pers_diag_get(&d);
    const uint32_t switches_before = d.switches;
    CHECK(d.active && d.kind == RF_PERS_NTAG && d.start_us == start && d.start_duty == RF_DAC_DEFAULT &&
          d.duty == RF_DAC_DEFAULT && !d.session_switches && !d.frame_duty && !d.decode_duty && !d.reply_duty,
          "A starts with a fresh trace");

    g_noise = true;
    g_next_frames = 12u;
    (void)rf_pers_run(a_idle, NULL);
    rf_pers_diag_get(&d);
    CHECK(d.duty == RF_DAC_DEFAULT && d.frame_chunk_end_us == g_now && d.frame_duty == RF_DAC_DEFAULT &&
          !d.decode_duty && !d.reply_duty && !d.first_switch_duty, "malformed frames only latch first frame");

    g_noise = false;
    g_a_silent = true;
    g_next_frames = 12u;
    const uint32_t switch_us = g_now;
    (void)rf_pers_run(a_idle, NULL);
    rf_pers_diag_get(&d);
    CHECK(d.session_switches == 1u && d.first_switch_us == switch_us && d.first_switch_duty == alternate &&
          d.decode_chunk_end_us == g_now && d.decode_duty == alternate && !d.reply_duty,
          "switch and first successful decode before first reply");

    g_a_silent = false;
    g_a_late = true;
    g_next_frames = 1u;
    (void)rf_pers_run(a_idle, NULL);
    rf_pers_diag_get(&d);
    CHECK(d.session_switches == 2u && d.reply_chunk_end_us == g_now && d.reply_duty == RF_DAC_DEFAULT &&
          d.first_switch_us == switch_us && d.first_switch_duty == alternate,
          "silent decoded traffic cannot pin duty and a late reply latches an attempt");

    g_a_late = false;
#if RF_CARRIER_TAG_STEPPED   /* RF2040_APP on carrier C2 (config/rf2040_carrier.h) */
    const uint32_t switches = 2u;   /* C2: an isolated late attempt cannot force high */
    const uint16_t after_idle = RF_DAC_DEFAULT;
#else
    const uint32_t switches = 3u;
    const uint16_t after_idle = alternate;
#endif
    for (int i = 0; i < 6; i++) {
        g_next_frames = 1u;
        (void)rf_pers_run(a_idle, NULL);
        CHECK(g_applied == RF_DAC_DEFAULT, "A holds its duty during active exchanges");
    }
    (void)rf_pers_run(a_idle, NULL);
    CHECK(g_applied == RF_DAC_DEFAULT, "A active replies extend dwell");
    (void)rf_pers_run(a_idle, NULL);
    CHECK(g_applied == after_idle && g_applies == blocking && g_async == async_start + (int)switches,
          "A idle policy uses only asynchronous steps");

    const uint32_t reply_us = d.reply_chunk_end_us;
    rf_pers_stop();
    rf_pers_diag_get(&d);
    CHECK(!d.active && d.start_us == start && d.reply_chunk_end_us == reply_us && d.session_switches == switches,
          "stop retains the trace");
    CHECK(rf_pers_resume() == RF_OK, "A resume");
    rf_pers_diag_get(&d);
    CHECK(d.active && d.start_us == start && d.reply_chunk_end_us == reply_us && d.session_switches == switches,
          "resume retains the session");
    CHECK(rf_pers_start(&g_desc[P_15693], g_img[P_15693], g_len[P_15693]) == RF_OK, "V start");
    CHECK(g_applied == RF_DAC_DEFAULT && g_applies == blocking + 1, "V starts low and waits for settle");
    rf_pers_diag_get(&d);
    CHECK(d.active && d.kind == RF_PERS_ISO15 && d.start_duty == RF_DAC_DEFAULT && !d.session_switches &&
          !d.frame_duty && !d.decode_duty && !d.reply_duty && !d.first_switch_duty, "new session resets trace");
    CHECK(d.switches == switches_before + switches, "cumulative switch count survives a new start");
    const int v_async_start = g_async;
    const int e0 = g_cal_env;
    g_noise = true;
    g_next_frames = 4u;
    (void)rf_pers_run(v_idle, NULL);
    g_next_frames = 3u;   /* noise while the DAC slews */
    (void)rf_pers_run(v_idle, NULL);
    CHECK(g_applied == 880u * unit && g_cal_env == e0, "V malformed frames leave fallback enabled");
    g_noise = false;
    g_next_frames = 1u;
    (void)rf_pers_run(v_idle, NULL);
    CHECK(g_applied == RF_DAC_DEFAULT, "V returns low after transient noise");
    (void)rf_pers_run(v_idle, NULL);
    CHECK(g_applied == RF_DAC_DEFAULT, "V valid traffic holds setting");
    rf_pers_stats_t acc = { 0 };
    for (int i = 0; i < 5; ++i) {
        (void)rf_pers_run(v_idle, &acc);
        CHECK(g_applied == (i % 2 ? RF_DAC_DEFAULT : 880u * unit), "V alternates two duties");
    }
    CHECK(acc.chunks == 5u && g_cal_env == e0 && g_applies == blocking + 1 && g_async == v_async_start + 7,
          "V idle steps never block or probe ENV");
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK &&
          g_applies == blocking + 2 && g_applied == RF_DAC_DEFAULT, "A re-applies on switch from V high");
}

static void a_chunk(enum a_frame frame)
{
    g_a_frame = frame;
    g_next_frames = frame != A_NONE;
    CHECK(rf_pers_run(200000u, NULL) == RF_OK, "A receive chunk");
}

static void test_a_progress(bool c2)
{
    const uint16_t high = 950u * ((RF_DAC_TOP + 1u) / 4096u);
    rf_pers_diag_t d;
    for (int p = P_NTAG; p <= P_MF1; ++p) {
        CHECK(rf_pers_start(&g_desc[p], g_img[p], g_len[p]) == RF_OK && g_applied == RF_DAC_DEFAULT,
              "%s starts low", pname[p]);
        const uint32_t start = g_now;
        /* An uninterrupted stream of successfully transmitted ATQAs, but
         * never a SELECT. C2 gets one grace chunk per duty. */
        for (unsigned i = 0; i < 7u; ++i) {
            a_chunk(c2 && i % 3u == 0u ? A_REQA : A_WUPA);
            CHECK(g_applied == (c2 && i >= 3u && i < 6u ? high : RF_DAC_DEFAULT),
                  "%s ATQA-only trace, chunk %u", pname[p], i);
        }
        rf_pers_diag_get(&d);
        CHECK(d.reply_duty == RF_DAC_DEFAULT && d.reply_chunk_end_us == start + 200000u &&
              d.session_switches == (c2 ? 2u : 0u), "ATQA diagnostics survive the search");
        if (!c2) continue;

        CHECK(rf_pers_start(&g_desc[p], g_img[p], g_len[p]) == RF_OK, "fresh activation");
        a_chunk(A_NONE);
        a_chunk(A_REQA);   /* ATQA at the end of the second chunk, where a switch is due */
        a_chunk(A_SELECT);
        CHECK(g_applied == RF_DAC_DEFAULT, "selection crosses the duty boundary");
        if (p == P_NTAG) {
            CHECK(g_picc->state == ISO14A_PICC_READY && g_picc->level == 2u, "CL1 SELECT committed");
            a_chunk(A_NONE);
            a_chunk(A_SELECT);
            CHECK(g_applied == RF_DAC_DEFAULT, "advanced cascade holds for CL2");
        }
        CHECK(g_picc->state == ISO14A_PICC_ACTIVE, "final selection committed");
        /* The mock leaves ACTIVE in place through nonresponsive input. */
        g_a_silent = true;
        for (unsigned i = 0; i < 3u; ++i) {
            g_next_frames = 2u;
            (void)rf_pers_run(200000u, NULL);
            CHECK(g_applied == RF_DAC_DEFAULT, "unanswered decoded traffic alone cannot force a high trial");
        }
        g_a_silent = false;
    }
    if (!c2) return;

    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK &&
          g_applied == RF_DAC_DEFAULT, "restart after high alternate");
    a_chunk(A_NONE);
    g_picc->state = ISO14A_PICC_HALT;
    a_chunk(A_WUPA);
    a_chunk(A_WUPA);
    a_chunk(A_NONE);
    CHECK(g_applied == high && g_picc->state == ISO14A_PICC_HALT, "stale READY* returns to HALT");

    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK, "late attempts");
    g_a_late = true;
    for (unsigned i = 0; i < 5u; ++i) {
        a_chunk(A_REQA);
        CHECK(g_applied == (i == 2u || i == 3u ? high : RF_DAC_DEFAULT), "late replies earn no grace");
    }
    g_a_late = false;
    rf_pers_diag_get(&d);
    CHECK(d.reply_duty == RF_DAC_DEFAULT && d.session_switches == 2u, "late reply remains diagnostic evidence");
}

#if RF_CARRIER_TAG_STEPPED   /* RF2040_APP on carrier C2 (config/rf2040_carrier.h) */
static void test_c2_silent_start(void)
{
    static const uint32_t delays_ms[] = { 0u, 200u, 300u, 1100u, 60000u };
    for (int p = P_NTAG; p <= P_MF1; ++p) {
        for (unsigned i = 0; i < sizeof delays_ms / sizeof delays_ms[0]; ++i) {
            g_now = UINT32_MAX - 350000u;   /* wrap during or before activation */
            CHECK(rf_pers_start(&g_desc[p], g_img[p], g_len[p]) == RF_OK, "delayed %s", pname[p]);
            const int steps = g_async;
            a_chunk(A_NONE);  /* TAG_START usually observed after the first 200 ms */
            for (uint32_t ms = 200u; ms <= delays_ms[i]; ms += 200u) a_chunk(A_NONE);
            a_chunk(A_REQA);
            a_chunk(A_SELECT);
            if (p == P_NTAG) a_chunk(A_SELECT);
            rf_pers_diag_t d;
            rf_pers_diag_get(&d);
            CHECK(g_picc->state == ISO14A_PICC_ACTIVE && d.reply_duty == RF_DAC_DEFAULT &&
                  d.duty == RF_DAC_DEFAULT && !d.session_switches && !d.first_switch_duty && g_async == steps,
                  "%s +%u ms: no idle phase, first reply and selection low", pname[p], delays_ms[i]);
        }
    }
}

static void test_c2_rescue(void)
{
    const uint16_t high = 950u * ((RF_DAC_TOP + 1u) / 4096u);
    rf_pers_diag_t d;
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK, "isolated failures");
    const int steps = g_async;
    for (int i = 0; i < 4; ++i) {
        g_noise = true;
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
        g_noise = false;
        a_chunk(A_NONE);
        g_a_late = true;
        a_chunk(A_REQA);
        g_a_late = false;
        a_chunk(A_NONE);
        a_chunk(A_END_IDLE);
        a_chunk(A_END_HALT);
        a_chunk(A_NONE);
        a_chunk(A_NONE);
    }
    CHECK(g_async == steps, "silence clears failures, multi-reply IDLE/HALT never triggers rescue");

    /* Repeated REQA without SELECT returns READY to IDLE. The trial should
     * survive an activation, then expire even with stale ACTIVE state. */
    a_chunk(A_REQA);
    a_chunk(A_REPEAT_REQA);
    a_chunk(A_REQA);
    CHECK(g_applied == high && g_picc->state == ISO14A_PICC_READY, "failed activation tries high");
    a_chunk(A_SELECT);
    CHECK(g_applied == high && g_picc->state == ISO14A_PICC_ACTIVE, "selection at high");
    for (int i = 0; i < 5; ++i) {
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
        CHECK(g_applied == high, "successful active exchanges hold high");
    }
    g_a_silent = true;
    for (unsigned i = 0; i < 3u; ++i) {
        g_next_frames = 2u;
        (void)rf_pers_run(200000u, NULL);
        CHECK(g_applied == (i < 2u ? high : RF_DAC_DEFAULT), "stale ACTIVE cannot renew high");
    }
    g_a_silent = false;
    for (int i = 0; i < 10; ++i) a_chunk(A_NONE);
    rf_pers_diag_get(&d);
    CHECK(d.duty == RF_DAC_DEFAULT && d.session_switches == 2u, "quiet after high returns to stable low");

    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "malformed reception");
    g_noise = true;
    for (unsigned i = 0; i < 8u; ++i) {
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
        CHECK(g_applied == (i % 4u < 2u ? RF_DAC_DEFAULT : high), "bounded high under continuous RX errors");
    }
    g_noise = false;
    a_chunk(A_REQA);
    CHECK(g_applied == RF_DAC_DEFAULT, "expired high returns low");
    a_chunk(A_WUPA);
    a_chunk(A_SELECT);
    a_chunk(A_SELECT);
    for (int i = 0; i < 5; ++i) a_chunk(A_NONE);
    rf_pers_diag_get(&d);
    CHECK(d.session_switches == 4u && d.reply_duty == RF_DAC_DEFAULT,
          "SELECT in grace cancels pending rescue and subsequent silence stays low");
}
#endif

#if RF2040_TAG_RSSI && RF_CARRIER_TAG_STEPPED
/* runs until the duty is `want` (or n chunks): the time it took, 0 = never; the chunks vary (the policy's
 * rf_tag_thr_chunk_us), so the field gate is checked in time, not in runs */
static uint32_t run_until(uint16_t want, unsigned n)
{
    const uint32_t t0 = g_now;
    for (unsigned i = 1; i <= n; i++) {
        g_next_frames = 0u;
        const uint32_t t = g_now;
        CHECK(rf_pers_run(200000u, NULL) == RF_OK, "chunk");
        CHECK(g_now - t <= 200000u && g_now - t >= 150000u, "chunk length %u", (unsigned)(g_now - t));
        /* the step before a chunk switches: count to that step */
        if (g_applied == want) return t - t0 + 1u;
    }
    return 0u;
}
#define DEAF_US (RF_TAG_DEAF_MS * 1000u)

static void test_rssi_gate(void)
{
    const uint16_t unit = (RF_DAC_TOP + 1u) / 4096u;
    const uint16_t high = 950u * unit, vhigh = 880u * unit;
    rf_pers_diag_t d;

    /* C2 Zero NFC-A, no field: low in silence */
    rf_rssi_test_set(20u);
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK && g_applied == RF_DAC_DEFAULT,
          "RSSI: MF1 starts low");
    const int async0 = g_async;
    for (int i = 0; i < 24; i++) a_chunk(A_NONE);
    rf_pers_diag_get(&d);
    CHECK(g_applied == RF_DAC_DEFAULT && g_async == async0 && d.session_switches == 0u && d.deaf_switches == 0u,
          "RSSI: no field -> low, no DAC step (async %d, switches %u)", g_async - async0, d.session_switches);
    CHECK(d.rssi_start == 20u && d.rssi_now == 20u && d.rssi_min == 20u && d.rssi_max == 20u && d.field_ms == 0u &&
              d.rssi_first_frame == 0u, "RSSI diag without field");
    /* a READY left behind without a field returns to its origin before the next chunk */
    a_chunk(A_REQA);
    CHECK(g_picc->state == ISO14A_PICC_READY, "RSSI: ATQA sent at a low sample");
    for (int i = 0; i < 12; i++) {
        g_next_frames = 0u;
        (void)rf_pers_run(200000u, NULL);
    }
    g_picc->state = ISO14A_PICC_READY;
    g_picc->level = 1u;
    a_chunk(A_REQA);
    CHECK(g_picc->state == ISO14A_PICC_READY, "RSSI: absent field: READY reset, the next REQA is answered");
    /* a pulsed reader seen only by its malformed frames (every sample low): the v4 high trial */
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK, "RSSI: pulsed");
    g_noise = true;
    for (int i = 0; i < 6 && g_applied != high; i++) {
        g_next_frames = 2u;
        (void)rf_pers_run(200000u, NULL);
    }
    g_noise = false;
    rf_pers_diag_get(&d);
    CHECK(g_applied == high && d.session_switches == 1u && d.rssi_first_frame == 20u,
          "RSSI: frames prove a field between low samples");

    /* field, silence: high after RF_TAG_DEAF_MS (the chunk end that shows the field starts the timer) */
    CHECK(rf_pers_start(&g_desc[P_MF1], g_img[P_MF1], g_len[P_MF1]) == RF_OK, "RSSI: MF1 again");
    a_chunk(A_NONE);
    rf_rssi_test_set(1500u);
    a_chunk(A_NONE);
    rf_pers_diag_get(&d);
    const uint32_t f0 = g_now, ms0 = d.field_ms;
    const uint32_t n = run_until(high, 10u);
    rf_pers_diag_get(&d);
    CHECK(n >= DEAF_US && n <= DEAF_US + 200000u && d.session_switches == 1u && d.deaf_switches == 1u &&
              d.first_switch_duty == high,
          "RSSI: field without frames -> high after %u us, deaf switch %u", (unsigned)n, d.deaf_switches);
    /* a reader selects at high: holds */
    a_chunk(A_REQA);
    a_chunk(A_SELECT);
    CHECK(g_picc->state == ISO14A_PICC_ACTIVE && g_applied == high, "RSSI: selection at high");
    for (int i = 0; i < 8; i++) {
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
    }
    rf_pers_diag_get(&d);
    CHECK(g_applied == high && d.session_switches == 1u && d.reply_duty == high, "RSSI: exchanges at high hold it");
    const uint32_t f1 = g_now;
    /* the reader leaves: low once it stayed away, uncounted */
    rf_rssi_test_set(0u);
    a_chunk(A_NONE);
    CHECK(g_applied == high, "RSSI: one low sample is not a loss");
    const uint32_t nl = run_until(RF_DAC_DEFAULT, 12u);
    rf_pers_diag_get(&d);
    CHECK(nl != 0u && nl <= RF_TAG_ABSENT_MS * 1000u && d.duty == RF_DAC_DEFAULT && d.session_switches == 1u,
          "RSSI: field loss -> low after %u us, not a counted switch (%u)", (unsigned)nl, d.session_switches);
    CHECK(d.rssi_now == 0u && d.rssi_min == 0u && d.rssi_max == 1500u && d.rssi_first_frame == 1500u &&
              d.field_ms - ms0 >= (f1 - f0) / 1000u - 1u && d.field_ms - ms0 <= (f1 - f0) / 1000u + 1u &&
              d.deaf_switches == 1u,
          "RSSI diag: now 0 min 0 max 1500, field_ms %u (want %u)", d.field_ms - ms0, (unsigned)((f1 - f0) / 1000u));

    /* a stopped session (a flash op): neither the pause nor the reading before it counts */
    rf_rssi_test_set(900u);
    a_chunk(A_NONE);
    rf_pers_stop();
    g_now += 448000u;
    rf_rssi_test_set(910u);
    CHECK(rf_pers_resume() == RF_OK, "RSSI: resume");
    rf_pers_diag_get(&d);
    CHECK(d.rssi_now == 910u, "RSSI: resume takes a fresh reading");
    /* held field without polls: alternation; then a poll that decodes at low selects there */
    const uint32_t n1 = run_until(high, 10u);
    const uint32_t n2 = run_until(RF_DAC_DEFAULT, 10u);
    rf_pers_diag_get(&d);
    CHECK(n1 >= DEAF_US && n1 <= DEAF_US + 200000u, "RSSI: the pause is no deaf time (high after %u us)", (unsigned)n1);
    CHECK(n2 != 0u && n2 <= 2u * DEAF_US + 200000u && d.deaf_switches == 3u && d.session_switches == 3u,
          "RSSI: held field alternates high (%u) / low (%u)", (unsigned)n1, (unsigned)n2);
    a_chunk(A_REQA);
    a_chunk(A_SELECT);
    for (int i = 0; i < 6; i++) {
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
    }
    rf_pers_diag_get(&d);
    CHECK(g_picc->state == ISO14A_PICC_ACTIVE && g_applied == RF_DAC_DEFAULT && d.session_switches == 3u,
          "RSSI: selection at low after the alternation stays low");
    /* then the coupling rises with the field held: deaf at low, high within RF_TAG_HEARD_MS */
    const uint32_t nr = run_until(high, 16u);
    CHECK(nr >= RF_TAG_HEARD_MS * 1000u - 200000u && nr <= RF_TAG_HEARD_MS * 1000u + 200000u,
          "RSSI: silence after a good read -> high after %u us", (unsigned)nr);

    /* V: no field -> low (v4 alternated in silence); field without frames -> the deaf alternation */
    rf_rssi_test_set(10u);
    CHECK(rf_pers_start(&g_desc[P_15693], g_img[P_15693], g_len[P_15693]) == RF_OK, "RSSI: V start");
    CHECK(run_until(vhigh, 12u) == 0u && g_applied == RF_DAC_DEFAULT, "RSSI: V without field stays low");
    rf_rssi_test_set(3000u);
    a_chunk(A_NONE);
    const uint32_t nv = run_until(vhigh, 10u);
    g_next_frames = 1u;   /* valid frames at high: hold */
    for (int i = 0; i < 10; i++) {
        g_next_frames = 1u;
        (void)rf_pers_run(200000u, NULL);
    }
    rf_pers_diag_get(&d);
    CHECK(nv >= DEAF_US && nv <= DEAF_US + 200000u && g_applied == vhigh && d.deaf_switches == 1u && d.session_switches == 1u &&
              d.rssi_start == 10u && d.rssi_max == 3000u && d.rssi_first_frame == 3000u,
          "RSSI: V field -> high (after %u us), valid frames hold it", (unsigned)nv);

    /* FeliCa: outside the gate, the diagnostics only */
    rf_rssi_test_set(777u);
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK, "RSSI: FeliCa start");
    g_next_frames = 2u;
    (void)rf_pers_run(200000u, NULL);
    rf_pers_diag_get(&d);
    CHECK(d.rssi_start == 777u && d.rssi_first_frame == 777u && d.field_ms == 200u && d.deaf_switches == 0u,
          "RSSI: FeliCa diagnostics");
    /* A short field pulse may have ended by the time we sample the ADC. */
    rf_rssi_test_set(0u);
    CHECK(rf_pers_start(&g_desc[P_FEL], g_img[P_FEL], g_len[P_FEL]) == RF_OK, "RSSI: pulsed field");
    g_next_frames = 1u;
    (void)rf_pers_run(200000u, NULL);
    rf_rssi_test_set(900u);
    g_next_frames = 1u;
    (void)rf_pers_run(200000u, NULL);
    rf_pers_diag_get(&d);
    CHECK(d.rssi_first_frame == 0u && d.rssi_now == 900u, "first-frame RSSI of zero stays latched");
    rf_rssi_test_off();
}

#endif

#if RF2040_TAG_RSSI && !RF2040_C3_LEDS
/* Pico NFC-A is outside the gate: v4's non-C2 alternation even without a field */
static void test_rssi_pico(void)
{
    rf_pers_diag_t d;
    rf_rssi_test_set(0u);
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK, "RSSI: Pico NTAG");
    for (int i = 0; i < 6; i++) a_chunk(A_NONE);
    rf_pers_diag_get(&d);
    CHECK(d.session_switches == 2u && d.deaf_switches == 0u && d.rssi_now == 0u,
          "RSSI: Pico A keeps v4 (switches %u)", d.session_switches);
    rf_rssi_test_off();
}
#endif

#if RF2040_CARRIER_V1_0_0
#include "hardware/structs/timer.h"
#include "pn532_target.h"
static felica_target_fn g_f_target;
static bool g_a_target;
sim_timer_t *sim_timer(void)
{
    static sim_timer_t timer;
    timer.timerawl = g_now;
    return &timer;
}
bool rf_leds_reader_hold(bool on) { (void)on; return true; }
void rf_tag_engine_target(bool on) { g_a_target = on; }
void felica_tag_engine_target(felica_target_fn cb) { g_f_target = cb; }
rf_status_t felica_tag_engine_send(const uint8_t *b, uint16_t n)
{
    (void)b; (void)n; return RF_PARAM;
}
rf_status_t rf_tag_engine_send(const uint8_t *b, uint16_t n, bool crc, uint8_t bits)
{
    (void)b; (void)n; (void)crc; (void)bits; return RF_PARAM;
}

static void test_dual_listen(void)
{
    const uint8_t init[39] = {0xD4,0x8C,1,4,0,1,2,3,0, 1,2,3,4,5,6,7,8};
    const uint8_t poll[] = {6,0,0xff,0xff,0,0};
    const uint8_t cmd[] = {10,12,1,2,3,4,5,6,7,8};
    uint8_t out[PN532_BODY_MAX];
    pn532_t pn;
    pn532_init(&pn);
    uint32_t attempt = 0u;
    const int applies = g_applies;
    const uint32_t begin = g_now;
    rf_rssi_test_set(1241u);
    CHECK(pn532_target_exec(&pn, init, sizeof init, out, &attempt) == PN532_EXEC_AGAIN && g_f_target,
          "dual discovery starts on F");
    for (unsigned i = 1; i < 28; ++i) {
        pn532_target_step();
        if (i == 13) CHECK(g_a_target && !g_f_target, "A follows the first F window");
    }
    CHECK(g_now - begin == 28 * 600u && g_applies == applies && !g_a_target && g_f_target,
          "two windows without synchronous DAC waits");
    const uint16_t duty = rf_thresh_below(1241u * ((RF_DAC_TOP + 1u) / 4096u), FELICA_TAG_TH_PCT, 1u);
    CHECK(g_applied == duty && g_f_target && g_f_target(poll, out, false) == 18u, "F Polling at learned duty");
    rf_rssi_test_set(800u);
    for (unsigned i = 0; i < 40; ++i) pn532_target_step();
    CHECK(g_f_target && g_applied == duty, "keep the F threshold during selection");
    for (unsigned i = 0; i < 14; ++i) pn532_target_step();
    CHECK(g_a_target && !g_f_target, "unanswered Polling returns to A");
    for (unsigned i = 0; i < 14; ++i) pn532_target_step();
    CHECK(g_f_target && g_f_target(poll, out, false) == 18u && !g_f_target(cmd, out, false),
          "F can activate after returning from A");
    CHECK(pn532_target_exec(&pn, init, sizeof init, out, &attempt) == 13u, "host receives first command");
    const int locked = g_async;
    rf_rssi_test_set(1300u);
    for (unsigned i = 0; i < 200; ++i) pn532_target_step();
    CHECK(g_f_target && !g_a_target && g_async == locked, "active F keeps the decoder and DAC");
    pn532_target_stop();
    rf_rssi_test_off();
}
#endif

#if RF2040_APP
/* Simulated GP0 comparator. The test advances time only through the real
 * slice boundary, so a synchronous DAC wait would extend the window. */
static uint16_t g_env_peak;
bool rf_tag_rx_level(void)
{
    static unsigned samples;
    const unsigned peak = (++samples % 3u) ? g_env_peak : g_env_peak * 9u / 10u;
    return g_applied <= peak;
}

static void scan_slices(unsigned n, bool dual)
{
    const uint32_t begin = g_now;
    const int applies = g_applies;
    for (unsigned i = 0; i < n; ++i) {
        if (dual && i && i % 14u == 0u) {
            iso14a_picc_cfg_t cfg = { .uid_len = 4, .uid = {8, 1, 2, 3} };
            CHECK(rf_pers_start_target(i % 28u ? &cfg : NULL, true) == RF_OK, "change decoder");
        }
        CHECK(rf_pers_run(600u, NULL) == RF_OK, "target scan slice");
        rf_pers_target_probe();
    }
    CHECK(g_now - begin == 600u * n && applies == g_applies, "no blocking DAC waits");
}

static void test_target_scan(void)
{
    const int calibrations = g_cal_env;
    const uint32_t begin = g_now;
    const int applies = g_applies;
#if RF2040_TAG_RSSI
    rf_rssi_test_off();
#endif
    g_env_peak = 0u;
    CHECK(rf_pers_start_target(NULL, false) == RF_OK, "start dual discovery");
    for (unsigned i = 0; i < 3; ++i) {
        iso14a_picc_cfg_t cfg = { .uid_len = 4, .uid = {8, 1, 2, 3} };
        CHECK(rf_pers_start_target(&cfg, true) == RF_OK, "switch to PN532 A");
        CHECK(rf_pers_start_target(NULL, true) == RF_OK, "switch to PN532 F");
    }
    CHECK(g_now == begin && g_cal_env == calibrations && g_applies == applies, "dual target skips DAC waits");
    rf_pers_stats_t quiet = {0};
    g_next_frames = 0;
    for (unsigned i = 0; i < 4100; ++i) {
        CHECK(rf_pers_run(600, &quiet) == RF_OK, "quiet F target");
        rf_pers_target_probe();
    }
    CHECK(!quiet.field_resets && g_cal_env == calibrations, "silence neither drops field nor starts calibration");
    const int idle = g_async;
    scan_slices(112, true);
    CHECK(g_async == idle, "no repeated DAC sweeps in an empty field");
    /* 1 V on the envelope, 10 percent modulation. A reference of 387 mV
     * would miss every edge. Test both clocks and cached/uncached starts. */
    const uint16_t scale = (RF_DAC_TOP + 1u) / 4096u;
    g_env_peak = 1241u * scale;
    scan_slices(336, true);
    CHECK(g_applied == rf_thresh_below(g_env_peak, FELICA_TAG_TH_PCT, 1u), "dual target learned peak");
    CHECK(rf_pers_start_target(NULL, false) == RF_OK, "start F-only discovery");
    scan_slices(336, false);
    CHECK(g_applied == rf_thresh_below(g_env_peak, FELICA_TAG_TH_PCT, 1u), "F-only learned peak");
#if RF2040_TAG_RSSI
    rf_rssi_test_set(0u);
    CHECK(rf_pers_start_target(NULL, false) == RF_OK, "standby on RSSI");
    scan_slices(28, true);
    CHECK(g_applied == RF_DAC_DEFAULT, "no field");
    rf_rssi_test_set(1241u);
    scan_slices(28, true);
    CHECK(g_applied == rf_thresh_below(g_env_peak, FELICA_TAG_TH_PCT, 1u), "ADC tracks peak across A/F");
    const int stable = g_async;
    rf_rssi_test_set(1238u);
    scan_slices(56, true);
    CHECK(g_async == stable, "ADC jitter doesn't move the reference");
    rf_rssi_test_set(850u);
    scan_slices(28, false);
    CHECK(g_applied == rf_thresh_below(850u * scale, FELICA_TAG_TH_PCT, 1u), "follows weaker field");
    rf_rssi_test_off();
#endif
    rf_pers_stop();
    const int stopped = g_async;
    g_now += 3000000u;
    rf_pers_target_probe();
    CHECK(g_async == stopped && g_cal_env == calibrations, "no probe after stop");
}
#endif

int main(void)
{
    build_images();
    test_resume_none();
    rf_board.id = RF_BOARD_ZERO;
#if RF2040_CARRIER_V1_0_0
    test_dual_listen();
#endif
#if RF2040_APP
    test_target_scan();   /* no field and no cached threshold */
#endif
    test_threshold_none();
    test_switch();
    test_refusals();
    test_idle();
    test_own_copies();
    test_threshold();
    test_threshold_recal();
    test_felica_session();
    test_felica_file();
    test_resume();
    test_idle_thresholds();
#if RF_CARRIER_TAG_STEPPED   /* RF2040_APP on carrier C2 (config/rf2040_carrier.h) */
    test_a_progress(true);
    test_c2_silent_start();
    test_c2_rescue();
#if RF2040_TAG_RSSI
    test_rssi_gate();
#endif
#else
    test_a_progress(false);
#endif
    rf_board.id = RF_BOARD_PICO;
    test_a_progress(false);
    CHECK(rf_pers_start(&g_desc[P_NTAG], g_img[P_NTAG], g_len[P_NTAG]) == RF_OK &&
          g_applied == RF_DAC_DEFAULT, "Pico still starts low");
#if RF2040_TAG_RSSI && !RF2040_C3_LEDS
    test_rssi_pico();
#endif
#if RF2040_APP
    test_mf1_take_auth();
    test_target_scan();   /* cached F threshold */
#endif
    printf("fwtest_pers_switch: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
