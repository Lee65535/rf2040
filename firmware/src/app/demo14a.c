// SPDX-License-Identifier: MIT
/* M2a/M2b demos (docs/m2a-design.md §10, docs/m2b-design.md §9; test-plan
 * T2.1/T2.2 reader, T3.1 tag, T2.x/T3.x MF1). Flash; UART1 prints.
 *
 * Clean-room: fresh implementation over the rf2040 ISO14443A stack
 * (iso14a_pcd / iso14a_picc / ntag21x / mf1_*, public ISO/IEC 14443-3, NXP
 * NTAG213/215/216 and MF1S50/MF1S70 datasheet command sets). */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>

#include "demo14a.h"
#include "rf_reader.h"
#include "demo14a_cfg.h"
#include "iso14a.h"
#include "iso14a_pcd.h"
#include "iso14a_picc.h"
#include "iso14a_reader.h"
#include "ntag21x.h"
#include "mf1_card.h"
#include "mf1_dict.h"
#include "mf1_reader.h"
#if RF2040_DEMO_TAG_MF1
#include "mf1_emul.h"
#endif
#include "engine/rf_tag_engine.h"

#define NTAG_GET_VERSION 0x60u
#define NTAG_READ        0x30u

/* NTAG_ANSWER_WAIT_NFC (SOF search after FDT(9) for NTAG commands):
 * demo14a_cfg.h, shared with the host tests. */

/* ---------------- reader ---------------- */

static void print_hex(const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        printf("%s%02x", i ? " " : "", b[i]);
    }
}

static void print_diag(const char *what, rf_status_t st)
{
    const iso14a_reader_diag_t *d = iso14a_reader_last();
    printf("%s -> %s (xfer %s, decode %s, words=%" PRIu32 "%s, bits=%" PRIu32 ")\n", what,
           rf_status_str(st), rf_status_str(d->xfer), rf_status_str(d->decode), d->rx_words,
           d->overflow ? " overflow" : "", d->nbits);
}

/* MF1 (SAK & 0x08, docs/m2b-design.md §9): auth block 3 with key A
 * FFFFFFFFFFFF; on RF_AUTHERR (silence or an encrypted NACK to {nr}{ar})
 * the built-in dictionary (mf1_dict_check), then -- the dictionary's
 * private reader holds the session -- HLTA and a fresh auth with the key it
 * found. Every re-activation re-selects THIS card by its UID (WUPA + SELECT,
 * iso14a_pcd_reselect): WUPA wakes other HALTed cards too, and an
 * anticollision could pick one of them. Reads blocks 0..3, HALTs, then
 * prints (no UART output between frames that matter). */
static void demo_mf1(iso14a_pcd_t *p, iso14a_card_t *card)
{
    static const uint8_t key_ff[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    const uint8_t *key = key_ff;
    uint32_t found = 0;
    bool dict = false;
    rf_status_t dict_st = RF_OK;
    mf1_reader_t r;
    mf1_reader_init(&r, p, card);
    rf_status_t st = mf1_reader_auth(&r, 3u, MF1_KEY_A, key);
    if (st == RF_AUTHERR) {
        dict = true;
        dict_st = iso14a_pcd_reselect(p, true, card);
        if (dict_st == RF_OK) {
            dict_st = mf1_dict_check(p, card, 3u, MF1_KEY_A, mf1_dict_default_keys,
                                     mf1_dict_default_nkeys, &found);
        }
        st = dict_st;
        if (dict_st == RF_OK) {
            key = mf1_dict_default_keys[found];
            (void)iso14a_pcd_hlta(p);   /* releases the dictionary's session */
            st = iso14a_pcd_reselect(p, true, card);
            if (st == RF_OK) {
                mf1_reader_init(&r, p, card);
                st = mf1_reader_auth(&r, 3u, MF1_KEY_A, key);
            }
        }
    }
    const rf_status_t auth_st = st;
    uint8_t blk[4][16];
    rf_status_t rd[4] = { RF_AUTHERR, RF_AUTHERR, RF_AUTHERR, RF_AUTHERR };
    if (auth_st == RF_OK) {
        for (uint8_t b = 0; b < 4u; b++) {
            rd[b] = mf1_reader_read(&r, b, blk[b]);
            if (rd[b] != RF_OK) {
                break;   /* session gone */
            }
        }
    }
    const rf_status_t halt_st = r.authed ? mf1_reader_halt(&r) : iso14a_pcd_hlta(p);

    if (dict) {
        if (dict_st == RF_OK) {
            printf("  MF1 key A FFFFFFFFFFFF failed; dictionary: key #%" PRIu32 " ", found);
            print_hex(key, 6);
            printf("\n");
        } else {
            printf("  MF1 key A FFFFFFFFFFFF failed; dictionary (%" PRIu32 " keys): %s\n",
                   mf1_dict_default_nkeys, rf_status_str(dict_st));
        }
    }
    if (auth_st != RF_OK) {
        if (!dict || dict_st == RF_OK) {
            printf("  MF1 auth block 3 key A: %s\n", rf_status_str(auth_st));
        }
    } else {
        for (uint8_t b = 0; b < 4u; b++) {
            if (rd[b] == RF_OK) {
                printf("  MF1 block %u: ", (unsigned)b);
                print_hex(blk[b], 16);
                printf("\n");
            } else {
                printf("  MF1 block %u: %s\n", (unsigned)b, rf_status_str(rd[b]));
                break;
            }
        }
    }
    if (halt_st != RF_OK) {
        printf("  MF1 HALT: %s\n", rf_status_str(halt_st));
    }
}

void demo14a_reader_once(void)
{
    iso14a_pcd_t *p = iso14a_reader_pcd();
    iso14a_card_t card;
    (void)rf_reader_tune(RF_RD_14A);
    rf_reader_poll_begin_14a(true);   /* searches the receive window while the last duty is not proven */
    rf_reader_diag_t diag;
    rf_reader_diag_get(&diag);
    rf_status_t st = iso14a_pcd_activate(p, true, &card);
    rf_reader_poll_end(RF_RD_14A, st);
    printf("14A: reader tap threshold duty %u (peak %u)\n", (unsigned)diag.duty, (unsigned)diag.peak);
    if (st != RF_OK) {
        if (st == RF_NORESP) {
            printf("14A: no card\n");
        } else {
            print_diag("14A activate", st);
        }
        return;
    }
    printf("14A: ATQA %02x %02x  UID ", card.atqa[0], card.atqa[1]);
    print_hex(card.uid, card.uid_len);
    printf("  SAK %02x\n", card.sak);

    if ((card.sak & 0x08u) != 0u) {   /* MIFARE Classic (MF1S50 SAK 08, MF1S70 18) */
        demo_mf1(p, &card);
        return;
    }
    if (card.sak == 0x00u && card.atqa[0] == 0x44u && card.atqa[1] == 0x00u) {
        uint8_t rx[16];
        size_t n = 0;
        uint8_t nib = 0xFFu;
        const uint8_t gv[1] = { NTAG_GET_VERSION };
        st = iso14a_pcd_transceive(p, gv, sizeof gv, true, rx, sizeof rx, &n, true, &nib, NTAG_ANSWER_WAIT_NFC);
        if (st == RF_OK && n != 0u) {
            printf("  GET_VERSION: ");
            print_hex(rx, n);
            printf("\n");
        } else if (st == RF_OK) {
            printf("  GET_VERSION: NAK %x\n", (unsigned)nib);
        } else {
            print_diag("  GET_VERSION", st);
        }
        const uint8_t rd[2] = { NTAG_READ, 0x00u };
        n = 0;
        nib = 0xFFu;
        st = iso14a_pcd_transceive(p, rd, sizeof rd, true, rx, sizeof rx, &n, true, &nib, NTAG_ANSWER_WAIT_NFC);
        if (st == RF_OK && n != 0u) {
            printf("  READ 0: ");
            print_hex(rx, n);
            printf("\n");
        } else if (st == RF_OK) {
            printf("  READ 0: NAK %x\n", (unsigned)nib);
        } else {
            print_diag("  READ 0", st);
        }
    }
    st = iso14a_pcd_hlta(p);
    if (st != RF_OK) {
        print_diag("  HLTA", st);
    }
}

/* ---------------- tag ---------------- */

static uint8_t s_id[6];
static bool s_id_set;
#if RF2040_DEMO_TAG_MF1
static mf1_card_t s_mf1_card;            /* SRAM: 4 KiB image (1K uses 1 KiB) */
static mf1_emul_t s_mf1;                 /* SRAM: emulator state + auth ring */
#else
static ntag21x_t s_ntag;                 /* SRAM: memory image */
#endif
static iso14a_pers_ops_t s_ops;          /* RAM copy of ntag21x_ops / mf1_emul_ops
                                            (no flash .rodata read in the PICC) */
static iso14a_picc_t s_picc;
static bool s_tag_ready;

void demo14a_tag_set_id(const uint8_t *id, size_t len)
{
    if (id == NULL || len < sizeof s_id) {
        return;
    }
    for (size_t i = 0; i < sizeof s_id; i++) {
        s_id[i] = id[len - sizeof s_id + i];
    }
    s_id_set = true;
}

static bool tag_setup(void)
{
    if (!rf_tag_engine_init()) {
        printf("tag: engine init FAILED (PIO1 / PWM slice)\n");
        return false;
    }
    if (!s_id_set) {
        printf("tag: no UID source (demo14a_tag_set_id), using zeros\n");
    }
#if RF2040_DEMO_TAG_MF1
    /* MF1 1K, 4-byte UID = the last 4 id bytes; factory image (transport
     * keys FFFFFFFFFFFF, access bits FF 07 80). Nonce seed from the id:
     * deterministic per board, like a real card's power-up LFSR. */
    uint8_t uid[4];
    uint32_t seed = 0;
    for (size_t i = 0; i < 4u; i++) {
        uid[i] = s_id[2u + i];
        seed = (seed << 8) | s_id[2u + i];
    }
    if (uid[0] == 0x88u) {
        uid[0] = 0x89u;   /* UID0 must not be the cascade tag */
    }
    if (!mf1_card_default(&s_mf1_card, MF1_TYPE_1K, uid, 4u)) {
        printf("tag: mf1_card_default FAILED\n");
        return false;
    }
    mf1_emul_init(&s_mf1, &s_mf1_card, seed ^ ((uint32_t)s_id[0] << 16) ^ s_id[1]);
    iso14a_picc_cfg_t cfg;
    mf1_emul_picc_cfg(&s_mf1, &cfg);
    const char *name = "MF1 1K";
#else
    uint8_t uid[7];
    uid[0] = 0x04u;   /* manufacturer byte as in the NTAG21x factory layout */
    for (size_t i = 0; i < 6u; i++) {
        uid[1u + i] = s_id[i];
    }
    if (uid[3] == 0x88u) {
        uid[3] = 0x89u;   /* UID3 opens cascade level 2: must not be CT */
    }
    if (!ntag21x_init(&s_ntag, NTAG215, uid)) {
        printf("tag: ntag21x_init FAILED\n");
        return false;
    }
    iso14a_picc_cfg_t cfg;
    ntag21x_picc_cfg(&s_ntag, &cfg);
    const char *name = "NTAG215";
#endif
    s_ops = *cfg.ops;
    cfg.ops = &s_ops;
    if (!iso14a_picc_init(&s_picc, &cfg)) {
        printf("tag: iso14a_picc_init FAILED\n");
        return false;
    }
    printf("tag: %s UID ", name);
    print_hex(uid, sizeof uid);
    printf(", ATQA %02x %02x, SAK %02x\n", cfg.atqa[0], cfg.atqa[1], cfg.sak);
    return true;
}

#if RF2040_DEMO_TAG_MF1
/* Auth log (mfkey32 tuples) and write events, between sessions. */
static void print_mf1_log(void)
{
    mf1_auth_rec_t a;
    while (mf1_emul_take_auth(&s_mf1, &a)) {
        printf("mf1 auth blk %u key %c%s: nt %08" PRIx32 " {nr} %08" PRIx32 " {ar} %08" PRIx32
               " %s\n",
               (unsigned)a.block, a.keytype ? 'B' : 'A', a.nested ? " nested" : "", a.nt,
               a.nr_enc, a.ar_enc, a.ok ? "OK" : "FAIL");
    }
    const uint8_t ev = mf1_emul_take_events(&s_mf1);
    if (ev != 0u) {
        printf("mf1 events:%s%s\n", (ev & MF1_EMUL_EV_WRITE) ? " write" : "",
               (ev & MF1_EMUL_EV_BLOCK0) ? " block0" : "");
    }
}
#endif

void demo14a_tag_run(uint32_t ms)
{
    static rf_tag_stats_t last;   /* last printed (zero: nothing seen yet) */
    if (!s_tag_ready) {
        s_tag_ready = tag_setup();
        if (!s_tag_ready) {
            return;
        }
    }
    /* One uninterrupted session; no output inside it. The tag is deaf only
     * between two calls: the session stop/restart (microseconds) and, when
     * the counters changed, the stats line (~1.5 ms of blocking UART). */
    rf_tag_stats_t st;
    const rf_status_t rc = rf_tag_engine_run(&s_picc, ms * 1000u, &st);
#if RF2040_DEMO_TAG_MF1
    print_mf1_log();   /* only when something was logged */
#endif
    if (rc == RF_OK && st.frames == last.frames && st.answered == last.answered &&
        st.rx_errors == last.rx_errors && st.late == last.late &&
        st.overruns == last.overruns) {
        return;   /* quiet (or identical): no print, minimal gap */
    }
    last = st;
    printf("tag %" PRIu32 " ms: %s frames=%" PRIu32 " answered=%" PRIu32 " rx_err=%" PRIu32
           " late=%" PRIu32 " overruns=%" PRIu32 " state=%u\n",
           ms, rf_status_str(rc), st.frames, st.answered, st.rx_errors, st.late, st.overruns,
           (unsigned)s_picc.state);
}
