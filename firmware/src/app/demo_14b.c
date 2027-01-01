// SPDX-License-Identifier: MIT
/* M2c ISO 14443B demos (docs/m2c-iso14b-design.md §12; demo_14b.h). Flash; UART prints only between
 * transactions / engine runs.
 *
 * Written fresh over the rf2040 14B stack (iso14b_pcd + iso14b_reader_rf, iso14b_picc + CHINA_II +
 * iso14b_tag_engine). CHINA_II is the commonly published behaviour, UNVERIFIED (§14.5). */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#include "demo_14b.h"
#include "iso14b_china2.h"
#include "iso14b_cmd.h"
#include "iso14b_pcd.h"
#include "iso14b_picc.h"
#include "iso14b_reader_rf.h"
#include "engine/iso14b_tag_engine.h"
#include "hal/rf_thresh.h"

#define DEMO_AFI       0x00u   /* all families */
#define DEMO_N_EXP     2u      /* N = 4 slots */
#define DEMO_MAX_CARDS 4u

static void print_hex(const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        printf("%02x", b[i]);
    }
}

static void print_thresh(const char *what, uint16_t duty)
{
    if (duty == RF_THRESH_NONE) {
        printf("14b: %s threshold: no signal (default duty applied)\n", what);
    } else {
        printf("14b: %s threshold duty %u\n", what, (unsigned)duty);
    }
}

/* ---------------- reader ---------------- */

static bool s_rd_cal;
static uint32_t s_rd_cal_ms;

static void print_rd_diag(const char *what, rf_status_t st)
{
    const iso14b_reader_rf_diag_t *d = iso14b_reader_rf_last();
    printf("14b: %s -> %s (xfer %s, decode %s, words=%" PRIu32 "%s, len=%" PRIu32 ", lock/sof/eof=%" PRIu32
           "/%" PRIu32 "/%" PRIu32 " fc after EOF, window=%" PRIu32 "/fc, G=%" PRIu32 " clk)\n",
           what, rf_status_str(st), rf_status_str(d->xfer), rf_status_str(d->decode), d->rx_words,
           d->overflow ? " overflow" : "", d->len, d->lock_nfc, d->sof_nfc, d->eof_nfc, d->window_nfc,
           d->gap_eff_cyc);
}

static void print_atqb(uint32_t i, const iso14b_found_t *f)
{
    const iso14b_atqb_t *a = &f->atqb;
    printf("14b: card %" PRIu32 " slot %u PUPI ", i, (unsigned)f->slot);
    print_hex(a->pupi, 4);
    printf(" AppData ");
    print_hex(a->app, 4);
    printf(" ProtInfo ");
    print_hex(a->proto, a->proto_len);
    printf(" (bitrate %02x, FSCI %u = %u B, type %u, FWI %u, ADC %u, FO %u", a->bitrate, (unsigned)a->fsci,
           (unsigned)iso14b_fsc_bytes(a->fsci), (unsigned)a->proto_type, (unsigned)a->fwi, (unsigned)a->adc,
           (unsigned)a->fo);
    if (a->proto_len == 4u) {
        printf(", SFGI %u", (unsigned)a->sfgi);
    }
    printf(")\n");
}

void demo_14b_reader_once(void)
{
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    if (!s_rd_cal || now - s_rd_cal_ms >= ISO14B_RECAL_MS) {
        print_thresh("reader tap", rf_thresh_cal_reader_tap());
        s_rd_cal = true;
        s_rd_cal_ms = now;
    }
    const iso14b_pcd_t *p = iso14b_reader_rf_pcd();
    iso14b_found_t f[DEMO_MAX_CARDS];
    uint32_t n = 0, coll = 0;
    const rf_status_t st = iso14b_pcd_detect(p, DEMO_AFI, DEMO_N_EXP, true, f, DEMO_MAX_CARDS, &n, &coll);
    if (st != RF_OK) {
        if (st != RF_NORESP || coll != 0u) {
            print_rd_diag("wupb", st);
            if (coll != 0u) {
                printf("14b: %" PRIu32 " damaged slot(s)\n", coll);
            }
        }
        return;
    }
    /* talk to the first card before printing (it is selected only for this round) */
    uint8_t mbli_cid = 0;
    const rf_status_t as = iso14b_pcd_attrib(p, &f[0].atqb, 0u, &mbli_cid);
    rf_status_t us = RF_NORESP;
    uint8_t ans[ISO14B_PCD_FSD];
    uint32_t alen = 0;
    if (as == RF_OK && f[0].atqb.proto_type == 0u) {
        static const uint8_t get_uid[5] = { 0x00, 0x36, 0x00, 0x00, 0x08 };
        us = iso14b_pcd_raw(p, &f[0].atqb, get_uid, sizeof get_uid, ans, sizeof ans, &alen);
    }
    const rf_status_t hs = as == RF_OK ? iso14b_pcd_hltb(p, &f[0].atqb) : RF_NORESP;

    for (uint32_t i = 0; i < n; i++) {
        print_atqb(i, &f[i]);
    }
    if (coll != 0u) {
        printf("14b: %" PRIu32 " damaged slot(s)\n", coll);
    }
    if (as != RF_OK) {
        print_rd_diag("attrib", as);
        return;
    }
    printf("14b: ATTRIB answer %02x (MBLI %u, CID %u)\n", mbli_cid, (unsigned)(mbli_cid >> 4),
           (unsigned)(mbli_cid & 0x0Fu));
    if (f[0].atqb.proto_type == 0u) {
        if (us == RF_OK) {
            printf("14b: 00 36 00 00 08 -> ");
            print_hex(ans, alen);
            printf("\n");
        } else {
            printf("14b: 00 36 00 00 08 -> %s\n", rf_status_str(us));
        }
    }
    printf("14b: HLTB -> %s\n", rf_status_str(hs));
}

/* ---------------- tag ---------------- */

static uint8_t s_uid[ISO14B_CHINA2_UID_LEN];   /* static: iso14b_china2_card keeps the pointer (O-S2.5) */
static iso14b_card_t s_card;
static iso14b_picc_t s_picc;
static bool s_tag_ready;
static iso14b_tag_stats_t s_last;

void demo_14b_set_id(const uint8_t *id, size_t len)
{
    memset(s_uid, 0, sizeof s_uid);
    if (id != NULL) {
        memcpy(s_uid, id, len < sizeof s_uid ? len : sizeof s_uid);
    }
}

static bool tag_setup(void)
{
    if (s_tag_ready) {
        return true;
    }
    if (!iso14b_tag_engine_init()) {
        printf("14b tag: engine init FAILED\n");
        return false;
    }
    iso14b_china2_card(&s_card, s_uid);
    uint32_t seed = 0;
    for (uint32_t i = 0; i < sizeof s_uid; i++) {
        seed = (seed << 5) ^ (seed >> 27) ^ s_uid[i];
    }
    iso14b_picc_init(&s_picc, &s_card, seed);
    uint8_t atqb[ISO14B_ATQB_MAX];
    const size_t an = iso14b_picc_atqb(&s_picc, atqb);
    printf("14b tag: CHINA_II (unverified) UID ");
    print_hex(s_uid, sizeof s_uid);
    printf(" ATQB ");
    print_hex(atqb, an);
    printf("\n");
    s_tag_ready = true;
    return true;
}

static void add_stats(iso14b_tag_stats_t *a, const iso14b_tag_stats_t *b)
{
    a->frames += b->frames;
    a->crc_err += b->crc_err;
    a->frame_err += b->frame_err;
    a->answered += b->answered;
    a->late += b->late;
    a->rx_overrun += b->rx_overrun;
    a->field_resets += b->field_resets;
    a->atqb += b->atqb;
    a->ignored += b->ignored;
    a->clock_catchups += b->clock_catchups;
}

void demo_14b_tag_run(uint32_t ms)
{
    if (!tag_setup()) {
        sleep_ms(1000);
        return;
    }
    iso14b_tag_stats_t sum;
    memset(&sum, 0, sizeof sum);
    uint16_t duty = RF_THRESH_NONE;
    for (uint32_t left = ms; left != 0u;) {
        const uint32_t chunk = left < ISO14B_RECAL_MS ? left : ISO14B_RECAL_MS;
        duty = rf_thresh_cal_tag_env_14b();   /* session stopped: the pin is free for SIO sampling */
        iso14b_tag_stats_t st;
        (void)iso14b_tag_engine_run(&s_picc, chunk * 1000u, &st);
        add_stats(&sum, &st);
        left -= chunk;
    }
    if (memcmp(&sum, &s_last, sizeof sum) != 0) {
        print_thresh("tag env", duty);
        printf("14b tag: frames %" PRIu32 " (crc %" PRIu32 ", frame %" PRIu32 ", ignored %" PRIu32
               ") answered %" PRIu32 " (ATQB %" PRIu32 ") late %" PRIu32 " overrun %" PRIu32
               " field resets %" PRIu32 " clock catch-ups %" PRIu32 " state %u\n",
               sum.frames, sum.crc_err, sum.frame_err, sum.ignored, sum.answered, sum.atqb, sum.late,
               sum.rx_overrun, sum.field_resets, sum.clock_catchups, (unsigned)s_picc.state);
        s_last = sum;
    }
}
