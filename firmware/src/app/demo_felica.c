// SPDX-License-Identifier: MIT
/* M2c FeliCa demos (docs/m2c-felica-design.md §12; demo_felica.h). Flash; UART prints only
 * between transactions / engine runs.
 *
 * Written fresh over the rf2040 FeliCa stack (felica_pcd + felica_reader_rf, felica_card +
 * felica_tag_engine). */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#include "demo_felica.h"
#include "rf_reader.h"
#include "felica_card.h"
#include "felica_pcd.h"
#include "felica_reader_rf.h"
#include "engine/felica_tag_engine.h"
#include "hal/rf_thresh.h"

#define DEMO_POLL_SC     0xFFFFu   /* wildcard system code */
#define DEMO_POLL_RC     0u        /* no request data */
#define DEMO_POLL_TSN    3u        /* 4 slots */
#define DEMO_MAX_CARDS   4u
#define DEMO_SVC_RO      0x000Bu   /* Lite-S read-only service (system blocks) */

static void print_hex(const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        printf("%02x", b[i]);
    }
}

static void print_thresh(const char *what, uint16_t duty)
{
    if (duty == RF_THRESH_NONE) {
        printf("felica: %s threshold: no signal (default duty applied)\n", what);
    } else {
        printf("felica: %s threshold duty %u\n", what, (unsigned)duty);
    }
}

/* ---------------- reader ---------------- */

static void print_rd_diag(const char *what, rf_status_t st)
{
    const felica_reader_rf_diag_t *d = felica_reader_rf_last();
    printf("felica: %s -> %s (xfer %s, words=%" PRIu32 "%s, events=%" PRIu32 ", frames=%" PRIu32
           ", first=%" PRIu32 "/fc, G=%" PRIu32 " clk)\n",
           what, rf_status_str(st), rf_status_str(d->xfer), d->rx_words, d->overflow ? " overflow" : "",
           d->events, d->frames, d->first_nfc, d->gap_eff_cyc);
}

void demo_felica_reader_once(void)
{
    (void)rf_reader_tune(RF_RD_FELICA212);
    rf_reader_poll_begin(RF_RD_FELICA212);   /* searches the receive window while the last duty is not proven */
    rf_reader_diag_t diag;
    rf_reader_diag_get(&diag);
    print_thresh("reader tap", diag.duty);
    const felica_pcd_t *p = felica_reader_rf_pcd();
    felica_card_info_t cards[DEMO_MAX_CARDS];
    uint32_t n = 0, coll = 0;
    const rf_status_t st = felica_pcd_poll(p, DEMO_POLL_SC, DEMO_POLL_RC, DEMO_POLL_TSN, cards,
                                           DEMO_MAX_CARDS, &n, &coll);
    rf_reader_poll_end(RF_RD_FELICA212, st);
    if (st != RF_OK) {
        if (st != RF_NORESP || coll != 0u) {
            print_rd_diag("polling", st);
            if (coll != 0u) {
                printf("felica: %" PRIu32 " damaged slot(s)\n", coll);
            }
        }
        return;
    }
    /* read before printing: the card is still in the field and selected by its IDm */
    static const uint8_t blk[1] = { FELICA_BLK_ID };
    uint8_t data[16];
    uint8_t sf1 = 0, sf2 = 0;
    const rf_status_t rs = felica_pcd_read(p, &cards[0], DEMO_SVC_RO, blk, 1u, data, &sf1, &sf2);
    for (uint32_t i = 0; i < n; i++) {
        printf("felica: card %" PRIu32 " slot %u IDm ", i, (unsigned)cards[i].slot);
        print_hex(cards[i].idm, 8);
        printf(" PMm ");
        print_hex(cards[i].pmm, 8);
        printf("\n");
    }
    if (coll != 0u) {
        printf("felica: %" PRIu32 " damaged slot(s)\n", coll);
    }
    if (rs == RF_OK) {
        printf("felica: block 82 ");
        print_hex(data, 16);
        printf("\n");
    } else if (rs == RF_NAK) {
        printf("felica: block 82 refused (status %02x %02x)\n", sf1, sf2);
    } else {
        print_rd_diag("read 82", rs);
    }
}

/* ---------------- tag ---------------- */

static felica_card_t s_card;
static uint8_t s_idm[8];
static bool s_tag_ready;
static felica_tag_stats_t s_last;

void demo_felica_set_id(const uint8_t *id, size_t len)
{
    memset(s_idm, 0, sizeof s_idm);
    if (id != NULL) {
        memcpy(s_idm, id, len < sizeof s_idm ? len : sizeof s_idm);
    }
}

static bool tag_setup(void)
{
    if (s_tag_ready) {
        return true;
    }
    if (!felica_tag_engine_init()) {
        printf("felica tag: engine init FAILED\n");
        return false;
    }
    felica_defaults(&s_card, s_idm);
    felica_init(&s_card);
    printf("felica tag: Lite-S IDm ");
    print_hex(s_card.idm, 8);
    printf(" PMm ");
    print_hex(s_card.pmm, 8);
    printf(" SC %02x%02x\n", s_card.system_code[0], s_card.system_code[1]);
    s_tag_ready = true;
    return true;
}

static void add_stats(felica_tag_stats_t *a, const felica_tag_stats_t *b)
{
    a->frames += b->frames;
    a->crc_err += b->crc_err;
    a->frame_err += b->frame_err;
    a->answered += b->answered;
    a->late += b->late;
    a->abandoned += b->abandoned;
    a->rx_overrun += b->rx_overrun;
    a->polls += b->polls;
    a->field_resets += b->field_resets;
    a->clock_catchups += b->clock_catchups;
}

void demo_felica_tag_run(uint32_t ms)
{
    if (!tag_setup()) {
        sleep_ms(1000);
        return;
    }
    felica_tag_stats_t sum;
    memset(&sum, 0, sizeof sum);
    uint16_t duty = RF_THRESH_NONE;
    for (uint32_t left = ms; left != 0u;) {
        const uint32_t chunk = left < FELICA_RECAL_MS ? left : FELICA_RECAL_MS;
        duty = rf_thresh_cal_tag_env();   /* session stopped: the pin is free for SIO sampling */
        felica_tag_stats_t st;
        (void)felica_tag_engine_run(chunk * 1000u, &st);
        add_stats(&sum, &st);
        left -= chunk;
    }
    const uint8_t ev = felica_tag_engine_take_events();
    if (memcmp(&sum, &s_last, sizeof sum) != 0 || ev != 0u) {
        print_thresh("tag env", duty);
        printf("felica tag: frames %" PRIu32 " (crc %" PRIu32 ", frame %" PRIu32 ") answered %" PRIu32
               " (polls cached %" PRIu32 ") late %" PRIu32 " abandoned %" PRIu32 " overrun %" PRIu32
               " field resets %" PRIu32 " clock catch-ups %" PRIu32 "%s\n",
               sum.frames, sum.crc_err, sum.frame_err, sum.answered, sum.polls, sum.late, sum.abandoned,
               sum.rx_overrun, sum.field_resets, sum.clock_catchups,
               (ev & FELICA_EV_DATA_CHANGED) ? " [card written]" : "");
        s_last = sum;
    }
}
