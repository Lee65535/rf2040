// SPDX-License-Identifier: MIT
/* M2c ISO/IEC 15693 demos (docs/m2c-iso15693-design.md §12; demo_15693.h). Flash; UART prints only between
 * transactions / engine runs.
 *
 * Written fresh over the rf2040 15693 stack (iso15693_vcd + iso15693_reader_rf, iso15693_vicc + the generic
 * personality + iso15693_tag_engine). */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#include "demo_15693.h"
#include "rf_reader.h"
#include "iso15693_cmd.h"
#include "iso15693_frame.h"
#include "iso15693_generic.h"
#include "iso15693_reader_rf.h"
#include "iso15693_vcd.h"
#include "iso15693_vicc.h"
#include "engine/iso15693_tag_engine.h"
#include "hal/rf_thresh.h"

/* §8: the tag uses the unchanged FeliCa-style probe (>= 50 % high); its working offset is an alias */
#define ISO15693_TAG_TH_PCT FELICA_TAG_TH_PCT
_Static_assert(ISO15693_TAG_TH_PCT == FELICA_TAG_TH_PCT, "§8: rf_thresh_cal_tag_env() unchanged");

#define DEMO_DEPTH      2u   /* mask recursion depth (§12) */
#define DEMO_MAX_CARDS  8u
#define DEMO_MAX_BLOCKS ISO15693_VICC_BLOCKS_MAX
#define DEMO_MAX_BSIZE  ISO15693_VICC_BSIZE_MAX

static void print_hex(const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        printf("%02x", b[i]);
    }
}

static void print_uid(const uint8_t *air)
{
    uint8_t m[8];
    iso15693_uid_to_msb(air, m);
    print_hex(m, 8);
}

static void print_thresh(const char *what, uint16_t duty)
{
    if (duty == RF_THRESH_NONE) {
        printf("15693: %s threshold: no signal (default duty applied)\n", what);
    } else {
        printf("15693: %s threshold duty %u\n", what, (unsigned)duty);
    }
}

/* ---------------- reader ---------------- */

static uint8_t s_rd_mem[DEMO_MAX_BLOCKS * DEMO_MAX_BSIZE];

static void print_rd_diag(const char *what, rf_status_t st)
{
    const iso15693_reader_rf_diag_t *d = iso15693_reader_rf_last();
    printf("15693: %s -> %s (xfer %s, decode %s, words=%" PRIu32 "%s, starts=%" PRIu32 ", len=%" PRIu32
           ", sof/eof=%" PRIu32 "/%" PRIu32 " fc after EOF, viol bit %" PRId32 ", window=%" PRIu32 "/fc)\n",
           what, rf_status_str(st), rf_status_str(d->xfer), rf_status_str(d->decode), d->rx_words,
           d->overflow ? " overflow" : "", d->starts, d->len, d->sof_nfc, d->eof_nfc,
           d->viol_bit == UINT32_MAX ? (int32_t)-1 : (int32_t)d->viol_bit, d->window_nfc);
}

void demo_15693_reader_once(void)
{
    (void)rf_reader_tune(RF_RD_15693_ASK100);
    rf_reader_poll_begin(RF_RD_15693_ASK100);   /* searches the receive window while the last duty is not proven */
    rf_reader_diag_t diag;
    rf_reader_diag_get(&diag);
    print_thresh("reader tap", diag.duty);
    iso15693_vcd_t *v = iso15693_reader_rf_vcd();
    iso15693_inv_t inv[DEMO_MAX_CARDS];
    uint32_t n = 0, coll = 0;
    const rf_status_t st = iso15693_vcd_inventory(v, false, 0u, DEMO_DEPTH, inv, DEMO_MAX_CARDS, &n, &coll);
    rf_reader_poll_end(RF_RD_15693_ASK100, st);
    if (st != RF_OK) {
        if (st != RF_NORESP || coll != 0u) {
            print_rd_diag("inventory", st);
            if (coll != 0u) {
                printf("15693: %" PRIu32 " unresolved collision(s)\n", coll);
            }
        }
        return;
    }
    /* talk to the first card before printing (no UART between the frames of a round) */
    iso15693_sysinfo_t si;
    memset(&si, 0, sizeof si);
    const rf_status_t ss = iso15693_vcd_sysinfo(v, inv[0].uid, &si);
    rf_status_t rs = RF_NORESP;
    uint32_t nb = 0, bs = 0;
    if (ss == RF_OK && (si.has & 0x04u) != 0u) {
        nb = si.nblocks;
        bs = si.bsize;
        if (nb > DEMO_MAX_BLOCKS) {
            nb = DEMO_MAX_BLOCKS;
        }
        if (bs >= 1u && bs <= DEMO_MAX_BSIZE) {
            rs = iso15693_vcd_read(v, inv[0].uid, 0u, (uint16_t)nb, (uint8_t)bs, false, s_rd_mem, sizeof s_rd_mem,
                                   NULL);
        }
    }
#if ISO15693_DEMO_WRITE
    rf_status_t ws = RF_NORESP;
    if (rs == RF_OK && nb != 0u) {
        ws = iso15693_vcd_write(v, inv[0].uid, (uint8_t)(nb - 1u), s_rd_mem + (nb - 1u) * bs, (uint8_t)bs, false);
    }
#endif

    for (uint32_t i = 0; i < n; i++) {
        printf("15693: card %" PRIu32 " UID ", i);
        print_uid(inv[i].uid);
        printf(" DSFID %02x\n", inv[i].dsfid);
    }
    if (coll != 0u) {
        printf("15693: %" PRIu32 " unresolved collision(s)\n", coll);
    }
    if (ss != RF_OK) {
        print_rd_diag("sysinfo", ss);
        if (ss == RF_NAK) {
            printf("15693: sysinfo error %02x\n", v->last_err);
        }
        return;
    }
    printf("15693: sysinfo info %02x DSFID %02x AFI %02x blocks %u x %u B IC ref %02x\n", si.info, si.dsfid, si.afi,
           (unsigned)si.nblocks, (unsigned)si.bsize, si.ic_ref);
    if (nb == 0u) {
        return;
    }
    if (rs != RF_OK) {
        print_rd_diag("read", rs);
        if (rs == RF_NAK) {
            printf("15693: read error %02x\n", v->last_err);
        }
        return;
    }
    for (uint32_t b = 0; b < nb; b++) {
        printf("15693: block %02" PRIx32 " ", b);
        print_hex(s_rd_mem + b * bs, bs);
        printf("\n");
    }
#if ISO15693_DEMO_WRITE
    printf("15693: write back block %02" PRIx32 " -> %s\n", nb - 1u, rf_status_str(ws));
#endif
}

/* ---------------- tag ---------------- */

static uint8_t s_fid[8];
static uint8_t s_mem[ISO15693_GENERIC_MEM];    /* static: the card keeps the pointer (§9.3) */
static uint8_t s_shadow[ISO15693_GENERIC_MEM];
static iso15693_card_t s_card;
static iso15693_vicc_t s_vicc;
static bool s_tag_ready;
static iso15693_tag_stats_t s_last;

void demo_15693_set_id(const uint8_t *id, size_t len)
{
    memset(s_fid, 0, sizeof s_fid);
    if (id != NULL) {
        memcpy(s_fid, id, len < sizeof s_fid ? len : sizeof s_fid);
    }
}

static bool tag_setup(void)
{
    if (s_tag_ready) {
        return true;
    }
    if (!iso15693_tag_engine_init()) {
        printf("15693 tag: engine init FAILED\n");
        return false;
    }
    iso15693_generic_card(&s_card, s_mem, s_fid);
    if (!iso15693_vicc_init(&s_vicc, &s_card)) {
        printf("15693 tag: card image rejected (iso15693_card_ok)\n");
        return false;
    }
    memcpy(s_shadow, s_mem, sizeof s_shadow);
    printf("15693 tag: generic SLIX-like card, UID ");
    print_uid(s_card.uid);
    printf(", %u blocks x %u B\n", (unsigned)s_card.nblocks, (unsigned)s_card.bsize);
    s_tag_ready = true;
    return true;
}

static void add_stats(iso15693_tag_stats_t *a, const iso15693_tag_stats_t *b)
{
    a->frames += b->frames;
    a->lone_eofs += b->lone_eofs;
    a->crc_err += b->crc_err;
    a->frame_err += b->frame_err;
    a->answered += b->answered;
    a->late += b->late;
    a->rx_overrun += b->rx_overrun;
    a->field_resets += b->field_resets;
    a->dual_sub += b->dual_sub;
    a->low_rate += b->low_rate;
    a->coding256 += b->coding256;
    a->ignored += b->ignored;
    a->too_long += b->too_long;
    a->clock_catchups += b->clock_catchups;
    a->clock_gaps += b->clock_gaps;
}

void demo_15693_tag_run(uint32_t ms)
{
    if (!tag_setup()) {
        sleep_ms(1000);
        return;
    }
    iso15693_tag_stats_t sum;
    memset(&sum, 0, sizeof sum);
    uint16_t duty = RF_THRESH_NONE;
    for (uint32_t left = ms; left != 0u;) {
        const uint32_t chunk = left < ISO15693_RECAL_MS ? left : ISO15693_RECAL_MS;
        duty = rf_thresh_cal_tag_env();   /* session stopped: the pin is free for SIO sampling */
        iso15693_tag_stats_t st;
        (void)iso15693_tag_engine_run(&s_vicc, chunk * 1000u, &st);
        add_stats(&sum, &st);
        left -= chunk;
    }
    if (memcmp(&sum, &s_last, sizeof sum) != 0) {
        print_thresh("tag env", duty);
        printf("15693 tag: frames %" PRIu32 " (crc %" PRIu32 ", frame %" PRIu32 ", too long %" PRIu32
               ", ignored %" PRIu32 ", dual sub %" PRIu32 ", 1-of-256 %" PRIu32 ") lone EOFs %" PRIu32
               " answered %" PRIu32 " (low rate %" PRIu32 ") late %" PRIu32 " overrun %" PRIu32
               " field resets %" PRIu32 " clock catch-ups %" PRIu32 " / gaps %" PRIu32 " state %u\n",
               sum.frames, sum.crc_err, sum.frame_err, sum.too_long, sum.ignored, sum.dual_sub, sum.coding256,
               sum.lone_eofs, sum.answered, sum.low_rate, sum.late, sum.rx_overrun, sum.field_resets,
               sum.clock_catchups, sum.clock_gaps, (unsigned)s_vicc.state);
        s_last = sum;
    }
    const uint32_t bs = s_card.bsize;
    for (uint32_t b = 0; b < s_card.nblocks; b++) {
        if (memcmp(s_mem + b * bs, s_shadow + b * bs, bs) != 0) {
            printf("15693 tag: block %02" PRIx32 " written: ", b);
            print_hex(s_mem + b * bs, bs);
            printf("%s\n", ((s_card.lock[b >> 3] >> (b & 7u)) & 1u) ? " (locked)" : "");
            memcpy(s_shadow + b * bs, s_mem + b * bs, bs);
        }
    }
}
