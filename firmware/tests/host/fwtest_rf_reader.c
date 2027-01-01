// SPDX-License-Identifier: MIT
/* Host test (docs/m3-design.md §3.8, §5.6; M3-S1): the REAL src/app/rf_reader.c (+ rf_reader_frame.c and
 * rf_arena.c) against mocks of the four reader transports (iso14a_reader_xfer, iso14b_rf_xfer_ex,
 * felica_rf_xfer, iso15693_rf_xfer), the carrier, the engine init and the threshold HAL. Checked, per
 * protocol, the job -> transport mapping and the transport -> result mapping:
 *  - 14A: framed TX bits (REQA 7 bits, CRC_A appended, ParityDisable raw stream), FDT n 9, the answer window
 *    (W = wait_nfc | (FWI + 9) * 128 | 18 * 128, rx_wait = W - FDT(9)), the RX bound (2 bytes for a 1-byte
 *    no-CRC TX, min(rx_max, 66) else, 0 = TX only); the answer: parity checked (RF_PARITYERR, rx_len 0),
 *    parity ignored (PARITY_OFF / THRU), parity as data (RX_RAW_PAR: rx_len = de-interleaved bytes, the
 *    raw stream in rx, CRC over the data); RX_CRC -> RF_CRCERR with the data; 4-bit answers (rx_last_bits);
 *    RF_OVERFLOW with rx_len = rx_max; transport errors pass with rx_len 0 (a 14A RF_COLLISION frame: the
 *    data parity-ignored + coll_pos, M3-S1b);
 *  - 14B: wire = tx + CRC_B with TX_CRC, egt_q = 4 * min(EGT, 6), wait = wait_nfc | 4096 * 2^min(FWI, 14)
 *    capped at RF_ENGINE_MAX_XFER_NFC; RX_CRC; RF_OVERFLOW passes rx_len;
 *  - FeliCa: Polling TSN windows (slot only with TX_CRC), other commands' open / window (default and
 *    explicit), the host CRC stripped on the raw path, the first good frame, the answer layout (TX_CRC:
 *    LEN..data + CRC BE, sync_ok; raw: B2 4D + ...), rx_len = the whole answer with rx_max bytes written;
 *  - 15693 (both profiles): wire + CRC, wait kind T1 / WRITE (write-alike commands, explicit long wait),
 *    EOF_ONLY (n 0, wire NULL), RX_CRC;
 *  - unbuilt profiles and bad jobs -> RF_PARAM; rf_reader_field: off, on per protocol (engine init, field,
 *    threshold: adaptive reader-tap calibration cached per protocol only once a field was
 *    found), the RF_APP_FIELD_GUARD_US guard. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "rf_reader.h"
#include "rf_mf1_exec.h"
#include "nfcstatus.h"
#include "app/rf_arena.h"
#include "rf_engine.h"
#include "rf2040_carrier.h"
#include "rf2040_pins.h"
#include "rf_thresh_search.h"
#include "hal/rf_thresh.h"
#include "hal/rf_carrier.h"
#include "iso14a.h"
#include "iso14a_pcd.h"
#include "iso14a_reader.h"
#include "iso14a_picc.h"
#include "rf_rd_search.h"
#include "iso14b_frame.h"
#include "iso14b_reader_rf.h"
#include "felica_frame.h"
#include "felica_pcd.h"
#include "felica_reader_rf.h"
#include "iso15693_frame.h"
#include "iso15693_reader_rf.h"
#include "iso15693_vcd.h"
#include "pn532_cmd.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---- HAL mocks ---- */
static int g_field_on, g_field_off, g_eng_init, g_cal, g_waited, g_async, g_applies;
static uint16_t g_applied, g_cal_ret;
static uint32_t g_wait_us;
static uint32_t g_now = 1000u;
static uint64_t g_epoch;
/* c2-fix R6 timing model (off by default): each apply advances the clock by the DAC filter settle
 * (rf_thresh_settle_us, the real rf_thresh_apply's wait), each peak probe by g_cal_us */
static bool g_time_model;
static uint32_t g_settle_ref = UINT32_MAX, g_cal_us;
static uint16_t g_apply_log[256];
static unsigned g_apply_n;
static bool (*g_tcancel)(void);
static bool g_tcancelled;
static bool g_field;
#if RF2040_CARRIER_V1_0_0
static bool g_high, g_held, g_busy, g_idle = true;
static unsigned g_idle_checks, g_polarity_calls;
#endif
void rf_tx_apply(void) {}
void rf_field_on(void) { g_field_on++; g_field = true; }
void rf_field_off(void) { g_field_off++; g_field = false; }
bool rf_field_is_on(void) { return g_field; }
bool rf_engine_init(void) { g_eng_init++; return true; }
uint32_t rf_thresh_apply(uint16_t duty)
{
    const uint32_t fs = RF_DAC_TOP + 1u;
    const uint32_t step = g_settle_ref == UINT32_MAX ? fs : (duty > g_settle_ref ? duty - g_settle_ref : g_settle_ref - duty);
    const uint32_t us = rf_thresh_settle_us(step, fs);
    if (g_time_model) g_now += us;
    g_settle_ref = duty;
    g_applied = duty;
    g_applies++;
    if (g_apply_n < sizeof g_apply_log / sizeof g_apply_log[0]) g_apply_log[g_apply_n] = duty;
    g_apply_n++;
    return g_time_model ? us : 0u;
}
void rf_thresh_apply_async(uint16_t duty) { g_async++; g_applied = duty; g_settle_ref = UINT32_MAX; }
void rf_thresh_set_cancel(bool (*cancel)(void)) { g_tcancel = cancel; }
bool rf_thresh_cancelled(void) { return g_tcancelled; }
uint16_t rf_thresh_cal_reader_peak(void)
{
    g_cal++;
    g_now += g_cal_us;
    g_tcancelled = g_tcancel != NULL && g_tcancel();
    if (g_tcancelled) {
        g_applied = 1u;   /* a probe duty, unsettled */
        return RF_THRESH_NONE;
    }
    if (g_cal_ret != RF_THRESH_NONE) {
        g_applied = g_cal_ret;
        g_settle_ref = g_cal_ret;
    }
    return g_cal_ret;
}
void busy_wait_us_32(uint32_t us) { g_waited++; g_wait_us = us; }
uint32_t time_us_32(void) { return g_now; }
uint64_t time_us_64(void) { return g_epoch + g_now; }

/* ---- transport mocks ---- */
static int g_calls;
static rf_status_t g_ret;

/* 14A */
static iso14a_pcd_tx_t g_a_tx;
static uint8_t g_a_txbits[ISO14A_MAX_FRAME_BITS / 8u + 2u];
static uint8_t g_a_ans[(ISO14A_MAX_FRAME_BITS + 7u) / 8u + 2u];
static uint32_t g_a_ans_bits;
static int32_t g_a_coll = -1;   /* RF_COLLISION: framed bit index of the collision (S1b) */
/* c2-fix R6: the repo's PICC model as the card (it hears every frame; the reader hears its answer only when
 * the applied duty lies in [g_win_lo, g_win_hi]); every frame logged (bits, first byte) */
static bool g_picc_on, g_drop_hlta;
static iso14a_picc_t g_picc, g_picc2;
static bool g_two;               /* a second card: answers combine, differing bits collide */
static uint16_t g_win_lo, g_win_hi;
static uint32_t g_xfer_us = 600u;
static struct { uint8_t nbits, b0; bool heard; } g_fr[512];
static unsigned g_fr_n;
static bool heard(void) { return g_applied >= g_win_lo && g_applied <= g_win_hi; }
static rf_status_t picc_xfer(const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    if (g_time_model) g_now += g_xfer_us;
    const bool h = heard();
    if (g_fr_n < sizeof g_fr / sizeof g_fr[0]) g_fr[g_fr_n] = (__typeof__(g_fr[0])){ (uint8_t)tx->nbits, tx->bits[0], false };
    g_fr_n++;
    if (g_drop_hlta && tx->nbits == 9u) return RF_OK;
    iso14a_picc_resp_t resp;
    memset(&resp, 0, sizeof resp);
    iso14a_picc_rx(&g_picc, tx->bits, tx->nbits, RF_OK, &resp);
    if (g_two) {
        iso14a_picc_resp_t r2;
        memset(&r2, 0, sizeof r2);
        iso14a_picc_rx(&g_picc2, tx->bits, tx->nbits, RF_OK, &r2);
        if (r2.nbits != 0u && resp.nbits != 0u && h && tx->rx_max_bits != 0u) {
            const uint32_t n = resp.nbits > r2.nbits ? resp.nbits : r2.nbits;
            int32_t c = -1;
            memset(rx->bits, 0, (n + 7u) / 8u);
            for (uint32_t k = 0; k < n; k++) {
                const unsigned x = k < resp.nbits ? (resp.bits[k >> 3] >> (k & 7u)) & 1u : 0u;
                const unsigned y = k < r2.nbits ? (r2.bits[k >> 3] >> (k & 7u)) & 1u : 0u;
                if (x != y && c < 0) c = (int32_t)k;
                if (x | y) rx->bits[k >> 3] |= (uint8_t)(1u << (k & 7u));
            }
            rx->nbits = n;
            rx->coll_bit = c;
            return c >= 0 ? RF_COLLISION : RF_OK;
        }
        if (resp.nbits == 0u) resp = r2;
    }
    if (resp.nbits == 0u || tx->rx_max_bits == 0u) return tx->rx_max_bits == 0u ? RF_OK : RF_NORESP;
    if (!h) return RF_NORESP;
    if (g_fr_n <= sizeof g_fr / sizeof g_fr[0]) g_fr[g_fr_n - 1u].heard = true;
    memcpy(rx->bits, resp.bits, (resp.nbits + 7u) / 8u);
    rx->nbits = resp.nbits;
    return RF_OK;
}
static iso14a_pcd_t g_pcd;
iso14a_pcd_t *iso14a_reader_pcd(void) { return &g_pcd; }
rf_status_t iso14a_reader_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    (void)ctx;
    g_calls++;
    if (g_picc_on) {
        rx->nbits = 0;
        rx->coll_bit = -1;
        return picc_xfer(tx, rx);
    }
    g_a_tx = *tx;
    memset(g_a_txbits, 0, sizeof g_a_txbits);
    memcpy(g_a_txbits, tx->bits, (tx->nbits + 7u) / 8u);
    rx->nbits = 0;
    rx->coll_bit = -1;
    if (g_ret == RF_COLLISION && g_a_coll >= 0) {   /* a complete frame with a collided bit (S1b) */
        memcpy(rx->bits, g_a_ans, (g_a_ans_bits + 7u) / 8u);
        rx->nbits = g_a_ans_bits;
        rx->coll_bit = g_a_coll;
        return RF_COLLISION;
    }
    if (g_ret != RF_OK) {
        return g_ret;
    }
    if (tx->rx_max_bits == 0u) {
        return RF_OK;
    }
    uint32_t n = g_a_ans_bits;
    if (n > rx->max_bits) {
        return RF_OVERFLOW;
    }
    memcpy(rx->bits, g_a_ans, (n + 7u) / 8u);
    rx->nbits = n;
    return RF_OK;
}

/* set the 14A answer: bytes framed with parity; flip_par >= 0 flips that byte's parity bit */
static void a_answer(const uint8_t *b, size_t n, unsigned last_bits, int flip_par)
{
    const size_t nb = last_bits ? 8u * (n - 1u) + last_bits : 8u * n;
    memset(g_a_ans, 0, sizeof g_a_ans);
    g_a_ans_bits = (uint32_t)iso14a_frame_bits(b, nb, true, g_a_ans, ISO14A_MAX_FRAME_BITS);
    if (flip_par >= 0) {
        const size_t i = 9u * (size_t)flip_par + 8u;
        g_a_ans[i >> 3] ^= (uint8_t)(1u << (i & 7u));
    }
}

/* 14B */
static uint8_t g_b_wire[300], g_b_ans[300];
static uint32_t g_b_n, g_b_wait, g_b_ans_n;
static iso14b_pcd_tx_t g_b_cfg;
static bool g_b_cfg_null;
rf_status_t iso14b_rf_xfer_ex(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                              uint32_t rx_max, uint32_t *rx_len, const iso14b_pcd_tx_t *tx)
{
    (void)ctx;
#if RF2040_CARRIER_V1_0_0
    CHECK(!g_field || (!g_high && g_held), "14B always transmits with low bias and quiet LEDs");
#endif
    g_calls++;
    memcpy(g_b_wire, wire, n);
    g_b_n = n;
    g_b_wait = wait_nfc;
    g_b_cfg_null = tx == NULL;
    if (tx) {
        g_b_cfg = *tx;
    }
    *rx_len = 0;
    if (g_ret != RF_OK) {
        return g_ret;
    }
    if (g_b_ans_n > rx_max) {
        memcpy(rx, g_b_ans, rx_max);
        *rx_len = rx_max;
        return RF_OVERFLOW;
    }
    memcpy(rx, g_b_ans, g_b_ans_n);
    *rx_len = g_b_ans_n;
    return RF_OK;
}

/* FeliCa */
static bool g_f_win_on;
static unsigned g_f_polls;
static felica_pcd_req_t g_f_rq;
static uint8_t g_f_pkt[FELICA_PKT_MAX];
static felica_pcd_resp_t g_f_resp[4];
static uint32_t g_f_nresp;
static const felica_pcd_resp_t *g_f_resp_arg;
rf_status_t felica_rf_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp, uint32_t max, uint32_t *n)
{
    (void)ctx;
    g_calls++;
    g_f_rq = *rq;
    memcpy(g_f_pkt, rq->pkt, rq->pkt[0]);
    g_f_resp_arg = resp;
    *n = 0;
    if (g_f_win_on) {   /* c2-fix R6: a FeliCa card heard only inside the window */
        if (g_time_model) g_now += 3000u;
        g_f_polls++;
        if (!rq->polling || !heard()) return RF_OK;
        resp[0] = (felica_pcd_resp_t){ .st = RF_OK, .len = 18u, .pkt = { 18u, 1u, 1, 2, 3, 4, 5, 6, 7, 8 } };
        *n = 1u;
        return RF_OK;
    }
    if (g_ret != RF_OK) {
        return g_ret;
    }
    CHECK(max >= g_f_nresp, "FeliCa resp max %u", (unsigned)max);
    memcpy(resp, g_f_resp, g_f_nresp * sizeof *resp);
    *n = g_f_nresp;
    return RF_OK;
}

/* 15693 */
static bool g_v_win_on;
static unsigned g_v_invs;
static bool g_v_two;             /* two tags: a single-slot inventory collides inside the window */
static uint8_t g_v_wire[80], g_v_ans[80];
static uint32_t g_v_n, g_v_wait, g_v_ans_n, g_v_rx_max;
static bool g_v_wire_null;
rf_status_t iso15693_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                             uint32_t *rx_len)
{
    (void)ctx;
    g_calls++;
    g_v_wire_null = wire == NULL;
    if (wire) {
        memcpy(g_v_wire, wire, n);
    }
    g_v_n = n;
    g_v_wait = wait;
    g_v_rx_max = rx_max;
    *rx_len = 0;
    if (g_v_win_on) {   /* c2-fix R6: one VICC heard only inside the window */
        if (g_time_model) g_now += 2000u;
        g_v_invs++;
        if (!heard() || rx_max < 12u) return RF_NORESP;
        if (g_v_two) return RF_COLLISION;
        uint8_t a[12] = { 0, 0, 1, 2, 3, 4, 5, 6, 4, 0xE0 };
        iso14b_crc_append(a, 10u);
        memcpy(rx, a, 12u);
        *rx_len = 12u;
        return RF_OK;
    }
    if (g_ret != RF_OK) {
        return g_ret;
    }
    if (g_v_ans_n > rx_max) {
        /* Match iso15693_rx_decode: decoder truncation fills the buffer.
         * Engine/capture overflow via g_ret above has zero delivered bytes. */
        memcpy(rx, g_v_ans, rx_max);
        *rx_len = rx_max;
        return RF_OVERFLOW;
    }
    memcpy(rx, g_v_ans, g_v_ans_n);
    *rx_len = g_v_ans_n;
    return RF_OK;
}

/* ---- helpers ---- */
static unsigned bit_at(const uint8_t *b, size_t i)
{
    return (b[i >> 3] >> (i & 7u)) & 1u;
}

static rf_xfer_job_t job(uint8_t proto, uint8_t flags, const uint8_t *tx, uint16_t len, uint8_t *rx, uint16_t rx_max)
{
    rf_xfer_job_t j;
    memset(&j, 0, sizeof j);
    j.proto = proto;
    j.flags = flags;
    j.tx = tx;
    j.tx_len = len;
    j.rx = rx;
    j.rx_max = rx_max;
    return j;
}

static void reset(void)
{
    g_calls = 0;
    g_ret = RF_OK;
    g_a_coll = -1;
}

/* ---- 14A ---- */
static void test_14a(void)
{
    const uint32_t fdt = iso14a_fdt_nfc(ISO14A_PCD_FDT_N, true);
    uint8_t rx[80], frame[80];
    rf_xfer_out_t o;
    /* REQA -> ATQA */
    reset();
    const uint8_t reqa = 0x26;
    const uint8_t atqa[2] = { 0x44, 0x00 };
    a_answer(atqa, 2, 0, -1);
    rf_xfer_job_t j = job(RF_RD_14A, 0, &reqa, 1, rx, sizeof rx);
    j.tx_last_bits = 7;
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.st == RF_OK, "REQA st %d", o.st);
    CHECK(g_a_tx.nbits == 7u && (g_a_txbits[0] & 0x7Fu) == 0x26u && g_a_tx.fdt_n == ISO14A_PCD_FDT_N, "REQA bits");
    CHECK(g_a_tx.rx_wait_nfc == 18u * 128u - fdt, "REQA window %u", (unsigned)g_a_tx.rx_wait_nfc);
    CHECK(g_a_tx.rx_max_bits == 18u, "REQA rx bound 2 bytes: %u", (unsigned)g_a_tx.rx_max_bits);
    CHECK(o.rx_len == 2u && o.rx_last_bits == 0u && rx[0] == 0x44 && rx[1] == 0x00, "ATQA");
    /* RATS-like: TX_CRC + RX_CRC, FWI 4 */
    for (int bad = 0; bad < 2; bad++) {
        reset();
        const uint8_t rats[2] = { 0xE0, 0x50 };
        uint8_t ats[7] = { 0x05, 0x78, 0x80, 0x70, 0x02 };
        iso14a_append_crc(ats, 5);
        if (bad) {
            ats[6] ^= 1u;
        }
        a_answer(ats, 7, 0, -1);
        memset(rx, 0, sizeof rx);
        j = job(RF_RD_14A, RF_XF_TX_CRC | RF_XF_RX_CRC, rats, 2, rx, sizeof rx);
        j.fwi = 4;
        const rf_status_t st = rf_reader_xfer(&j, &o);
        CHECK(st == (bad ? RF_CRCERR : RF_OK) && o.st == st, "ATS st %d bad %d", st, bad);
        CHECK(o.rx_len == 7u && memcmp(rx, ats, 7) == 0, "ATS data with CRC, len %u", o.rx_len);
        uint8_t want[4] = { 0xE0, 0x50 };
        iso14a_append_crc(want, 2);
        size_t wb = iso14a_frame_bits(want, 32, true, frame, sizeof frame * 8u);
        CHECK(g_a_tx.nbits == wb && memcmp(g_a_txbits, frame, (wb + 7u) / 8u) == 0, "RATS framed + CRC");
        CHECK(g_a_tx.rx_wait_nfc == 13u * 128u - fdt, "FWI window");
        CHECK(g_a_tx.rx_max_bits == 66u * 9u, "rx bound min(rx_max, 66)");
    }
    /* parity error */
    reset();
    const uint8_t two[2] = { 0x30, 0x04 };
    const uint8_t ans[4] = { 1, 2, 3, 4 };
    a_answer(ans, 4, 0, 2);
    j = job(RF_RD_14A, 0, two, 2, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARITYERR && o.rx_len == 0u, "parity error -> RF_PARITYERR, no data");
    /* parity ignored: THRU and PARITY_OFF */
    for (int k = 0; k < 2; k++) {
        reset();
        a_answer(ans, 4, 0, 1);
        memset(rx, 0, sizeof rx);
        j = job(RF_RD_14A, k ? RF_XF_PARITY_OFF : RF_XF_THRU, two, 2, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 4u && memcmp(rx, ans, 4) == 0, "parity ignored %d", k);
        if (k) {   /* ParityDisable TX: the raw 16 bits */
            CHECK(g_a_tx.nbits == 16u && g_a_txbits[0] == 0x30 && g_a_txbits[1] == 0x04, "PARITY_OFF raw TX");
        } else {
            CHECK(g_a_tx.nbits == 18u, "THRU TX keeps parity");
        }
    }
    /* parity as data, with and without RX_CRC */
    for (int crc = 0; crc < 2; crc++) {
        reset();
        uint8_t d[6] = { 0xA0, 0x55, 0x0F, 0xF0 };
        iso14a_append_crc(d, 4);
        a_answer(d, 6, 0, crc ? -1 : 3);   /* parity is data: a flipped parity bit is no error */
        memset(rx, 0xEE, sizeof rx);
        j = job(RF_RD_14A, (uint8_t)(RF_XF_RX_RAW_PAR | (crc ? RF_XF_RX_CRC : 0)), two, 2, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 6u, "raw par st len %u", o.rx_len);
        bool same = true;
        for (uint32_t i = 0; i < g_a_ans_bits; i++) {
            same = same && bit_at(rx, i) == bit_at(g_a_ans, i);
        }
        CHECK(same && rx[(54u + 7u) / 8u] == 0xEEu, "raw par stream in rx, ceil(54/8) bytes");
        CHECK(o.rx_last_bits == (54u & 7u), "raw par last bits");
        if (crc) {   /* a broken CRC under RX_CRC */
            d[5] ^= 0x80u;
            a_answer(d, 6, 0, -1);
            CHECK(rf_reader_xfer(&j, &o) == RF_CRCERR && o.rx_len == 6u, "raw par CRC error");
        }
    }
    /* 4-bit ACK */
    reset();
    const uint8_t ack = 0x0A;
    a_answer(&ack, 1, 4, -1);
    j = job(RF_RD_14A, RF_XF_TX_CRC, two, 2, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 1u && o.rx_last_bits == 4u && (rx[0] & 0x0F) == 0x0A, "ACK");
    /* ... under RX_CRC -> CRC error with the data */
    j.flags |= RF_XF_RX_CRC;
    CHECK(rf_reader_xfer(&j, &o) == RF_CRCERR && o.rx_len == 1u && o.rx_last_bits == 4u, "ACK under RX_CRC");
    /* overflow */
    reset();
    uint8_t big[16];
    for (int i = 0; i < 16; i++) {
        big[i] = (uint8_t)(i * 7);
    }
    a_answer(big, 16, 0, -1);
    memset(rx, 0xEE, sizeof rx);
    j = job(RF_RD_14A, 0, two, 2, rx, 5);
    CHECK(rf_reader_xfer(&j, &o) == RF_OVERFLOW && o.rx_len == 5u && memcmp(rx, big, 5) == 0 && rx[5] == 0xEE,
          "overflow: rx_max bytes");
    CHECK(g_a_tx.rx_max_bits == 45u, "rx bound = rx_max");
    /* TX only */
    reset();
    j = job(RF_RD_14A, RF_XF_TX_CRC, two, 2, NULL, 0);
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 0u && g_a_tx.rx_max_bits == 0u, "TX only");
    j = job(RF_RD_14A, 0, &reqa, 1, NULL, 0);
    j.tx_last_bits = 7u;
    a_answer(atqa, sizeof atqa, 0, -1);
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 0u && g_a_tx.rx_max_bits == 0u,
          "TX-only short frame does not open an ATQA window");
    /* explicit wait */
    reset();
    a_answer(atqa, 2, 0, -1);
    j = job(RF_RD_14A, 0, two, 2, rx, sizeof rx);
    j.wait_nfc = 50000;
    (void)rf_reader_xfer(&j, &o);
    CHECK(g_a_tx.rx_wait_nfc == 50000u - fdt, "explicit wait");
    j.wait_nfc = 100;
    (void)rf_reader_xfer(&j, &o);
    CHECK(g_a_tx.rx_wait_nfc == 0u, "wait below FDT -> 0");
    /* transport errors */
    const rf_status_t errs[] = { RF_NORESP, RF_TIMEOUT, RF_FRAMEERR, RF_COLLISION, RF_FIELD_OFF };
    for (unsigned k = 0; k < sizeof errs / sizeof errs[0]; k++) {
        reset();
        g_ret = errs[k];
        j = job(RF_RD_14A, 0, two, 2, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == errs[k] && o.rx_len == 0u && o.st == errs[k], "error %d", errs[k]);
    }
    /* collision (S1b): the frame parity-ignored, coll_pos = the 1-based data bit (framed index i -> 8 data
     * bits per 9; a parity bit reports the next data bit) */
    {
        const uint8_t uidcl[5] = { 0x88, 0x04, 0x12, 0x34, 0xAA };
        const struct { int32_t i; uint16_t pos; } cs[] = { { 0, 1 }, { 3, 4 }, { 8, 9 }, { 9, 9 }, { 13, 13 },
                                                           { 26, 25 }, { 44, 41 } };
        for (unsigned k = 0; k < sizeof cs / sizeof cs[0]; k++) {
            reset();
            a_answer(uidcl, 5, 0, -1);
            g_ret = RF_COLLISION;
            g_a_coll = cs[k].i;
            j = job(RF_RD_14A, 0, two, 2, rx, sizeof rx);
            memset(rx, 0, sizeof rx);
            CHECK(rf_reader_xfer(&j, &o) == RF_COLLISION && o.st == RF_COLLISION && o.rx_len == 5u &&
                  o.rx_last_bits == 0u && memcmp(rx, uidcl, 5) == 0 && o.coll_pos == cs[k].pos,
                  "collision at framed bit %d -> pos %u (got len %u pos %u)", (int)cs[k].i, cs[k].pos, o.rx_len,
                  o.coll_pos);
        }
        reset();
        a_answer(uidcl, 5, 0, -1);
        g_ret = RF_COLLISION;
        g_a_coll = 4;
        j = job(RF_RD_14A, 0, two, 2, rx, 3);
        CHECK(rf_reader_xfer(&j, &o) == RF_COLLISION && o.rx_len == 3u && o.coll_pos == 5u, "collision, rx_max 3");
        reset();
        a_answer(atqa, 2, 0, -1);
        j = job(RF_RD_14A, 0, two, 2, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.coll_pos == 0u, "no collision -> coll_pos 0");
    }
    /* bad jobs */
    reset();
    j = job(RF_RD_14A, 0, two, 0, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0, "tx_len 0");
    /* S1 review fix: TxLastBit is ignored with TX CRC (S10 X_RegPara.h:120 "only valid when TxCrcEn is
     * disabled"): the frame goes out with full bytes, 4 x 9 framed bits, as with TxLastBit 0 */
    j = job(RF_RD_14A, RF_XF_TX_CRC, two, 2, rx, sizeof rx);
    j.tx_last_bits = 4;
    a_answer(atqa, 2, 0, -1);
    CHECK(rf_reader_xfer(&j, &o) != RF_PARAM && g_calls == 1 && g_a_tx.nbits == 36u,
          "TX CRC: TxLastBit 4 ignored (calls %d, nbits %u)", g_calls, (unsigned)g_a_tx.nbits);
    reset();
    uint8_t long_tx[70] = { 0 };
    j = job(RF_RD_14A, RF_XF_TX_CRC, long_tx, 65, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0, "65 + CRC too long");
    j = job(RF_RD_14A, 0, NULL, 2, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARAM, "NULL tx");
    j = job(RF_RD_14A, 0, two, 2, NULL, 4);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARAM, "NULL rx with rx_max");
    CHECK(rf_reader_xfer(NULL, &o) == RF_PARAM && o.st == RF_PARAM, "NULL job");
    CHECK(rf_reader_xfer(&j, NULL) == RF_PARAM, "NULL out");
}

/* ---- 14B ---- */
static void test_14b(void)
{
    uint8_t rx[64];
    rf_xfer_out_t o;
    const uint8_t reqb[3] = { 0x05, 0x00, 0x08 };
    for (int bad = 0; bad < 2; bad++) {
        reset();
        uint8_t atqb[14] = { 0x50, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
        iso14b_crc_append(atqb, 12);
        if (bad) {
            atqb[13] ^= 1u;
        }
        memcpy(g_b_ans, atqb, 14);
        g_b_ans_n = 14;
        rf_xfer_job_t j = job(RF_RD_14B, RF_XF_TX_CRC | RF_XF_RX_CRC, reqb, 3, rx, sizeof rx);
        j.fwi = 4;
        j.egt = 9;
        CHECK(rf_reader_xfer(&j, &o) == (bad ? RF_CRCERR : RF_OK) && o.rx_len == 14u && memcmp(rx, atqb, 14) == 0,
              "ATQB bad %d", bad);
        uint8_t w[5] = { 0x05, 0x00, 0x08 };
        iso14b_crc_append(w, 3);
        CHECK(g_b_n == 5u && memcmp(g_b_wire, w, 5) == 0, "wire + CRC_B");
        CHECK(g_b_wait == (4096u << 4), "wait FWI 4: %u", (unsigned)g_b_wait);
        CHECK(!g_b_cfg_null && g_b_cfg.egt_q == 24u && g_b_cfg.sof_low_q == 0u && g_b_cfg.sof_high_q == 0u &&
                  g_b_cfg.eof_q == 0u, "EGT 9 clamped to 6 etu = 24 q");
    }
    reset();
    g_b_ans_n = 0;
    rf_xfer_job_t j = job(RF_RD_14B, 0, reqb, 3, rx, sizeof rx);
    j.fwi = 15;
    j.egt = 2;
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && g_b_n == 3u && g_b_wait == RF_ENGINE_MAX_XFER_NFC && g_b_cfg.egt_q == 8u,
          "no CRC, FWI 15 -> engine cap, EGT 2");
    j.fwi = 0;
    (void)rf_reader_xfer(&j, &o);
    CHECK(g_b_wait == 4096u, "FWI 0");
    j.wait_nfc = 12345;
    (void)rf_reader_xfer(&j, &o);
    CHECK(g_b_wait == 12345u, "explicit wait");
    /* overflow passes rx_len */
    memset(g_b_ans, 0x77, sizeof g_b_ans);
    g_b_ans_n = 40;
    j = job(RF_RD_14B, RF_XF_RX_CRC, reqb, 3, rx, 10);
    CHECK(rf_reader_xfer(&j, &o) == RF_OVERFLOW && o.rx_len == 10u, "overflow");
    g_ret = RF_NORESP;
    CHECK(rf_reader_xfer(&j, &o) == RF_NORESP && o.rx_len == 0u, "no answer");
    reset();
    uint8_t big[256] = { 0 };
    j = job(RF_RD_14B, RF_XF_TX_CRC, big, 255, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0, "255 + CRC too long");
    j.flags = 0;
    j.tx_len = 256;
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && g_b_n == 256u, "256 raw fits");
}

/* ---- FeliCa ---- */
static void fel_resp(felica_pcd_resp_t *r, rf_status_t st, const uint8_t *pkt, uint16_t len)
{
    memset(r, 0, sizeof *r);
    r->st = st;
    r->len = len;
    memcpy(r->pkt, pkt, len);
}

static void test_felica(void)
{
    uint8_t rx[64];
    rf_xfer_out_t o;
    const uint8_t poll[6] = { 0x06, 0x00, 0xFF, 0xFF, 0x01, 0x03 };
    uint8_t pres[18] = { 0x12, 0x01, 1, 2, 3, 4, 5, 6, 7, 8, 0x10, 0x0B, 0x4B, 0x42, 0x84, 0x85, 0xD0, 0xFF };
    /* TX_CRC Polling, slot 3: first frame broken, second good */
    reset();
    fel_resp(&g_f_resp[0], RF_FRAMEERR, pres, 18);
    fel_resp(&g_f_resp[1], RF_OK, pres, 18);
    g_f_nresp = 2;
    rf_xfer_job_t j = job(RF_RD_FELICA212, RF_XF_TX_CRC | RF_XF_RX_CRC, poll, 6, rx, sizeof rx);
    j.slot = 3;
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 20u && o.sync_ok == 1u, "Polling st len %u", o.rx_len);
    const uint16_t c = felica_crc(pres, 18);
    CHECK(memcmp(rx, pres, 18) == 0 && rx[18] == (uint8_t)(c >> 8) && rx[19] == (uint8_t)c, "LEN..data + CRC BE");
    CHECK(g_f_rq.polling == 1u && g_f_rq.rx_open_nfc == FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC &&
              g_f_rq.rx_window_nfc == FELICA_RD_EARLY_NFC + 4u * FELICA_SLOT_NFC + FELICA_RD_TAIL_NFC,
          "Polling window slot 3");
    CHECK(memcmp(g_f_pkt, poll, 6) == 0 && g_f_resp_arg == rf_arena.fel.poll_resp, "packet, arena scratch");
    /* raw path: the host's CRC stripped, slot ignored, B2 4D prefix */
    reset();
    uint8_t raw[8];
    memcpy(raw, poll, 6);
    const uint16_t pc = felica_crc(poll, 6);
    raw[6] = (uint8_t)(pc >> 8);
    raw[7] = (uint8_t)pc;
    g_f_nresp = 1;
    fel_resp(&g_f_resp[0], RF_OK, pres, 18);
    j = job(RF_RD_FELICA212, 0, raw, 8, rx, sizeof rx);
    j.slot = 3;
    memset(rx, 0, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 22u && o.sync_ok == 0u, "raw Polling");
    CHECK(rx[0] == 0xB2 && rx[1] == 0x4D && memcmp(rx + 2, pres, 18) == 0 && rx[20] == (uint8_t)(c >> 8) &&
              rx[21] == (uint8_t)c, "raw answer layout");
    CHECK(memcmp(g_f_pkt, poll, 6) == 0 && g_f_rq.rx_window_nfc == FELICA_RD_EARLY_NFC + FELICA_SLOT_NFC +
                                                                        FELICA_RD_TAIL_NFC, "raw: CRC stripped, slot 0");
    /* raw without a CRC */
    j = job(RF_RD_FELICA212, 0, poll, 6, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && memcmp(g_f_pkt, poll, 6) == 0, "raw, no host CRC");
    /* a non-Polling command: default and explicit window; truncated copy */
    reset();
    const uint8_t rd[16] = { 0x10, 0x06, 1, 2, 3, 4, 5, 6, 7, 8, 0x01, 0x0B, 0x00, 0x01, 0x80, 0x00 };
    g_f_nresp = 1;
    fel_resp(&g_f_resp[0], RF_OK, pres, 18);
    memset(rx, 0xEE, sizeof rx);
    j = job(RF_RD_FELICA212, RF_XF_TX_CRC, rd, 16, rx, 10);
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 20u && memcmp(rx, pres, 10) == 0 && rx[10] == 0xEE,
          "full rx_len, rx_max bytes copied");
    CHECK(g_f_rq.polling == 0u && g_f_rq.rx_open_nfc == FELICA_RD_MIN_TURN_NFC &&
              g_f_rq.rx_window_nfc == 135600u + FELICA_PCD_MAX_FRAME_NFC, "default window");
    j.wait_nfc = 40000;
    (void)rf_reader_xfer(&j, &o);
    CHECK(g_f_rq.rx_window_nfc == 40000u + FELICA_PCD_MAX_FRAME_NFC, "explicit window");
    /* no good frame */
    g_f_nresp = 0;
    CHECK(rf_reader_xfer(&j, &o) == RF_NORESP && o.rx_len == 0u, "no frame");
    g_f_nresp = 1;
    g_f_resp[0].st = RF_FRAMEERR;
    CHECK(rf_reader_xfer(&j, &o) == RF_FRAMEERR && o.rx_len == 0u, "bad frame only");
    g_ret = RF_FIELD_OFF;
    CHECK(rf_reader_xfer(&j, &o) == RF_FIELD_OFF, "transport error");
    /* bad packets */
    reset();
    const uint8_t badlen[4] = { 0x05, 0x00, 0xFF, 0xFF };
    j = job(RF_RD_FELICA212, RF_XF_TX_CRC, badlen, 4, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0, "LEN != tx_len");
    j = job(RF_RD_FELICA212, RF_XF_TX_CRC, badlen, 1, rx, sizeof rx);
    CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0, "1 byte");
    fel_resp(&g_f_resp[0], RF_OK, pres, 18);
    j = job(RF_RD_FELICA424, RF_XF_TX_CRC | RF_XF_RX_CRC, poll, 6, rx, sizeof rx);
    j.slot = 3;
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && o.rx_len == 20 && memcmp(rx, pres, 18) == 0 &&
              g_f_rq.rate424 && g_f_rq.polling == 1u &&
              g_f_rq.rx_window_nfc == FELICA_RD_EARLY_NFC + 4u * FELICA_SLOT_NFC + FELICA_RD_TAIL_NFC,
          "424 Polling uses the same slot timing");
    j = job(RF_RD_FELICA424, RF_XF_TX_CRC, rd, 16, rx, sizeof rx);
    j.wait_nfc = 40000u;
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && g_f_rq.rate424 && !g_f_rq.polling &&
              g_f_rq.rx_window_nfc == 40000u + FELICA_PCD_MAX_FRAME_NFC / 2u, "424 read window");
    j.proto = RF_RD_FELICA212;
    CHECK(rf_reader_xfer(&j, &o) == RF_OK && !g_f_rq.rate424, "424 -> 212 resets rate");
}

/* ---- 15693 ---- */
static void test_15693(void)
{
    uint8_t rx[64];
    rf_xfer_out_t o;
    const uint8_t inv[3] = { 0x26, 0x01, 0x00 };
    for (int p = 0; p < 2; p++) {
        const uint8_t proto = p ? RF_RD_15693_ASK10 : RF_RD_15693_ASK100;
        for (int bad = 0; bad < 2; bad++) {
            reset();
            uint8_t a[12] = { 0x00, 0x00, 1, 2, 3, 4, 5, 6, 7, 0xE0 };
            iso14b_crc_append(a, 10);
            if (bad) {
                a[10] ^= 4u;
            }
            memcpy(g_v_ans, a, 12);
            g_v_ans_n = 12;
            rf_xfer_job_t j = job(proto, RF_XF_TX_CRC | RF_XF_RX_CRC, inv, 3, rx, sizeof rx);
            CHECK(rf_reader_xfer(&j, &o) == (bad ? RF_CRCERR : RF_OK) && o.rx_len == 12u && memcmp(rx, a, 12) == 0,
                  "inventory p %d bad %d", p, bad);
            uint8_t w[5] = { 0x26, 0x01, 0x00 };
            iso14b_crc_append(w, 3);
            CHECK(g_v_n == 5u && memcmp(g_v_wire, w, 5) == 0 && g_v_wait == ISO15693_WAIT_T1, "wire + CRC, T1");
        }
        /* write-alike commands -> WRITE */
        const uint8_t cmds[] = { 0x21, 0x22, 0x24, 0x27, 0x28, 0x29, 0x2A, 0x20, 0x23, 0x2B, 0x2C };
        for (unsigned k = 0; k < sizeof cmds; k++) {
            reset();
            g_v_ans_n = 0;
            const uint8_t wr[3] = { 0x02, cmds[k], 0x05 };
            rf_xfer_job_t j = job(proto, RF_XF_TX_CRC, wr, 3, rx, sizeof rx);
            (void)rf_reader_xfer(&j, &o);
            const bool w = cmds[k] == 0x21 || cmds[k] == 0x22 || cmds[k] == 0x24 || (cmds[k] >= 0x27 && cmds[k] <= 0x2A);
            CHECK(g_v_wait == (w ? ISO15693_WAIT_WRITE : ISO15693_WAIT_T1), "cmd %02X wait", cmds[k]);
        }
        /* explicit long wait -> WRITE; short -> T1 */
        rf_xfer_job_t j = job(proto, 0, inv, 3, rx, sizeof rx);
        j.wait_nfc = ISO15693_T1_MAX_NFC + 1u;
        (void)rf_reader_xfer(&j, &o);
        CHECK(g_v_wait == ISO15693_WAIT_WRITE && g_v_n == 3u, "long wait, no CRC");
        j.wait_nfc = ISO15693_T1_MAX_NFC;
        (void)rf_reader_xfer(&j, &o);
        CHECK(g_v_wait == ISO15693_WAIT_T1, "T1 wait");
        /* EOF only */
        reset();
        g_v_ans_n = 0;
        j = job(proto, RF_XF_EOF_ONLY | RF_XF_TX_CRC | RF_XF_RX_CRC, NULL, 0, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == RF_OK && g_v_n == 0u && g_v_wire_null && o.rx_len == 0u, "EOF only");
        /* NULL rx: a dummy, rx_max 0 */
        j = job(proto, RF_XF_TX_CRC, inv, 3, NULL, 0);
        (void)rf_reader_xfer(&j, &o);
        CHECK(g_v_rx_max == 0u, "no rx buffer");
        /* errors */
        reset();
        g_v_ans_n = 60;
        j = job(proto, RF_XF_TX_CRC, inv, 3, rx, 8);
        CHECK(rf_reader_xfer(&j, &o) == RF_OVERFLOW, "overflow");
        g_ret = RF_NORESP;
        CHECK(rf_reader_xfer(&j, &o) == RF_NORESP && o.rx_len == 0u, "no answer");
        reset();
        uint8_t big[64] = { 0 };
        j = job(proto, RF_XF_TX_CRC, big, 63, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0, "63 + CRC too long");
        j = job(proto, RF_XF_TX_CRC, big, 0, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0, "empty request");
    }
}

static void test_unbuilt(void)
{
    uint8_t rx[8];
    rf_xfer_out_t o;
    const uint8_t t[2] = { 1, 2 };
    const uint8_t protos[] = { 0x00, 0x02, 0x03, 0x04, 0x06, 0x07, 0x08, 0x0D, 0xFF };
    for (unsigned k = 0; k < sizeof protos; k++) {
        reset();
        rf_xfer_job_t j = job(protos[k], 0, t, 2, rx, sizeof rx);
        CHECK(rf_reader_xfer(&j, &o) == RF_PARAM && g_calls == 0 && o.rx_len == 0u, "proto %02X", protos[k]);
        CHECK(rf_reader_field((rf_rd_proto_t)protos[k], true) == RF_PARAM && g_field_on == 0, "field %02X",
              protos[k]);
    }
}

#if RF2040_CARRIER_V1_0_0
void rf_capture_polarity(bool high) { g_polarity_calls++; g_high = high; }
bool rf_capture_idle(void) { g_idle_checks++; return g_idle; }
bool rf_leds_reader_hold(bool on)
{
    g_held = on && !g_busy;
    return !on || g_held;
}

static void test_field(void)
{
    g_field_on = g_field_off = g_cal = g_applied = 0;
    g_busy = true;
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_TIMEOUT && !g_field_on && !g_held && g_field_off == 1,
          "LED busy forces the carrier off");
    g_busy = false;
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && g_held && !g_high && g_wait_us == 5000u,
          "quiet field, GP3 low first");
    rf_reader_poll_end(RF_RD_14A, RF_NORESP);
    CHECK(!g_high, "keep polarity until discovery");
    rf_reader_poll_begin(RF_RD_14A);
    CHECK(g_high, "try other polarity after miss");
    rf_reader_poll_end(RF_RD_14A, RF_OK);
    rf_reader_poll_begin(RF_RD_14A);
    CHECK(g_high, "retain working polarity");
    CHECK(rf_reader_field(RF_RD_14A, false) == RF_OK && !g_held, "resume LEDs");
    CHECK(rf_reader_field(RF_RD_FELICA212, true) == RF_OK && !g_high, "independent protocol");
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && g_high, "recall A");
    g_idle = false;
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_TIMEOUT && !g_held && g_field_off == 3,
          "unexpected idle shuts down field");
    g_idle = true;
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && !g_high, "retry after bad idle");
    CHECK(rf_reader_field(RF_RD_14A, false) == RF_OK && !g_held, "end retry");
    CHECK(!g_cal && !g_applied, "reader leaves tag DAC alone");
}

static void test_v1_0_0_discovery(void)
{
    reset();
    rf_reader_set_override(300u);
    CHECK(rf_reader_override() == 0u, "no reader DAC on 1.0.0");
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && !g_high, "A starts low");
    rf_reader_diag_t before, after;
    rf_reader_diag_get(&before);
    uint8_t rx[32];
    rf_xfer_out_t o;
    const uint8_t wupa[] = { 0x52 }, data[] = { 0x30, 0x04 };
    rf_xfer_job_t poll = job(RF_RD_14A, 0, wupa, sizeof wupa, rx, sizeof rx);
    poll.tx_last_bits = 7u;
    rf_xfer_job_t read = job(RF_RD_14A, RF_XF_TX_CRC, data, sizeof data, rx, sizeof rx);
    g_ret = RF_NORESP;
    CHECK(rf_reader_xfer(&poll, &o) == RF_NORESP && !g_high && g_calls == 1, "silent WUPA, no probes");
    CHECK(rf_reader_xfer(&read, &o) == RF_NORESP && !g_high && g_calls == 2, "no flip on a data exchange");
    const uint8_t atqa[] = { 4u, 0u };
    a_answer(atqa, sizeof atqa, 0, -1);
    g_ret = RF_OK;
    CHECK(rf_reader_xfer(&poll, &o) == RF_OK && g_high && g_calls == 3 && g_wait_us == 50u,
          "the next WUPA switches once and settles");
    rf_reader_poll_end(RF_RD_14A, RF_COLLISION);
    rf_reader_poll_begin_14a(false);
    CHECK(g_high, "collision does not disturb the learned polarity");
    rf_reader_diag_get(&after);
    CHECK(after.hits == before.hits + 1u && after.misses == before.misses + 1u && after.index == 1u &&
          after.proto == RF_RD_14A && !after.search_n && !after.peak && !after.duty && !after.override,
          "report GP3 and real discoveries, no DAC evidence");
    CHECK(rf_reader_field(RF_RD_15693_ASK10, true) == RF_OK && !g_high, "V starts low");
    rf_reader_poll_end(RF_RD_15693_ASK10, RF_CRCERR);
    CHECK(rf_reader_field(RF_RD_15693_ASK100, true) == RF_OK && g_high, "both V depths share polarity");
    CHECK(rf_reader_field(RF_RD_14B, true) == RF_OK && !g_high, "B stays low");
    rf_reader_poll_end(RF_RD_14B, RF_NORESP);
    rf_reader_poll_begin(RF_RD_14B);
    CHECK(!g_high && !g_cal && !g_applies && !g_async, "no B search, tag DAC untouched");
    g_busy = true;
    const int off = g_field_off;
    CHECK(rf_reader_field(RF_RD_FELICA212, true) == RF_TIMEOUT && !g_held && g_field_off == off + 1,
          "failed profile switch releases previous field");
    g_busy = false;
}

static void test_v1_0_0_live_flip(void)
{
    for (unsigned k = 0; k < 2u; k++) {
        const rf_rd_proto_t rate = k ? RF_RD_FELICA424 : RF_RD_FELICA212;
        CHECK(rf_reader_field(rate, true) == RF_OK && g_high == (k != 0u), "both F rates share learned polarity");
        const bool prior = g_high;
        const int off = g_field_off, waits = g_waited;
        const unsigned checks = g_idle_checks;
        rf_reader_poll_end(rate, RF_NORESP);
        g_idle = false;
        rf_reader_poll_begin(rate);
        g_idle = true;
        rf_reader_diag_t d;
        rf_reader_diag_get(&d);
        CHECK(g_high == prior && d.index == (uint8_t)prior && g_idle_checks == checks + 1u &&
              g_waited == waits + 2 && g_wait_us == 50u && g_held && g_field_off == off,
              "busy GP1: restore and settle prior polarity %u with field held", (unsigned)prior);
        rf_reader_poll_end(rate, RF_OK);
        rf_reader_poll_begin(rate);
        CHECK(g_high == prior, "retain successful fallback");
        rf_reader_poll_end(rate, RF_NORESP);
        rf_reader_poll_begin(rate);
        CHECK(g_high != prior && g_idle_checks == checks + 2u, "miss permits another attempt");
        rf_reader_poll_end(rate, RF_OK);
    }
    CHECK(rf_reader_field(RF_RD_FELICA424, false) == RF_OK && !g_held, "release after fallback");
}

static void test_v1_0_0_bias(void)
{
    reset();
    CHECK(rf_reader_bias() == RF_RD_BIAS_AUTO, "1.0.0 defaults to automatic polarity");
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK, "learn A");
    const bool a = g_high;
    rf_reader_poll_end(RF_RD_14A, RF_OK);
    CHECK(rf_reader_field(RF_RD_FELICA212, true) == RF_OK, "learn F");
    const bool f = g_high;
    rf_reader_poll_end(RF_RD_FELICA212, RF_NORESP);   /* leave a flip pending in auto */
    CHECK(rf_reader_field(RF_RD_FELICA212, false) == RF_OK, "field off before forcing");

    const rf_rd_proto_t protos[] = { RF_RD_14A, RF_RD_FELICA212, RF_RD_15693_ASK100, RF_RD_15693_ASK10, RF_RD_14B };
    const uint8_t data[] = { 0x30, 0x04 };
    uint8_t rx[32];
    rf_xfer_out_t o;
    const rf_xfer_job_t read = job(RF_RD_14A, RF_XF_TX_CRC, data, sizeof data, rx, sizeof rx);
    g_ret = RF_NORESP;
    for (unsigned k = 0; k < 2u; k++) {
        const rf_reader_bias_t mode = k ? RF_RD_BIAS_HIGH : RF_RD_BIAS_LOW;
        const unsigned before = g_polarity_calls;
        rf_reader_set_bias(mode);
        CHECK(rf_reader_bias() == mode && !g_field && g_polarity_calls == before, "bias deferred to field start");
        rf_reader_set_bias((rf_reader_bias_t)99);
        CHECK(rf_reader_bias() == mode, "invalid selection ignored");
        for (unsigned i = 0; i < sizeof protos / sizeof protos[0]; i++) {
            const rf_rd_proto_t p = protos[i];
            const bool high = k && p != RF_RD_14B;
            const unsigned calls = g_polarity_calls, checks = g_idle_checks;
            g_idle = false;
            CHECK(rf_reader_field(p, true) == RF_TIMEOUT && !g_field && !g_held && g_high == high,
                  "forced mode respects GP1 idle (%u)", (unsigned)p);
            g_idle = true;
            CHECK(rf_reader_field(p, true) == RF_OK && g_high == high && g_held && g_idle_checks == checks + 2u,
                  "retry uses the same forced level (%u)", (unsigned)p);
            rf_reader_poll_end(p, RF_NORESP);
            if (p == RF_RD_14A) CHECK(rf_reader_xfer(&read, &o) == RF_NORESP, "data transfer on fixed bias");
            rf_reader_poll_begin(p);
            if (p == RF_RD_FELICA212) rf_reader_poll_end(p, RF_OK);
            rf_reader_diag_t d;
            rf_reader_diag_get(&d);
            CHECK(g_high == high && d.index == (uint8_t)high && g_polarity_calls == calls + 2u,
                  "fixed GP3 for discovery and data (%u)", (unsigned)p);
            CHECK(rf_reader_field(p, false) == RF_OK && !g_held, "release fixed field");
        }
    }
    CHECK(!g_applies && !g_async && !g_cal, "forced reader leaves GP14 alone");
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && g_high, "forced field before takeover");
    const unsigned calls = g_polarity_calls;
    rf_reader_set_bias(RF_RD_BIAS_AUTO);   /* reader_cmd_lost leaves hardware to the new owner */
    CHECK(rf_reader_xfer(&read, &o) == RF_NORESP, "raw data transfer after handoff");
    const uint8_t reqa = 0x26u;
    rf_xfer_job_t poll = job(RF_RD_14A, 0, &reqa, 1u, rx, sizeof rx);
    poll.tx_last_bits = 7u;
    rf_reader_diag_t before, after;
    rf_reader_diag_get(&before);
    CHECK(rf_reader_xfer(&poll, &o) == RF_NORESP, "poll after handoff");
    rf_reader_diag_get(&after);
    CHECK(before.misses == after.misses, "no automatic learning on the inherited fixed receiver");
    rf_reader_poll_end(RF_RD_14A, RF_NORESP);
    rf_reader_poll_begin(RF_RD_14A);
    CHECK(g_high && g_polarity_calls == calls && g_field && g_held, "handoff leaves live hardware alone");
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && g_high == a, "automatic A learning preserved");
    CHECK(rf_reader_field(RF_RD_FELICA212, true) == RF_OK && g_high != f, "automatic F pending flip preserved");
    CHECK(rf_reader_field(RF_RD_FELICA212, false) == RF_OK && !g_held, "end auto field");
}

static void test_v1_0_0_profile_switch(void)
{
    reset();
    uint8_t rx[32];
    const uint8_t reqb[] = { 0x05u, 0u, 0u }, data[] = { 0x30u, 4u };
    const rf_xfer_job_t b = job(RF_RD_14B, RF_XF_TX_CRC | RF_XF_RX_CRC, reqb, sizeof reqb, rx, sizeof rx);
    const rf_xfer_job_t a = job(RF_RD_14A, RF_XF_TX_CRC, data, sizeof data, rx, sizeof rx);
    rf_xfer_out_t o;
    rf_reader_diag_t d;
    rf_reader_set_bias(RF_RD_BIAS_HIGH);
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && g_high, "start high before handoff");
    rf_reader_set_bias(RF_RD_BIAS_AUTO);
    const int on = g_field_on, off = g_field_off, waits = g_waited;
    const unsigned checks = g_idle_checks;
    g_idle = false;
    const uint8_t bad_len[] = { 5, 0, 0xff, 0xff };
    const rf_xfer_job_t invalid[] = {
        job(RF_RD_14B, RF_XF_TX_CRC, NULL, 0, rx, sizeof rx),
        job(RF_RD_FELICA212, RF_XF_TX_CRC, bad_len, sizeof bad_len, rx, sizeof rx),
        job(RF_RD_15693_ASK100, RF_XF_TX_CRC, NULL, 0, rx, sizeof rx),
    };
    for (unsigned i = 0; i < sizeof invalid / sizeof invalid[0]; i++) {
        CHECK(rf_reader_xfer(&invalid[i], &o) == RF_PARAM && o.st == RF_PARAM && !g_calls &&
              g_high && g_idle_checks == checks && g_waited == waits,
              "reject malformed protocol %u before switching a live receiver", invalid[i].proto);
    }
    CHECK(rf_reader_xfer(&b, &o) == RF_TIMEOUT && o.st == RF_TIMEOUT && !o.rx_len && !o.rx_bytes && !g_calls,
          "busy GP1 blocks a raw profile switch before TX");
    rf_reader_diag_get(&d);
    CHECK(g_high && d.proto == RF_RD_14A && d.index == 1u && g_field && g_held && g_waited == waits + 2,
          "failed switch restores the previous GP3 and keeps the hold");
    g_idle = true;
    g_b_ans_n = 5;
    memcpy(g_b_ans, reqb, 3u);
    iso14b_crc_append(g_b_ans, 3u);
    CHECK(rf_reader_xfer(&b, &o) == RF_OK && o.rx_len == 5u && !memcmp(rx, g_b_ans, 5u) &&
          !g_high && g_calls == 1 && g_waited == waits + 3 && g_wait_us == 50u && g_idle_checks == checks + 2u,
          "I2C RFConfig switch settles the live B receiver and keeps the CRC");
    CHECK(rf_reader_xfer_pn532(&b, &o) == RF_OK && o.rx_len == 3u && g_calls == 2 &&
          g_waited == waits + 3 && g_idle_checks == checks + 2u && g_field_on == on && g_field_off == off,
          "matching PN532 profile strips the CRC without another wait or field cycle");
    rf_xfer_job_t bad_a = a;
    bad_a.flags = 0;
    bad_a.tx_last_bits = 9;
    CHECK(rf_reader_xfer(&bad_a, &o) == RF_PARAM && !g_high && g_idle_checks == checks + 2u && g_calls == 2,
          "invalid 14A framing leaves the live B receiver alone");

    /* The register-mode activation bypasses rf_reader_xfer. A busy
     * comparator must prevent the PCD from transmitting on B's profile. */
    const uint8_t wupa = 0x52u;
    const rf_mf1_job_t act = { .in = &wupa, .n = 1u, .out = rx, .out_max = sizeof rx };
    uint16_t len, status;
    g_idle = false;
    g_ret = RF_NORESP;
    rf_xfer_job_t poll = job(RF_RD_14A, 0, &wupa, 1u, rx, sizeof rx);
    poll.tx_last_bits = 7u;
    CHECK(rf_reader_xfer(&poll, &o) == RF_TIMEOUT && o.st == RF_TIMEOUT && g_calls == 2 &&
          g_field && g_held && !g_high, "busy GP1 blocks an automatic profile switch before WUPA");
    CHECK(rf_mf1_exec(&act, &len, &status) == RF_TIMEOUT && status == RM_ST_TIMEOUT && len == 0u &&
          g_calls == 2 && g_field && g_held && !g_high, "blocked WUPA leaves the B field intact without TX");
    g_idle = true;
    CHECK(rf_mf1_exec(&act, &len, &status) == RF_NORESP && g_calls == 3,
          "WUPA reaches the air once the comparator is idle");
    g_ret = RF_OK;

    /* Learn A high and arm a flip. Data on a different protocol and back
     * must use the learned level until the next actual discovery. */
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK, "prepare automatic A");
    if (!g_high) {
        rf_reader_poll_end(RF_RD_14A, RF_NORESP);
        rf_reader_poll_begin_14a(false);
    }
    CHECK(g_high, "A high");
    rf_reader_poll_end(RF_RD_14A, RF_NORESP);
    CHECK(rf_reader_xfer(&b, &o) == RF_OK && !g_high, "live A to B");
    g_ret = RF_NORESP;
    CHECK(rf_reader_xfer_pn532(&a, &o) == RF_NORESP && g_high, "data restores A without consuming the flip");
    rf_reader_poll_begin_14a(true);
    CHECK(!g_high, "pending flip on next A discovery");
    rf_reader_poll_end(RF_RD_14A, RF_NORESP);
    CHECK(rf_reader_xfer(&b, &o) == RF_NORESP && !g_high, "B before direct PCD activation");
    rf_reader_poll_begin_14a(false);
    rf_reader_diag_get(&d);
    CHECK(g_high && d.proto == RF_RD_14A && d.index == 1u, "direct PCD activation selects A and advances once");
    rf_reader_poll_end(RF_RD_14A, RF_OK);

    CHECK(rf_reader_field(RF_RD_15693_ASK100, true) == RF_OK, "V before depth switch");
    const unsigned changes = g_polarity_calls;
    const rf_xfer_job_t eof = job(RF_RD_15693_ASK10, RF_XF_EOF_ONLY, NULL, 0u, rx, sizeof rx);
    CHECK(rf_reader_xfer(&eof, &o) == RF_NORESP && g_polarity_calls == changes, "V depths share the live receiver");
    rf_field_release();   /* direct tag or sniffer takeover */
    g_ret = RF_FIELD_OFF;
    const int calls = g_calls;
    CHECK(rf_reader_xfer(&b, &o) == RF_FIELD_OFF && g_calls == calls + 1 && !g_field && !g_held &&
          g_polarity_calls == changes, "mismatched job on a released field leaves setup to the engine guard");
    CHECK(rf_reader_xfer(&poll, &o) == RF_FIELD_OFF && g_calls == calls + 2 && !g_field && !g_held &&
          g_polarity_calls == changes, "poll on a released field leaves setup to the engine guard");
}
#else
static void test_field(void)
{
    g_field_on = g_field_off = g_eng_init = g_cal = g_waited = 0;
    rf_reader_set_bias(RF_RD_BIAS_HIGH);
    CHECK(rf_reader_bias() == RF_RD_BIAS_AUTO, "no polarity override on DAC carriers");
    CHECK(rf_reader_field(RF_RD_14A, false) == RF_OK && g_field_off == 1 && g_field_on == 0, "off");
    g_cal_ret = 152u;
    g_applied = 0;
    CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK && g_field_on == 1 && g_eng_init == 1, "14A on");
    CHECK(g_applied == 152u && g_cal == 1 && g_waited == 1 && g_wait_us == 5000u,
          "14A: peak measured once, no last good duty yet: 100 %% (the cold search start), guard");
    g_cal = 0;
    /* 14B (no search, contract R2): no field at the first calibration -> not cached */
    g_cal_ret = RF_THRESH_NONE;
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 1, "14B calibrates");
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 2, "NONE not cached");
    g_cal_ret = 700;
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 3 && g_applied == 679, "found");
    g_applied = 0;
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 3 && g_applied == 679, "cached 14B");
    /* FeliCa and 15693: their own entries */
    g_cal_ret = 812;
    (void)rf_reader_field(RF_RD_FELICA212, true);
    CHECK(g_cal == 4 && g_applied == 812, "FeliCa measures its peak");
    g_cal_ret = 900;
    (void)rf_reader_field(RF_RD_15693_ASK100, true);
    CHECK(g_cal == 5 && g_applied == 900, "15693 measures its peak");
    (void)rf_reader_field(RF_RD_15693_ASK10, true);
    CHECK(g_cal == 5 && g_applied == 900, "15693 profiles share the entry");
    (void)rf_reader_field(RF_RD_FELICA212, true);
    CHECK(g_cal == 5 && g_applied == 812, "FeliCa cached");
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 5 && g_applied == 679, "14B still cached");
    (void)rf_reader_field(RF_RD_14A, true);
    CHECK(g_applied == 152u, "14A back to its own cached setting");
    CHECK(g_waited == 11 && g_eng_init == 11, "a guard and an engine init per on");
    /* 14B keeps the S1 2 s rule (RF_RD_TAP_RECAL_MS) at FIELD on */
    g_now += 1900000u;
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 5 && g_applied == 679, "1.9 s: still cached");
    g_now += 200000u;
    g_cal_ret = 640;
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 6 && g_applied == 620, "2.1 s: recalibrated (%d, applied %u)", g_cal, g_applied);
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 6 && g_applied == 620, "the new value cached");
    g_now += 2100000u;
    g_cal_ret = RF_THRESH_NONE;
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_cal == 7 && g_applied == 620, "an old entry whose recalibration finds nothing: the cache re-applied");
    /* contract R3: A / F / V have no timed recalibration any more (the peak is measured when missing or after a
     * failed search) */
    (void)rf_reader_field(RF_RD_FELICA212, true);
    CHECK(g_cal == 7 && g_applied == 812, "FeliCa after 4 s: no blind recalibration");
    /* contract R4: the override replaces the A / F / V field-on duty, B keeps its own */
    rf_reader_set_override(300u);
    (void)rf_reader_field(RF_RD_14A, true);
    CHECK(g_applied == 300u && g_cal == 7, "override at field on");
    (void)rf_reader_field(RF_RD_14B, true);
    CHECK(g_applied == 620u, "14B ignores the override");
    rf_reader_set_override(0u);
    (void)rf_reader_field(RF_RD_14A, true);
    CHECK(g_applied == 152u && rf_reader_override() == 0u, "auto: the tap's own duty again");
    rf_reader_set_override(60000u);
    CHECK(rf_reader_override() == RF_DAC_TOP, "override clamped to RF_DAC_TOP");
    rf_reader_set_override(0u);
}

#endif

/* S1 review fix: the PN532 command layer (real pn532_cmd.c) over the real rf_reader.c through the adapter
 * rf_reader_xfer_pn532 (what M3-S4's rf_pn532_be.xfer binds to), so the two sides cannot drift:
 * InCommunicateThru with CRC on (an NTAG READ: 16 data bytes + CRC_A on air -> 16 bytes to the host),
 * and with ParityDisable (a MIFARE Classic nonce, 4 bytes = 36 framed bits -> 5 raw bytes, RxLastBits 4,
 * so the host counts (5 - 1) * 8 + 4 = 36 bits). The direct rf_reader_xfer binding is shown to differ. */
static rf_status_t be_field(void *c, rf_rd_proto_t p, bool on) { (void)c; return rf_reader_field(p, on); }
static rf_status_t be_xfer_adapter(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o) { (void)c; return rf_reader_xfer_pn532(j, o); }
static rf_status_t be_xfer_direct(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o) { (void)c; return rf_reader_xfer(j, o); }

static uint16_t thru(pn532_t *p, const pn532_be_t *be, const uint8_t *d, uint16_t n, uint8_t *out)
{
    uint8_t in[16] = { PN532_TFI_HOST, PN532_CMD_IN_COMMUNICATE_THRU };
    memcpy(in + 2, d, n);
    uint32_t attempt = 0u;
    return pn532_exec(p, be, NULL, in, (uint16_t)(n + 2u), out, &attempt);
}

static void test_pn532_units(void)
{
    static uint8_t out[PN532_BODY_MAX];
    const pn532_be_t be_a = { .field = be_field, .xfer = be_xfer_adapter };
    const pn532_be_t be_d = { .field = be_field, .xfer = be_xfer_direct };
    pn532_t p;
    /* NTAG READ 30 04: CRC on both ways (the CIU reset values) */
    uint8_t page[18];
    for (int i = 0; i < 16; i++) page[i] = (uint8_t)(0x10 + i);
    iso14a_append_crc(page, 16);
    const uint8_t rd[2] = { 0x30, 0x04 };
    pn532_init(&p);
    reset();
    a_answer(page, 18, 0, -1);
    uint16_t n = thru(&p, &be_a, rd, 2, out);
    CHECK(n == 3u + 16u && out[2] == 0x00u && memcmp(out + 3, page, 16) == 0,
          "PN532 READ over the adapter: 16 data bytes, CRC stripped (n %u, st %02X)", n, out[2]);
    pn532_init(&p);
    reset();
    a_answer(page, 18, 0, -1);
    n = thru(&p, &be_d, rd, 2, out);
    CHECK(n == 3u + 18u, "the direct rf_reader_xfer binding hands the CRC to the host (n %u): why the adapter", n);
    /* ParityDisable (ManualRCV bit4), CRC off: a 4-byte nonce, 36 framed bits */
    const uint8_t nonce[4] = { 0x01, 0x23, 0x45, 0x67 };
    const uint8_t auth[2] = { 0x60, 0x00 };
    pn532_init(&p);
    p.ciu[PN532_CIU_TXMODE] = 0x00u;
    p.ciu[PN532_CIU_RXMODE] = 0x00u;
    p.ciu[PN532_CIU_MANUALRCV] = 0x10u;
    reset();
    a_answer(nonce, 4, 0, -1);
    const uint32_t nbits = g_a_ans_bits;
    n = thru(&p, &be_a, auth, 2, out);
    const uint8_t rlb = (uint8_t)(p.ciu[PN532_CIU_CONTROL] & 7u);
    CHECK(nbits == 36u && n == 3u + 5u && rlb == 4u, "ParityDisable nonce: 5 raw bytes, RxLastBits 4 (n %u, lb %u)", n, rlb);
    CHECK((n - 3u - 1u) * 8u + rlb == nbits, "the host's bit count = the framed bits");
    bool same = true;
    for (uint32_t i = 0; i < nbits; i++) same = same && bit_at(out + 3, i) == bit_at(g_a_ans, i);
    CHECK(same, "the raw stream with parity bits in place");
    pn532_init(&p);
    p.ciu[PN532_CIU_TXMODE] = 0x00u;
    p.ciu[PN532_CIU_RXMODE] = 0x00u;
    p.ciu[PN532_CIU_MANUALRCV] = 0x10u;
    reset();
    a_answer(nonce, 4, 0, -1);
    n = thru(&p, &be_d, auth, 2, out);
    CHECK(n == 3u + 4u, "the direct binding: the de-interleaved count (n %u), one raw byte short", n);
}

#if !RF2040_CARRIER_V1_0_0
/* A short output buffer, collision or data exchange gives no evidence
 * about the current threshold. Exercise each from a proven duty (the window
 * targets switched off: the scripted transport answers). */
static void check_non_search_errors(rf_xfer_job_t poll)
{
    const bool f = poll.proto == RF_RD_FELICA212;
    const bool fw = g_f_win_on, vw = g_v_win_on;
    g_f_win_on = g_v_win_on = false;
    g_f_nresp = 1u;
    g_f_resp[0] = (felica_pcd_resp_t){ .st = RF_OK, .len = 20u, .pkt = { 20u, 1u } };
    g_v_ans_n = 12u;
    memset(g_v_ans, 0, 12);
    g_v_ans[9] = 0xe0u;
    iso14b_crc_append(g_v_ans, 10u);
    rf_reader_diag_t before, after;
    rf_reader_diag_get(&before);
    rf_xfer_out_t o;
    g_ret = RF_COLLISION;
    CHECK(rf_reader_xfer(&poll, &o) == RF_COLLISION, "poll collision");
    g_ret = RF_OVERFLOW;
    rf_xfer_job_t short_poll = poll;
    short_poll.rx_max = f ? 20u : 11u;
    CHECK(rf_reader_xfer(&short_poll, &o) == RF_OVERFLOW && !o.rx_len, "undersized poll");
    const uint8_t fdata[] = { 10, 0x0c, 1, 2, 3, 4, 5, 6, 7, 8 };
    const uint8_t vdata[] = { 2, 0x20, 0 };
    rf_xfer_job_t data = poll;
    data.tx = f ? fdata : vdata;
    data.tx_len = f ? sizeof fdata : sizeof vdata;
    const int calls = g_calls;
    CHECK(rf_reader_xfer_pn532(&data, &o) == RF_OVERFLOW && g_calls == calls + 1, "data overflow, no replay");
    g_ret = RF_OK;
    if (f) {
        /* RC 0 normally fits 20 bytes. A larger reply is reported at its
         * full logical length even though only the first 20 bytes fit. */
        const uint8_t rc0[] = { 6, 0, 0xff, 0xff, 0, 0 };
        short_poll.tx = rc0;
        CHECK(rf_reader_xfer(&short_poll, &o) == RF_OK && o.rx_len == 22u, "F truncated logical length");
    } else {
        short_poll.rx_max = 12u;
        g_v_ans_n = 13u;
        CHECK(rf_reader_xfer(&short_poll, &o) == RF_OVERFLOW && o.rx_len == 12u && o.rx_bytes == 12u,
              "V decoder truncation keeps delivered bytes");
        g_v_ans_n = 12u;
    }
    rf_reader_diag_get(&after);
    CHECK(after.misses == before.misses && after.hits == before.hits && after.search_n == before.search_n &&
          after.duty == before.duty, "protocol %u: no threshold evidence", poll.proto);
    g_f_win_on = fw;
    g_v_win_on = vw;
}

static void picc_setup(void)
{
    iso14a_picc_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    const uint8_t uid[4] = { 0x11, 0x22, 0x33, 0x44 };
    memcpy(cfg.uid, uid, 4);
    cfg.uid_len = 4u;
    cfg.atqa[0] = 0x04u;
    cfg.sak = 0x08u;
    CHECK(iso14a_picc_init(&g_picc, &cfg), "PICC model");
    g_picc_on = true;
}

static rf_status_t host_reqa(uint8_t cmd)
{
    static uint8_t rx[8];
    static uint8_t c;
    c = cmd;
    rf_xfer_job_t a = job(RF_RD_14A, 0u, &c, 1u, rx, sizeof rx);
    a.tx_last_bits = 7u;
    rf_xfer_out_t o;
    return rf_reader_xfer(&a, &o);
}

static void test_search_a(void)
{
    rf_reader_diag_t d;
    reset();
    g_now = UINT32_MAX - 30000u;   /* the budget clock wraps during these tests */
    picc_setup();
    /* the 14A tap still has peak 152 from test_field. No card: the search runs out of range (no time model: one
     * poll), so the next poll probes the peak again: 255 now, with the hypothetical 5 mm window 244..260
     * (docs/c2-fix-contract.md §1 R6) */
    rf_reader_set_override(1u);
    rf_reader_set_override(0u);    /* unproven */
    (void)rf_reader_field(RF_RD_14A, true);
    g_win_lo = g_win_hi = 0u;
    g_cal = 0;
    CHECK(host_reqa(0x26u) == RF_NORESP, "no card");
    rf_reader_diag_get(&d);
    CHECK(d.search_end == RF_RD_END_EXHAUSTED && d.search_centre == 0u && g_cal == 0 && d.peak == 152u &&
          d.search_min == 106u && d.search_max == 258u && g_applied == 152u,
          "exhausted 70..170 %% of 152 (end %u, %u..%u), the fallback = the peak", d.search_end, d.search_min,
          d.search_max);
    g_cal_ret = 255u;
    g_win_lo = 244u;
    g_win_hi = 260u;
    g_apply_n = 0;
    g_fr_n = 0;
    rf_status_t st = host_reqa(0x26u);
    rf_reader_diag_get(&d);
    CHECK(st == RF_OK && d.search_end == RF_RD_END_HIT && d.search_lo == 245u && d.search_hi == 259u &&
          d.search_centre == 252u && g_applied == 252u && d.duty == 252u && d.peak == 255u,
          "cold search: st %d end %u window %u..%u centre %u applied %u peak %u", st, d.search_end, d.search_lo,
          d.search_hi, d.search_centre, g_applied, d.peak);
    static const uint16_t order[] = { 255, 257, 259, 261, 253, 251, 249, 247, 245, 243, 252 };
    CHECK(g_cal == 1 && g_apply_n == sizeof order / sizeof order[0] && memcmp(g_apply_log, order, sizeof order) == 0,
          "probe order: start, edges up then down by 2, centre (%u applies)", g_apply_n);
    CHECK(d.search_steps == 10u && d.search_min == 243u && d.search_max == 261u, "steps %u span %u..%u",
          d.search_steps, d.search_min, d.search_max);
    CHECK(g_fr_n >= 3u && g_fr[g_fr_n - 2u].nbits == 9u && g_fr[g_fr_n - 2u].b0 == 0x50u &&
          g_fr[g_fr_n - 1u].nbits == 7u && g_fr[g_fr_n - 1u].b0 == 0x26u && g_fr[g_fr_n - 1u].heard,
          "the truncated HLTA (9 framed bits, 0x50) right before the host's REQA, which the IDLE card answers");
    bool second = false;
    for (unsigned k = 1; k + 2u < g_fr_n; k++)
        second = second || (g_fr[k].nbits == 7u && g_fr[k - 1u].nbits == 7u && g_fr[k].heard && !g_fr[k - 1u].heard);
    CHECK(second, "a silent first REQA (the READY card resets) is followed by a second that is heard");
    CHECK(d.hits >= 1u, "the activation counts as a hit");

    /* without the truncated HLTA the READY card (it answered the last, unheard probe) ignores the host's REQA */
    rf_reader_set_override(1u);
    rf_reader_set_override(0u);
    g_drop_hlta = true;
    st = host_reqa(0x26u);
    rf_reader_diag_get(&d);
    CHECK(st == RF_NORESP && d.search_end == RF_RD_END_HIT, "no reset frame: the host's REQA is lost (st %d)", st);
    g_drop_hlta = false;
    st = host_reqa(0x26u);
    CHECK(st == RF_OK, "with it, the next poll's search and REQA succeed (st %d)", st);

    /* a miss after success re-searches from the last good duty: the window has not moved -> the first probe hits */
    const uint16_t good = g_applied;
    g_win_lo = g_win_hi = 0u;
    st = host_reqa(0x26u);
    rf_reader_diag_get(&d);
    const uint32_t n1 = d.search_n;
    CHECK(st == RF_NORESP && g_applied == good, "proven: no search before the poll, the miss is counted");
    g_win_lo = 244u;
    g_win_hi = 260u;
    g_apply_n = 0;
    st = host_reqa(0x26u);
    rf_reader_diag_get(&d);
    CHECK(st == RF_OK && d.search_n == n1 + 1u && g_apply_n >= 1u && g_apply_log[0] == good &&
          d.search_end == RF_RD_END_HIT, "re-search starts at the last good duty %u and hits at step 1", good);

    /* the window moves (7 counts wide): found from the last good duty, WUPA probes for a WUPA activation */
    g_win_lo = 230u;
    g_win_hi = 236u;
    st = host_reqa(0x52u);
    CHECK(st == RF_NORESP, "moved: the proven duty misses");
    g_fr_n = 0;
    st = host_reqa(0x52u);
    rf_reader_diag_get(&d);
    CHECK(st == RF_OK && d.search_centre >= 230u && d.search_centre <= 236u && g_fr[0].b0 == 0x52u,
          "moved window found (centre %u), WUPA probes", d.search_centre);
}

static void test_search_fv(void)
{
    rf_reader_diag_t d;
    uint8_t rx[32];
    rf_xfer_out_t o;
    reset();
    g_picc_on = false;
    const uint8_t flags = RF_XF_TX_CRC | RF_XF_RX_CRC;
    /* FeliCa (peak 812 from test_field): window 700..730 (86-90 %); the host's PN532 Polling (RC 1) */
    g_f_win_on = true;
    g_win_lo = 700u;
    g_win_hi = 730u;
    (void)rf_reader_field(RF_RD_FELICA212, true);
    const uint8_t poll[] = { 6, 0, 0xff, 0xff, 1, 0 };
    rf_xfer_job_t f = job(RF_RD_FELICA212, flags, poll, sizeof poll, rx, sizeof rx);
    g_f_polls = 0;
    CHECK(rf_reader_xfer_pn532(&f, &o) == RF_OK && o.rx_len == 18u, "F found");
    rf_reader_diag_get(&d);
    CHECK(d.proto == RF_RD_FELICA212 && d.search_end == RF_RD_END_HIT && d.search_lo >= 700u && d.search_hi <= 730u &&
          g_applied == d.search_centre && g_f_polls == d.search_steps + 1u,
          "F window %u..%u centre %u, %u probes + the host's poll", d.search_lo, d.search_hi, d.search_centre,
          d.search_steps);
    CHECK(g_f_pkt[0] == 6u && g_f_pkt[1] == 0u && g_f_pkt[4] == 1u, "the host's Polling went out as sent");
    check_non_search_errors(f);
    /* V (peak 900, both depths share): window 1000..1030 */
    g_f_win_on = false;
    g_v_win_on = true;
    g_win_lo = 1000u;
    g_win_hi = 1030u;
    (void)rf_reader_field(RF_RD_15693_ASK10, true);
    const uint8_t inv[] = { 0x26, 1, 0 };
    rf_xfer_job_t v = job(RF_RD_15693_ASK10, flags, inv, sizeof inv, rx, sizeof rx);
    g_v_invs = 0;
    CHECK(rf_reader_xfer(&v, &o) == RF_OK && o.rx_len == 12u, "V found");
    rf_reader_diag_get(&d);
    CHECK(d.search_end == RF_RD_END_HIT && d.search_lo >= 1000u && d.search_hi <= 1030u && g_v_invs == d.search_steps + 1u,
          "V window %u..%u", d.search_lo, d.search_hi);
    CHECK(g_v_n == 5u && g_v_wire[0] == 0x26u && g_v_wire[1] == 0x01u && g_v_wire[2] == 0u, "the host's inventory");
    v.proto = RF_RD_15693_ASK100;
    (void)rf_reader_field(RF_RD_15693_ASK100, true);
    const uint32_t n = d.search_n;
    CHECK(rf_reader_xfer(&v, &o) == RF_OK, "ASK100 shares the proven V state");
    rf_reader_diag_get(&d);
    CHECK(d.search_n == n, "no search on the other depth");
    check_non_search_errors(v);
    /* an F / V capture overflow on a poll is a miss: the next poll searches */
    g_v_win_on = false;
    g_ret = RF_OVERFLOW;
    CHECK(rf_reader_xfer(&v, &o) == RF_OVERFLOW && o.st == RF_OVERFLOW && !o.rx_len, "V transport overflow visible");
    rf_reader_diag_get(&d);
    const uint32_t m = d.misses;
    g_ret = RF_OK;
    g_v_win_on = true;
    CHECK(rf_reader_xfer(&v, &o) == RF_OK, "V re-searched");
    rf_reader_diag_get(&d);
    CHECK(d.search_n == n + 1u && d.misses == m && d.search_end == RF_RD_END_HIT, "overflow counted, then a search");

    /* A valid CRC alone does not prove that a probe heard an inventory.
     * Keep raw host data intact even when rejecting its tuning evidence. */
    g_v_win_on = false;
    g_cal_ret = 900u;   /* exhausted scans must re-measure this V fixture's peak */
    for (unsigned kind = 0; kind < 3u; ++kind) {
        memset(g_v_ans, 0, sizeof g_v_ans);
        g_v_ans[0] = kind == 1u ? 1u : 0u;
        g_v_ans[9] = kind == 2u ? 0u : 0xE0u;
        g_v_ans_n = kind == 0u ? 3u : 12u;
        iso14b_crc_append(g_v_ans, g_v_ans_n - 2u);
        rf_reader_poll_end(RF_RD_15693_ASK100, RF_NORESP);
        const uint32_t before = d.search_n;
        CHECK(rf_reader_xfer(&v, &o) == RF_OK && o.rx_len == g_v_ans_n && !memcmp(rx, g_v_ans, g_v_ans_n),
              "malformed V inventory %u still reaches raw host", kind);
        rf_reader_diag_get(&d);
        CHECK(d.search_n == before + 1u && d.search_end != RF_RD_END_HIT,
              "malformed inventory %u cannot prove a DAC window", kind);
    }
    g_v_win_on = true;
    CHECK(rf_reader_xfer(&v, &o) == RF_OK, "V re-searched after noise");
    g_v_win_on = false;
}

/* A FeliCa window narrower than the normal 2 % scan step (the 5 mm case): the coarse pass exhausts without a
 * hit, arms the one-count fallback, and the next poll finds a single-count window off the coarse grid. */
static void test_search_felica_fine(void)
{
    rf_reader_diag_t d;
    uint8_t rx[32];
    rf_xfer_out_t o;
    reset();
    g_picc_on = false;
    g_time_model = false;
    g_f_win_on = true;
    g_win_lo = g_win_hi = 701u;   /* peak 812, step 16: 701 is off the coarse grid */
    rf_reader_set_override(1u);   /* forget the earlier FeliCa proof */
    rf_reader_set_override(0u);
    (void)rf_reader_field(RF_RD_FELICA212, true);
    const uint8_t poll[] = { 6, 0, 0xff, 0xff, 1, 0 };
    rf_xfer_job_t f = job(RF_RD_FELICA212, RF_XF_TX_CRC | RF_XF_RX_CRC, poll, sizeof poll, rx, sizeof rx);
    g_f_polls = 0;
    CHECK(rf_reader_xfer_pn532(&f, &o) == RF_NORESP, "narrow F window: the coarse poll misses");
    rf_reader_diag_get(&d);
    const unsigned polls_coarse = g_f_polls;
    CHECK(d.search_end == RF_RD_END_CUT && d.search_centre == 0u && d.search_lo == 0u && d.search_hi == 0u,
          "coarse pass arms the fine one (end %u, centre %u)", d.search_end, d.search_centre);
    CHECK(rf_reader_xfer_pn532(&f, &o) == RF_OK && o.rx_len == 18u, "the fine pass finds the window");
    rf_reader_diag_get(&d);
    CHECK(d.search_end == RF_RD_END_HIT && d.search_lo == 701u && d.search_hi == 701u &&
          d.search_centre == 701u && g_applied == 701u && d.duty == 701u,
          "single-count FeliCa window found (end %u window %u..%u centre %u applied %u)", d.search_end,
          d.search_lo, d.search_hi, d.search_centre, g_applied);
    CHECK(g_f_polls == polls_coarse + d.search_steps + 1u,
          "fine probes %u + the host's poll make %u (was %u)", d.search_steps, g_f_polls - polls_coarse,
          polls_coarse);
    g_f_win_on = false;
    rf_reader_set_override(1u);
    rf_reader_set_override(0u);
}

/* the time budget (realistic DAC settle and air time): a search is cut at RF_RD_SEARCH_MS, the next poll continues
 * it without a peak probe; an exhausted search makes the next poll probe the peak again inside the same budget */
static void test_budget(void)
{
    rf_reader_diag_t d;
    uint8_t rx[32];
    rf_xfer_out_t o;
    reset();
    g_time_model = true;
    g_v_win_on = true;
    const uint8_t flags = RF_XF_TX_CRC | RF_XF_RX_CRC;
    const uint8_t inv[] = { 0x26, 1, 0 };
    rf_xfer_job_t v = job(RF_RD_15693_ASK100, flags, inv, sizeof inv, rx, sizeof rx);
    /* V is proven at ~1015 (peak 900): move the card's window to 162 % of the peak */
    g_win_lo = 1450u;
    g_win_hi = 1470u;
    CHECK(rf_reader_xfer(&v, &o) == RF_NORESP, "the proven duty misses");
    /* past the budget: the probe started before it (settle + one inventory), the fallback's settle, the host's own
     * inventory (the DAC filter's full-scale settle bounds each settle: 21.8 ms) */
    const uint32_t slack = 2u * 21800u + 2u * 2000u;
    const int cal = g_cal;
    unsigned polls = 0;
    rf_status_t st = RF_NORESP;
    uint32_t worst = 0;
    while (st != RF_OK && polls < 10u) {
        const uint32_t t0 = g_now;
        st = rf_reader_xfer(&v, &o);
        const uint32_t dt = g_now - t0;
        if (dt > worst) worst = dt;
        rf_reader_diag_get(&d);
        polls++;
        CHECK(dt <= RF_RD_SEARCH_MS * 1000u + slack && d.search_ms <= RF_RD_SEARCH_MS + slack / 1000u + 1u,
              "poll %u: %u us (search_ms %u) within the budget", polls, (unsigned)dt, d.search_ms);
        CHECK(st == RF_OK || d.search_end == RF_RD_END_CUT, "poll %u: cut (end %u)", polls, d.search_end);
    }
    CHECK(st == RF_OK && polls >= 2u && g_cal == cal, "162 %% found after %u polls without a peak probe", polls);
    printf("fwtest_rf_reader: V window at 162 %% of peak 900 found in %u polls, worst poll %u ms\n", polls,
           (unsigned)(worst / 1000u));
    /* no card at all: the search runs out of range / steps over a few polls, then the peak is probed again */
    g_win_lo = g_win_hi = 0u;
    g_cal_us = 140000u;
    g_cal_ret = 900u;
    polls = 0;
    do {
        (void)rf_reader_xfer(&v, &o);
        rf_reader_diag_get(&d);
        polls++;
    } while (d.search_end != RF_RD_END_EXHAUSTED && polls < 10u);
    CHECK(d.search_end == RF_RD_END_EXHAUSTED && g_cal == cal, "exhausted after %u polls", polls);
    const uint32_t t0 = g_now;
    (void)rf_reader_xfer(&v, &o);
    rf_reader_diag_get(&d);
    CHECK(g_cal == cal + 1 && g_now - t0 <= RF_RD_SEARCH_MS * 1000u + slack && d.search_steps >= 1u,
          "then a peak probe, inside the same budget (%u us, %u steps)", (unsigned)(g_now - t0), d.search_steps);
    g_cal_us = 0u;
    g_v_win_on = false;
    g_time_model = false;
}

/* deferred (a PN532 retry): a slice of the full scan from the last good duty, bounded by RF_RD_LOCAL_STEPS /
 * RF_RD_LOCAL_MS, no peak probe; successive retries and explicit polls continue it */
static void test_deferred(void)
{
    rf_reader_diag_t d;
    reset();
    picc_setup();
    g_time_model = true;
    g_win_lo = 230u;
    g_win_hi = 236u;
    (void)rf_reader_field(RF_RD_14A, true);
    CHECK(host_reqa(0x26u) == RF_OK, "proven");
    const uint16_t good = g_applied;
    g_win_lo = 400u;
    g_win_hi = 410u;
    CHECK(host_reqa(0x26u) == RF_NORESP, "moved far");
    const int cal = g_cal;
    rf_reader_defer_probes(true);
    const uint32_t t0 = g_now;
    CHECK(host_reqa(0x26u) == RF_NORESP, "deferred retry misses");
    rf_reader_diag_get(&d);
    const uint32_t dt = g_now - t0;
    CHECK(g_cal == cal && d.search_steps >= 1u && d.search_steps <= RF_RD_LOCAL_STEPS, "slice: no peak probe, %u steps",
          d.search_steps);
    CHECK(d.search_end == RF_RD_END_CUT, "a slice is a cut scan, not a failed one (end %u)", d.search_end);
    CHECK(d.search_min + 3u * 5u >= good && d.search_max <= good + 3u * 5u, "starts around %u: %u..%u", good,
          d.search_min, d.search_max);
    CHECK(dt <= RF_RD_LOCAL_MS * 1000u + 21800u + 3u * 600u + 600u, "bounded: %u us", (unsigned)dt);
    printf("fwtest_rf_reader: deferred search slice %u steps, %u us\n", d.search_steps, (unsigned)dt);
    rf_reader_defer_probes(false);
    const uint16_t lo1 = d.search_min;
    (void)host_reqa(0x26u);
    rf_reader_diag_get(&d);
    CHECK(g_cal == cal && d.search_steps > RF_RD_LOCAL_STEPS && d.search_min < lo1,
          "the next explicit poll continues the scan (%u steps from %u down to %u)", d.search_steps, lo1, d.search_min);
    unsigned k = 0;
    for (; k < 6u && d.search_end == RF_RD_END_CUT; k++) {
        (void)host_reqa(0x26u);
        rf_reader_diag_get(&d);
    }
    CHECK(d.search_end == RF_RD_END_HIT || d.search_end == RF_RD_END_EXHAUSTED, "it ends (%u)", d.search_end);
    g_time_model = false;
}

/* a fresh, unproven A tap with this peak (no last good duty can be forced from outside: the duty it has stays) */
static void a_fresh(uint16_t peak)
{
    rf_reader_diag_t d;
    g_win_lo = g_win_hi = 0u;
    g_cal_ret = peak;
    (void)rf_reader_field(RF_RD_14A, true);
    rf_reader_set_override(1u);
    rf_reader_set_override(0u);
    for (unsigned k = 0; k < 12u; k++) {   /* until a scan of another peak is exhausted, then the peak probe */
        (void)host_reqa(0x26u);
        rf_reader_diag_get(&d);
        if (d.search_end == RF_RD_END_EXHAUSTED && d.peak != peak) (void)rf_reader_field(RF_RD_14A, true);
        if (d.peak == peak) break;
    }
    rf_reader_diag_get(&d);
    CHECK(d.peak == peak, "peak %u (want %u)", d.peak, peak);
}

/* an endless InListPassiveTarget (one command, every retry deferred): the card arrives after several whole
 * sweeps, with its window anywhere in the range; it is found within one more sweep */
static void test_endless_inlist(void)
{
    static const struct { uint16_t lo, hi; } win[] = { { 303, 316 }, { 201, 207 }, { 400, 406 }, { 180, 187 },
                                                       { 250, 260 }, { 424, 433 } };
    reset();
    picc_setup();
    g_time_model = true;
    unsigned worst = 0;
    for (unsigned w = 0; w < sizeof win / sizeof win[0]; w++) {
        for (unsigned idle = 0; idle <= 2000u; idle = idle ? idle * 7u : 1u) {
            a_fresh(255u);
            const int cal = g_cal;
            rf_reader_defer_probes(true);
            unsigned lo = 0xFFFFu, hi = 0u;
            rf_reader_diag_t d;
            for (unsigned k = 0; k < idle; k++) {
                const uint32_t t0 = g_now;
                CHECK(host_reqa(0x26u) == RF_NORESP, "no card yet");
                CHECK(g_now - t0 <= 50000u, "a retry stays short: %u us", (unsigned)(g_now - t0));
                rf_reader_diag_get(&d);
                if (d.search_min < lo) lo = d.search_min;
                if (d.search_max > hi) hi = d.search_max;
            }
            if (idle >= 49u) CHECK(lo == 179u && hi == 434u, "retries cover 70..170 %%: %u..%u", lo, hi);
            g_win_lo = win[w].lo;
            g_win_hi = win[w].hi;
            const uint32_t t0 = g_now;
            unsigned n = 0;
            while (n < 60u && host_reqa(0x26u) != RF_OK) n++;
            CHECK(n < 40u, "window %u..%u after %u idle retries: found after %u more", win[w].lo, win[w].hi, idle, n);
            if (g_now - t0 > worst) worst = g_now - t0;
            CHECK(g_cal == cal, "no peak probe during the command");
            rf_reader_defer_probes(false);
        }
    }
    printf("fwtest_rf_reader: endless InList, late card found in at most %u ms of RF time\n", worst / 1000u);
    g_time_model = false;
}

/* a scan cut before a successful activation must not be continued after it: the next miss searches from the
 * duty that worked */
static void test_stale_cut(void)
{
    rf_reader_diag_t d;
    reset();
    picc_setup();
    g_time_model = true;
    a_fresh(255u);
    g_win_lo = 230u;
    g_win_hi = 240u;
    unsigned k = 0;
    while (k < 8u && host_reqa(0x26u) != RF_OK) k++;
    const uint16_t good = g_applied;
    CHECK(good >= 230u && good <= 240u, "working at %u", good);
    g_win_lo = g_win_hi = 0u;
    (void)host_reqa(0x26u);    /* proven: a plain miss */
    (void)host_reqa(0x26u);    /* a full search, cut by its budget */
    rf_reader_diag_get(&d);
    CHECK(d.search_end == RF_RD_END_CUT, "cut");
    /* the card is back at the working duty, but the continued scan is far out by now: the slice misses, the
     * activation itself succeeds */
    g_win_lo = g_win_hi = good;
    rf_reader_defer_probes(true);
    CHECK(host_reqa(0x26u) == RF_OK, "activation at the last good duty");
    rf_reader_defer_probes(false);
    rf_reader_diag_get(&d);
    CHECK(d.search_end == RF_RD_END_CUT, "without a search hit (end %u)", d.search_end);
    g_win_lo = (uint16_t)(good + 2u);
    g_win_hi = (uint16_t)(good + 11u);
    CHECK(host_reqa(0x26u) == RF_NORESP, "moved a little");
    g_apply_n = 0;
    const int cal = g_cal;
    CHECK(host_reqa(0x26u) == RF_OK && g_apply_log[0] == good && g_cal == cal, "found again from %u (first probe %u)",
          good, g_apply_log[0]);
    g_time_model = false;
}

/* two cards with different ATQAs: the collided ATQA counts, the activation resolves the UIDs */
static void test_two_cards(void)
{
    rf_reader_diag_t d;
    reset();
    picc_setup();
    a_fresh(255u);
    iso14a_picc_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    const uint8_t uid[7] = { 0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6 };
    memcpy(cfg.uid, uid, 7);
    cfg.uid_len = 7u;
    cfg.atqa[0] = 0x44u;
    CHECK(iso14a_picc_init(&g_picc2, &cfg), "second PICC");
    g_two = true;
    g_win_lo = 303u;
    g_win_hi = 316u;
    unsigned ok = 0, polls = 0;
    for (; polls < 10u; polls++) {
        iso14a_card_t card;
        rf_reader_poll_begin_14a(true);
        const rf_status_t st = iso14a_pcd_activate(&g_pcd, true, &card);
        rf_reader_poll_end(RF_RD_14A, st);
        if (st == RF_OK) {
            ok++;
            CHECK(card.uid_len == 4u || card.uid_len == 7u, "a whole UID");
        }
        iso14a_picc_reset(&g_picc);     /* the console's field cycle */
        iso14a_picc_reset(&g_picc2);
    }
    rf_reader_diag_get(&d);
    CHECK(ok >= 9u && d.search_lo >= 303u && d.search_hi <= 316u, "two cards: %u of %u polls activate (window %u..%u)",
          ok, polls, d.search_lo, d.search_hi);
    g_two = false;
    /* V: two tags collide in the probe's single slot. No hit, but the poll's own inventory runs at that duty and
     * its success makes it the last good one */
    g_picc_on = false;
    g_v_win_on = g_v_two = true;
    g_win_lo = g_win_hi = 0u;
    (void)rf_reader_field(RF_RD_15693_ASK100, true);
    rf_reader_poll_end(RF_RD_15693_ASK100, RF_NORESP);
    rf_reader_diag_get(&d);
    g_win_lo = (uint16_t)(d.peak * 125u / 100u);
    g_win_hi = (uint16_t)(d.peak * 129u / 100u);
    bool in = false;
    for (unsigned k = 0; k < 4u && !in; k++) {
        rf_reader_poll_begin(RF_RD_15693_ASK100);
        in = heard();
        rf_reader_poll_end(RF_RD_15693_ASK100, in ? RF_OK : RF_NORESP);
    }
    CHECK(in, "two V tags: the inventory runs inside the window (%u in %u..%u)", g_applied, g_win_lo, g_win_hi);
    const uint16_t duty = g_applied;
    (void)rf_reader_field(RF_RD_15693_ASK100, true);
    CHECK(g_applied == duty, "and keeps that duty");
    g_v_win_on = g_v_two = false;
}

/* `reader dac` while the V field stays on: the console's 16-slot frames (no discovery polls) follow at once */
static void test_override_live(void)
{
    uint8_t rx[32];
    rf_xfer_out_t o;
    reset();
    g_v_ans_n = 0u;
    (void)rf_reader_field(RF_RD_15693_ASK100, true);
    const uint16_t own = g_applied;
    const uint8_t inv[] = { 0x06, 1, 0, 0, 0 };
    const rf_xfer_job_t v = job(RF_RD_15693_ASK100, 0u, inv, sizeof inv, rx, sizeof rx);
    (void)rf_reader_xfer(&v, &o);
    CHECK(g_applied == own, "no override: untouched");
    rf_reader_set_override(300u);
    CHECK(g_applied == own, "set_override does not touch the DAC itself (a tag session may own it)");
    (void)rf_reader_xfer(&v, &o);
    CHECK(g_applied == 300u, "the next V frame runs at the override (%u)", g_applied);
    const int n = g_applies;
    (void)rf_reader_xfer(&v, &o);
    CHECK(g_applies == n, "applied once");
    rf_reader_set_override(0u);
    (void)rf_reader_xfer(&v, &o);
    CHECK(g_applied == own, "auto: the tap's own duty again (%u, want %u)", g_applied, own);
}

/* the standalone reader demos' round (demo14a.c, demo_felica.c, demo_15693.c): tune, poll_begin, the discovery,
 * poll_end; they find windows away from the peak and follow a moved one */
static void test_demo_rounds(void)
{
    static const rf_rd_proto_t protos[3] = { RF_RD_14A, RF_RD_FELICA212, RF_RD_15693_ASK100 };
    static const uint32_t pct[] = { 80u, 125u, 140u, 100u };
    reset();
    for (unsigned i = 0; i < 3u; i++) {
        const rf_rd_proto_t p = protos[i];
        if (i == 0u) picc_setup();
        else g_picc_on = false;
        g_f_win_on = i == 1u;
        g_v_win_on = i == 2u;
        g_time_model = true;
        g_cal_ret = 255u;
        for (unsigned w = 0; w < sizeof pct / sizeof pct[0]; w++) {
            g_win_lo = (uint16_t)(255u * pct[w] / 100u - 4u);
            g_win_hi = (uint16_t)(g_win_lo + 8u);
            unsigned n = 0;
            for (; n < 16u; n++) {
                (void)rf_reader_tune(p);
                if (p == RF_RD_14A) rf_reader_poll_begin_14a(true);
                else rf_reader_poll_begin(p);
                const bool hit = heard();
                rf_reader_poll_end(p, hit ? RF_OK : RF_NORESP);
                if (hit) break;
            }
            CHECK(n < 16u, "demo proto %u: window at %u %% found after %u rounds", (unsigned)p, pct[w], n);
        }
    }
    g_time_model = g_f_win_on = g_v_win_on = false;
}

static bool g_cut_now;
static unsigned g_cut_at;
static bool cut_pred(void)
{
    return g_cut_now || (g_cut_at != 0u && g_apply_n >= g_cut_at);
}

static void test_override_abort(void)
{
    rf_reader_diag_t d;
    reset();
    picc_setup();
    g_win_lo = 500u;
    g_win_hi = 510u;
    /* override: the duty is pinned, no search, no probe frame, no peak probe */
    rf_reader_set_override(300u);
    rf_reader_diag_get(&d);
    const uint32_t n = d.search_n;
    const int cal = g_cal;
    g_fr_n = 0;
    CHECK(host_reqa(0x26u) == RF_NORESP && g_applied == 300u && g_fr_n == 1u && g_cal == cal, "override pins 300");
    CHECK(host_reqa(0x26u) == RF_NORESP && g_fr_n == 2u, "every poll, one frame each");
    rf_reader_diag_get(&d);
    CHECK(d.search_n == n && d.override == 300u && d.duty == 300u, "no search, override reported");
    rf_reader_set_override(0u);
    rf_reader_diag_get(&d);
    CHECK(d.override == 0u, "auto");
    /* Abort while the fourth duty settles. No RF probe for this step. */
    rf_reader_set_cancel(cut_pred);
    g_cut_at = 4u;
    g_apply_n = 0;
    g_fr_n = 0;
    (void)host_reqa(0x26u);
    rf_reader_diag_get(&d);
    CHECK(d.search_end == RF_RD_END_ABORT && d.search_steps == 3u && d.search_n == n + 1u &&
          g_fr_n == 8u,   /* three silent pairs, reset and host request */
          "aborted after 3 probes (end %u, steps %u)", d.search_end, d.search_steps);
    const uint16_t fourth = g_apply_log[3];
    CHECK(fourth < d.search_min || fourth > d.search_max, "unprobed fourth duty omitted from span");
    g_cut_at = 0u;
    g_apply_n = 0;
    (void)host_reqa(0x26u);
    rf_reader_diag_get(&d);
    CHECK(g_apply_n >= 1u && g_apply_log[0] == fourth && d.search_steps >= 1u, "retry the unprobed fourth duty");
    CHECK(host_reqa(0x26u) == RF_OK || d.search_end == RF_RD_END_HIT || d.search_end == RF_RD_END_CUT ||
          d.search_end == RF_RD_END_EXHAUSTED, "search goes on");
    /* abort during the peak probe: no probe, full-scale settle of the fallback duty */
    g_picc_on = false;
    g_f_win_on = true;
    g_win_lo = g_win_hi = 0u;
    (void)rf_reader_field(RF_RD_FELICA212, true);
    uint8_t rx[32];
    rf_xfer_out_t o;
    const uint8_t poll[] = { 6, 0, 0xff, 0xff, 1, 0 };
    rf_xfer_job_t f = job(RF_RD_FELICA212, RF_XF_TX_CRC | RF_XF_RX_CRC, poll, sizeof poll, rx, sizeof rx);
    for (unsigned k = 0; k < 4u; k++) {
        (void)rf_reader_xfer(&f, &o);
        rf_reader_diag_get(&d);
        if (d.search_end == RF_RD_END_EXHAUSTED) break;
    }
    CHECK(d.search_end == RF_RD_END_EXHAUSTED, "F exhausted");
    const int cal2 = g_cal, async = g_async;
    g_cut_now = true;
    const unsigned polls = g_f_polls;
    (void)rf_reader_xfer(&f, &o);
    rf_reader_diag_get(&d);
    CHECK(g_cal == cal2 + 1 && d.search_end == RF_RD_END_ABORT && d.search_steps == 0u && g_f_polls == polls + 1u &&
          g_async == async + 1, "abort in the peak probe: no probe, full-scale re-apply");
    g_cut_now = false;
    rf_reader_set_cancel(NULL);
    g_f_win_on = false;
}

static void test_type_b_timer(void)
{
    g_cal_ret = 700u;
    g_now += 2100000u;
    CHECK(rf_reader_field(RF_RD_14B, true) == RF_OK && g_applied == 679u, "fresh B duty");
    const int cal = g_cal, async = g_async;
    g_epoch += UINT64_C(1) << 32;   /* identical low timer word, a full wrap later */
    g_cal_ret = 640u;
    g_cut_now = true;
    rf_reader_set_cancel(cut_pred);
    CHECK(rf_reader_field(RF_RD_14B, true) == RF_OK && g_cal == cal + 1 && g_async == async + 1 &&
          g_applied == 679u && g_tcancel == NULL, "abort B calibration: restore old duty after timer wrap");
    g_cut_now = false;
    rf_reader_set_cancel(NULL);
    CHECK(rf_reader_field(RF_RD_14B, true) == RF_OK && g_cal == cal + 2 && g_applied == 620u,
          "cancelled B measurement did not refresh the cache age");
}

/* At a low peak the normal 2% step rounds to one count. Repeating the
 * identical scan would delay recovery when the antenna level changes. */
static void test_felica_unit_step(void)
{
    reset();
    g_cal_ret = 50u;
    g_f_nresp = 0u;
    rf_reader_diag_t d;
    for (unsigned i = 0; i < 6u; ++i) {
        (void)rf_reader_field(RF_RD_FELICA212, true);
        rf_reader_poll_begin(RF_RD_FELICA212);
        rf_reader_poll_end(RF_RD_FELICA212, RF_NORESP);
        rf_reader_diag_get(&d);
        if (d.peak == 50u) break;
    }
    CHECK(d.peak == 50u && d.search_steps == 51u && d.search_end == RF_RD_END_EXHAUSTED,
          "full single-count F scan is final (peak %u, steps %u, end %u)", d.peak, d.search_steps, d.search_end);
    const int cal = g_cal;
    (void)rf_reader_field(RF_RD_FELICA212, true);
    CHECK(g_cal == cal + 1, "refresh peak without repeating the same F scan");
}

#endif

static void test_field_takeover(void)
{
    reset();
    g_picc_on = false;
    g_ret = RF_FIELD_OFF;   /* actual engine guard */
    uint8_t rx[8];
    const uint8_t reqa[] = { 0x26u }, data[] = { 0x30u, 0x04u };
    rf_xfer_job_t poll = job(RF_RD_14A, 0u, reqa, sizeof reqa, rx, sizeof rx);
    poll.tx_last_bits = 7u;
    const rf_xfer_job_t read = job(RF_RD_14A, RF_XF_TX_CRC, data, sizeof data, rx, sizeof rx);
    rf_xfer_out_t o;
    for (unsigned k = 0u; k < 2u; k++) {
        CHECK(rf_reader_field(RF_RD_14A, true) == RF_OK, "takeover: initial field");
        rf_reader_poll_end(RF_RD_14A, RF_NORESP);   /* arms re-tuning */
        rf_field_release();   /* RESET or tag/sniffer handoff bypasses rf_reader_field(off) */
        if (k) rf_reader_set_override(275u);
        const int applies = g_applies, cal = g_cal, waits = g_waited, calls = g_calls;
        rf_reader_diag_t before, after;
        rf_reader_diag_get(&before);
        CHECK(rf_reader_xfer(k ? &read : &poll, &o) == RF_FIELD_OFF, "engine reports field off");
        rf_reader_poll_begin_14a(false);
        rf_reader_poll_end(RF_RD_14A, RF_OK);
        rf_reader_diag_get(&after);
        CHECK(g_calls == calls + 1 && g_applies == applies && g_cal == cal && g_waited == waits &&
              before.index == after.index && before.search_n == after.search_n && before.hits == after.hits,
              "takeover: no stale probe, DAC apply, polarity change or evidence (%u)", k);
        rf_reader_set_override(0u);
    }
}

int main(void)
{
    g_pcd.xfer = iso14a_reader_xfer;
    test_14a();
    test_14b();
    test_felica();
    test_15693();
    test_unbuilt();
    test_field();
    test_pn532_units();
#if RF2040_CARRIER_V1_0_0
    test_v1_0_0_discovery();
    test_v1_0_0_live_flip();
    test_v1_0_0_bias();
    test_v1_0_0_profile_switch();
#else
    test_search_a();
    test_search_felica_fine();
    test_search_fv();
    test_budget();
    test_deferred();
    test_override_abort();
    test_endless_inlist();
    test_stale_cut();
    test_two_cards();
    test_override_live();
    test_demo_rounds();
    test_felica_unit_step();
    test_type_b_timer();
#endif
    test_field_takeover();
    printf("fwtest_rf_reader: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
