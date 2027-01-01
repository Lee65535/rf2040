// SPDX-License-Identifier: MIT
/* Reader profiles and the reader-exchange job (docs/m3-design.md §3.8, §5.6; M3-S1). core0, flash: the
 * glue between rf_xfer_job_t and the four reader bindings (iso14a_reader_xfer, iso14b_rf_xfer_ex,
 * felica_rf_xfer, iso15693_rf_xfer), whose buffers are the reader arena's (§3.5).
 *
 * Result convention (nfcstatus.h, the dispatcher maps it with nfcstatus_from_job): o->rx_len = bytes
 * received with the CRC INCLUDED (nothing is stripped here; RxLen hides it); RF_CRCERR (data delivered)
 * when the job's RX_CRC check fails; RF_OVERFLOW for capture loss (rx_len 0) or a short output
 * buffer (rx_len = the bytes delivered; FeliCa reports the full logical length instead).
 *
 * As built (§15.7 S1a):
 *  - 14A TxLastBit is ignored when TX_CRC is set (S10: "only valid when TxCrcEn is disabled"; S1 review
 *    fix): the frame goes out with full bytes; rf_rd14a_frame itself still refuses CRC + a partial byte.
 *  - 14A: one path for every job, the raw transport iso14a_reader_xfer (the transport iso14a_pcd_transceive
 *    and iso14a_pcd_request use) with rf_rd14a_frame (TxLastBit, CRC_A, ParityDisable) and one of three
 *    unframes: iso14a_unframe (parity checked: RF_PARITYERR, which nfcstatus folds into NORESP / TIMEOUT
 *    as S11's nbit 9 does, G-12), rf_rd14a_unframe_ignore (PARITY_OFF or THRU) or rf_rd14a_unframe_rawpar
 *    (RX_RAW_PAR; with RX_CRC the CRC_A is checked over the de-interleaved bytes, the buffer keeps the raw
 *    stream). Window: the answer must START within W after the TX end, W = wait_nfc, else (FWI + 9)·128/fc
 *    with TX CRC, 18·128/fc without (§5.6), i.e. rx_wait_nfc = W - FDT(9) on the transport; the capture
 *    is disabled for TX only, sized for 2 bytes on the 1-byte no-CRC path (REQA / WUPA: ATQA only)
 *    and for min(rx_max, ISO14A_MAX_FRAME_BYTES) bytes otherwise; the transport clamps to the engine cap.
 *  - 14B: wire = tx (+ CRC_B with TX_CRC); EGT (etu, clamped 6) -> iso14b_pcd_tx_t.egt_q = 4·EGT; wait =
 *    wait_nfc, else 4096·2^min(FWI, 14)/fc; O-18 (S1 review fix): the app builds the binding with
 *    ISO14B_RD_WAIT_CAP_NFC = the engine cap (CMake), so the wait is min(FWT, 50 ms) less TX and delay
 *    (the binding's clamp); the demos keep 10 ms.
 *  - FeliCa: TX_CRC path: tx = the packet LEN..data (tx[0] == tx_len), the answer = LEN..data + CRC (2 B,
 *    big-endian, recomputed), sync_ok 1. Raw path (TxCrcEn bit2 clear): a trailing CRC the host appended
 *    is removed before the transport adds its own, and the answer = B2 4D + LEN..data + CRC ([inf]: the
 *    transport decodes frames, so "raw" is rebuilt). Polling (command 00): the TSN window of job->slot
 *    (slot 0 without TX_CRC, §3.8); other commands: open FELICA_RD_MIN_TURN_NFC after the TX, window
 *    wait_nfc or RF_RD_FEL_WAIT_NFC (10 ms) + the longest frame. The first good frame is the answer; the
 *    frames land in the arena's fel.poll_resp scratch.
 *  - 15693: wire = tx (+ CRC with TX_CRC); EOF_ONLY sends a lone EOF; wait kind WRITE for a write-alike
 *    request (21, 22, 24, 27-2A) or an explicit wait_nfc > t1max, else T1. ASK10 (proto 0x0C) runs with
 *    the slice's compile-time modulation ISO15693_RD_TX_MOD (a per-exchange 10 % ASK is a follow-up of
 *    the 15693 slice; ISO/IEC 15693-2 VICCs decode both depths).
 *  - Unbuilt profiles (02-04, 06-08, 15693 without RF2040_HAVE_ISO15693) -> RF_PARAM (0x4040, D5).
 *  - 14A RF_COLLISION (S1b, for the PN532 CIU Coll register): the answer is delivered parity-ignored
 *    (collided bits as 1) with rx_len / rx_last_bits and o->coll_pos (1-based data bit, rf_reader.h);
 *    nfcstatus still maps a collision to NORESP / TIMEOUT with RxLen 0 (S11 has no collision status). */
#include <string.h>

#include "pico/stdlib.h"

#include "rf_reader.h"
#include "rf_reader_frame.h"
#include "app/rf_arena.h"

#include "hal/rf_carrier.h"
#include "rf_tx.h"
#include "rf2040_carrier.h"
#include "rf2040_pins.h"          /* RF_DAC_DEFAULT */
#include "rf_thresh_search.h"     /* RF_THRESH_NONE */
#include "rf_engine.h"

#include "iso14a.h"
#include "iso14a_pcd.h"
#include "iso14a_reader.h"
#include "iso14b_frame.h"
#include "iso14b_reader_rf.h"
#include "felica_frame.h"
#include "felica_pcd.h"
#include "felica_reader_rf.h"
#include "iso15693_frame.h"
#include "iso15693_reader_rf.h"
#include "iso15693_vcd.h"

#if defined(RF2040_HAVE_ISO15693) && RF2040_HAVE_ISO15693
#define RD_15693 1
#else
#define RD_15693 0
#endif

#ifndef RF_APP_FIELD_GUARD_US
#define RF_APP_FIELD_GUARD_US 5000u
#endif
#ifndef RF_RD_FEL_WAIT_NFC
#define RF_RD_FEL_WAIT_NFC 135600u   /* FeliCa non-Polling default answer window: 10 ms [inf] */
#endif

_Static_assert(RF_ENGINE_MAX_XFER_NFC == 678000u, "nfcstatus.h NFC_ENGINE_CAP_NFC repeats the engine cap");
#if defined(RF2040_APP) && RF2040_APP
/* O-18 (§0.5; S1 review fix): the app lifts the binding's 10 ms 14B wait cap to the engine cap (CMake) */
_Static_assert(ISO14B_RD_WAIT_CAP_NFC == RF_ENGINE_MAX_XFER_NFC, "O-18: 14B wait = min(FWT, the engine cap)");
#endif

#define RD14A_BYTES ISO14A_MAX_FRAME_BYTES
#define RD14A_BITS  ISO14A_MAX_FRAME_BITS

/* ---- field (§3.8) and the receive-threshold search (docs/c2-fix-contract.md §1 R2-R5) ---- */

static bool proto_built(rf_rd_proto_t p)
{
    return p == RF_RD_14A || p == RF_RD_14B || rf_rd_is_felica(p) ||
           (RD_15693 && (p == RF_RD_15693_ASK100 || p == RF_RD_15693_ASK10));
}

/* Both ISO 15693 transmit depths share the same receive path. */
enum { TAP_A, TAP_F, TAP_V, TAP_B, TAP_COUNT, TAP_SEARCHED = TAP_B };
static rf_rd_proto_t s_active;
static rf_reader_diag_t s_diag;

static unsigned tap_idx(rf_rd_proto_t p)
{
    return p == RF_RD_14A ? TAP_A : rf_rd_is_felica(p) ? TAP_F : p == RF_RD_14B ? TAP_B : TAP_V;
}

/* Select a receive policy at compile time. No indirect calls in the core0 path. */
#if RF2040_CARRIER_V1_0_0
#include "carrier/reader_v1_0_0.h"
#else
#include "carrier/reader_dac.h"
#endif

void rf_reader_defer_probes(bool defer) { tap_defer_probes(defer); }
void rf_reader_set_cancel(bool (*cancel)(void)) { tap_set_cancel(cancel); }
void rf_reader_set_override(uint16_t duty) { tap_set_override(duty); }
uint16_t rf_reader_override(void) { return tap_override(); }

#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
uint16_t rf_reader_scan_peak(void)
{
    tap_t scratch = {0};
    return measure_peak(&scratch) ? scratch.peak : 0u;
}
#endif

void rf_reader_set_bias(rf_reader_bias_t bias)
{
#if RF2040_CARRIER_V1_0_0
    if (bias != RF_RD_BIAS_AUTO && bias != RF_RD_BIAS_LOW && bias != RF_RD_BIAS_HIGH) return;
    if (bias == s_bias) return;
    s_bias = bias;
    /* Ownership can change before the next field start. Discard the
     * old profile so a raw exchange cannot teach auto a forced bias. */
    s_active = RF_RD_NONE;
#else
    (void)bias;
#endif
}

rf_reader_bias_t rf_reader_bias(void)
{
#if RF2040_CARRIER_V1_0_0
    return s_bias;
#else
    return RF_RD_BIAS_AUTO;
#endif
}

void rf_reader_diag_get(rf_reader_diag_t *out)
{
    *out = s_diag;
}

/* RESET, tag and sniffer takeovers release the field directly. The next
 * reader request may be a transfer without a new FIELD command. Leave the
 * receive hardware alone in that case, even before the engine's TX guard. */
static bool tap_active(rf_rd_proto_t p)
{
    if (p != s_active || p == RF_RD_NONE || p == RF_RD_14B) return false;
    if (rf_field_is_on()) return true;
    s_active = RF_RD_NONE;
    return false;
}

static bool poll_begin(rf_rd_proto_t p, bool wupa)
{
#if RF2040_CARRIER_V1_0_0
    /* PCD activation also enters here directly, without an rf_xfer_job_t.
     * A failed switch restores the old bias and cannot teach the new profile. */
    if (p != s_active && !tap_profile(p, true)) return false;
#endif
    if (tap_active(p)) tap_begin(p, wupa);
    return true;
}

bool rf_reader_poll_begin(rf_rd_proto_t p)
{
    return poll_begin(p, false);
}

bool rf_reader_poll_begin_14a(bool wupa)
{
    return poll_begin(RF_RD_14A, wupa);
}

void rf_reader_poll_end(rf_rd_proto_t p, rf_status_t st)
{
    if (!tap_active(p)) return;
    if (st == RF_OK) {
        tap_result(p, true);
        s_diag.hits++;
    } else if (st == RF_NORESP || st == RF_FRAMEERR || st == RF_CRCERR || st == RF_PARITYERR) {
        tap_result(p, false);
        s_diag.misses++;
    }
    /* Collision, host parameter and hardware errors are not evidence for retuning. */
}

uint16_t rf_reader_tune(rf_rd_proto_t p)
{
    if (!proto_built(p)) return RF_THRESH_NONE;
    s_active = p;
    tap_prepare(p);
    return s_diag.duty;
}

static void reader_off(void)
{
    s_active = RF_RD_NONE;
    rf_field_release();
}

rf_status_t rf_reader_field(rf_rd_proto_t p, bool on)
{
    if (!on) {
        reader_off();
        return RF_OK;
    }
    if (!proto_built(p) || !rf_engine_init()) return RF_PARAM;
    if (!tap_hold()) {
        /* The caller can request a new profile with the previous field
         * still on. Never leave that field running without an LED hold. */
        reader_off();
        return RF_TIMEOUT;
    }
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    rf_tx_apply();
#endif
    rf_field_on();
    (void)rf_reader_tune(p);
    busy_wait_us_32(RF_APP_FIELD_GUARD_US);
    if (!tap_ready(p)) {
        reader_off();
        return RF_TIMEOUT;
    }
    return RF_OK;
}

/* Discovery selects the receiver at poll_begin, before any DAC probes
 * can overwrite the TX scratch. For raw data, wait until the protocol has
 * validated the request before changing a live 1.0.0 receiver. */
static bool profile_ready(rf_rd_proto_t p)
{
#if RF2040_CARRIER_V1_0_0
    return p == s_active || tap_profile(p, false);
#else
    (void)p;
    return true;
#endif
}

/* ---- 14A ---- */

static uint8_t s_txbits[(RD14A_BITS + 7u) / 8u];
static uint8_t s_rxbits[(RD14A_BITS + 7u) / 8u + 1u];
static uint8_t s_tmp[RD14A_BYTES + 1u];

static rf_status_t xfer_14a(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    const bool txc = (j->flags & RF_XF_TX_CRC) != 0u;
    const bool rxc = (j->flags & RF_XF_RX_CRC) != 0u;
    const bool par_off = (j->flags & RF_XF_PARITY_OFF) != 0u;
    const bool ignore = par_off || (j->flags & RF_XF_THRU) != 0u;
    const bool raw = (j->flags & RF_XF_RX_RAW_PAR) != 0u;
    if (j->tx_len == 0u) {
        return RF_PARAM;
    }
    /* TxLastBit only without TX CRC (S10 X_RegPara.h:120; S1 review fix): with CRC the frame is full bytes */
    const uint8_t tx_lb = txc ? 0u : j->tx_last_bits;
    const size_t nb = rf_rd14a_frame(j->tx, j->tx_len, tx_lb, txc, !par_off, s_txbits, RD14A_BITS);
    if (nb == 0u) {
        return RF_PARAM;
    }
    if (!profile_ready(RF_RD_14A)) return RF_TIMEOUT;
    const uint32_t w = j->wait_nfc != 0u ? j->wait_nfc : (txc ? ((uint32_t)j->fwi + 9u) * 128u : 18u * 128u);
    const uint32_t fdt = iso14a_fdt_nfc(ISO14A_PCD_FDT_N, true);
    uint32_t rx_bytes = j->rx_max < RD14A_BYTES ? j->rx_max : RD14A_BYTES;
    if (rx_bytes && j->tx_len == 1u && !txc) rx_bytes = 2u;
    const iso14a_pcd_tx_t tx = {
        .bits = s_txbits,
        .nbits = (uint32_t)nb,
        .fdt_n = ISO14A_PCD_FDT_N,
        .rx_wait_nfc = w > fdt ? w - fdt : 0u,
        .rx_max_bits = rx_bytes * 9u,
    };
    iso14a_pcd_rx_t rx = { .bits = s_rxbits, .max_bits = RD14A_BITS, .nbits = 0u, .coll_bit = -1 };
    rf_status_t st = iso14a_reader_xfer(NULL, &tx, &rx);
    if (st == RF_COLLISION && rx.nbits > 0u && rx.coll_bit >= 0) {
        /* §15.7 S1b: the bits up to the frame end (collided bits read as 1, parity ignored) and the
         * 1-based data-bit position of the first collision (framed index i: 8 data bits per 9) */
        const uint32_t i = (uint32_t)rx.coll_bit;
        const uint32_t r = i % 9u;
        const uint32_t pos = (i / 9u) * 8u + (r < 8u ? r : 8u) + 1u;
        uint8_t lb = 0;
        const size_t need = rf_rd14a_unframe_ignore(s_rxbits, rx.nbits, j->rx, j->rx_max, &lb);
        o->rx_len = (uint16_t)(need < j->rx_max ? need : j->rx_max);
        o->rx_bytes = o->rx_len;   /* delivered parity-ignored, also with RX_RAW_PAR */
        o->rx_last_bits = need <= j->rx_max ? lb : 0u;
        o->coll_pos = (uint16_t)(pos > 0xFFFFu ? 0xFFFFu : pos);
        return st;
    }
    if (st != RF_OK) {
        return st;
    }
    if (rx_bytes == 0u || rx.nbits == 0u) {
        return RF_OK;   /* TX only */
    }
    size_t n = 0, need = 0;
    uint8_t lb = 0;
    if (raw) {
        need = rf_rd14a_unframe_rawpar(s_rxbits, rx.nbits, j->rx, j->rx_max, &lb, &n);
        if (rxc) {
            uint8_t tl = 0;
            const size_t m = rf_rd14a_unframe_ignore(s_rxbits, rx.nbits, s_tmp, sizeof s_tmp, &tl);
            if (tl != 0u || m < 2u || m > sizeof s_tmp || !iso14a_check_crc(s_tmp, m)) {
                st = RF_CRCERR;
            }
        }
    } else if (ignore) {
        need = rf_rd14a_unframe_ignore(s_rxbits, rx.nbits, j->rx, j->rx_max, &lb);
        n = need;
    } else {
        size_t nbytes = 0, extra = 0;
        st = iso14a_unframe(s_rxbits, rx.nbits, s_tmp, sizeof s_tmp, &nbytes, &extra);
        if (st == RF_PARAM) {
            return RF_OVERFLOW;
        }
        n = nbytes + (extra ? 1u : 0u);
        lb = (uint8_t)extra;
        need = n;
        memcpy(j->rx, s_tmp, n < j->rx_max ? n : j->rx_max);
    }
    if (need > j->rx_max) {
        o->rx_len = j->rx_max;
        o->rx_bytes = j->rx_max;
        o->rx_last_bits = 0u;
        return RF_OVERFLOW;
    }
    if (st == RF_OK && rxc && !raw && (lb != 0u || n < 2u || !iso14a_check_crc(j->rx, n))) {
        st = RF_CRCERR;
    }
    if (st == RF_OK || st == RF_CRCERR) {
        o->rx_len = (uint16_t)n;
        o->rx_bytes = (uint16_t)need;   /* raw: ceil(nbits / 8); else need == n */
        o->rx_last_bits = lb;
    }
    return st;
}

/* ---- 14B ---- */

static uint8_t s_wire[ISO14B_WIRE_MAX];

static rf_status_t xfer_14b(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    const bool txc = (j->flags & RF_XF_TX_CRC) != 0u;
    const uint32_t n = (uint32_t)j->tx_len + (txc ? 2u : 0u);
    if (j->tx_len == 0u || n > ISO14B_WIRE_MAX) {
        return RF_PARAM;
    }
    if (!profile_ready(RF_RD_14B)) return RF_TIMEOUT;
    memcpy(s_wire, j->tx, j->tx_len);
    if (txc) {
        iso14b_crc_append(s_wire, j->tx_len);
    }
    const uint8_t egt = j->egt > 6u ? 6u : j->egt;
    const iso14b_pcd_tx_t cfg = { .sof_low_q = 0u, .sof_high_q = 0u, .egt_q = (uint8_t)(4u * egt), .eof_q = 0u };
    uint32_t wait = j->wait_nfc;
    if (wait == 0u) {
        const uint32_t f = j->fwi > 14u ? 14u : j->fwi;
        wait = 4096u << f;
        if (wait > RF_ENGINE_MAX_XFER_NFC) {
            wait = RF_ENGINE_MAX_XFER_NFC;   /* O-18: min(FWT, the engine cap) */
        }
    }
    uint32_t rl = 0;
    uint8_t dummy;
    rf_status_t st = iso14b_rf_xfer_ex(NULL, s_wire, n, wait, j->rx != NULL ? j->rx : &dummy, j->rx_max, &rl, &cfg);
    if (st == RF_OVERFLOW) {
        o->rx_len = (uint16_t)rl;
        return st;
    }
    if (st != RF_OK) {
        return st;
    }
    if ((j->flags & RF_XF_RX_CRC) && (rl < 2u || !iso14b_crc_ok(j->rx, rl))) {
        st = RF_CRCERR;
    }
    o->rx_len = (uint16_t)rl;
    return st;
}

/* ---- FeliCa ---- */

static uint8_t s_pkt[FELICA_PKT_MAX];

static rf_status_t xfer_felica(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    const bool txc = (j->flags & RF_XF_TX_CRC) != 0u;
    uint32_t len = j->tx_len;
    if (!txc && len >= 4u && j->tx[0] == len - 2u) {
        const uint16_t c = felica_crc(j->tx, len - 2u);
        if (j->tx[len - 2u] == (uint8_t)(c >> 8) && j->tx[len - 1u] == (uint8_t)c) {
            len -= 2u;   /* the host's own CRC: the transport adds it */
        }
    }
    if (len < 2u || len > FELICA_PKT_MAX || j->tx[0] != len) {
        return RF_PARAM;
    }
    if (!profile_ready(j->proto)) return RF_TIMEOUT;
    memcpy(s_pkt, j->tx, len);
    felica_pcd_req_t rq = { .pkt = s_pkt, .rate424 = j->proto == RF_RD_FELICA424 };
    if (s_pkt[1] == 0x00u) {   /* Polling: TSN window of the slot (only with TxCrcEn bit2, §3.8) */
        const uint32_t slot = txc ? (j->slot > 15u ? 15u : j->slot) : 0u;
        rq.rx_open_nfc = FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC;
        rq.rx_window_nfc = FELICA_RD_EARLY_NFC + FELICA_SLOT_NFC * (slot + 1u) + FELICA_RD_TAIL_NFC;
        rq.polling = 1u;
    } else {
        rq.rx_open_nfc = FELICA_RD_MIN_TURN_NFC;
        rq.rx_window_nfc = (j->wait_nfc != 0u ? j->wait_nfc : RF_RD_FEL_WAIT_NFC) +
                           (rq.rate424 ? FELICA_PCD_MAX_FRAME_NFC / 2u : FELICA_PCD_MAX_FRAME_NFC);
    }
    felica_pcd_resp_t *const resp = rf_arena.fel.poll_resp;   /* per-transfer scratch of the FEL member */
    uint32_t nf = 0;
    rf_status_t st = felica_rf_xfer(NULL, &rq, resp, FELICA_PCD_MAX_SLOTS, &nf);
    if (st != RF_OK) {
        return st;
    }
    const felica_pcd_resp_t *r = NULL;
    for (uint32_t i = 0; i < nf && r == NULL; i++) {
        if (resp[i].st == RF_OK && resp[i].len >= 1u) {
            r = &resp[i];
        }
    }
    if (r == NULL) {
        return nf != 0u ? resp[0].st : RF_NORESP;
    }
    /* answer bytes: [B2 4D] LEN..data CRC(2, big-endian) */
    const uint16_t c = felica_crc(r->pkt, r->len);
    const uint32_t pre = txc ? 0u : 2u;
    const uint32_t total = pre + r->len + 2u;
    uint32_t k = 0;
    const uint8_t head[2] = { 0xB2u, 0x4Du };
    for (uint32_t i = 0; i < total; i++) {
        uint8_t b;
        if (i < pre) {
            b = head[i];
        } else if (i < pre + r->len) {
            b = r->pkt[i - pre];
        } else {
            b = (i == pre + r->len) ? (uint8_t)(c >> 8) : (uint8_t)c;
        }
        if (k < j->rx_max) {
            j->rx[k++] = b;
        }
    }
    o->rx_len = (uint16_t)total;   /* the full answer (nfcstatus truncates to the data port, BITERR) */
    o->sync_ok = txc ? 1u : 0u;
    return RF_OK;
}

/* ---- 15693 ---- */

#if RD_15693
static uint8_t s_wire15[ISO15693_WIRE_MAX];

static bool write_alike(uint8_t cmd)
{
    return cmd == 0x21u || cmd == 0x22u || cmd == 0x24u || (cmd >= 0x27u && cmd <= 0x2Au);
}

static rf_status_t xfer_15693(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    const bool txc = (j->flags & RF_XF_TX_CRC) != 0u;
    uint32_t n = 0;
    uint32_t wait = ISO15693_WAIT_T1;
    if ((j->flags & RF_XF_EOF_ONLY) == 0u) {
        n = (uint32_t)j->tx_len + (txc ? 2u : 0u);
        if (j->tx_len == 0u || n > ISO15693_WIRE_MAX) {
            return RF_PARAM;
        }
        memcpy(s_wire15, j->tx, j->tx_len);
        if (txc) {
            iso14b_crc_append(s_wire15, j->tx_len);   /* ISO/IEC 13239 CRC = CRC_B (iso15693_frame.h) */
        }
        if (j->tx_len >= 2u && write_alike(j->tx[1])) {
            wait = ISO15693_WAIT_WRITE;
        }
    }
    if (!profile_ready((rf_rd_proto_t)j->proto)) return RF_TIMEOUT;
    if (j->wait_nfc > ISO15693_T1_MAX_NFC) {
        wait = ISO15693_WAIT_WRITE;
    }
    uint32_t rl = 0;
    uint8_t dummy;
    rf_status_t st = iso15693_rf_xfer(NULL, n ? s_wire15 : NULL, n, wait, j->rx != NULL ? j->rx : &dummy,
                                      j->rx != NULL ? j->rx_max : 0u, &rl);
    if (st == RF_OVERFLOW) {
        o->rx_len = (uint16_t)rl;
        return st;
    }
    if (st != RF_OK) {
        return st;
    }
    if ((j->flags & RF_XF_RX_CRC) && rl != 0u && (rl < 3u || !iso14b_crc_ok(j->rx, rl))) {
        st = RF_CRCERR;
    }
    o->rx_len = (uint16_t)rl;
    return st;
}
#endif

/* Shared evidence rule for automatic tuning and host single-slot
 * discovery. A short error frame can have a perfectly valid CRC. */
static bool inventory_reply(const uint8_t *rx, uint32_t n)
{
    return n == 12u && !(rx[0] & ISO15693_RSP_ERROR) && rx[9] == ISO15693_UID_MSB;
}

#if !RF2040_CARRIER_V1_0_0
/* ---- search probe frames (contract R2): the low-level reader paths, never the job path (no poll hooks) ---- */

/* One REQA / WUPA: RF_OK for a well-formed ATQA (18 framed bits, parity correct), RF_COLLISION only for a
 * complete 18-bit ATQA with collided bits, RF_FRAMEERR for a shorter one. */
static rf_status_t a_request(bool wupa)
{
    const uint8_t cmd = wupa ? 0x52u : 0x26u;
    const size_t nb = rf_rd14a_frame(&cmd, 1u, 7u, false, true, s_txbits, RD14A_BITS);
    const iso14a_pcd_tx_t tx = {
        .bits = s_txbits, .nbits = (uint32_t)nb, .fdt_n = ISO14A_PCD_FDT_N,
        .rx_wait_nfc = 0u, .rx_max_bits = 18u,   /* as iso14a_pcd_request: the ATQA's FDT is fixed */
    };
    iso14a_pcd_rx_t rx = { .bits = s_rxbits, .max_bits = RD14A_BITS, .nbits = 0u, .coll_bit = -1 };
    const rf_status_t st = iso14a_reader_xfer(NULL, &tx, &rx);
    if (st != RF_OK && st != RF_COLLISION) return st;
    if (rx.nbits == 0u) return RF_NORESP;
    if (rx.nbits != 18u) return RF_FRAMEERR;
    if (st == RF_COLLISION) return rx.coll_bit >= 0 && rx.coll_bit < 18 ? st : RF_FRAMEERR;
    uint8_t atqa[2];
    size_t n = 0, extra = 0;
    return iso14a_unframe(s_rxbits, 18u, atqa, sizeof atqa, &n, &extra);
}

/* A: REQA (or the activation's WUPA); a hit is a well-formed ATQA. A silent first request gets a second at the
 * same step: a card that answered unheard before is READY, ignores (resets on) the first REQA and answers the
 * second. Two cards with different ATQAs collide at every duty of the window, and the activation resolves
 * them: a complete collided ATQA is a hit once a second request pair confirms it (noise does not repeat). */
static rf_status_t a_pair(bool wupa)
{
    const rf_status_t st = a_request(wupa);
    return st == RF_NORESP ? a_request(wupa) : st;
}

static probe_t probe_a(bool wupa)
{
    rf_status_t st = a_pair(wupa);
    if (st == RF_COLLISION) {
        st = a_pair(wupa);
        if (st == RF_COLLISION) st = RF_OK;
    }
    return st == RF_OK ? PROBE_HIT : PROBE_MISS;
}

/* After an A search: one 1-byte standard frame 0x50 with parity and no CRC (a truncated HLTA). ISO/IEC
 * 14443-3 sends READY (READY*) to IDLE (HALT) on a transmission error and IDLE / HALT ignore it
 * (tests/host/test_iso14a_picc.c checks the repo's PICC model). No answer is expected. */
static void probe_a_reset(void)
{
    static const uint8_t hlta = 0x50u;
    const size_t nb = rf_rd14a_frame(&hlta, 1u, 0u, false, true, s_txbits, RD14A_BITS);
    const iso14a_pcd_tx_t tx = {
        .bits = s_txbits, .nbits = (uint32_t)nb, .fdt_n = ISO14A_PCD_FDT_N, .rx_wait_nfc = 0u, .rx_max_bits = 0u,
    };
    iso14a_pcd_rx_t rx = { .bits = s_rxbits, .max_bits = RD14A_BITS, .nbits = 0u, .coll_bit = -1 };
    (void)iso14a_reader_xfer(NULL, &tx, &rx);
}

/* F: SENSF_REQ 00 FFFF 00 00 (one slot); a hit is a frame that passed the transport's CRC / decode with
 * LEN 18 (RC 0: no request data) and response code 01, as poll_reply checks the host's Polling. */
static bool probe_f(void)
{
    static const uint8_t sensf[6] = { 6u, 0x00u, 0xFFu, 0xFFu, 0x00u, 0x00u };
    memcpy(s_pkt, sensf, sizeof sensf);
    const felica_pcd_req_t rq = {
        .pkt = s_pkt,
        .rx_open_nfc = FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC,
        .rx_window_nfc = FELICA_RD_EARLY_NFC + FELICA_SLOT_NFC + FELICA_RD_TAIL_NFC,
        .polling = 1u,
        .rate424 = s_active == RF_RD_FELICA424,
    };
    felica_pcd_resp_t *const resp = rf_arena.fel.poll_resp;
    uint32_t nf = 0;
    if (felica_rf_xfer(NULL, &rq, resp, FELICA_PCD_MAX_SLOTS, &nf) != RF_OK) return false;
    for (uint32_t k = 0; k < nf; k++) {
        if (resp[k].st == RF_OK && resp[k].len == 18u && resp[k].pkt[0] == 18u && resp[k].pkt[1] == 0x01u) return true;
    }
    return false;
}

#if RD_15693
/* V: one unaddressed single-slot Inventory (26 01 00 + CRC) at the build's ASK depth; a hit is an answer with
 * a valid inventory layout and CRC. A collision is reported separately. */
static probe_t probe_v(void)
{
    static const uint8_t inv[3] = { ISO15693_REQ_DATA_RATE | ISO15693_REQ_INVENTORY | ISO15693_REQ_NB_SLOTS_1,
                                    ISO15693_CMD_INVENTORY, 0u };
    uint8_t rx[16];
    memcpy(s_wire15, inv, sizeof inv);
    iso14b_crc_append(s_wire15, sizeof inv);
    uint32_t rl = 0;
    const rf_status_t st = iso15693_rf_xfer(NULL, s_wire15, sizeof inv + 2u, ISO15693_WAIT_T1, rx, sizeof rx, &rl);
    if (st == RF_COLLISION) return PROBE_COLL;
    return st == RF_OK && inventory_reply(rx, rl) && iso14b_crc_ok(rx, rl) ? PROBE_HIT : PROBE_MISS;
}
#endif

static probe_t probe(unsigned i, bool wupa)
{
    if (i == TAP_A) return probe_a(wupa);
    if (i == TAP_F) return probe_f() ? PROBE_HIT : PROBE_MISS;
#if RD_15693
    if (i == TAP_V) return probe_v();
#endif
    return PROBE_MISS;
}

#endif /* !RF2040_CARRIER_V1_0_0 */

/* ---- the job ---- */

/* Deliberately narrow: standard REQA/WUPA, Polling and single-slot inventory
 * with no mask. Never infer a poll from an opcode inside a raw frame. */
static bool discovery(const rf_xfer_job_t *j)
{
    if (j->proto == RF_RD_14A) {
        return j->flags == 0u && j->tx_len == 1u && j->tx_last_bits == 7u &&
               (j->tx[0] == 0x26u || j->tx[0] == 0x52u) && j->rx_max >= 2u;
    }
    if (j->flags != (RF_XF_TX_CRC | RF_XF_RX_CRC)) return false;
    if (rf_rd_is_felica(j->proto)) {
        /* POL_RES with CRC needs two more bytes when requesting extra data. */
        return j->tx_len == 6u && j->tx[0] == 6u && j->tx[1] == 0u &&
               j->rx_max >= (j->tx[4] ? 22u : 20u);
    }
    return (j->proto == RF_RD_15693_ASK100 || j->proto == RF_RD_15693_ASK10) &&
           j->tx_len == 3u && j->tx[0] == (ISO15693_REQ_DATA_RATE | ISO15693_REQ_INVENTORY | ISO15693_REQ_NB_SLOTS_1) &&
           j->tx[1] == ISO15693_CMD_INVENTORY && j->tx[2] == 0u && j->rx_max >= 12u;
}

/* Validate evidence for the cache without altering the raw host reply. */
static bool poll_reply(const rf_xfer_job_t *j, const rf_xfer_out_t *o)
{
    if (o->rx_last_bits != 0u) return false;
    if (j->proto == RF_RD_14A) return o->rx_len == 2u;
    if (rf_rd_is_felica(j->proto)) {
        return (o->rx_len == 20u || o->rx_len == 22u) && j->rx[0] + 2u == o->rx_len && j->rx[1] == 1u;
    }
    return inventory_reply(j->rx, o->rx_len);
}

rf_status_t rf_reader_xfer(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    if (o == NULL) {
        return RF_PARAM;
    }
    memset(o, 0, sizeof *o);
    rf_status_t st = RF_PARAM;
    if (j != NULL && j->tx_len <= 256u && !(j->tx == NULL && j->tx_len != 0u) && !(j->rx == NULL && j->rx_max != 0u)) {
        const bool poll = discovery(j);
        if (poll) {
            if (!poll_begin((rf_rd_proto_t)j->proto, j->proto == RF_RD_14A && j->tx[0] == 0x52u)) {
                o->st = RF_TIMEOUT;
                return o->st;
            }
        } else if (tap_active((rf_rd_proto_t)j->proto)) {
            tap_exchange(s_active);
        }
        switch (j->proto) {
        case RF_RD_14A: st = xfer_14a(j, o); break;
        case RF_RD_14B: st = xfer_14b(j, o); break;
        case RF_RD_FELICA212:
        case RF_RD_FELICA424: st = xfer_felica(j, o); break;
#if RD_15693
        case RF_RD_15693_ASK100:
        case RF_RD_15693_ASK10: st = xfer_15693(j, o); break;
#endif
        default: break;
        }
        /* Only classify the discovery for threshold search. Leave st, payload
         * and reported length untouched. F/V capture loss delivers no bytes.
         * V decoder truncation reports rx_max bytes, F reports the full
         * length beyond rx_max. Neither is evidence against the threshold. */
        if (poll && o->rx_len <= j->rx_max) {
            const bool capture_lost = st == RF_OVERFLOW && o->rx_len == 0u &&
                (rf_rd_is_felica(j->proto) || j->proto == RF_RD_15693_ASK100 || j->proto == RF_RD_15693_ASK10);
            const bool malformed = st == RF_OK && !poll_reply(j, o);
            rf_reader_poll_end((rf_rd_proto_t)j->proto, capture_lost || malformed ? RF_FRAMEERR : st);
        }
    }
    if (st != RF_OK && st != RF_CRCERR && st != RF_OVERFLOW && st != RF_COLLISION) {
        o->rx_len = 0u;
        o->rx_last_bits = 0u;
        o->sync_ok = 0u;
    }
    const bool raw14a = j != NULL && j->proto == RF_RD_14A && (j->flags & RF_XF_RX_RAW_PAR) != 0u;
    if (!raw14a || o->rx_len == 0u) {
        o->rx_bytes = o->rx_len;   /* rf_reader.h: rx_bytes differs from rx_len only for a 14A raw answer */
    }
    o->st = st;
    return st;
}

rf_status_t rf_reader_xfer_pn532(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    const rf_status_t st = rf_reader_xfer(j, o);
    if (j == NULL || o == NULL) {
        return st;
    }
    if (j->proto == RF_RD_14A && (j->flags & RF_XF_RX_RAW_PAR) != 0u) {
        o->rx_len = o->rx_bytes;
    } else if (st == RF_OK && (j->flags & RF_XF_RX_CRC) != 0u && o->rx_len >= 2u) {
        o->rx_len = (uint16_t)(o->rx_len - 2u);
    }
    return st;
}
