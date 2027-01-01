// SPDX-License-Identifier: MIT
/* NFCStatus mapping (docs/m3-design.md §5.5, §5.6, §5.9). Pure; see nfcstatus.h for the table and the
 * receive-length convention. Behaviour facts from S11 I2C_Function.c (MIT, (c) 2026 MCUer);
 * no S11 code is reproduced. */
#include "nfcstatus.h"

uint32_t nfc_window_14a(uint16_t fwi, bool tx_crc, uint32_t tx_nfc)
{
    uint32_t w = tx_crc ? ((uint32_t)fwi + 9u) * 128u : 18u * 128u;
    uint32_t cap = tx_nfc >= NFC_ENGINE_CAP_NFC ? 0u : NFC_ENGINE_CAP_NFC - tx_nfc;
    return w < cap ? w : cap;
}

uint32_t nfc_window_14b(uint16_t fwi)
{
    uint32_t f = fwi > NFC_14B_FWI_MAX ? NFC_14B_FWI_MAX : fwi;
    uint32_t w = 4096u << f;
    return w < NFC_14B_CAP_NFC ? w : NFC_14B_CAP_NFC;
}

bool nfc_proto_built(uint8_t proto)
{
    if (proto == RF_RD_14A || proto == RF_RD_14B || rf_rd_is_felica(proto)) return true;
#if defined(RF2040_HAVE_ISO15693) && RF2040_HAVE_ISO15693
    if (proto == RF_RD_15693_ASK100 || proto == RF_RD_15693_ASK10) return true;
#endif
    return false;
}

uint8_t nfc_xfer_flags(uint8_t proto, uint16_t txcrcen, uint16_t rxcrcen, uint8_t thru)
{
    bool th = (thru & 1u) != 0u;
    uint8_t f = th ? RF_XF_THRU : 0u;
    bool tx = false;
    if (proto == RF_RD_14A) {
        tx = (txcrcen & 0x0001u) != 0u;
        if (tx && (rxcrcen & 0x0001u) != 0u && !th) f |= RF_XF_RX_CRC;
        if (tx && (rxcrcen & 0xFF00u) != 0u) f |= RF_XF_RX_RAW_PAR;
    } else if (proto == RF_RD_14B) {
        tx = (txcrcen & 0x0002u) != 0u;
        if (tx && !th) f |= RF_XF_RX_CRC;
    } else if (rf_rd_is_felica(proto)) {
        tx = (txcrcen & 0x0004u) != 0u;
        if (tx && !th) f |= RF_XF_RX_CRC;
    } else if (proto == RF_RD_15693_ASK100 || proto == RF_RD_15693_ASK10) {
        tx = (txcrcen & 0x0008u) != 0u;
        if (tx && !th) f |= RF_XF_RX_CRC;
        if (!tx && (txcrcen & 0x0100u) != 0u) f |= RF_XF_EOF_ONLY;
    }
    if (tx) f |= RF_XF_TX_CRC;
    return f;
}

uint8_t nfc_xfer_slot(uint8_t proto, uint16_t txcrcen, uint8_t slot)
{
    if (!rf_rd_is_felica(proto) || (txcrcen & 0x0004u) == 0u) return 0u;
    return slot > 7u ? 7u : slot;
}

/* RxLen of m data bytes in the data port: 9 bits per byte when the parity is delivered as data. */
static uint32_t port_len(uint8_t flags, uint32_t m)
{
    return (flags & RF_XF_RX_RAW_PAR) ? (9u * m + 7u) / 8u : m;
}

static uint16_t put_len(uint16_t *rx_len, uint32_t v)
{
    if (rx_len) *rx_len = (uint16_t)v;
    return 0u;
}

uint16_t nfcstatus_from_xfer(uint8_t proto, uint8_t flags, rf_status_t st, uint16_t n, bool sync_ok,
                             uint16_t *rx_len)
{
    bool fam = proto == RF_RD_14A || proto == RF_RD_14B || rf_rd_is_felica(proto) ||
               proto == RF_RD_15693_ASK100 || proto == RF_RD_15693_ASK10;
    if (st == RF_PARAM || !fam) {
        put_len(rx_len, 0u);
        return RM_ST_PARAM;
    }
    bool txc = (flags & RF_XF_TX_CRC) != 0u;
    bool rxc = (flags & RF_XF_RX_CRC) != 0u;
    /* "an answer": data arrived (a CRC mismatch still delivers the bytes) */
    bool answer = (st == RF_OK || st == RF_CRCERR) && n > 0u;
    if (!answer) {
        put_len(rx_len, 0u);
        /* every failure: 14A TX-CRC path NORESP (S11 :491 assignment bug, G-12), else TIMEOUT */
        return (proto == RF_RD_14A && txc) ? RM_ST_NORESP : RM_ST_TIMEOUT;
    }
    if (port_len(flags, n) > RM_NFC_DATA_MAX) {      /* truncated to the data port */
        put_len(rx_len, RM_NFC_DATA_MAX);
        return RM_ST_BITERR;
    }
    if (!txc) {                                      /* TX CRC off: raw, no checks */
        put_len(rx_len, n);
        return RM_ST_DONE;
    }
    if (rf_rd_is_felica(proto) && !sync_ok) {      /* sync != B2 4D (S11 :612-616, G-15) */
        put_len(rx_len, n);
        return RM_ST_BITERR;
    }
    if (!rxc) {                                      /* CRC unchecked (14A without RxCrcEn bit0, Thru) */
        put_len(rx_len, port_len(flags, n));
        return RM_ST_DONE;
    }
    if (st == RF_CRCERR || n < 2u) {
        put_len(rx_len, port_len(flags, n));
        return RM_ST_CRCERR;
    }
    put_len(rx_len, port_len(flags, (uint32_t)n - 2u));
    return RM_ST_DONE;
}

uint16_t nfcstatus_from_job(const rf_xfer_job_t *j, const rf_xfer_out_t *o, uint16_t *rx_len)
{
    if (j->proto == RF_RD_14A && (j->flags & RF_XF_TX_CRC) == 0u && j->tx_len == 1u &&
        o->st != RF_PARAM) {
        /* REQA/WUPA path: only a 2-byte ATQA counts (S11 :504-519) */
        if (o->st == RF_OK && o->rx_len == 2u) {
            put_len(rx_len, 2u);
            return RM_ST_DONE;
        }
        put_len(rx_len, 0u);
        return RM_ST_TIMEOUT;
    }
    return nfcstatus_from_xfer(j->proto, j->flags, o->st, o->rx_len, o->sync_ok != 0u, rx_len);
}

uint16_t nfcstatus_from_mf1(uint8_t cmd, rf_status_t st, uint16_t n, uint16_t *rx_len)
{
    put_len(rx_len, 0u);
    bool ok = st == RF_OK;
    bool no_answer = st == RF_NORESP || st == RF_TIMEOUT || st == RF_FIELD_OFF;
    if (cmd == 0x26u || cmd == 0x52u) {
        if (ok) { put_len(rx_len, n); return RM_ST_DONE; }
        return RM_ST_TIMEOUT;
    }
    if (cmd == 0x60u || cmd == 0x61u) {
        if (ok) return RM_ST_AUTHOK;
        return st == RF_FIELD_OFF ? RM_ST_TIMEOUT : RM_ST_AUTHERR;
    }
    if (cmd == 0x30u) {
        if (ok) { put_len(rx_len, n); return RM_ST_DONE; }
        return no_answer ? RM_ST_TIMEOUT : RM_ST_BITERR;
    }
    if (cmd == 0xA0u || cmd == 0xC0u || cmd == 0xC1u || cmd == 0xC2u || cmd == 0xB0u) {
        if (ok) return RM_ST_WRITEOK;
        return st == RF_FIELD_OFF ? RM_ST_TIMEOUT : RM_ST_WRITEERR;
    }
    if (cmd == 0x50u) return st == RF_FIELD_OFF ? RM_ST_TIMEOUT : RM_ST_DONE;   /* §5.9: field on (M3-S3 review) */
    return RM_ST_NOTEXEC;
}
