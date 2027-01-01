// SPDX-License-Identifier: MIT
/* Host test of the NFCStatus mapping (docs/m3-design.md §5.5, §5.6, §5.9, §12.1 test_nfcstatus) against
 * src/host/nfcstatus.[ch]:
 *  - flag values (X_RegPara.h:80-93, REGLIST §2.9, rf2040 0x0040);
 *  - job flags from TxCrcEn / RxCrcEn (incl. bits 8-15 -> RF_XF_RX_RAW_PAR) / Thru for all four
 *    protocols; 15693 bit3-over-bit8 precedence; FeliCa slot only in the CRC path; EGT clamp;
 *  - every §5.5 row for 14A / 14B / FeliCa / 15693 x TX CRC on/off x RX CRC x Thru x every
 *    rf_status_t: 14A+CRC failures -> NORESP RxLen 0, 14A no-CRC failures -> TIMEOUT, no 14A BITERR
 *    (only the 256 B truncation), CRC strip, CRCERR, FeliCa sync BITERR, RF_PARAM / unbuilt profile
 *    -> 0x4040, the 1-byte REQA rule, RAW_PAR RxLen = ceil(9n/8);
 *  - the 14A window (FWI + 9) * 128/fc and its clamp (engine cap minus TX), the fixed no-CRC
 *    window, the 14B exponential window and its O-18 cap;
 *  - the MF1 reader result column (§5.9).
 * Pure: links src/host/nfcstatus.c (run.sh M3_PURE). */
#include <stdio.h>
#include <string.h>

#include "nfcstatus.h"
#include "rf_ratio.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static const rf_status_t k_fail[] = { RF_NORESP, RF_TIMEOUT, RF_FIELD_OFF, RF_PARITYERR, RF_FRAMEERR,
                                      RF_COLLISION, RF_OVERFLOW, RF_AUTHERR, RF_NAK };
#define N_FAIL (sizeof k_fail / sizeof k_fail[0])
static const uint8_t k_proto[] = { RF_RD_14A, RF_RD_14B, RF_RD_FELICA212, RF_RD_FELICA424, RF_RD_15693_ASK100, RF_RD_15693_ASK10 };

static void test_flags_values(void)
{
    CHECK(RM_ST_DONE == 0x0001u && RM_ST_NORESP == 0x0002u && RM_ST_PN532_DONE == 0x0080u, "low flags");
    CHECK(RM_ST_WRITEERR == 0x0100u && RM_ST_WRITEOK == 0x0200u && RM_ST_AUTHERR == 0x0400u &&
          RM_ST_AUTHOK == 0x0800u, "mf1 flags");
    CHECK(RM_ST_BITERR == 0x1000u && RM_ST_CRCERR == 0x2000u && RM_ST_TIMEOUT == 0x4000u &&
          RM_ST_BUSY == 0x8000u, "high flags");
    CHECK(RM_ST_NOTEXEC == 0x0040u && RM_ST_UNSUPPORTED == 0x0041u && RM_ST_PARAM == 0x4040u, "rf2040 ext");
}

static void test_job_flags(void)
{
    /* 14A */
    CHECK(nfc_xfer_flags(RF_RD_14A, 0, 0, 0) == 0u, "14A off");
    CHECK(nfc_xfer_flags(RF_RD_14A, 1, 0, 0) == RF_XF_TX_CRC, "14A tx only");
    CHECK(nfc_xfer_flags(RF_RD_14A, 1, 1, 0) == (RF_XF_TX_CRC | RF_XF_RX_CRC), "14A tx+rx");
    CHECK(nfc_xfer_flags(RF_RD_14A, 0, 1, 0) == 0u, "14A rx bit without tx: no strip (S11 :470 inside tx path)");
    CHECK(nfc_xfer_flags(RF_RD_14A, 1, 1, 1) == (RF_XF_TX_CRC | RF_XF_THRU), "14A thru suppresses rx crc");
    for (unsigned hi = 1; hi < 256; hi++) {
        uint16_t rx = (uint16_t)(hi << 8);
        CHECK(nfc_xfer_flags(RF_RD_14A, 1, rx, 0) == (RF_XF_TX_CRC | RF_XF_RX_RAW_PAR), "raw par hi %02X", hi);
        CHECK(nfc_xfer_flags(RF_RD_14A, 1, (uint16_t)(rx | 1u), 0) ==
              (RF_XF_TX_CRC | RF_XF_RX_CRC | RF_XF_RX_RAW_PAR), "raw par + crc hi %02X", hi);
        CHECK(nfc_xfer_flags(RF_RD_14A, 0, rx, 0) == 0u, "raw par only in the TX CRC path hi %02X", hi);
    }
    CHECK(nfc_xfer_flags(RF_RD_14A, 0x000E, 0x000E, 0) == 0u, "14A ignores other protocols' bits");
    /* 14B, FeliCa: own bit; rx crc follows tx unless thru */
    CHECK(nfc_xfer_flags(RF_RD_14B, 2, 0, 0) == (RF_XF_TX_CRC | RF_XF_RX_CRC), "14B");
    CHECK(nfc_xfer_flags(RF_RD_14B, 0xFFFD, 0xFFFF, 0) == 0u, "14B other bits");
    CHECK(nfc_xfer_flags(RF_RD_14B, 2, 0, 1) == (RF_XF_TX_CRC | RF_XF_THRU), "14B thru");
    CHECK(nfc_xfer_flags(RF_RD_FELICA212, 4, 0, 0) == (RF_XF_TX_CRC | RF_XF_RX_CRC), "FeliCa");
    CHECK(nfc_xfer_flags(RF_RD_FELICA212, 0xFFFB, 0, 0) == 0u, "FeliCa other bits");
    /* 15693: bit3 over bit8 */
    for (unsigned k = 0; k < 2; k++) {
        uint8_t p = k ? RF_RD_15693_ASK10 : RF_RD_15693_ASK100;
        CHECK(nfc_xfer_flags(p, 0x0008, 0, 0) == (RF_XF_TX_CRC | RF_XF_RX_CRC), "15693 crc");
        CHECK(nfc_xfer_flags(p, 0x0100, 0, 0) == RF_XF_EOF_ONLY, "15693 eof only");
        CHECK(nfc_xfer_flags(p, 0x0108, 0, 0) == (RF_XF_TX_CRC | RF_XF_RX_CRC), "15693 bit3 wins over bit8");
        CHECK(nfc_xfer_flags(p, 0x0108, 0, 1) == (RF_XF_TX_CRC | RF_XF_THRU), "15693 thru");
        CHECK(nfc_xfer_flags(p, 0x0100, 0, 1) == (RF_XF_EOF_ONLY | RF_XF_THRU), "15693 eof + thru");
    }
    CHECK(nfc_xfer_flags(0x02, 0xFFFF, 0xFFFF, 1) == RF_XF_THRU, "unbuilt profile: thru only");
    CHECK(nfc_xfer_flags(RF_RD_14A, 1, 1, 2) == (RF_XF_TX_CRC | RF_XF_RX_CRC), "thru: bit0 only");
    /* slot */
    for (unsigned s = 0; s < 256; s++) {
        uint8_t want = s > 7 ? 7 : (uint8_t)s;
        CHECK(nfc_xfer_slot(RF_RD_FELICA212, 4, (uint8_t)s) == want, "slot crc path %u", s);
        CHECK(nfc_xfer_slot(RF_RD_FELICA212, 0xFFFB, (uint8_t)s) == 0u, "slot 0 without bit2 %u", s);
        CHECK(nfc_xfer_slot(RF_RD_14A, 0xFFFF, (uint8_t)s) == 0u, "slot other proto %u", s);
        CHECK(nfc_xfer_egt((uint8_t)s) == (s > 6 ? 6u : s), "egt %u", s);
    }
    /* built profiles */
    for (unsigned p = 0; p < 256; p++) {
        bool want = p == 0x01 || p == 0x05 || p == 0x09 || p == 0x0A;
#if defined(RF2040_HAVE_ISO15693) && RF2040_HAVE_ISO15693
        want = want || p == 0x0B || p == 0x0C;
#endif
        CHECK(nfc_proto_built((uint8_t)p) == want, "built %02X", p);
    }
}

static uint16_t map(uint8_t proto, uint8_t flags, rf_status_t st, uint16_t n, bool sync, uint16_t *rl)
{
    *rl = 0xBEEF;
    return nfcstatus_from_xfer(proto, flags, st, n, sync, rl);
}

static void test_table(void)
{
    uint16_t rl;
    /* ---- 14A, TxCrcEn bit0 ---- */
    uint8_t f = RF_XF_TX_CRC | RF_XF_RX_CRC;
    CHECK(map(RF_RD_14A, f, RF_OK, 3, 0, &rl) == RM_ST_DONE && rl == 1, "14A SAK+CRC -> DONE 1 (%u)", rl);
    CHECK(map(RF_RD_14A, f, RF_OK, 18, 0, &rl) == RM_ST_DONE && rl == 16, "14A read -> 16");
    CHECK(map(RF_RD_14A, f, RF_CRCERR, 18, 0, &rl) == RM_ST_CRCERR && rl == 18, "14A crc bad -> CRCERR n");
    CHECK(map(RF_RD_14A, f, RF_OK, 1, 0, &rl) == RM_ST_CRCERR && rl == 1, "14A 1 byte cannot hold a CRC");
    CHECK(map(RF_RD_14A, RF_XF_TX_CRC, RF_OK, 18, 0, &rl) == RM_ST_DONE && rl == 18, "14A rx crc off -> n");
    CHECK(map(RF_RD_14A, RF_XF_TX_CRC | RF_XF_THRU, RF_OK, 18, 0, &rl) == RM_ST_DONE && rl == 18, "14A thru");
    CHECK(map(RF_RD_14A, f, RF_OK, 0, 0, &rl) == RM_ST_NORESP && rl == 0, "14A ok but 0 bytes -> NORESP");
    for (unsigned i = 0; i < N_FAIL; i++) {
        CHECK(map(RF_RD_14A, f, k_fail[i], 5, 0, &rl) == RM_ST_NORESP && rl == 0, "14A crc fail %d -> NORESP",
              (int)k_fail[i]);
        CHECK(map(RF_RD_14A, RF_XF_TX_CRC, k_fail[i], 5, 0, &rl) == RM_ST_NORESP && rl == 0, "14A crc(no rx) fail");
        CHECK(map(RF_RD_14A, 0, k_fail[i], 5, 0, &rl) == RM_ST_TIMEOUT && rl == 0, "14A no-crc fail %d -> TIMEOUT",
              (int)k_fail[i]);
    }
    /* RAW_PAR: ceil(9n/8) */
    uint8_t fr = RF_XF_TX_CRC | RF_XF_RX_RAW_PAR;
    for (uint16_t n = 1; n <= 300; n++) {
        uint32_t want = (9u * n + 7u) / 8u;
        uint16_t st = map(RF_RD_14A, fr, RF_OK, n, 0, &rl);
        if (want <= 256) CHECK(st == RM_ST_DONE && rl == want, "raw n=%u rl=%u", n, rl);
        else CHECK(st == RM_ST_BITERR && rl == 256, "raw trunc n=%u", n);
        if (n >= 2 && (9u * n + 7u) / 8u <= 256) {
            uint32_t w2 = (9u * (n - 2u) + 7u) / 8u;
            st = map(RF_RD_14A, (uint8_t)(fr | RF_XF_RX_CRC), RF_OK, n, 0, &rl);
            CHECK(st == RM_ST_DONE && rl == w2, "raw+crc n=%u rl=%u want %u", n, rl, w2);
            st = map(RF_RD_14A, (uint8_t)(fr | RF_XF_RX_CRC), RF_CRCERR, n, 0, &rl);
            CHECK(st == RM_ST_CRCERR && rl == want, "raw+crc bad n=%u", n);
        }
    }
    /* ---- 14A, TxCrcEn off ---- */
    CHECK(map(RF_RD_14A, 0, RF_OK, 5, 0, &rl) == RM_ST_DONE && rl == 5, "14A raw multi-byte");
    CHECK(map(RF_RD_14A, 0, RF_OK, 0, 0, &rl) == RM_ST_TIMEOUT && rl == 0, "14A raw empty");
    /* no 14A BITERR except truncation: exhaustive */
    for (unsigned fl = 0; fl < 64; fl++)
        for (int s = RF_OK; s <= RF_NAK; s++)
            for (uint16_t n = 0; n <= 256; n += 17) {
                uint16_t st = map(RF_RD_14A, (uint8_t)fl, (rf_status_t)s, n, 0, &rl);
                bool raw = (fl & RF_XF_RX_RAW_PAR) != 0u;
                bool trunc = (raw ? (9u * n + 7u) / 8u : n) > 256u;
                if (s != RF_PARAM && !trunc) CHECK(st != RM_ST_BITERR, "14A BITERR fl %u s %d n %u", fl, s, n);
                CHECK((st & RM_ST_BUSY) == 0u, "never BUSY");
                if (st == RM_ST_NORESP || st == RM_ST_TIMEOUT) CHECK(rl == 0, "fail rl 0");
            }
    /* truncation */
    CHECK(map(RF_RD_14A, 0, RF_OK, 257, 0, &rl) == RM_ST_BITERR && rl == 256, "14A trunc");
    CHECK(map(RF_RD_14A, 0, RF_OK, 256, 0, &rl) == RM_ST_DONE && rl == 256, "14A 256 fits");

    /* ---- 14B / FeliCa / 15693 with their TxCrcEn bit ---- */
    for (unsigned k = 1; k < sizeof k_proto; k++) {
        uint8_t p = k_proto[k];
        bool fel = p == RF_RD_FELICA212 || p == RF_RD_FELICA424;
        uint8_t fc = RF_XF_TX_CRC | RF_XF_RX_CRC;
        CHECK(map(p, fc, RF_OK, 12, 1, &rl) == RM_ST_DONE && rl == 10, "p %02X crc ok -> n-2", p);
        CHECK(map(p, fc, RF_CRCERR, 12, 1, &rl) == RM_ST_CRCERR && rl == 12, "p %02X crc bad", p);
        CHECK(map(p, RF_XF_TX_CRC | RF_XF_THRU, RF_OK, 12, 1, &rl) == RM_ST_DONE && rl == 12, "p %02X thru", p);
        if (fel) {
            CHECK(map(p, fc, RF_OK, 12, 0, &rl) == RM_ST_BITERR && rl == 12, "FeliCa sync bad -> BITERR n");
            CHECK(map(p, fc, RF_CRCERR, 12, 0, &rl) == RM_ST_BITERR && rl == 12, "FeliCa sync checked first");
        } else {
            CHECK(map(p, fc, RF_OK, 12, 0, &rl) == RM_ST_DONE && rl == 10, "p %02X sync ignored", p);
        }
        for (unsigned i = 0; i < N_FAIL; i++) {
            CHECK(map(p, fc, k_fail[i], 12, 1, &rl) == RM_ST_TIMEOUT && rl == 0, "p %02X crc fail -> TIMEOUT", p);
            CHECK(map(p, 0, k_fail[i], 12, 1, &rl) == RM_ST_TIMEOUT && rl == 0, "p %02X raw fail -> TIMEOUT", p);
        }
        CHECK(map(p, fc, RF_OK, 0, 1, &rl) == RM_ST_TIMEOUT && rl == 0, "p %02X 0 bytes", p);
        /* TxCrcEn off: raw n (FeliCa incl. sync: no sync check) */
        CHECK(map(p, 0, RF_OK, 14, 0, &rl) == RM_ST_DONE && rl == 14, "p %02X raw", p);
        CHECK(map(p, 0, RF_OK, 300, 0, &rl) == RM_ST_BITERR && rl == 256, "p %02X trunc", p);
        if (!fel)
            CHECK(map(p, RF_XF_EOF_ONLY, RF_OK, 9, 0, &rl) == RM_ST_DONE && rl == 9, "15693 eof-only raw");
        CHECK(map(p, fc, RF_PARAM, 12, 1, &rl) == RM_ST_PARAM && rl == 0, "p %02X param", p);
    }
    CHECK(map(RF_RD_14A, 0, RF_PARAM, 5, 0, &rl) == RM_ST_PARAM && rl == 0, "14A param");
    static const uint8_t unbuilt[] = { 0x00, 0x02, 0x03, 0x04, 0x06, 0x07, 0x08, 0x0D, 0xFF };
    for (unsigned i = 0; i < sizeof unbuilt; i++)
        CHECK(map(unbuilt[i], RF_XF_TX_CRC, RF_OK, 5, 1, &rl) == RM_ST_PARAM && rl == 0, "unbuilt %02X",
              unbuilt[i]);
    CHECK(nfcstatus_from_xfer(RF_RD_14A, 0, RF_OK, 3, false, NULL) == RM_ST_DONE, "NULL rx_len");

    /* ---- the 1-byte REQA/WUPA rule (needs the job) ---- */
    uint8_t req = 0x26;
    rf_xfer_job_t j = { .proto = RF_RD_14A, .flags = 0, .tx_last_bits = 7, .tx_len = 1, .rx_max = 256, .tx = &req };
    rf_xfer_out_t o = { .st = RF_OK, .rx_len = 2 };
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_DONE && rl == 2, "ATQA");
    o.rx_len = 3;
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_TIMEOUT && rl == 0, "1-byte TX, 3 bytes -> TIMEOUT");
    o.rx_len = 1;
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_TIMEOUT && rl == 0, "1-byte TX, 1 byte -> TIMEOUT");
    o.st = RF_NORESP; o.rx_len = 0;
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_TIMEOUT && rl == 0, "REQA no answer");
    o.st = RF_PARAM;
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_PARAM, "REQA param");
    j.tx_len = 2; o.st = RF_OK; o.rx_len = 3;
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_DONE && rl == 3, "2-byte TX, raw");
    j.tx_len = 1; j.flags = RF_XF_TX_CRC | RF_XF_RX_CRC; o.rx_len = 3;
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_DONE && rl == 1, "1-byte TX with CRC: normal path");
    j.proto = RF_RD_FELICA212; j.flags = RF_XF_TX_CRC | RF_XF_RX_CRC; o.rx_len = 18; o.sync_ok = 0;
    CHECK(nfcstatus_from_job(&j, &o, &rl) == RM_ST_BITERR && rl == 18, "job passes sync_ok");
}

static void test_windows(void)
{
    /* 14A TX CRC: (FWI + 9) * 128/fc */
    CHECK(nfc_window_14a(9, true, 0) == 2304u, "FWI 9 -> 2304/fc");
    CHECK(nfc_window_14a(0, true, 0) == 9u * 128u, "FWI 0");
    CHECK(nfc_window_14a(255, true, 0) == 264u * 128u, "FWI 255");
    for (uint32_t fwi = 0; fwi <= 0xFFFFu; fwi += 37) {
        uint32_t want = (fwi + 9u) * 128u;
        if (want > NFC_ENGINE_CAP_NFC) want = NFC_ENGINE_CAP_NFC;
        CHECK(nfc_window_14a((uint16_t)fwi, true, 0) == want, "14A fwi %u", fwi);
    }
    CHECK(nfc_window_14a(0xFFFF, true, 0) == NFC_ENGINE_CAP_NFC, "FWI FFFF -> cap");
    CHECK(nfc_window_14a(0xFFFF, true, 100000) == NFC_ENGINE_CAP_NFC - 100000u, "cap minus TX");
    CHECK(nfc_window_14a(9, true, 677000) == 1000u, "TX eats the cap");
    CHECK(nfc_window_14a(9, true, NFC_ENGINE_CAP_NFC) == 0u, "TX == cap");
    CHECK(nfc_window_14a(9, true, 0xFFFFFFFFu) == 0u, "TX > cap");
    /* no TX CRC: fixed 18 * 128 whatever FWI */
    for (uint32_t fwi = 0; fwi <= 0xFFFFu; fwi += 4099)
        CHECK(nfc_window_14a((uint16_t)fwi, false, 0) == 2304u, "14A raw fixed fwi %u", fwi);
    /* 170 us at FWI 9, ratio-independent: 2304 / 13.56 MHz */
    uint32_t us_x10 = (uint32_t)((uint64_t)nfc_window_14a(9, true, 0) * 10000000ull / RF_FC_HZ);
    CHECK(us_x10 >= 1695 && us_x10 <= 1705, "170 us (%u/10)", us_x10);
    /* 14B: 4096 * 2^FWI / fc, FWI clamp 14, cap O-18 */
    for (uint32_t fwi = 0; fwi < 40; fwi++) {
        uint32_t f = fwi > 14 ? 14 : fwi;
        uint32_t want = 4096u << f;
        if (want > NFC_14B_CAP_NFC) want = NFC_14B_CAP_NFC;
        CHECK(nfc_window_14b((uint16_t)fwi) == want, "14B fwi %u", fwi);
    }
    CHECK(nfc_window_14b(7) == 524288u, "FWI 7 = 38.7 ms fits");
    CHECK(nfc_window_14b(8) == NFC_14B_CAP_NFC, "FWI 8 (77 ms) out of reach (O-18)");
    CHECK(NFC_ENGINE_CAP_NFC == 678000u, "engine cap = RF_ENGINE_MAX_XFER_NFC (rf_engine.h:56)");
}

static void test_mf1(void)
{
    uint16_t rl;
    static const uint8_t act[] = { 0x26, 0x52 };
    for (unsigned i = 0; i < 2; i++) {
        CHECK(nfcstatus_from_mf1(act[i], RF_OK, 7, &rl) == RM_ST_DONE && rl == 7, "activate");
        for (unsigned k = 0; k < N_FAIL; k++)
            CHECK(nfcstatus_from_mf1(act[i], k_fail[k], 0, &rl) == RM_ST_TIMEOUT && rl == 0, "activate fail");
    }
    for (uint8_t c = 0x60; c <= 0x61; c++) {
        CHECK(nfcstatus_from_mf1(c, RF_OK, 0, &rl) == RM_ST_AUTHOK && rl == 0, "auth ok");
        CHECK(nfcstatus_from_mf1(c, RF_AUTHERR, 0, &rl) == RM_ST_AUTHERR, "auth err");
        CHECK(nfcstatus_from_mf1(c, RF_NORESP, 0, &rl) == RM_ST_AUTHERR, "auth no answer");
        CHECK(nfcstatus_from_mf1(c, RF_FIELD_OFF, 0, &rl) == RM_ST_TIMEOUT, "auth field off -> TIMEOUT");
    }
    CHECK(nfcstatus_from_mf1(0x30, RF_OK, 16, &rl) == RM_ST_DONE && rl == 16, "read");
    CHECK(nfcstatus_from_mf1(0x30, RF_NORESP, 0, &rl) == RM_ST_TIMEOUT && rl == 0, "read none");
    CHECK(nfcstatus_from_mf1(0x30, RF_TIMEOUT, 0, &rl) == RM_ST_TIMEOUT, "read timeout");
    CHECK(nfcstatus_from_mf1(0x30, RF_FIELD_OFF, 0, &rl) == RM_ST_TIMEOUT, "read field off");
    CHECK(nfcstatus_from_mf1(0x30, RF_CRCERR, 0, &rl) == RM_ST_BITERR, "read crc");
    CHECK(nfcstatus_from_mf1(0x30, RF_PARITYERR, 0, &rl) == RM_ST_BITERR, "read parity");
    CHECK(nfcstatus_from_mf1(0x30, RF_NAK, 0, &rl) == RM_ST_BITERR, "read nak");
    static const uint8_t wr[] = { 0xA0, 0xC0, 0xC1, 0xC2, 0xB0 };
    for (unsigned i = 0; i < sizeof wr; i++) {
        CHECK(nfcstatus_from_mf1(wr[i], RF_OK, 0, &rl) == RM_ST_WRITEOK && rl == 0, "write ok %02X", wr[i]);
        CHECK(nfcstatus_from_mf1(wr[i], RF_NAK, 0, &rl) == RM_ST_WRITEERR, "write nak %02X", wr[i]);
        CHECK(nfcstatus_from_mf1(wr[i], RF_NORESP, 0, &rl) == RM_ST_WRITEERR, "write failed %02X", wr[i]);
        CHECK(nfcstatus_from_mf1(wr[i], RF_FIELD_OFF, 0, &rl) == RM_ST_TIMEOUT, "write field off %02X", wr[i]);
    }
    CHECK(nfcstatus_from_mf1(0x50, RF_OK, 0, &rl) == RM_ST_DONE, "halt");
    CHECK(nfcstatus_from_mf1(0x50, RF_NORESP, 0, &rl) == RM_ST_DONE, "halt has no answer");
    CHECK(nfcstatus_from_mf1(0x50, RF_FIELD_OFF, 0, &rl) == RM_ST_TIMEOUT && rl == 0, "halt field off -> TIMEOUT");
    for (unsigned c = 0; c < 256; c++) {
        bool known = c == 0x26 || c == 0x52 || c == 0x60 || c == 0x61 || c == 0x30 || c == 0xA0 ||
                     c == 0xC0 || c == 0xC1 || c == 0xC2 || c == 0xB0 || c == 0x50;
        if (!known) CHECK(nfcstatus_from_mf1((uint8_t)c, RF_OK, 0, &rl) == RM_ST_NOTEXEC, "other %02X", c);
    }
}

int main(void)
{
    test_flags_values();
    test_job_flags();
    test_table();
    test_windows();
    test_mf1();
    printf("test_nfcstatus (r%d): %d checks, %d failed\n", RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
