// SPDX-License-Identifier: MIT
/* NFCStatus flags and the rf_status_t -> NFCStatus/RxLen mapping of the I2C register map
 * (docs/m3-design.md §5.5, §5.6, §5.9; gaps G-12, G-13, G-14, G-15, G-16, G-19). Pure: no SDK
 * headers, no libc. Runs on core0 (the dispatcher publishes the result of RF_OP_XFER / RF_OP_MF1)
 * and on core1 (the regmap thread derives the job flags); flash code, not RF_RAMFUNC.
 *
 * Flag values per X_RegPara.h:80-93 (MIT, (c) 2026 MCUer) and REGLIST §2.9; 0x0040 is the
 * rf2040 extension "not executed" (G-22). S11 assigns the whole value (it never ORs); "complete" means
 * bit 15 clear. BUSY is never produced here: the status slot derives it (§3.2).
 *
 * The receive-length convention (n) of nfcstatus_from_xfer:
 *  - n = bytes the reader received, CRC bytes included (the CRC is stripped here, by RxLen = n - 2,
 *    as S11 does: the data stay in place and RxLen hides the CRC).
 *  - FeliCa: the reader strips the 2 sync bytes B2 4D iff it reports sync_ok in the TX_CRC path; n
 *    then excludes them. With TxCrcEn bit2 clear, n is raw incl. the sync bytes (S11 :626-633).
 *  - 14A with RF_XF_RX_RAW_PAR: n = de-interleaved data bytes (CRC included); the buffer holds the
 *    9n bits packed LSB-first and RxLen = ceil(9m/8), m = n - 2 when the CRC is stripped, else n
 *    ([inf] packing, §3.8, O-4).
 *  - An answer longer than the 256 B data port (RxLen > RM_NFC_DATA_MAX) is truncated: BITERR,
 *    RxLen 256 (§5.6 "longer answers are truncated, BITERR") [inf: the reader reports the full n]. */
#ifndef NFCSTATUS_H
#define NFCSTATUS_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"    /* rf_status_t */
#include "rf_reader.h"   /* rf_rd_proto_t, RF_XF_*, rf_xfer_job_t, rf_xfer_out_t */

/* ---------------------------------------------------------------- flags (§5.5) */
#define RM_ST_DONE        0x0001u
#define RM_ST_NORESP      0x0002u
#define RM_ST_NOTEXEC     0x0040u   /* rf2040: not executed (unsupported or rejected), G-22 */
#define RM_ST_PN532_DONE  0x0080u
#define RM_ST_WRITEERR    0x0100u
#define RM_ST_WRITEOK     0x0200u
#define RM_ST_AUTHERR     0x0400u
#define RM_ST_AUTHOK      0x0800u
#define RM_ST_BITERR      0x1000u
#define RM_ST_CRCERR      0x2000u
#define RM_ST_TIMEOUT     0x4000u
#define RM_ST_BUSY        0x8000u
#define RM_ST_UNSUPPORTED (RM_ST_NOTEXEC | RM_ST_DONE)      /* 0x0041: Shortcut stubs (§5.7) */
#define RM_ST_PARAM       (RM_ST_TIMEOUT | RM_ST_NOTEXEC)   /* 0x4040: RF_PARAM / profile not built (D5) */

#define RM_NFC_DATA_MAX   256u      /* data port (= RM_DATA_MAX, regmap.h) */

/* ---------------------------------------------------------------- RX window rules (§5.6, G-16) */
/* The engine's masked-transfer cap: RF_ENGINE_MAX_XFER_NFC (src/engine/rf_engine.h:56; that header
 * needs pico.h, so the value is repeated here and S1 static-asserts the two equal). */
#define NFC_ENGINE_CAP_NFC 678000u
/* 14B: lead ruling O-18 (§0.5): once RF owns core0 alone (M3-S1) the 14B wait is min(FWT, the
 * 50 ms engine cap) instead of the 10 ms ISO14B_RD_WAIT_CAP_NFC; S1 lifts that cap in the binding. */
#define NFC_14B_CAP_NFC    NFC_ENGINE_CAP_NFC
#define NFC_14B_FWI_MAX    14u      /* S11 X_14443B_HW.h: FWI 0-14 */

/* 14A response window in 1/fc (ratio independent). TX CRC path: linear as S11, (FWI + 9) * 128/fc
 * (S11 passes FWI + 9 in 9.44 us = 128/fc units, I2C_Function.c:465); no-TX-CRC path: fixed
 * 18 * 128/fc (:507, :524). Clamped to the engine cap minus the TX duration (0 if TX alone exceeds
 * it). FWI 9 -> 2304/fc = 170 us. */
uint32_t nfc_window_14a(uint16_t fwi, bool tx_crc, uint32_t tx_nfc);
/* 14B response window in 1/fc: (256/fs) * 2^FWI = 4096 * 2^FWI / fc, FWI clamped to 14, then capped
 * at NFC_14B_CAP_NFC (O-18). FWI 9 -> 2 097 152/fc (154.7 ms) -> capped to 50 ms. */
uint32_t nfc_window_14b(uint16_t fwi);

/* ---------------------------------------------------------------- job derivation (§5.5, §5.6) */
/* Reader profile = RFConfig high byte. true for the built profiles: 01 14A, 05 14B, 09 / 0A FeliCa 212 / 424,
 * and 0B / 0C 15693 only when RF2040_HAVE_ISO15693 (else 15693 answers 0x4040 like 02-04, 06-08,
 * and 00, D5). */
bool nfc_proto_built(uint8_t proto);

/* RF_XF_* flags of a data-port exchange from the S10 registers:
 *  14A    TX_CRC = TxCrcEn bit0; RX_CRC = TX_CRC && RxCrcEn bit0 && !Thru;
 *         RX_RAW_PAR = TX_CRC && RxCrcEn bits 8-15 != 0 (S11 nbit 8 lives in the TxCrcEn path, :457)
 *  14B    TX_CRC = bit1; RX_CRC = TX_CRC && !Thru
 *  FeliCa TX_CRC = bit2; RX_CRC = TX_CRC && !Thru
 *  15693  TX_CRC = bit3; RX_CRC = TX_CRC && !Thru; EOF_ONLY = !bit3 && bit8 (bit3 takes precedence,
 *         :646, :675, G-14)
 *  THRU   = Thru bit0 (REGLIST §3.3), every protocol (G-19: no CRC/parity checks).
 * Other profiles: THRU only. */
uint8_t nfc_xfer_flags(uint8_t proto, uint16_t txcrcen, uint16_t rxcrcen, uint8_t thru);
/* FeliCa TSN window: Slot (clamped to 7) only with TxCrcEn bit2, else slot 0 (S11 :592 vs :627). */
uint8_t nfc_xfer_slot(uint8_t proto, uint16_t txcrcen, uint8_t slot);
/* 14B EGT in etu, clamped to 6 (behaviors §7.3, G-17). */
static inline uint8_t nfc_xfer_egt(uint8_t egt) { return egt > 6u ? 6u : egt; }

/* ---------------------------------------------------------------- result mapping (§5.5) */
/* The §5.5 table for one exchange. proto = rf_rd_proto_t, flags = RF_XF_* of the job, st = the
 * reader's rf_status_t, n per the convention above, sync_ok = FeliCa sync B2 4D seen (ignored for the
 * other protocols). Writes RxLen to *rx_len (may be NULL). Multi-byte rule for 14A without TX CRC;
 * nfcstatus_from_job adds the S11 1-byte-TX (REQA/WUPA) rule, which needs tx_len. */
uint16_t nfcstatus_from_xfer(uint8_t proto, uint8_t flags, rf_status_t st, uint16_t n, bool sync_ok,
                             uint16_t *rx_len);
/* The dispatcher's entry point (core0, RF_OP_XFER): nfcstatus_from_xfer plus "14A, TxCrcEn off,
 * 1-byte TX: DONE only if n == 2, else TIMEOUT" (S11 :504-519). */
uint16_t nfcstatus_from_job(const rf_xfer_job_t *j, const rf_xfer_out_t *o, uint16_t *rx_len);

/* MF1 reader mode result (§5.9 result column, used by rf_mf1_exec, M3-S3 core0): cmd = data-port
 * byte 0, st = the mf1_reader_* / activation status, n = answer bytes for 26/52/30.
 *  26 52          OK -> DONE, RxLen n; else TIMEOUT
 *  60 61          OK -> AUTHOK; RF_FIELD_OFF -> TIMEOUT; any other failure -> AUTHERR
 *  30             OK -> DONE, RxLen n; no answer (NORESP, TIMEOUT, FIELD_OFF) -> TIMEOUT; else BITERR
 *  A0 C0 C1 C2 B0 OK -> WRITEOK; RF_FIELD_OFF -> TIMEOUT; else (NAK, failed write) WRITEERR
 *  50             DONE (HALT has no answer); RF_FIELD_OFF -> TIMEOUT (§5.9 "the field must be on")
 *  other          0x0040
 * RxLen 0 except where stated. */
uint16_t nfcstatus_from_mf1(uint8_t cmd, rf_status_t st, uint16_t n, uint16_t *rx_len);

#endif /* NFCSTATUS_H */
