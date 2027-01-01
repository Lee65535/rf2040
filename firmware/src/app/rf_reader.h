// SPDX-License-Identifier: MIT
/* Reader profiles and the reader-exchange job (docs/m3-design.md §3.8, §5.6).
 *
 * TYPES SECTION (M3-P0): the job/result types, the protocol codes and the flag bits that the regmap
 * (M3-S3), the PN532 layer (M3-S4) and the dispatcher share. Pure: no SDK headers. The functions at
 * the end are declared by the contract and IMPLEMENTED BY M3-S1 (rf_reader.c, core0, flash): they do
 * not exist in a host build yet; host tests of S3/S4 use fakes. */
#ifndef RF_READER_H
#define RF_READER_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"   /* rf_status_t (src/engine) */

/* Reader protocol = RFConfig high byte (§5.6). 02-04 and 06-08 are not built: RF_PARAM -> 0x4040
 * (D5). The 15693 codes exist as values always; executing them needs RF2040_HAVE_ISO15693 (M3-S1). */
typedef enum { RF_RD_NONE = 0x00, RF_RD_14A = 0x01, RF_RD_14B = 0x05, RF_RD_FELICA212 = 0x09,
               RF_RD_FELICA424 = 0x0A, RF_RD_15693_ASK100 = 0x0B, RF_RD_15693_ASK10 = 0x0C } rf_rd_proto_t;

static inline bool rf_rd_is_felica(rf_rd_proto_t p)
{
    return p == RF_RD_FELICA212 || p == RF_RD_FELICA424;
}

/* rf_xfer_job_t.flags (§3.8; register sources §5.6, G-13/G-14/G-19) */
#define RF_XF_TX_CRC     0x01u
#define RF_XF_RX_CRC     0x02u
#define RF_XF_THRU       0x04u
#define RF_XF_EOF_ONLY   0x08u   /* 15693: TxCrcEn bit 8 (I2C_Function.c:675-679) */
#define RF_XF_PARITY_OFF 0x10u   /* 14A: PN532 ManualRCV ParityDisable; 9-bit framed TX */
#define RF_XF_RX_RAW_PAR 0x20u   /* 14A RX: deliver each received parity bit as data (S11 nbit 8, "parity
                                    bit as data": RxCrcEn bits 8-15 nonzero, I2C_Function.c:457-458);
                                    raw unframe. Byte layout [inf, S11's packing is inside its binary lib]:
                                    n*9 bits packed LSB-first, RxLen = ceil(9n/8); O-4 oracle check */

/* One reader exchange (RF_OP_XFER: p = rf_xfer_job_t, lent with its tx/rx buffers, §3.1). */
typedef struct {
    uint8_t  proto;        /* rf_rd_proto_t */
    uint8_t  flags;        /* RF_XF_* */
    uint8_t  tx_last_bits; /* 0 = 8 (14A TxLastBit) */
    uint8_t  egt;          /* 14B EGT, etu, clamp 6 (G-17) */
    uint8_t  slot;         /* FeliCa TSN (only with TxCrcEn bit2, §3.8) */
    uint8_t  fwi;          /* 14A: window (FWI + 9)*128/fc; 14B: 4096*2^FWI/fc capped (§5.6, G-16) */
    uint16_t tx_len, rx_max;
    uint32_t wait_nfc;     /* 0 = per-protocol rule (§5.6); else explicit window (PN532 timeouts) */
    const uint8_t *tx; uint8_t *rx;
} rf_xfer_job_t;

/* Result units (S1 review fix, §15.7):
 *  - rx_len: the received byte count in rf_reader_xfer's convention, the one nfcstatus_from_job maps:
 *    a received CRC is INCLUDED (RX_CRC checks it, strips nothing); with RX_RAW_PAR it is the
 *    DE-INTERLEAVED count n (nbits / 9, + 1 for a trailing partial group), not the bytes in rx;
 *  - rx_bytes: the bytes the answer occupies in rx: ceil(framed bits / 8) of the raw stream with
 *    RX_RAW_PAR, else rx_len;
 *  - rx_last_bits: valid bits of the LAST BYTE IN rx (raw: framed bits & 7), 0 = 8.
 * rf_reader_xfer_pn532 converts to the PN532 backend's units (pn532_be_t.xfer).
 * coll_pos (M3-S1b, the PN532 CIU Coll register, §15.4 TODO): 14A RF_COLLISION only, the 1-based
 * position of the first collided DATA bit in the answer (parity bits not counted; a collision in a
 * parity bit is reported at the next data bit), 0 = none. With RF_COLLISION the answer up to the end of
 * the frame is delivered (collided bits read as 1, parity ignored) and rx_len / rx_last_bits are set. */
typedef struct { rf_status_t st; uint16_t rx_len; uint8_t rx_last_bits; uint8_t sync_ok; uint16_t coll_pos;
                 uint16_t rx_bytes; } rf_xfer_out_t;

/* Core0. Turning the field on applies the receive settings for the protocol
 * and waits RF_APP_FIELD_GUARD_US. 1.0.0 also waits for quiet LEDs and checks
 * GP1 idle. A failed idle check turns the field back off and returns RF_TIMEOUT. */
rf_status_t rf_reader_field(rf_rd_proto_t p, bool on);
/* Reader demos with their own field guard: apply the field-on policy to an
 * already running carrier, returning the applied duty (0 on 1.0.0). It does not search: follow
 * it with poll_begin before the discovery and poll_end after it. */
uint16_t rf_reader_tune(rf_rd_proto_t p);
/* Core0 dispatcher only. During a PN532 continuation (a host retry) each poll
 * searches only a slice (RF_RD_LOCAL_STEPS / RF_RD_LOCAL_MS) without a peak
 * probe; successive retries cover the full range and start over at its end. */
void rf_reader_defer_probes(bool defer);
/* Core0 only (docs/c2-fix-contract.md §1 R3). Bracket a whole logical discovery
 * (e.g. REQA through SELECT). 1.0.0 selects GP3 polarity at field on or
 * poll_begin, switching after a miss on A/F/V and staying low on B. A
 * same-protocol retry falls back to the prior polarity if GP1 is busy.
 * A failed protocol switch returns false from either begin function.
 * Abort that discovery without transmitting or calling poll_end.
 * On DAC carriers, when the protocol's tap is not proven, poll_begin will
 * search the receive window first (rf_rd_search.h) with probe frames sent on the
 * low-level reader paths (A: REQA, twice at a step when the first is silent, and
 * one truncated HLTA 0x50 after the search; F: SENSF_REQ 00 FFFF 00 00; V: one
 * unaddressed single-slot Inventory); B has no search. poll_end: RF_OK proves the
 * applied duty; NORESP / FRAMEERR / CRCERR / PARITYERR clear it (the next poll
 * searches from the last good duty); other statuses change nothing.
 * rf_reader_xfer recognises the standard single-frame polls itself; the
 * console's 16-slot ISO 15693 inventories are bracketed by reader_cmd.c. An
 * F/V capture overflow on these polls counts as a miss without changing
 * the returned status. Caller buffer truncation does not count.
 * rf_reader_poll_begin_14a: as poll_begin(RF_RD_14A), with the activation's own
 * command as the probe (wupa: WUPA 0x52, so a HALT card the activation wakes is
 * found too; poll_begin(RF_RD_14A) probes with REQA). */
bool rf_reader_poll_begin(rf_rd_proto_t p);
bool rf_reader_poll_begin_14a(bool wupa);
void rf_reader_poll_end(rf_rd_proto_t p, rf_status_t st);
/* Core0 only. The request-abort predicate polled between search probes and during
 * the peak probe (the dispatcher's rf_dispatch_cur_aborted; NULL: none). */
void rf_reader_set_cancel(bool (*cancel)(void));
/* Core0 only (contract R4, the bench sweep): a fixed reader threshold. 0 clears
 * it; other values are clamped to [1, RF_DAC_TOP]. While set, A / F / V never
 * search or probe the peak and every field on and poll applies it (B is
 * unchanged). It lasts until cleared or a reboot (not cleared by field off).
 * 1.0.0 ignores this control and always returns 0. */
void rf_reader_set_override(uint16_t duty);
uint16_t rf_reader_override(void);
/* C2 only, with the field already on. Does not seed automatic discovery. */
uint16_t rf_reader_scan_peak(void);
/* Core0 only. 1.0.0's console session can select GP3 for A/F/V. B stays low.
 * Set after releasing the field, or clear on owner handoff. This updates
 * software only. The next field start applies the selection and checks
 * GP1 idle. Forced discoveries leave automatic learning untouched.
 * DAC carriers ignore this setting and return RF_RD_BIAS_AUTO. */
typedef enum { RF_RD_BIAS_AUTO, RF_RD_BIAS_LOW, RF_RD_BIAS_HIGH } rf_reader_bias_t;
void rf_reader_set_bias(rf_reader_bias_t bias);
rf_reader_bias_t rf_reader_bias(void);

/* search_end (the last search's outcome) */
#define RF_RD_END_NONE      0u   /* no search yet */
#define RF_RD_END_HIT       1u   /* a window found: its centre applied, proven */
#define RF_RD_END_EXHAUSTED 2u   /* the whole range scanned without a hit: the
                                    peak is probed again before the next full search */
#define RF_RD_END_CUT       3u   /* the time / step budget of this poll ran out: the next poll continues */
#define RF_RD_END_ABORT     4u   /* the request was aborted: the next poll continues */
#define RF_RD_END_NO_PEAK   5u   /* no idle peak (no carrier on the tap): nothing to search */

/* Core0 only. Last field-on or discovery; peak = 0 if unavailable; duty = the
 * duty applied last. Cumulative discovery counters (A, F and V). The search_*
 * fields describe the last search (contract R5): search_n searches since boot;
 * search_steps probes and search_ms wall time (peak probe included) in that
 * poll; search_lo / search_hi the window found and search_centre its centre
 * (0 = none); search_min / search_max the lowest / highest duty the search has
 * probed; search_end RF_RD_END_*; override as rf_reader_override(). 1.0.0 reports GP3 in index
 * and leaves all DAC/search fields at 0. Earlier carriers report index=0. */
typedef struct {
    uint32_t hits, misses;
    uint16_t peak, duty;
    uint8_t proto, search_end, index;
    uint32_t search_n;
    uint16_t search_steps, search_ms;
    uint16_t search_lo, search_hi, search_centre, override;
    uint16_t search_min, search_max;
} rf_reader_diag_t;
void rf_reader_diag_get(rf_reader_diag_t *out);
rf_status_t rf_reader_xfer(const rf_xfer_job_t *j, rf_xfer_out_t *o);
/* The PN532 backend's xfer (pn532_be_t.xfer: M3-S4's rf_pn532_be binds to THIS, not to rf_reader_xfer):
 * rf_reader_xfer, then o->rx_len in PN532 units: RX_RAW_PAR -> rx_bytes (the raw stream in rx, with
 * rx_last_bits of its last byte, as the CIU reports ParityDisable data); RF_OK with RX_CRC -> the CRC
 * stripped (rx_len - 2; the CIU never hands the CRC to the host). A CRC error / 4-bit answer keeps
 * rx_len (pn532_cmd's ACK / NAK rule). S1 review fix; fwtest_rf_reader runs pn532_cmd over it. */
rf_status_t rf_reader_xfer_pn532(const rf_xfer_job_t *j, rf_xfer_out_t *o);

#endif /* RF_READER_H */
