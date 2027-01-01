// SPDX-License-Identifier: MIT
/* ISO/IEC 15693 reader binding (docs/m2c-iso15693-design.md §10; contract and decisions in
 * iso15693_reader_rf.h). Firmware only, flash: glues the pure codec (iso15693_pcd_encode / _encode_eof,
 * iso15693_rx_starts, iso15693_rx_decode) and the SRAM engine transceive.
 *
 * Written fresh for rf2040 from ISO/IEC 15693-2 and the contract (§0: no donor; nothing from GPL readers
 * or any lib/rfal). */
#include <string.h>

#include "pico/stdlib.h"

#include "iso15693_reader_rf.h"
#include "engine/rf_engine.h"
#include "hal/rf_capture.h"
#include "hal/rf_carrier.h"
#include "app/rf_arena.h"           /* buffers: arena member v15 (docs/m3-design.md §3.5) */

/* S4 static asserts named in §2.3 / §4 / §7 / §10 (rf_engine.h visible here) */
_Static_assert(ISO15693_PCD_TX_UNIT_NFC == RF_ENGINE_RX_UNIT_NFC, "15693 reader TX unit (32/fc) = the engine's RX grid");
_Static_assert(ISO15693_WIRE_MAX == ISO15693_VCD_TX_MAX, "S1 codec request bound = S2 ISO15693_VCD_TX_MAX");
_Static_assert(ISO15693_VICC_WIRE_MAX == ISO15693_VICC_TX_MAX + 2u &&
                   ISO15693_VICC_WIRE_MAX_LOW == ISO15693_VICC_TX_MAX_LOW + 2u,
               "S1 VICC wire caps = S2 answer caps + CRC (§7.1)");
_Static_assert(ISO15693_RD_MAX_XFER_NFC == RF_ENGINE_MAX_XFER_NFC, "the header's copy of the engine bound");
_Static_assert(ISO15693_RD_TX_MOD == RF_TX_MOD_OOK || ISO15693_RD_TX_MOD == RF_TX_MOD_ASK, "TX modulation");
_Static_assert(RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC) >= RF_ENGINE_ENV_GAP_MIN_CYC &&
                   RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC) <= RF_ENGINE_ENV_GAP_MAX_CYC &&
                   RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC) <= 0xFFFFu,
               "env gap inside the engine's range (rx_env_gap_cyc is 16 bits)");
_Static_assert(ISO15693_PCD_EOF_LEAD_Q * ISO15693_PCD_TX_UNIT_NFC + 256u + ISO15693_RD_RX_DELAY_NFC +
                       (ISO15693_T1_MAX_NFC - ISO15693_RD_OPEN_NFC) + 4096u * (ISO15693_RD_RX_MAX + 1u) + 128u <=
                   RF_ENGINE_MAX_XFER_NFC,
               "a lone EOF xfer fits");

/* M3 (docs/m3-design.md §3.5): the action and word buffers are the reader arena's v15 member (per-transfer
 * scratch, claimed at every entry), in every build. s_rx: env words, converted in place to START times. */
#define s_tx (rf_arena.v15.tx)
#define s_rx (rf_arena.v15.rx)
static iso15693_reader_rf_diag_t s_diag;
static iso15693_vcd_t s_vcd = { .xfer = iso15693_rf_xfer, .delay = iso15693_rf_delay, .ctx = NULL };

const iso15693_reader_rf_diag_t *iso15693_reader_rf_last(void)
{
    return &s_diag;
}

iso15693_vcd_t *iso15693_reader_rf_vcd(void)
{
    return &s_vcd;
}

void iso15693_rf_delay(void *ctx, uint32_t us)
{
    (void)ctx;
    busy_wait_us_32(us);
}

bool iso15693_rf_field_on(void)
{
    rf_field_on();
    busy_wait_us_32(ISO15693_RD_FIELD_GUARD_US);
    return rf_field_is_on();
}

/* capture-enable cycles -> 1/fc after T_end (0 stays 0 = none) [O-S4.3] */
static uint32_t after_tend(uint32_t cyc, bool valid, uint32_t rx_start_nfc)
{
    if (!valid) {
        return 0u;
    }
    return ISO15693_RD_EOF_TAIL_NFC + rx_start_nfc + cyc / (uint32_t)RF_SYS_PER_FC;
}

rf_status_t iso15693_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx,
                             uint32_t rx_max, uint32_t *rx_len)
{
    (void)ctx;
    memset(&s_diag, 0, sizeof s_diag);
    s_diag.xfer = RF_PARAM;
    s_diag.decode = RF_NORESP;
    s_diag.viol_bit = UINT32_MAX;
    if (rx_len != NULL) {
        *rx_len = 0;
    }
    const bool tx_only = wait == ISO15693_WAIT_NONE;
    if (rx_len == NULL || wait > ISO15693_WAIT_NONE || n > ISO15693_WIRE_MAX || (n != 0u && wire == NULL) ||
        (!tx_only && rx == NULL)) {
        return RF_PARAM;
    }
    if (!rf_arena_claim(RF_ARENA_V15)) {
        return RF_PARAM;   /* a sniff session / FILE_PROGRAM holds the arena (§3.5) */
    }

    /* ---- TX: 1-of-4 frame or a lone EOF, 32/fc unit ---- */
    const size_t na = n == 0u ? iso15693_pcd_encode_eof(NULL, s_tx, ISO15693_PCD_ACTIONS_MAX)
                              : iso15693_pcd_encode(wire, n, NULL, s_tx, ISO15693_PCD_ACTIONS_MAX);
    if (na == 0u) {
        return RF_PARAM;
    }
    uint32_t units = 0;
    for (size_t i = 0; i < na; i++) {
        units += s_tx[i].ticks;
    }
    const uint32_t tx_nfc = units * ISO15693_PCD_TX_UNIT_NFC;

    /* ---- RX delay / window (§2.4); TX only: all zero ---- */
    const uint32_t delay = tx_only ? 0u : ISO15693_RD_RX_DELAY_NFC;
    uint32_t window = 0u;
    if (!tx_only && !iso15693_rd_window_fit(wait, rx_max, tx_nfc, delay, &window)) {
        return RF_PARAM;                            /* [R-2] cannot happen for n <= ISO15693_WIRE_MAX */
    }
    const uint32_t gap = RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC);
    s_diag.tx_nfc = tx_nfc;
    s_diag.delay_nfc = delay;
    s_diag.window_nfc = window;

    rf_xfer_t x = {
        .unit_nfc = ISO15693_PCD_TX_UNIT_NFC,
        .tx = s_tx,
        .tx_len = (uint32_t)na,
        .rx_delay_nfc = delay,
        .rx_window_nfc = window,
        .rx_buf = s_rx,
        .rx_max = tx_only ? 0u : ISO15693_RD_RX_WORDS,
        .tx_mod = (uint8_t)ISO15693_RD_TX_MOD,
        .rx_meter = RF_RX_METER_ENV,
        .rx_env_gap_cyc = (uint16_t)gap,
    };
    rf_xfer_result_t res;
    const rf_status_t st = rf_engine_reader_xfer(&x, &res);
    s_diag.xfer = st;
    s_diag.rx_words = res.rx_count;
    s_diag.overflow = res.overflow;
    s_diag.rx_start_nfc = res.rx_start_nfc;
    if (st != RF_OK) {
        return st;                                  /* 1. engine status */
    }
    if (tx_only) {
        return RF_OK;                               /* TX only: sent [O-S4.4] */
    }
    if (res.rx_count == 0u) {
        return RF_NORESP;                           /* 2. nothing captured */
    }

    /* ---- RX: words -> START times (in place, origin = capture enable) -> one VICC frame ---- */
    const uint32_t nw = res.rx_count <= ISO15693_RD_RX_WORDS ? res.rx_count : ISO15693_RD_RX_WORDS;
    const uint32_t ns = iso15693_rx_starts(s_rx, nw, rf_capture_env_count_cycles(), rf_capture_env_offset_start(),
                                           rf_capture_env_offset_end(), RF_CYC_PER_NFC(2u));
    s_diag.starts = ns;
    const iso15693_rx_cfg_t cfg = { .cycles_per_fc = RF_SYS_PER_FC, .half_min = 0, .lock_pulses = 0 };
    uint32_t len = 0;
    const rf_status_t ds = iso15693_rx_decode(s_rx, ns, &cfg, rx, rx_max, &len, &s_diag.info);
    s_diag.decode = ds;
    s_diag.len = len;
    s_diag.viol_bit = s_diag.info.viol_bit;
    s_diag.sof_nfc = after_tend(s_diag.info.sof_cyc, s_diag.info.sof_cyc != 0u, res.rx_start_nfc);
    s_diag.eof_nfc = after_tend(s_diag.info.eof_cyc, s_diag.info.eof_cyc != 0u, res.rx_start_nfc);
    if (res.overflow) {
        return RF_OVERFLOW;                         /* 3. words were lost [O-S4.2] */
    }
    if (ds == RF_OK || ds == RF_OVERFLOW) {
        *rx_len = len;                              /* RF_OVERFLOW: len == rx_max */
    }
    return ds;                                      /* 4. decode status */
}
