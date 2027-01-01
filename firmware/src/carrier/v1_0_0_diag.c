// SPDX-License-Identifier: MIT
/* 1.0.0 bench only. Use the existing period meter and scratch arena. No
 * changes to the TX or decode path, no card command during noise capture. */
#include "v1_0_0_diag.h"
#include "app/rf_arena.h"
#include "hal/rf_capture.h"
#include "hal/rf_carrier.h"
#include "rf_ratio.h"
#include "pico/stdlib.h"

bool rf_v1_0_0_noise(bool field, bool high, rf_v1_0_0_noise_t *out)
{
    if (rf_field_is_on() != field || !rf_arena_claim(RF_ARENA_A14)) return false;
    *out = (rf_v1_0_0_noise_t){0};
    /* Field-on already has a guard and a hold. Give field-off the same
     * settling time after selecting the requested comparator polarity. */
    if (!field) {
        if (!rf_leds_reader_hold(true)) return false;
        rf_capture_polarity(high);
        busy_wait_us_32(5000u);
    }
    uint32_t *buf = rf_arena.a14.rx;
    out->start_active = !rf_capture_idle();
    rf_capture_period_clear_loss();
    const bool armed = rf_capture_reader_start(buf, ISO14A_RD_RX_WORDS);
    if (armed) {
        const uint32_t frames = rf_leds_frames();
        const uint32_t t = time_us_32();
        do {
            out->active += !rf_capture_idle();
            out->samples++;
            out->us = time_us_32() - t;
        } while (out->us < 2000u);
        out->edges = rf_capture_reader_stop();
        out->frames = rf_leds_frames() - frames;
        out->end_active = !rf_capture_idle();
        out->lost = out->edges >= ISO14A_RD_RX_WORDS || rf_capture_period_loss();
    }
    if (!field) (void)rf_leds_reader_hold(false);
    if (!armed || out->edges > ISO14A_RD_RX_WORDS) return false;
    /* Word zero is latency from enable, not a complete period. */
    const uint32_t scale = rf_capture_reader_count_cycles(), offset = rf_capture_reader_count_offset();
    if (out->edges) out->first_cyc = buf[0] * scale + offset;
    for (uint32_t i = 1; i < out->edges; ++i) {
        const uint32_t cycles = buf[i] * scale + offset;
        if (i == 1 || cycles < out->min_cyc) out->min_cyc = cycles;
        if (cycles >= RF_CYC_PER_NFC(15) && cycles <= RF_CYC_PER_NFC(17)) out->near_fc16++;
    }
    return true;
}

rf_v1_0_0_rx_t rf_v1_0_0_last_rx(char proto)
{
    if (proto == 'a') {
        const iso14a_reader_diag_t *d = iso14a_reader_last();
        return (rf_v1_0_0_rx_t){d->xfer, d->decode, d->rx_words, d->rx_start_nfc, d->nbits,
                            d->fdt_meas_nfc, d->overflow};
    }
    if (proto == 'f') {
        const felica_reader_rf_diag_t *d = felica_reader_rf_last();
        return (rf_v1_0_0_rx_t){d->xfer, RF_OK, d->rx_words, d->rx_start_nfc, d->frames,
                            d->first_nfc, d->overflow};
    }
    if (proto == 'b') {
        const iso14b_reader_rf_diag_t *d = iso14b_reader_rf_last();
        return (rf_v1_0_0_rx_t){d->xfer, d->decode, d->rx_words, d->rx_start_nfc, d->len,
                            d->sof_nfc, d->overflow};
    }
    const iso15693_reader_rf_diag_t *d = iso15693_reader_rf_last();
    return (rf_v1_0_0_rx_t){d->xfer, d->decode, d->rx_words, d->rx_start_nfc, d->len,
                        d->sof_nfc, d->overflow};
}
