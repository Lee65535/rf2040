// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdio.h>
#include "carrier/v1_0_0_diag.h"
#include "app/rf_arena.h"
#include "hal/rf_capture.h"
#include "hal/rf_carrier.h"
#include "rf_ratio.h"

static uint32_t now, frames, count;
static bool field, held, high, lost, fail, active;

bool rf_field_is_on(void) { return field; }
bool rf_leds_reader_hold(bool on) { held = on; return true; }
void rf_capture_polarity(bool value) { assert(!field && held); high = value; }
void busy_wait_us_32(uint32_t t) { assert(held && !field && t == 5000u); now += t; }
uint32_t time_us_32(void) { now += 100u; return now; }
uint32_t rf_leds_frames(void) { frames += 2; return frames; }
bool rf_capture_idle(void) { return !active; }
void rf_capture_period_clear_loss(void) { lost = false; }
bool rf_capture_period_loss(void) { return lost; }
uint32_t rf_capture_reader_count_cycles(void) { return 2; }
uint32_t rf_capture_reader_count_offset(void) { return 4; }
bool rf_capture_reader_start(uint32_t *buf, uint32_t size)
{
    assert(held && !lost && buf == rf_arena.a14.rx && size == ISO14A_RD_RX_WORDS);
    buf[0] = (RF_CYC_PER_NFC(16) - 4) / 2;
    buf[1] = buf[0];
    buf[2] = 3;
    return !fail;
}
uint32_t rf_capture_reader_stop(void) { lost = count == 2; return count; }
const iso14a_reader_diag_t *iso14a_reader_last(void)
{
    static const iso14a_reader_diag_t d = {.nbits = 16, .fdt_meas_nfc = 1172};
    return &d;
}
const felica_reader_rf_diag_t *felica_reader_rf_last(void)
{
    static const felica_reader_rf_diag_t d = {.frames = 1, .first_nfc = 8, .rx_words = 100};
    return &d;
}
const iso14b_reader_rf_diag_t *iso14b_reader_rf_last(void)
{
    static const iso14b_reader_rf_diag_t d = {.overflow = true};
    return &d;
}
const iso15693_reader_rf_diag_t *iso15693_reader_rf_last(void)
{
    static const iso15693_reader_rf_diag_t d = {.decode = RF_CRCERR};
    return &d;
}

int main(void)
{
    rf_v1_0_0_noise_t d;
    now = UINT32_MAX - 5500u;
    frames = UINT32_MAX - 3u;
    count = 3;
    assert(rf_v1_0_0_noise(false, true, &d) && high && !held);
    assert(d.frames == 2 && d.us == 2000 && d.samples == 20 && d.active == 0);
    assert(!d.lost && d.edges == 3 && d.first_cyc == RF_CYC_PER_NFC(16));
    assert(d.min_cyc == 10 && d.near_fc16 == 1);
    count = 2;
    assert(rf_v1_0_0_noise(false, false, &d) && d.lost && !high && !held);
    count = ISO14A_RD_RX_WORDS;
    assert(rf_v1_0_0_noise(false, true, &d) && d.lost);
    count = RF_CAPTURE_DMA_INVALID;
    assert(!rf_v1_0_0_noise(false, false, &d) && !held);
    fail = true;
    assert(!rf_v1_0_0_noise(false, true, &d) && !held);
    fail = false;
    assert(!rf_v1_0_0_noise(true, true, &d));
    count = 0;
    held = field = active = true;
    assert(rf_v1_0_0_noise(true, true, &d) && held && field && !d.lost);
    assert(!d.edges && !d.first_cyc && !d.min_cyc && d.samples == d.active && d.start_active && d.end_active);
    assert(rf_arena_claim(RF_ARENA_FLASH) && !rf_v1_0_0_noise(true, true, &d));
    assert(rf_v1_0_0_last_rx('a').size == 16 && rf_v1_0_0_last_rx('a').sof_nfc == 1172);
    assert(rf_v1_0_0_last_rx('f').words == 100 && rf_v1_0_0_last_rx('f').size == 1);
    assert(rf_v1_0_0_last_rx('b').overflow && rf_v1_0_0_last_rx('v').decode == RF_CRCERR);
    puts("1.0.0 GP1 noise and per-protocol receive snapshots OK");
}
