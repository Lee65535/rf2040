// SPDX-License-Identifier: MIT
#include "pico/stdlib.h"
#include "hardware/structs/timer.h"
#include "pn532_target.h"
#include "rf_pers.h"
#include "rf_status.h"
#include "rf_tag_engine.h"
#include "felica_tag_engine.h"
#include "hal/rf_modulate.h"

/* The two decoders share the pause meter and the envelope comparator.
 * Keep its threshold across scan windows and hold it during selection. */
static iso14a_picc_cfg_t a_cfg;
static bool scan_both, listen_f;
static uint32_t window_start;

static rf_status_t select_engine(bool f, bool switching)
{
    rf_tag_engine_target(false);
    felica_tag_engine_target(NULL);
    iso14a_picc_cfg_t copy = a_cfg;
    const rf_status_t rc = rf_pers_start_target(f ? NULL : &copy, switching);
    if (rc != RF_OK) return rc;
    if (f) felica_tag_engine_target(pn532_target_felica_frame_at);
    else rf_tag_engine_target(true);
    listen_f = f;
    window_start = time_us_32();
    return rc;
}

rf_status_t pn532_tg_start(const iso14a_picc_cfg_t *cfg)
{
    a_cfg = *cfg;
    const bool f = pn532_target_felica_enabled();
    scan_both = f && pn532_target_a_enabled();
    return select_engine(f, false);
}

void pn532_tg_stop(void)
{
    rf_tag_engine_target(false);
    felica_tag_engine_target(NULL);
    rf_pers_stop();
    rf_load_off();
}

uint32_t RF_RAMFUNC(pn532_tg_now_us)(void) { return timer_hw->timerawl; }

rf_status_t pn532_tg_listen(void)
{
    rf_pers_stats_t st = {0};
    /* Remain responsive to the host between frames, especially raw commands. */
    const rf_status_t rc = rf_pers_run(600u, &st);
    if (st.frames) rf_status_activity(st.frames);
    if (rc != RF_OK) return rc;
    if (st.late) return RF_TIMEOUT;
    if (st.rx_overrun) return RF_OVERFLOW;
    if (listen_f && st.field_resets) return RF_FIELD_OFF;
    if ((scan_both || listen_f) && !pn532_target_selected()) {
        if (!st.answered) rf_pers_target_probe();
        if (!scan_both) return RF_OK;
        const uint32_t now = time_us_32();
        if (st.answered) window_start = now;
        else if (now - window_start >= 8000u) return select_engine(!listen_f, true);
    }
    return RF_OK;
}

rf_status_t pn532_tg_send(const uint8_t *data, uint16_t n, bool crc, uint8_t last_bits)
{
    const rf_status_t rc = listen_f ? felica_tag_engine_send(data, n) :
                                      rf_tag_engine_send(data, n, crc, last_bits);
    if (rc == RF_OK) rf_status_activity(1u);
    return rc;
}
