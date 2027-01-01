// SPDX-License-Identifier: MIT
/* Private to rf_reader.c. 1.0.0 has a moving reader baseline. GP14 controls
 * only the tag threshold, so even an override must leave it untouched. */
#ifndef RF_READER_V1_0_0_H
#define RF_READER_V1_0_0_H

#include "hal/rf_capture.h"
#include "hal/rf_leds.h"

static void tap_set_override(uint16_t duty) { (void)duty; }
static uint16_t tap_override(void) { return 0u; }
static void tap_defer_probes(bool defer) { (void)defer; }
static void tap_set_cancel(bool (*cancel)(void)) { (void)cancel; }

/* A/F/V learn independently. B stays low. Defer switching after a miss
 * until the next discovery or field start, never during a data exchange. */
static bool s_high[TAP_COUNT], s_flip[TAP_COUNT];
static rf_reader_bias_t s_bias = RF_RD_BIAS_AUTO;

static void tap_drive(bool high)
{
    rf_capture_polarity(high);
    busy_wait_us_32(RF_V1_0_0_BIAS_SETTLE_US);
}

static void tap_select(rf_rd_proto_t p, bool advance)
{
    const unsigned i = tap_idx(p);
    if (advance && s_bias == RF_RD_BIAS_AUTO && s_flip[i]) {
        s_high[i] = !s_high[i];
        s_flip[i] = false;
    }
    const bool high = p != RF_RD_14B && (s_bias == RF_RD_BIAS_AUTO ? s_high[i] : s_bias == RF_RD_BIAS_HIGH);
    tap_drive(high);
    s_diag.proto = (uint8_t)p;
    s_diag.index = (uint8_t)high;
}

static void tap_prepare(rf_rd_proto_t p) { tap_select(p, true); }

/* RFConfig and the PN532 work mode can change without cycling the field.
 * s_diag retains the physical selection even when a handoff has invalidated
 * s_active for learning. Never energize a released field here. */
static bool tap_profile(rf_rd_proto_t p, bool poll)
{
    const rf_rd_proto_t prev = (rf_rd_proto_t)s_diag.proto;
    if (prev == p || prev == RF_RD_NONE || !proto_built(p) || !rf_field_is_on()) return true;
    if (tap_idx(prev) == tap_idx(p)) {   /* both V depths use the same receiver */
        s_diag.proto = (uint8_t)p;
        if (s_active != RF_RD_NONE) s_active = p;
        return true;
    }
    const bool prior_high = s_diag.index != 0u;
    tap_select(p, poll);   /* raw data must not consume a pending discovery flip */
    if (!rf_capture_idle()) {
        if (poll && s_bias == RF_RD_BIAS_AUTO && p != RF_RD_14B) s_flip[tap_idx(p)] = true;
        tap_drive(prior_high);
        s_diag.proto = (uint8_t)prev;
        s_diag.index = (uint8_t)prior_high;
        return false;
    }
    s_active = p;
    return true;
}

static void tap_begin(rf_rd_proto_t p, bool wupa)
{
    (void)wupa;
    const unsigned i = tap_idx(p);
    if (s_bias != RF_RD_BIAS_AUTO || !s_flip[i]) return;
    tap_prepare(p);
    /* This discovery may reuse a live field, bypassing the field-on idle
     * check. If the other bias leaves GP1 active after settling, restore
     * both GP3 and INOVER before the host frame. Keep the session alive:
     * a successful reply retains this bias, a miss permits another try. */
    if (!rf_capture_idle()) {
        s_flip[i] = true;
        tap_prepare(p);
    }
}

static void tap_result(rf_rd_proto_t p, bool hit)
{
    if (s_bias == RF_RD_BIAS_AUTO) s_flip[tap_idx(p)] = !hit;
}

static void tap_exchange(rf_rd_proto_t p) { (void)p; }

static bool tap_hold(void)
{
    return rf_leds_reader_hold(true);
}

static bool tap_ready(rf_rd_proto_t p)
{
    if (rf_capture_idle()) return true;
    if (s_bias == RF_RD_BIAS_AUTO && p != RF_RD_14B) s_flip[tap_idx(p)] = true;
    return false;
}

#endif /* RF_READER_V1_0_0_H */
