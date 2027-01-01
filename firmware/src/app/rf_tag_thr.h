// SPDX-License-Identifier: MIT
/* Tag NFC-A / ISO 15693 receive-threshold policy (docs/c2-fix-contract.md §2 T2). Pure C, no SDK: the LOW /
 * HIGH stepping that v4 (c2-v4-console) spread over rf_pers.c thr_idle / rf_pers_run, as one state machine,
 * plus the C2 RSSI field gate. rf_pers.c feeds it one step before every tag chunk and one after it, applies
 * the level it asks for (asynchronously) and does the PICC reset it asks for; this module never touches
 * hardware. Host tests: tests/host/test_tag_thr.c (incl. a v4 reference model), fwtest_pers_switch.c.
 *
 * Modes (chosen per session by rf_pers.c, as v4 chose them):
 *   RF_TAG_THR_A     NFC-A outside C2 Zero: a reply attempt (answered or late) holds the level; without
 *                    one for idle_us the level alternates.
 *   RF_TAG_THR_A_C2  NFC-A on C2 Zero: LOW is kept in silence; two stalled / malformed observations in one
 *                    or adjacent chunks allow a HIGH trial; HIGH expires after idle_us unless sent replies
 *                    show selection progress; READY may defer a switch by one grace chunk; an abandoned
 *                    activation (READY at the expiry) is returned to its origin (out.picc_reset).
 *   RF_TAG_THR_V     ISO 15693: valid frames hold the level; without them for idle_us the level alternates.
 *
 * RSSI field gate (in.rssi_valid; rf_pers.c sets it only on RF_CARRIER_TAG_STEPPED images, for A_C2 and V,
 * when the ADC runs). The field is present at rssi >= RF_TAG_RSSI_FIELD and absent below
 * RF_TAG_RSSI_FIELD / 2 (hysteresis kept in the state):
 * One reading per chunk is a sample, not the state of the chunk: a reader that pulses its field is usually off
 * at the boundary. So the field counts as present on a reading or on any frame (also a malformed one), and as
 * absent only after RF_TAG_ABSENT_MS without either. rf_tag_thr_chunk_us varies the chunk length while nothing
 * is heard, so the samples (and the level alternation) cannot stay in step with a reader's polling period.
 *   - absent: force LOW (not counted as a switch), restart every timer, clear grace and stalls, return an
 *     abandoned READY to its origin;
 *   - present: the v4 rules, plus the deaf rule: the level toggles (a counted "deaf" switch) RF_TAG_DEAF_MS
 *     after the field appeared or the level changed, and RF_TAG_HEARD_MS after the last decoded frame here (so
 *     one good read never pins the level: coupling can rise after it) or after leaving a level with bad frames
 *     (a reader is polling: wait for its next poll). Repeated silent rounds stay up to twice as long at HIGH. Two
 *     v4 timers differ: at HIGH the expiry waits for a first frame there (the deaf rule bounds a silent trial),
 *     and a level that earned a hold is kept RF_TAG_HEARD_MS instead of idle_us.
 * rssi_valid false: exactly v4 (test_tag_thr.c replays random traces through both).
 *
 * Steps are evaluated at chunk boundaries, so every interval rounds up to whole chunks (200 ms in the app:
 * idle_us 300 ms acts after 400 ms, RF_TAG_DEAF_MS 450 ms after 600 ms). */
#ifndef RF_TAG_THR_H
#define RF_TAG_THR_H

#include <stdbool.h>
#include <stdint.h>

/* Bench tunables (contract §0: named, overridable, cited). ADC counts are 12-bit of 3.3 V and independent of
 * the clock ratio. */
#ifndef RF_TAG_RSSI_FIELD
#define RF_TAG_RSSI_FIELD 400u   /* field present at >= 400 counts (~320 mV on ENV via R11/C11 -> GP26 / GP28);
                                  * c2-fix-contract.md §2 T2 default, NOT yet bench-fitted: fit it from the
                                  * /stats tagrssi rssi_* readings at A11 / A12 (c2-fix-bench.md) */
#endif
#ifndef RF_TAG_DEAF_MS
#define RF_TAG_DEAF_MS 450u      /* field present without frames this long -> try the other level;
                                  * c2-fix-contract.md §2 T2 (c2-auto-v4-enclosure-2026-12-21.md: A11 deaf at LOW,
                                  * A12 delayed polls fail at HIGH) */
#endif
#ifndef RF_TAG_HEARD_MS
#define RF_TAG_HEARD_MS 2000u    /* the same after a decoded frame at this level, or after bad frames at the other one:
                                  * longer than the pause of a reader that polls about once a second (test_tag_thr.c
                                  * reader models); not bench-fitted */
#endif
#ifndef RF_TAG_ABSENT_MS
#define RF_TAG_ABSENT_MS 1500u   /* no field reading and no frame this long -> the field is gone: longer than a pulsed
                                  * reader's period (330-1000 ms); not bench-fitted */
#endif

typedef enum { RF_TAG_THR_LOW = 0, RF_TAG_THR_HIGH = 1 } rf_tag_thr_level_t;
typedef enum { RF_TAG_THR_A = 0, RF_TAG_THR_A_C2 = 1, RF_TAG_THR_V = 2 } rf_tag_thr_mode_t;

typedef struct {
    uint32_t idle_us;      /* the v4 dwell: the engine's idle interval */
    uint32_t try_us;       /* v4 dwell start: the last level change, hold or reset */
    uint32_t deaf_us;      /* deaf timer start: the field's appearance, the last level change or decoded frame */
    uint32_t seen_us;      /* the last evidence of a field: a reading or a frame */
    uint8_t mode;          /* rf_tag_thr_mode_t */
    uint8_t level;         /* rf_tag_thr_level_t */
    uint8_t grace;         /* A_C2: RF_TAG_THR_GRACE_* */
    uint8_t stalls;        /* A_C2 at LOW: consecutive failed observations, saturated at 2 */
    bool field;            /* RSSI hysteresis state */
    bool present;          /* the field, after RF_TAG_ABSENT_MS */
    /* since the field appeared / the last level change: */
    bool heard;            /* a chunk with frames, also malformed ones */
    bool slow;             /* RF_TAG_HEARD_MS applies: a decoded frame, or bad frames at the level left */
    bool good;             /* ... that earned a v4 hold */
    uint8_t dither;        /* rf_tag_thr_chunk_us phase */
    uint8_t tries;         /* deaf switches since the last decoded frame */
} rf_tag_thr_t;

enum { RF_TAG_THR_GRACE_AVAILABLE = 0, RF_TAG_THR_GRACE_PENDING = 1, RF_TAG_THR_GRACE_USED = 2 };

/* One observation. Before a chunk only now_us, ready and the RSSI pair are read. */
typedef struct {
    uint32_t now_us;
    bool chunk_end;        /* false: before a chunk (v4 thr_idle); true: after one (v4 rf_pers_run) */
    /* chunk_end: the engine's counts for the chunk */
    uint32_t frames, rx_errors, late, answered;
    bool valid;            /* V: a frame was accepted (ignored, or a frame without CRC / framing error) */
    /* A_C2: the PICC (before a chunk: ready only) */
    bool was_ready1;       /* READY at cascade level 1 before the chunk */
    bool ready;            /* READY now */
    bool progressed;       /* ACTIVE, or READY past cascade level 1 */
    bool halted;           /* HALT now */
    bool idle;             /* IDLE now */
    /* RSSI (the last reading: this chunk's end, or the session start) */
    uint16_t rssi;
    bool rssi_valid;
} rf_tag_thr_in_t;

typedef struct {
    uint8_t level;         /* rf_tag_thr_level_t after the step */
    bool apply;            /* step the DAC to level now */
    bool counted;          /* a counted switch (diagnostics switches / first_switch) */
    bool deaf;             /* ... made by the deaf rule */
    bool picc_reset;       /* A_C2 before a chunk: an abandoned READY returns to its origin */
} rf_tag_thr_out_t;

/* New session at LOW (the caller applies LOW, blocking, as v4's thr_apply). Field absent until a reading. */
void rf_tag_thr_reset(rf_tag_thr_t *s, rf_tag_thr_mode_t mode, uint32_t idle_us, uint32_t now_us);
/* A resumed session (rf_pers_resume): every timer restarts, the level and the field state are kept. */
void rf_tag_thr_resume(rf_tag_thr_t *s, uint32_t now_us);
/* One step; returns out->apply. */
bool rf_tag_thr_step(rf_tag_thr_t *s, const rf_tag_thr_in_t *in, rf_tag_thr_out_t *out);
/* The length of the next chunk, call once per chunk: chunk_us, or 77-100 % of it while the gate is on and
 * nothing was heard at this level. */
uint32_t rf_tag_thr_chunk_us(rf_tag_thr_t *s, uint32_t chunk_us, bool rssi_valid);
/* The RSSI hysteresis alone: the field state after a reading of rssi, from prev. */
static inline bool rf_tag_thr_field_next(bool prev, uint16_t rssi)
{
    return rssi >= RF_TAG_RSSI_FIELD ? true : rssi < RF_TAG_RSSI_FIELD / 2u ? false : prev;
}

#endif /* RF_TAG_THR_H */
