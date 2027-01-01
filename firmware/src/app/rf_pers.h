// SPDX-License-Identifier: MIT
/* Personalities (docs/m3-design.md §3.7).
 *
 * TYPES SECTION (M3-P0): rf_pers_kind_t (stored as uint8_t in rf_status_slot_t.pers, rf_mailbox.h)
 * and the descriptor the regmap thread (M3-S3) gets from rf_pers_lookup. Pure: no SDK headers. The
 * functions at the end are declared by the contract and implemented by M3-S1 (rf_pers_lookup.c pure,
 * rf_pers.c firmware); the 15693 rows of the lookup table need RF2040_HAVE_ISO15693. */
#ifndef RF_PERS_H
#define RF_PERS_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"   /* rf_status_t (src/engine) */

#if RF2040_APP
#include "iso14a_picc.h"
/* NULL selects FeliCa. Only an A/F window change keeps the current DAC search. */
rf_status_t rf_pers_start_target(iso14a_picc_cfg_t *cfg, bool switching);
/* Called between listen slices during discovery, never in an active session. */
void rf_pers_target_probe(void);
#endif

typedef enum { RF_PERS_NONE = 0, RF_PERS_NTAG, RF_PERS_MF1, RF_PERS_FELICA, RF_PERS_CHINA2,
               RF_PERS_ISO15, RF_PERS_SNIFF_MF1, RF_PERS_PN532 } rf_pers_kind_t;
typedef enum { RF_PERS_SRC_SLOT = 0, RF_PERS_SRC_FILE = 1 } rf_pers_src_t;
typedef struct {
    rf_pers_kind_t kind;
    uint8_t  tag_type;      /* Mode low byte (S10) */
    uint8_t  sm2;           /* rf_tag_sm2_t needed */
    uint8_t  src;           /* rf_pers_src_t */
    uint8_t  uid_len;       /* MF1: 4 | 7 */
    uint16_t img_len;       /* bytes of the slot image used */
    uint16_t blocks;        /* 15693 user blocks; MF1 blocks */
    const char *file;       /* FILE source: FAT path (§7.3) */
    uint16_t rec_size;      /* FILE source: record size; offset = TagAddr * rec_size [inf, G-44] */
} rf_pers_desc_t;
typedef struct { uint32_t chunks, frames, answered, late, rx_overrun, field_resets; } rf_pers_stats_t;
/* Core0 only. Times use the wrapping time_us_32() clock. A zero event duty
 * means absent. Frame/decode/reply times are ends of the first chunks with
 * that evidence (NFC-A only). The switch time is sampled before the first
 * async DAC step. Duties are requested PWM counts. */
typedef struct {
    uint32_t switches;   /* cumulative across starts */
    uint32_t session_switches;
    uint32_t start_us;
    uint32_t first_switch_us, frame_chunk_end_us, decode_chunk_end_us, reply_chunk_end_us;
    uint16_t duty, start_duty;
    uint16_t first_switch_duty, frame_duty, decode_duty, reply_duty;
    uint8_t kind;
    bool active;
    /* RSSI (c2-fix-contract.md §2 T3; RF2040_TAG_RSSI images with the ADC running, else 0): ADC counts read
     * at the session start and at every chunk end. rssi_first_frame: at the end of the first chunk with
     * frames (0 = none yet). field_ms: chunk intervals whose closing reading had the field present (the
     * rf_tag_thr.h hysteresis). deaf_switches: switches by the deaf rule (also counted in switches). */
    uint16_t rssi_now, rssi_start, rssi_first_frame, rssi_min, rssi_max;
    uint32_t field_ms, deaf_switches;
} rf_pers_diag_t;
void rf_pers_diag_get(rf_pers_diag_t *out);

/* ---- M3-S1: rf_pers_lookup (pure, rf_pers_lookup.c; rf_pers_resolve in rf_pers_lookup.h) and the
 * runtime (core0, flash, rf_pers.c; firmware only). See rf_pers.c's header for the as-built rules. ---- */
bool        rf_pers_lookup(uint16_t mode, uint16_t rfconfig, rf_pers_desc_t *d);   /* pure; false = unsupported */
/* §3.6 switch sequence: stop, field + load off, previous engine _deinit (only on an engine change), new
 * engine _init, the mode's threshold (cached for FeliCa / CHINA_II), the image into
 * the personality's own buffers. d->kind RF_PERS_NONE: stop only, RF_OK. RF_PARAM: no layout / invalid
 * image (rf_pers_resolve), engine init failed, SNIFF_MF1 (S6's), NULL d / img; no session then. */
rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len);
/* One chunk (§2.3): the engine for chunk_us; *acc (may be NULL) += the chunk's stats, chunks + 1.
 * RF_PARAM without a running session; else the engine's status. Before the chunk, FeliCa / CHINA_II
 * recalibrate after RF_PERS_RECAL_MS without frames. When the cancel predicate (rf_pers_set_cal_cancel)
 * cuts that short it returns RF_OK with no chunk run. A / V: the policy of src/app/rf_tag_thr.h (v4's).
 * V holds on valid frames. A holds on reply attempts except on C2 Zero, where it stays low in silence.
 * Two stalled or malformed observations in one or consecutive chunks permit a high trial. High expires
 * after the idle interval unless sent replies show selection progress. READY may defer a switch for one
 * chunk to finish selection. On C2 images with RSSI (C2 Zero A, V) the field gate applies on top: no
 * field -> low; field without frames -> the other level after RF_TAG_DEAF_MS. All A/V switches are
 * between chunks, listening while the DAC settles. */
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc);
/* The dead-air recalibration's cancel predicate (NULL: none): the dispatcher's "a request is waiting"
 * (S1 review fix, §15.7). */
void        rf_pers_set_cal_cancel(bool (*cancel)(void));
void        rf_pers_stop(void);                            /* the personality stays loaded (export) */
rf_status_t rf_pers_resume(void);   /* S1b: run the stopped personality again from RAM (§3.3 pause); RF_PARAM if none */
uint32_t    rf_pers_export(uint8_t *img, uint32_t max);   /* live memory -> slot image layout (§4.4) */
rf_pers_kind_t rf_pers_loaded(void);                      /* the loaded personality (NONE before a start) */
/* M3-S6 tag-off sniff (§8.1): the oldest unread AUTH record of the loaded MF1 personality (mf1_emul's
 * 8-entry ring), *lost = records the ring dropped before it (0 if none). false: none pending or no MF1
 * personality loaded. Flash, between chunks. App images only (#if RF2040_APP in rf_pers.c). */
bool rf_pers_mf1_take_auth(void *out_rec, uint32_t *lost);
bool        rf_pers_running(void);

#endif /* RF_PERS_H */
