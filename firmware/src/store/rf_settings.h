// SPDX-License-Identifier: MIT
/* Two-copy settings record (docs/m3-design.md §4.2; flash map §1.6; G-36, G-37). M3-S2 pure subset.
 *
 * PURE part (this file + rf_settings.c): record layout, defaults, seal/validate, a byte codec, pick of
 * the winning copy (wrap-safe seq), the save target ("the copy that is NOT the current winner") and
 * load/save over a flash device vtable (rf_fl_dev_t, rf_flash_log.h). Host-tested by
 * tests/host/test_settings.c over an in-memory NOR model with torn writes.
 *
 * NOT here (M3-S2 integration, TODO): rf_settings_load() / rf_settings_save() with the §4.2 signatures.
 * They bind the device to rf_flash.c (XIP no-alloc reads, flash_safe_execute) and keep the boot
 * snapshot handed to core1; each is a one-line call of rf_settings_load_dev / rf_settings_save_dev.
 *
 * On flash: the 32 B record at offset 0 of its sector (copy A 0x1D0000, copy B 0x1D1000), followed by
 * 0xFF. A save erases the losing copy's sector and programs one 256 B page (record + 0xFF), so a cut
 * leaves that copy torn (CRC fails) and the other copy, the previous winner, still wins.
 *
 * Decisions [inf] (recorded in §15.2):
 *   - valid = magic + version == RF_SET_VERSION + len == 32 + CRC. A future version / longer record is
 *     NOT valid for this firmware (defaults win); field values are not range-checked here (consumers
 *     map unknown values to their defaults).
 *   - Legacy v1 records have zeros at 22, 23 and 25..27. Mode zero keeps
 *     the original boot self-test and default speed. USB flags stay at 24.
 *   - Both copies valid with the same seq (never written by rf_settings_save_dev): copy A wins. Two
 *     seqs exactly 2^31 apart compare as "b newer" (order-dependent; impossible: copies differ by 1).
 *   - No valid copy: defaults (seq 0); the first save writes copy A with seq 1.
 *   - Byte order: little-endian fields, explicit codec (rf_settings_encode / _decode); the struct is
 *     packed and both cores are LE, so the codec equals the in-memory layout. */
#ifndef RF_SETTINGS_H
#define RF_SETTINGS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_crc32.h"       /* rf_crc32(): §4.2 declares it here; it lives in its own module (P0 §15.1) */
#include "rf_flash_log.h"   /* rf_fl_err_t, rf_fl_dev_t, RF_FLASH_SET_A_OFF / _B_OFF */

#define RF_SET_MAGIC   0x31534652u    /* "RFS1" little-endian */
#define RF_SET_VERSION 1u
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t len;             /* sizeof(rf_settings_t) */
    uint32_t seq;             /* +1 per save; wrap-safe compare */
    uint8_t  transport;       /* 0 auto (FR-HOST-1), 1 UART, 2 I2C (rf_transport_t), 0xFF USB-only */
    uint8_t  uart_baud;       /* 0 = 921600 (default), 1 = 115200 */
    uint8_t  diag;            /* 0 auto (§6.6), 1 never, 2 always on UART TX */
    uint8_t  led_level;       /* rf_leds_brightness() */
    uint16_t boot_mode;       /* S10 Mode written at boot, 0 = none */
    uint16_t boot_rfconfig;
    uint16_t boot_tag_addr;
    uint8_t  led_mode;        /* 0 legacy, otherwise 1 + rf_led_effect_t */
    uint8_t  led_speed;       /* percent, including 0 = paused */
    uint8_t  usb_flags;
    uint8_t  led_rgb[3];      /* red, green, blue */
    uint32_t crc32;           /* IEEE reflected, init/xorout 0xFFFFFFFF, over bytes [0, 28) */
} rf_settings_t;              /* 32 bytes: 4+2+2+4+1+1+1+1+2+2+2+2+4 = 28, + crc32 = 32 */
_Static_assert(sizeof(rf_settings_t) == 32u, "settings record");
_Static_assert(offsetof(rf_settings_t, crc32) == 28u, "CRC covers [0, 28)");

#define RF_SET_REC_SIZE   32u
#define RF_SET_CRC_OFF    28u
/* Field values (§4.2 comments) */
#define RF_SET_TRANSPORT_AUTO 0u
#define RF_SET_TRANSPORT_UART 1u
#define RF_SET_TRANSPORT_I2C  2u
#define RF_SET_TRANSPORT_USB  0xFFu
#define RF_SET_BAUD_921600    0u
#define RF_SET_BAUD_115200    1u
#define RF_SET_DIAG_AUTO      0u
#define RF_SET_DIAG_NEVER     1u
#define RF_SET_DIAG_ALWAYS    2u
#define RF_SET_LED_DEFAULT    255u   /* rf_leds.h: default 255 = colours as given */
/* usb_flags bit 0: USB MSC function off (0 = on: defaults and settings saved by older firmware) */
#define RF_SET_USB_MSC_OFF    0x01u

/* Internal RF_OP_SETTINGS_SAVE modes (rq->a[0]; the host always uses 0): 1 / 2 read the active
 * record from flash and change only MSC (p = NULL). Mode 3 merges just the LED
 * fields from a lent settings snapshot. Mode 0 saves the lent 32 B shadow. */
#define RF_SET_SAVE_SHADOW        0u
#define RF_SET_SAVE_USB_MSC_ON    1u
#define RF_SET_SAVE_USB_MSC_OFF   2u
#define RF_SET_SAVE_RGB           3u

/* Copy indices (rf_settings_pick_copy / _target / _load_dev) */
#define RF_SET_COPY_A    0u
#define RF_SET_COPY_B    1u
#define RF_SET_COPY_NONE 0xFFu
static inline uint32_t rf_settings_copy_off(uint8_t copy)
{
    return copy == RF_SET_COPY_B ? RF_FLASH_SET_B_OFF : RF_FLASH_SET_A_OFF;
}

void                 rf_settings_defaults(rf_settings_t *s);      /* sealed, seq 0 */
void                 rf_settings_seal(rf_settings_t *s);          /* magic, version, len, crc */
bool                 rf_settings_valid(const rf_settings_t *s);   /* magic, version, len, crc */
void                 rf_settings_encode(const rf_settings_t *s, uint8_t out[RF_SET_REC_SIZE]);
void                 rf_settings_decode(const uint8_t in[RF_SET_REC_SIZE], rf_settings_t *s);  /* no check */
/* Wrap-safe "a is newer than b": (int32_t)(a - b) > 0. */
static inline bool   rf_settings_seq_newer(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }
const rf_settings_t *rf_settings_pick(const rf_settings_t *a, const rf_settings_t *b);  /* valid, highest
                                                    seq ((int32_t)(sa - sb) > 0); NULL if neither; a or b may be NULL */
uint8_t              rf_settings_pick_copy(const rf_settings_t *a, const rf_settings_t *b);  /* A / B / NONE */
/* Save target: the copy that is NOT the current winner (A when there is none), and the next seq
 * (winner seq + 1, wrapping; 1 when there is no winner). */
uint8_t              rf_settings_target(const rf_settings_t *a, const rf_settings_t *b, uint32_t *next_seq);

/* Over a flash device: read both copies, pick; *out = the winner or the defaults. Returns the copy. */
uint8_t              rf_settings_load_dev(const rf_fl_dev_t *dev, rf_settings_t *out);
/* Write s (content fields) to the target copy with seq = next; *saved (may be NULL) = the sealed record
 * as written (read back and checked). Returns RF_FL_VERIFY when the read-back record is not it. */
rf_fl_err_t          rf_settings_save_dev(const rf_fl_dev_t *dev, const rf_settings_t *s, rf_settings_t *saved);

static inline bool rf_settings_usb_msc_on(const rf_settings_t *s)
{
    return s == (const rf_settings_t *)0 || (s->usb_flags & RF_SET_USB_MSC_OFF) == 0u;
}
static inline void rf_settings_set_usb_msc(rf_settings_t *s, bool on)
{
    if (on) s->usb_flags &= (uint8_t)~RF_SET_USB_MSC_OFF;
    else s->usb_flags |= RF_SET_USB_MSC_OFF;
}

/* ---- M3-S2 integration (rf_settings_flash.c / rf_flash.c; NOT implemented in this commit) ---- */
const rf_settings_t *rf_settings_load(void);                    /* core0 boot, BEFORE core1 launch */
rf_fl_err_t          rf_settings_save(const rf_settings_t *s);  /* core0: seq = cur + 1; non-winner copy */

#endif /* RF_SETTINGS_H */
