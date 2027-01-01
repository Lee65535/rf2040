// SPDX-License-Identifier: MIT
/* Shared engine/protocol types (docs/m1-design.md §3). Pure C — no SDK
 * includes — so protocol codecs and RX decoders build on the host for
 * unit tests (tests/host). */
#ifndef RF_TYPES_H
#define RF_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* One TX step: hold `level` for `ticks` metronome units. Reader TX:
 * level 1 = carrier on, 0 = pause (carrier off). Tag TX (M2): level 1 =
 * load on. */
typedef struct {
    uint16_t ticks;   /* >= 1 */
    uint8_t  level;
    uint8_t  rsvd;
} rf_action_t;

/* Transceive status — maps 1:1 onto NFCStatus flags later (BEH-I2C-4). */
typedef enum {
    RF_OK = 0,
    RF_NORESP,       /* nothing received in the window */
    RF_TIMEOUT,      /* a bounded hardware wait expired (NFR-4) */
    RF_OVERFLOW,     /* capture buffer full before the window ended */
    RF_FRAMEERR,     /* bad SOF/EOF/Manchester symbol */
    RF_PARITYERR,
    RF_CRCERR,
    RF_COLLISION,    /* both Manchester halves modulated */
    RF_PARAM,        /* caller error (range, buffer size) */
    RF_FIELD_OFF,    /* reader op requested with the field off */
    RF_AUTHERR,      /* M2b: authentication failed: the card refused {nr}{ar} (no answer, or
                        an encrypted 4-bit NACK), or {at} was wrong */
    RF_NAK,          /* M2b: the PICC answered a 4-bit NAK */
} rf_status_t;

const char *rf_status_str(rf_status_t s);

/* M2a (docs/m2a-design.md §2.3): place a PURE function in SRAM on the
 * firmware build (the tag path decodes and answers inside the FDT budget,
 * FR-ARCH-2) while it stays an ordinary function on the host build.
 *   uint32_t RF_RAMFUNC(foo)(int x) { ... }
 * Same section naming as the SDK's __time_critical_func (pico/platform.h),
 * which the RP2040 linker script copies to SRAM. RF_RAMFUNC code must not
 * call libc (memcpy/memset/...), divide or take a modulo by a non-power-of-2,
 * or call any function that is not itself RF_RAMFUNC/static inline. */
#if defined(RF_FIRMWARE)
#define RF_RAMFUNC(name) __attribute__((noinline, section(".time_critical." #name))) name
#else
#define RF_RAMFUNC(name) name
#endif

/* M3-S8 (docs/m3-design.md §15.21): the ONE placement macro of the app-only SRAM moves. In the M3 app
 * image (RF2040_APP firmware build) the function goes to `.time_critical.<name>` (copied to SRAM by the
 * SDK linker script, like RF_RAMFUNC); everywhere else (the 18 demo images, the host tests) it expands
 * to the bare name, so those builds compile exactly what they compiled before. Unlike RF_RAMFUNC it adds
 * NO attribute but the section (no noinline): the moved function keeps its instruction body, which
 * tools/check_codegen_identity.py proves per function (`moved <name>` in tools/codegen_roots.txt: the
 * body equals the baseline's .text.<name> body; only section names differ: the function's own, and its
 * function-local read-only data such as a switch table, which GCC puts in the object's .rodata instead
 * of .rodata.<name> once the section is not .text.*). Every function marked with it must be listed
 * there (the codegen gate and build.sh's check_ramfunc --placed check both directions on the app images).
 * Moved: the FeliCa tag hook's frame path (S7a-2), the 14B CHINA_II frame hook, and the reader decode hot
 * loops (FeliCa, ISO 15693, Type A and Type B). Use: `uint8_t RF_APP_RAMFUNC(foo)(int x) { ... }`, on the line that held `foo`. */
#if defined(RF_FIRMWARE) && defined(RF2040_APP)
#define RF_APP_RAMFUNC(name) __attribute__((section(".time_critical." #name))) name
#else
#define RF_APP_RAMFUNC(name) name
#endif

#endif /* RF_TYPES_H */
