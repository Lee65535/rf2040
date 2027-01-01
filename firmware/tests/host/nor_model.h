// SPDX-License-Identifier: MIT
/* In-memory NOR flash model implementing rf_fl_dev_t (src/store/rf_flash_log.h) for the M3 storage
 * host tests (test_settings.c, test_flash_logs.c). Header-only (static functions), included by one
 * test each.
 *
 * NOR semantics: erase sets a 4 KB sector to 0xFF, program ANDs bytes in (0xFF leaves flash unchanged).
 * Power cut: nor.cut_op = n (1-based) cuts the n-th write op (write_sector or program):
 *   - write_sector: nor.cut_erase_bytes >= 0 -> the erase is interrupted after that many bytes were
 *     erased (the rest of the sector keeps its old content), nothing programmed; otherwise the erase
 *     completes and only the first nor.cut_bytes bytes of src are programmed;
 *   - program: only the first nor.cut_bytes bytes of src are programmed.
 * After a cut the device is dead: every later op returns RF_FL_LOCKOUT and changes nothing, until
 * nor_reboot(). nor.stuck_off >= 0 forces that byte's bit 0 to stay 1 on program (a verify failure). */
#ifndef NOR_MODEL_H
#define NOR_MODEL_H

#include <stdint.h>
#include <string.h>

#include "rf_flash_log.h"

#define NOR_SIZE RF_FLASH_SIZE_MIN

typedef struct {
    uint8_t  mem[NOR_SIZE];
    uint32_t ops;            /* write ops attempted (write_sector + program) */
    uint32_t erases, programs;
    uint32_t cut_op;         /* 0 = no cut */
    int32_t  cut_bytes;
    int32_t  cut_erase_bytes;   /* -1 = erase completes */
    int32_t  stuck_off;      /* -1 = none */
    int      dead;
    uint32_t erase_count[NOR_SIZE / RF_FLASH_SECTOR];
} nor_t;

static nor_t nor;

static void nor_reset(void)
{
    memset(nor.mem, 0xFF, sizeof nor.mem);
    nor.ops = nor.erases = nor.programs = 0;
    nor.cut_op = 0;
    nor.cut_bytes = 0;
    nor.cut_erase_bytes = -1;
    nor.stuck_off = -1;
    nor.dead = 0;
    memset(nor.erase_count, 0, sizeof nor.erase_count);
}

static void nor_reboot(void)
{
    nor.dead = 0;
    nor.cut_op = 0;
    nor.cut_erase_bytes = -1;
}

static const uint8_t *nor_ptr(void *ctx, uint32_t off)
{
    (void)ctx;
    if (off >= NOR_SIZE) return nor.mem;   /* tests never ask; keeps ASan quiet if one does */
    return nor.mem + off;
}

static void nor_prog_bytes(uint32_t off, const uint8_t *src, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        uint8_t v = src[i];
        if (nor.stuck_off >= 0 && off + i == (uint32_t)nor.stuck_off) v |= 1u;
        nor.mem[off + i] &= v;
    }
}

static rf_fl_err_t nor_write_sector(void *ctx, uint32_t off, const uint8_t *src, uint32_t len)
{
    (void)ctx;
    if (nor.dead) return RF_FL_LOCKOUT;
    if ((off % RF_FLASH_SECTOR) || off >= NOR_SIZE || (len % RF_FLASH_PAGE) || len > RF_FLASH_SECTOR)
        return RF_FL_RANGE;
    if (src >= nor.mem && src < nor.mem + NOR_SIZE) return RF_FL_RANGE;   /* §4.1 rule 2 */
    nor.ops++;
    int cut = (nor.cut_op != 0 && nor.ops == nor.cut_op);
    nor.erases++;
    nor.erase_count[off / RF_FLASH_SECTOR]++;
    if (cut && nor.cut_erase_bytes >= 0) {
        uint32_t k = (uint32_t)nor.cut_erase_bytes;
        if (k > RF_FLASH_SECTOR) k = RF_FLASH_SECTOR;
        memset(nor.mem + off, 0xFF, k);
        nor.dead = 1;
        return RF_FL_LOCKOUT;
    }
    memset(nor.mem + off, 0xFF, RF_FLASH_SECTOR);
    uint32_t n = len;
    if (cut && (uint32_t)nor.cut_bytes < n) n = (uint32_t)nor.cut_bytes;
    if (len) nor.programs++;
    nor_prog_bytes(off, src, n);
    if (cut) { nor.dead = 1; return RF_FL_LOCKOUT; }
    return RF_FL_OK;
}

static rf_fl_err_t nor_program(void *ctx, uint32_t off, const uint8_t *src, uint32_t len)
{
    (void)ctx;
    if (nor.dead) return RF_FL_LOCKOUT;
    if ((off % RF_FLASH_PAGE) || (len % RF_FLASH_PAGE) || len == 0 || off + len > NOR_SIZE ||
        (off / RF_FLASH_SECTOR) != ((off + len - 1u) / RF_FLASH_SECTOR))
        return RF_FL_RANGE;
    nor.ops++;
    nor.programs++;
    int cut = (nor.cut_op != 0 && nor.ops == nor.cut_op);
    uint32_t n = len;
    if (cut && (uint32_t)nor.cut_bytes < n) n = (uint32_t)nor.cut_bytes;
    nor_prog_bytes(off, src, n);
    if (cut) { nor.dead = 1; return RF_FL_LOCKOUT; }
    return RF_FL_OK;
}

static const rf_fl_dev_t nor_dev = { nor_ptr, nor_write_sector, nor_program, 0 };

/* Deterministic PRNG for the tests (xorshift32). */
static uint32_t nor_rng = 0x12345678u;
static uint32_t nor_rand(void)
{
    uint32_t x = nor_rng;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return nor_rng = x;
}

#endif /* NOR_MODEL_H */
