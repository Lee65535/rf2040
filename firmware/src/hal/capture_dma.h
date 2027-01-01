// SPDX-License-Identifier: MIT
#ifndef CAPTURE_DMA_H
#define CAPTURE_DMA_H

#include <stdbool.h>
#include <stdint.h>

/* A valid linear 32-bit buffer can never hold this many words on RP2040.
 * Keep invalid captures distinct from a quiet window and a full buffer. */
#define RF_CAPTURE_DMA_INVALID UINT32_MAX

/* Linear 32-bit DMA advances WRITE_ADDR to the end of the destination. */
static inline bool __attribute__((always_inline))
capture_dma_range_valid(uintptr_t base, uint32_t max)
{
    return base != 0u && base % sizeof(uint32_t) == 0u && max != 0u &&
           max <= (UINTPTR_MAX - base) / sizeof(uint32_t);
}

static inline uint32_t __attribute__((always_inline))
capture_dma_words(uintptr_t base, uintptr_t write_addr, uint32_t max, bool idle)
{
    if (!idle || write_addr < base || write_addr % sizeof(uint32_t) != 0u) {
        return RF_CAPTURE_DMA_INVALID;
    }

    /* The arm path validates the base and capacity before DMA starts. */
    const uintptr_t words = (write_addr - base) / sizeof(uint32_t);
    return words <= max ? (uint32_t)words : RF_CAPTURE_DMA_INVALID;
}

/* A real full buffer is usable for diagnostics. An untrustworthy DMA
 * position invalidates every word and must fail the engine transfer. */
static inline bool __attribute__((always_inline))
capture_dma_result(uint32_t words, uint32_t max, uint32_t *count, bool *overflow)
{
    *overflow = words >= max;
    *count = words <= max ? words : 0u;
    return words <= max;
}

#endif
