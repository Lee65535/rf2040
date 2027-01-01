// SPDX-License-Identifier: MIT
#include <assert.h>

#include "capture_dma.h"

int main(void)
{
    const uintptr_t base = 0x20000000u;
    const uint32_t max = 4096u;

    assert(capture_dma_range_valid(base, max));
    assert(!capture_dma_range_valid(0u, max));
    assert(!capture_dma_range_valid(base, 0u));
    assert(!capture_dma_range_valid(base + 1u, max));
    assert(!capture_dma_range_valid(UINTPTR_MAX - 3u, 1u));
    assert(capture_dma_range_valid(UINTPTR_MAX - 7u, 1u));

    assert(capture_dma_words(base, base, max, true) == 0u);
    /* C2 bench captures where post-abort TRANS_COUNT read as zero. */
    assert(capture_dma_words(base, base + 4u, max, true) == 1u);
    assert(capture_dma_words(base, base + 409u * 4u, max, true) == 409u);
    assert(capture_dma_words(base, base + max * 4u, max, true) == max);
    assert(capture_dma_words(base, base + (max + 1u) * 4u, max, true) == RF_CAPTURE_DMA_INVALID);
    assert(capture_dma_words(base, base - 4u, max, true) == RF_CAPTURE_DMA_INVALID);
    assert(capture_dma_words(base, base + 5u, max, true) == RF_CAPTURE_DMA_INVALID);
    assert(capture_dma_words(base, base + 4u, max, false) == RF_CAPTURE_DMA_INVALID);

    uint32_t count;
    bool overflow;
    assert(capture_dma_result(0u, max, &count, &overflow) && count == 0u && !overflow);
    assert(capture_dma_result(409u, max, &count, &overflow) && count == 409u && !overflow);
    assert(capture_dma_result(max, max, &count, &overflow) && count == max && overflow);
    assert(!capture_dma_result(RF_CAPTURE_DMA_INVALID, max, &count, &overflow) && count == 0u && overflow);
    return 0;
}
