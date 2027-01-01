/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/dma.h" for the fwtests that compile src/host/uart_host.c (M3-S4): channel
 * registers with the pico-sdk member names (addresses are host pointers, so the address registers are
 * uintptr_t wide), the CTRL bit layout of the RP2040 datasheet (DMA CHx_CTRL_TRIG) and the SDK's
 * channel_config_* helpers over it. Transfers (DREQ pacing, ring wrap, chaining, a write to
 * AL1_TRANS_COUNT_TRIG retriggering a channel) are the model in tests/host/mock_uart_dma.c. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "pico.h"

typedef struct {
    volatile uintptr_t read_addr, write_addr;
    volatile uint32_t  transfer_count, ctrl_trig, al1_ctrl;
    volatile uintptr_t al1_read_addr, al1_write_addr;
    volatile uint32_t  al1_transfer_count_trig;
} dma_channel_hw_t;

#define NUM_DMA_CHANNELS 12u
#define DREQ_FORCE       63u

#define DMA_CH0_CTRL_TRIG_EN_BITS         0x00000001u
#define DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB   2u
#define DMA_CH0_CTRL_TRIG_DATA_SIZE_BITS  0x0000000cu
#define DMA_CH0_CTRL_TRIG_INCR_READ_BITS  0x00000010u
#define DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS 0x00000020u
#define DMA_CH0_CTRL_TRIG_RING_SIZE_LSB   6u
#define DMA_CH0_CTRL_TRIG_RING_SIZE_BITS  0x000003c0u
#define DMA_CH0_CTRL_TRIG_RING_SEL_BITS   0x00000400u
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB    11u
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS   0x00007800u
#define DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB    15u
#define DMA_CH0_CTRL_TRIG_TREQ_SEL_BITS   0x001f8000u
#define DMA_CH0_CTRL_TRIG_BUSY_BITS       0x01000000u

enum dma_channel_transfer_size { DMA_SIZE_8 = 0, DMA_SIZE_16 = 1, DMA_SIZE_32 = 2 };
typedef struct { uint32_t ctrl; } dma_channel_config;

static inline void mock_dma_cfg_set(dma_channel_config *c, uint32_t bits, uint32_t v)
{
    c->ctrl = (c->ctrl & ~bits) | (v & bits);
}
static inline void channel_config_set_read_increment(dma_channel_config *c, bool incr)
{
    mock_dma_cfg_set(c, DMA_CH0_CTRL_TRIG_INCR_READ_BITS, incr ? DMA_CH0_CTRL_TRIG_INCR_READ_BITS : 0u);
}
static inline void channel_config_set_write_increment(dma_channel_config *c, bool incr)
{
    mock_dma_cfg_set(c, DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS, incr ? DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS : 0u);
}
static inline void channel_config_set_dreq(dma_channel_config *c, uint dreq)
{
    mock_dma_cfg_set(c, DMA_CH0_CTRL_TRIG_TREQ_SEL_BITS, (uint32_t)dreq << DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB);
}
static inline void channel_config_set_chain_to(dma_channel_config *c, uint ch)
{
    mock_dma_cfg_set(c, DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS, (uint32_t)ch << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB);
}
static inline void channel_config_set_transfer_data_size(dma_channel_config *c, enum dma_channel_transfer_size s)
{
    mock_dma_cfg_set(c, DMA_CH0_CTRL_TRIG_DATA_SIZE_BITS, (uint32_t)s << DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB);
}
static inline void channel_config_set_ring(dma_channel_config *c, bool write, uint size_bits)
{
    mock_dma_cfg_set(c, DMA_CH0_CTRL_TRIG_RING_SIZE_BITS | DMA_CH0_CTRL_TRIG_RING_SEL_BITS,
                     ((uint32_t)size_bits << DMA_CH0_CTRL_TRIG_RING_SIZE_LSB) |
                         (write ? DMA_CH0_CTRL_TRIG_RING_SEL_BITS : 0u));
}
/* SDK default: read increment, no write increment, DREQ_FORCE, chain to itself, 32-bit, no ring, enabled */
static inline dma_channel_config dma_channel_get_default_config(uint ch)
{
    dma_channel_config c = { 0u };
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, DREQ_FORCE);
    channel_config_set_chain_to(&c, ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_ring(&c, false, 0u);
    c.ctrl |= DMA_CH0_CTRL_TRIG_EN_BITS;
    return c;
}

/* model (tests/host/mock_uart_dma.c) */
dma_channel_hw_t *dma_channel_hw_addr(uint ch);
int  dma_claim_unused_channel(bool required);
void dma_channel_unclaim(uint ch);
void dma_channel_configure(uint ch, const dma_channel_config *c, volatile void *write_addr,
                           const volatile void *read_addr, uint transfer_count, bool trigger);
bool dma_channel_is_busy(uint ch);
void dma_channel_abort(uint ch);   /* model: the channel stops at once (BUSY clear), TRANS_COUNT keeps the rest */
void dma_channel_transfer_from_buffer_now(uint ch, const volatile void *read_addr, uint32_t transfer_count);
