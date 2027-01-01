// SPDX-License-Identifier: MIT
/* Logging (docs/m3-design.md §3.9; M3-S1b). See rf_log.h. */
#include "rf_log.h"
#include "rf_app_cfg.h"
#include "rf_mailbox.h"   /* RF_MB_BARRIER, RF_MB_IRQ_SAVE / RESTORE */

#if defined(RF_FIRMWARE)
#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include "hardware/sync.h"
#define LOG_CORE() get_core_num()
#else
unsigned rf_log_host_core;
#define LOG_CORE() rf_log_host_core
#endif

_Static_assert((RF_LOG_RING_BYTES & (RF_LOG_RING_BYTES - 1u)) == 0u, "log ring: power of 2");
#define LOG_MASK (RF_LOG_RING_BYTES - 1u)
#define NOTE_N   16u      /* ISR notes (power of 2) */

typedef struct {
    volatile uint32_t head, tail;    /* free-running byte counters */
    uint8_t buf[RF_LOG_RING_BYTES];
} log_ring_t;

static log_ring_t s_ring[2];         /* [0] core0 (SPSC), [1] core1 (producers on core1, IRQs saved) */
static volatile uint32_t s_note[NOTE_N];
static volatile uint32_t s_note_head, s_note_tail;
static volatile uint32_t s_dropped;

static uint32_t ring_put(log_ring_t *r, const char *s, uint32_t n)
{
    const uint32_t h = r->head;
    if (n > RF_LOG_RING_BYTES - (h - r->tail)) {
        return 0u;
    }
    RF_MB_BARRIER();
    for (uint32_t i = 0; i < n; i++) {
        r->buf[(h + i) & LOG_MASK] = (uint8_t)s[i];
    }
    RF_MB_BARRIER();
    r->head = h + n;
    return n;
}

int rf_log_write(const char *s, int n)
{
    if (s == (const char *)0 || n <= 0) {
        return 0;
    }
    const unsigned core = LOG_CORE() != 0u ? 1u : 0u;
    uint32_t w;
    if (core == 0u) {
        w = ring_put(&s_ring[0], s, (uint32_t)n);
    } else {
        uint32_t irq = RF_MB_IRQ_SAVE();
        w = ring_put(&s_ring[1], s, (uint32_t)n);
        RF_MB_IRQ_RESTORE(irq);
    }
    if (w == 0u) {
        uint32_t irq = RF_MB_IRQ_SAVE();
        s_dropped = s_dropped + 1u;     /* each core counts its own drops; a torn count is diagnostics only */
        RF_MB_IRQ_RESTORE(irq);
        return 0;
    }
    return n;
}

void RF_RAMFUNC(rf_log_isr_note)(uint8_t code, uint16_t arg)
{
    uint32_t irq = RF_MB_IRQ_SAVE();
    const uint32_t h = s_note_head;
    if (h - s_note_tail < NOTE_N) {
        s_note[h & (NOTE_N - 1u)] = ((uint32_t)code << 16) | arg;
        s_note_head = h + 1u;
    } else {
        s_dropped = s_dropped + 1u;
    }
    RF_MB_IRQ_RESTORE(irq);
}

static inline __attribute__((always_inline)) uint32_t ring_take(log_ring_t *r, uint8_t *dst, uint32_t max)
{
    const uint32_t t = r->tail;
    uint32_t n = r->head - t;
    if (n > max) {
        n = max;
    }
    RF_MB_BARRIER();
    for (uint32_t i = 0; i < n; i++) {
        dst[i] = r->buf[(t + i) & LOG_MASK];
    }
    RF_MB_BARRIER();
    r->tail = t + n;
    return n;
}

uint32_t RF_RAMFUNC(rf_log_drain)(uint8_t *dst, uint32_t max)
{
    uint32_t irq = RF_MB_IRQ_SAVE();
    uint32_t n = ring_take(&s_ring[0], dst, max);
    n += ring_take(&s_ring[1], dst + n, max - n);
    RF_MB_IRQ_RESTORE(irq);
    return n;
}

uint8_t RF_RAMFUNC(rf_log_port_byte)(void)
{
    uint8_t b = 0u;
    return rf_log_drain(&b, 1u) == 1u ? b : (uint8_t)0u;
}

uint32_t rf_log_dropped(void)
{
    return s_dropped;
}

uint32_t rf_log_pending(void)
{
    return (s_ring[0].head - s_ring[0].tail) + (s_ring[1].head - s_ring[1].tail);
}

static char hex1(uint32_t v)
{
    v &= 0xFu;
    return (char)(v < 10u ? '0' + v : 'A' + v - 10u);
}

void rf_log_service(void)
{
    while (s_note_head != s_note_tail) {
        const uint32_t t = s_note_tail;
        const uint32_t v = s_note[t & (NOTE_N - 1u)];
        char line[11] = { '!', 'n', ' ', hex1(v >> 20), hex1(v >> 16), ' ',
                          hex1(v >> 12), hex1(v >> 8), hex1(v >> 4), hex1(v), '\n' };
        uint32_t irq = RF_MB_IRQ_SAVE();
        s_note_tail = t + 1u;
        if (ring_put(&s_ring[1], line, sizeof line) == 0u) {
            s_dropped = s_dropped + 1u;
        }
        RF_MB_IRQ_RESTORE(irq);
    }
}

#if defined(RF_FIRMWARE)
static void log_out_chars(const char *buf, int len)
{
    (void)rf_log_write(buf, len);
}

static stdio_driver_t s_log_driver = {
    .out_chars = log_out_chars,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = PICO_STDIO_DEFAULT_CRLF,
#endif
};

void rf_log_init(void)
{
    stdio_set_driver_enabled(&s_log_driver, true);
}
#else
void rf_log_init(void)
{
    rf_log_reset();
}

void rf_log_reset(void)
{
    for (unsigned i = 0; i < 2u; i++) {
        s_ring[i].head = 0u;
        s_ring[i].tail = 0u;
    }
    s_note_head = s_note_tail = 0u;
    s_dropped = 0u;
}
#endif
