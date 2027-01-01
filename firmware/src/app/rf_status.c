// SPDX-License-Identifier: MIT
/* Status slot instance and accessors (docs/m3-design.md §3.2; M3-S1b). See rf_status.h. */
#include "rf_status.h"

#if defined(RF_FIRMWARE)
#include "hardware/gpio.h"
#include "hardware/sync.h"

static spin_lock_t *s_lock;
static int s_pin = -1;
#define ST_LOCK()       spin_lock_blocking(s_lock)
#define ST_UNLOCK(save) spin_unlock(s_lock, (save))
/* gpio_put is static inline (SIO set / clear): SRAM-safe */
#define ST_PIN(on)      do { if (s_pin >= 0) gpio_put((uint)s_pin, (on)); } while (0)
#else /* host */
#include <stdatomic.h>

static atomic_flag s_lockf = ATOMIC_FLAG_INIT;
int rf_status_host_pin;
unsigned rf_status_host_early_calls;
static inline uint32_t st_lock_(void)
{
    while (atomic_flag_test_and_set_explicit(&s_lockf, memory_order_acquire)) {
    }
    return 0u;
}
static inline void st_unlock_(uint32_t s)
{
    (void)s;
    atomic_flag_clear_explicit(&s_lockf, memory_order_release);
}
#define ST_LOCK()       st_lock_()
#define ST_UNLOCK(save) st_unlock_(save)
#define ST_PIN(on)      (rf_status_host_pin = (on) ? 1 : 0)
#endif

rf_status_slot_t rf_status_slot;

/* Re-derive BUSY (bit 0x8000 is never stored; the pin follows the derived value), inside the lock. */
static inline void st_derive_(void)
{
    ST_PIN(rf_status_busy_derive(&rf_status_slot));
}

void rf_status_init(int busy_pin)
{
#if defined(RF_FIRMWARE)
    if (s_lock == (spin_lock_t *)0) {
        s_lock = spin_lock_instance((uint)spin_lock_claim_unused(true));
    }
    s_pin = busy_pin;
    if (busy_pin >= 0) {
        gpio_init((uint)busy_pin);
        gpio_put((uint)busy_pin, false);
        gpio_set_dir((uint)busy_pin, GPIO_OUT);
    }
#else
    (void)busy_pin;
    rf_status_host_early_calls = 0u;
#endif
    uint32_t s = ST_LOCK();
    volatile uint8_t *p = (volatile uint8_t *)&rf_status_slot;
    for (uint32_t i = 0; i < sizeof rf_status_slot; i++) {
        p[i] = 0u;
    }
    st_derive_();
    ST_UNLOCK(s);
}

/* Field-by-field copy (no struct assignment: no memcpy call from the SRAM function). */
void RF_RAMFUNC(rf_status_get)(rf_status_slot_t *out)
{
    uint32_t s = ST_LOCK();
    const rf_status_slot_t *v = &rf_status_slot;
    out->nfc_status = rf_status_nfc_read(v);
    out->rx_len = v->rx_len;
    out->ep_write = v->ep_write;
    out->rx_last_bits = v->rx_last_bits;
    out->c0_state = v->c0_state;
    out->pers = v->pers;
    out->i2c_posted = v->i2c_posted;
    out->seq_done[0] = v->seq_done[0];
    out->seq_done[1] = v->seq_done[1];
    out->seq_done[2] = v->seq_done[2];
    out->seq_done[3] = v->seq_done[3];
    out->busy_hold = v->busy_hold;
    out->busy_early = v->busy_early;
    out->c0_idle = v->c0_idle;
    out->msc_dirty = v->msc_dirty;
    out->sniff_bytes = v->sniff_bytes;
    out->heartbeat0 = v->heartbeat0;
    out->activity = v->activity;
    ST_UNLOCK(s);
}
_Static_assert(RF_SRC_N == 4, "rf_status_get copies four seq_done entries");

bool rf_status_busy_post(uint16_t seq, uint8_t ep_write)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.i2c_posted = seq;
    rf_status_slot.ep_write = ep_write;
    st_derive_();
    ST_UNLOCK(s);
    return true;
}

void rf_status_busy_undo(uint16_t seq)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.i2c_posted = (uint16_t)(seq - 1u);
    st_derive_();
    ST_UNLOCK(s);
}

void RF_RAMFUNC(rf_status_busy_early)(bool on)
{
    uint32_t s = ST_LOCK();
#if !defined(RF_FIRMWARE)
    rf_status_host_early_calls++;
#endif
    rf_status_slot.busy_early = on ? 1u : 0u;
    st_derive_();
    ST_UNLOCK(s);
}

void rf_status_done(rf_src_t src, uint16_t seq, bool publish, uint16_t nfc_status, uint16_t rx_len,
                    uint8_t rx_last_bits)
{
    rf_status_done_ep(src, seq, publish, nfc_status, rx_len, rx_last_bits, false);
}

void rf_status_done_ep(rf_src_t src, uint16_t seq, bool publish, uint16_t nfc_status, uint16_t rx_len,
                       uint8_t rx_last_bits, bool ep_done)
{
    if ((uint32_t)src >= RF_SRC_N) return;
    uint32_t s = ST_LOCK();
    rf_status_slot.seq_done[src] = seq;
    /* S1 review fix: EpWrite 1 -> 0 in the same critical section as seq_done (BUSY off), §5.8 step 4/5;
     * the regmap returns the slot's ep_write while its ep_seq is set, which only core1 clears later */
    if (ep_done && src == RF_SRC_I2C && rf_status_slot.ep_write == 1u) rf_status_slot.ep_write = 0u;
    if (src == RF_SRC_I2C && publish) {
        rf_status_slot.nfc_status = (uint16_t)(nfc_status & (uint16_t)~RF_STATUS_BUSY);
        rf_status_slot.rx_len = rx_len;
        rf_status_slot.rx_last_bits = rx_last_bits;
    }
    st_derive_();
    ST_UNLOCK(s);
}

void rf_status_clear(void)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.nfc_status = 0u;
    st_derive_();
    ST_UNLOCK(s);
}

void rf_status_hold(bool on)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.busy_hold = on ? 1u : 0u;
    st_derive_();
    ST_UNLOCK(s);
}

void rf_status_beat(void)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.heartbeat0++;
    ST_UNLOCK(s);
}

void rf_status_idle(bool idle)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.c0_idle = idle ? 1u : 0u;
    ST_UNLOCK(s);
}

void rf_status_publish(uint16_t nfc_status, uint16_t rx_len)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.nfc_status = (uint16_t)(nfc_status & (uint16_t)~RF_STATUS_BUSY);
    rf_status_slot.rx_len = rx_len;
    st_derive_();
    ST_UNLOCK(s);
}

void rf_status_c0(uint8_t c0_state, uint8_t pers)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.c0_state = c0_state;
    rf_status_slot.pers = pers;
    ST_UNLOCK(s);
}

void rf_status_sniff_bytes(uint16_t n)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.sniff_bytes = n;
    ST_UNLOCK(s);
}

void rf_status_msc_dirty(bool dirty)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.msc_dirty = dirty ? 1u : 0u;
    ST_UNLOCK(s);
}

void rf_status_activity(uint32_t add)
{
    uint32_t s = ST_LOCK();
    rf_status_slot.activity += add;
    ST_UNLOCK(s);
}
