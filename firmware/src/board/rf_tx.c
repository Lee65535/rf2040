// SPDX-License-Identifier: MIT
/* Reader PWM counts in net order, independent of the module pin swap.
 * A high before a, B high from b. Wider both-low gaps reduce drive. */
#include "rf_tx.h"
#include "rf2040_pins.h"

static const rf_tx_profile_t levels[] = {
    [RF_TX_FULL] = {RF_CARRIER_LEVEL, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A, RF_CARRIER_ASK_CC_B},
#if RF_SYS_PER_FC == 10
    [RF_TX_HIGH] = {4, 6, 3, 7},
    [RF_TX_MID]  = {3, 7, 2, 7},
    [RF_TX_LOW]  = {2, 7, 2, 8},
#else
    [RF_TX_HIGH] = {10, 15, 8, 17},
    [RF_TX_MID]  = {8, 17, 7, 18},
    [RF_TX_LOW]  = {6, 19, 5, 20},
#endif
};

static rf_tx_level_t requested;
static struct { uint8_t a, b; } overrides[RF_TX_LOW + 1];

void rf_tx_reset(void)
{
    requested = RF_TX_FULL;
    for (unsigned i = 0; i <= RF_TX_LOW; ++i)
        overrides[i].a = overrides[i].b = 0;
}

void rf_tx_request(rf_tx_level_t level) { requested = level; }
rf_tx_level_t rf_tx_requested(void) { return requested; }

bool rf_ask_valid(unsigned level, unsigned a, unsigned b)
{
    if (level > RF_TX_LOW) return false;
    const rf_tx_profile_t *p = &levels[level];
    return a > 0 && a <= p->a && b >= p->b && b < RF_SYS_PER_FC &&
           (a < p->a || b > p->b);
}

void rf_ask_request(rf_tx_level_t level, unsigned a, unsigned b)
{
    if ((unsigned)level > RF_TX_LOW || ((a || b) && !rf_ask_valid(level, a, b))) return;
    overrides[level].a = (uint8_t)a;
    overrides[level].b = (uint8_t)b;
}

bool rf_ask_manual(rf_tx_level_t level)
{
    return (unsigned)level <= RF_TX_LOW && overrides[level].a != 0;
}

rf_tx_profile_t rf_tx_profile(rf_tx_level_t level)
{
    if ((unsigned)level > RF_TX_LOW) level = RF_TX_FULL;
    rf_tx_profile_t p = levels[level];
    if (rf_ask_manual(level)) {
        p.ask_a = overrides[level].a;
        p.ask_b = overrides[level].b;
    }
    return p;
}
