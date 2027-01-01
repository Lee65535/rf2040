// SPDX-License-Identifier: MIT
#ifndef RF_TX_H
#define RF_TX_H

#include <stdbool.h>
#include <stdint.h>

/* C2 reader bench profiles. Only core0 changes the request. A takeover
 * may inherit a running field, so defer PWM changes until field start. */
typedef enum { RF_TX_FULL, RF_TX_HIGH, RF_TX_MID, RF_TX_LOW } rf_tx_level_t;
typedef struct { uint8_t a, b, ask_a, ask_b; } rf_tx_profile_t;
rf_tx_profile_t rf_tx_profile(rf_tx_level_t level);
bool rf_ask_valid(unsigned level, unsigned a, unsigned b);
bool rf_ask_manual(rf_tx_level_t level);
void rf_ask_request(rf_tx_level_t level, unsigned a, unsigned b); /* 0,0 restores defaults */
void rf_tx_reset(void);
void rf_tx_request(rf_tx_level_t level);
rf_tx_level_t rf_tx_requested(void);
void rf_tx_apply(void);

#endif
