// SPDX-License-Identifier: MIT
/* Host link (docs/m3-design.md §6.5 FR-HOST-1, §6.6 [G-46]; M3-S4). core1 thread only, flash.
 *
 * Owns the UART host (uart_host.h) and its PN532 session (pn532_sess_*, src = RF_SRC_UART, HSU), the
 * lock policy (host_lock.h) and the diagnostics drain policy; implements the rf_core1 hooks
 * rf_hook_host_init / rf_hook_host_poll / rf_hook_host_rsp / rf_hook_log_sink / rf_hook_log_sink_on.
 *
 * init (settings snapshot):
 *   - transport 0xFF (USB only): no strap sampling, no UART PN532 session, the I2C slave disabled; the
 *     UART TX carries diagnostics unless diag = 1 (no PN532 host can exist on it) [§15.11 D-S4.6];
 *   - else rf_host_detect_boot() (static pin strap, §6.5: it takes precedence over the setting), then
 *     hl_init(transport, diag, strap); the UART host at 921600 (uart_baud 0) or 115200 (1); its init
 *     flushes the RX ring after the pin switch. A lock already decided (strap / fixed setting) is recorded with
 *     rf_host_lock() at the first poll, which also disables the I2C slave (rf_hook_i2c_disable, once)
 *     when the lock is not I2C or the setting is USB only: rf_core1_init starts the I2C slave AFTER
 *     host_link_init, because the strap sampling drives the I2C pins as SIO inputs [§15.11 D-S4.3].
 * poll (every core1 iteration):
 *   - rf_uart_host_poll (TX queue, RX error flags: any error = UART RX activity for §6.6);
 *   - ring bytes in 64 B chunks -> pn532_sess_rx while hl_uart_pn532 (listening, or locked to UART and
 *     diag != 2); a chunk not consumed because the session holds a frame (sent while lent) is kept and
 *     fed after the in-flight response; with the UART not serving PN532 (locked to I2C, diag 2) the
 *     bytes are dropped (no UART console is defined, §6.4 is CDC only) [§15.11 D-S4.7];
 *   - a ring overrun resets the frame parser (pn_rx_reset) unless a held frame waits;
 *   - the first valid PN532 frame locks UART (hl_on_uart_frame, rf_host_lock, I2C slave disabled); an
 *     I2C trigger noted by the I2C slave (host_link_i2c_note, ISR-safe) locks I2C; first lock wins.
 *     The edge classifier rf_host_detect_poll is not used: a frame / trigger is the proof (§6.5)
 *     [§15.11 D-S4.3]; M3-S3's slave driver calls host_link_i2c_note once per service call that
 *     committed a trigger (S3 + S4 merge, §15.12). Both in the same poll (e.g. both arrived during a
 *     flash park): the I2C note is taken first, so I2C wins the tie [§15.12];
 *   - SetSerialBaudRate: the session's baud (after the host's ACK) is applied once the TX side is idle.
 * rsp: RF_SRC_UART responses -> pn532_sess_rsp (host_link_rsp); RF_SRC_CDC ones -> rf_hook_cdc_rsp
 *   (rf_app_hooks.h: M3-S5's CDC session; default false). The CDC side reuses pn532_sess_* with its own
 *   instance (src RF_SRC_CDC, hsu false); a CDC /log mirror (§6.4) would be added to host_link_log_on /
 *   host_link_log_sink by S5 (the UART policy here is independent of it) [§15.11 D-S4.10].
 * Log sink (§6.6, §6.3): rf_core1 drains rf_log only while host_link_log_on() (so with the drain off the
 *   text stays in the rings for the I2C LogPort and CDC /log); each line gets the "# " prefix and one
 *   "\r\n" (the CR of the SDK stdio CRLF is dropped first);
 *   bytes go out only when the PN532 TX queue is empty (an ACK is never behind a log burst). A chunk
 *   already drained when the policy turns off is dropped [§15.11 D-S4.8]. Review fix (§15.11): the text
 *   goes out as log entries (rf_uart_host_write_log); when a host's first UART bytes (or the lock) turn
 *   the policy off, the entry being sent is aborted and a queued one dropped (rf_uart_host_drop_log)
 *   before the ACK is queued. What is already in the UART TX FIFO (<= 32 B) and the bytes sent before
 *   core1 saw the RX (<= one 1 ms poll) still reach the host: B6 records whether libnfc's first open
 *   after a reset trips over them (diag 1 avoids it). */
#ifndef HOST_LINK_H
#define HOST_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"      /* RF_RAMFUNC */
#include "rf_mailbox.h"
#include "rf_settings.h"
#include "regmap.h"
#include "host_lock.h"
#include "pn532_cmd.h"

typedef struct {
    uint32_t rx_bytes;        /* ring bytes read */
    uint32_t rx_dropped;      /* bytes read while the UART does not serve PN532 */
    uint32_t rx_errors;       /* UARTRIS error events */
    uint32_t overruns;        /* ring overruns (parser reset) */
    uint32_t baud_switches;   /* SetSerialBaudRate applied */
    uint32_t log_bytes;       /* diagnostics bytes queued (incl. prefixes) */
    uint32_t log_dropped;     /* drained bytes dropped (policy off) */
    uint32_t log_cut;         /* queued diagnostics bytes cut when the policy turned off (review fix) */
    uint32_t i2c_notes;
    uint8_t  uart_up;         /* the UART host runs (DMA channels claimed) */
    uint8_t  usb_only;
    uint8_t  i2c_off;         /* rf_hook_i2c_disable called (once) */
} host_link_stats_t;

void host_link_init(const rf_settings_t *st, rm_t *rm);
void host_link_poll(void);
bool host_link_rsp(const rf_rsp_t *rs);
void RF_RAMFUNC(host_link_i2c_note)(void);   /* ISR-safe, SRAM: an I2C trigger transaction was committed
                                                (M3-S3's slave ISR or thread calls it; FR-HOST-1 I2C lock) */
bool host_link_log_on(void);
uint32_t host_link_log_sink(const uint8_t *b, uint32_t n);

const hl_lock_t *host_link_lock(void);
const pn532_sess_t *host_link_uart_sess(void);
const host_link_stats_t *host_link_stats(void);

#endif /* HOST_LINK_H */
