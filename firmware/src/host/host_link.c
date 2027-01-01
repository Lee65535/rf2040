// SPDX-License-Identifier: MIT
/* Host link (docs/m3-design.md §6.5, §6.6; M3-S4). See host_link.h. core1 thread only, flash. */
#include "host_link.h"

#include "uart_host.h"
#include "pn532_frame.h"
#include "rf_app_hooks.h"
#include "rf_core1.h"
#include "rf_log.h"
#include "hal/rf_host_detect.h"

#define HL_CHUNK     64u                  /* ring bytes per read */
#define HL_READS_MAX 8u                   /* chunks per poll (512 B: > one extended frame + ACK) */
#define HL_LOG_OUT   512u                 /* one TX entry; a 64 B drain chunk expands to <= 256 B */
_Static_assert(PN532_ACK_LEN + PN532_FRAME_MAX <= RF_UART_TXQ_BYTES, "one PN532 exchange fits a TX slot");

static hl_lock_t s_hl;
static pn532_sess_t s_sess;
static host_link_stats_t S;
static uint8_t s_rx[HL_CHUNK];
static uint32_t s_rx_n, s_rx_off;         /* s_rx[s_rx_off, s_rx_n): read, not yet consumed by the session */
static uint8_t s_parser_reset;            /* an overrun: reset the frame parser before the next fresh bytes */
static uint32_t s_baud_pending;
static volatile uint8_t s_i2c_note;
static uint8_t s_bol = 1u;                /* the log sink is at the start of a line */
static uint8_t s_diag;                    /* settings diag (USB-only policy) */
static uint8_t s_log_out[HL_LOG_OUT];
static uint8_t s_log_was_on;              /* host_link_log_on() at the last policy check */

/* ---------------------------------------------------------------- session io (pn532_sess_io_t) */
static bool io_post(void *ctx, const rf_req_t *rq) { (void)ctx; return rf_mb_req_push(RF_LANE_REQ, rq); }
static void io_abort_upto(void *ctx, uint8_t src, uint16_t seq) { (void)ctx; rf_mb_abort_upto((rf_src_t)src, seq); }
static uint16_t io_next_seq(void *ctx, uint8_t src) { (void)ctx; return rf_mb_next_seq((rf_src_t)src); }
static bool io_send(void *ctx, uint8_t src, const uint8_t *b, uint16_t n)
{
    (void)ctx;
    (void)src;
    return rf_uart_host_write(b, n);
}
static const pn532_sess_io_t s_io = {
    .ctx = (void *)0, .post = io_post, .abort_upto = io_abort_upto, .next_seq = io_next_seq, .send = io_send,
};

/* ---------------------------------------------------------------- lock bookkeeping */
static void lock_apply(void)
{
    /* the I2C slave goes off once the lock says so (UART / SPI->UART lock, USB only). Applied here, at the
     * first poll at the latest, not in init: rf_core1_init starts the I2C slave after host_link_init
     * (rf_host_detect_boot drives the I2C pins as SIO inputs, so the slave must claim them afterwards). */
    if (!S.i2c_off && (S.usb_only || !hl_i2c_enabled(&s_hl))) {
        rf_hook_i2c_disable();
        S.i2c_off = 1u;
    }
    const rf_transport_t t = hl_take_locked(&s_hl);
    if (t == RF_TRANSPORT_NONE) return;
    rf_host_lock(t);
    if (s_hl.spi_fallback) {
        static const char m[] = "host: SPI not built (M3), UART\n";
        (void)rf_log_write(m, (int)sizeof m - 1);
        s_hl.spi_fallback = 0u;
    }
}

/* SRAM (RF_RAMFUNC): M3-S3's I2C slave service calls it (ISR, park pass or thread poll; a strict
 * --no-flash-data check_ramfunc host root in build.sh since the S3 + S4 merge, §15.12) */
void RF_RAMFUNC(host_link_i2c_note)(void)
{
    s_i2c_note = 1u;
}

void host_link_init(const rf_settings_t *st, rm_t *rm)
{
    rf_settings_t def;
    if (st == (const rf_settings_t *)0) {
        rf_settings_defaults(&def);
        st = &def;
    }
    S = (host_link_stats_t){ 0 };   /* i2c_off 0: the first poll disables the slave if the lock says so */
    s_rx_n = s_rx_off = 0u;
    s_parser_reset = 0u;
    s_baud_pending = 0u;
    s_i2c_note = 0u;
    s_bol = 1u;
    s_diag = st->diag;
    pn532_sess_init(&s_sess, (uint8_t)RF_SRC_UART, true, &s_io, rm);
    if (st->transport == 0xFFu) {               /* USB only: no UART / I2C host (D-S4.6) */
        S.usb_only = 1u;
        hl_init(&s_hl, 0u, st->diag, RF_TRANSPORT_NONE);
    } else {
        const rf_transport_t strap = rf_host_detect_boot();
        hl_init(&s_hl, st->transport, st->diag, strap);   /* a strap / fixed setting locks here; the first
                                                             poll records it (lock_apply) */
    }
    const uint32_t baud = st->uart_baud == 1u ? RF_UART_BAUD_SLOW : RF_UART_BAUD_DEFAULT;
    S.uart_up = rf_uart_host_init(baud) ? 1u : 0u;   /* ends with rf_uart_host_flush_rx (pin-switch garbage) */
    s_log_was_on = host_link_log_on() ? 1u : 0u;
}

static bool uart_pn532(void) { return !S.usb_only && hl_uart_pn532(&s_hl); }

/* Review fix (§15.11): when UART RX (or the lock it brings) turns the §6.6 drain off, the text already on
 * its way out is cut at once (rf_uart_host_drop_log: TX DMA aborted, a queued log entry dropped), before
 * this poll queues the host's ACK. Called after every hl_on_* below. */
static void log_policy_check(void)
{
    const uint8_t on = host_link_log_on() ? 1u : 0u;
    if (s_log_was_on && !on) S.log_cut += rf_uart_host_drop_log();
    s_log_was_on = on;
}

void host_link_poll(void)
{
    if (s_i2c_note) {
        s_i2c_note = 0u;
        S.i2c_notes++;
        if (!S.usb_only) (void)hl_on_i2c_trigger(&s_hl);
        log_policy_check();
    }
    if (S.uart_up) {
        const uint32_t ev = rf_uart_host_poll();
        if (ev != 0u) {
            S.rx_errors += ev;
            hl_on_uart_rx(&s_hl);
            log_policy_check();
        }
        const bool ready = pn532_sess_poll(&s_sess);
        for (uint32_t r = 0; ready && r < HL_READS_MAX; r++) {
            if (s_rx_off == s_rx_n) {
                uint8_t fl = 0u;
                s_rx_off = 0u;
                s_rx_n = rf_uart_host_read(s_rx, HL_CHUNK, &fl);
                if (fl & RF_UART_OVERRUN) {
                    S.overruns++;
                    s_parser_reset = 1u;
                    hl_on_uart_rx(&s_hl);
                }
                if (s_rx_n != 0u) {
                    S.rx_bytes += s_rx_n;
                    hl_on_uart_rx(&s_hl);
                }
                log_policy_check();            /* before the session can queue an ACK */
                if (s_rx_n == 0u) break;
            }
            if (!uart_pn532()) {
                S.rx_dropped += s_rx_n - s_rx_off;
                s_rx_off = s_rx_n;
                continue;
            }
            if (s_parser_reset && !s_sess.held) {
                pn_rx_reset(&s_sess.rx);
                s_parser_reset = 0u;
            }
            const uint32_t f0 = s_sess.frames;
            /* Any byte may complete a command (ACK + reply) or a NACK (replay). Stop before
             * consuming it if TX is full. An RF command keeps its reply space until completion:
             * while it is in flight the session can only abort it or hold a replacement. */
            while (s_rx_off < s_rx_n && rf_uart_host_tx_room(PN532_ACK_LEN + PN532_FRAME_MAX)) {
                if (pn532_sess_rx(&s_sess, &s_rx[s_rx_off], 1u) == 0u) break;
                s_rx_off++;
            }
            if (s_sess.frames != f0) {
                (void)hl_on_uart_frame(&s_hl);
                log_policy_check();
            }
            if (s_rx_off != s_rx_n) break;      /* TX pressure or a held frame: resume next poll */
        }
        const uint32_t b = pn532_sess_take_baud(&s_sess);
        if (b != 0u) s_baud_pending = b;
        if (s_baud_pending != 0u && rf_uart_host_set_baud(s_baud_pending) != 0u) {
            s_baud_pending = 0u;
            S.baud_switches++;
        }
    }
    lock_apply();
}

bool host_link_rsp(const rf_rsp_t *rs)
{
    if (rs->src != (uint8_t)RF_SRC_UART) return false;
    return pn532_sess_rsp(&s_sess, rs);
}

/* ---------------------------------------------------------------- diagnostics (§6.6) */
bool host_link_log_on(void)
{
    if (!S.uart_up) return false;
    if (S.usb_only) return s_diag != 1u;
    return hl_diag_uart(&s_hl);
}

uint32_t host_link_log_sink(const uint8_t *b, uint32_t n)
{
    if (!host_link_log_on()) {                  /* policy off: drop what was already drained */
        S.log_dropped += n;
        return n;
    }
    if (!rf_uart_host_tx_empty()) return 0u;    /* PN532 traffic first */
    const uint8_t bol0 = s_bol;
    uint32_t o = 0u, i = 0u;
    while (i < n && o + 4u <= HL_LOG_OUT) {
        const uint8_t c = b[i++];
        if (c == '\r') continue;               /* the SDK stdio CRLF (rf_log driver): one CRLF per line below */
        if (s_bol) {
            s_log_out[o++] = '#';
            s_log_out[o++] = ' ';
            s_bol = 0u;
        }
        if (c == '\n') {
            s_log_out[o++] = '\r';
            s_bol = 1u;
        }
        s_log_out[o++] = c;
    }
    if (o != 0u && !rf_uart_host_write_log(s_log_out, o)) {
        s_bol = bol0;
        return 0u;
    }
    S.log_bytes += o;
    return i;
}

const hl_lock_t *host_link_lock(void) { return &s_hl; }
const pn532_sess_t *host_link_uart_sess(void) { return &s_sess; }
const host_link_stats_t *host_link_stats(void) { return &S; }

/* ---------------------------------------------------------------- rf_core1 hooks (replace the S1 defaults) */
void rf_hook_host_init(const void *settings)
{
    host_link_init((const rf_settings_t *)settings, rf_core1_rm());
}
void rf_hook_host_poll(uint32_t now_us)
{
    (void)now_us;
    host_link_poll();
}
/* UART responses -> the UART session; CDC ones -> M3-S5's usb_cdc (rf_hook_cdc_rsp; S1/S4 default: false) */
bool rf_hook_host_rsp(const rf_rsp_t *rs)
{
    if (rs->src == (uint8_t)RF_SRC_CDC) return rf_hook_cdc_rsp(rs);
    return host_link_rsp(rs);
}
/* M3-S5 (§6.4 /log, §6.6, D-S4.12 ruling): the CDC mirror runs when the console asked for it and the host
 * link is not locked to I2C (the LogPort owns rf_log's one consumer cursor then). With the UART drain on
 * too, the UART decides how much is consumed and the mirror copies what fits; mirror only: it takes what
 * fits. Both off: the text stays in the rings (LogPort). */
static bool cdc_mirror_on(void) { return rf_hook_cdc_log_on() && hl_transport(&s_hl) != RF_TRANSPORT_I2C; }
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n)
{
    const bool m = cdc_mirror_on();
    if (m && !host_link_log_on()) return rf_hook_cdc_log_sink(b, n, false);
    const uint32_t k = host_link_log_sink(b, n);
    if (m && k != 0u) (void)rf_hook_cdc_log_sink(b, k, true);
    return k;
}
bool rf_hook_log_sink_on(void) { return host_link_log_on() || cdc_mirror_on(); }
