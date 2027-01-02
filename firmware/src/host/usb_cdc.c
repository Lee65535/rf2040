// SPDX-License-Identifier: MIT
/* USB CDC: the PN532 session over CDC and the rf2040 console (docs/m3-design.md §6.4, §6.6; M3-S5).
 * See usb_app.h. core1 thread only (usb_cdc_task after tud_task; TinyUSB's CDC callbacks inside
 * tud_task), flash.
 *
 * Session (D-S4.10): a second pn532_sess_t, src RF_SRC_CDC, hsu false (no 55 55 wake-up semantics on
 * USB), over the regmap's PN532 glue like the UART one; requests in the request lane, responses routed
 * here by rf_core1 (rf_hook_cdc_rsp). CDC is always active and is not part of rf_transport_t (§6.4): a
 * CDC frame never locks the host link, the CDC session runs whatever host_link locked (FR-HOST-1 is a
 * UART / I2C decision), and core0's dispatcher keeps the per-source sequence / continuation rules apart
 * (as built, D-S5.8).
 *
 * TX: a 1 KB ring pumped into TinyUSB's 512 B FIFO every task (tud_cdc_write / _flush). Bytes for a host
 * that is not connected (DTR low) are dropped (counted): the session's reply is lost as on a dead UART.
 *
 * Before the first valid binary frame on a connected port, accept printable ASCII lines terminated
 * by CR, LF or CRLF. The FeLeeCa subset (help, ping, info, boot, reset) ends replies with one ok/err
 * status. `info` also names the carrier the image was built for. No banner. Echo printable input,
 * BS or DEL as BS space BS, and Enter as CRLF.
 * All commands accept one optional leading slash. Only the input echo retains it.
 * Invalid /commands return "err", plain ones "err unsupported".
 *   ver       "ver rf2040 m3 <VID:PID> <compat|default>"
 *   board     build selection, module identification samples, RF and LED wiring
 *   clock     SDK clock settings and elapsed time of the boot metronome check
 *   status    live mode, host lock and status without an RF request
 *   log       toggles the rf_log mirror or on/off/status; refused under an I2C lock ("log off
 *             i2c"): the LogPort owns rf_log then (D-S4.12 ruling: one consumer cursor)
 *   set       the settings snapshot core1 started with (read-only: settings are changed through the
 *             regmap; [inf], D-S5.9; sniff and format are additions, D-S5.9)
 *   reboot    flushes the MSC cache (bounded), answers, then watchdog reboot if the sync succeeded
 *   bootsel   the same into the USB boot ROM (reset_usb_boot)
 *   sniff     one RF_OP_SNIFF_FETCH on RF_SRC_CDC (§8.3, M3-S6): one line per record fetched (whole
 *             records, <= 256 B per fetch), "sniff <t_nfc 8 hex> <flags 2 hex> <proto 2 hex> <nbits
 *             decimal> <data hex>[ <parity hex>]" (src/sniff/sniff_rec.h layout; no data / parity field
 *             when empty); "sniff none" (a session runs, nothing pending), "sniff off" (no session:
 *             the fetch is rejected), "sniff busy" (mailbox full). No answer end marker: repeat
 *             sniff until "sniff none" to drain the ring. Records leave the ring only when their text
 *             fits (D-S6.19): a sniff line is held (not read, like a frame held for its response) while
 *             the TX ring has less than CDC_SNIFF_OUT free, and while a fetch is outstanding every other
 *             writer (the log mirror, console answers) leaves CDC_SNIFF_OUT free for its answer.
 *   format    console FAT_FORMAT (§7.1 rule, usb_msc_format): "format ok" / "refused" / "failed" / "pending"
 *   msc       USB storage switch: `msc` shows the state ("msc on" / "msc off"), `msc toggle`
 *             flips it, `msc on|off` sets it; the new state is saved to the settings record and
 *             survives a reboot. "msc failed" when the write-back cache cannot be flushed or the
 *             settings save fails (state unchanged). The host is re-enumerated with CDC only when
 *             off (usb_app.c; the CDC endpoint is unchanged). A slow save
 *             replies "msc pending". Also supports status and explicit sync.
 *   rgb       LED panel test: "rgb <r> <g> <b>" (0..255 decimal or 0x00..0xFF; or
 *             red|green|blue|white) sets the whole panel, "rgb off" clears it,
 *             "rgb test" runs the self-test (roles, then the chain walk). Replies
 *             "rgb r=<r> g=<g> b=<b>", "rgb off" or "rgb test". See help usb for
 *             animations, brightness and the reader status overlay.
 *   tag       status, start <type> <record> or stop. See help tag. The Mode path reads a FILE record.
 *             Only idle boards with ejected or disabled MSC may start. No save operation.
 *   stats     the counters (M3-S7c, rf_stats.h; docs/m3-design.md §15.17 D-S7c.2): one RF_OP_STATS on
 *             RF_SRC_CDC lends s_stats_buf to core0, which copies its own counters (dispatcher, flash,
 *             store, sniffer); then one line per group, "stats <group> <key>=<dec> ...", core0's groups
 *             first (or "stats c0 none" if the op was refused / aborted), core1's read at print time,
 *             rf_hook_stats_more's (M3-S7b: stacks), and "stats end". A line is written only when it fits
 *             the TX ring whole (rf_stats_fmt_max <= free space): the printer waits for tx_pump instead of
 *             dropping; while a dump runs, every other writer leaves RF_STATS_LINE_MAX free (as for
 *             sniff, D-S6.19) and the console reads no further host bytes. "stats busy": mailbox full.
 *             A DTR edge abandons the dump (an answer still owed by core0 is consumed silently).
 *             A group name selects one line plus the end marker. Core1 groups
 *             can be queried without waiting for a core0 snapshot.
 * A line-state change (DTR drop or re-open) is a host disconnect (§6.2): pn532_sess_disconnect (the
 * in-flight command is aborted and orphaned, the session reset), the console re-enabled, the mirror off,
 * pending RX / TX dropped.
 *
 * RF2040_AIME_CMD enables an alternative USB binary protocol. A sync outside PN532 frames
 * abandons any partial console line. The first valid frame selects the protocol through the
 * next DTR edge. Both selections turn off the log mirror. Aime serializes requests over RF_SRC_CDC.
 *
 * RF2040_READER_CMD (docs/reader-console.md §1.1, §3): FeLeeCa's `reader ...` commands. The words after
 * `reader` go to reader_cmd_parse (src/host/reader_cmd.c) before the "extra arguments" rule; a local reply
 * (err parse / err unsupported / reader stop's ok) is printed at once, a job is lent to core0 with
 * RF_OP_READER, one step per request: each answer's text (job->out) is printed whole and, while !done, the
 * same job is posted again (paced replies). One reader command at a time: from the parse to the last step's
 * answer feed() only looks for a leading reader stop or Ctrl-C on cancellable reads. Other typed-ahead
 * lines run in order afterwards. A stop returns the current job before touching its storage.
 * Room: a step is posted only with READER_OUT_MAX (+ 2 to end a partial mirrored line) free, and from the
 * parse to the last answer every other writer leaves READER_OUT_MAX + 2 free (tx_room), so an answer always
 * fits whole. `reader open` under a locked host link (I2C / UART) answers `err busy owner=i2c|uart` here,
 * unless `force` (core0 never sees it). The console closes an open session with RF_OP_READER p NULL on a DTR
 * edge (the outstanding step aborted first, the close posted after its answer, retried while the mailbox is
 * full; text for the closed port dropped, a paced command abandoned) and when the port locks to a binary
 * protocol; then, and after `reader close` of an open session, the settings' boot auto-start is re-run
 * (rf_core1_boot_restart) when boot_mode != 0 and no host link is locked (DTR edge and `reader close` only:
 * docs/reader-console.md §9). `info` gains reader=usb|none, `help` the reader command names, `help reader`
 * the list. */
#include <string.h>

#include "usb_app.h"
#include "usb_desc.h"
#include "tusb.h"
#include "device/usbd_pvt.h"  /* usbd_edpt_busy, TinyUSB 0.18 */
#include "pn532_cmd.h"
#if RF2040_AIME_CMD
#include "rf_aime_job.h"
#endif
#if RF2040_READER_CMD
#include "reader_cmd.h"
#endif
#include "host_link.h"
#include "rf_app_hooks.h"
#include "rf_core1.h"
#include "rf_pers.h"
#include "rf_settings.h"
#include "rf_filerec.h"
#include "sniff_rec.h"
#include "rf_stats.h"
#include "rf_status.h"
#include "rf_ratio.h"
#include "rf2040_version.h"
#include "rf2040_carrier.h"   /* RF_CARRIER_NAME (info) */
#include "hal/rf_leds.h"
#include "hal/rf_clock.h"
#include "rf2040_pins.h"
#include "rf_board.h"

#if defined(RF_FIRMWARE)
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#else
void usb_cdc_host_reboot(bool bootsel);   /* fwtest: the reboot model */
#endif

#define CDC_CHUNK    64u
#define CDC_READS    8u
#define CDC_TX       1024u                 /* power of 2 */
_Static_assert(PN532_FRAME_MAX + PN532_ACK_LEN + 2u <= CDC_TX, "one PN532 reply fits the TX ring");
#define CDC_LINE_MAX 160u                  /* FeLeeCa HOST_LINE_MAX, including terminating NUL */
#define CDC_SNIFF_MAX 256u

static pn532_sess_t s_sess;
static usb_cdc_stats_t S;
/* Fit s_rx and s_sniff_line in the gap before the aligned UART DMA ring.
 * Startup zeros them along with the arena, before USB or either host runs. */
#if defined(RF_FIRMWARE)
#define CDC_BUFFER __attribute__((section(".bss.rf_cdc_buffers")))
#else
#define CDC_BUFFER
#endif
static uint8_t s_rx[CDC_CHUNK] CDC_BUFFER;
static uint32_t s_rx_n, s_rx_off;
static uint8_t s_tx[CDC_TX];
static uint32_t s_tx_head, s_tx_tail;      /* free-running */
/* A /tag request is committed through the register map. The regular
 * core1 loop polls that queue and returns its loan before we reply. */
static bool s_tag_wait;
static uint16_t s_tag_mode, s_tag_record;
static uint32_t s_tag_started;
#define CDC_TAG_ROOM 80u
static bool s_console;                     /* no valid frame since the last line-state change */
static char s_line[CDC_LINE_MAX];
#define HISTORY_SIZE 5u
static char s_history[HISTORY_SIZE][CDC_LINE_MAX], s_draft[CDC_LINE_MAX];
static unsigned s_history_next, s_history_count, s_history_depth;
static enum { ESC_NONE, ESC_START, ESC_ARROW } s_escape;

static void history_clear(void)
{
    memset(s_line, 0, sizeof s_line);
    memset(s_history, 0, sizeof s_history);
    memset(s_draft, 0, sizeof s_draft);
    s_history_next = s_history_count = s_history_depth = 0;
    s_escape = ESC_NONE;
}
static uint32_t s_line_n;                  /* includes overflow so BS can undo it */
static bool s_bad_line;                    /* a control character cannot splice a command */
static bool s_after_cr;                    /* swallow the LF of CRLF, even across USB reads */
static uint8_t s_held_u;                   /* up to two 55s might be a PN532 wake-up */
static bool s_wait_tx;                     /* give a held request priority over the log mirror */
/* A bad length leaves no reliable packet boundary. Keep looking for the next
 * binary sync, but don't interpret the remaining payload as console lines. */
static enum { GUARD_NONE, GUARD_PN, GUARD_E0 } s_bad_header;
static bool s_pn_postamble;                /* ignore one trailing 00 after a PN532 packet */
static uint16_t s_last_rx_ms;
static bool s_log;                         /* /log mirror requested */
static bool s_log_bol;
static bool s_dtr;
static enum { TOUCH_IDLE, TOUCH_1200, TOUCH_PENDING } s_touch;
#if RF2040_ARCADE
static bool binary_only; /* game opened a data link without raising DTR */
#endif
#if RF2040_AIME_CMD
/* First valid binary frame selects the CDC protocol until DTR changes. No core1 access to
 * s_aime while lent. A close (NULL job) must follow even an aborted request before reuse. */
static rf_aime_job_t s_aime;
static bool s_aime_locked;
static uint16_t s_aime_seq, s_aime_close;
_Static_assert(AIME_TX_MAX <= CDC_TX, "one Aime reply fits the TX ring");
#else
/* Suppress text embedded in an unsupported 0xe0 packet. Store no payload and execute nothing. */
static uint16_t s_skip;
static uint8_t s_skip_len;
static bool s_skip_escape;
#endif
static uint16_t s_sniff_seq;               /* RF_OP_SNIFF_FETCH outstanding, 0 none */
static bool s_sniff_drop;                  /* closed port: release the buffer without a reply */
static uint8_t s_sniff_buf[CDC_SNIFF_MAX];
/* one record line: "sniff " + 8 + 1 + 2 + 1 + 2 + 1 + 5 + 1 + 2 x 256 data + 1 + 2 x 32 parity + "\r\n" */
#define CDC_SNIFF_LINE (7u + 21u + 2u * (CDC_SNIFF_MAX + CDC_SNIFF_MAX / 8u) + 4u)
static char s_sniff_line[CDC_SNIFF_LINE] CDC_BUFFER;   /* also the /stats line buffer (never both at once: see feed) */
/* The densest fetch contains only 8-byte headers, each producing a
 * 24-byte line. With data and parity the ratio stays at or below 3:1. */
#define CDC_SNIFF_OUT (24u * CDC_SNIFF_MAX / RF_SNIFF_HDR_BYTES)
_Static_assert(CDC_SNIFF_OUT + 2u <= CDC_TX, "one /sniff answer plus log newline fits the TX ring");

/* /stats (M3-S7c): the dump runs as WAIT (RF_OP_STATS outstanding) -> PRINT (one group per line, as room
 * allows) -> IDLE. Parts: core0's snapshot groups, core1's groups, rf_hook_stats_more's, the end line. */
enum { ST_IDLE = 0, ST_WAIT, ST_PRINT };
enum { SP_C0 = 0, SP_C1, SP_MORE, SP_END };
static uint8_t s_stats_ph;
static uint8_t s_stats_part;
static bool s_stats_one;                   /* one group and the end marker */
static bool s_stats_c0;                    /* core0's snapshot arrived whole */
static bool s_stats_drop;                  /* host gone while waiting: consume the answer, print nothing */
static uint16_t s_stats_seq;               /* RF_OP_STATS outstanding, 0 none */
static uint32_t s_stats_i;                 /* next group of the part */
static rf_stats_c0_t s_stats_buf;          /* lent to core0 while s_stats_seq */
_Static_assert(RF_STATS_LINE_MAX <= CDC_SNIFF_LINE, "a /stats line fits the line buffer");
_Static_assert(RF_STATS_LINE_MAX + 2u <= CDC_TX, "a /stats line plus log newline fits the TX ring");

#if RF2040_READER_CMD
/* `reader ...` (docs/reader-console.md §1.1): s_rd is lent to core0 while s_rd_seq != 0 (never touched by
 * core1 then); zeroed at the parse and again after the last step (the text history is separate). */
static reader_job_t s_rd;
static bool s_rd_lights = true;
static bool s_rd_run;                      /* a command runs: steps owed or outstanding */
static bool s_rd_can_stop, s_rd_cancel;    /* core1 state only: never inspect a lent job */
/* Core1 alone owns watch state. The previous answer shares the /sniff
 * and /stats scratch while feed() holds subsequent commands. */
static bool s_watch;
static uint32_t s_watch_at, s_watch_count;
static uint16_t s_watch_len;
#define WATCH_INTERVAL_MS 200u
#define WATCH_ROOM (READER_OUT_MAX + 64u)   /* erase short status, counter and line ends */
_Static_assert(READER_OUT_MAX <= CDC_SNIFF_LINE && WATCH_ROOM + 4u <= CDC_TX, "watch buffers");
static const char rd_stop[] = "reader stop";
static uint8_t s_rd_prefix;                /* possible stop, held until Enter or normal replay */
static uint16_t s_rd_seq;                  /* RF_OP_READER step outstanding, 0 none */
static bool s_rd_open;                     /* core0's session open, as its last answer said (job->sess_open) */
static bool s_rd_close;                    /* a console close (DTR edge, binary lock) still to post */
static bool s_rd_close_emu;                /* ... a DTR edge: the emulation restart rule applies (§3) */
static uint16_t s_rd_close_seq;            /* the close outstanding, 0 none */
#define CDC_RD_ROOM (READER_OUT_MAX + 2u)  /* one step's answer + the newline ending a partial mirrored line */
_Static_assert(CDC_RD_ROOM + 2u <= CDC_TX, "the Enter echo and one reader answer fit the TX ring");
#endif

const usb_cdc_stats_t *usb_cdc_stats(void) { return &S; }

/* ---------------------------------------------------------------- TX ring */
static uint32_t tx_used(void) { return s_tx_head - s_tx_tail; }
static uint32_t tx_space(void) { return CDC_TX - tx_used(); }
/* free space for a writer: while a /sniff fetch is outstanding its answer's CDC_SNIFF_OUT is reserved
 * (D-S6.19); usb_cdc_rsp clears s_sniff_seq before it prints the answer. noinline: inlined into every
 * tx_put copy it cost ~1.3 KB of flash, out of line ~0.1 KB. */
static __attribute__((noinline)) uint32_t tx_room(void)
{
    const uint32_t f = tx_space();
    /* Leave room to end a partial mirrored line before printing an asynchronous reply. */
    const uint32_t r = s_tag_wait ? CDC_TAG_ROOM :
                       s_sniff_seq != 0u ? CDC_SNIFF_OUT + 2u : s_stats_ph != ST_IDLE ? RF_STATS_LINE_MAX + 2u :
#if RF2040_READER_CMD
                       s_rd_run ? (s_watch ? WATCH_ROOM + 2u : CDC_RD_ROOM) :   /* a reader command's next answer (docs/reader-console.md §1.1) */
#endif
                       0u;
    return f > r ? f - r : 0u;
}

/* tud_cdc_connected() also tests !tud_suspended(). A sleeping bus
 * still has a configured CDC interface, its DTR state and outstanding
 * commands. Their replies belong in our ring until transfers resume. */
static bool port_open(void)
{
#if RF2040_ARCADE
    if (binary_only) return tud_mounted();
#endif
    return tud_mounted() && (tud_cdc_get_line_state() & 1u) != 0u;
}

static bool tx_put(const uint8_t *b, uint32_t n)
{
    if (!port_open() || n > tx_room()) {
        S.tx_dropped += n;
        return false;
    }
    for (uint32_t i = 0; i < n; i++) s_tx[(s_tx_head + i) & (CDC_TX - 1u)] = b[i];
    s_tx_head += n;
    return true;
}

/* The /stats printer and the preceding log newline may use their reserved space. */
static bool tx_put_own(const uint8_t *b, uint32_t n)
{
    if (!port_open() || n > tx_space()) {
        S.tx_dropped += n;
        return false;
    }
    for (uint32_t i = 0; i < n; i++) s_tx[(s_tx_head + i) & (CDC_TX - 1u)] = b[i];
    s_tx_head += n;
    return true;
}

/* Log writes can stop mid-line. Never join a terminal status or binary reply to
 * that line. A subsequent fragment gets its own diagnostic prefix. */
static bool reserve_reply(uint32_t n)
{
    if (tx_space() < n + (s_log_bol ? 0u : 2u)) return false;
    if (!s_log_bol) {
        (void)tx_put_own((const uint8_t *)"\r\n", 2u);
        s_log_bol = true;
    }
    return true;
}

static void tx_pump(void)
{
    bool wrote = false;
    while (tx_used() != 0u) {
        const uint32_t room = tud_cdc_write_available();
        if (room == 0u) break;
        const uint32_t t = s_tx_tail & (CDC_TX - 1u);
        uint32_t n = CDC_TX - t;                  /* contiguous */
        if (n > tx_used()) n = tx_used();
        if (n > room) n = room;
        const uint32_t k = tud_cdc_write(&s_tx[t], n);
        if (k == 0u) break;
        s_tx_tail += k;
        S.tx_bytes += k;
        wrote = true;
    }
    if (wrote) (void)tud_cdc_write_flush();
}

static void out_s(const char *s) { (void)tx_put((const uint8_t *)s, (uint32_t)strlen(s)); }
static void out_hex(uint32_t v, uint32_t digits)
{
    static const char hx[] = "0123456789ABCDEF";
    char b[8];
    if (digits > 8u) digits = 8u;
    for (uint32_t i = 0; i < digits; i++) b[i] = hx[(v >> (4u * (digits - 1u - i))) & 0xFu];
    (void)tx_put((const uint8_t *)b, digits);
}
static void out_dec(uint32_t v)
{
    char b[10];
    uint32_t n = 0u;
    do {
        b[sizeof b - 1u - n] = (char)('0' + v % 10u);
        v /= 10u;
        n++;
    } while (v != 0u && n < sizeof b);
    (void)tx_put((const uint8_t *)&b[sizeof b - n], n);
}

/* ---------------------------------------------------------------- session io (pn532_sess_io_t) */
#if RF2040_ARCADE
#include "arcade_usb.inc"
#endif
static bool io_post(void *ctx, const rf_req_t *rq)
{
    (void)ctx;
#if RF2040_ARCADE
    if (game_active && game.cfg.profile != ARC_TAIKO && rq->op == RF_OP_PN532) {
        rf_req_t scan = *rq;
        scan.a[2] = 1; /* private ACIO poll hint, not a wire command */
        return rf_mb_req_push(RF_LANE_REQ, &scan);
    }
#endif
    return rf_mb_req_push(RF_LANE_REQ, rq);
}
static void io_abort_upto(void *ctx, uint8_t src, uint16_t seq) { (void)ctx; rf_mb_abort_upto((rf_src_t)src, seq); }
static uint16_t io_next_seq(void *ctx, uint8_t src) { (void)ctx; return rf_mb_next_seq((rf_src_t)src); }
static bool io_send(void *ctx, uint8_t src, const uint8_t *b, uint16_t n)
{
    (void)ctx;
    (void)src;
#if RF2040_ARCADE
    if (game_active) { game_response(b, n); return true; }
#endif
    return tx_put(b, n);
}
static const pn532_sess_io_t s_io = {
    .ctx = (void *)0, .post = io_post, .abort_upto = io_abort_upto, .next_seq = io_next_seq, .send = io_send,
};

void usb_cdc_init(void)
{
    S = (usb_cdc_stats_t){ 0 };
#if RF2040_ARCADE
    game_active = false;
    game_baud = 115200; /* TinyUSB cdcd_init default before SET_LINE_CODING */
    binary_only = false;
#endif
    s_tag_wait = false;
    pn532_sess_init(&s_sess, (uint8_t)RF_SRC_CDC, false, &s_io, rf_core1_rm());
    s_rx_n = s_rx_off = 0u;
    s_tx_head = s_tx_tail = 0u;
    s_console = true;
    s_bad_line = false;
    s_after_cr = false;
    s_held_u = 0u;
    s_wait_tx = false;
    s_bad_header = GUARD_NONE;
    s_pn_postamble = false;
    s_line_n = 0u;
    history_clear();
    s_log = false;
    s_log_bol = true;
    s_dtr = false;
    s_touch = TOUCH_IDLE;
#if RF2040_AIME_CMD
    aime_rx_init(&s_aime.rx);
    s_aime_locked = false;
    s_aime_seq = s_aime_close = 0u;
#else
    s_skip = 0u;
#endif
    s_sniff_seq = 0u;
    s_sniff_drop = false;
    s_stats_ph = ST_IDLE;
    s_stats_seq = 0u;
    s_stats_drop = false;
#if RF2040_READER_CMD
    memset(&s_rd, 0, sizeof s_rd);
    s_rd_run = s_rd_open = s_rd_close = s_rd_close_emu = false;
    s_watch = false;
    s_rd_can_stop = s_rd_cancel = false;
    s_rd_prefix = 0u;
    s_rd_seq = s_rd_close_seq = 0u;
#endif
}

/* ---------------------------------------------------------------- console */
static bool i2c_locked(void) { return hl_transport(host_link_lock()) == RF_TRANSPORT_I2C; }

bool usb_cdc_log_on(void)
{
#if RF2040_READER_CMD
    if (s_watch) return false;   /* preserve the terminal's live status line */
#endif
    return s_log && !i2c_locked();
}

bool usb_cdc_tx_idle(void)
{
    /* TinyUSB removes a packet from the FIFO when it submits the transfer.
     * The CDC IN endpoint remains busy until the host actually reads it. */
    return tx_used() == 0u && tud_cdc_write_available() >= CFG_TUD_CDC_TX_BUFSIZE &&
           !usbd_edpt_busy(0u, USB_EP_CDC_IN);
}

static bool reboot_ready(void)
{
    return !usb_msc_pending() && usb_msc_sync(USB_MSC_SYNC_TICKS);
}

static void reset_device(bool bootsel)
{
#if defined(RF_FIRMWARE)
    if (bootsel) reset_usb_boot(0u, 0u);
    watchdog_reboot(0u, 0u, 10u);
    for (;;) tight_loop_contents();
#else
    usb_cdc_host_reboot(bootsel);
    usb_msc_rebooting(false);
#endif
}

static void reboot(bool bootsel, bool native)
{
    if (!reboot_ready()) {
        out_s(native ? "err\r\n" : "err save\r\n");
        return;
    }
    if (!tud_cdc_connected()) return;
    usb_msc_rebooting(true);  /* tud_task must not accept a new write after the final sync */
    if (native) out_s(bootsel ? "bootsel\r\n" : "reboot\r\n");
    else out_s(bootsel ? "ok boot\r\n" : "ok reset\r\n");
    /* Wait for the final IN completion, bounded if the host stops polling. */
    for (uint32_t i = 0; i < 20u; i++) {
        tx_pump();
        tud_task();
        (void)rf_core1_wait((bool (*)(void *))0, (void *)0, 1u);
        if (usb_cdc_tx_idle()) break;
    }
    reset_device(bootsel);
}

static const char s_help[] =
    "commands:\r\n"
    "  help       help stats, help usb\r\n"
    "  ping       pong\r\n"
    "  info       build, mode\r\n"
    "  boot       USB bootloader\r\n"
    "  reset      restart\r\n"
#if RF2040_READER_CMD
    /* Keep command names in plain help for FeLeeCa capability probes. */
    "  reader     help reader\r\n"
    "    reader open, reader close, reader stop, reader poll, reader watch, reader fpoll,\r\n"
    "    reader fblk, reader fread, reader fsys, reader upage, reader uinfo,\r\n"
    "    reader udump, reader mblk, reader vinv, reader vinfo, reader vblk,\r\n"
    "    reader vdump"
#if RF2040_CARRIER_V1_0_0
    ", reader bias"
#else
    ", reader dac"
#endif
    "\r\n"
#endif
#if RF2040_ARCADE
    "  arcade     [16|17|p1|p2|single|dual|default]\r\n"
#endif
    "  ver        USB identity\r\n"
    "  board      hardware\r\n"
    "  clock      timing\r\n"
    "  status     live\r\n"
    "  log        [on|off|status]\r\n"
    "  set        boot settings\r\n"
    "  stats      [group]\r\n"
    "  sniff      fetch\r\n"
    "  tag        help tag\r\n"
    "  rgb        LEDs\r\n"
    "  format     erase ejected disk\r\n"
    "  msc        storage\r\n"
    "  reboot     restart\r\n"
    "  bootsel    USB bootloader\r\n"
    "Tab completes. Up/Down recall 5 lines.\r\n"
    "ok\r\n";

static const char s_help_stats[] =
    "  stats           all counters, ends with stats end\r\n"
    "  stats <group>   one group, same end marker\r\n"
    "  RF: reader tag tagrssi sniff sdec\r\n"
    "  Runtime: sys disp core1 stack park log\r\n"
    "  Interfaces: cdc i2c uart hlink regmap\r\n"
    "  Storage: flash store msc\r\n"
#if RF2040_CARRIER_V1_0_0
    "  reader index is GP3 polarity (0 low, 1 high)\r\n"
#else
    "  reader duty is the DAC count, override=0 means auto\r\n"
#endif
    "  status          live mode, host lock, NFC status and uptime\r\n"
    "  board           carrier build and boot strap samples\r\n"
    "  clock           boot clocks and metronome check in us\r\n"
    "ok\r\n";

static const char s_help_usb[] =
    "  log [on|off|status]  default toggle\r\n"
    "  rgb <r> <g> <b> | #RRGGBB | 0xRRGGBB\r\n"
    "  rgb red|green|blue|white|off|test\r\n"
    "  rgb breathe|chase|wave [colour or r g b]\r\n"
    "  rgb save  restore on boot\r\n"
    "  rgb cycle|rainbow\r\n"
#if RF2040_READER_CMD
    "  rgb reader [on|off]\r\n"
#endif
    "  rgb speed [0..255]  % (0 pause, 100 normal)\r\n"
    "  rgb level [0..255]  brightness\r\n"
#if RF2040_CARRIER_V1_0_0
    "  rgb budget [0..100|default|override 101..144] mA\r\n"
    "  rgb hold [on|off]  defer during RF\r\n"
    "  rgb stress [data|load|off] 15s\r\n"
#endif
    "  msc [status]  storage and cache\r\n"
    "  msc sync  flush the device cache\r\n"
    "  msc on|off|toggle  persist and reconnect USB\r\n"
    "  format  erase the ejected volume\r\n"
    "  format status  last result\r\n"
    "  tag [status]  mode, record and state\r\n"
    "  tag start <type> <n>  see help tag for files and sizes\r\n"
    "  tag stop  stop without saving\r\n"
    "  Eject on the host before switching, formatting or rebooting.\r\n"
    "ok\r\n";

#if RF2040_READER_CMD
static const char s_help_reader[] =
    "  reader open|close [force]  RF front end\r\n"
    "  reader stop                Ctrl-C\r\n"
    "  reader poll [a|f|b|v]\r\n"
    "  reader watch [a|f|b|v]     repeat\r\n"
    "  RGB: white waiting, blue card, red error\r\n"
    "  reader fpoll <SC>\r\n"
    "  reader fblk <0-13>|0x<hex>\r\n"
    "  reader fread <svc> <first> [<n> [<SC>]]  1-6 blocks\r\n"
    "  reader fsys                system codes\r\n"
    "  reader uinfo               Type 2 version\r\n"
    "  reader upage <0-255>   4 pages\r\n"
    "  reader udump [auto|<pages>]  Type 2\r\n"
    "  reader mblk <n> <a|b> <key>\r\n"
    "  reader vinv                ISO 15693 tags\r\n"
    "  reader vinfo [<uid>]       system info\r\n"
    "  reader vblk [<uid>] <n>[,<n>..]  max 8\r\n"
    "  reader vdump [<uid>]       all\r\n"
#if RF2040_CARRIER_V1_0_0
    "  reader bias [auto|low|high]  GP3, needs open to set\r\n"
    "  reader noise on|off        GP1 with carrier on/off\r\n"
    "  reader rx a|f|b|v          last capture\r\n"
#else
    "  reader dac [<n>|auto]      rx threshold\r\n"
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    "  reader ask TX [auto|A B]\r\n"
    "  reader tx [full|high|mid|low]\r\n"
    "  reader fscan [TX] [N [pct|dac lo [hi step]]]\r\n"
#endif
#endif
    "ok\r\n";
#endif
#define CDC_HELP_OUT 864u
_Static_assert(CDC_HELP_OUT + 4u <= CDC_TX, "help, Enter and mirror newline fit the ring");
_Static_assert(sizeof s_help - 1u <= CDC_HELP_OUT && sizeof s_help_usb - 1u <= CDC_HELP_OUT &&
               sizeof s_help_stats - 1u <= CDC_HELP_OUT, "help fits the console reservation");
#if RF2040_READER_CMD
_Static_assert(sizeof s_help_reader - 1u <= CDC_HELP_OUT, "reader help fits the console reservation");
#endif

static const char *mode_name(uint8_t state)
{
    switch (state) {
    case RF_C0_TAG: return "emulate";
    case RF_C0_CONT: case RF_C0_READER: case RF_C0_HOST_READER: return "reader";
    case RF_C0_SNIFF: return "sniff";
    case RF_C0_FLASH: return "flash";
    default: return "idle";
    }
}

static void cmd_info(void)
{
    rf_status_slot_t status;
    rf_status_get(&status);
    out_s("ok fw=rf2040-m3-r");
    out_dec(RF_SYS_PER_FC);
    out_s(" version=" RF2040_FW_VERSION " mode=");
    out_s(mode_name(status.c0_state));
    /* FeLeeCa keys= lists built-in card format keys, not user-supplied reader keys. */
    out_s(" keys=none hw=rf2040 carrier=" RF_CARRIER_NAME " aime="
#if RF2040_AIME_CMD
          "on"
#else
          "off"
#endif
#if RF2040_READER_CMD
          );
    /* FeLeeCa's reader=<owner|none>: the console owns the only reader session (docs/reader-console.md §3) */
    out_s(status.c0_state == RF_C0_READER ? " reader=usb" : " reader=none");
    out_s(" console=partial\r\n");
#else
          " console=partial\r\n");   /* one string as before: the OFF image stays main's (§9.4) */
#endif
}

/* These queries use only immutable boot values or a core1 status snapshot.
 * They remain available during RF work. The carrier is never auto-detected. */
static void cmd_board(void)
{
    out_s("board carrier=" RF_CARRIER_NAME " module=");
    out_s(rf_board.name);
    out_s(" source=");
    out_s(rf_board_src == RF_BOARD_SRC_FORCED ? "forced" :
          rf_board_src == RF_BOARD_SRC_MAJORITY ? "majority" : "detected");
    out_s(" gp2_low="); out_dec(rf_board_id_low_samples);
    out_s(" gp7_low="); out_dec(rf_board_id2_low_samples);
    out_s(" samples="); out_dec(RF_BOARD_ID_SAMPLES);
    out_s(" sys_khz="); out_dec(RF_SYSCLK_KHZ_NOMINAL);
    out_s(RF2040_CARRIER_V1_0_0 ? " reader=polarity" : " reader=dac");
    out_s(" rx_gp="); out_dec(rf_board.reader_rx);
    out_s(" tag_gp="); out_dec(rf_board.tag_rx);
    out_s(" leds="); out_dec(RF_RGB_COUNT);
    out_s(" led_ma=");
#if RF2040_CARRIER_V1_0_0
    out_dec(rf_leds_budget_ma());
#else
    out_dec(RF_RGB_BUDGET_MA);
#endif
    out_s("\r\n");
}

/* Do not run the frequency counter or touch the RF metronome on demand. */
static void cmd_clock(void)
{
    out_s("clock ratio="); out_dec(RF_SYS_PER_FC);
    out_s(" sys_hz="); out_dec(rf_core1_boot_args.sys_hz);
    out_s(" peri_hz="); out_dec(rf_core1_boot_args.peri_hz);
    out_s(" tick_fc="); out_dec(RF_MET_CHECK_NFC);
    out_s(" ticks="); out_dec(RF_MET_CHECK_TICKS);
    out_s(" elapsed_us="); out_dec(rf_core1_boot_args.met_elapsed_us);
    out_s(" expected_us="); out_dec(RF_MET_CHECK_US);
    out_s(" tol_us="); out_dec(RF_MET_CHECK_TOL_US);
    out_s("\r\n");
}

static void cmd_status(void)
{
    rf_status_slot_t status;
    rf_status_get(&status);
    const rf_transport_t t = hl_transport(host_link_lock());
    out_s("status mode="); out_s(mode_name(status.c0_state));
    out_s(" lock="); out_s(t == RF_TRANSPORT_I2C ? "i2c" : t == RF_TRANSPORT_UART ? "uart" : "none");
    out_s(" pers="); out_dec(status.pers);
    out_s(" nfc=0x"); out_hex(rf_status_nfc_read(&status), 4u);
    out_s(" rx_len="); out_dec(status.rx_len);
    out_s(" sniff_bytes="); out_dec(status.sniff_bytes);
    out_s(" up_ms="); out_dec(usb_now_ms());
    out_s("\r\n");
}

static bool cmd_log(const char *args)
{
    if (!*args) s_log = !s_log;
    else if (!strcmp(args, "on")) s_log = true;
    else if (!strcmp(args, "off")) s_log = false;
    else if (strcmp(args, "status")) return false;
    if (i2c_locked()) {
        s_log = false;
        out_s("log off i2c\r\n");
    } else {
        out_s(s_log ? "log on\r\n" : "log off\r\n");
    }
    return true;
}

static void cmd_set(void)
{
    const rf_settings_t *st = rf_core1_boot_args.settings;
    if (st == (const rf_settings_t *)0) {
        out_s("set none\r\n");
        return;
    }
    out_s("set transport=0x"); out_hex(st->transport, 2u);
    out_s(" uart_baud="); out_dec(st->uart_baud);
    out_s(" diag="); out_dec(st->diag);
    out_s(" led_level="); out_dec(st->led_level);
    out_s(" boot_mode=0x"); out_hex(st->boot_mode, 4u);
    out_s(" boot_rfconfig=0x"); out_hex(st->boot_rfconfig, 4u);
    out_s(" boot_tag_addr=0x"); out_hex(st->boot_tag_addr, 4u);
    out_s(" seq="); out_dec(st->seq);
    out_s("\r\n");
}

/* returns false on a malformed argument (exec_line's /err path); prints the reply on success */
static bool cmd_msc(const char *args)
{
    if (*args == '\0') {
        out_s(usb_msc_pending() ? "msc pending\r\n" :
              usb_desc_msc_enabled() ? "msc on\r\n" : "msc off\r\n");
        return true;
    }
    if (!strcmp(args, "status")) {
        out_s("msc enabled="); out_dec(usb_desc_msc_enabled());
        out_s(" storage_ready="); out_dec(rf_core1_storage_ready());
        out_s(" ejected="); out_dec(usb_msc_ejected());
        out_s(" dirty="); out_dec(usb_msc_dirty());
        out_s(" pending="); out_dec(usb_msc_pending());
        out_s("\r\n");
        return true;
    }
    if (!strcmp(args, "sync")) {
        out_s(usb_msc_pending() ? "msc pending\r\n" :
              usb_msc_sync(USB_MSC_SYNC_TICKS) ? "msc synced\r\n" : "msc failed\r\n");
        return true;
    }
    bool on;
    if (!strcmp(args, "toggle")) on = !usb_desc_msc_enabled();
    else if (!strcmp(args, "on")) on = true;
    else if (!strcmp(args, "off")) on = false;
    else return false;
    const int r = usb_msc_switch(on);
    if (r == USB_MSC_SWITCH_PENDING) out_s("msc pending\r\n");
    else if (r == 2) out_s("msc failed\r\n");
    else out_s(on ? "msc on\r\n" : "msc off\r\n");
    return true;
}

/* Only names belong to the console. Use the storage table for record
 * sizes and paths, and the normal Mode decoder for personality selection. */
static const struct {
    uint8_t tt;
    char name[12];
} s_tag_types[] = {
    { 0x03u, "ntag" },
    { RF_FILEREC_FELICA_TT, "felica" },
#if RF2040_HAVE_ISO15693
    { 0x0Fu, "iso15693" },
#endif
    { 0x20u, "iso14b" },
    { 0x04u, "mf1-4b1k" }, { 0x05u, "mf1-7b1k" },
    { 0x06u, "mf1-4b4k" }, { 0x07u, "mf1-7b4k" },
};
#define TAG_TYPES (sizeof s_tag_types / sizeof s_tag_types[0])

static const char *tag_type(uint16_t mode)
{
    for (size_t i = 0u; i < TAG_TYPES; i++) {
        if ((RM_MODE_FILE | s_tag_types[i].tt) == mode) return s_tag_types[i].name;
    }
    return NULL;
}

static void help_tag(void)
{
    out_s("  tag start <type> <record>   decimal, first record is 0\r\n"
          "  Eject storage on the host first. tag status checks the session.\r\n"
          "  tag stop discards unsaved changes. Closing USB keeps the tag running.\r\n"
          "  type mode bytes file\r\n");
    for (size_t i = 0u; i < TAG_TYPES; i++) {
        const rf_filerec_desc_t *r = rf_filerec_lookup(s_tag_types[i].tt);
        if (!r) continue;
        out_s("  "); out_s(s_tag_types[i].name); out_s(" 0x"); out_hex(RM_MODE_FILE | r->tt, 4u);
        out_s(" "); out_dec(r->size); out_s(" "); out_s(r->path); out_s("\r\n");
    }
    out_s("ok\r\n");
}

static bool tag_record(const char *s, uint16_t *out)
{
    if (!*s) return false;
    uint32_t n = 0u;
    for (; *s; s++) {
        if (*s < '0' || *s > '9') return false;
        n = n * 10u + (uint32_t)(*s - '0');
        if (n > UINT16_MAX) return false;
    }
    *out = (uint16_t)n;
    return true;
}

/* Expose only file selection and stop. No flash writes, slot programming
 * or forced takeover. Keep Mode and TagAddr visible to the other hosts. */
static bool cmd_tag(const char *args)
{
    rm_t *m = rf_core1_rm();
    rf_status_slot_t status;
    rf_status_get(&status);
    const uint16_t prev = rm_reg16(m, RM_A_MODE), addr = rm_reg16(m, RM_A_TAGADDR);
    /* A live PN532 target owns RF independently of the Mode/TagAddr mirror. */
    const bool target = status.c0_state == RF_C0_TAG && status.pers == RF_PERS_PN532;
    const bool active = status.c0_state == RF_C0_TAG && !target;
    const bool busy = target || rf_status_busy_derive(&status) || !rm_idle(m) || m->lent_win.seq;
    if (!*args || !strcmp(args, "status")) {
        out_s("tag mode=0x"); out_hex(prev, 4u);
        out_s(" record="); out_dec(addr);
        out_s(" active="); out_dec(active);
        out_s(" busy="); out_dec(busy);
        if (active && !busy && m->session && (m->sess_mode != prev || m->sess_tag != addr)) {
            out_s(" session_mode=0x"); out_hex(m->sess_mode, 4u);
            out_s(" session_record="); out_dec(m->sess_tag);
        }
        out_s("\r\n");
        return true;
    }
    uint16_t mode = 0u, record = 0u;
    if (!strncmp(args, "start ", 6u)) {
        const char *name = args + 6u;
        const char *space = strchr(name, ' ');
        if (!space || !tag_record(space + 1, &record)) return false;
        const size_t n = (size_t)(space - name);
        for (size_t i = 0u; i < TAG_TYPES; i++) {
            if (n == strlen(s_tag_types[i].name) && !memcmp(name, s_tag_types[i].name, n)) {
                mode = RM_MODE_FILE | s_tag_types[i].tt;
                break;
            }
        }
        if (!mode) return false;
    } else if (strcmp(args, "stop")) {
        return false;
    }

    const bool idle = status.c0_state == RF_C0_IDLE;
    /* The sniff shortcut mirrors Mode 0404 while holding BUSY. It is
     * distinct from the corresponding FILE selection. */
    const bool file = tag_type(prev) && !m->sniff;
    if (busy || hl_transport(host_link_lock()) != RF_TRANSPORT_NONE ||
        (mode ? (!idle || prev || addr) : (!file || (!idle && !active)))) {
        out_s("tag busy\r\n");
    } else if (mode && (!rf_core1_storage_ready() || usb_msc_pending())) {
        out_s("tag busy\r\n");
    } else if (mode && (usb_msc_dirty() || (usb_desc_msc_enabled() && tud_mounted() && !usb_msc_ejected()))) {
        out_s("tag eject\r\n");
    } else if (!rm_try_mode(m, prev, addr, mode, record)) {
        out_s("tag busy\r\n");
    } else {
        s_tag_mode = mode;
        s_tag_record = record;
        s_tag_started = usb_now_ms();
        s_tag_wait = true;
    }
    return true;
}

static void tag_pump(void)
{
    if (!s_tag_wait) return;
    rm_t *m = rf_core1_rm();
    rf_status_slot_t status;
    rf_status_get(&status);
    const bool ready = rm_idle(m) && !rf_status_busy_derive(&status) && !m->lent_win.seq;
    /* A host can prepare the next TagAddr while core0 is loading this
     * image. Match the posted transaction, not today's register mirror. */
    const bool match = m->console_seq && m->last_posted == m->console_seq &&
                       !(status.c0_state == RF_C0_TAG && status.pers == RF_PERS_PN532);
    /* Status publication follows the mailbox response. Give core0 a chance
     * to publish its state, even if core1 already collected the loan. */
    const bool switching = s_tag_mode ? m->session && status.c0_state != RF_C0_TAG :
                                        status.c0_state == RF_C0_TAG;
    const bool pending = !ready || (match && switching);
    if (pending && usb_now_ms() - s_tag_started < 2500u) return;
    if (!reserve_reply(CDC_TAG_ROOM - 2u)) return;
    s_tag_wait = false;
    if (pending) out_s("tag pending\r\n");
    else if (!match || (s_tag_mode && (!m->session || m->sess_seq != m->console_seq)))
        out_s("tag failed\r\n");
    else if (!s_tag_mode) out_s("tag stopped\r\n");
    else {
        out_s("tag started type="); out_s(tag_type(s_tag_mode)); out_s(" record=");
        out_dec(s_tag_record);
        out_s("\r\n");
    }
}

static void cmd_sniff(void)
{
    rf_req_t rq;
    rq.op = (uint8_t)RF_OP_SNIFF_FETCH;
    rq.src = (uint8_t)RF_SRC_CDC;
    rq.seq = rf_mb_next_seq(RF_SRC_CDC);
    rq.a[0] = CDC_SNIFF_MAX;
    rq.a[1] = rq.a[2] = 0u;
    rq.p = s_sniff_buf;
    if (rf_mb_req_push(RF_LANE_REQ, &rq)) s_sniff_seq = rq.seq;
    else out_s("sniff busy\r\n");
}

static bool stats_group(uint8_t part, uint32_t i, rf_stats_vals_t *v)
{
    if (part == SP_C0) return rf_stats_c0_group(&s_stats_buf, i, v);
    if (part == SP_C1) return rf_stats_c1_group(i, v);
    return rf_hook_stats_more(i, v);
}

/* Look up an exact name in the tables the printer already uses. The
 * snapshot buffer is ours until the post below. Only its group names
 * are of interest here, never the previous values. */
static bool stats_select(const char *name)
{
    s_stats_one = *name != '\0';
    s_stats_part = SP_C0;
    s_stats_i = 0u;
    if (!s_stats_one) return true;
    rf_stats_vals_t v;
    for (; s_stats_part < SP_END; s_stats_part++) {
        for (s_stats_i = 0u; stats_group(s_stats_part, s_stats_i, &v); s_stats_i++) {
            if (!strcmp(name, v.g->name)) return rf_stats_fmt_max(v.g) <= RF_STATS_LINE_MAX;
        }
    }
    return false;
}

static bool cmd_stats(const char *name)
{
    if (!stats_select(name)) return false;
    if (s_stats_part != SP_C0) {
        s_stats_ph = ST_PRINT;                 /* a local query never waits for core0 */
        return true;
    }
    s_stats_buf.magic = 0u;
    rf_req_t rq;
    rq.op = (uint8_t)RF_OP_STATS;
    rq.src = (uint8_t)RF_SRC_CDC;
    rq.seq = rf_mb_next_seq(RF_SRC_CDC);
    rq.a[0] = (uint32_t)sizeof s_stats_buf;
    rq.a[1] = rq.a[2] = 0u;
    rq.p = &s_stats_buf;
    if (rf_mb_req_push(RF_LANE_REQ, &rq)) {
        s_stats_seq = rq.seq;
        s_stats_ph = ST_WAIT;
        s_stats_drop = false;
    } else {
        out_s("stats busy\r\n");
    }
    return true;
}

/* PRINT: as many lines as fit the TX ring whole now; the rest after tx_pump made room */
static void stats_pump(void)
{
    while (s_stats_ph == ST_PRINT) {
        if (!reserve_reply(0u)) return;
        rf_stats_vals_t v;
        bool got = false;
        if (s_stats_part == SP_END) {
            static const char end[] = "stats end\r\n";
            if (tx_space() < sizeof end - 1u) return;
            (void)tx_put_own((const uint8_t *)end, sizeof end - 1u);
            s_stats_ph = ST_IDLE;
            return;
        }
        if (s_stats_part == SP_C0 && !s_stats_c0) {
            static const char none[] = "stats c0 none\r\n";
            if (tx_space() < sizeof none - 1u) return;
            (void)tx_put_own((const uint8_t *)none, sizeof none - 1u);
        } else {
            got = stats_group(s_stats_part, s_stats_i, &v);
        }
        if (!got) {                                 /* the part is done */
            if (s_stats_one) s_stats_part = SP_END;
            else s_stats_part++;
            s_stats_i = 0u;
            continue;
        }
        const uint32_t mx = rf_stats_fmt_max(v.g);
        if (mx <= RF_STATS_LINE_MAX) {              /* a longer group (rf_hook_stats_more) is skipped, not waited for */
            if (tx_space() < mx) return;            /* wait for room: never a partial or dropped line */
            const uint32_t n = rf_stats_fmt(s_sniff_line, RF_STATS_LINE_MAX, &v);
            if (n != 0u) (void)tx_put_own((const uint8_t *)s_sniff_line, n);
        }
        if (s_stats_one) s_stats_part = SP_END;
        else s_stats_i++;
    }
}

#if RF2040_READER_CMD
/* ---------------------------------------------------------------- reader (docs/reader-console.md §1.1) */
static void rd_wipe(void) { s_watch = false; memset(&s_rd, 0, sizeof s_rd); }   /* the MIFARE key with it */

static bool rd_card_command(void)
{
    switch (s_rd.cmd) {
    case RDC_POLL: case RDC_FPOLL: case RDC_FBLK: case RDC_FREAD: case RDC_FSYS:
    case RDC_UPAGE: case RDC_UDUMP: case RDC_UINFO: case RDC_MBLK:
    case RDC_VINV: case RDC_VINFO: case RDC_VBLK: case RDC_VDUMP:
        return true;
    default: return false;
    }
}

/* RF_RC_OK means the step ran. Its last CRLF line carries the actual
 * result, including errors after partial data (e.g. an inventory). */
static void rd_lights(bool ok)
{
    if (!s_rd_lights || (ok && !s_rd.done)) return;
    if (!rd_card_command() && s_rd.cmd != RDC_OPEN && s_rd.cmd != RDC_CLOSE) return;
    const char *b = s_rd.out;
    unsigned n = s_rd.out_len;
    if (!ok || n < 4u || n > READER_OUT_MAX) {
        rf_leds_reader(RF_LED_ERROR);
        return;
    }
    n -= 2u;
    unsigned start = n;
    while (start && b[start - 1u] != '\n') start--;
    if (n - start < 2u || memcmp(b + start, "ok", 2u)) rf_leds_reader(RF_LED_ERROR);
    else if (s_rd.cmd == RDC_OPEN || s_rd.cmd == RDC_CLOSE) rf_leds_reader(RF_LED_RESTORE);
    else if ((s_rd.cmd == RDC_POLL || s_rd.cmd == RDC_VINV) && !start) rf_leds_reader(RF_LED_SCANNING);
    else rf_leds_reader(RF_LED_CARD);
}

/* §3 emulation restart: the settings' boot auto-start when no host link is locked (rf_core1.c checks
 * boot_mode and the boot sequence) */
static bool rd_restart(void)
{
    if (hl_transport(host_link_lock()) != RF_TRANSPORT_NONE) return false;
    /* A close can wait in the response queue while another host takes
     * the radio. Core0 publishes IDLE just after queuing the reply, so
     * the snapshot may still show the console's own reader. */
    rf_status_slot_t status;
    rf_status_get(&status);
    if ((status.c0_state != RF_C0_IDLE && status.c0_state != RF_C0_READER) ||
        rf_status_busy_derive(&status) || !rm_idle(rf_core1_rm())) return false;
    return rf_core1_boot_restart();
}

/* Post what is owed, one request at a time: the console close first (after any outstanding step's answer:
 * the job is never reused before it), else the running command's next step when its whole answer fits. A
 * full mailbox leaves it owed: usb_cdc_task retries every task. */
static void rd_pump(void)
{
    if (s_rd_seq != 0u || s_rd_close_seq != 0u) return;
    if (s_rd_close) {
        if (!s_rd_open) {                       /* nothing open on core0 (an aborted open never ran) */
            s_rd_close = s_rd_close_emu = false;
            return;
        }
        rf_req_t rq = { (uint8_t)RF_OP_READER, (uint8_t)RF_SRC_CDC, rf_mb_next_seq(RF_SRC_CDC), { 0u, 0u, 0u },
                        (void *)0 };
        if (rf_mb_req_push(RF_LANE_REQ, &rq)) {
            s_rd_close_seq = rq.seq;
            s_rd_close = false;
        }
        return;
    }
    if (s_rd_cancel) {
        /* An aborted step has returned the loan, or we were between steps
         * with a full TX ring. End the original command before echoing stop.
         * The reader session stays open for the next command. */
        const char *e = !s_watch ? "err cancelled\r\n" :
                        s_watch_len ? "\r\nok stopped\r\n" : "ok stopped\r\n";
        const uint32_t n = (uint32_t)strlen(e);
        if (!reserve_reply(n)) return;
        (void)tx_put_own((const uint8_t *)e, n);
        s_rd_run = s_rd_cancel = false;
        rf_leds_reader(RF_LED_RESTORE);
        rd_wipe();
        return;
    }
    if (!s_rd_run || tud_suspended()) return;
    if (s_watch && s_watch_len && usb_now_ms() - s_watch_at < WATCH_INTERVAL_MS) return;
    if (tx_space() < (s_watch ? WATCH_ROOM : READER_OUT_MAX) + (s_log_bol ? 0u : 2u)) return;
    if (s_rd.cmd == (uint8_t)RDC_OPEN) {
        /* A host can lock the radio while an open waits for mailbox credit.
         * Check again on each retry unless the user supplied force. */
        const rf_transport_t t = hl_transport(host_link_lock());
        if (t != RF_TRANSPORT_NONE && s_rd.force == 0u) {
            s_rd_run = false;
            rd_wipe();
            (void)reserve_reply(0u);
            if (s_rd_lights) rf_leds_reader(RF_LED_ERROR);
            out_s(t == RF_TRANSPORT_I2C ? "err busy owner=i2c\r\n" : "err busy owner=uart\r\n");
            return;
        }
        s_rd.owner_ok = 1u;
    }
    rf_req_t rq = { (uint8_t)RF_OP_READER, (uint8_t)RF_SRC_CDC, rf_mb_next_seq(RF_SRC_CDC), { 0u, 0u, 0u }, &s_rd };
    if (rf_mb_req_push(RF_LANE_REQ, &rq)) s_rd_seq = rq.seq;
}

/* Keep the full card or inventory in scrollback once. Repaint only the
 * final status line on a repeat, using plain CR for serial terminals.
 * Empty/error rows are transient and give way to the next result. */
static void watch_answer(void)
{
    const char *b = s_rd.out;
    const unsigned n = s_rd.out_len - 2u;   /* omit the final CRLF */
    const bool same = n == s_watch_len && !memcmp(b, s_sniff_line, n);
    unsigned start = 0u;
    if (same) {
        start = n;
        while (start && b[start - 1u] != '\n') start--;
        (void)tx_put_own((const uint8_t *)"\r", 1u);
        if (s_watch_count != UINT32_MAX) s_watch_count++;
    } else {
        if (s_watch_len) {
            if (s_sniff_line[0] == 'c' || s_sniff_line[0] == 't') {
                (void)tx_put_own((const uint8_t *)"\r\n", 2u);
            } else {
                /* The longest empty reply is "ok tags=0 collisions=<u32>". */
                static const char clear[] = "\r                                        \r";
                (void)tx_put_own((const uint8_t *)clear, sizeof clear - 1u);
            }
        }
        memcpy(s_sniff_line, b, n);
        s_watch_len = (uint16_t)n;
        s_watch_count = 1u;
    }
    (void)tx_put_own((const uint8_t *)b + start, n - start);
    uint8_t suffix[12];
    unsigned pos = sizeof suffix;
    uint32_t v = s_watch_count;
    do {
        suffix[--pos] = (uint8_t)('0' + v % 10u);
        v /= 10u;
    } while (v);
    suffix[--pos] = 'x';
    suffix[--pos] = ' ';
    (void)tx_put_own(suffix + pos, sizeof suffix - pos);
    s_watch_at = usb_now_ms();
}

/* One step's answer (s_rd lent back). Printed whole with the reservation (tx_put_own) while the command
 * still runs; after a DTR edge (s_rd_run false) consumed silently. `reader close` of an open session runs
 * the emulation restart rule even then, and its status line is core1's: `ok mode=emulate` when it
 * restarted, else core0's text (`ok mode=idle`). */
static void rd_answer(const rf_rsp_t *rs)
{
    const bool ok = rs->rc == (int32_t)RF_RC_OK;
    if (ok) s_rd_open = s_rd.sess_open != 0u;
    if (s_rd_cancel) {
        rd_pump();                            /* ignore this step's text even if it raced the abort */
        return;
    }
    const bool last = !ok || s_rd.done != 0u;
    const bool emu = ok && s_rd.done != 0u && s_rd.cmd == (uint8_t)RDC_CLOSE && s_rd.owner_ok && rd_restart();
    if (s_rd_run) {
        rd_lights(ok);
        (void)reserve_reply(0u);                /* tx_room left CDC_RD_ROOM for it */
        if (s_watch) {
            if (ok && s_rd_open && s_rd.out_len > 2u && s_rd.out_len <= READER_OUT_MAX) {
                watch_answer();
                return;   /* next rd_pump respects pacing and TX space */
            }
            if (s_watch_len) (void)tx_put_own((const uint8_t *)"\r\n", 2u);
        }
        if (!ok) {
            static const char e[] = "err rf\r\n";   /* ABORTED / REJECTED (docs/reader-console.md §1.1) */
            (void)tx_put_own((const uint8_t *)e, sizeof e - 1u);
        } else if (emu) {
            static const char m[] = "ok mode=emulate\r\n";
            (void)tx_put_own((const uint8_t *)m, sizeof m - 1u);
        } else {
            const uint32_t n = s_rd.out_len <= READER_OUT_MAX ? s_rd.out_len : READER_OUT_MAX;
            (void)tx_put_own((const uint8_t *)s_rd.out, n);
        }
    }
    if (last || !s_rd_run) {
        s_rd_run = false;
        rd_wipe();
    }
    rd_pump();
}

/* the close's answer: rx_len 1 = core0's session was open (op_reader). An ABORTED close never ran (a DTR edge's
 * rf_mb_abort_upto covered it: the Aime disconnect aborts up to its own request, posted after the lock's close):
 * core0's session is still open, so the close is owed again (rd_pump posts it). REJECTED cannot be retried
 * (core0 built without the option): the session is taken as closed. */
static void rd_closed(const rf_rsp_t *rs)
{
    if (rs->rc == (int32_t)RF_RC_ABORTED) {
        s_rd_close = true;
        return;
    }
    s_rd_open = false;
    if (s_rd_close_emu && rs->rc == (int32_t)RF_RC_OK && rs->rx_len != 0u) (void)rd_restart();
    s_rd_close_emu = false;
}

/* The console locked to a binary protocol (PN532 / Aime frame): close an open session, no emulation
 * restart (the binary host owns the RF front end now; docs/reader-console.md §9) */
static void rd_lock_close(void)
{
    rf_leds_reader(RF_LED_RESTORE);
    if (!s_rd_open) return;
    s_rd_close = true;
    rd_pump();
}

/* `reader <words>`: words normalized (single spaces, none trailing) */
static void cmd_reader(const char *words)
{
    char reply[48];
    reply[0] = '\0';
    if (reader_cmd_parse(words, &s_rd, reply, sizeof reply) != READER_PARSE_JOB) {
        rd_wipe();
        reply[sizeof reply - 1u] = '\0';
        if (s_rd_lights) rf_leds_reader(reply[0] == 'e' ? RF_LED_ERROR : RF_LED_RESTORE);
        out_s(reply);
        return;
    }
    if (s_rd_lights && rd_card_command()) rf_leds_reader(RF_LED_SCANNING);
    s_watch = s_rd.watch != 0u;
    s_watch_len = 0u;
    s_rd_can_stop = s_watch || s_rd.cmd == RDC_FSCAN || s_rd.cmd == RDC_UDUMP || s_rd.cmd == RDC_VDUMP ||
                    s_rd.cmd == RDC_VBLK || s_rd.cmd == RDC_FSYS || s_rd.cmd == RDC_VINV;
    s_rd_run = true;
    rd_pump();
}

#endif

/* collapse runs of spaces to one and drop trailing ones (reader_cmd_parse's input form; `help reader `) */
static void words_squeeze(char *w)
{
    char *d = w;
    for (const char *p = w; *p; p++) {
        if (*p == ' ' && (d == w || d[-1] == ' ')) continue;
        *d++ = *p;
    }
    if (d != w && d[-1] == ' ') d--;
    *d = '\0';
}

/* Decimal or 0x hex channel values for static colours and animations. */
static bool rgb_byte(const char *s, size_t n, uint8_t *out)
{
    if (n == 0u) return false;
    unsigned base = 10u;
    if (n > 2u && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
        n -= 2u;
        base = 16u;
    }
    unsigned v = 0u;
    for (size_t i = 0; i < n; i++) {
        const char c = s[i];
        unsigned d;
        if (c >= '0' && c <= '9') d = (unsigned)(c - '0');
        else if (base == 16u && c >= 'a' && c <= 'f') d = (unsigned)(c - 'a' + 10);
        else if (base == 16u && c >= 'A' && c <= 'F') d = (unsigned)(c - 'A' + 10);
        else return false;
        v = v * base + d;
        if (v > 255u) return false;
    }
    *out = (uint8_t)v;
    return true;
}

static bool rgb_hex(const char *s, size_t n, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (n == 7u && *s == '#') s++;
    else if (n == 8u && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
    else if (n != 6u) return false;
    char pair[] = "0x00";
    uint8_t *channels[] = { r, g, b };
    for (unsigned i = 0; i < 3; i++) {
        pair[2] = *s++;
        pair[3] = *s++;
        if (!rgb_byte(pair, 4u, channels[i])) return false;
    }
    return true;
}

static bool rgb_word(const char **pp, const char **w, size_t *n)
{
    const char *p = *pp;
    while (*p == ' ') p++;
    if (*p == '\0') return false;
    *w = p;
    while (*p != '\0' && *p != ' ') p++;
    *n = (size_t)(p - *w);
    while (*p == ' ') p++;
    *pp = p;
    return true;
}

static void rgb_reply(uint8_t r, uint8_t g, uint8_t b)
{
    out_s("rgb r=");
    out_dec(r);
    out_s(" g=");
    out_dec(g);
    out_s(" b=");
    out_dec(b);
    out_s("\r\n");
}

/* returns false on a malformed argument (exec_line's /err path); prints the reply on success */
static bool cmd_rgb(const char *args)
{
    const char *rest = args, *w1;
    size_t n1;
    if (!rgb_word(&rest, &w1, &n1)) return false;
#if RF2040_READER_CMD
    if (n1 == 6u && !strncmp(w1, "reader", 6u)) {
        if (!strcmp(rest, "on")) s_rd_lights = true;
        else if (!strcmp(rest, "off")) {
            s_rd_lights = false;
            rf_leds_reader(RF_LED_RESTORE);
        } else if (*rest) return false;
        out_s(s_rd_lights ? "rgb reader=on\r\n" : "rgb reader=off\r\n");
        return true;
    }
#endif
#if RF2040_CARRIER_V1_0_0
    if (n1 == 6u && !strncmp(w1, "stress", 6u)) {
        if (!strcmp(rest, "data")) rf_leds_stress(RF_STRESS_DATA);
        else if (!strcmp(rest, "load")) rf_leds_stress(RF_STRESS_LOAD);
        else if (!strcmp(rest, "off")) rf_leds_stress(RF_STRESS_OFF);
        else if (*rest) return false;
        const rf_led_stress_t mode = rf_leds_stress_mode();
        out_s("rgb stress=");
        out_s(mode == RF_STRESS_DATA ? "data" : mode == RF_STRESS_LOAD ? "load" : "off");
        out_s(" frames="); out_dec(rf_leds_frames()); out_s("\r\n");
        return true;
    }
    if (n1 == 4u && !strncmp(w1, "hold", 4u)) {
        if (!strcmp(rest, "off")) rf_leds_set_hold_enabled(false);
        else if (!strcmp(rest, "on")) rf_leds_set_hold_enabled(true);
        else if (*rest) return false;
        out_s(rf_leds_hold_enabled() ? "rgb hold=on\r\n" : "rgb hold=off\r\n");
        return true;
    }
    if (n1 == 6u && !strncmp(w1, "budget", 6u)) {
        if (*rest) {
            uint8_t ma = RF_RGB_BUDGET_MA;
            if (strcmp(rest, "default")) {
                const bool over = !strncmp(rest, "override ", 9u);
                if (over) rest += 9;
                if (!rgb_byte(rest, strlen(rest), &ma) || over != (ma > RF_RGB_BUDGET_MA)) return false;
            }
            if (!rf_leds_set_budget_ma(ma)) return false;
        }
        const uint8_t ma = rf_leds_budget_ma();
        out_s("rgb budget_ma="); out_dec(ma);
        if (ma > RF_RGB_BUDGET_MA) out_s(" override");
        if (ma > 100u) out_s(" tricolour-unlocked");
        out_s("\r\n");
        return true;
    }
#endif
    if (n1 == 5u && !strncmp(w1, "speed", 5u)) {
        if (*rest) {
            uint8_t speed;
            if (!rgb_byte(rest, strlen(rest), &speed)) return false;
            rf_leds_set_speed(speed);
        }
        out_s("rgb speed="); out_dec(rf_leds_speed()); out_s("\r\n");
        return true;
    }
    if (n1 == 5u && !strncmp(w1, "level", 5u)) {
        if (*rest) {
            uint8_t level;
            if (!rgb_byte(rest, strlen(rest), &level)) return false;
            rf_leds_brightness(level);
        }
        out_s("rgb level="); out_dec(rf_leds_level()); out_s("\r\n");
        return true;
    }
    if (!strcmp(args, "save")) {
        const usb_rgb_result_t result = usb_rgb_save();
        out_s(result == USB_RGB_SAVED ? "rgb saved\r\n" : result == USB_RGB_PENDING ? "rgb pending\r\n" :
              result == USB_RGB_BUSY ? "err busy\r\n" : "err save\r\n");
        return true;
    }
    if (!strcmp(args, "off")) {
        rf_leds_panel(0u, 0u, 0u);
        out_s("rgb off\r\n");
        return true;
    }
    if (!strcmp(args, "test")) {
        rf_leds_selftest_start();
        out_s("rgb test\r\n");
        return true;
    }
    rf_led_effect_t effect = RF_LED_STATIC;
    if (!strcmp(args, "cycle")) effect = RF_LED_CYCLE;
    else if (!strcmp(args, "rainbow")) effect = RF_LED_RAINBOW;
    else if (n1 == 7u && !strncmp(w1, "breathe", 7u)) effect = RF_LED_BREATHE;
    else if (n1 == 5u && !strncmp(w1, "chase", 5u)) effect = RF_LED_CHASE;
    else if (n1 == 4u && !strncmp(w1, "wave", 4u)) effect = RF_LED_WAVE;

    uint8_t r = 0u, g = 0u, b = 0u;
    if (effect && !*rest) r = g = b = 255u;
    else {
        if (effect && !rgb_word(&rest, &w1, &n1)) return false;
        if (*rest) {
            const char *w2, *w3;
            size_t n2, n3;
            if (!rgb_byte(w1, n1, &r) || !rgb_word(&rest, &w2, &n2) || !rgb_byte(w2, n2, &g) ||
                !rgb_word(&rest, &w3, &n3) || !rgb_byte(w3, n3, &b) || *rest) return false;
        } else if (n1 == 3u && !strncmp(w1, "red", 3u)) r = 255u;
        else if (n1 == 5u && !strncmp(w1, "green", 5u)) g = 255u;
        else if (n1 == 4u && !strncmp(w1, "blue", 4u)) b = 255u;
        else if (n1 == 5u && !strncmp(w1, "white", 5u)) r = g = b = 255u;
        else if (!rgb_hex(w1, n1, &r, &g, &b)) return false;
    }
    if (effect) {
        rf_leds_effect(effect, r, g, b);
        out_s("rgb "); out_s(args); out_s("\r\n");
    } else {
        rf_leds_panel(r, g, b);
        rgb_reply(r, g, b);
    }
    return true;
}

/* Only sniff, help and reader can emit more than 192 bytes immediately.
 * stats has its own flow-controlled printer. */
static bool exec_line(void)
{
    const bool overflow = s_line_n >= sizeof s_line;
    s_line[overflow ? sizeof s_line - 1u : s_line_n] = '\0';
    char *cmd = s_line;
    while (*cmd == ' ') cmd++;
    const bool blank = !*cmd && !overflow && !s_bad_line;
    /* Skip at most one slash before sizing the reply. A bare slash or "/ cmd" leaves
     * an empty verb, which is invalid. Do not modify s_line until the reservation succeeds. */
    const bool slash = *cmd == '/';
    if (slash) cmd++;
    const uint32_t need = blank ? 0u : !strncmp(cmd, "help", 4u) ? CDC_HELP_OUT :
                          !strncmp(cmd, "sniff", 5u) ? CDC_SNIFF_OUT :
#if RF2040_READER_CMD
                          !strncmp(cmd, "reader", 6u) ? READER_OUT_MAX :   /* the first step's answer (§1.1) */
#endif
                          192u;
    /* Reserve both before echoing Enter. A backpressured retry must never duplicate it. */
    if (!reserve_reply(2u + need)) return false;
    out_s("\r\n");
    if (blank) return true;
    S.lines++;
    if (overflow || s_bad_line) {
        out_s(slash ? "err\r\n" : overflow ? "err len\r\n" : "err unsupported\r\n");
        S.errs++;
        return true;
    }
    /* Keep the original spelling before splitting words in place. */
    memcpy(s_history[s_history_next], s_line, s_line_n + 1u);
    s_history_next = (s_history_next + 1u) % HISTORY_SIZE;
    if (s_history_count < HISTORY_SIZE) s_history_count++;
    char *args = cmd;
    while (*args && *args != ' ') args++;
    if (*args) *args++ = '\0';
    while (*args == ' ') args++;
    words_squeeze(args);

    /* As on FeLeeCa, only these three diagnostic commands ignore extra arguments. */
    S.cmds++;
    if (!strcmp(cmd, "help")) {
        if (!strcmp(args, "stats")) out_s(s_help_stats);
        else if (!strcmp(args, "usb")) out_s(s_help_usb);
        else if (!strcmp(args, "tag")) help_tag();
#if RF2040_READER_CMD
        else if (!strcmp(args, "reader")) out_s(s_help_reader);
#endif
        else out_s(s_help);
    } else if (!strcmp(cmd, "ping")) {
        out_s("ok pong\r\n");
    } else if (!strcmp(cmd, "info")) {
        cmd_info();
#if RF2040_READER_CMD
    } else if (!strcmp(cmd, "reader")) {      /* docs/reader-console.md §1.1 */
        cmd_reader(args);
#endif
#if RF2040_ARCADE
    } else if (!strcmp(cmd, "arcade")) {
        if (!strcmp(args, "16")) game_minor = 6;
        else if (!strcmp(args, "17")) game_minor = 7;
        else if (!strcmp(args, "p1")) game_player = 1;
        else if (!strcmp(args, "p2") && game_nodes == 2) game_player = 2;
        else if (!strcmp(args, "single")) game_nodes = game_player = 1;
        else if (!strcmp(args, "dual")) game_nodes = 2;
        else if (!strcmp(args, "default")) {
            game_minor = RF2040_ICCA_MINOR;
            game_player = RF2040_ICCA_PLAYER;
            game_nodes = RF2040_ICCA_NODES;
        } else if (*args) goto unsupported;
        out_s("arcade aime taiko icca=1."); out_dec(game_minor);
        out_s(" nodes="); out_dec(game_nodes);
        out_s(" player="); out_dec(game_player); out_s("\r\n");
#endif
    } else if (!strcmp(cmd, "rgb")) {
        if (!cmd_rgb(args)) goto unsupported;
    } else if (!strcmp(cmd, "msc")) {
        if (!cmd_msc(args)) goto unsupported;
    } else if (!strcmp(cmd, "tag")) {
        if (!cmd_tag(args)) goto unsupported;
    } else if (!strcmp(cmd, "stats")) {
        if (!cmd_stats(args)) goto unsupported;
    } else if (!strcmp(cmd, "log")) {
        if (!cmd_log(args)) goto unsupported;
    } else if (!strcmp(cmd, "format")) {
        if (*args && strcmp(args, "status")) goto unsupported;
        const usb_format_result_t r = *args ? usb_msc_format_status() : usb_msc_format();
        out_s(r == USB_FORMAT_OK ? "format ok\r\n" : r == USB_FORMAT_REFUSED ? "format refused\r\n" :
              r == USB_FORMAT_PENDING ? "format pending\r\n" : r == USB_FORMAT_NONE ? "format none\r\n" :
              "format failed\r\n");
    } else if (*args) {
        goto unsupported;
    } else if (!strcmp(cmd, "board")) {
        cmd_board();
    } else if (!strcmp(cmd, "clock")) {
        cmd_clock();
    } else if (!strcmp(cmd, "status")) {
        cmd_status();
    } else if (!strcmp(cmd, "boot") || !strcmp(cmd, "reset")) {
        reboot(cmd[0] == 'b', false);
    } else if (!strcmp(cmd, "bootsel") || !strcmp(cmd, "reboot")) {
        reboot(cmd[0] == 'b', true);
    } else if (!strcmp(cmd, "ver")) {
        out_s("ver rf2040 m3 ");
        out_hex(USB_DESC_VID, 4u);
        out_s(":");
        out_hex(USB_DESC_PID, 4u);
        out_s(RF2040_USB_COMPAT_STRINGS ? " compat\r\n" : " default\r\n");
    } else if (!strcmp(cmd, "set")) {
        cmd_set();
    } else if (!strcmp(cmd, "sniff")) {
        cmd_sniff();
    } else {
unsupported:
        S.cmds--;
        S.errs++;
        out_s(slash ? "err\r\n" : "err unsupported\r\n");
    }
    return true;
}

#if RF2040_AIME_CMD
static bool aime_post(uint16_t seq, rf_aime_job_t *job)
{
    const rf_req_t rq = { .op = RF_OP_AIME, .src = RF_SRC_CDC, .seq = seq, .p = job };
    if (!rf_mb_req_push(RF_LANE_REQ, &rq)) return false;
    s_aime_seq = seq;
    return true;
}

static void aime_reply(int n)
{
    if (n <= 0 || n > AIME_TX_MAX) n = aime_busy(&s_aime.rx, s_aime.out, sizeof s_aime.out);
#if RF2040_ARCADE
    n = game_aime_reply(n);
#endif
    if (n > 0) (void)tx_put(s_aime.out, (uint32_t)n);
    aime_rx_init(&s_aime.rx);
}
#endif

static void forget_line(void)
{
    s_history_depth = 0;
    s_escape = ESC_NONE;
    s_line_n = 0u;
    s_bad_line = false;
    s_after_cr = false;
    s_held_u = 0u;
}

/* Complete only the last word. feed() holds text while sniff, stats or watch
 * owns s_sniff_line, so we can use it for the context and then the menu. */
static const struct { const char *context, *words; } tab_words[] = {
    { "", "help ping info boot reset ver board clock status log set stats sniff tag rgb format msc reboot bootsel"
#if RF2040_READER_CMD
          " reader"
#endif
#if RF2040_ARCADE
          " arcade"
#endif
    },
    { "help", "stats usb tag"
#if RF2040_READER_CMD
              " reader"
#endif
    },
    { "log", "on off status" },
    { "format", "status" },
    { "msc", "status sync on off toggle" },
    { "tag", "status start stop" },
    { "rgb breathe", "red green blue white" },
    { "rgb wave", "red green blue white" },
    { "rgb chase", "red green blue white" },
#if RF2040_READER_CMD
    { "rgb reader", "on off" },
#endif
    { "rgb", "red green blue white off test save level speed breathe cycle chase wave rainbow"
#if RF2040_READER_CMD
             " reader"
#endif
#if RF2040_CARRIER_V1_0_0
             " budget hold stress"
#endif
    },
#if RF2040_CARRIER_V1_0_0
    { "rgb budget", "default override" },
    { "rgb hold", "on off" },
    { "rgb stress", "data load off" },
#endif
#if RF2040_ARCADE
    { "arcade", "16 17 p1 p2 single dual default" },
#endif
#if RF2040_READER_CMD
    { "reader", "open close stop poll watch fpoll fblk fread fsys uinfo upage udump mblk vinv vinfo vblk vdump"
#if RF2040_CARRIER_V1_0_0
                " bias noise rx"
#else
                " dac"
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
                " ask tx fscan"
#endif
#endif
    },
    { "reader open", "force" }, { "reader close", "force" },
    { "reader poll", "a f b v" }, { "reader watch", "a f b v" },
    { "reader udump", "auto" },
#if RF2040_CARRIER_V1_0_0
    { "reader bias", "auto low high" },
    { "reader noise", "on off" }, { "reader rx", "a f b v" },
#else
    { "reader dac", "auto" },
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    { "reader ask", "full high mid low" }, { "reader tx", "full high mid low" },
    { "reader fscan", "full high mid low" },
#endif
#endif
#endif
};

typedef struct {
    const char *prefix;
    size_t typed, used, common;
} tab_menu_t;

static void tab_offer(tab_menu_t *m, const char *word, size_t len)
{
    if (len < m->typed || memcmp(word, m->prefix, m->typed)) return;
    if (m->used + 1u + len > sizeof s_sniff_line) return;
    if (!m->used) m->common = len;
    else {
        size_t i = m->typed;
        while (i < len && i < m->common && s_sniff_line[i] == word[i]) i++;
        m->common = i;
        s_sniff_line[m->used++] = ' ';
    }
    memcpy(s_sniff_line + m->used, word, len);
    m->used += len;
}

static void tab_choices(tab_menu_t *m)
{
    if (!strcmp(s_sniff_line, "tag start")) {
        for (size_t i = 0; i < TAG_TYPES; i++)
            tab_offer(m, s_tag_types[i].name, strlen(s_tag_types[i].name));
    } else if (!strcmp(s_sniff_line, "stats")) {
        rf_stats_vals_t v;
        for (uint8_t part = SP_C0; part < SP_END; part++)
            for (uint32_t i = 0; stats_group(part, i, &v); i++)
                tab_offer(m, v.g->name, strlen(v.g->name));
    } else {
        for (size_t i = 0; i < sizeof tab_words / sizeof tab_words[0]; i++) {
            if (strcmp(s_sniff_line, tab_words[i].context)) continue;
            const char *p = tab_words[i].words;
            while (*p) {
                const char *word = p;
                while (*p && *p != ' ') p++;
                tab_offer(m, word, (size_t)(p - word));
                if (*p) p++;
            }
            return;
        }
    }
}

static bool complete_line(void)
{
    _Static_assert(CDC_SNIFF_LINE + CDC_LINE_MAX + 6u <= CDC_TX, "menu, redraw and mirror newline");
    if (s_bad_line || s_line_n >= sizeof s_line) return true;
    const char *cmd = s_line, *end = s_line + s_line_n;
    while (cmd < end && *cmd == ' ') cmd++;
    if (cmd < end && *cmd == '/') {
        cmd++;
        if (cmd < end && (*cmd == ' ' || *cmd == '/')) return true;
    }
    const char *word = end;
    while (word > cmd && word[-1] != ' ') word--;
    memcpy(s_sniff_line, cmd, (size_t)(word - cmd));
    s_sniff_line[word - cmd] = '\0';
    words_squeeze(s_sniff_line);
    tab_menu_t m = { .prefix = word, .typed = (size_t)(end - word) };
    tab_choices(&m);
    if (!m.used) return true;

    /* Reserve before editing. With a full ring, feed() retries the same Tab. */
    if (m.common == m.used || m.common > m.typed) {
        size_t n = m.common - m.typed;
        if (s_line_n + n >= sizeof s_line) return true;
        if (m.common == m.used && s_line_n + n + 1u < sizeof s_line) {
            s_sniff_line[m.common] = ' ';
            n++;
        }
        if (!reserve_reply((uint32_t)n)) return false;
        memcpy(s_line + s_line_n, s_sniff_line + m.typed, n);
        (void)tx_put((const uint8_t *)s_line + s_line_n, (uint32_t)n);
        s_line_n += (uint32_t)n;
    } else {
        if (!reserve_reply((uint32_t)m.used + s_line_n + 4u)) return false;
        out_s("\r\n");
        (void)tx_put((const uint8_t *)s_sniff_line, (uint32_t)m.used);
        out_s("\r\n");
        (void)tx_put((const uint8_t *)s_line, s_line_n);
    }
    return true;
}

/* Depth zero is the unfinished input, restored by Down past the newest entry. */
static bool history_move(bool older)
{
    if (s_bad_line || s_line_n >= sizeof s_line ||
        (older ? s_history_depth == s_history_count : !s_history_depth)) return true;
    unsigned depth = older ? s_history_depth + 1u : s_history_depth - 1u;
    const char *line = depth ? s_history[(s_history_next + HISTORY_SIZE - depth) % HISTORY_SIZE] : s_draft;
    const uint32_t n = (uint32_t)strlen(line);
    if (!reserve_reply(5u + n)) return false;
    if (!s_history_depth) {
        memcpy(s_draft, s_line, s_line_n);
        s_draft[s_line_n] = 0;
    }
    s_history_depth = depth;
    memcpy(s_line, line, n + 1u);
    s_line_n = n;
    out_s("\r\033[2K");
    out_s(line);
    return true;
}

static bool text_byte(uint8_t c)
{
    /* CSI and application cursor keys can span several USB packets.
     * Retry the final byte unchanged when the TX ring is full. */
    if (s_escape != ESC_NONE || c == 0x1bu) {
        s_after_cr = false;
        if (c == 0x1bu) {
            s_escape = ESC_START;
            return true;
        }
        if (s_escape == ESC_START && (c == '[' || c == 'O')) {
            s_escape = ESC_ARROW;
            return true;
        }
        if (s_escape == ESC_ARROW && (c == 'A' || c == 'B')) {
            if (!history_move(c == 'A')) return false;
            s_escape = ESC_NONE;
            return true;
        }
        s_escape = ESC_NONE;
        s_bad_line = true;
    }
    if (s_after_cr && c == '\n') {
        s_after_cr = false;
        return true;
    }
    if (c == '\r' || c == '\n') {
        if (!exec_line()) return false;
        forget_line();
        s_after_cr = c == '\r';
        return true;
    } else if (c == '\t') {
        if (!complete_line()) return false;
    } else if (c == '\b' || c == 0x7fu) {
        if (s_line_n) {
            if (!reserve_reply(3u)) return false;
            out_s("\b \b");
            s_line_n--;
        }
    } else if (c < 0x20u) {
        s_bad_line = true;
    } else {
        if (!reserve_reply(1u)) return false;
        (void)tx_put(&c, 1u);
        if (s_line_n < sizeof s_line - 1u) s_line[s_line_n] = (char)c;
        if (s_line_n < UINT32_MAX) s_line_n++;
    }
    s_after_cr = false;
    return true;
}

#if RF2040_READER_CMD
/* While a read runs, look only at a possible stop at the start of the
 * immediately following line. Hold any matching prefix across USB packets.
 * An unrelated line, partial match or binary sync waits, in wire order. */
static bool rd_stop_byte(uint8_t c)
{
    if (!s_rd_can_stop || s_rd_cancel) return false;
    if (s_after_cr && c == '\n') {
        s_after_cr = false;
        return true;
    }
    const bool ctrl_c = (s_watch || !s_rd_prefix) && c == 3u;
    if (ctrl_c) s_rd_prefix = 0u;
    /* Keep the exact prefix for normal echo and editing after the job returns. */
    const bool slash = s_rd_prefix != 0u && s_line[0] == '/';
    const unsigned pos = s_rd_prefix - (slash ? 1u : 0u);
    if (!ctrl_c && pos < sizeof rd_stop - 1u) {
        if (!(s_rd_prefix == 0u && c == '/') && c != (uint8_t)rd_stop[pos]) return false;
        s_after_cr = false;
        s_line[s_rd_prefix++] = (char)c;
        return true;
    }
    if (!ctrl_c && c != '\r' && c != '\n') return false;
    s_rd_cancel = true;
    if (s_rd_seq != 0u) rf_mb_abort_upto(RF_SRC_CDC, s_rd_seq);
    rd_pump();
    /* Leave Enter in the RX queue. After the error the normal parser
     * echoes and acknowledges reader stop, or resumes editing its prefix. */
    return ctrl_c;
}

static bool rd_release_prefix(void)
{
    if (!s_rd_prefix || s_rd_run) return true;
    if (!reserve_reply(s_rd_prefix)) return false;
    (void)tx_put((const uint8_t *)s_line, s_rd_prefix);
    s_line_n = s_rd_prefix;
    s_rd_prefix = 0u;
    return true;
}
#endif

/* A libnfc wake starts with 55 55 00, even if split across reads. Keep just
 * the two possible wake bytes out of the echo stream until text follows or
 * the user pauses. A binary preamble discards them, even mid-line. */
static bool release_u(void)
{
    while (s_held_u) {
        if (!text_byte('U')) return false;
        s_held_u--;
    }
    return true;
}

#if !RF2040_AIME_CMD
/* Even without the optional protocol, never execute text inside an E0 packet.
 * Discard its declared length (including the checksum after LEN), counting
 * escaped pairs as one byte. A fresh sync or idle gap bounds a truncated packet. */
static void skip_byte(uint8_t c)
{
    if (c == 0xe0u) {
        s_skip = 256u;                            /* next byte is LEN */
        s_skip_escape = false;
    } else if (c == 0xd0u && !s_skip_escape) {
        s_skip_escape = true;
    } else {
        if (s_skip_escape) c++;
        s_skip_escape = false;
        if (s_skip == 256u) {
            s_skip_len = c;
            s_skip = c >= 5u ? c : 0u;
            if (s_skip == 0u) s_bad_header = GUARD_E0;
        } else {
            /* PLEN follows ADDR, SEQ and CMD. A disagreement leaves the
             * end of the binary payload unknown even in console-only builds. */
            if (s_skip + 3u == s_skip_len && c + 5u != s_skip_len) s_bad_header = GUARD_E0;
            s_skip--;
        }
    }
}
#endif

/* Reconsider protocol ownership after each byte until a valid frame selects
 * one binary protocol. Only the idle scanner may see console text or E0. */
static uint32_t feed(const uint8_t *b, uint32_t n)
{
    uint32_t i = 0u;
    s_wait_tx = false;
    while (i < n) {
        /* A disconnected PN532 session can still own a job. Queue its deferred
         * field-off before any new session's radio-on. */
        if (s_tag_wait || s_sniff_seq != 0u || s_stats_ph != ST_IDLE || s_sess.reinit ||
            s_sess.field_pending || s_sess.field_seq) return i;
#if RF2040_AIME_CMD
        if (s_aime_seq != 0u || s_aime_close != 0u) return i;
#endif
#if RF2040_READER_CMD
        /* one reader command at a time; nothing new before the job is back and a console close is done. A
         * close the binary lock posted (s_console false: no console line can follow before a DTR edge) does
         * not hold the binary host's bytes: it may wait behind that host's own continuation (an InList with
         * no card, same source: held by the dispatcher), which only the host's ACK-abort ends. */
        if (s_rd_run) {
            /* There is no editable prompt during a read. A Tab must not
             * stop a watch or write over the current watch display. */
            if (b[i] == '\t') {
                i++;
                continue;
            }
            if (!rd_stop_byte(b[i])) {
                /* An indefinite watch must never strand another command
                 * ahead of stop. End it and replay the unmatched input. */
                if (s_watch && !s_rd_cancel) {
                    s_rd_cancel = true;
                    if (s_rd_seq) rf_mb_abort_upto(RF_SRC_CDC, s_rd_seq);
                    rd_pump();
                }
                return i;
            }
            i++;
            continue;
        }
        if (s_rd_seq != 0u || ((s_rd_close || s_rd_close_seq != 0u) && s_console)) return i;
        if (!rd_release_prefix()) break;
#endif
        const uint8_t c = b[i];
        const bool idle = s_console && s_dtr && pn_rx_scanning(&s_sess.rx);
#if RF2040_ARCADE
        /* Do not inspect a byte inside an Aime or PN532 body. At 38400,
         * E0 still selects Aime. Only 00 FF at that rate is Namco. */
        if (!game_active && idle && !s_aime.rx.in_frame && s_bad_header == GUARD_NONE &&
            (c == 0xaa || (game_baud == 38400 && c == 255 && s_sess.rx.prev == 0))) {
            bool taiko = c != 0xaa;
            forget_line();
            pn_rx_reset(&s_sess.rx);
            s_console = s_log = false;
#if RF2040_READER_CMD
            rd_lock_close();
#endif
            game_begin(taiko);
            if (taiko) { arc_feed(&game, 0); arc_feed(&game, 0); }
        }
        if (game_active) {
            if (!game_drain() || !reserve_reply(ARC_FRAME + 6)) break;
            if (!arc_feed(&game, c)) break;
            ++i;
            if (!game_drain()) break;
            continue;
        }
#endif
        const bool sync = idle && s_bad_header != GUARD_PN && c == 0xe0u;
        if (sync) {
            forget_line();
            s_bad_header = GUARD_NONE;
            s_pn_postamble = false;
            pn_rx_reset(&s_sess.rx);
        }
#if RF2040_AIME_CMD
        if (s_aime_locked || s_aime.rx.in_frame || sync) {
            if (!reserve_reply(AIME_TX_MAX)) break;
            if (aime_rx_byte(&s_aime.rx, b[i++])) {
                s_aime_locked = true;
                s_console = s_log = false;
#if RF2040_READER_CMD
                rd_lock_close();                  /* ahead of the Aime request (lower seq) */
#endif
                if (!aime_post(rf_mb_next_seq(RF_SRC_CDC), &s_aime)) aime_reply(0);
            } else if (!s_aime_locked && !s_aime.rx.in_frame &&
                       (s_aime.rx.have == 1u || aime_plen(&s_aime.rx) + 5u != s_aime.rx.buf[0])) {
                s_bad_header = GUARD_E0;   /* invalid LEN or inconsistent PLEN */
            }
            continue;
        }
#else
        if (s_skip || sync) {
            skip_byte(c);
            i++;
            continue;
        }
#endif
#if RF2040_ARCADE
        if (binary_only) {
            /* Only arcade readers operate without DTR. Consume ordinary PN532
             * frames without executing them or inspecting their payload as sync. */
            (void)pn_rx_byte(&s_sess.rx, c);
            ++i;
            continue;
        }
#endif
        if (idle && s_bad_header == GUARD_NONE && c > 0u && c <= 0x7fu) {
            /* An intervening character breaks a possible 00 FF sync. */
            if (s_sess.rx.prev == 0u) pn_rx_reset(&s_sess.rx);
            s_pn_postamble = false;
            if (c == 'U' && s_held_u < 2u) {
                s_held_u++;
            } else if (!release_u() || !text_byte(c)) {
                break;
            }
            i++;
            continue;
        }
        s_held_u = 0u;
        s_after_cr = false;
        /* A local command or NACK can write a complete reply on any byte,
         * even after the first frame locked us to binary mode. Stop at that
         * byte until the host drains the ring. While a job owns the session
         * another frame can only abort it, never emit a second reply. */
        if (s_dtr && !reserve_reply(PN532_FRAME_MAX + PN532_ACK_LEN)) break;
        const uint32_t f0 = s_sess.frames, bad = s_sess.rx.bad_lcs;
        const uint32_t k = pn532_sess_rx(&s_sess, &b[i], 1u);
        if (s_sess.frames != f0) {
            s_console = s_log = false;
#if RF2040_READER_CMD
            rd_lock_close();                      /* after the frame's request: that RF op ended it already */
#endif
        }
        if (s_sess.rx.bad_lcs != bad) s_bad_header = GUARD_PN;
        if (s_console && s_dtr) {
            if (!pn_rx_scanning(&s_sess.rx)) {
                if (idle) forget_line();          /* actual 00 FF */
                s_pn_postamble = false;
            } else if (!idle) {
                s_pn_postamble = true;
            } else {
                if (s_bad_header == GUARD_NONE && !(s_pn_postamble && c == 0u)) s_bad_line = true;
                s_pn_postamble = false;
            }
        }
        i += k;
        if (k == 0u) return i;                    /* held until the in-flight response */
    }
    s_wait_tx = i < n;
    return i;
}

static void disconnect(void)
{
    S.disconnects++;
#if RF2040_CARRIER_V1_0_0
    rf_leds_stress(RF_STRESS_OFF);
#endif
#if RF2040_ARCADE
    if (game_active || s_aime_locked) rf_leds_panel(0, 0, 0);
    game_active = false;
#endif
    s_tag_wait = false;                      /* committed Mode writes survive closing the terminal */
    pn532_sess_disconnect(&s_sess);
    /* Drop pipelined input beyond the current read on close, before the next host opens. */
    if (!s_dtr) tud_cdc_read_flush();
#if RF2040_AIME_CMD
    if (s_aime_locked) {
        if (s_aime_seq != 0u) rf_mb_abort_upto(RF_SRC_CDC, s_aime_seq);
        s_aime_close = rf_mb_next_seq(RF_SRC_CDC);
        s_aime_locked = false;
    }
    if (s_aime_seq == 0u) aime_rx_init(&s_aime.rx);
#else
    s_skip = 0u;
#endif
    s_rx_n = s_rx_off = 0u;
    s_tx_head = s_tx_tail = 0u;
    (void)tud_cdc_write_clear();
    s_console = true;
    s_wait_tx = s_pn_postamble = false;
    s_bad_header = GUARD_NONE;
    forget_line();
    history_clear();
    s_log = false;
    s_log_bol = true;
    s_sniff_drop = s_sniff_seq != 0u;
    if (s_stats_ph == ST_WAIT) s_stats_drop = true;   /* core0 still owns s_stats_buf: wait for its answer */
    else s_stats_ph = ST_IDLE;
#if RF2040_READER_CMD
    /* docs/reader-console.md §1.1: abandon the command (an outstanding step aborted, its answer consumed
     * silently, s_rd untouched until then), close an open session (or one the outstanding step may open)
     * once that answer is back, then the emulation restart rule */
    rf_leds_reader(RF_LED_RESTORE);
    s_watch = false;
    s_rd_run = s_rd_cancel = false;
    s_rd_prefix = 0u;
    if (s_rd_seq != 0u) rf_mb_abort_upto(RF_SRC_CDC, s_rd_seq);
    else rd_wipe();
    if (s_rd_open || s_rd_seq != 0u || s_rd_close || s_rd_close_seq != 0u) {
        s_rd_close = s_rd_close || s_rd_close_seq == 0u;
        s_rd_close_emu = true;
    }
#endif
}

void usb_cdc_task(void)
{
    /* Only an explicit DTR fall can request BOOTSEL. Run the bounded flash
     * sync outside tud_task, once, without waiting for a closed port's reply. */
    if (!tud_mounted()) s_touch = TOUCH_IDLE;
    if (s_touch == TOUCH_PENDING) {
        s_touch = TOUCH_IDLE;
        if (reboot_ready()) {
            usb_msc_rebooting(true);
            reset_device(true);
            return;
        }
    }
#if RF2040_ARCADE
    /* ICCA has its own 750 ms RF shutdown. Keep its node state across
     * idle gaps so a polling host need not repeat session setup. */
    const bool acio = game_active && game.cfg.profile != ARC_TAIKO;
    if (binary_only && !tud_mounted()) binary_only = false;
    /* Taiko A0 can wait over five seconds. Once submitted, arc_tick()
     * owns the RF deadline. Count idle time from the end of that wait. */
    if (binary_only && game_active && !acio && game.pending && !game.req_len && !tud_suspended()) {
        binary_last_ms = usb_now_ms();
    } else if (binary_only && !acio && usb_now_ms() - binary_last_ms >= 5000u) {
        if (tud_cdc_available()) {
            /* Close while logically open so the new session's OUT survives. */
            disconnect();
            binary_last_ms = usb_now_ms();
        } else binary_only = false;
    }
    if (!s_dtr && tud_mounted() && !tud_suspended() && tud_cdc_available() &&
        !(tud_cdc_get_line_state() & 1u) && game_rate_supported()) {
        binary_only = true;
        binary_last_ms = usb_now_ms();
    }
#endif
    const bool dtr = port_open();
    if (dtr != s_dtr) {                         /* also caught by tud_cdc_line_state_cb */
        s_dtr = dtr;
        disconnect();
    }
    /* Leave OUT queued and give delayed IN transfers a chance on resume.
     * Real disconnects must still release their field if a lane was full. */
    const bool suspended = tud_mounted() && tud_suspended();
#if RF2040_ARCADE
    /* Keep the ICCA idle deadline running during USB suspend. Only cancel
     * and retry a close here. New scans wait for game_task() on resume. */
    if (game_active && (!suspended || acio)) {
        arc_tick(&game, usb_now_ms());
        if (arc_take_cancel(&game)) pn532_sess_disconnect(&s_sess);
        if (suspended) (void)pn532_sess_poll(&s_sess);
    }
#endif
    if (suspended && s_dtr) return;
#if RF2040_AIME_CMD
    /* Retry a close if the mailbox was full. New bytes wait until the old session is gone. */
    if (s_aime_close != 0u && s_aime_seq == 0u) (void)aime_post(s_aime_close, NULL);
#endif
#if RF2040_READER_CMD
    rd_pump();                                  /* a paced step / the console close owed (full mailbox, room) */
    if (!rd_release_prefix()) s_wait_tx = true;  /* even a partial line can be the last USB packet */
#endif
    tag_pump();
    (void)pn532_sess_poll(&s_sess);            /* retry a field-off even when the port stays closed */
    if (suspended) return;
    if (!s_dtr && tud_cdc_available()) tud_cdc_read_flush();
    for (uint32_t r = 0; s_dtr && r < CDC_READS; r++) {
        if (s_rx_off == s_rx_n) {
            s_rx_off = 0u;
            s_rx_n = tud_cdc_available() != 0u ? tud_cdc_read(s_rx, CDC_CHUNK) : 0u;
            S.rx_bytes += s_rx_n;
#if RF2040_ARCADE
            if (binary_only && s_rx_n) {
                /* After a long pause a different prefix may start another
                 * game at the same rate. AA resumes the existing ICCA. */
                uint32_t now = usb_now_ms();
                if (game_active && game.cfg.profile != ARC_TAIKO &&
                    now - binary_last_ms >= 5000u && s_rx[0] != 0xaa) {
                    game_active = false;
                    s_console = true;
                }
                binary_last_ms = now;
            }
#endif
            if (s_rx_n == 0u) break;
        }
        const uint32_t k = feed(&s_rx[s_rx_off], s_rx_n - s_rx_off);
        if (k != 0u && s_console) s_last_rx_ms = (uint16_t)usb_now_ms();
#if RF2040_AIME_CMD
        if (k != 0u && s_aime_seq == 0u && s_aime.rx.in_frame)
            aime_rx_seen(&s_aime.rx, (uint16_t)usb_now_ms());
#endif
        s_rx_off += k;
        if (k == 0u) break;
    }
    if (s_rx_off == s_rx_n && tud_cdc_available() == 0u) {
        const uint16_t now_ms = (uint16_t)usb_now_ms();
        if (s_held_u && (uint16_t)(now_ms - s_last_rx_ms) >= 100u)
            s_wait_tx = !release_u();
        if ((uint16_t)(now_ms - s_last_rx_ms) >= 200u) {
            s_bad_header = GUARD_NONE;
#if RF2040_ARCADE
            /* A truncated, ignored PN532 body must not mask the next game. */
            if (binary_only && s_console && (!pn_rx_scanning(&s_sess.rx) || s_sess.rx.prev == 0u))
                pn_rx_reset(&s_sess.rx);
#endif
#if !RF2040_AIME_CMD
            s_skip = 0u;
#endif
        }
#if RF2040_AIME_CMD
        if (s_aime_seq == 0u && s_aime.rx.in_frame) (void)aime_rx_expire(&s_aime.rx, now_ms);
#endif
    }
    stats_pump();
    tx_pump();
#if RF2040_ARCADE
    game_task(); /* host ACK was queued before core0 starts */
    if (game_active && game_drain()) tx_pump();
#endif
}

static uint32_t line_hex(uint32_t o, uint32_t v, uint32_t digits)
{
    static const char hx[] = "0123456789ABCDEF";
    for (uint32_t i = 0; i < digits; i++) s_sniff_line[o + i] = hx[(v >> (4u * (digits - 1u - i))) & 0xFu];
    return o + digits;
}

/* The fetched records (whole, sniff_rec.h), one console line each, each put whole or dropped. */
static void sniff_lines(uint32_t n)
{
    uint32_t o = 0u;
    for (;;) {
        rf_sniff_rec_t h;
        const uint8_t *d, *par;
        const uint32_t k = rf_sniff_rec_parse(&s_sniff_buf[o], n - o, &h, &d, &par);
        if (k == 0u) break;
        o += k;
        const uint32_t nb = ((uint32_t)h.nbits + 7u) >> 3, np = (nb + 7u) >> 3;
        uint32_t l = 0u;
        memcpy(s_sniff_line, "sniff ", 6u);
        l = line_hex(6u, h.t_nfc, 8u);
        s_sniff_line[l++] = ' ';
        l = line_hex(l, h.flags, 2u);
        s_sniff_line[l++] = ' ';
        l = line_hex(l, h.proto, 2u);
        s_sniff_line[l++] = ' ';
        char dec[5];
        uint32_t v = h.nbits, nd = 0u;
        do { dec[nd++] = (char)('0' + v % 10u); v /= 10u; } while (v != 0u && nd < sizeof dec);
        while (nd != 0u) s_sniff_line[l++] = dec[--nd];
        if (nb != 0u) {
            s_sniff_line[l++] = ' ';
            for (uint32_t i = 0; i < nb; i++) l = line_hex(l, d[i], 2u);
            s_sniff_line[l++] = ' ';
            for (uint32_t i = 0; i < np; i++) l = line_hex(l, par[i], 2u);
        }
        s_sniff_line[l++] = '\r';
        s_sniff_line[l++] = '\n';
        (void)tx_put((const uint8_t *)s_sniff_line, l);
    }
}

bool usb_cdc_rsp(const rf_rsp_t *rs)
{
    if (rs->src != (uint8_t)RF_SRC_CDC) return false;
#if RF2040_READER_CMD
    if (rs->op == (uint8_t)RF_OP_READER) {
        if (s_rd_seq != 0u && rs->seq == s_rd_seq) {
            s_rd_seq = 0u;
            rd_answer(rs);
            return true;
        }
        if (s_rd_close_seq != 0u && rs->seq == s_rd_close_seq) {
            s_rd_close_seq = 0u;
            rd_closed(rs);
            rd_pump();
            return true;
        }
    }
#endif
#if RF2040_AIME_CMD
    if (rs->op == RF_OP_AIME && s_aime_seq != 0u && rs->seq == s_aime_seq) {
        s_aime_seq = 0u;
        if (s_aime_close == 0u) {
            aime_reply(rs->rc);
        } else {
            aime_rx_init(&s_aime.rx);             /* orphan or close, neither has a wire reply */
            if (rs->seq == s_aime_close) s_aime_close = 0u;
        }
        return true;
    }
#endif
    if (s_sniff_seq != 0u && rs->op == (uint8_t)RF_OP_SNIFF_FETCH && rs->seq == s_sniff_seq) {
        s_sniff_seq = 0u;
        if (s_sniff_drop) {
            s_sniff_drop = false;
            return true;
        }
        (void)reserve_reply(0u);                /* the mirror left room (tx_room) */
        if (rs->rc < 0) {
            out_s("sniff off\r\n");
        } else if (rs->rx_len == 0u) {
            out_s("sniff none\r\n");
        } else {
            sniff_lines(rs->rx_len <= CDC_SNIFF_MAX ? rs->rx_len : CDC_SNIFF_MAX);
        }
        return true;
    }
    if (s_stats_seq != 0u && rs->op == (uint8_t)RF_OP_STATS && rs->seq == s_stats_seq) {
        s_stats_seq = 0u;
        s_stats_c0 = rs->rc == (int32_t)sizeof s_stats_buf && s_stats_buf.magic == RF_STATS_C0_MAGIC;
        s_stats_ph = s_stats_drop ? ST_IDLE : ST_PRINT;
        s_stats_drop = false;
        return true;
    }
    return pn532_sess_rsp(&s_sess, rs);
}

/* ---------------------------------------------------------------- /log mirror (§6.6, host_link) */
/* all: the UART drain already took b[0, n) (mirror what fits, drop the rest: the UART governs); else
 * the mirror is the only sink: take what fits. Each line is prefixed "# " like the UART drain. Returns
 * the bytes taken. */
uint32_t usb_cdc_log_sink(const uint8_t *b, uint32_t n, bool all)
{
    uint8_t o[4];
    uint32_t i = 0u;
    /* Don't interleave diagnostic text with the user's echoed input. */
    while (!s_wait_tx && !s_line_n && !s_held_u && i < n) {
        uint32_t k = 0u;
        const uint8_t c = b[i];
        if (c != '\r') {
            if (s_log_bol) {
                o[k++] = '#';
                o[k++] = ' ';
            }
            if (c == '\n') o[k++] = '\r';
            o[k++] = c;
        }
        if (k > tx_room() || !tud_cdc_connected()) break;
        if (k != 0u) {
            (void)tx_put(o, k);
            s_log_bol = c == '\n';
            S.log_bytes += k;
        }
        i++;
    }
    if (all) {
        S.log_dropped += n - i;
        return n;
    }
    return i;
}

/* ---------------------------------------------------------------- TinyUSB CDC callbacks (tud_task) */
void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding)
{
    if (itf) return;
    if (s_touch != TOUCH_PENDING)
        s_touch = coding->bit_rate == 1200u ? TOUCH_1200 : TOUCH_IDLE;
#if RF2040_ARCADE
    if (game_baud == coding->bit_rate) return;
    game_baud = coding->bit_rate;
    if (binary_only) {
        /* End the previous session without flushing the new host's OUT data. */
        disconnect();
        binary_last_ms = usb_now_ms();
        if (!game_rate_supported()) binary_only = s_dtr = false;
    }
#endif
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
    if (itf) return;
    (void)rts;
#if RF2040_ARCADE
    if (binary_only) {
        /* SET_CONTROL_LINE_STATE also fires for RTS-only changes. */
        if (!dtr) return;
        binary_only = false;
        s_dtr = dtr;
        disconnect();
        return;
    }
#endif
    if (dtr != s_dtr) {
        if (!dtr && s_touch == TOUCH_1200) s_touch = TOUCH_PENDING;
        s_dtr = dtr;
        disconnect();
    }
}

void tud_cdc_rx_cb(uint8_t itf)
{
    (void)itf;                                  /* read by usb_cdc_task after tud_task */
}

/* ---------------------------------------------------------------- host_link's mirror hooks */
bool rf_hook_cdc_log_on(void) { return usb_cdc_log_on(); }
uint32_t rf_hook_cdc_log_sink(const uint8_t *b, uint32_t n, bool all) { return usb_cdc_log_sink(b, n, all); }
