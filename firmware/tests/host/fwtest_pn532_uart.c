// SPDX-License-Identifier: MIT
/* fwtest_pn532_uart (docs/m3-design.md §11 S4 "done when", §12.1 host-link lock tests, §12.2; M3-S4).
 *
 * The whole UART PN532 path on one virtual clock, every module REAL except the hardware and the slices
 * that are not S4's:
 *   host bytes -> PL011 RX FIFO -> RX DMA ring (tests/host/mock_uart_dma.c) -> src/host/uart_host.c ->
 *   src/host/host_link.c (lock, diagnostics, chunks) -> pn532_sess (pn532_cmd.c) -> rf_mailbox ->
 *   src/app/rf_dispatch.c (core0) -> pn532_job_step -> src/app/rf_pn532_be.c -> src/app/rf_reader.c ->
 *   iso14a_pcd.c / the 14A frame code -> "air" (tests/host/air14a.c: the real tag decoder + an
 *   iso14a_picc with the real ntag21x personality, NTAG215) and back:
 *   rsp -> src/app/rf_core1.c -> host_link -> TX queue -> TX DMA -> the wire, parsed by a host-side pn_rx_t.
 * core1 runs one tick + rf_core1_step per virtual ms (its 1 ms tick), the DMA runs continuously (also
 * while core1 is "parked" for a flash op), the TX shifter moves baud/10 bytes per second. Mocked: the
 * RF HAL (field, engine init, threshold, the 14B / FeliCa / 15693 transports), the personality runtime,
 * the boot-time strap sampling (rf_host_detect_boot / rf_host_lock, src/hal/host_detect.c is firmware),
 * the slice hooks of S2 / S3 / S5 / S6 (flash op OK, no MF1 executor, no I2C slave, no USB, no sniffer).
 *
 * Each scenario runs in a fork()ed child (every module keeps static state, as on the target).
 *   libnfc     the §11 S4 script: HSU wake-up + SAMConfiguration, GetFirmwareVersion, SetParameters,
 *              RFConfiguration (field, MaxRetries), Write/ReadRegister (CIU), InListPassiveTarget (NTAG215
 *              answers from the air model: ATQA / SAK / 7-byte UID), InDataExchange READ / WRITE / READ
 *              (the tag's memory changes), InCommunicateThru, NACK resend, InRelease; ACK latency <= 2 ms
 *              after the frame's last byte; the UART locks on the first frame (rf_host_lock, I2C slave off);
 *              the "# " diagnostics line before the first RX, none after it (§6.6); the wire parses cleanly
 *   abort      InListPassiveTarget with MaxRetries 0xFF and no card: continuation, ACK-abort (no reply);
 *              a frame while lent (held, aborts the old one, answered after it); an HSU wake-up while in
 *              flight (disconnect: orphaned, the field switched off); later commands still answered
 *   mf1        with M3-S3's rf_hook_mf1_exec present (a §5.9 model): Classic activation through it (52),
 *              InDataExchange auth / read / write verbatim to it, its NFCStatus -> PN532 status 0x14 / 0x00
 *   lock_*     FR-HOST-1 / §6.5 / §6.6: an I2C trigger first (I2C lock, UART frames unanswered, diag on);
 *              settings transport 1 / 2 / 3 (SPI -> UART + log line); strap UART over setting 2; diag 1 /
 *              2; USB only (0xFF); the I2C slave disabled exactly when the lock is not I2C
 *   baud       uart_baud 1 boots at 115200 (IBRD 26 FBRD 3); SetSerialBaudRate 0x07: answer at the old
 *              rate, the new rate only after the host's ACK and an idle TX side; a refused code (0x27)
 *   park       a frame that arrives while core1 is parked for 300 ms (DMA only) is answered right after;
 *              2100 B of garbage during a park after a partial header: ring overrun -> parser reset, the
 *              next frame answered
 *   garbage    non-frame bytes: the §6.6 drain stops (UART RX seen) but nothing locks; a frame then does
 * Also: core1 init order (strap sampling before the I2C slave init); a log chunk handed to the sink after
 * the policy turned off is consumed and dropped.
 * Review fixes (§15.11):
 *   boot       core0's banner (main.c, D-S4.5) is written into the UART TX FIFO before core1 starts, under
 *              the rule core0 uses (hl_boot_diag_uart); it must reach the wire whole (rf_uart_host_init
 *              drains it before the reset), and core1's initial §6.6 policy equals core0's rule
 *   logcut     libnfc-style first open at 115200 while the drain is sending diagnostics: the text after
 *              the host's input flush is at most the TX FIFO + one poll, the rest of the entry is cut
 *   spi_strap  an SPI pin strap: served as UART and recorded as UART (rf_host_transport)
 *   isodep     a 14443-4 PICC (on_raw model: RATS -> ATS, S(DESELECT) -> HALT, HLTA ignored in PROTOCOL
 *              state): ATS appended with fAutomaticRATS, InRelease deselects it (C2), the next InList finds
 *              it again; without RATS it is released with HLTA
 *   felica     212F InListPassiveTarget through rf_pn532_be's Polling to the airfelica model (slot 0 with a
 *              system-code request, and a card in slot 2 of TSN 3)
 *   iso14b     106B InListPassiveTarget through rf_pn532_be's REQB to the air14b model (ATQB, ATTRIB_RES 0)
 * The 15693 transport reaches the air15693 model when a scenario sets g_card_v (fwtest_usb_cdc.c's reader
 * console scenarios); no scenario here does. */
#define _DEFAULT_SOURCE
#include "hal/rf_leds.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "pico/stdlib.h"
#include "mock_uart_dma.h"
#include "hardware/gpio.h"

#include "rf_board.h"
#include "rf2040_pins.h"
#include "uart_host.h"
#include "host_link.h"
#include "host_lock.h"
#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_dispatch.h"
#include "rf_core1.h"
#include "rf_status.h"
#include "rf_mailbox.h"
#include "rf_log.h"
#include "rf_pers.h"
#include "rf_reader.h"
#include "rf_settings.h"
#include "rf_pn532_be.h"
#include "nfcstatus.h"
#include "pn532_cmd.h"
#include "pn532_frame.h"
#include "hal/rf_host_detect.h"
#include "rf_engine.h"
#include "hal/rf_thresh.h"
#include "rf_thresh_search.h"
#include "iso14a_pcd.h"
#include "iso14a_reader.h"
#include "iso14b_reader_rf.h"
#include "iso14b_frame.h"     /* ISO14B_FWT_ATQB_NFC */
#include "felica_pcd.h"
#include "felica_reader_rf.h"
#include "iso15693_reader_rf.h"
#include "ntag21x.h"
#include "air14a.h"
#include "iso14a.h"
#include "airfelica.h"
#include "air15693.h"
#include "air14b.h"
#include "iso14b_china2.h"

#ifndef UH_BOARD
#define UH_BOARD 0
#endif

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------------------------------------------------------- mock register blocks (uart_host pins) */
static union { pwm_hw_t hw; uint8_t raw[0x2000]; } s_pwm;
static union { io_bank0_hw_t hw; uint8_t raw[0x2000]; } s_io;
static union { pads_bank0_hw_t hw; uint8_t raw[0x2000]; } s_pads;
pwm_hw_t *const mock_pwm_hw = &s_pwm.hw;
io_bank0_hw_t *const mock_io_bank0_hw = &s_io.hw;
pads_bank0_hw_t *const mock_pads_bank0_hw = &s_pads.hw;

/* ---------------------------------------------------------------- clock and the two cores */
static uint32_t g_now = 1000u;       /* virtual µs */
static uint32_t g_c1_last;           /* last core1 tick */
static bool g_parked;                /* core1 parked for a flash op: no core1 step, the DMA keeps running */
static unsigned U_IDX;
static uint32_t g_feeds;
volatile bool rf_core1_host_stop;

uint32_t time_us_32(void) { return g_now; }
#ifndef FWTEST_USB
uint32_t pn532_tg_now_us(void) { return g_now; }
#endif
uint64_t time_us_64(void) { return g_now; }
void busy_wait_us_32(uint32_t us) { g_now += us; }
bool rf_dispatch_host_alarm_armed(void) { return false; }
void rf_core1_host_feed(void) { g_feeds++; }
#ifndef FWTEST_USB   /* fwtest_usb_cdc (M3-S5) includes this file and runs core0 inside core1's waits */
void rf_core1_host_wfe(void) {}
static const int g_c1_nested = 0;
#else
static int g_c1_nested;              /* core1 is inside rf_core1_wait (a TinyUSB callback / console wait) */
#endif

static uint32_t g_shift_acc;         /* TX shifter: baud/10 bytes per second, in 1/1000 byte per ms */
static void wire_poll(void);
static void core1_ms(void)
{
    mock_dma_run();
    if (!g_parked) {
        rf_core1_tick();
        (void)rf_core1_step(g_c1_last);
    }
    mock_dma_run();
    const uint32_t baud = rf_uart_host_stats()->baud != 0u ? rf_uart_host_stats()->baud : 921600u;
    g_shift_acc += baud / 10u;       /* bytes per second = bytes per ms * 1000 */
    const uint32_t n = g_shift_acc / 1000u;
    g_shift_acc -= n * 1000u;
    if (n != 0u) mock_uart_tx_shift(U_IDX, n);
    mock_dma_run();
    wire_poll();
}
static void core1_catchup(void)
{
    if (g_c1_nested) {               /* core1 sleeps in rf_core1_wait: its tick only, no step */
        while ((uint32_t)(g_now - g_c1_last) >= RF_APP_TICK_US) {
            g_c1_last += RF_APP_TICK_US;
            rf_core1_tick();
            mock_dma_run();
        }
        return;
    }
    while ((uint32_t)(g_now - g_c1_last) >= RF_APP_TICK_US) {
        g_c1_last += RF_APP_TICK_US;
        core1_ms();
    }
}
void rf_dispatch_host_wfe(void)
{
    g_now += 1000u;
    core1_catchup();
}
static uint32_t g_iter_max;          /* the longest core0 dispatcher iteration (virtual us) */
static void h_step(void)
{
    const uint32_t t0 = g_now;
    (void)rf_dispatch_iter();
    if (g_now - t0 > g_iter_max) g_iter_max = g_now - t0;
    if (g_now == t0) g_now += 100u;
    core1_catchup();
}
static void run_ms(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while ((int32_t)(g_now - end) < 0) h_step();
}

/* ---------------------------------------------------------------- RF HAL + air */
static bool g_field;
static unsigned g_field_ons, g_field_offs, g_xfers;
static air14a_t g_air;
static ntag21x_t g_tag;
static bool g_card;                  /* the NTAG is in the field */
static iso14a_pcd_t g_pcd;
/* the ISO-DEP PICC below is in ISO/IEC 14443-4 PROTOCOL state: it takes only I / R / S blocks, so a REQA /
 * WUPA short frame is no valid block and goes unanswered (the iso14a_picc layer-3 model would re-enter READY;
 * a real layer-4 card stays in PROTOCOL until S(DESELECT) or a field reset). Review fix (§15.11). */
static int g_idep_l4;
static struct { unsigned rats, deselects, hlta_l3, ignored; } g_idep;
static int g_idep_mute_c2;           /* review fix 2: the PICC misses S(DESELECT) (no C2 answer, stays layer 4) */
static uint32_t g_idep_ats_late_nfc; /* review fix 4: the ATS starts this long after FDT (0: at FDT) */
/* Field reset model (review fix 2, §15.11): a powered PICC resets (to IDLE: the layer-4 state and HALT are
 * lost) only when the field was off for at least t_RESET (ISO/IEC 14443-3 t_RESET 5 ms, NFC Forum Activity
 * t_FIELD_OFF 5.1 ms). A shorter gap keeps every PICC's state, as on the air (the card's supply capacitor). */
#define AIR_T_RESET_US 5100u
static uint32_t g_off_at;            /* g_now at the last on -> off transition */
static bool g_off_seen;
static uint32_t g_off_min_us = 0xFFFFFFFFu;   /* the shortest off gap that ended in a field on */
static unsigned g_field_resets;      /* field ons that reset the PICCs */

#include "rf_tx.h"
static rf_tx_level_t g_tx_applied;
void rf_tx_apply(void) { g_tx_applied = rf_tx_requested(); }

void rf_field_on(void)
{
    if (!g_field) {
        const uint32_t off = g_off_seen ? g_now - g_off_at : 0xFFFFFFFFu;
        if (g_off_seen && off < g_off_min_us) g_off_min_us = off;
        if (off >= AIR_T_RESET_US) {  /* power loss long enough: every PICC resets */
            air14a_field_reset(&g_air);
            g_idep_l4 = 0;
            g_field_resets++;
        }
    }
    g_field = true;
    g_field_ons++;
}
void rf_field_off(void)
{
    if (g_field) {
        g_off_at = g_now;
        g_off_seen = true;
    }
    g_field = false;
    g_field_offs++;
}
void rf_load_off(void) {}
bool rf_field_is_on(void) { return g_field; }
bool rf_engine_init(void) { return true; }
/* Reader threshold model (docs/c2-fix-contract.md §1 R6): the cards hear every frame; the reader hears an answer
 * only while the applied duty lies in [g_win_lo, g_win_hi] (g_win_hi 0: always). g_settle: each apply advances the
 * clock by the DAC filter settle (rf_thresh_settle_us), as the real rf_thresh_apply busy-waits. */
static uint16_t g_peak, g_duty, g_win_lo, g_win_hi;
static bool g_settle;
static uint32_t g_settle_ref = 0xFFFFFFFFu;
static uint16_t g_poll_duty[96];  /* the duty of every 7-bit frame / Polling (probes included) */
static unsigned g_poll_count;
static void trace_poll(void)
{
    if (g_poll_count < sizeof g_poll_duty / sizeof *g_poll_duty) g_poll_duty[g_poll_count] = g_duty;
    g_poll_count++;
}
static bool heard(void) { return g_win_hi == 0u || (g_duty >= g_win_lo && g_duty <= g_win_hi); }
static void window(uint16_t centre, uint16_t half) { g_win_lo = (uint16_t)(centre - half); g_win_hi = (uint16_t)(centre + half); }
static uint32_t g_probe_us, g_probes;
static bool (*g_tcancel)(void);
static bool g_tcancelled;
uint32_t rf_thresh_apply(uint16_t duty)
{
    const uint32_t fs = RF_DAC_TOP + 1u;
    const uint32_t step = g_settle_ref == 0xFFFFFFFFu ? fs : (duty > g_settle_ref ? duty - g_settle_ref : g_settle_ref - duty);
    const uint32_t us = g_settle ? rf_thresh_settle_us(step, fs) : 0u;
    g_now += us;
    g_settle_ref = duty;
    g_duty = duty;
    return us;
}
void rf_thresh_apply_async(uint16_t duty) { g_duty = duty; g_settle_ref = 0xFFFFFFFFu; }
void rf_thresh_set_cancel(bool (*cancel)(void)) { g_tcancel = cancel; }
bool rf_thresh_cancelled(void) { return g_tcancelled; }
uint16_t rf_thresh_cal_reader_peak(void)
{
    g_probes++;
    g_now += g_probe_us;
    g_tcancelled = g_tcancel != (bool (*)(void))0 && g_tcancel();
    if (g_tcancelled) return RF_THRESH_NONE;
    if (g_peak) {
        g_duty = g_peak;
        g_settle_ref = g_peak;
    }
    return g_peak ? g_peak : RF_THRESH_NONE;
}

rf_status_t iso14a_reader_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    (void)ctx;
    g_xfers++;
    if (tx->nbits == 7u) trace_poll();
    g_now += 600u;                   /* one exchange on the air (~0.6 ms incl. the binding) */
    rx->nbits = 0u;
    rx->coll_bit = -1;
    if (!g_field || !g_card) return RF_NORESP;
    if (g_idep_l4 && tx->nbits == 7u) return RF_NORESP;   /* PROTOCOL state: REQA / WUPA ignored */
    const unsigned rats0 = g_idep.rats;
    const rf_status_t st = air14a_xfer(&g_air, tx, rx);   /* the cards hear it whatever the threshold */
    if (!heard()) {
        rx->nbits = 0u;
        rx->coll_bit = -1;
        return RF_NORESP;
    }
    if (g_idep.rats != rats0 && g_idep_ats_late_nfc > tx->rx_wait_nfc) {   /* review fix 4: RATS window */
        rx->nbits = 0u;              /* the ATS starts after the reader's window closed (the card is layer 4) */
        return RF_NORESP;
    }
    return st;
}
iso14a_pcd_t *iso14a_reader_pcd(void) { return &g_pcd; }
/* the 14B and FeliCa transports: the air models when a scenario puts a card in the field (review fix: the
 * backend's REQB / Polling paths end to end), else no answer */
static air14b_t g_air_b;
static bool g_card_b;
static airfelica_t g_air_f;
static bool g_card_f;
static uint16_t g_f_overflow_duty;
static unsigned g_b_xfers, g_f_xfers;
rf_status_t iso14b_rf_xfer_ex(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                              uint32_t rx_max, uint32_t *rx_len, const iso14b_pcd_tx_t *tx)
{
    (void)ctx; (void)tx;
    g_b_xfers++;
    g_now += 1000u;
    *rx_len = 0u;
    if (!g_field || !g_card_b) return RF_NORESP;
    return air14b_xfer(&g_air_b, wire, n, wait_nfc, rx, rx_max, rx_len);
}
rf_status_t felica_rf_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp, uint32_t max, uint32_t *n)
{
    (void)ctx;
    g_f_xfers++;
    if (rq->polling) trace_poll();
    g_now += 3000u;
    *n = 0u;
    if (g_field && rq->polling && g_f_overflow_duty && g_duty == g_f_overflow_duty) return RF_OVERFLOW;
    if (!g_field || !g_card_f) return RF_NORESP;
    const rf_status_t st = airfelica_xfer(&g_air_f, rq, resp, max, n);
    if (!heard()) {
        *n = 0u;
        return RF_NORESP;
    }
    return st;
}
/* the 15693 transport: the air15693 model when a scenario puts tags in the field (fwtest_usb_cdc.c's reader
 * console scenarios, docs/reader-console.md §5), else no answer */
static air15693_t g_air_v;
static bool g_card_v;
static unsigned g_v_xfers;
rf_status_t iso15693_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                             uint32_t *rx_len)
{
    (void)ctx;
    g_v_xfers++;
    g_now += 2000u;
    *rx_len = 0u;
    if (!g_field || !g_card_v) return RF_NORESP;
    return air15693_xfer(&g_air_v, wire, n, wait, rx, rx_max, rx_len);
}

/* personality runtime (not used by a PN532 host; the dispatcher links it) */
rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    (void)d; (void)img; (void)len;
    return RF_PARAM;
}
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc) { (void)chunk_us; (void)acc; return RF_PARAM; }
void rf_pers_stop(void) {}
rf_status_t rf_pers_resume(void) { return RF_PARAM; }
uint32_t rf_pers_export(uint8_t *img, uint32_t max) { (void)img; return max; }
rf_pers_kind_t rf_pers_loaded(void) { return RF_PERS_NONE; }
bool rf_pers_running(void) { return false; }
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { (void)cancel; }
unsigned g_led_selftest_starts, g_led_panel_calls;
static uint8_t g_led_level;
void rf_leds_brightness(uint8_t level) { g_led_level = level; }
static uint8_t g_led_speed = 100u;
void rf_leds_set_speed(uint8_t percent) { g_led_speed = percent; }
uint8_t rf_leds_speed(void) { return g_led_speed; }
uint8_t rf_leds_level(void) { return g_led_level; }
uint8_t g_led_panel_r, g_led_panel_g, g_led_panel_b;
void rf_leds_selftest_start(void) { g_led_selftest_starts++; }
static rf_led_effect_t g_effect;
void rf_leds_panel(uint8_t r, uint8_t g, uint8_t b)
{
    g_effect = RF_LED_STATIC;
    g_led_panel_calls++;
    g_led_panel_r = r;
    g_led_panel_g = g;
    g_led_panel_b = b;
}
static rf_reader_led_t g_reader_led;
void rf_leds_reader(rf_reader_led_t state) { g_reader_led = state; }
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
    g_effect = effect;
    g_led_panel_r = r;
    g_led_panel_g = g;
    g_led_panel_b = b;
}
rf_led_effect_t rf_leds_get_effect(uint8_t rgb[3])
{
    rgb[0] = g_led_panel_r;
    rgb[1] = g_led_panel_g;
    rgb[2] = g_led_panel_b;
    return g_effect;
}
bool rf_leds_step(uint32_t now_us) { (void)now_us; return false; }

/* ---------------------------------------------------------------- boot strap sampling (host_detect.c) */
static rf_transport_t g_strap = RF_TRANSPORT_NONE, g_locked = RF_TRANSPORT_NONE;
static unsigned g_lock_calls;
static unsigned g_seq, g_detect_seq, g_i2c_init_seq;   /* core1 init order (strap sampling first) */
/* as src/hal/host_detect.c in the M3 app (RF2040_APP): the static strap is sampled and RETURNED, not locked;
 * host_link records the lock (SPI mapped to UART, review fix §15.11) */
rf_transport_t rf_host_detect_boot(void) { g_detect_seq = ++g_seq; return g_strap; }
void rf_host_lock(rf_transport_t t)
{
    g_lock_calls++;
    if (g_locked == RF_TRANSPORT_NONE) g_locked = t;
}
rf_transport_t rf_host_transport(void) { return g_locked; }

/* ---------------------------------------------------------------- the other slices' hooks */
static unsigned g_i2c_init, g_i2c_disable;
int32_t rf_hook_flash_op(const rf_req_t *rq, uint16_t *nfc_status) { (void)rq; *nfc_status = 0u; return 0; }
bool rf_hook_slot_read(uint32_t tag_addr, uint8_t *dst, uint32_t len, bool *torn)
{
    (void)tag_addr; (void)dst; (void)len;
    *torn = false;
    return false;
}
bool rf_hook_file_read(const rf_pers_desc_t *d, uint32_t tag_addr, uint8_t *dst, uint32_t len)
{
    (void)d; (void)tag_addr; (void)dst; (void)len;
    return false;
}
/* M3-S3's rf_mf1_exec is not merged here: by default the hook answers REJECTED and the backend activates
 * through the 14A PCD. g_mf1 = 1 models the S3 executor (§5.9 layout) for a MIFARE Classic 1K card:
 * 26/52 -> DONE + ATQA SAK len UID; 60 -> AUTHOK for key FF.., else AUTHERR; 30 -> DONE + 16 B; A0 -> WRITEERR;
 * the job's bytes are recorded. */
static int g_mf1;
static unsigned g_mf1_calls;
static iso14a_card_t g_directed;
void rf_mf1_exec_set_card(const iso14a_card_t *card)
{
    if (card) g_directed = *card;
    else g_directed.uid_len = 0;
}
static uint8_t g_mf1_in[32];
static uint16_t g_mf1_n;
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    *nfc_status = 0u;
    *rx_len = 0u;
    if (!g_mf1) return (int32_t)RF_RC_REJECTED;
    g_mf1_calls++;
    g_mf1_n = j->n;
    memcpy(g_mf1_in, j->in, j->n < sizeof g_mf1_in ? j->n : sizeof g_mf1_in);
    switch (j->in[0]) {
    case 0x26: case 0x52: {
        static const uint8_t r[8] = { 0x04, 0x00, 0x08, 0x04, 0xC1, 0xC2, 0xC3, 0xC4 };
        if (!g_card) { *nfc_status = RM_ST_TIMEOUT; return (int32_t)RF_RC_OK; }
        memcpy(j->out, r, sizeof r);
        *rx_len = 8u;
        *nfc_status = RM_ST_DONE;
        return (int32_t)RF_RC_OK;
    }
    case 0x60: case 0x61:
        *nfc_status = (j->n >= 8u && j->in[2] == 0xFFu) ? RM_ST_AUTHOK : RM_ST_AUTHERR;
        return (int32_t)RF_RC_OK;
    case 0x30:
        for (unsigned i = 0; i < 16u; i++) j->out[i] = (uint8_t)(0x30u + i + j->in[1]);
        *rx_len = 16u;
        *nfc_status = RM_ST_DONE;
        return (int32_t)RF_RC_OK;
    case 0xA0:
        *nfc_status = RM_ST_WRITEERR;
        return (int32_t)RF_RC_OK;
    default:
        *nfc_status = RM_ST_NOTEXEC;
        return (int32_t)RF_RC_OK;
    }
}
int32_t rf_hook_sniff_start(const rf_req_t *rq) { (void)rq; return (int32_t)RF_RC_REJECTED; }
void rf_hook_sniff_stop(void) {}
bool rf_hook_sniff_active(void) { return false; }
void rf_hook_sniff_step(uint32_t chunk_us) { (void)chunk_us; }
uint32_t rf_hook_stats_c0(void *dst, uint32_t max) { (void)dst; (void)max; return 0u; }   /* M3-S7c /stats (rf_stats_c0.c in the app) */
void rf_hook_core1_park_init(void) {}
#ifndef FWTEST_USB
bool rf_hook_flash_allowed(uint32_t now_ms) { (void)now_ms; return true; }
#endif
bool rf_hook_settings_read(void *out) { (void)out; return false; }
void rf_hook_i2c_init(void *rm) { (void)rm; g_i2c_init++; g_i2c_init_seq = ++g_seq; }
void rf_hook_i2c_disable(void) { g_i2c_disable++; }
void rf_hook_i2c_poll(void) {}                 /* M3-S3 hook (S3 + S4 merge): no slave here */
static unsigned g_cdc_rsp;
#ifndef FWTEST_USB                   /* fwtest_usb_cdc links the real src/host/usb_*.c */
void rf_hook_usb_init(void) {}
void rf_hook_usb_task(void) {}
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { (void)rs; g_cdc_rsp++; return true; }
/* M3-S5 CDC /log mirror hooks (usb_cdc.c in the app): off here */
bool rf_hook_cdc_log_on(void) { return false; }
uint32_t rf_hook_cdc_log_sink(const uint8_t *b, uint32_t n, bool all) { (void)b; return all ? n : 0u; }
#endif

/* ---------------------------------------------------------------- the host side of the wire */
static pn_rx_t g_hp;                 /* host parser of the PN532's frames */
static uint32_t g_wire_rd;
#define EV_MAX 64u
typedef struct { uint8_t kind; uint32_t t; uint16_t n; uint8_t body[PN532_BODY_MAX]; } ev_t;
static ev_t g_ev[EV_MAX];
static unsigned g_ev_n, g_ev_rd;
static char g_text[8192];            /* the wire as text (diagnostics lines) */
static uint32_t g_text_n;

static void wire_poll(void)
{
    const uint32_t n = mock_ud.wire_n[U_IDX];
    while (g_wire_rd < n) {
        const uint8_t b = mock_ud.wire[U_IDX][g_wire_rd % sizeof mock_ud.wire[U_IDX]];
        g_wire_rd++;
        if (g_text_n < sizeof g_text - 1u) g_text[g_text_n++] = (char)b;
        const pn_rx_ev_t e = pn_rx_byte(&g_hp, b);
        if (e == PN_RX_NONE || e == PN_RX_BAD) continue;
        if (g_ev_n < EV_MAX) {
            ev_t *v = &g_ev[g_ev_n++];
            v->kind = (uint8_t)e;
            v->t = g_c1_last;
            v->n = e == PN_RX_FRAME ? g_hp.len : 0u;
            if (e == PN_RX_FRAME) memcpy(v->body, g_hp.body, g_hp.len);
        }
    }
    if (mock_ud.wire_n[U_IDX] > 6000u && g_wire_rd == mock_ud.wire_n[U_IDX]) {   /* keep the model's buffer */
        mock_ud.wire_n[U_IDX] = 0u;
        g_wire_rd = 0u;
    }
}

static uint32_t g_last_rx_t;         /* when the host's last byte went out */
static void host_send(const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (!mock_uart_rx_push(U_IDX, b[i])) {
            mock_dma_run();
            (void)mock_uart_rx_push(U_IDX, b[i]);
        }
    }
    mock_dma_run();
    g_last_rx_t = g_now;
}
static void host_frame(const uint8_t *body, uint16_t n)
{
    uint8_t f[PN532_FRAME_MAX];
    const uint32_t k = pn_build_frame(f, body, n);
    host_send(f, k);
}
static void host_ack(void)
{
    uint8_t f[PN532_ACK_LEN];
    host_send(f, pn_build_ack(f));
}
static void host_nack(void)
{
    uint8_t f[8];
    host_send(f, pn_build_nack(f));
}

/* the next event (ACK / frame) within ms of virtual time; NULL on timeout */
static const ev_t *next_ev(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while (g_ev_rd >= g_ev_n && (int32_t)(g_now - end) < 0) h_step();
    if (g_ev_rd >= g_ev_n) return (const ev_t *)0;
    return &g_ev[g_ev_rd++];
}
static void ev_flush(void) { g_ev_rd = g_ev_n; }

/* one command: ACK within 2 ms of the last byte, then the answer frame (body copied out) */
static uint32_t g_ack_lat_max;
static uint16_t cmd(const uint8_t *body, uint16_t n, uint8_t *ans, uint32_t ms, const char *what)
{
    ev_flush();
    host_frame(body, n);
    const ev_t *a = next_ev(50u);
    CHECK(a != (const ev_t *)0 && a->kind == PN_RX_ACK, "%s: ACK (got %s)", what,
          a == (const ev_t *)0 ? "nothing" : a->kind == PN_RX_FRAME ? "a frame" : "other");
    if (a == (const ev_t *)0 || a->kind != PN_RX_ACK) return 0u;
    const uint32_t lat = a->t - g_last_rx_t;
    if (lat > g_ack_lat_max) g_ack_lat_max = lat;
    CHECK(lat <= 2000u, "%s: ACK latency %u us > 2 ms (§2.2)", what, (unsigned)lat);
    const ev_t *r = next_ev(ms);
    CHECK(r != (const ev_t *)0 && r->kind == PN_RX_FRAME, "%s: answer frame", what);
    if (r == (const ev_t *)0 || r->kind != PN_RX_FRAME) return 0u;
    memcpy(ans, r->body, r->n);
    return r->n;
}
#define CMD(ans, ms, what, ...) cmd((const uint8_t[]){ __VA_ARGS__ }, \
    (uint16_t)sizeof((const uint8_t[]){ __VA_ARGS__ }), ans, ms, what)

static bool text_has(const char *s)
{
    g_text[g_text_n] = 0;
    return strstr(g_text, s) != (char *)0;
}

/* ---------------------------------------------------------------- an ISO/IEC 14443-4 PICC (review fix)
 * on_raw personality (no HLTA intercept by the PICC layer): ACTIVE (layer 3): RATS E0 xx -> ATS
 * 05 78 80 70 02 (TL first) and PROTOCOL state; HLTA -> HALT. PROTOCOL: S(DESELECT) C2 -> C2, HALT; every
 * other frame (HLTA included: PCB 0x50 is no valid block) is ignored, the card stays in PROTOCOL. */
static const uint8_t g_ats[5] = { 0x05, 0x78, 0x80, 0x70, 0x02 };
static void idep_reply(const uint8_t *d, size_t n, uint8_t *tx, uint32_t tx_max, uint32_t *tx_nbits)
{
    uint8_t b[40];
    memcpy(b, d, n);
    iso14a_append_crc(b, n);
    *tx_nbits = (uint32_t)iso14a_frame_bits(b, (n + 2u) * 8u, true, tx, tx_max);
}
static void idep_on_raw(void *ctx, const uint8_t *bits, uint32_t nbits, uint8_t *tx, uint32_t tx_max,
                        uint32_t *tx_nbits, uint8_t *next)
{
    (void)ctx;
    uint8_t b[64];
    size_t nb = 0, extra = 0;
    if (iso14a_unframe(bits, nbits, b, sizeof b, &nb, &extra) != RF_OK || extra != 0u || nb < 3u ||
        !iso14a_check_crc(b, nb)) {
        g_idep.ignored++;
        return;
    }
    if (!g_idep_l4) {
        if (b[0] == 0xE0u && nb == 4u) {
            g_idep.rats++;
            g_idep_l4 = 1;
            idep_reply(g_ats, sizeof g_ats, tx, tx_max, tx_nbits);
        } else if (b[0] == 0x50u && b[1] == 0x00u && nb == 4u) {
            g_idep.hlta_l3++;
            *next = ISO14A_PERS_HALT;
        } else {
            g_idep.ignored++;
        }
        return;
    }
    if (b[0] == 0xC2u && nb == 3u && g_idep_mute_c2) {
        g_idep.ignored++;            /* missed: still in PROTOCOL state */
        return;
    }
    if (b[0] == 0xC2u && nb == 3u) {
        g_idep.deselects++;
        g_idep_l4 = 0;
        idep_reply(b, 1u, tx, tx_max, tx_nbits);
        *next = ISO14A_PERS_HALT;
        return;
    }
    g_idep.ignored++;                /* HLTA in PROTOCOL state: no valid block, silent, stays active */
}
static void idep_on_frame(void *ctx, const uint8_t *rx, size_t len, bool pok, uint8_t *tx, size_t tx_max,
                          iso14a_pers_reply_t *r)
{
    (void)ctx; (void)rx; (void)len; (void)pok; (void)tx; (void)tx_max; (void)r;
}
static void idep_on_select(void *ctx) { (void)ctx; g_idep_l4 = 0; }
static void idep_on_deselect(void *ctx) { (void)ctx; g_idep_l4 = 0; }
static const iso14a_pers_ops_t g_idep_ops = {
    .on_frame = idep_on_frame, .on_select = idep_on_select,
    .on_deselect = idep_on_deselect, .on_raw = idep_on_raw
};
static const uint8_t g_idep_uid[7] = { 0x04, 0x6A, 0x11, 0x22, 0x33, 0x44, 0x80 };

/* ---------------------------------------------------------------- system boot */
static rf_settings_t g_set;
static int g_tagkind;                /* 0: NTAG215 in the 14A field; 1: the ISO-DEP PICC above; 2: two NTAG215 */
static ntag21x_t g_tag2;             /* the second NTAG215 (g_tagkind 2) */
static const uint8_t g_uid2[7] = { 0x04, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 };
static const char g_banner[] = "# metronome: 23599 us: PASS\r\n";   /* <= 32 B: one TX FIFO */
static bool g_banner_sent;           /* core0's banner went into the TX FIFO (hl_boot_diag_uart) */
static void boot(uint8_t transport, uint8_t uart_baud, uint8_t diag, rf_transport_t strap)
{
    mock_uart_dma_reset();
    rf_board_select(UH_BOARD ? RF_BOARD_ZERO : RF_BOARD_PICO, RF_BOARD_SRC_FORCED);
    U_IDX = rf_board.uart_index;
    for (unsigned g = 0; g < 30u; g++) {
        s_pads.hw.io[g] = 0x56u + g;
        s_io.hw.io[g].ctrl = 0x1fu | (g << 8);
    }
    g_strap = strap;
    rf_settings_defaults(&g_set);
    g_set.transport = transport;
    g_set.uart_baud = uart_baud;
    g_set.diag = diag;
    air14a_cfg_t c;
    memset(&c, 0, sizeof c);
    c.seed = 0x5EEDu;
    air14a_init(&g_air, &c);
    static const uint8_t uid7[7] = { 0x04, 0x51, 0x2A, 0x6C, 0x1B, 0x77, 0x80 };
    CHECK(ntag21x_init(&g_tag, NTAG215, uid7), "ntag init");
    for (unsigned p = 4; p < 12; p++)
        for (unsigned k = 0; k < 4; k++) g_tag.pages[p][k] = (uint8_t)(p * 16u + k);
    iso14a_picc_cfg_t pc;
    if (g_tagkind == 1) {
        memset(&pc, 0, sizeof pc);
        memcpy(pc.uid, g_idep_uid, 7);
        pc.uid_len = 7u;
        pc.atqa[0] = 0x44u;          /* as sent on air: 44 03 */
        pc.atqa[1] = 0x03u;
        pc.sak = 0x20u;              /* ISO/IEC 14443-4 compliant */
        pc.ops = &g_idep_ops;
        memset(&g_idep, 0, sizeof g_idep);
        g_idep_l4 = 0;
    } else {
        ntag21x_picc_cfg(&g_tag, &pc);
    }
    CHECK(air14a_add_tag(&g_air, &pc, 0, 0x1000u) != (air14a_tag_t *)0, "air tag");
    if (g_tagkind == 2) {
        iso14a_picc_cfg_t pc2;
        CHECK(ntag21x_init(&g_tag2, NTAG215, g_uid2), "ntag 2 init");
        ntag21x_picc_cfg(&g_tag2, &pc2);
        CHECK(air14a_add_tag(&g_air, &pc2, 0, 0x2000u) != (air14a_tag_t *)0, "air tag 2");
    }
    g_card = true;
    air14b_init(&g_air_b);
    g_card_b = false;
    airfelica_init(&g_air_f);
    g_card_f = false;
    air15693_init(&g_air_v);
    g_card_v = false;
    /* core0 before the launch (main.c): app_uart_init at the settings' rate, the boot lines under
     * hl_boot_diag_uart; the last one may still be in the TX FIFO when core1's host_link_init runs */
    (void)uart_init(U_IDX ? uart1 : uart0, uart_baud == 1u ? 115200u : 921600u);
    g_banner_sent = hl_boot_diag_uart(transport, diag);
    if (g_banner_sent) {
        for (unsigned i = 0; i < sizeof g_banner - 1u; i++) CHECK(mock_uart_tx_push(U_IDX, (uint8_t)g_banner[i]), "FIFO");
    }
    g_pcd.xfer = iso14a_reader_xfer;
    g_pcd.ctx = (void *)0;
    pn_rx_init(&g_hp);
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    rf_core1_boot_args.settings = &g_set;
    rf_core1_init();
    g_c1_last = g_now;
    if (strap == RF_TRANSPORT_NONE) {   /* review fix: core0's boot-line rule == core1's initial policy */
        CHECK(host_link_log_on() == hl_boot_diag_uart(transport, diag),
              "core0 boot lines (%d) and core1's initial §6.6 drain (%d) agree (transport %u diag %u)",
              (int)hl_boot_diag_uart(transport, diag), (int)host_link_log_on(), transport, diag);
    }
    run_ms(5u);                      /* STORE_BOOT, the first polls */
    CHECK(text_has(g_banner) == g_banner_sent && mock_ud.tx_wait_hang == 0u,
          "core0's banner %s on the wire, whole (review fix: init drains the TX FIFO before the UART reset)",
          g_banner_sent ? "is" : "is not");
}

static void wake_and_sam(void)
{
    static const uint8_t wake[16] = { 0x55, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    host_send(wake, sizeof wake);
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CMD(a, 50u, "SAMConfiguration", 0xD4, 0x14, 0x01, 0x14, 0x01);
    CHECK(n == 2u && a[0] == 0xD5 && a[1] == 0x15, "SAMConfiguration answer (n %u)", n);
}

/* ================================================================ scenarios */
/* docs/c2-fix-contract.md §1 R6 on the PN532 path: the reader threshold search (rf_reader.c) in front of the
 * activation. The cards hear every frame; the reader hears them only inside the duty window (heard()). */
static void sc_auto_threshold(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    wake_and_sam();
    g_peak = RF_SYS_PER_FC == 10 ? 127u : 255u;
    const uint16_t want = RF_SYS_PER_FC == 10 ? 110u : 222u;   /* 87 % */
    window(want, 3u);
    uint8_t a[PN532_BODY_MAX];
    (void)CMD(a, 50u, "one retry", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x01);
    uint16_t n = CMD(a, 500u, "automatic threshold", 0xD4, 0x4A, 0x01, 0x00);
    rf_reader_diag_t d;
    rf_reader_diag_get(&d);
    CHECK(n == 15u && a[2] == 1u && d.misses == 0u && d.hits == 1u && d.duty == want && d.search_end == RF_RD_END_HIT &&
          d.search_lo == g_win_lo && d.search_hi == g_win_hi && g_probes == 1u && d.search_n == 1u,
          "the first attempt searches 87 %% and selects (duty %u, %u misses %u hits, end %u)", d.duty, d.misses, d.hits,
          d.search_end);
    n = CMD(a, 100u, "data keeps the selected duty", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[2] == 0 && g_duty == want, "READ after the search");
    g_card = false;
    const uint32_t before = g_xfers;
    n = CMD(a, 100u, "lost card during write", 0xD4, 0x40, 0x01, 0xA2, 5, 1, 2, 3, 4);
    rf_reader_diag_get(&d);
    CHECK(n == 3u && a[2] != 0 && g_xfers == before + 1u && d.misses == 0u && g_duty == want,
          "failed write is sent once, leaves discovery state alone");
}

/* Direct-contact and spacer measurements from c2-physical-2026-12-21.md (the same counts at either clock), with the
 * DAC filter's settle time on the clock: a window far from the peak takes more than one 250 ms budget; the PN532
 * retries continue the cut search locally and the next InListPassiveTarget resumes it (no new peak probe). */
static void physical_poll(bool f, uint16_t peak, uint16_t duty)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    wake_and_sam();
    g_settle = true;
    g_peak = peak;
    window(duty, 3u);
    if (f) {
        const uint8_t idm[] = { 1, 2, 3, 4, 5, 6, 7, 8 };
        CHECK(airfelica_add_card(&g_air_f, idm, 0u) == 0, "FeliCa fixture");
        g_card_f = true;
    }
    uint8_t a[PN532_BODY_MAX];
    (void)CMD(a, 50u, "six retries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x06);
    const uint8_t poll[] = { 0xD4, 0x4A, 1, (uint8_t)f, 0, 0xFF, 0xFF, 1, 0 };
    unsigned cmds = 0;
    uint16_t n = 0;
    const uint32_t t0 = g_now;
    g_iter_max = 0;
    while (cmds < 4u) {
        cmds++;
        n = cmd(poll, f ? sizeof poll : 4u, a, 3000u, "physical card duty");
        if (n > 3u && a[2] == 1u) break;
    }
    rf_reader_diag_t d;
    rf_reader_diag_get(&d);
    CHECK(n == (f ? 24u : 15u) && a[2] == 1u && g_probes == 1u && d.peak == peak && d.duty + 3u >= duty &&
          d.duty <= duty + 3u && d.hits == 1u,
          "peak %u selects near DAC %u (duty %u) after %u InList, %u probes", peak, duty, d.duty, cmds, g_probes);
    CHECK(g_iter_max <= 350000u, "longest dispatcher step %u us (flash-op bound 448 ms)", (unsigned)g_iter_max);
    printf("  physical peak %u duty %u: %u InList, %u ms, longest core0 step %u ms\n", peak, duty, cmds,
           (unsigned)((g_now - t0) / 1000u), (unsigned)(g_iter_max / 1000u));
}
static void sc_ev1_spacer(void) { physical_poll(false, 543u, 608u); }
static void sc_ev1_contact(void) { physical_poll(false, 284u, 398u); }
static void sc_lites_contact(void) { physical_poll(true, 279u, 343u); }
static void sc_ultralight(void) { physical_poll(false, 152u, 240u); }

/* No card: an InListPassiveTarget with six retries answers NbTg 0; only its first attempt may probe the peak or run a
 * full search, the retries stay local; every core0 step stays bounded. The card then appears at 87 %. */
static void sc_threshold_sweeps(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    wake_and_sam();
    g_settle = true;
    g_peak = RF_SYS_PER_FC == 10 ? 127u : 255u;
    const uint8_t idm[] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    CHECK(airfelica_add_card(&g_air_f, idm, 0u) == 0, "FeliCa fixture");
    uint8_t a[PN532_BODY_MAX];
    for (unsigned f = 0; f < 2u; f++) {
        const uint8_t poll[] = { 0xD4, 0x4A, 1, (uint8_t)f, 0, 0xFF, 0xFF, 1, 0 };
        const uint16_t len = f ? sizeof poll : 4u;
        (void)CMD(a, 50u, "six retries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x06);
        g_card = g_card_f = false;
        g_poll_count = 0;
        g_iter_max = 0;
        const unsigned probes = g_probes;
        uint16_t n = cmd(poll, len, a, 3000u, "no card");
        CHECK(n == 3u && a[2] == 0u && g_probes <= probes + 1u, "profile %u: NbTg 0, at most the field-on peak probe", f);
        CHECK(g_iter_max <= 350000u, "profile %u: longest core0 step %u us", f, (unsigned)g_iter_max);
        printf("  no card profile %u: %u probe frames, longest core0 step %u ms\n", f, g_poll_count,
               (unsigned)(g_iter_max / 1000u));
        g_card = !f;
        g_card_f = f;
        window((uint16_t)((g_peak * 87u + 50u) / 100u), 3u);
        unsigned cmds = 0;
        do {
            n = cmd(poll, len, a, 3000u, "card appears");
            cmds++;
        } while (!(n > 3u && a[2] == 1u) && cmds < 4u);
        CHECK(n == (f ? 24u : 15u) && a[2] == 1u, "profile %u: found after %u InList", f, cmds);
        g_win_lo = g_win_hi = 0u;
    }
}

/* FeliCa: a capture overflow at the proven duty is a miss; the next InList searches and selects next to it. */
static void sc_poll_overflow(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    wake_and_sam();
    g_peak = 200u;
    const uint8_t idm[] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    CHECK(airfelica_add_card(&g_air_f, idm, 0u) == 0, "FeliCa fixture");
    g_card_f = true;
    window(200u, 5u);
    const uint8_t poll[] = { 0xD4, 0x4A, 1, 1, 0, 0xff, 0xff, 1, 0 };
    uint8_t a[PN532_BODY_MAX];
    (void)CMD(a, 50u, "no retries", 0xD4, 0x32, 5, 0xff, 1, 0);
    CHECK(cmd(poll, sizeof poll, a, 500u, "F card") == 24u && a[2] == 1u, "selected");
    rf_reader_diag_t d;
    rf_reader_diag_get(&d);
    CHECK(d.duty == 200u && d.hits == 1u && d.misses == 0u, "proven at 200 (%u)", d.duty);
    g_f_overflow_duty = 200u;
    const unsigned polls = g_poll_count;
    CHECK(cmd(poll, sizeof poll, a, 500u, "overflow") == 3u && a[2] == 0u && g_poll_count == polls + 1u,
          "the proven duty overflows: NbTg 0, no search before it");
    CHECK(CMD(a, 50u, "last RF status", 0xD4, PN532_CMD_GET_GENERAL_STATUS) == 6u && a[2] == PN532_ST_RF_OVERFLOW,
          "the host sees the overflow");
    rf_reader_diag_get(&d);
    CHECK(d.misses == 1u, "counted as a miss");
    CHECK(cmd(poll, sizeof poll, a, 500u, "re-search") == 24u && a[2] == 1u, "selected again");
    rf_reader_diag_get(&d);
    CHECK(d.duty != 200u && d.duty >= 195u && d.duty <= 205u && d.search_end == RF_RD_END_HIT && d.hits == 2u,
          "a new centre next to the overflowing duty (%u, window %u..%u)", d.duty, d.search_lo, d.search_hi);
}

/* A slow peak probe (140 ms) runs only at the field on and before an explicit poll after a failed search, never
 * during the PN532 retries; the card then appears at 125 %. */
static void sc_retry_probes(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    wake_and_sam();
    g_peak = 200u;
    g_probe_us = 140000u;
    g_card = false;
    uint8_t a[PN532_BODY_MAX];
    (void)CMD(a, 50u, "eight retries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x08);
    uint16_t n = CMD(a, 2000u, "no card", 0xD4, 0x4A, 0x01, 0x00);
    rf_reader_diag_t d;
    rf_reader_diag_get(&d);
    CHECK(n == 3u && a[2] == 0u && g_probes == 1u && d.search_n == 9u, "nine attempts, one peak probe (%u searches)",
          d.search_n);
    g_card = true;
    window(250u, 3u);
    (void)CMD(a, 50u, "no retries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x00);
    n = CMD(a, 2000u, "card appears", 0xD4, 0x4A, 0x01, 0x00);
    rf_reader_diag_get(&d);
    CHECK(n == 15u && a[2] == 1u && g_probes == 2u && d.duty == 250u, "the explicit poll probes again, then selects");
}

static void sc_failed_probe(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    wake_and_sam();
    g_probe_us = 140000u;
    g_card = false;
    uint8_t a[PN532_BODY_MAX];
    (void)CMD(a, 50u, "one retry", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x01);
    uint16_t n = CMD(a, 500u, "no peak", 0xD4, 0x4A, 0x01, 0x00);
    rf_reader_diag_t d;
    rf_reader_diag_get(&d);
    CHECK(n == 3u && a[2] == 0u && g_xfers == 2u && g_probes == 1u && g_duty == RF_DAC_DEFAULT &&
          d.search_end == RF_RD_END_NO_PEAK, "one failed probe, two attempts on the fallback, no search frames");
    g_peak = 200u;
    g_card = true;
    n = CMD(a, 500u, "peak recovered", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u && g_probes == 2u, "next explicit poll probes again");
}

static void sc_libnfc(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    uint8_t a[PN532_BODY_MAX];
    uint16_t n;
    /* §6.6: listening, no UART RX yet -> rf_log drains to the UART with "# " (and one CRLF per line) */
    (void)rf_log_write("boot ok\r\n", 9);
    run_ms(20u);
    CHECK(text_has("# boot ok\r\n") && !text_has("\r\r"), "diagnostics line before the first RX");
    CHECK(host_link_lock()->st == HL_LISTEN && g_i2c_disable == 0u, "listening on UART and I2C");
    CHECK(g_i2c_init == 1u && g_detect_seq != 0u && g_detect_seq < g_i2c_init_seq,
          "I2C slave started after the strap sampling (detect #%u, i2c_init #%u)", g_detect_seq, g_i2c_init_seq);

    wake_and_sam();
    CHECK(host_link_lock()->st == HL_LOCKED && host_link_lock()->t == RF_TRANSPORT_UART, "locked to UART");
    CHECK(g_locked == RF_TRANSPORT_UART && g_i2c_disable == 1u, "rf_host_lock(UART), I2C slave disabled");
    const uint32_t t0 = g_text_n;
    (void)rf_log_write("after rx\n", 9);
    run_ms(20u);
    CHECK(!text_has("after rx"), "no diagnostics on the UART once a PN532 host spoke (§6.6)");
    CHECK(g_text_n >= t0, "wire");

    n = CMD(a, 50u, "GetFirmwareVersion", 0xD4, 0x02);
    CHECK(n == 6u && memcmp(a, (const uint8_t[]){ 0xD5, 0x03, 0x32, 0x01, 0x06, 0x07 }, 6) == 0,
          "GetFirmwareVersion 32 01 06 07");
    n = CMD(a, 50u, "SetParameters", 0xD4, 0x12, 0x14);
    CHECK(n == 2u && a[1] == 0x13, "SetParameters D5 13");
    n = CMD(a, 50u, "RFConfiguration field off", 0xD4, 0x32, 0x01, 0x00);
    CHECK(n == 2u && a[1] == 0x33 && !g_field, "field off");
    n = CMD(a, 50u, "RFConfiguration MaxRetries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    CHECK(n == 2u && a[1] == 0x33, "item 5");
    n = CMD(a, 50u, "RFConfiguration timings", 0xD4, 0x32, 0x02, 0x00, 0x0B, 0x0A);
    CHECK(n == 2u && a[1] == 0x33, "item 2");
    n = CMD(a, 50u, "WriteRegister CIU", 0xD4, 0x08, 0x63, 0x02, 0x80, 0x63, 0x03, 0x80, 0x63, 0x3D, 0x00);
    CHECK(n == 2u && a[1] == 0x09, "WriteRegister D5 09");
    n = CMD(a, 50u, "ReadRegister CIU", 0xD4, 0x06, 0x63, 0x02, 0x63, 0x03);
    CHECK(n == 4u && a[1] == 0x07 && a[2] == 0x80 && a[3] == 0x80, "ReadRegister TxMode/RxMode");
    n = CMD(a, 50u, "RFConfiguration field on", 0xD4, 0x32, 0x01, 0x01);
    CHECK(n == 2u && a[1] == 0x33 && g_field, "field on");

    const uint32_t x0 = g_xfers;
    n = CMD(a, 200u, "InListPassiveTarget 106A", 0xD4, 0x4A, 0x01, 0x00);
    /* D5 4B NbTg 1, Tg 1, SENS_RES 00 44, SEL_RES 00, NFCIDLength 07, NFCID1 */
    CHECK(n == 15u && a[1] == 0x4B && a[2] == 1u && a[3] == 1u && a[4] == 0x00 && a[5] == 0x44 && a[6] == 0x00 &&
              a[7] == 7u && memcmp(&a[8], g_tag.pages[0], 3) == 0 && memcmp(&a[11], g_tag.pages[1], 4) == 0,
          "InList answer: NTAG215 ATQA 0044 SAK 00 UID (n %u NbTg %u)", n, n > 2u ? a[2] : 0u);
    CHECK(g_xfers - x0 >= 3u, "REQA + anticollision + select went over the air (%u xfers)", g_xfers - x0);

    n = CMD(a, 100u, "InDataExchange READ 4", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[1] == 0x41 && a[2] == 0x00 && memcmp(&a[3], g_tag.pages[4], 16) == 0,
          "READ 4..7 = the tag's memory (n %u st %02x)", n, n > 2u ? a[2] : 0u);
    n = CMD(a, 100u, "InDataExchange WRITE 5", 0xD4, 0x40, 0x01, 0xA2, 0x05, 0xDE, 0xAD, 0xBE, 0xEF);
    CHECK(n == 3u && a[1] == 0x41 && a[2] == 0x00, "WRITE ACK -> status 0 (n %u st %02x)", n, n > 2u ? a[2] : 0u);
    CHECK(memcmp(g_tag.pages[5], (const uint8_t[]){ 0xDE, 0xAD, 0xBE, 0xEF }, 4) == 0, "the tag's page 5 written");
    n = CMD(a, 100u, "InDataExchange READ 4 again", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[7], (const uint8_t[]){ 0xDE, 0xAD, 0xBE, 0xEF }, 4) == 0,
          "READ shows the write");
    n = CMD(a, 100u, "InCommunicateThru READ 8", 0xD4, 0x42, 0x30, 0x08);
    CHECK(n == 19u && a[1] == 0x43 && a[2] == 0x00 && memcmp(&a[3], g_tag.pages[8], 16) == 0,
          "InCommunicateThru (CIU CRC on): 16 B, CRC stripped (n %u st %02x)", n, n > 2u ? a[2] : 0u);
    n = CMD(a, 100u, "InDataExchange Tg 2", 0xD4, 0x40, 0x02, 0x30, 0x04);
    CHECK(n == 3u && a[2] == 0x27, "Tg 2 -> 0x27");
    /* NACK: the last answer again */
    ev_flush();
    host_nack();
    const ev_t *r = next_ev(20u);
    CHECK(r != (const ev_t *)0 && r->kind == PN_RX_FRAME && r->n == 3u && r->body[2] == 0x27, "NACK resend");
    n = CMD(a, 100u, "InRelease", 0xD4, 0x52, 0x00);
    CHECK(n == 3u && a[1] == 0x53 && a[2] == 0x00, "InRelease");
    n = CMD(a, 100u, "InDataExchange after release", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 3u && a[2] == 0x27, "no target after InRelease -> 0x27");
    /* InRelease sent HLTA: the tag is HALTed. InList activates with REQA (review fix 3, §15.11: libnfc's
     * deselect-and-reselect list loop needs a HALTed card to stay silent), so it is not found ... */
    n = CMD(a, 300u, "InListPassiveTarget after HLTA", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 3u && a[2] == 0u, "HALTed tag stays silent to REQA (n %u NbTg %u)", n, n > 2u ? a[2] : 0u);
    /* ... until a field cycle (libnfc's nfc_initiator_init: field off, field on at once). Review fix 2: the
     * backend keeps the field off for t_RESET, so the tag resets to IDLE */
    const unsigned rs0 = g_field_resets;
    n = CMD(a, 50u, "RFConfiguration field off (cycle)", 0xD4, 0x32, 0x01, 0x00);
    n = CMD(a, 50u, "RFConfiguration field on (cycle)", 0xD4, 0x32, 0x01, 0x01);
    CHECK(n == 2u && g_field && g_field_resets == rs0 + 1u && g_off_min_us >= AIR_T_RESET_US,
          "field cycle: off >= t_RESET (shortest gap %u us), the PICC reset", (unsigned)g_off_min_us);
    n = CMD(a, 200u, "InListPassiveTarget after the field cycle", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u, "tag found again after the field cycle (n %u NbTg %u)", n, n > 2u ? a[2] : 0u);
    /* the card leaves: InList with MaxRetries 2 (item 5 above) ends with NbTg 0 */
    g_card = false;
    n = CMD(a, 300u, "InListPassiveTarget, no card", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 3u && a[1] == 0x4B && a[2] == 0x00, "NbTg 0 after the retries");

    const rf_uart_host_stats_t *us = rf_uart_host_stats();
    CHECK(us->tx_refused == 0u && us->overruns == 0u && rf_uart_host_errors() == 0u, "clean UART (refused %u)",
          (unsigned)us->tx_refused);
    CHECK(g_hp.bad_lcs == 0u && g_hp.bad_dcs == 0u, "the wire parsed cleanly");
    CHECK(host_link_uart_sess()->posts_failed == 0u, "no lane-full");
    CHECK(rf_core1_stats()->starve == 0u && g_feeds > 0u, "watchdog fed");
    /* the "after rx" line stayed in the ring for the LogPort / CDC */
    char lp[64];
    unsigned k = 0;
    for (uint8_t c; k < sizeof lp - 1u && (c = rf_log_port_byte()) != 0u;) lp[k++] = (char)c;
    lp[k] = 0;
    CHECK(strstr(lp, "after rx") != (char *)0, "log kept for the LogPort (%s)", lp);
    /* a chunk rf_core1 drained just before the policy turned off: consumed and dropped, never sent */
    {
        const uint32_t d0 = host_link_stats()->log_dropped, w0 = g_text_n;
        CHECK(host_link_log_sink((const uint8_t *)"late\n", 5u) == 5u, "policy off: sink consumes the chunk");
        run_ms(5u);
        CHECK(host_link_stats()->log_dropped == d0 + 5u && g_text_n == w0 && !text_has("late"),
              "policy off: chunk dropped, nothing on the UART");
    }
    printf("libnfc session: ACK latency max %u us\n", (unsigned)g_ack_lat_max);
}

static void sc_autopoll(void)
{
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    wake_and_sam();
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CMD(a, 500u, "poll F/B/A", 0xD4, 0x60, 1, 1, 1, 3, 0);
    CHECK(n == 17u && a[1] == 0x61 && a[2] == 1 && a[3] == 0x10 && a[4] == 12 && a[5] == 1 &&
          a[9] == 7 && memcmp(a + 10, g_tag.pages[0], 3) == 0, "auto-poll returns the NTAG as MIFARE");
    n = CMD(a, 100u, "deselect", 0xD4, 0x44, 1);
    CHECK(n == 3 && !a[2], "NTAG sleeps");
    n = CMD(a, 200u, "reselect", 0xD4, 0x54, 1);
    CHECK(n == 3 && !a[2], "InSelect wakes the same NTAG");
    n = CMD(a, 100u, "read", 0xD4, 0x40, 1, 0x30, 4);
    CHECK(n == 19 && !a[2] && !memcmp(a + 3, g_tag.pages[4], 16), "read after reselect");
    n = CMD(a, 100u, "PowerDown", 0xD4, 0x16, 0x10);
    CHECK(n == 3 && a[1] == 0x17 && !a[2] && !g_field, "power down turns off the carrier");
    g_card = false;
    const uint32_t start = g_now;
    n = CMD(a, 500u, "poll twice", 0xD4, 0x60, 2, 1, 0);
    CHECK(n == 3 && a[1] == 0x61 && !a[2] && g_now - start >= 150000u, "finite polls respect Period");
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x60, 0xFF, 15, 0 }, 5u);
    const ev_t *e = next_ev(10u);
    CHECK(e && e->kind == PN_RX_ACK, "InAutoPoll ACK");
    run_ms(100u);
    CHECK(pn532_sess_busy(host_link_uart_sess()) && g_ev_rd == g_ev_n, "endless poll pending");
    host_ack();
    run_ms(20u);
    CHECK(!pn532_sess_busy(host_link_uart_sess()) && g_ev_rd == g_ev_n, "ACK cancels in the 2.25 s gap");
    g_card = true;
    n = CMD(a, 200u, "poll again", 0xD4, 0x60, 1, 1, 0);
    CHECK(n == 17 && a[2] == 1, "next request starts a fresh poll");
}

static void sc_abort(void)
{
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    g_card = false;
    g_peak = 200u;
    uint8_t a[PN532_BODY_MAX];
    wake_and_sam();
    /* InList with the default MaxRetries 0xFF: a continuation, no answer */
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4u);
    const ev_t *e = next_ev(10u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK, "InList ACKed");
    const uint32_t x0 = g_xfers;
    run_ms(500u);
    CHECK(g_ev_rd == g_ev_n, "no answer while retrying");
    CHECK(g_xfers - x0 > 20u && g_field, "retries on the air (%u)", g_xfers - x0);
    CHECK(pn532_sess_busy(host_link_uart_sess()), "in flight");
    run_ms(1800u);
    CHECK(g_xfers - x0 > 256u && g_probes == 1u, "infinite retries cross expiry without a new probe");
    /* ACK-abort */
    host_ack();
    run_ms(50u);
    CHECK(!pn532_sess_busy(host_link_uart_sess()) && g_ev_rd == g_ev_n, "ACK-abort: no reply, unlent");
    uint16_t n = CMD(a, 50u, "GFV after abort", 0xD4, 0x02);
    CHECK(n == 6u && a[1] == 0x03, "answered after the abort");

    /* a frame while lent: held, the old one aborted (no InList answer), then answered */
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4u);
    run_ms(100u);
    CHECK(g_probes == 2u, "explicit poll after abort performs the deferred probe once");
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    e = next_ev(10u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK, "InList ACK");
    e = next_ev(50u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK, "the second frame's ACK (after the abort)");
    e = next_ev(50u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_FRAME && e->n == 6u && e->body[1] == 0x03,
          "GetFirmwareVersion answered, InList never");
    run_ms(50u);
    CHECK(g_ev_rd == g_ev_n, "nothing else");

    /* HSU wake-up while in flight: host reconnect (orphan, field off) */
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4u);
    run_ms(100u);
    CHECK(g_field && pn532_sess_busy(host_link_uart_sess()), "retrying with the field on");
    const uint32_t d0 = host_link_uart_sess()->disconnects;
    host_send((const uint8_t[]){ 0x55, 0x55, 0x00, 0x00, 0x00, 0x00 }, 6u);
    run_ms(100u);
    CHECK(host_link_uart_sess()->disconnects == d0 + 1u, "disconnect seen");
    CHECK(!pn532_sess_busy(host_link_uart_sess()) && !g_field, "orphaned, field switched off");
    e = next_ev(1u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK && g_ev_rd == g_ev_n, "only the InList ACK, no answer");
    wake_and_sam();
    g_card = true;
    n = CMD(a, 200u, "InList after reconnect", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u, "card found after the reconnect");
}

static void sc_mf1(void)
{
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    g_mf1 = 1;
    uint8_t a[PN532_BODY_MAX];
    wake_and_sam();
    uint16_t n = CMD(a, 200u, "InList Classic", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 12u && a[2] == 1u && a[4] == 0x00 && a[5] == 0x04 && a[6] == 0x08 && a[7] == 4u &&
              memcmp(&a[8], (const uint8_t[]){ 0xC1, 0xC2, 0xC3, 0xC4 }, 4) == 0,
          "Classic 1K through the S3 activation (ATQA 0004 SAK 08) (n %u)", n);
    CHECK(g_mf1_n == 1u && g_mf1_in[0] == 0x26, "activation = §5.9 REQA 26 (review fix 3)");
    n = CMD(a, 100u, "auth bad key", 0xD4, 0x40, 0x01, 0x60, 0x04, 0, 0, 0, 0, 0, 0, 0xC1, 0xC2, 0xC3, 0xC4);
    CHECK(n == 3u && a[2] == 0x14, "AUTHERR -> 0x14");
    n = CMD(a, 100u, "auth", 0xD4, 0x40, 0x01, 0x60, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0xC2, 0xC3, 0xC4);
    CHECK(n == 3u && a[2] == 0x00, "AUTHOK -> 0x00");
    CHECK(g_mf1_n == 12u && g_mf1_in[0] == 0x60 && g_mf1_in[1] == 0x04 && g_mf1_in[11] == 0xC4,
          "auth bytes verbatim (PN532 MIFARE layout = §5.9)");
    n = CMD(a, 100u, "read", 0xD4, 0x40, 0x01, 0x30, 0x05);
    CHECK(n == 19u && a[2] == 0x00 && a[3] == 0x35 && a[18] == 0x44, "READ 16 B");
    n = CMD(a, 100u, "write", 0xD4, 0x40, 0x01, 0xA0, 0x05, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
    CHECK(n == 3u && a[2] == 0x14, "WRITEERR -> NAK -> 0x14");
    /* the status mapping of the hook's (rc, NFCStatus) */
    CHECK(rf_pn532_mf1_status((int32_t)RF_RC_REJECTED, RM_ST_DONE) == RF_PARAM &&
              rf_pn532_mf1_status(0, RM_ST_NOTEXEC) == RF_PARAM &&
              rf_pn532_mf1_status(0, RM_ST_NOTEXEC | RM_ST_DONE) == RF_PARAM && rf_pn532_mf1_status(0, RM_ST_AUTHERR) == RF_AUTHERR &&
              rf_pn532_mf1_status(0, RM_ST_WRITEERR) == RF_NAK && rf_pn532_mf1_status(0, RM_ST_CRCERR) == RF_CRCERR &&
              rf_pn532_mf1_status(0, RM_ST_BITERR) == RF_PARITYERR &&
              rf_pn532_mf1_status(0, RM_ST_TIMEOUT) == RF_TIMEOUT && rf_pn532_mf1_status(0, RM_ST_NORESP) == RF_NORESP &&
              rf_pn532_mf1_status(0, RM_ST_DONE) == RF_OK && rf_pn532_mf1_status(0, RM_ST_AUTHOK) == RF_OK &&
              rf_pn532_mf1_status(0, RM_ST_WRITEOK) == RF_OK && rf_pn532_mf1_status(0, 0u) == RF_PARAM,
          "rf_pn532_mf1_status table");
    /* no card: the S3 activation's TIMEOUT -> NbTg 0 after MaxRetries */
    g_card = false;
    n = CMD(a, 50u, "MaxRetries 1", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x01);
    n = CMD(a, 300u, "InList no Classic", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 3u && a[2] == 0x00, "NbTg 0");
}

/* bytes that are no PN532 frame still count as UART RX (§6.6: the drain stops at the first RX), but
 * they lock nothing (§6.5: only a valid frame is proof of a UART host) */
static void sc_garbage(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    (void)rf_log_write("pre\n", 4);
    run_ms(20u);
    CHECK(text_has("# pre\r\n"), "diagnostics before any RX");
    host_send((const uint8_t *)"\x01\x02\x7e garbage", 11u);
    run_ms(5u);
    (void)rf_log_write("post\n", 5);
    run_ms(20u);
    CHECK(!text_has("post"), "drain off after non-frame UART RX");
    CHECK(host_link_lock()->st == HL_LISTEN && g_locked == RF_TRANSPORT_NONE && g_i2c_disable == 0u,
          "garbage locks nothing");
    uint8_t a[PN532_BODY_MAX];
    CHECK(CMD(a, 50u, "GFV after garbage", 0xD4, 0x02) == 6u, "a frame after the garbage is answered");
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART, "the frame locks UART");
}

static void sc_lock_i2c(void)
{
    boot(0u, 0u, 0u, RF_TRANSPORT_NONE);
    host_link_i2c_note();            /* the I2C slave committed a trigger transaction first */
    run_ms(3u);
    CHECK(host_link_lock()->t == RF_TRANSPORT_I2C && g_locked == RF_TRANSPORT_I2C, "locked to I2C");
    CHECK(g_i2c_disable == 0u, "I2C slave stays on");
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    run_ms(20u);
    CHECK(g_ev_rd == g_ev_n, "UART PN532 frame not answered (no ACK) under an I2C lock");
    CHECK(host_link_stats()->rx_dropped >= 9u, "bytes dropped (%u)", (unsigned)host_link_stats()->rx_dropped);
    /* review fix 1 (§15.11, D-S4.12): under an I2C lock the UART drain is off (diag 0), so a line logged now
     * is read whole through the LogPort (0x2080), the I2C host's channel, not consumed by the UART */
    char lp[256];
    unsigned k = 0;
    for (uint8_t c; k < sizeof lp - 1u && (c = rf_log_port_byte()) != 0u;) k++;   /* what was logged before */
    (void)rf_log_write("i2c host line 0123456789\n", 25);
    run_ms(20u);
    CHECK(!text_has("i2c host"), "no rf_log drain to the UART under an I2C lock (diag 0)");
    k = 0;
    for (uint8_t c; k < sizeof lp - 1u && (c = rf_log_port_byte()) != 0u;) lp[k++] = (char)c;
    lp[k] = 0;
    CHECK(strcmp(lp, "i2c host line 0123456789\n") == 0, "the line read whole through the LogPort (%s)", lp);
    /* a CDC-source response goes to M3-S5's hook, not to the UART session */
    const rf_req_t rq = { RF_OP_NOP, RF_SRC_CDC, rf_mb_next_seq(RF_SRC_CDC), { 0u, 0u, 0u }, (void *)0 };
    CHECK(rf_mb_req_push(RF_LANE_REQ, &rq), "push");
    run_ms(5u);
    CHECK(g_cdc_rsp == 1u, "CDC response routed to rf_hook_cdc_rsp (%u)", g_cdc_rsp);
}

static void sc_fixed(void)
{
    /* transport 1: locked at the first poll, I2C off, diagnostics off before any RX */
    boot(1u, 0u, 0u, RF_TRANSPORT_NONE);
    CHECK(g_locked == RF_TRANSPORT_UART && g_i2c_disable == 1u && g_i2c_init == 1u, "setting 1 -> UART, I2C off");
    (void)rf_log_write("x1\n", 3);
    run_ms(20u);
    CHECK(!text_has("x1"), "no diagnostics with a fixed UART transport (diag 0)");
    host_link_i2c_note();
    run_ms(2u);
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART, "no unlock by I2C");
}

static void sc_fixed_i2c(void)
{
    boot(2u, 0u, 0u, RF_TRANSPORT_NONE);
    CHECK(g_locked == RF_TRANSPORT_I2C && g_i2c_disable == 0u, "setting 2 -> I2C");
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    run_ms(20u);
    CHECK(g_ev_rd == g_ev_n, "no PN532 on the UART");
}

static void sc_strap(void)
{
    boot(2u, 0u, 0u, RF_TRANSPORT_UART);
    CHECK(g_locked == RF_TRANSPORT_UART && g_i2c_disable == 1u, "strap UART beats setting 2");
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CMD(a, 50u, "GFV strap", 0xD4, 0x02);
    CHECK(n == 6u, "answered");
}

static void sc_spi(void)
{
    boot(3u, 0u, 0u, RF_TRANSPORT_NONE);
    CHECK(g_locked == RF_TRANSPORT_UART && g_i2c_disable == 1u, "SPI setting -> UART");
    char lp[128];
    unsigned k = 0;
    for (uint8_t c; k < sizeof lp - 1u && (c = rf_log_port_byte()) != 0u;) lp[k++] = (char)c;
    lp[k] = 0;
    CHECK(strstr(lp, "SPI not built") != (char *)0, "SPI fallback logged (%s)", lp);
    uint8_t a[PN532_BODY_MAX];
    CHECK(CMD(a, 50u, "GFV spi", 0xD4, 0x02) == 6u, "UART answers");
}

static void sc_diag(void)
{
    /* diag 2: always on, no PN532 on the UART */
    boot(0u, 0u, 2u, RF_TRANSPORT_NONE);
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    run_ms(10u);
    (void)rf_log_write("dbg\n", 4);
    run_ms(20u);
    CHECK(g_ev_rd == g_ev_n && text_has("# dbg\r\n"), "diag 2: no PN532 answer, log on");
    CHECK(host_link_lock()->st == HL_LISTEN, "diag 2 never locks the UART");
}

static void sc_diag_never(void)
{
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    (void)rf_log_write("quiet\n", 6);
    run_ms(20u);
    CHECK(!text_has("quiet"), "diag 1: nothing on the UART");
    CHECK(rf_log_port_byte() == (uint8_t)'q', "kept for the LogPort");
}

static void sc_usb_only(void)
{
    boot(0xFFu, 0u, 0u, RF_TRANSPORT_UART);
    CHECK(g_i2c_disable == 1u && g_locked == RF_TRANSPORT_NONE, "USB only: I2C off, no strap / lock");
    ev_flush();
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    (void)rf_log_write("usb\n", 4);
    run_ms(20u);
    CHECK(g_ev_rd == g_ev_n && text_has("# usb\r\n"), "no UART PN532, diagnostics on");
}

static void sc_baud(void)
{
    boot(0u, 1u, 1u, RF_TRANSPORT_NONE);
    CHECK(mock_uart_hw[U_IDX].ibrd == 26u && mock_uart_hw[U_IDX].fbrd == 3u, "uart_baud 1 -> 115200 at boot");
    wake_and_sam();
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CMD(a, 50u, "SetSerialBaudRate 0x05", 0xD4, 0x10, 0x05);
    CHECK(n == 3u && a[1] == 0x11 && a[2] == 0x27, "refused code");
    n = CMD(a, 50u, "SetSerialBaudRate 0x07", 0xD4, 0x10, 0x07);
    CHECK(n == 2u && a[1] == 0x11, "D5 11");
    run_ms(10u);
    CHECK(mock_uart_hw[U_IDX].ibrd == 26u, "old rate until the host's ACK");
    host_ack();
    run_ms(5u);
    CHECK(mock_uart_hw[U_IDX].ibrd == 3u && mock_uart_hw[U_IDX].fbrd == 16u, "921600 after the ACK");
    CHECK(mock_ud.baud_change_tx_busy == 0u, "never switched with TX bytes in flight");
    n = CMD(a, 50u, "GFV at 921600", 0xD4, 0x02);
    CHECK(n == 6u, "answered at the new rate");
    CHECK(host_link_stats()->baud_switches == 1u, "one switch");
}

static void sc_tx_pressure(void)
{
    boot(0u, 1u, 1u, RF_TRANSPORT_NONE);
    uint8_t echo[PN532_BODY_MAX] = { 0xD4, 0x00, 0x00 }, a[PN532_BODY_MAX];
    for (unsigned i = 3u; i < sizeof echo; i++) echo[i] = (uint8_t)i;
    CHECK(cmd(echo, sizeof echo, a, 50u, "Diagnose") == sizeof echo && a[0] == 0xD5 && a[1] == 0x01 &&
          memcmp(a + 2, echo + 2, sizeof echo - 2u) == 0, "maximum-length echo");

    /* One RX chunk requests more replay bytes than both DMA slots can hold. Preserve the
     * following command too, including its ACK, as TX makes space. */
    for (unsigned i = 0; i < 4u; i++) host_nack();
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    for (unsigned i = 0; i < 4u; i++) {
        const ev_t *r = next_ev(50u);
        CHECK(r && r->kind == PN_RX_FRAME && r->n == sizeof a && memcmp(r->body, a, sizeof a) == 0,
              "maximum-length replay %u", i);
    }
    const ev_t *e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_ACK, "ACK after replays");
    e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 6u && e->body[1] == 0x03, "GFV after replays");
    CHECK(rf_uart_host_stats()->tx_refused == 0u, "no TX refusals");
}

static void sc_park(void)
{
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    uint8_t a[PN532_BODY_MAX];
    wake_and_sam();
    /* a frame during a 300 ms park: the DMA fills the ring, the answer comes right after the park */
    ev_flush();
    g_parked = true;
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    run_ms(300u);
    CHECK(g_ev_rd == g_ev_n, "nothing while parked (the documented ACK exception, §2.2)");
    g_parked = false;
    const uint32_t tp = g_now;
    const ev_t *e = next_ev(10u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK && e->t - tp <= 2000u, "ACK <= 2 ms after the park");
    e = next_ev(10u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_FRAME && e->n == 6u, "answer after the park");
    /* a valid header (LEN 5: the parser waits for a body), then 2100 B of garbage during a park: ring
     * overrun -> parser reset (without it the next frame would be eaten as that body) */
    ev_flush();
    host_send((const uint8_t[]){ 0x00, 0x00, 0xFF, 0x05, 0xFB }, 5u);
    run_ms(2u);
    g_parked = true;
    static uint8_t junk[2100];
    memset(junk, 'A', sizeof junk);
    host_send(junk, sizeof junk);
    run_ms(30u);
    g_parked = false;
    run_ms(3u);
    CHECK(host_link_stats()->overruns == 1u && rf_uart_host_overruns() == 1u, "one overrun (%u)",
          (unsigned)host_link_stats()->overruns);
    const uint16_t n = CMD(a, 50u, "GFV after the overrun", 0xD4, 0x02);
    CHECK(n == 6u && a[1] == 0x03, "next frame answered");
}

/* review fix: libnfc's pn532_uart flushes its input, sends, then expects the 6-byte ACK as the first bytes
 * it reads (no resync). While the §6.6 drain sends diagnostics at the first open, the text still in flight
 * after that flush must be at most what the UART TX FIFO holds plus what left before core1's next poll:
 * the rest of the log entry is cut before the ACK is queued. 115200 (uart_baud 1), many short lines (a
 * 64 B drain chunk of 2-byte lines expands to a 160 B entry). */
static void sc_logcut(void)
{
    boot(0u, 1u, 0u, RF_TRANSPORT_NONE);
    char lines[193];
    for (unsigned i = 0; i < 96u; i++) {
        lines[2u * i] = (char)('A' + i % 26u);
        lines[2u * i + 1u] = '\n';
    }
    (void)rf_log_write(lines, 192);
    run_ms(3u);                      /* the first entry is on its way (~35 B of 160 sent at 115200) */
    CHECK(text_has("# A\r\n# B\r\n"), "diagnostics running before the host opens");
    /* libnfc: flush the input (everything the host saw so far is discarded), then wake-up + command */
    const uint32_t mark = g_text_n;
    const uint32_t ev0 = g_ev_n;
    static const uint8_t wake[16] = { 0x55, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    host_send(wake, sizeof wake);
    host_frame((const uint8_t[]){ 0xD4, 0x14, 0x01, 0x14, 0x01 }, 5u);
    const ev_t *a = next_ev(50u);
    CHECK(a != (const ev_t *)0 && a->kind == PN_RX_ACK && g_ev_n > ev0, "SAMConfiguration ACK");
    const ev_t *r = next_ev(50u);
    CHECK(r != (const ev_t *)0 && r->kind == PN_RX_FRAME && r->n == 2u && r->body[1] == 0x15, "SAMConfiguration answer");
    /* the bytes the host reads after its flush, up to the ACK */
    uint32_t pre = 0u;
    for (uint32_t i = mark; i + 6u <= g_text_n; i++) {
        if (memcmp(&g_text[i], "\x00\x00\xFF\x00\xFF\x00", 6) == 0) { pre = i - mark; break; }
    }
    /* bound: TX FIFO 32 B + the shifter 1 B + what left during core1's reaction (<= 2 ms at 11.5 B/ms) */
    CHECK(pre <= 32u + 1u + 24u, "%u B of diagnostics text between the host's flush and the ACK (<= 57)",
          (unsigned)pre);
    CHECK(host_link_stats()->log_cut > 0u && rf_uart_host_stats()->tx_log_cut == host_link_stats()->log_cut,
          "the rest of the in-flight log entry was cut (%u B)", (unsigned)host_link_stats()->log_cut);
    CHECK(!text_has("# Z\r\n"), "later lines never sent");
    printf("logcut: %u B after the host's flush before the ACK, %u B cut\n", (unsigned)pre,
           (unsigned)host_link_stats()->log_cut);
}

/* review fix: an SPI pin strap falls back to UART (§9) and is RECORDED as UART: rf_host_detect_boot does not
 * lock in the app, host_link's lock (SPI mapped by host_lock.c) is the first and only rf_host_lock */
static void sc_spi_strap(void)
{
    boot(2u, 0u, 0u, RF_TRANSPORT_SPI);
    CHECK(host_link_lock()->st == HL_LOCKED && host_link_lock()->t == RF_TRANSPORT_UART, "strap SPI -> UART");
    CHECK(g_locked == RF_TRANSPORT_UART && rf_host_transport() == RF_TRANSPORT_UART && g_lock_calls == 1u,
          "rf_host_transport() == UART (lock calls %u, recorded %u)", g_lock_calls, (unsigned)g_locked);
    CHECK(g_i2c_disable == 1u, "I2C slave disabled");
    uint8_t a[PN532_BODY_MAX];
    CHECK(CMD(a, 50u, "GFV spi strap", 0xD4, 0x02) == 6u, "UART answers");
}

/* review fix: an ISO-DEP PICC (SAK 0x20) through the backend's RATS and InRelease's S(DESELECT) */
static void field_cycle(const char *what)
{
    uint8_t a[PN532_BODY_MAX];
    const unsigned rs0 = g_field_resets;
    (void)CMD(a, 50u, "RFConfiguration field off", 0xD4, 0x32, 0x01, 0x00);
    const uint16_t n = CMD(a, 50u, "RFConfiguration field on", 0xD4, 0x32, 0x01, 0x01);
    CHECK(n == 2u && g_field && g_field_resets == rs0 + 1u, "%s: field cycle resets the PICC", what);
}

static void sc_isodep(void)
{
    g_tagkind = 1;
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    uint8_t a[PN532_BODY_MAX];
    uint16_t n;
    wake_and_sam();
    n = CMD(a, 50u, "MaxRetries 2", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    /* D5 4B 01 01 ATQA(03 44, MSB first) SAK 20 len 07 UID[7] ATS(05 78 80 70 02) */
    static const uint8_t want[20] = { 0xD5, 0x4B, 0x01, 0x01, 0x03, 0x44, 0x20, 0x07, 0x04, 0x6A, 0x11, 0x22, 0x33,
                                      0x44, 0x80, 0x05, 0x78, 0x80, 0x70, 0x02 };
    n = CMD(a, 200u, "InList ISO-DEP", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 20u && memcmp(a, want, 20) == 0, "106A ISO-DEP: ATS appended, TL first (n %u)", n);
    CHECK(g_idep.rats == 1u && g_idep_l4 == 1, "RATS sent, card in PROTOCOL state");
    unsigned offs0 = g_field_offs;
    n = CMD(a, 100u, "InRelease ISO-DEP", 0xD4, 0x52, 0x01);
    CHECK(n == 3u && a[1] == 0x53 && a[2] == 0x00, "InRelease answered");
    CHECK(g_idep.deselects == 1u && g_idep_l4 == 0 && g_field_offs == offs0,
          "S(DESELECT) C2 answered, no field cycle (deselects %u, ignored %u)", g_idep.deselects, g_idep.ignored);
    /* the deselected card is in HALT: REQA (review fix 3) does not wake it */
    n = CMD(a, 300u, "InList ISO-DEP, HALT", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 3u && a[2] == 0u, "deselected (HALT) card silent to REQA (n %u NbTg %u)", n, n > 2u ? a[2] : 0u);
    field_cycle("after the deselect");
    n = CMD(a, 200u, "InList ISO-DEP again", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 20u && memcmp(a, want, 20) == 0 && g_idep.rats == 2u, "found again after the field cycle (n %u NbTg %u)",
          n, n > 2u ? a[2] : 0u);
    n = CMD(a, 100u, "InDeselect ISO-DEP", 0xD4, 0x44, 0x01);
    CHECK(n == 3u && a[2] == 0x00 && g_idep.deselects == 2u, "InDeselect: S(DESELECT) too");

    /* review fix 2: a PICC that misses S(DESELECT) stays in PROTOCOL state; the fallback field cycle must keep
     * the field off for t_RESET (5.1 ms), else the PICC keeps its state and ignores the next REQA */
    field_cycle("before the missed deselect");
    n = CMD(a, 200u, "InList ISO-DEP (mute C2)", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 20u && g_idep_l4 == 1 && g_idep.rats == 3u, "selected, layer 4");
    g_idep_mute_c2 = 1;
    offs0 = g_field_offs;
    const unsigned rs0 = g_field_resets;
    n = CMD(a, 100u, "InRelease, C2 missed", 0xD4, 0x52, 0x01);
    CHECK(n == 3u && a[2] == 0x00 && g_idep.deselects == 2u, "InRelease answered, no C2");
    CHECK(g_field_offs == offs0 + 1u && g_field && g_field_resets == rs0 + 1u && g_idep_l4 == 0,
          "fallback field cycle: off >= t_RESET (shortest gap %u us), the PICC reset to IDLE", (unsigned)g_off_min_us);
    g_idep_mute_c2 = 0;
    n = CMD(a, 200u, "InList after the missed deselect", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 20u && memcmp(a, want, 20) == 0 && g_idep.rats == 4u, "found again by REQA (n %u NbTg %u)", n,
          n > 2u ? a[2] : 0u);

    /* review fix 4: the RATS answer window is FWT_activation (71680/fc): an ATS that starts 65000/fc after FDT
     * is still received */
    n = CMD(a, 100u, "InRelease before the late ATS", 0xD4, 0x52, 0x01);
    CHECK(n == 3u && a[2] == 0x00 && g_idep.deselects == 3u, "deselected");
    field_cycle("before the late ATS");
    g_idep_ats_late_nfc = 65000u;
    n = CMD(a, 300u, "InList, late ATS", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 20u && memcmp(a, want, 20) == 0 && g_idep.rats == 5u, "ATS 65000/fc late still in the RATS window (n %u)",
          n);
    g_idep_ats_late_nfc = 0u;
    n = CMD(a, 100u, "InRelease after the late ATS", 0xD4, 0x52, 0x01);
    CHECK(n == 3u && a[2] == 0x00 && g_idep.deselects == 4u, "deselected");
    field_cycle("before the layer-3 round");

    /* fAutomaticRATS off: no RATS, no ATS; the card stays layer 3 and InRelease halts it with HLTA */
    n = CMD(a, 50u, "SetParameters 04", 0xD4, 0x12, 0x04);
    n = CMD(a, 200u, "InList no RATS", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && memcmp(a, want, 15) == 0 && g_idep.rats == 5u, "no ATS without fAutomaticRATS (n %u)", n);
    n = CMD(a, 100u, "InRelease layer 3", 0xD4, 0x52, 0x01);
    CHECK(n == 3u && a[2] == 0x00 && g_idep.hlta_l3 == 1u && g_idep.deselects == 4u, "layer 3: HLTA");
    n = CMD(a, 300u, "InList after HLTA", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 3u && a[2] == 0u, "HALTed after HLTA: silent to REQA");
    field_cycle("after the HLTA");
    n = CMD(a, 200u, "InList after HLTA + field cycle", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u, "found again after the field cycle");
}

/* review fix: 212F through rf_pn532_be's Polling (LEN 06, CRC, TSN slots) to the FeliCa air model */
static void sc_felica(void)
{
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    g_card = false;
    static const uint8_t idm[8] = { 0x01, 0x2E, 0x4C, 0x5D, 0x6E, 0x7F, 0x80, 0x91 };
    CHECK(airfelica_add_card(&g_air_f, idm, 0u) == 0, "felica card");
    g_card_f = true;
    uint8_t a[PN532_BODY_MAX];
    uint16_t n;
    wake_and_sam();
    n = CMD(a, 50u, "MaxRetries 2", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    /* Polling SC FFFF, RC 01 (system code), TSN 0 */
    n = CMD(a, 300u, "InList 212F RC 1", 0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00);
    const felica_card_t *fc = &g_air_f.cards[0].card;
    CHECK(n == 24u && a[2] == 1u && a[3] == 1u && a[4] == 20u && a[5] == 0x01 && memcmp(&a[6], fc->idm, 8) == 0 &&
              memcmp(&a[14], fc->pmm, 8) == 0,
          "POL_RES: LEN 20, 01, IDm, PMm, RD (n %u NbTg %u LEN %u)", n, n > 2u ? a[2] : 0u, n > 4u ? a[4] : 0u);
    CHECK(g_air_f.last_cmd_len == 6u && memcmp(g_air_f.last_cmd, (const uint8_t[]){ 6, 0x00, 0xFF, 0xFF, 0x01, 0x00 }, 6) == 0,
          "Polling on the air: 06 00 FF FF 01 00 (len %u)", (unsigned)g_air_f.last_cmd_len);
    /* a card answering in slot 2 of TSN 3 (4 slots), RC 0 */
    g_air_f.cards[0].slot = 2u;
    n = CMD(a, 300u, "InList 212F TSN 3", 0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x03);
    CHECK(n == 22u && a[2] == 1u && a[4] == 18u && memcmp(&a[6], fc->idm, 8) == 0,
          "slot 2 of 4 found: POL_RES LEN 18 (n %u NbTg %u)", n, n > 2u ? a[2] : 0u);
    /* review fix 4: the system code goes on the air MSB first (12 FC: NDEF) */
    n = CMD(a, 300u, "InList 212F SC 12FC", 0xD4, 0x4A, 0x01, 0x01, 0x00, 0x12, 0xFC, 0x00, 0x00);
    CHECK(g_air_f.last_cmd_len == 6u && memcmp(g_air_f.last_cmd, (const uint8_t[]){ 6, 0x00, 0x12, 0xFC, 0x00, 0x00 }, 6) == 0,
          "Polling on the air: 06 00 12 FC 00 00 (%02x %02x)", g_air_f.last_cmd[2], g_air_f.last_cmd[3]);
    g_card_f = false;
    n = CMD(a, 300u, "InList 212F, card gone", 0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00);
    CHECK(n == 3u && a[2] == 0u, "no card: NbTg 0");
}

/* review fix: 106B through rf_pn532_be's REQB (05 AFI 00, CRC) to the 14B air model */
static void sc_iso14b(void)
{
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    g_card = false;
    static const uint8_t pupi[4] = { 0x1A, 0x2B, 0x3C, 0x4D };
    iso14b_card_t card;
    iso14b_generic_card(&card, pupi);
    CHECK(air14b_add_card(&g_air_b, &card, 1u) == 0, "14B card");
    g_card_b = true;
    uint8_t a[PN532_BODY_MAX];
    uint16_t n;
    wake_and_sam();
    n = CMD(a, 50u, "MaxRetries 2", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    n = CMD(a, 300u, "InList 106B", 0xD4, 0x4A, 0x01, 0x03, 0x00);
    uint8_t atqb[16];
    const size_t al = iso14b_picc_atqb(&g_air_b.cards[0].picc, atqb);
    CHECK(al == 12u && n == 4u + 12u + 1u && a[2] == 1u && memcmp(&a[4], atqb, 12) == 0 && a[4] == 0x50 &&
              memcmp(&a[5], pupi, 4) == 0 && a[16] == 0x00,
          "ATQB 50 PUPI AppData ProtInfo + ATTRIB_RES length 0 (n %u NbTg %u)", n, n > 2u ? a[2] : 0u);
    CHECK(g_air_b.last_cmd_len == 5u && g_air_b.last_cmd[0] == 0x05 && g_air_b.last_cmd[1] == 0x00 &&
              g_air_b.last_cmd[2] == 0x00,
          "REQB on the air: 05 00 00 + CRC (len %u, param %02x)", (unsigned)g_air_b.last_cmd_len, g_air_b.last_cmd[2]);
    CHECK(g_air_b.last_wait == ISO14B_FWT_ATQB_NFC, "REQB answer window = the ATQB FWT (%u/fc)",
          (unsigned)g_air_b.last_wait);
    /* review fix 4: the host's AFI goes into the REQB */
    n = CMD(a, 300u, "InList 106B AFI 12", 0xD4, 0x4A, 0x01, 0x03, 0x12);
    CHECK(g_air_b.last_cmd_len == 5u && g_air_b.last_cmd[0] == 0x05 && g_air_b.last_cmd[1] == 0x12 &&
              g_air_b.last_cmd[2] == 0x00,
          "REQB on the air: 05 12 00 + CRC (AFI %02x)", g_air_b.last_cmd[1]);
    g_card_b = false;
    n = CMD(a, 300u, "InList 106B, card gone", 0xD4, 0x4A, 0x01, 0x03, 0x00);
    CHECK(n == 3u && a[2] == 0u, "no card: NbTg 0");
}

/* review fix 3: libnfc's nfc_initiator_list_passive_targets loop (its documented behaviour, no libnfc code):
 * InListPassiveTarget 4A 01 00; a UID seen before ends the loop; else InDeselect 44 00 (HLTA) and select
 * again. With two cards that lists both only when a HALTed card stays silent at the next InList (REQA). */
static void sc_two_cards(void)
{
    g_tagkind = 2;
    boot(0u, 0u, 1u, RF_TRANSPORT_NONE);
    uint8_t a[PN532_BODY_MAX];
    uint16_t n;
    wake_and_sam();
    n = CMD(a, 50u, "MaxRetries 00 01 02", 0xD4, 0x32, 0x05, 0x00, 0x01, 0x02);
    uint8_t uids[4][7];
    unsigned found = 0u, iters = 0u;
    bool repeat = false;
    while (iters < 4u) {
        iters++;
        n = CMD(a, 300u, "libnfc list: InList", 0xD4, 0x4A, 0x01, 0x00);
        if (n < 15u || a[2] != 1u || a[7] != 7u) break;
        for (unsigned i = 0; i < found; i++) repeat = repeat || memcmp(uids[i], &a[8], 7) == 0;
        if (repeat) break;
        memcpy(uids[found++], &a[8], 7);
        n = CMD(a, 100u, "libnfc list: InDeselect 00", 0xD4, 0x44, 0x00);
        CHECK(n == 3u && a[1] == 0x45 && a[2] == 0x00, "InDeselect 00 answered");
    }
    CHECK(found == 2u && !repeat && iters == 3u, "both cards listed, the loop ends on NbTg 0 (found %u, repeat %d)",
          found, (int)repeat);
    const uint8_t *u1 = g_tag.pages[0];
    bool have1 = false, have2 = false;
    for (unsigned i = 0; i < found; i++) {
        have1 = have1 || (memcmp(uids[i], u1, 3) == 0 && memcmp(&uids[i][3], g_tag.pages[1], 4) == 0);
        have2 = have2 || memcmp(uids[i], g_uid2, 7) == 0;
    }
    CHECK(have1 && have2, "the two UIDs are the two tags'");
    if (found != 2u) return;

    /* Both cards wake on WUPA. Pick the one that lost anticollision,
     * using the PN532 cascade tag, then reselect the same plain UID. */
    const uint8_t *u = uids[1];
    unsigned prev = g_xfers;
    n = CMD(a, 300u, "directed SELECT", 0xD4, 0x4A, 1, 0, 0x88, u[0], u[1], u[2], u[3], u[4], u[5], u[6]);
    CHECK(n == 15u && a[2] == 1 && a[7] == 7 && !memcmp(a + 8, u, 7) && g_xfers == prev + 3u,
          "WUPA and two SELECTs reach the requested card");
    CHECK(g_directed.uid_len == 7 && !memcmp(g_directed.uid, u, 7), "record the directed selection");
    n = CMD(a, 100u, "deselect", 0xD4, 0x44, 1);
    CHECK(n == 3u && !a[2], "deselect directed card");
    prev = g_xfers;
    n = CMD(a, 300u, "reselect", 0xD4, 0x54, 1);
    CHECK(n == 3u && !a[2] && g_xfers == prev + 3u, "InSelect uses the saved UID");
    n = CMD(a, 300u, "read selected card", 0xD4, 0x40, 1, 0x30, 0);
    CHECK(n == 19u && !a[2] && !memcmp(a+3,u,3) && !memcmp(a+7,u+3,4), "only the requested card responds");
    n = CMD(a, 300u, "absent UID", 0xD4, 0x4A, 1, 0, 0, 1, 2, 3);
    CHECK(n == 3u && !a[2] && !g_directed.uid_len, "absent UID leaves no selection");
}

/* ================================================================ main */
typedef struct { const char *name; void (*fn)(void); } sc_t;
static const sc_t g_sc[] = {
    { "autopoll", sc_autopoll },
    { "threshold", sc_auto_threshold }, { "threshold_sweeps", sc_threshold_sweeps },
    { "poll_overflow", sc_poll_overflow },
    { "ev1_spacer", sc_ev1_spacer }, { "ev1_contact", sc_ev1_contact },
    { "lites_contact", sc_lites_contact }, { "ultralight", sc_ultralight },
    { "retry_probes", sc_retry_probes }, { "failed_probe", sc_failed_probe },
    { "libnfc", sc_libnfc }, { "abort", sc_abort }, { "mf1", sc_mf1 }, { "lock_i2c", sc_lock_i2c }, { "fixed_uart", sc_fixed },
    { "fixed_i2c", sc_fixed_i2c }, { "strap", sc_strap }, { "spi", sc_spi }, { "diag2", sc_diag },
    { "diag1", sc_diag_never }, { "usb_only", sc_usb_only }, { "baud", sc_baud }, { "park", sc_park }, { "garbage", sc_garbage },
    { "tx_pressure", sc_tx_pressure },
    { "logcut", sc_logcut }, { "spi_strap", sc_spi_strap }, { "isodep", sc_isodep }, { "felica", sc_felica },
    { "iso14b", sc_iso14b }, { "two_cards", sc_two_cards },
};

#ifndef FWTEST_USB
int main(int argc, char **argv)
{
    int fails = 0;
    for (unsigned i = 0; i < sizeof g_sc / sizeof g_sc[0]; i++) {
        if (argc > 1 && strcmp(argv[1], g_sc[i].name) != 0) continue;
        fflush(stdout);
        const pid_t p = fork();
        if (p == 0) {
            g_sc[i].fn();
            printf("  %-10s %d checks, %d failures\n", g_sc[i].name, g_checks, g_fail);
            fflush(stdout);
            _exit(g_fail > 100 ? 100 : g_fail);
        }
        int st = 0;
        (void)waitpid(p, &st, 0);
        if (!WIFEXITED(st)) {
            printf("  %s: crashed (status %d)\n", g_sc[i].name, st);
            fails++;
        } else {
            fails += WEXITSTATUS(st);
        }
    }
    printf("%s (board %s): %d failures\n", __FILE__, UH_BOARD ? "zero" : "pico", fails);
    return fails != 0;
}
#endif /* FWTEST_USB */
