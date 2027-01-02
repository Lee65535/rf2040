// SPDX-License-Identifier: MIT
/* fwtest_i2c_e2e (docs/m3-design.md §11 S3 "done when", §12.3 e2e row; M3-S3): regmap -> dispatcher ->
 * air harness, driven by an I2C bus master through the REAL driver.
 *
 * Linked for real: the I2C slave driver (i2c_slave.c) on the DW_apb_i2c register model (i2c_model.c),
 * rf_core1.c (core1 init binds the driver), the regmap / status slot / mailbox / log (M3_PURE),
 * rf_dispatch.c, the reader exchange job (rf_reader.c + rf_reader_frame.c + rf_arena.c), the MF1 reader
 * executor (rf_mf1_exec.c over mf1_reader / crypto1 / iso14a_pcd), the S2 store stack (rf_store.c,
 * rf_flash.c, rf_flash_park.c with RF_APP_FLASH_PARK = 0, rf_tagstore.c, rf_settings_flash.c) over a
 * 2 MB NOR model. The 14A transport iso14a_reader_xfer (and iso14a_reader_pcd) is the virtual air
 * (air14a.c: Miller / Manchester synthesis through the real decoders) with real PICC models: an NTAG215
 * (ntag21x) and a MIFARE Classic 1K emulator (mf1_emul over mf1_card). Mocked: the carrier / threshold
 * HAL under rf_reader.c (the field is a flag; field on = a field cycle for the PICCs), the other reader
 * transports (no card: NORESP), the personality runtime, the other slices' hooks.
 *
 * Proves:
 *   1. the T2 script over the bus (Mode 0x0100 -> RFConfig 0x0101 -> RFOn 1 -> TxLastBit 7 -> data 0x26
 *      -> poll NFCStatus / RxLen -> read) reaches the NTAG model and returns its ATQA 44 00 (DONE, RxLen
 *      2, BUSY high until then); continued: anticollision 93 20 (UID CL1 + BCC), SELECT with CRC (SAK),
 *      READ 30 00 with CRC (the NTAG's pages 0-3, RxLen 16); field off -> the CRC path answers NORESP;
 *   2. MF1 reader mode (Mode 0x0300, §5.9) with KNOWN keys: activation 26 (ATQA SAK uid_len UID), AUTH A
 *      with the default key, READ, WRITE (the card image changes), value block INCREMENT + TRANSFER
 *      (read back), AUTH B with a set key on another sector (uid4 given explicitly; a wrong uid4 ->
 *      AUTHERR), a field cycle while authenticated then a fresh activation + AUTH (a new session), a wrong key ->
 *      AUTHERR, HALT -> DONE with the card HALTed (two REQAs time out; one frame on the air), both
 *      authenticated (encrypted HALT) and with no AUTH since the activation (plain HLTA), RESTORE +
 *      TRANSFER, a 7-byte UID card (AUTH with the default uid4 = the last four UID bytes), HALT with the
 *      field off -> TIMEOUT, unknown command -> 0x0040, a short command -> 0x4040; both field
 *      sequences (RFOn in Mode 0x0300; RFOn in 0x0100, then Mode 0x0300 keeps the field); field off ->
 *      TIMEOUT;
 *   3. EpWrite over I2C through the S2 store: the 4 KB window written over the bus, TagAddr, EpWrite 1
 *      -> SLOT_PROGRAM -> slot + commit record in the NOR model; BUSY until done, EpWrite reads 0 after;
 *      EpWrite 2 into a cleared window loads it back (read over the bus), EpWrite stays 2.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"
#include "hardware/i2c.h"

#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_board.h"
#include "rf_dispatch.h"
#include "rf_core1.h"
#include "rf_status.h"
#include "rf_mailbox.h"
#include "rf_log.h"
#include "rf_pers.h"
#include "rf_reader.h"
#include "rf_settings.h"
#include "rf_flash.h"
#include "rf_flash_park.h"
#include "rf_store.h"
#include "rf_arena.h"
#include "rf_tagstore.h"
#include "rf_mf1_exec.h"
#include "nfcstatus.h"
#include "regmap.h"
#include "i2c_slave.h"
#include "hal/rf_leds.h"
#include "rf_engine.h"
#include "rf_thresh_search.h"
#include "hal/rf_thresh.h"
#include "hal/rf_carrier.h"
#include "iso14a.h"
#include "iso14a_pcd.h"
#include "iso14a_reader.h"
#include "iso14b_frame.h"
#include "iso14b_reader_rf.h"
#include "felica_pcd.h"
#include "felica_reader_rf.h"
#include "iso15693_reader_rf.h"
#include "ntag21x.h"
#include "mf1_card.h"
#include "mf1_emul.h"
#include "air14a.h"

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------------------------------------------------------- clock / core hooks */
static uint64_t g_now = 1000u;
uint32_t time_us_32(void) { return (uint32_t)g_now; }
uint64_t time_us_64(void) { return g_now; }
void busy_wait_us_32(uint32_t us) { g_now += us; }
bool rf_dispatch_host_alarm_armed(void) { return false; }
void rf_dispatch_host_wfe(void) {}
void rf_core1_host_wfe(void) {}
void rf_core1_host_feed(void) {}
volatile bool rf_core1_host_stop;

/* ---------------------------------------------------------------- flash model (2 MB NOR, no cuts) */
static uint8_t g_fl[RF_FLASH_SIZE_MIN];
uint8_t *rf_flash_host_mem = g_fl;
bool rf_flash_host_masked(void) { return false; }
static unsigned g_fl_outside, g_fl_prims;
void flash_range_erase(uint32_t off, size_t count)
{
    if (!mock_flash_parked) g_fl_outside++;
    g_fl_prims++;
    CHECK(off % FLASH_SECTOR_SIZE == 0u && off + count <= sizeof g_fl, "erase %06x", off);
    memset(g_fl + off, 0xFF, count);
}
void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
    if (!mock_flash_parked) g_fl_outside++;
    g_fl_prims++;
    CHECK(off % FLASH_PAGE_SIZE == 0u && off + count <= sizeof g_fl, "program %06x", off);
    for (size_t i = 0; i < count; i++) g_fl[off + i] &= data[i];
}

/* ---------------------------------------------------------------- RF HAL under rf_reader.c */
static bool g_field;
static unsigned g_field_cycles;
static air14a_t g_air;
void rf_tx_apply(void) {}
void rf_field_on(void)
{
    if (!g_field) { g_field_cycles++; air14a_field_reset(&g_air); }
    g_field = true;
}
void rf_field_off(void) { g_field = false; }
bool rf_field_is_on(void) { return g_field; }
void rf_load_off(void) {}
bool rf_engine_init(void) { return true; }
uint32_t rf_thresh_apply(uint16_t duty) { (void)duty; return 0u; }
uint16_t rf_thresh_cal_reader_peak(void) { return (uint16_t)RF_THRESH_NONE; }
void rf_thresh_apply_async(uint16_t duty) { (void)duty; }
void rf_thresh_set_cancel(bool (*cancel)(void)) { (void)cancel; }
bool rf_thresh_cancelled(void) { return false; }

static unsigned g_air_xfers;
rf_status_t iso14a_reader_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    (void)ctx;
    if (!g_field) {
        rx->nbits = 0u;
        rx->coll_bit = -1;
        return RF_FIELD_OFF;              /* the engine's answer with the carrier off */
    }
    g_air_xfers++;
    g_now += 500u;
    return air14a_xfer(&g_air, tx, rx);
}
static iso14a_pcd_t s_pcd = { iso14a_reader_xfer, (void *)0 };
iso14a_pcd_t *iso14a_reader_pcd(void) { return &s_pcd; }
rf_status_t iso14b_rf_xfer_ex(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                              uint32_t rx_max, uint32_t *rx_len, const iso14b_pcd_tx_t *tx)
{
    (void)ctx; (void)wire; (void)n; (void)wait_nfc; (void)rx; (void)rx_max; (void)tx;
    *rx_len = 0u;
    return g_field ? RF_NORESP : RF_FIELD_OFF;
}
rf_status_t felica_rf_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp, uint32_t max, uint32_t *n)
{
    (void)ctx; (void)rq; (void)resp; (void)max;
    *n = 0u;
    return g_field ? RF_NORESP : RF_FIELD_OFF;
}
rf_status_t iso15693_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                             uint32_t *rx_len)
{
    (void)ctx; (void)wire; (void)n; (void)wait; (void)rx; (void)rx_max;
    *rx_len = 0u;
    return g_field ? RF_NORESP : RF_FIELD_OFF;
}

/* ---------------------------------------------------------------- personality runtime (a flag) */
rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    (void)d; (void)img; (void)len;
    return RF_OK;
}
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc) { (void)acc; g_now += chunk_us / 100u; return RF_OK; }
void rf_pers_stop(void) {}
rf_status_t rf_pers_resume(void) { return RF_OK; }
uint32_t rf_pers_export(uint8_t *img, uint32_t max) { (void)img; (void)max; return 0u; }
rf_pers_kind_t rf_pers_loaded(void) { return RF_PERS_NONE; }
bool rf_pers_running(void) { return false; }
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { (void)cancel; }
void rf_leds_set_speed(uint8_t percent) { (void)percent; }
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
    (void)effect; (void)r; (void)g; (void)b;
}
void rf_leds_selftest_start(void) {}
void rf_leds_brightness(uint8_t level) { (void)level; }
bool rf_leds_step(uint32_t now_us) { (void)now_us; return false; }

/* ---------------------------------------------------------------- hooks of later slices */
/* rf_hook_file_read: the real one (rf_store.c, M3-S5) */
const void *rf_hook_pn532_be(void **ctx) { *ctx = (void *)0; return (const void *)0; }
int32_t rf_hook_sniff_start(const rf_req_t *rq) { (void)rq; return (int32_t)RF_RC_REJECTED; }
void rf_hook_sniff_stop(void) {}
bool rf_hook_sniff_active(void) { return false; }
void rf_hook_sniff_step(uint32_t chunk_us) { (void)chunk_us; }
uint32_t rf_hook_stats_c0(void *dst, uint32_t max) { (void)dst; (void)max; return 0u; }   /* M3-S7c /stats (rf_stats_c0.c in the app) */
void rf_hook_host_init(const void *settings) { (void)settings; }
void rf_hook_host_poll(uint32_t now_us) { (void)now_us; }
bool rf_hook_host_rsp(const rf_rsp_t *rs) { (void)rs; return true; }
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { (void)rs; return true; }   /* M3-S5 (usb_app in the app) */
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n) { (void)b; return n; }
bool rf_hook_log_sink_on(void) { return true; }   /* M3-S4 hook (S3 + S4 merge) */
static unsigned g_host_notes;          /* host_link_i2c_note (M3-S4; S3 + S4 merge): the I2C lock signal */
void host_link_i2c_note(void) { g_host_notes++; }
void rf_hook_usb_init(void) {}
void rf_hook_usb_task(void) {}
bool rf_hook_flash_allowed(uint32_t now_ms) { (void)now_ms; return true; }
bool rf_hook_settings_read(void *out) { (void)out; return false; }

/* ---------------------------------------------------------------- PICC models */
static const uint8_t g_ntag_uid[7] = { 0x04u, 0x51u, 0x22u, 0x7Au, 0x33u, 0x81u, 0x90u };
static ntag21x_t g_ntag;
static mf1_card_t g_card;
static mf1_emul_t g_emul;
static air14a_tag_t *g_mf1_tag;
static const uint8_t g_mf1_uid[4] = { 0xC3u, 0x5Au, 0x10u, 0x7Eu };
/* a double-size (7-byte) UID card (S11 Modes 0x0005 / 0x0007): its first and last four bytes differ */
static const uint8_t g_mf1_uid7[7] = { 0x04u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u };
static const uint8_t g_key_ff[6] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
static const uint8_t g_key2b[6] = { 0x1Au, 0x98u, 0x2Cu, 0x7Eu, 0x45u, 0x9Au };

static void air_with_uid(bool ntag, bool mf1, const uint8_t *mf1_uid, uint8_t mf1_uid_len)
{
    air14a_cfg_t c;
    memset(&c, 0, sizeof c);
    c.edge_phase_nfc = -1.0;
    c.gap_rand_nfc = 3000;
    air14a_init(&g_air, &c);
    iso14a_picc_cfg_t cfg;
    if (ntag) {
        CHECK(ntag21x_init(&g_ntag, NTAG215, g_ntag_uid), "ntag init");
        ntag21x_picc_cfg(&g_ntag, &cfg);
        CHECK(air14a_add_tag(&g_air, &cfg, 20, 0x1000u) != (air14a_tag_t *)0, "ntag in the field");
    }
    if (mf1) {
        CHECK(mf1_card_default(&g_card, MF1_TYPE_1K, mf1_uid, mf1_uid_len), "mf1 card");
        memcpy(g_card.blocks[11] + 10, g_key2b, 6);     /* sector 2: key B set; access 7F 07 88 = data 000,
                                                           trailer 011: key B not readable, so it may
                                                           authenticate (MF1S50 8.7.1) */
        g_card.blocks[11][6] = 0x7Fu;
        g_card.blocks[11][7] = 0x07u;
        g_card.blocks[11][8] = 0x88u;
        for (int i = 0; i < 16; i++) g_card.blocks[4][i] = (uint8_t)(0x40 + i);
        mf1_emul_init(&g_emul, &g_card, 0x1234567u);
        mf1_emul_picc_cfg(&g_emul, &cfg);
        g_mf1_tag = air14a_add_tag(&g_air, &cfg, -15, 0xFFFFF000u);
        CHECK(g_mf1_tag != (air14a_tag_t *)0, "mf1 in the field");
    }
}
static void air_with(bool ntag, bool mf1) { air_with_uid(ntag, mf1, g_mf1_uid, 4u); }
static bool mf1_halted(void) { return g_mf1_tag != (air14a_tag_t *)0 && g_mf1_tag->picc.state == ISO14A_PICC_HALT; }

/* ---------------------------------------------------------------- harness */
static void run(unsigned ms)
{
    for (unsigned i = 0; i < ms; i++) {
        (void)rf_dispatch_iter();
        rf_core1_tick();
        (void)rf_core1_step((uint32_t)g_now);
        g_now += 1000u;
    }
}

static void power_on(void)
{
    rf_board_select(RF_BOARD_PICO, RF_BOARD_SRC_FORCED);
    mi2c_reset(339000000u);
    mi2c_cfg_isr_mode(MI2C_LAZY);
    g_field = false;
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    const rf_settings_t *st = rf_settings_load();
    rf_core1_boot_args.settings = st;
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_hook_core1_park_init();
    rf_core1_init();
    rf_mf1_exec_set_card((const iso14a_card_t *)0);
    for (unsigned i = 0; i < 200u; i++) {
        run(1u);
        rf_status_slot_t sl;
        rf_status_get(&sl);
        if (sl.seq_done[RF_SRC_BOOT] != 0u) break;
    }
    run(3u);
    CHECK(rf_core1_storage_ready(), "storage ready after STORE_BOOT");
}

static unsigned bus_w(uint16_t reg, const uint8_t *d, unsigned n)
{
    mi2c_q_reg_write(reg, d, n);
    return mi2c_run();
}
static void bw16(uint16_t reg, uint16_t v)
{
    const uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    CHECK(bus_w(reg, b, 2u) == 0u, "write %04x", reg);
}
static void bw8(uint16_t reg, uint8_t v) { CHECK(bus_w(reg, &v, 1u) == 0u, "write %04x", reg); }
static void bw(uint16_t reg, const uint8_t *d, unsigned n) { CHECK(bus_w(reg, d, n) == 0u, "write %04x", reg); }
static void br(uint16_t reg, uint8_t *d, unsigned n)
{
    mi2c_q_reg_read(reg, d, n);
    CHECK(mi2c_run() == 0u, "read %04x", reg);
}
static uint16_t br16(uint16_t reg)
{
    uint8_t b[2] = { 0xEEu, 0xEEu };
    br(reg, b, 2u);
    return (uint16_t)(b[0] | (b[1] << 8));
}
static uint8_t br8(uint16_t reg)
{
    uint8_t b = 0xEEu;
    br(reg, &b, 1u);
    return b;
}

/* the host's poll loop: NFCStatus every ms until BUSY drops (bounded); returns NFCStatus, *busy_ms */
static uint16_t poll_done(unsigned max_ms, unsigned *busy_ms)
{
    unsigned ms = 0u;
    uint16_t st = br16(RM_A_NFCSTATUS);
    while ((st & RM_ST_BUSY) && ms < max_ms) {
        run(1u);
        ms++;
        st = br16(RM_A_NFCSTATUS);
    }
    if (busy_ms) *busy_ms = ms;
    return st;
}
static void status_clear(void) { bw16(RM_A_NFCSTATUS, 0u); run(2u); }

/* a data-port exchange: returns NFCStatus, rx[] = RxLen bytes, *rl = RxLen */
static uint16_t xchg(const uint8_t *tx, unsigned n, uint8_t *rx, uint16_t *rl)
{
    status_clear();
    bw(RM_A_DATA, tx, n);
    const uint16_t st = poll_done(500u, (unsigned *)0);
    *rl = br16(RM_A_RXLEN);
    if (*rl != 0u && rx != (uint8_t *)0) br(RM_A_DATA, rx, *rl > 64u ? 64u : *rl);
    return st;
}

/* ================================================================ 1. T2 */
static void test_t2(void)
{
    power_on();
    air_with(true, false);
    /* the T2 script, as amended (§12.1) */
    const unsigned hn0 = g_host_notes;
    bw16(RM_A_MODE, RM_MODE_READER);
    CHECK(g_host_notes == hn0 + 1u, "the first trigger (Mode) is the FR-HOST-1 I2C proof (%u)", g_host_notes - hn0);
    run(3u);
    bw16(RM_A_RFCONFIG, 0x0101u);
    bw8(RM_A_RFON, 1u);
    bw8(RM_A_TXLASTBIT, 7u);
    const unsigned x0 = g_air_xfers;
    bw8(RM_A_DATA, 0x26u);
    CHECK(rf_status_host_pin == 1 && (br16(RM_A_NFCSTATUS) & RM_ST_BUSY), "BUSY right after the data STOP");
    unsigned busy_ms = 0u;
    const uint16_t st = poll_done(200u, &busy_ms);
    CHECK(g_field && g_field_cycles >= 1u, "RFOn turned the carrier on");
    CHECK(g_air_xfers == x0 + 1u, "one exchange reached the air (%u)", g_air_xfers - x0);
    CHECK(st == RM_ST_DONE && busy_ms >= 1u, "NFCStatus DONE after %u ms of BUSY (%04x)", busy_ms, st);
    CHECK(br16(RM_A_RXLEN) == 2u, "RxLen 2");
    uint8_t atqa[2] = { 0, 0 };
    br(RM_A_DATA, atqa, 2u);
    CHECK(atqa[0] == 0x44u && atqa[1] == 0x00u, "the NTAG's ATQA 44 00 from the data port (%02x %02x)", atqa[0], atqa[1]);
    CHECK(g_air.last.tag_status[0] == RF_OK, "the PICC model decoded the REQA");
    /* continued: anticollision CL1 (no CRC, 8-bit bytes), SELECT and READ with CRC */
    bw8(RM_A_TXLASTBIT, 0u);
    uint8_t rx[64];
    uint16_t rl = 0u;
    const uint8_t ac[2] = { 0x93u, 0x20u };
    uint16_t s = xchg(ac, 2u, rx, &rl);
    const uint8_t cl1[4] = { 0x88u, g_ntag_uid[0], g_ntag_uid[1], g_ntag_uid[2] };
    CHECK(s == RM_ST_DONE && rl == 5u && memcmp(rx, cl1, 4) == 0 && rx[4] == (uint8_t)(cl1[0] ^ cl1[1] ^ cl1[2] ^ cl1[3]),
          "anticollision CL1: CT + UID0-2 + BCC (%04x, %u)", s, rl);
    bw16(RM_A_TXCRCEN, 1u);
    bw16(RM_A_RXCRCEN, 1u);
    uint8_t sel[7] = { 0x93u, 0x70u };
    memcpy(sel + 2, rx, 5);
    s = xchg(sel, 7u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 1u && (rx[0] & 0x04u), "SELECT CL1 with CRC: SAK cascade bit (%04x %u %02x)", s, rl,
          rx[0]);
    uint8_t sel2[7] = { 0x95u, 0x70u, g_ntag_uid[3], g_ntag_uid[4], g_ntag_uid[5], g_ntag_uid[6] };
    sel2[6] = (uint8_t)(sel2[2] ^ sel2[3] ^ sel2[4] ^ sel2[5]);
    s = xchg(sel2, 7u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 1u && rx[0] == 0x00u, "SELECT CL2: SAK 00 (%04x %u %02x)", s, rl, rx[0]);
    const uint8_t rd[2] = { 0x30u, 0x00u };
    s = xchg(rd, 2u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 16u && memcmp(rx, g_ntag.pages[0], 16) == 0, "READ 0 with CRC: pages 0-3 (%04x %u)",
          s, rl);
    /* field off: the CRC path answers NORESP (G-5, G-12) */
    bw8(RM_A_RFON, 0u);
    run(3u);
    CHECK(!g_field, "RFOn 0: carrier off");
    s = xchg(rd, 2u, rx, &rl);
    CHECK(s == RM_ST_NORESP && rl == 0u, "field off -> NORESP (%04x)", s);
}

/* ================================================================ 2. MF1 reader mode */
static uint16_t mf1(const uint8_t *tx, unsigned n, uint8_t *rx, uint16_t *rl) { return xchg(tx, n, rx, rl); }

static void test_mf1(void)
{
    power_on();
    air_with(false, true);
    /* sequence 1: Mode 0x0300, RFConfig 0x0101, RFOn 1 */
    bw16(RM_A_MODE, RM_MODE_MF1RD);
    bw16(RM_A_RFCONFIG, 0x0101u);
    bw8(RM_A_RFON, 1u);
    run(5u);
    CHECK(g_field, "RFOn in Mode 0x0300 turns the field on");
    uint8_t rx[64];
    uint16_t rl = 0u;
    uint16_t s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 8u && rx[0] == 0x04u && rx[1] == 0x00u && rx[2] == 0x08u && rx[3] == 4u &&
          memcmp(rx + 4, g_mf1_uid, 4) == 0, "26: DONE, ATQA 04 00, SAK 08, uid_len 4, UID (%04x, %u)", s, rl);
    /* HALT with no AUTH since the activation (review fix): a plain HLTA must reach the air and halt the
     * card; an unhalted card would ignore the first REQA (ACTIVE -> IDLE) and answer the second */
    unsigned xh = g_air_xfers;
    s = mf1((const uint8_t[]){ 0x50u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 0u && g_air_xfers == xh + 1u && mf1_halted(),
          "50 without AUTH: DONE, one HLTA on the air, the card HALTed (%04x, %u xfers, state %d)", s,
          g_air_xfers - xh, g_mf1_tag ? (int)g_mf1_tag->picc.state : -1);
    s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_TIMEOUT && rl == 0u, "REQA after the plain HALT: TIMEOUT (%04x)", s);
    s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_TIMEOUT && rl == 0u, "second REQA after the plain HALT: TIMEOUT (%04x)", s);
    s = mf1((const uint8_t[]){ 0x52u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 8u, "WUPA wakes the halted card (%04x)", s);
    /* AUTH A block 4, default key; READ 4 */
    uint8_t au[8] = { 0x60u, 4u };
    memcpy(au + 2, g_key_ff, 6);
    s = mf1(au, 8u, rx, &rl);
    CHECK(s == RM_ST_AUTHOK && rl == 0u, "60 4 FF..: AUTHOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0x30u, 4u }, 2u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 16u && memcmp(rx, g_card.blocks[4], 16) == 0, "30 4: the block (%04x %u)", s, rl);
    /* WRITE 5 */
    uint8_t wr[18] = { 0xA0u, 5u };
    for (int i = 0; i < 16; i++) wr[2 + i] = (uint8_t)(0xA5u ^ i);
    s = mf1(wr, 18u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK && memcmp(g_card.blocks[5], wr + 2, 16) == 0, "A0 5: WRITEOK, the card image changed (%04x)",
          s);
    /* value block 6: write 100, INCREMENT 23, TRANSFER, READ -> 123 */
    uint8_t vb[18] = { 0xA0u, 6u };
    mf1_value_make(vb + 2, 100, 6u);
    s = mf1(vb, 18u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK, "value block written (%04x)", s);
    s = mf1((const uint8_t[]){ 0xC1u, 6u, 23u, 0u, 0u, 0u }, 6u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK, "C1 6 +23: WRITEOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0xB0u, 6u }, 2u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK, "B0 6: WRITEOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0x30u, 6u }, 2u, rx, &rl);
    int32_t v = 0;
    uint8_t va = 0;
    CHECK(s == RM_ST_DONE && rl == 16u && mf1_value_valid(rx, &v, &va) && v == 123 && va == 6u,
          "value 100 + 23 = %d", (int)v);
    /* DECREMENT with a negative-looking LE operand is sent as given: -(-1) ... use 3 */
    s = mf1((const uint8_t[]){ 0xC0u, 6u, 3u, 0u, 0u, 0u }, 6u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK, "C0 6 -3 (%04x)", s);
    s = mf1((const uint8_t[]){ 0xB0u, 6u }, 2u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK && mf1_value_valid(g_card.blocks[6], &v, &va) && v == 120, "transferred: 120 (%d)", (int)v);
    /* RESTORE 6 + TRANSFER 5 copies the value block (review fix: C2 dispatch) */
    s = mf1((const uint8_t[]){ 0xC2u, 6u, 0u, 0u, 0u, 0u }, 6u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK, "C2 6: WRITEOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0xB0u, 5u }, 2u, rx, &rl);
    CHECK(s == RM_ST_WRITEOK, "B0 5: WRITEOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0x30u, 5u }, 2u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 16u && memcmp(rx, g_card.blocks[6], 16) == 0 && mf1_value_valid(rx, &v, &va) &&
          v == 120, "READ 5 = block 6 after RESTORE 6 + TRANSFER 5 (%04x, %d)", s, (int)v);
    /* a field cycle resets the card while the executor's session is authenticated: the next activation
     * must start a fresh (plain) session, or the AUTH would go out nested (encrypted) and fail */
    bw8(RM_A_RFON, 0u);
    run(3u);
    bw8(RM_A_RFON, 1u);
    run(3u);
    s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 8u, "re-activation after a field cycle (%04x)", s);
    s = mf1(au, 8u, rx, &rl);
    CHECK(s == RM_ST_AUTHOK, "AUTH after the re-activation is a plain (first) auth: AUTHOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0x30u, 4u }, 2u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 16u && memcmp(rx, g_card.blocks[4], 16) == 0, "READ 4 again (%04x)", s);
    /* nested AUTH B on sector 2 with the set key B and an explicit uid4 */
    uint8_t ab[12] = { 0x61u, 8u };
    memcpy(ab + 2, g_key2b, 6);
    memcpy(ab + 8, g_mf1_uid, 4);
    s = mf1(ab, 12u, rx, &rl);
    CHECK(s == RM_ST_AUTHOK, "61 8 keyB uid4: AUTHOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0x30u, 8u }, 2u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 16u && memcmp(rx, g_card.blocks[8], 16) == 0, "READ 8 under key B (%04x)", s);
    /* the explicit uid4 is what the cipher is seeded with: a wrong one fails the (otherwise right) auth */
    uint8_t ab_bad[12];
    memcpy(ab_bad, ab, 12);
    ab_bad[11] ^= 0x01u;
    s = mf1(ab_bad, 12u, rx, &rl);
    CHECK(s == RM_ST_AUTHERR, "61 8 keyB with a wrong uid4: AUTHERR (%04x)", s);
    s = mf1((const uint8_t[]){ 0x52u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE, "WUPA after the failed auth (%04x)", s);
    /* a wrong key: AUTHERR; the session is gone (READ -> no answer / error) */
    uint8_t bad[8] = { 0x60u, 4u, 1, 2, 3, 4, 5, 6 };
    s = mf1(bad, 8u, rx, &rl);
    CHECK(s == RM_ST_AUTHERR, "wrong key: AUTHERR (%04x)", s);
    /* re-activate (WUPA wakes the card in HALT / after the failed auth), AUTH again */
    s = mf1((const uint8_t[]){ 0x52u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 8u, "52: WUPA activation (%04x)", s);
    s = mf1(au, 8u, rx, &rl);
    CHECK(s == RM_ST_AUTHOK, "AUTH again (%04x)", s);
    /* HALT (authenticated: the encrypted HALT) -> DONE; the card is HALTed: two REQAs find nothing (an
     * unhalted ACTIVE card would ignore the first and answer the second), WUPA does */
    xh = g_air_xfers;
    s = mf1((const uint8_t[]){ 0x50u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 0u && g_air_xfers == xh + 1u && mf1_halted(),
          "50: DONE, one HALT on the air, the card HALTed (%04x, %u xfers)", s, g_air_xfers - xh);
    s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_TIMEOUT && rl == 0u, "REQA after HALT: TIMEOUT (%04x)", s);
    s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_TIMEOUT && rl == 0u, "second REQA after HALT: TIMEOUT (%04x)", s);
    s = mf1((const uint8_t[]){ 0x52u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE, "WUPA after HALT: DONE (%04x)", s);
    /* unknown command, short commands */
    s = mf1((const uint8_t[]){ 0x99u, 1u }, 2u, rx, &rl);
    CHECK(s == RM_ST_NOTEXEC, "unknown command: 0x0040 (%04x)", s);
    s = mf1((const uint8_t[]){ 0x60u, 4u, 0xFFu }, 3u, rx, &rl);
    CHECK(s == RM_ST_PARAM, "short AUTH: 0x4040 (%04x)", s);
    s = mf1((const uint8_t[]){ 0xA0u, 4u, 1u }, 3u, rx, &rl);
    CHECK(s == RM_ST_PARAM, "short WRITE: 0x4040 (%04x)", s);
    /* field off -> TIMEOUT */
    bw8(RM_A_RFON, 0u);
    run(3u);
    s = mf1(au, 8u, rx, &rl);
    CHECK(!g_field && s == RM_ST_TIMEOUT, "field off: AUTH -> TIMEOUT (%04x)", s);
    s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_TIMEOUT, "field off: 26 -> TIMEOUT (%04x)", s);
    /* sequence 2: Mode 0x0100, RFConfig 0x0101, RFOn 1, then Mode 0x0300 keeps the field */
    bw16(RM_A_MODE, RM_MODE_READER);
    bw8(RM_A_RFON, 1u);
    run(5u);
    CHECK(g_field, "reader mode field on");
    const unsigned cyc = g_field_cycles;
    bw16(RM_A_MODE, RM_MODE_MF1RD);
    run(5u);
    CHECK(g_field && g_field_cycles == cyc, "Reader -> MF1-reader Mode keeps the field (no cycle)");
    s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 8u, "activation in sequence 2 (%04x)", s);
    s = mf1(au, 8u, rx, &rl);
    CHECK(s == RM_ST_AUTHOK, "AUTH in sequence 2 (%04x)", s);
    /* HALT with the field off (review fix): TIMEOUT, authenticated (encrypted HALT) and not (plain HLTA) */
    bw8(RM_A_RFON, 0u);
    run(3u);
    xh = g_air_xfers;
    s = mf1((const uint8_t[]){ 0x50u }, 1u, rx, &rl);
    CHECK(!g_field && s == RM_ST_TIMEOUT && rl == 0u, "field off: 50 (authenticated) -> TIMEOUT (%04x)", s);
    s = mf1((const uint8_t[]){ 0x50u }, 1u, rx, &rl);
    CHECK(s == RM_ST_TIMEOUT && rl == 0u && g_air_xfers == xh, "field off: 50 (no session) -> TIMEOUT (%04x)", s);
}

/* a 7-byte UID card: the default uid4 is the LAST four UID bytes (the cipher UID of a double-size UID) */
static void test_mf1_uid7(void)
{
    power_on();
    air_with_uid(false, true, g_mf1_uid7, 7u);
    bw16(RM_A_MODE, RM_MODE_MF1RD);
    bw16(RM_A_RFCONFIG, 0x0101u);
    bw8(RM_A_RFON, 1u);
    run(5u);
    uint8_t rx[64];
    uint16_t rl = 0u;
    uint16_t s = mf1((const uint8_t[]){ 0x26u }, 1u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 11u && rx[3] == 7u && memcmp(rx + 4, g_mf1_uid7, 7) == 0,
          "26 (7-byte UID): DONE, uid_len 7, UID (%04x, %u)", s, rl);
    uint8_t au[8] = { 0x60u, 4u };
    memcpy(au + 2, g_key_ff, 6);
    s = mf1(au, 8u, rx, &rl);
    CHECK(s == RM_ST_AUTHOK, "60 4 FF.. with the default uid4 (UID bytes 3-6): AUTHOK (%04x)", s);
    s = mf1((const uint8_t[]){ 0x30u, 4u }, 2u, rx, &rl);
    CHECK(s == RM_ST_DONE && rl == 16u && memcmp(rx, g_card.blocks[4], 16) == 0, "READ 4 (%04x)", s);
    /* the explicit uid4 = the last four bytes is the same seed: AUTHOK; the first four bytes: AUTHERR */
    uint8_t ae[12] = { 0x60u, 4u };
    memcpy(ae + 2, g_key_ff, 6);
    memcpy(ae + 8, g_mf1_uid7 + 3, 4);
    s = mf1(ae, 12u, rx, &rl);
    CHECK(s == RM_ST_AUTHOK, "explicit uid4 = UID[3..6]: AUTHOK (%04x)", s);
    memcpy(ae + 8, g_mf1_uid7, 4);
    s = mf1(ae, 12u, rx, &rl);
    CHECK(s == RM_ST_AUTHERR, "explicit uid4 = UID[0..3]: AUTHERR (%04x)", s);
}

/* ================================================================ 3. EpWrite over I2C */
static void test_epwrite(void)
{
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    static uint8_t img[4096], back[4096];
    uint32_t x = 0x13579BDFu;
    for (unsigned i = 0; i < sizeof img; i++) {
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        img[i] = (uint8_t)x;
    }
    for (unsigned off = 0; off < sizeof img; off += 128u) bw((uint16_t)(RM_WINDOW + off), img + off, 128u);
    br(RM_WINDOW + 0x0F80u, back, 128u);
    CHECK(memcmp(back, img + 0x0F80u, 128) == 0, "window written over the bus");
    bw16(RM_A_TAGADDR, 0x3000u);
    status_clear();
    const unsigned p0 = g_fl_prims;
    bw8(RM_A_EPWRITE, 1u);
    CHECK(rf_status_host_pin == 1, "BUSY at the EpWrite STOP");
    unsigned busy_ms = 0u;
    const uint16_t st = poll_done(2000u, &busy_ms);
    CHECK(st == 0u && busy_ms >= 1u, "EpWrite 1 done after %u ms, NFCStatus unchanged (§5.8 step 4) (%04x)",
          busy_ms, st);
    CHECK(br8(RM_A_EPWRITE) == 0u, "EpWrite reads 0 when BUSY drops");
    CHECK(g_fl_prims > p0 && g_fl_outside == 0u, "flash written inside flash_safe_execute (%u primitives)",
          g_fl_prims - p0);
    CHECK(memcmp(g_fl + RF_FLASH_SLOTS_OFF + 0x3000u, img, sizeof img) == 0, "the slot holds the image");
    rf_slot_state_t ss;
    static uint8_t sl[4096];
    CHECK(rf_slot_load(0x3000u, sl, &ss) == RF_FL_OK && ss == RF_SLOT_OK && memcmp(sl, img, sizeof img) == 0,
          "slot state OK (commit record)");
    /* EpWrite 2 into a cleared window */
    static uint8_t zero[4096];
    for (unsigned off = 0; off < sizeof zero; off += 128u) bw((uint16_t)(RM_WINDOW + off), zero + off, 128u);
    status_clear();
    bw8(RM_A_EPWRITE, 2u);
    const uint16_t st2 = poll_done(500u, (unsigned *)0);
    CHECK(st2 == 0u, "EpWrite 2 done, NFCStatus unchanged (%04x)", st2);
    for (unsigned off = 0; off < sizeof back; off += 128u) br((uint16_t)(RM_WINDOW + off), back + off, 128u);
    CHECK(memcmp(back, img, sizeof img) == 0, "the window reads the slot back over the bus");
    CHECK(br8(RM_A_EPWRITE) == 2u, "EpWrite 2 stays 2");
}

int main(void)
{
    memset(g_fl, 0xFF, sizeof g_fl);
    test_t2();
    test_mf1();
    test_mf1_uid7();
    test_epwrite();
    printf("fwtest_i2c_e2e: %d checks, %d failures (air xfers %u)\n", g_checks, g_fail, g_air_xfers);
    return g_fail != 0;
}
