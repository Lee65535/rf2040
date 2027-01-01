// SPDX-License-Identifier: MIT
/* Host test (docs/m2a-design.md §7): the REAL src/proto/iso14a_reader.c
 * (+ iso14a_pcd, rx_decode, iso14a codec) against a mock rf_engine_reader_xfer that
 *  - validates the descriptor like the real engine (RF_PARAM / FIELD_OFF),
 *  - independently Miller-decodes the action list back to framed bits and
 *    measures the tail (last pause end -> TX end),
 *  - runs real iso14a_picc (+ ntag21x) tags, ORs their Manchester halves,
 *  - places the answer SOF exactly at FDT(n, last bit) after the last pause
 *    END (+ k*128 for delayed non-fixed answers) and synthesises
 *    rf_rx_env words of both load polarities inside the engine's capture window
 *    (enable at 32*floor(delay/32), length 32*ceil(window/32)).
 *
 * Board independence (docs/board-design.md §5): the whole run is repeated
 * for every rf_board_table row (rf_board_select, asserting the row really
 * switched: rf_board.id). The reader binding names no pin (the engine below
 * it owns them, mocked here), so this is a check that its logic does not
 * depend on the board, NOT a test of any board's pin path: identical
 * results on both rows are required. The real reader pin path (carrier,
 * capture, PIO pins) is covered by pio_prog_check / test_board (tables)
 * only; no host test executes the reader HAL.
 *
 * Not in run.sh's generic test_*.c loop: it compiles iso14a_reader.c with
 * the SDK mocks in tests/host/mock (-Imock, -I config) and defines
 * rf_engine_reader_xfer / rf_capture_env_* itself. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14a.h"
#include "iso14a_pcd.h"
#include "iso14a_picc.h"
#include "iso14a_reader.h"
#include "app/rf_arena.h"
#include "ntag21x.h"
#include "rf_engine.h"
#include "rf_ratio.h"
#include "rf_rx_env_defs.h"
#include "hal/rf_capture.h"
#include "synth14a.h"
#include "rf_board.h"
#include "rd_capture.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 40) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define CPF ((uint32_t)RF_SYS_PER_FC)
uint32_t rf_capture_env_count_cycles(void) { return RF_RX_ENV_COUNT_CYCLES; }
uint32_t rf_capture_env_offset_start(void) { return RF_RX_ENV_OFFSET_START; }
uint32_t rf_capture_env_offset_end(void) { return RF_RX_ENV_OFFSET_END; }

/* ---- tags ---- */
#define MAXTAGS 4
static iso14a_picc_t g_picc[MAXTAGS];
static ntag21x_t g_nt[MAXTAGS];
static int g_ntags;
static bool g_field = true;
static rf_status_t g_force_status = RF_OK;
static bool g_chatter;               /* synth chatter -> overflow tests */
static bool g_idle_high;             /* carrier present except during load, or vice versa */
static bool g_bad_kind;              /* corrupt an END */
static bool g_all_collide;           /* both halves present on all data bits */
static uint32_t g_late_steps;       /* non-fixed answers delayed by k*128/fc */
static uint32_t g_xfers, g_answers;
static uint32_t g_seed = 777u;

/* last descriptor seen */
static uint32_t g_last_delay, g_last_window, g_last_rxmax, g_last_tail;
static uint8_t g_last_bits[128];
static uint32_t g_last_nbits;

static bool add_tag(const uint8_t *uid, uint8_t uid_len, bool ntag)
{
    iso14a_picc_cfg_t c;
    memset(&c, 0, sizeof c);
    if (ntag) {
        if (!ntag21x_init(&g_nt[g_ntags], NTAG215, uid)) return false;
        ntag21x_picc_cfg(&g_nt[g_ntags], &c);
    } else {
        memcpy(c.uid, uid, uid_len);
        c.uid_len = uid_len;
        c.atqa[0] = uid_len == 4 ? 0x04 : uid_len == 7 ? 0x44 : 0x84;
        c.atqa[1] = 0x00;
        c.sak = 0x08;
    }
    if (!iso14a_picc_init(&g_picc[g_ntags], &c)) return false;
    g_ntags++;
    return true;
}

/* actions -> per-tick levels -> Miller symbols -> framed bits; tail */
static bool miller_decode(const rf_action_t *a, uint32_t na, uint8_t *bits, uint32_t *nbits, uint32_t *tail)
{
    static uint8_t lv[20000];
    uint32_t nt = 0, last_off = 0;
    for (uint32_t i = 0; i < na; i++)
        for (uint32_t k = 0; k < a[i].ticks; k++) { if (nt >= sizeof lv) return false; lv[nt++] = a[i].level; }
    for (uint32_t i = 0; i < nt; i++) if (!lv[i]) last_off = i;
    *tail = (nt - last_off - 1u) * 32u;
    if (nt % 4u) return false;
    uint32_t ns = nt / 4u;
    if (ns < 4 || lv[0] != 0) return false;   /* SOF = Z */
    memset(bits, 0, 100);
    uint32_t nb = 0;
    for (uint32_t s = 1; s + 2 < ns; s++) {
        const uint8_t *q = &lv[4 * s];
        bool x = q[0] && q[1] && !q[2] && q[3];
        bool z = !q[0] && q[1] && q[2] && q[3];
        bool y = q[0] && q[1] && q[2] && q[3];
        if (!(x || y || z)) return false;
        if (x) bits[nb >> 3] |= (uint8_t)(1u << (nb & 7));
        nb++;
    }
    /* last two symbols: logic 0 (Z or Y) then Y */
    const uint8_t *e1 = &lv[4 * (ns - 1)];
    if (!(e1[0] && e1[1] && e1[2] && e1[3])) return false;
    *nbits = nb;
    return true;
}

/* Quantise each event relative to the previous quantised event, just as
 * the PIO counts time. A clipped capture can end with an open run. */
static void env_word(const rf_xfer_t *x, rf_xfer_result_t *r, uint32_t *t, uint32_t target, bool start)
{
    const uint32_t cc = RF_RX_ENV_COUNT_CYCLES;
    const uint32_t off = start ? RF_RX_ENV_OFFSET_START : RF_RX_ENV_OFFSET_END;
    const uint32_t count = (target - *t - off + cc / 2u) / cc;
    *t += cc * count + off;
    if (*t <= ((x->rx_window_nfc + 31u) / 32u) * 32u * CPF && r->rx_count < x->rx_max) {
        x->rx_buf[r->rx_count++] = (start ? RF_RX_ENV_KIND_START : 0u) | count;
        r->overflow = r->rx_count == x->rx_max;
    }
}

rf_status_t rf_engine_reader_xfer(const rf_xfer_t *x, rf_xfer_result_t *r)
{
    g_xfers++;
    r->rx_count = 0; r->rx_start_nfc = 0; r->overflow = false;
    if (!x || !x->tx || !x->tx_len || x->unit_nfc != 32u) return RF_PARAM;
    CHECK(x->tx_mod == RF_TX_MOD_OOK && x->rx_meter == RF_RX_METER_ENV && x->rx_env_gap_cyc == 3u * CPF,
          "14A OOK, envelope, 3/fc gap");
    uint64_t total = (uint64_t)x->rx_delay_nfc + x->rx_window_nfc;
    for (uint32_t i = 0; i < x->tx_len; i++) {
        if (!x->tx[i].ticks || x->tx[i].level > 1) return RF_PARAM;
        total += (uint64_t)x->tx[i].ticks * 32u;
    }
    if (total > RF_ENGINE_MAX_XFER_NFC) return RF_PARAM;
    if (x->tx[x->tx_len - 1].level != 1) return RF_PARAM;
    if (!g_field) return RF_FIELD_OFF;
    if (g_force_status != RF_OK) return g_force_status;

    uint8_t bits[100];
    uint32_t nbits = 0, tail = 0;
    CHECK(miller_decode(x->tx, x->tx_len, bits, &nbits, &tail), "Miller decode of the action list");
    memcpy(g_last_bits, bits, sizeof bits);
    g_last_nbits = nbits;
    g_last_delay = x->rx_delay_nfc;
    g_last_window = x->rx_window_nfc;
    g_last_rxmax = x->rx_max;
    g_last_tail = tail;
    r->rx_start_nfc = (x->rx_delay_nfc / 32u) * 32u;

    /* tags answer */
    static uint8_t hal[MAXTAGS][2 * (ISO14A_MAX_FRAME_BITS + 2)];
    uint32_t nh[MAXTAGS] = { 0 }, nmax = 0;
    uint32_t fdt_n = 0; bool any = false, fixed = true;
    for (int i = 0; i < g_ntags; i++) {
        iso14a_picc_resp_t resp;
        iso14a_picc_rx(&g_picc[i], bits, nbits, RF_OK, &resp);
        if (!resp.nbits) continue;
        nh[i] = synth14a_halves(resp.bits, resp.nbits, -1, hal[i], sizeof hal[i]);
        if (nh[i] > nmax) nmax = nh[i];
        CHECK(!any || resp.fdt_n == fdt_n, "same n");
        fdt_n = resp.fdt_n; fixed = resp.fixed_n; any = true;
    }
    if (x->rx_max == 0) return RF_OK;
    uint32_t t = 0;
    if (g_idle_high) env_word(x, r, &t, 0u, true);
    if (!any) return RF_OK;
    g_answers++;
    static uint8_t orh[2 * (ISO14A_MAX_FRAME_BITS + 2)];
    memset(orh, 0, sizeof orh);
    for (int i = 0; i < g_ntags; i++)
        for (uint32_t h = 0; h < nh[i]; h++) orh[h] |= hal[i][h];
    if (g_all_collide && nmax >= 4u) memset(orh + 2, 1, nmax - 4u);   /* preserve SOF and EOF */
    bool lb = iso14a_last_bit(bits, nbits);
    uint32_t k = fixed ? 0u : g_late_steps;
    /* SOF first modulated half starts FDT after the last pause END */
    int64_t sof_after_txend = (int64_t)iso14a_fdt_nfc(fdt_n + k, lb) - (int64_t)tail;
    int64_t sof_rel = sof_after_txend - r->rx_start_nfc;
    if (sof_rel < 0) return RF_OK;   /* answer before the capture: lost (only for absurd fdt_n) */
    CHECK(sof_rel >= 128 + 128 * (int64_t)k && sof_rel < 160 + 128 * (int64_t)k, "SOF %lld/fc after capture enable", (long long)sof_rel);
    const uint32_t base = RF_RX_ENV_GAP_BASE_CYCLES, step = RF_RX_ENV_GAP_STEP_CYCLES;
    const uint32_t gap = base + step * ((x->rx_env_gap_cyc - base + step / 2u) / step);
    if (g_chatter) {
        /* Carrier bursts separated by quiet intervals longer than G. */
        for (uint32_t k = 0; k < x->rx_window_nfc && !r->overflow; k += 12u) {
            env_word(x, r, &t, k * CPF + (g_idle_high ? gap : 0u), !g_idle_high);
            env_word(x, r, &t, (k + 6u) * CPF + (g_idle_high ? 0u : gap), g_idle_high);
        }
    } else {
        /* Each load pulse lasts 8/fc. START follows the rise immediately,
         * END follows the fall by G. Vary the pulse phase by +/-0.4/fc. */
        const uint32_t jitter = 2u * CPF / 5u;
        for (uint32_t h = 0; h < nmax; h++) {
            if (!orh[h]) continue;
            for (uint32_t k = 0; k < 4; k++) {
                const uint32_t pulse = ((uint32_t)sof_rel + h * 64u + k * 16u) * CPF
                                     + synth14a_rand(&g_seed) % (2u * jitter + 1u) - jitter;
                env_word(x, r, &t, pulse + (g_idle_high ? gap : 0u), !g_idle_high);
                env_word(x, r, &t, pulse + 8u * CPF + (g_idle_high ? 0u : gap), g_idle_high);
            }
        }
    }
    if (g_bad_kind && r->rx_count >= 2u) x->rx_buf[1] |= RF_RX_ENV_KIND_START;
    rd_cap_note(x, r);   /* M3-S7a decode-bench capture (armed by t_decode_capture only) */
    return RF_OK;
}

static void reset_tags(void) { g_ntags = 0; g_field = true; g_force_status = RF_OK; g_chatter = 0; g_late_steps = 0; }

static void check_timing(const char *what, uint32_t rx_max_bits, uint32_t wait)
{
    bool lb = iso14a_last_bit(g_last_bits, g_last_nbits);
    uint32_t fdt = iso14a_fdt_nfc(9, lb);
    CHECK(g_last_delay == fdt - g_last_tail - 128u, "%s: delay %u, FDT %u tail %u", what, g_last_delay, fdt, g_last_tail);
    uint64_t w = 128u + (uint64_t)wait + ((uint64_t)rx_max_bits + 4u) * 128u;
    if (rx_max_bits == 0) w = 0;
    CHECK(g_last_window == w || (w > g_last_window && g_last_window > 0), "%s: window %u expected %llu", what,
          g_last_window, (unsigned long long)w);
    CHECK(g_last_rxmax == (w ? ISO14A_RD_RX_WORDS : 0u), "%s: rx_max %u", what, g_last_rxmax);
}

/* M3-S7a (docs/m3-design.md §2.2 "binding decode <= 5 ms at ratio 10, measured in S7", §15.15 D-S7a.6): the
 * longest 14A answer the binding takes (FAST_READ 00..0F: 64 data bytes + CRC_A = ISO14A_MAX_FRAME_BYTES) and a
 * full arena of comparator chatter (RF_OVERFLOW before decoding), each called exactly as
 * rf_reader.c xfer_14a calls the binding for the job written with it (TX_CRC | RX_CRC, FWI 4, rx_max 66): the
 * captures tools/m0sim/check_decode.py replays on the ELF (RF_RD_CAPTURE_DIR set). */
static rf_status_t rd14a_job_xfer(const uint8_t *cmd, size_t len, uint8_t fwi, uint16_t rx_max, uint8_t *out,
                                  uint32_t *out_len)
{
    static uint8_t buf[ISO14A_MAX_FRAME_BYTES], txb[(ISO14A_MAX_FRAME_BITS + 7u) / 8u],
        rxb[(ISO14A_MAX_FRAME_BITS + 7u) / 8u + 1u];
    memcpy(buf, cmd, len);
    iso14a_append_crc(buf, len);
    const size_t nb = iso14a_frame_bits(buf, 8u * (len + 2u), true, txb, ISO14A_MAX_FRAME_BITS);
    const uint32_t w = ((uint32_t)fwi + 9u) * 128u, fdt = iso14a_fdt_nfc(ISO14A_PCD_FDT_N, true);
    const uint32_t rxb_n = rx_max < ISO14A_MAX_FRAME_BYTES ? rx_max : ISO14A_MAX_FRAME_BYTES;
    const iso14a_pcd_tx_t tx = { txb, (uint32_t)nb, ISO14A_PCD_FDT_N, w > fdt ? w - fdt : 0u, rxb_n * 9u };
    iso14a_pcd_rx_t rx = { rxb, ISO14A_MAX_FRAME_BITS, 0u, -1 };
    const rf_status_t st = iso14a_reader_xfer(NULL, &tx, &rx);
    *out_len = 0;
    if (st == RF_OK) {
        size_t nbytes = 0, extra = 0;
        const rf_status_t us = iso14a_unframe(rxb, rx.nbits, out, ISO14A_MAX_FRAME_BYTES + 1u, &nbytes, &extra);
        CHECK(us == RF_OK && extra == 0u && iso14a_check_crc(out, nbytes), "decode capture: unframe / CRC");
        *out_len = (uint32_t)nbytes;   /* rf_reader_xfer's rx_len: the CRC included (RX_CRC checks it) */
    }
    return st;
}

static void t_decode_capture(void)
{
    iso14a_pcd_t *p = iso14a_reader_pcd();
    iso14a_card_t card;
    const uint8_t u7[7] = { 0x04, 0xa1, 0xb2, 0xc3, 0xd4, 0xe5, 0xf6 };
    static const uint8_t fr[3] = { 0x3A, 0x00, 0x0F };
    const rd_cap_job_t j = { .proto = 0x01, .flags = 0x03, .fwi = 4, .tx = fr, .tx_len = 3, .rx_max = 66 };
    uint8_t out[ISO14A_MAX_FRAME_BYTES + 1u];
    uint32_t n = 0;
    for (int chat = 0; chat < 2; chat++) {
        reset_tags();
        add_tag(u7, 7, true);
        CHECK(iso14a_pcd_activate(p, true, &card) == RF_OK, "decode capture: activate");
        g_chatter = chat != 0;
        rd_cap_arm();
        const rf_status_t st = rd14a_job_xfer(fr, 3, j.fwi, j.rx_max, out, &n);
        const iso14a_reader_diag_t *d = iso14a_reader_last();
        if (!chat) {
            CHECK(st == RF_OK && n == 66u && d->decode == RF_OK && !d->overflow && !memcmp(out, u7, 3),
                  "decode capture: FAST_READ 64: %s n %u", rf_status_str(st), (unsigned)n);
        } else {
            CHECK(st == RF_OVERFLOW && d->overflow && d->rx_words == ISO14A_RD_RX_WORDS, "decode capture: chatter: %s words %u",
                  rf_status_str(st), (unsigned)d->rx_words);
        }
        printf("  decode capture 14A %s: %u words, %s\n", chat ? "chatter" : "FAST_READ 64", (unsigned)d->rx_words,
               rf_status_str(st));
        CHECK(rd_cap_write(chat ? "14a_chatter" : "14a", &j, (int32_t)st, n, out, n) >= 0, "decode capture written");
        g_chatter = 0;
    }
}

static void run_scenarios(void)
{
    iso14a_pcd_t *p = iso14a_reader_pcd();
    CHECK(p && p->xfer == iso14a_reader_xfer, "pcd instance");
    iso14a_card_t card;
    rf_status_t st;

    /* 1. REQA wrapper, diag */
    reset_tags();
    const uint8_t u4[4] = { 0x12, 0x34, 0x56, 0x78 };
    add_tag(u4, 4, false);
    uint8_t atqa[2] = { 0xff, 0xff };
    st = iso14a_reqa(false, atqa);
    CHECK(st == RF_OK && atqa[0] == 0x04 && atqa[1] == 0x00, "reqa: %s %02x %02x", rf_status_str(st), atqa[0], atqa[1]);
    check_timing("reqa", 18, 0);
    CHECK(g_last_window == 23u * 128u, "reqa: M1 window 2944 (%u)", g_last_window);
    const iso14a_reader_diag_t *d = iso14a_reader_last();
    CHECK(d->nbits == 18 && d->decode == RF_OK && d->xfer == RF_OK, "reqa diag");
    /* The lattice fits the START of the run at the centre of a 16/fc
     * subcarrier slot. Switching pulse polarity shifts that edge by 8/fc. */
    const uint32_t expected_fdt = 1172u - (g_idle_high ? 0u : 8u);
    CHECK(d->fdt_meas_nfc >= expected_fdt - 1u && d->fdt_meas_nfc <= expected_fdt + 1u,
          "reqa diag fdt %u", d->fdt_meas_nfc);
    CHECK(d->rx_words == 19u * 8u + g_idle_high, "ATQA envelope words %u", d->rx_words);
    st = iso14a_reqa(true, NULL);
    CHECK(st == RF_PARAM, "reqa NULL");
    /* REQA to a READY tag: silent (PICC treats it as an error) */
    st = iso14a_reqa(false, atqa);
    CHECK(st == RF_NORESP, "reqa READY -> silent: %s", rf_status_str(st));
    reset_tags(); add_tag(u4, 4, false);
    g_bad_kind = true;
    CHECK(iso14a_reqa(false, atqa) == RF_FRAMEERR, "bad START/END sequence");
    g_bad_kind = false;

    /* 2. 4-byte UID activation */
    reset_tags(); add_tag(u4, 4, false);
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_OK && card.uid_len == 4 && !memcmp(card.uid, u4, 4) && card.sak == 0x08,
          "activate 4: %s len %u sak %02x", rf_status_str(st), card.uid_len, card.sak);
    check_timing("select", 3 * 9, 0);

    /* 3. NTAG215 (7-byte UID): activate, GET_VERSION, READ, WRITE, FAST_READ 64, HLTA */
    reset_tags();
    const uint8_t u7[7] = { 0x04, 0xa1, 0xb2, 0xc3, 0xd4, 0xe5, 0xf6 };
    add_tag(u7, 7, true);
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_OK && card.uid_len == 7 && !memcmp(card.uid, u7, 7) && card.sak == 0x00 &&
          card.atqa[0] == 0x44, "activate ntag: %s", rf_status_str(st));
    uint8_t rx[80]; size_t n = 0; uint8_t nib = 0xff;
    const uint8_t gv[1] = { 0x60 };
    st = iso14a_pcd_transceive(p, gv, 1, true, rx, sizeof rx, &n, true, &nib, 0);
    const uint8_t gv_exp[8] = { 0x00, 0x04, 0x04, 0x02, 0x01, 0x00, 0x11, 0x03 };
    CHECK(st == RF_OK && n == 8 && !memcmp(rx, gv_exp, 8), "GET_VERSION %s n=%zu", rf_status_str(st), n);
    check_timing("get_version", (uint32_t)((sizeof rx + 2) > 66 ? 66 : sizeof rx + 2) * 9u, 0);
    const uint8_t wr[6] = { 0xA2, 0x05, 1, 2, 3, 4 };
    st = iso14a_pcd_transceive(p, wr, 6, true, NULL, 0, &n, false, &nib, 0);
    CHECK(st == RF_OK && n == 0 && nib == 0xA, "WRITE ack: %s nib %x", rf_status_str(st), nib);
    const uint8_t rd[2] = { 0x30, 0x04 };
    st = iso14a_pcd_transceive(p, rd, 2, true, rx, 16, &n, true, &nib, 0);
    CHECK(st == RF_OK && n == 16 && rx[4] == 1 && rx[7] == 4, "READ 4: %s n=%zu", rf_status_str(st), n);
    const uint8_t fr[3] = { 0x3A, 0x00, 0x0F };
    st = iso14a_pcd_transceive(p, fr, 3, true, rx, 64, &n, true, &nib, 0);
    CHECK(st == RF_OK && n == 64 && !memcmp(rx, u7, 3), "FAST_READ 64: %s n=%zu", rf_status_str(st), n);
    check_timing("fast_read", 66 * 9, 0);
    g_all_collide = true;
    st = iso14a_pcd_transceive(p, fr, 3, true, rx, 64, &n, true, &nib, 0);
    CHECK(st == RF_COLLISION && d->nbits == ISO14A_MAX_FRAME_BITS && !d->overflow,
          "full collided frame: %s bits=%u words=%u", rf_status_str(st), d->nbits, d->rx_words);
    g_all_collide = false;
    /* non-fixed answer delayed by 3 bit periods, covered by wait_nfc */
    g_late_steps = 3;
    st = iso14a_pcd_transceive(p, rd, 2, true, rx, 16, &n, true, &nib, 3 * 128);
    CHECK(st == RF_OK && n == 16, "READ late+wait: %s", rf_status_str(st));
    check_timing("late+wait", 18 * 9, 3 * 128);
    g_late_steps = 0;
    st = iso14a_pcd_hlta(p);
    CHECK(st == RF_OK, "HLTA: %s", rf_status_str(st));
    CHECK(g_picc[0].state == ISO14A_PICC_HALT, "tag halted");
    st = iso14a_pcd_activate(p, false, &card);   /* REQA: halted tag silent */
    CHECK(st == RF_NORESP, "REQA after HLTA: %s", rf_status_str(st));
    st = iso14a_pcd_activate(p, true, &card);    /* WUPA wakes it */
    CHECK(st == RF_OK && card.uid_len == 7, "WUPA after HLTA: %s", rf_status_str(st));

    /* 4. 10-byte UID */
    reset_tags();
    const uint8_t u10[10] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x01, 0x02, 0x03 };
    add_tag(u10, 10, false);
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_OK && card.uid_len == 10 && !memcmp(card.uid, u10, 10), "activate 10: %s", rf_status_str(st));

    /* 5. two tags: collision resolution, then the other after HLTA */
    reset_tags();
    const uint8_t ua[4] = { 0x10, 0x20, 0x30, 0x40 }, ub[4] = { 0x10, 0x21, 0x30, 0xC0 };
    add_tag(ua, 4, false); add_tag(ub, 4, false);
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_OK && card.uid_len == 4, "2 tags: %s", rf_status_str(st));
    bool got_b = !memcmp(card.uid, ub, 4);
    CHECK(got_b || !memcmp(card.uid, ua, 4), "2 tags: a known UID");
    CHECK(got_b, "2 tags: the '1 at collided bit' tag (B) first");
    CHECK(iso14a_pcd_hlta(p) == RF_OK, "hlta");
    st = iso14a_pcd_activate(p, false, &card);
    CHECK(st == RF_OK && !memcmp(card.uid, ua, 4), "2 tags: second = A (%s)", rf_status_str(st));

    /* 6. no tag / field off / engine timeout */
    reset_tags();
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_NORESP && card.uid_len == 0, "no tag: %s", rf_status_str(st));
    g_field = false;
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_FIELD_OFF, "field off: %s", rf_status_str(st));
    g_field = true; g_force_status = RF_TIMEOUT;
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_TIMEOUT && iso14a_reader_last()->xfer == RF_TIMEOUT, "timeout: %s", rf_status_str(st));
    g_force_status = RF_OVERFLOW;
    st = iso14a_pcd_activate(p, true, &card);
    CHECK(st == RF_OVERFLOW && iso14a_reader_last()->xfer == RF_OVERFLOW &&
          iso14a_reader_last()->rx_words == 0u, "invalid DMA position: %s", rf_status_str(st));
    g_force_status = RF_OK;

    /* 7. TX only (zero window) */
    reset_tags(); add_tag(u7, 7, true);
    CHECK(iso14a_pcd_activate(p, true, &card) == RF_OK, "activate");
    const uint8_t any[2] = { 0x30, 0x00 };
    st = iso14a_pcd_transceive(p, any, 2, true, NULL, 0, &n, false, NULL, 0);
    CHECK(st == RF_OK && g_last_rxmax == 0 && g_last_window == 0, "tx only: %s rxmax %u", rf_status_str(st), g_last_rxmax);

    /* 8. window cap: huge wait -> capped, still decoded */
    reset_tags(); add_tag(u7, 7, true);
    CHECK(iso14a_pcd_activate(p, true, &card) == RF_OK, "activate");
    st = iso14a_pcd_transceive(p, rd, 2, true, rx, 16, &n, true, &nib, 5000000u);
    CHECK(st == RF_OK && n == 16, "window cap: %s", rf_status_str(st));
    {
        uint64_t tx_nfc = 0;   /* recompute from the last bits: SOF+bits+EOF symbols */
        tx_nfc = (uint64_t)(g_last_nbits + 3u) * 128u;
        CHECK(tx_nfc + g_last_delay + g_last_window == RF_ENGINE_MAX_XFER_NFC,
              "window capped to the engine bound: %llu", (unsigned long long)(tx_nfc + g_last_delay + g_last_window));
    }

    /* 9. capture overflow (chatter: many edges per subcarrier period) */
    reset_tags(); add_tag(u7, 7, true);
    CHECK(iso14a_pcd_activate(p, true, &card) == RF_OK, "activate");
    g_chatter = true;
    st = iso14a_pcd_transceive(p, fr, 3, true, rx, 64, &n, true, &nib, 0);
    CHECK(st == RF_OVERFLOW && iso14a_reader_last()->overflow, "overflow: %s words %u", rf_status_str(st),
          iso14a_reader_last()->rx_words);
    g_chatter = 0;

    /* 10. direct xfer: more bits than rx->max_bits -> RF_OVERFLOW; params */
    reset_tags(); add_tag(u4, 4, false);
    {
        uint8_t b7 = 0x26, rb[2];
        iso14a_pcd_tx_t tx = { &b7, 7, 9, 0, 18 };
        iso14a_pcd_rx_t r = { rb, 8, 99, 5 };
        st = iso14a_reader_xfer(NULL, &tx, &r);
        CHECK(st == RF_OVERFLOW && r.nbits == 0 && r.coll_bit == -1, "short rx buffer: %s", rf_status_str(st));
        CHECK(iso14a_reader_xfer(NULL, NULL, &r) == RF_PARAM, "NULL tx");
        CHECK(iso14a_reader_xfer(NULL, &tx, NULL) == RF_PARAM, "NULL rx");
        tx.nbits = 0;
        CHECK(iso14a_reader_xfer(NULL, &tx, &r) == RF_PARAM, "nbits 0");
        tx.nbits = ISO14A_MAX_FRAME_BITS + 1;
        static uint8_t big[100];
        tx.bits = big;
        CHECK(iso14a_reader_xfer(NULL, &tx, &r) == RF_PARAM, "nbits too big");
        tx.nbits = ISO14A_MAX_FRAME_BITS;   /* largest frame: encodes, fits */
        r.max_bits = 8;
        tx.rx_max_bits = 0;
        CHECK(iso14a_reader_xfer(NULL, &tx, &r) == RF_OK, "largest frame TX-only");
        tx.bits = &b7; tx.nbits = 7; tx.rx_max_bits = 18;
        tx.fdt_n = 5000; r.max_bits = 64;   /* legal: FDT 47 ms, window capped */
        st = iso14a_reader_xfer(NULL, &tx, &r);
        CHECK(st == RF_NORESP && g_last_delay == 5000u * 128u + 20u - g_last_tail - 128u && g_last_window == 23u * 128u, "fdt 5000 legal: %s", rf_status_str(st));
        tx.rx_wait_nfc = 100000u;   /* now the window must be capped */
        st = iso14a_reader_xfer(NULL, &tx, &r);
        CHECK(g_last_delay + g_last_window + 10u * 128u == RF_ENGINE_MAX_XFER_NFC, "capped window %u", g_last_window);
        tx.rx_wait_nfc = 0;
        tx.fdt_n = 5290;   /* FDT + TX beyond the engine bound */
        CHECK(iso14a_reader_xfer(NULL, &tx, &r) == RF_PARAM, "fdt too long");
        tx.fdt_n = (1u << 25) + 9u;   /* n * 128 wraps to a small FDT */
        CHECK(iso14a_reader_xfer(NULL, &tx, &r) == RF_PARAM, "fdt wrap");
        tx.fdt_n = 0xFFFFFFFFu;
        CHECK(iso14a_reader_xfer(NULL, &tx, &r) == RF_PARAM, "fdt overflow");
        tx.fdt_n = 9; r.bits = NULL;
        CHECK(iso14a_reader_xfer(NULL, &tx, &r) == RF_PARAM, "NULL rx bits");
    }

    /* 10b. window shorter than the answer: frame still open at the end of
     * the capture -> RF_FRAMEERR (decoder end_cycle) */
    reset_tags(); add_tag(u4, 4, false);
    {
        uint8_t b7 = 0x26, rb[8];
        iso14a_pcd_tx_t tx = { &b7, 7, 9, 0, 4 };   /* window for 4 bits, ATQA has 18 */
        iso14a_pcd_rx_t r = { rb, 64, 0, -1 };
        st = iso14a_reader_xfer(NULL, &tx, &r);
        CHECK(st == RF_FRAMEERR, "truncated answer: %s", rf_status_str(st));
    }

    /* 11. randomized activations: random UIDs/sizes, 1..3 tags */
    uint32_t seed = 4242u;
    int ok = 0, total = 0;
    for (int it = 0; it < 300; it++) {
        reset_tags();
        int nt = 1 + (int)(synth14a_rand(&seed) % 3u);
        static uint8_t uids[MAXTAGS][10];
        static uint8_t lens[MAXTAGS];
        for (int t = 0; t < nt; t++) {
            uint8_t len = (uint8_t[]){ 4, 7, 10 }[synth14a_rand(&seed) % 3u];
            for (int i = 0; i < len; i++) uids[t][i] = (uint8_t)synth14a_rand(&seed);
            if (uids[t][len - 4] == 0x88) uids[t][len - 4] = 0x89;
            if (len > 4 && uids[t][0] == 0x88) uids[t][0] = 0x87;
            if (len == 10 && uids[t][3] == 0x88) uids[t][3] = 0x89;
            lens[t] = len;
            add_tag(uids[t], len, false);
        }
        /* all tags must be activated one by one */
        int found = 0;
        for (int round = 0; round < nt; round++) {
            st = iso14a_pcd_activate(p, false, &card);
            total++;
            if (st != RF_OK) break;
            int match = -1;
            for (int t = 0; t < nt; t++)
                if (card.uid_len == lens[t] && !memcmp(card.uid, uids[t], lens[t])) match = t;
            if (match < 0) break;
            ok++; found++;
            iso14a_pcd_hlta(p);
        }
        CHECK(found == nt, "random %d: %d of %d tags activated (last %s)", it, found, nt, rf_status_str(st));
    }
    /* 12. arena (§3.5, review fix S1 finding 16): A/B/A -- activate a 7-byte-UID tag, another reader owner
     * claims the arena and scribbles all of it (0x5A), the same activation again: identical card (no reader
     * keeps arena state across calls). Then the refused claim: a session owner (sniff / FILE_PROGRAM) holds the
     * arena -> RF_PARAM, no engine transfer, rf_arena_conflicts() + 1; after the release it works again. */
    {
        static const uint8_t u7[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
        iso14a_card_t c1, c2;
        memset(&c1, 0, sizeof c1);
        memset(&c2, 0, sizeof c2);
        reset_tags(); add_tag(u7, 7, false);
        const rf_status_t s1 = iso14a_pcd_activate(p, false, &c1);
        CHECK(rf_arena_owner() == RF_ARENA_A14, "14A owns the arena after an activation");
        CHECK(rf_arena_claim(RF_ARENA_V15), "another reader takes the arena");
        memset(&rf_arena, 0x5A, sizeof rf_arena);
        reset_tags(); add_tag(u7, 7, false);
        const rf_status_t s2 = iso14a_pcd_activate(p, false, &c2);
        CHECK(s1 == RF_OK && s2 == s1 && c1.uid_len == 7u && memcmp(&c1, &c2, sizeof c1) == 0, "A/B/A: %s / %s",
              rf_status_str(s1), rf_status_str(s2));
        for (int k = 0; k < 2; k++) {
            const rf_arena_owner_t holder = k ? RF_ARENA_FLASH : RF_ARENA_SNIFF;
            CHECK(rf_arena_claim(holder), "session owner %d claims", (int)holder);
            reset_tags(); add_tag(u7, 7, false);
            const uint32_t x0 = g_xfers;
            const uint32_t c0 = rf_arena_conflicts();
            uint8_t atqa[2] = { 0xff, 0xff };
            st = iso14a_reqa(false, atqa);
            CHECK(st == RF_PARAM && g_xfers == x0 && rf_arena_conflicts() == c0 + 1u && rf_arena_owner() == holder,
                  "refused claim (holder %d): %s xfers %u conflicts +%u", (int)holder, rf_status_str(st),
                  (unsigned)(g_xfers - x0), (unsigned)(rf_arena_conflicts() - c0));
            rf_arena_release(holder);
            memset(&c2, 0, sizeof c2);
            reset_tags(); add_tag(u7, 7, false);
            st = iso14a_pcd_activate(p, false, &c2);
            CHECK(st == RF_OK && memcmp(&c1, &c2, sizeof c1) == 0, "after release: %s", rf_status_str(st));
        }
    }

    t_decode_capture();
    printf("random activations: %d/%d\n", ok, total);
    printf("%d xfers, %d answered; %d checks, %d failures\n", g_xfers, g_answers, g_checks, g_fail);
}

int main(void)
{
    int checks[RF_BOARD_COUNT], fails[RF_BOARD_COUNT];
    uint32_t xfers[RF_BOARD_COUNT], answers[RF_BOARD_COUNT];
    int total_fail = 0;
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        printf("== board %s ==\n", rf_board.name);
        if (rf_board.id != (rf_board_id_t)b) {
            printf("FAIL: board %d: rf_board_select left row %d active\n", b, (int)rf_board.id);
            total_fail++;
        }
        g_checks = g_fail = 0;
        g_xfers = g_answers = 0;
        g_seed = 777u;
        g_field = true;
        g_force_status = RF_OK;
        g_chatter = 0;
        g_late_steps = 0;
        g_idle_high = false;
        run_scenarios();
        g_idle_high = true;
        run_scenarios();
        checks[b] = g_checks;
        fails[b] = g_fail;
        xfers[b] = g_xfers;
        answers[b] = g_answers;
        total_fail += g_fail;
    }
    for (int b = 1; b < RF_BOARD_COUNT; b++) {
        if (checks[b] != checks[0] || fails[b] != fails[0] || xfers[b] != xfers[0] || answers[b] != answers[0]) {
            printf("FAIL: board %d: %d checks %d failures %u xfers %u answers; board 0: %d / %d / %u / %u\n", b,
                   checks[b], fails[b], xfers[b], answers[b], checks[0], fails[0], xfers[0], answers[0]);
            total_fail++;
        }
    }
    printf("%d failures over %d boards\n", total_fail, (int)RF_BOARD_COUNT);
    return total_fail != 0;
}
