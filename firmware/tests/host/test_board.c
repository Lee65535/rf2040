// SPDX-License-Identifier: MIT
/* Host test of the board slice (docs/board-design.md §5):
 *
 *  1. src/board/rp2040_gpio_fn.h against an INDEPENDENTLY TYPED copy of the
 *     RP2040 datasheet GPIO function-select table (§2.19.2: F1 SPI, F2 UART,
 *     F3 I2C, F4 PWM for GPIO0..29, the ADC inputs and the IO_BANK0 INTR
 *     layout of §2.19.6). The rows below were typed from the datasheet, not
 *     generated from the macros; never derive one from the other.
 *  2. Both rows of rf_board_table re-checked at run time with that typed
 *     table (not with the macros under test): one GPIO per signal, roles,
 *     instances, slices / channels, ADC input, forbidden pins.
 *  3. Both rows against the board schematic (Rev B6 routed map,
 *     2026-12-11) as literal expected rows (signal table by board NET,
 *     incl. the Zero's swapped CARR_A / CARR_B nets, peripheral column,
 *     spare pins, the shared Zero GP0..8 <-> Pico pins 20..12 pads, the GND
 *     pads that make GP2 and GP7 the board-ID pins, Zero GP3 on the UART_RX
 *     net as a Hi-Z input), plus the explicit numeric Rev B6 map and
 *     the RGB_DIN pad inversion (RF_RGB_PAD_INVERT, Q2 shifter, §3.6).
 *  3b. rf_board_hiz_inputs() (the boot pad plan of rf_board_init): Zero GP3
 *     only, Pico nothing.
 *  3c. rf_carrier_derive() (rf_carrier_init's polarity + ASK word): per
 *     board NET (literal §2.1 GPIOs, typed datasheet channels and PWM output
 *     rule), CARR_A high 0..LEVEL-1 / 0..A-1, CARR_B its complement / low
 *     0..B-1 (differential) or in phase (single-ended), identical on Pico
 *     and Zero, for this build's numbers and every legal ASK pair.
 *  4. rf_board_decide() for every pair of low counts (GP2, GP7) in 0..n
 *     (n = 1..8, the contract's n = RF_BOARD_ID_SAMPLES included) x forced
 *     {-1, PICO, ZERO}, with src, against a reference rule typed here; the
 *     four unanimous / mixed combinations (incl. the open-GP2-joint Zero)
 *     spelled out.
 *  5. rf_board_select(): copies the row, records src, switches fully.
 *
 * Pure: links src/board/rf_board.c + rf_board_derive.c (run.sh PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_board_derive.h"
#include "rp2040_gpio_fn.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ------------------------------------------------------------------ */
/* 1. RP2040 datasheet §2.19.2 function select, F1..F4, typed by hand.  */
/* ------------------------------------------------------------------ */
static const char *const k_fsel[30] = {
    /*  GPIO   F1 SPI       F2 UART       F3 I2C       F4 PWM  */
    /*  0 */ "SPI0 RX  | UART0 TX  | I2C0 SDA | PWM0 A",
    /*  1 */ "SPI0 CSn | UART0 RX  | I2C0 SCL | PWM0 B",
    /*  2 */ "SPI0 SCK | UART0 CTS | I2C1 SDA | PWM1 A",
    /*  3 */ "SPI0 TX  | UART0 RTS | I2C1 SCL | PWM1 B",
    /*  4 */ "SPI0 RX  | UART1 TX  | I2C0 SDA | PWM2 A",
    /*  5 */ "SPI0 CSn | UART1 RX  | I2C0 SCL | PWM2 B",
    /*  6 */ "SPI0 SCK | UART1 CTS | I2C1 SDA | PWM3 A",
    /*  7 */ "SPI0 TX  | UART1 RTS | I2C1 SCL | PWM3 B",
    /*  8 */ "SPI1 RX  | UART1 TX  | I2C0 SDA | PWM4 A",
    /*  9 */ "SPI1 CSn | UART1 RX  | I2C0 SCL | PWM4 B",
    /* 10 */ "SPI1 SCK | UART1 CTS | I2C1 SDA | PWM5 A",
    /* 11 */ "SPI1 TX  | UART1 RTS | I2C1 SCL | PWM5 B",
    /* 12 */ "SPI1 RX  | UART0 TX  | I2C0 SDA | PWM6 A",
    /* 13 */ "SPI1 CSn | UART0 RX  | I2C0 SCL | PWM6 B",
    /* 14 */ "SPI1 SCK | UART0 CTS | I2C1 SDA | PWM7 A",
    /* 15 */ "SPI1 TX  | UART0 RTS | I2C1 SCL | PWM7 B",
    /* 16 */ "SPI0 RX  | UART0 TX  | I2C0 SDA | PWM0 A",
    /* 17 */ "SPI0 CSn | UART0 RX  | I2C0 SCL | PWM0 B",
    /* 18 */ "SPI0 SCK | UART0 CTS | I2C1 SDA | PWM1 A",
    /* 19 */ "SPI0 TX  | UART0 RTS | I2C1 SCL | PWM1 B",
    /* 20 */ "SPI0 RX  | UART1 TX  | I2C0 SDA | PWM2 A",
    /* 21 */ "SPI0 CSn | UART1 RX  | I2C0 SCL | PWM2 B",
    /* 22 */ "SPI0 SCK | UART1 CTS | I2C1 SDA | PWM3 A",
    /* 23 */ "SPI0 TX  | UART1 RTS | I2C1 SCL | PWM3 B",
    /* 24 */ "SPI1 RX  | UART1 TX  | I2C0 SDA | PWM4 A",
    /* 25 */ "SPI1 CSn | UART1 RX  | I2C0 SCL | PWM4 B",
    /* 26 */ "SPI1 SCK | UART1 CTS | I2C1 SDA | PWM5 A",
    /* 27 */ "SPI1 TX  | UART1 RTS | I2C1 SCL | PWM5 B",
    /* 28 */ "SPI1 RX  | UART0 TX  | I2C0 SDA | PWM6 A",
    /* 29 */ "SPI1 CSn | UART0 RX  | I2C0 SCL | PWM6 B",
};
/* ADC inputs (datasheet §4.9): GPIO26..29 = AINSEL 0..3; no other GPIO. */
static const struct { unsigned gpio, ain; } k_adc[] = { { 26, 0 }, { 27, 1 }, { 28, 2 }, { 29, 3 } };
/* IO_BANK0 INTR0..INTR3 (§2.19.6): INTR0 = GPIO0..7, INTR1 = GPIO8..15,
 * INTR2 = GPIO16..23, INTR3 = GPIO24..29; GPIOn's nibble at bit 4*(n%8),
 * LEVEL_LOW bit 0, LEVEL_HIGH bit 1, EDGE_LOW bit 2, EDGE_HIGH bit 3. */
static const struct { unsigned first, last, reg; } k_intr[] = {
    { 0, 7, 0 }, { 8, 15, 1 }, { 16, 23, 2 }, { 24, 29, 3 },
};

typedef struct {
    unsigned spi, uart, i2c, pwm;      /* instance / slice */
    char spi_r[4], uart_r[4], i2c_r[4], pwm_c;
    int adc;                           /* AINSEL or -1 */
} fsel_t;
static fsel_t g_fs[30];

static void parse_fsel(void)
{
    for (unsigned g = 0; g < 30; g++) {
        fsel_t *f = &g_fs[g];
        memset(f, 0, sizeof *f);
        const int n = sscanf(k_fsel[g], "SPI%u %3s | UART%u %3s | I2C%u %3s | PWM%u %c", &f->spi, f->spi_r,
                             &f->uart, f->uart_r, &f->i2c, f->i2c_r, &f->pwm, &f->pwm_c);
        if (n != 8) {
            printf("FATAL: datasheet row %u does not parse (%d fields)\n", g, n);
            exit(EXIT_FAILURE);
        }
        f->adc = -1;
        for (unsigned k = 0; k < sizeof k_adc / sizeof k_adc[0]; k++)
            if (k_adc[k].gpio == g) f->adc = (int)k_adc[k].ain;
    }
}

static bool is(const char *a, const char *b) { return strcmp(a, b) == 0; }

static void check_gpio_fn_macros(void)
{
    CHECK(RP2040_NUM_GPIO == 30u, "RP2040_NUM_GPIO %u", (unsigned)RP2040_NUM_GPIO);
    unsigned roles[4] = { 0 };
    for (unsigned g = 0; g < 30; g++) {
        const fsel_t *f = &g_fs[g];
        /* the typed table itself: plausible values only */
        CHECK(f->spi <= 1 && f->uart <= 1 && f->i2c <= 1 && f->pwm <= 7 && (f->pwm_c == 'A' || f->pwm_c == 'B'),
              "GPIO%u: typed row out of range", g);
        /* F1 SPI */
        CHECK(RP2040_SPI_INDEX(g) == f->spi, "GPIO%u: SPI_INDEX %u, datasheet SPI%u", g, RP2040_SPI_INDEX(g), f->spi);
        const unsigned sr = RP2040_SPI_ROLE(g);
        CHECK((sr == RP2040_SPI_ROLE_RX) == is(f->spi_r, "RX") && (sr == RP2040_SPI_ROLE_CSN) == is(f->spi_r, "CSn") &&
              (sr == RP2040_SPI_ROLE_SCK) == is(f->spi_r, "SCK") && (sr == RP2040_SPI_ROLE_TX) == is(f->spi_r, "TX"),
              "GPIO%u: SPI_ROLE %u, datasheet %s", g, sr, f->spi_r);
        if (is(f->spi_r, "RX")) roles[0]++;
        if (is(f->spi_r, "CSn")) roles[1]++;
        if (is(f->spi_r, "SCK")) roles[2]++;
        if (is(f->spi_r, "TX")) roles[3]++;
        /* F2 UART: TX / RX have role macros; CTS / RTS must be neither */
        CHECK(RP2040_UART_INDEX(g) == f->uart, "GPIO%u: UART_INDEX %u, datasheet UART%u", g, RP2040_UART_INDEX(g),
              f->uart);
        const unsigned ur = RP2040_UART_ROLE(g);
        CHECK((ur == RP2040_UART_ROLE_TX) == is(f->uart_r, "TX") && (ur == RP2040_UART_ROLE_RX) == is(f->uart_r, "RX"),
              "GPIO%u: UART_ROLE %u, datasheet %s", g, ur, f->uart_r);
        CHECK(is(f->uart_r, "TX") || is(f->uart_r, "RX") || is(f->uart_r, "CTS") || is(f->uart_r, "RTS"),
              "GPIO%u: typed UART role %s", g, f->uart_r);
        /* the header's documented code points for CTS / RTS (2 / 3) */
        CHECK(!is(f->uart_r, "CTS") || ur == 2u, "GPIO%u: CTS role code %u", g, ur);
        CHECK(!is(f->uart_r, "RTS") || ur == 3u, "GPIO%u: RTS role code %u", g, ur);
        /* F3 I2C */
        CHECK(RP2040_I2C_INDEX(g) == f->i2c, "GPIO%u: I2C_INDEX %u, datasheet I2C%u", g, RP2040_I2C_INDEX(g), f->i2c);
        const unsigned ir = RP2040_I2C_ROLE(g);
        CHECK((ir == RP2040_I2C_ROLE_SDA) == is(f->i2c_r, "SDA") && (ir == RP2040_I2C_ROLE_SCL) == is(f->i2c_r, "SCL"),
              "GPIO%u: I2C_ROLE %u, datasheet %s", g, ir, f->i2c_r);
        /* F4 PWM */
        CHECK(RP2040_PWM_SLICE(g) == f->pwm, "GPIO%u: PWM_SLICE %u, datasheet PWM%u", g, RP2040_PWM_SLICE(g), f->pwm);
        CHECK(RP2040_PWM_CHAN(g) == (f->pwm_c == 'A' ? 0u : 1u), "GPIO%u: PWM_CHAN %u, datasheet %c", g,
              RP2040_PWM_CHAN(g), f->pwm_c);
        /* ADC */
        CHECK((RP2040_IS_ADC(g) != 0) == (f->adc >= 0), "GPIO%u: IS_ADC %d, datasheet %d", g, (int)RP2040_IS_ADC(g),
              f->adc);
        if (f->adc >= 0)
            CHECK(RP2040_ADC_CH(g) == (unsigned)f->adc, "GPIO%u: ADC_CH %u, datasheet AIN%d", g, RP2040_ADC_CH(g),
                  f->adc);
        /* IO_BANK0 INTR */
        unsigned reg = 99, first = 0;
        for (unsigned k = 0; k < sizeof k_intr / sizeof k_intr[0]; k++)
            if (g >= k_intr[k].first && g <= k_intr[k].last) { reg = k_intr[k].reg; first = k_intr[k].first; }
        CHECK(RP2040_INTR_REG(g) == reg, "GPIO%u: INTR_REG %u, datasheet INTR%u", g, RP2040_INTR_REG(g), reg);
        CHECK(RP2040_INTR_SHIFT(g) == 4u * (g - first), "GPIO%u: INTR_SHIFT %u, datasheet %u", g,
              RP2040_INTR_SHIFT(g), 4u * (g - first));
    }
    CHECK(roles[0] == 8 && roles[1] == 8 && roles[2] == 7 && roles[3] == 7, "SPI role census %u/%u/%u/%u",
          roles[0], roles[1], roles[2], roles[3]);
    /* macro arguments are evaluated as unsigned; the same with a signed / wider argument */
    CHECK(RP2040_PWM_SLICE((int)28) == 6u && RP2040_UART_INDEX(9L) == 1u && RP2040_SPI_ROLE((uint8_t)11) == 3u,
          "macros with non-unsigned arguments");
}

/* ------------------------------------------------------------------ */
/* 2. run-time re-check of both table rows with the typed table.        */
/* ------------------------------------------------------------------ */
#define NSIG 17
static void signals(const rf_board_t *b, unsigned out[NSIG])
{
    const unsigned v[NSIG] = { b->carrier_a, b->carrier_b, b->dac, b->rssi, b->reader_rx, b->tag_rx,
                               b->modulate, b->uart_tx, b->uart_rx, b->i2c_sda, b->i2c_scl, b->spi_mosi,
                               b->spi_cs, b->spi_sck, b->spi_miso, b->busy, b->rgb };
    memcpy(out, v, sizeof v);
}
static uint32_t used_mask(const rf_board_t *b)
{
    unsigned s[NSIG];
    signals(b, s);
    uint32_t m = 0;
    for (unsigned i = 0; i < NSIG; i++) m |= s[i] < 32u ? 1u << s[i] : 0u;
    return m;
}

static void check_row_rules(rf_board_id_t id)
{
    const rf_board_t *b = &rf_board_table[id];
    const char *bn = id == RF_BOARD_PICO ? "PICO" : "ZERO";
    CHECK(b->id == id, "%s: id field %d", bn, (int)b->id);
    CHECK(b->name != NULL && strcmp(b->name, id == RF_BOARD_PICO ? "Pico" : "RP2040-Zero") == 0, "%s: name %s", bn,
          b->name ? b->name : "(null)");
    unsigned s[NSIG];
    signals(b, s);
    for (unsigned i = 0; i < NSIG; i++) {
        CHECK(s[i] < 30u, "%s: signal %u on GPIO%u", bn, i, s[i]);
        for (unsigned j = i + 1; j < NSIG; j++) CHECK(s[i] != s[j], "%s: signals %u/%u share GPIO%u", bn, i, j, s[i]);
        if (s[i] >= 30u) return;
    }
    /* forbidden pins */
    const uint32_t m = used_mask(b);
    CHECK((m & (1u << RF_BOARD_ID_PIN)) == 0u, "%s: GP2 (board ID) used", bn);
    CHECK((m & (1u << RF_BOARD_ID2_PIN)) == 0u, "%s: GP7 (2nd board ID) used", bn);
    if (id == RF_BOARD_PICO) {
        static const unsigned internal[] = { 23, 24, 25, 29 };   /* SMPS PS, VBUS sense, LED, VSYS/3 */
        for (unsigned k = 0; k < 4; k++) CHECK(!(m >> internal[k] & 1u), "PICO: internal GP%u used", internal[k]);
    } else {
        CHECK(!(m >> 7 & 1u), "ZERO: GP7 (shield GND pad) used");
        for (unsigned g = 17; g <= 25; g++) CHECK(!(m >> g & 1u), "ZERO: GP%u has no pad", g);
    }
    /* PWM: carrier = A/B of one slice, DAC on an A channel of another; slices 2, 3 headless */
    const fsel_t *ca = &g_fs[b->carrier_a], *cb = &g_fs[b->carrier_b], *dc = &g_fs[b->dac];
    CHECK(ca->pwm_c == 'A' && cb->pwm_c == 'B' && ca->pwm == cb->pwm, "%s: carrier GPIO%u/%u not A/B of one slice", bn,
          b->carrier_a, b->carrier_b);
    CHECK(b->carrier_slice == ca->pwm, "%s: carrier_slice %u, datasheet PWM%u", bn, b->carrier_slice, ca->pwm);
    CHECK(dc->pwm_c == 'A' && b->dac_chan == 0u && b->dac_slice == dc->pwm, "%s: DAC GPIO%u slice %u chan %u", bn,
          b->dac, b->dac_slice, b->dac_chan);
    CHECK(b->dac_slice != b->carrier_slice, "%s: DAC and carrier share slice %u", bn, b->dac_slice);
    CHECK(b->carrier_slice != RF_METRONOME_SLICE && b->dac_slice != RF_METRONOME_SLICE && b->carrier_slice != 3u &&
          b->dac_slice != 3u && RF_METRONOME_SLICE == 2, "%s: slices 2/3 must stay headless", bn);
    /* ADC */
    CHECK(g_fs[b->rssi].adc >= 0 && b->rssi_adc == (unsigned)g_fs[b->rssi].adc, "%s: RSSI GPIO%u adc %u", bn, b->rssi,
          b->rssi_adc);
    /* UART */
    CHECK(is(g_fs[b->uart_tx].uart_r, "TX") && is(g_fs[b->uart_rx].uart_r, "RX") &&
          g_fs[b->uart_tx].uart == b->uart_index && g_fs[b->uart_rx].uart == b->uart_index && b->uart_index <= 1u,
          "%s: UART TX GPIO%u RX GPIO%u index %u", bn, b->uart_tx, b->uart_rx, b->uart_index);
    /* I2C */
    CHECK(is(g_fs[b->i2c_sda].i2c_r, "SDA") && is(g_fs[b->i2c_scl].i2c_r, "SCL") &&
          g_fs[b->i2c_sda].i2c == b->i2c_index && g_fs[b->i2c_scl].i2c == b->i2c_index && b->i2c_index <= 1u,
          "%s: I2C SDA GPIO%u SCL GPIO%u index %u", bn, b->i2c_sda, b->i2c_scl, b->i2c_index);
    /* SPI slave: MOSI = RX, CS = CSn, SCK = SCK, MISO = TX, one instance */
    CHECK(is(g_fs[b->spi_mosi].spi_r, "RX") && is(g_fs[b->spi_cs].spi_r, "CSn") && is(g_fs[b->spi_sck].spi_r, "SCK") &&
          is(g_fs[b->spi_miso].spi_r, "TX"), "%s: SPI roles GPIO%u/%u/%u/%u", bn, b->spi_mosi, b->spi_cs, b->spi_sck,
          b->spi_miso);
    CHECK(g_fs[b->spi_mosi].spi == b->spi_index && g_fs[b->spi_cs].spi == b->spi_index &&
          g_fs[b->spi_sck].spi == b->spi_index && g_fs[b->spi_miso].spi == b->spi_index && b->spi_index <= 1u,
          "%s: SPI instance %u", bn, b->spi_index);
}

/* rows built from the config macros: every field, so a table edit that
 * bypasses rf2040_pins.h (or its _Static_asserts) shows up here */
static void check_row_macros(void)
{
    const rf_board_t *p = &rf_board_table[RF_BOARD_PICO], *z = &rf_board_table[RF_BOARD_ZERO];
#define EQ(row, field, val) CHECK((unsigned)(row)->field == (unsigned)(val), #row "->" #field " %u, config %u", \
                                  (unsigned)(row)->field, (unsigned)(val))
    EQ(p, carrier_a, RF_PICO_CARRIER_A); EQ(p, carrier_b, RF_PICO_CARRIER_B); EQ(p, dac, RF_PICO_DAC);
    EQ(p, rssi, RF_PICO_RSSI); EQ(p, reader_rx, RF_PICO_READER_RX); EQ(p, tag_rx, RF_PICO_TAG_RX);
    EQ(p, modulate, RF_PICO_MODULATE); EQ(p, uart_tx, RF_PICO_UART_TX); EQ(p, uart_rx, RF_PICO_UART_RX);
    EQ(p, i2c_sda, RF_PICO_I2C_SDA); EQ(p, i2c_scl, RF_PICO_I2C_SCL); EQ(p, spi_mosi, RF_PICO_SPI_MOSI);
    EQ(p, spi_cs, RF_PICO_SPI_CS); EQ(p, spi_sck, RF_PICO_SPI_SCK); EQ(p, spi_miso, RF_PICO_SPI_MISO);
    EQ(p, busy, RF_PICO_BUSY); EQ(p, rgb, RF_PICO_RGB);
    EQ(z, carrier_a, RF_ZERO_CARRIER_A); EQ(z, carrier_b, RF_ZERO_CARRIER_B); EQ(z, dac, RF_ZERO_DAC);
    EQ(z, rssi, RF_ZERO_RSSI); EQ(z, reader_rx, RF_ZERO_READER_RX); EQ(z, tag_rx, RF_ZERO_TAG_RX);
    EQ(z, modulate, RF_ZERO_MODULATE); EQ(z, uart_tx, RF_ZERO_UART_TX); EQ(z, uart_rx, RF_ZERO_UART_RX);
    EQ(z, i2c_sda, RF_ZERO_I2C_SDA); EQ(z, i2c_scl, RF_ZERO_I2C_SCL); EQ(z, spi_mosi, RF_ZERO_SPI_MOSI);
    EQ(z, spi_cs, RF_ZERO_SPI_CS); EQ(z, spi_sck, RF_ZERO_SPI_SCK); EQ(z, spi_miso, RF_ZERO_SPI_MISO);
    EQ(z, busy, RF_ZERO_BUSY); EQ(z, rgb, RF_ZERO_RGB);
#undef EQ
    CHECK(RF_ZERO_GROUNDED_MASK == ((1u << 2) | (1u << 7)), "RF_ZERO_GROUNDED_MASK 0x%x", (unsigned)RF_ZERO_GROUNDED_MASK);
    uint32_t np = 0;
    for (unsigned g = 17; g <= 25; g++) np |= 1u << g;
    CHECK(RF_ZERO_NO_PAD_MASK == np, "RF_ZERO_NO_PAD_MASK 0x%x", (unsigned)RF_ZERO_NO_PAD_MASK);
    CHECK(RF_PICO_INTERNAL_MASK == ((1u << 23) | (1u << 24) | (1u << 25) | (1u << 29)), "RF_PICO_INTERNAL_MASK 0x%x",
          (unsigned)RF_PICO_INTERNAL_MASK);
    CHECK(RF_BOARD_ID_PIN == 2u && RF_BOARD_ID2_PIN == 7u && RF_BOARD_ID_SAMPLES == 8u && RF_BOARD_COUNT == 2,
          "ID pins %u/%u samples %u count %d", (unsigned)RF_BOARD_ID_PIN, (unsigned)RF_BOARD_ID2_PIN,
          (unsigned)RF_BOARD_ID_SAMPLES, (int)RF_BOARD_COUNT);
    CHECK(RF_ZERO_GROUNDED_MASK == ((1u << RF_BOARD_ID_PIN) | (1u << RF_BOARD_ID2_PIN)),
          "the ID pins are the Zero's GND pads");
    CHECK(RF_BOARD_PICO == 0 && RF_BOARD_ZERO == 1, "board ids");
}

/* ------------------------------------------------------------------ */
/* 3. the board schematic (Rev B6 routed, 2026-12-11), literal.  */
/* ------------------------------------------------------------------ */
typedef struct {
    const char *signal;
    unsigned pico[4], zero[4];   /* GPIOs in the row's (net) order; 99 = unused slot */
} hw_row_t;
/* | Signal | Pico GPIO | Zero GPIO | -- by board NET, as hardware.md prints
 * it: "CARR_A / CARR_B | 18 / 19 | 29 / 28 | PWM slice 1 A / B; slice 6
 * B / A (swapped on the Zero)". row_gpios() maps the firmware's channel
 * A/B fields onto the nets per board (k_carr_net_is_chan_b). */
static const hw_row_t k_hw[] = {
    { "CARR_A / CARR_B",            { 18, 19, 99, 99 }, { 29, 28, 99, 99 } },
    { "DAC_PWM",                    { 26, 99, 99, 99 }, { 14, 99, 99, 99 } },
    { "RSSI",                       { 28, 99, 99, 99 }, { 26, 99, 99, 99 } },
    { "UART_TX / UART_RX",          { 12, 13, 99, 99 }, {  4,  9, 99, 99 } },
    { "I2C_SDA / I2C_SCL",          { 10, 27, 99, 99 }, {  6, 15, 99, 99 } },
    { "SPI_MOSI / CS / SCK / MISO", {  4,  1,  6,  3 }, { 12, 13, 10, 11 } },
    { "RX_READER",                  { 14, 99, 99, 99 }, {  1, 99, 99, 99 } },
    { "RX_TAG",                     { 15, 99, 99, 99 }, {  0, 99, 99, 99 } },
    { "MOD",                        {  9, 99, 99, 99 }, {  8, 99, 99, 99 } },
    { "BUSY",                       { 11, 99, 99, 99 }, {  5, 99, 99, 99 } },
    { "RGB_DIN",                    { 20, 99, 99, 99 }, { 27, 99, 99, 99 } },
};
/* Net CARR_A is on PWM channel B (the inverted one) on the Zero only
 * ("slice 6 B / A (swapped on the Zero)"); the firmware keeps carrier_a =
 * channel A, carrier_b = channel B on both boards (rf2040_pins.h). */
static const bool k_carr_net_is_chan_b[2] = { [RF_BOARD_PICO] = false, [RF_BOARD_ZERO] = true };
/* Peripheral (Pico / Zero) column */
static const struct {
    unsigned carrier_slice, dac_slice, dac_chan, adc, uart, i2c, spi;
} k_hw_periph[2] = {
    /* PWM slice 1 | slice 5A | ADC2 | UART0 | I2C1 | SPI0 */
    [RF_BOARD_PICO] = { 1, 5, 0, 2, 0, 1, 0 },
    /* PWM slice 6 | slice 7A | ADC0 | UART1 | I2C1 | SPI1 */
    [RF_BOARD_ZERO] = { 6, 7, 0, 0, 1, 1, 1 },
};
/* "Spare: Pico GP0/5/8/16/17/21/22, Zero none (Pico GP2/GP7 are reserved
 * as board ID)." (hardware.md §2.1, Rev B6) */
static const unsigned k_spare_pico[] = { 0, 5, 8, 16, 17, 21, 22 };
static const unsigned k_id_pico[] = { 2, 7 };   /* reserved, no-connect on the shield */
/* "Zero GP3 (pad 4) is tied to UART_RX: it shares a pad with Pico pin 17,
 * so on a Zero it must stay an input (Hi-Z) and UART1 RX on GP9 does the
 * receiving." -> the Zero's UART_RX net holds two GPIOs. */
static const unsigned k_zero_uart_rx_net[2] = { 9, 3 };   /* receiver, Hi-Z input */
/* Raspberry Pi Pico header pins 12..20 (Pico datasheet pinout), index =
 * pin - 12; -1 = GND. The Zero sits rotated: its GP0..GP8 land on Pico
 * pins 20..12, i.e. Zero GPk shares the pad of Pico pin 20 - k. */
static const int k_pico_pin12_20[9] = { 9, -1, 10, 11, 12, 13, -1, 14, 15 };

static void row_gpios(const rf_board_t *b, unsigned r, unsigned out[4])
{
    unsigned v[4] = { 99, 99, 99, 99 };
    const bool swap = k_carr_net_is_chan_b[b->id == RF_BOARD_ZERO ? RF_BOARD_ZERO : RF_BOARD_PICO];
    switch (r) {
    case 0: v[0] = swap ? b->carrier_b : b->carrier_a; v[1] = swap ? b->carrier_a : b->carrier_b; break;
    case 1: v[0] = b->dac; break;
    case 2: v[0] = b->rssi; break;
    case 3: v[0] = b->uart_tx; v[1] = b->uart_rx; break;
    case 4: v[0] = b->i2c_sda; v[1] = b->i2c_scl; break;
    case 5: v[0] = b->spi_mosi; v[1] = b->spi_cs; v[2] = b->spi_sck; v[3] = b->spi_miso; break;
    case 6: v[0] = b->reader_rx; break;
    case 7: v[0] = b->tag_rx; break;
    case 8: v[0] = b->modulate; break;
    case 9: v[0] = b->busy; break;
    case 10: v[0] = b->rgb; break;
    default: break;
    }
    memcpy(out, v, sizeof v);
}

static void check_hardware_md(void)
{
    const unsigned nrows = sizeof k_hw / sizeof k_hw[0];
    unsigned nsig = 0;
    for (unsigned r = 0; r < nrows; r++)
        for (unsigned k = 0; k < 4; k++) nsig += k_hw[r].pico[k] != 99;
    CHECK(nsig == NSIG, "hardware.md rows name %u signals, rf_board_t has %u", nsig, (unsigned)NSIG);
    for (int id = 0; id < RF_BOARD_COUNT; id++) {
        const rf_board_t *b = &rf_board_table[id];
        const char *bn = id == RF_BOARD_PICO ? "PICO" : "ZERO";
        for (unsigned r = 0; r < nrows; r++) {
            unsigned got[4];
            row_gpios(b, r, got);
            const unsigned *want = id == RF_BOARD_PICO ? k_hw[r].pico : k_hw[r].zero;
            for (unsigned k = 0; k < 4; k++)
                CHECK(got[k] == want[k], "%s %s [%u]: table GPIO%u, hardware.md GPIO%u", bn, k_hw[r].signal, k, got[k],
                      want[k]);
        }
        const uint32_t m = used_mask(b);
        if (id == RF_BOARD_PICO)
            for (unsigned k = 0; k < sizeof k_spare_pico / sizeof *k_spare_pico; k++)
                CHECK(!(m >> k_spare_pico[k] & 1u), "%s: spare GP%u used", bn, k_spare_pico[k]);
        CHECK(b->carrier_slice == k_hw_periph[id].carrier_slice && b->dac_slice == k_hw_periph[id].dac_slice &&
              b->dac_chan == k_hw_periph[id].dac_chan && b->rssi_adc == k_hw_periph[id].adc &&
              b->uart_index == k_hw_periph[id].uart && b->i2c_index == k_hw_periph[id].i2c &&
              b->spi_index == k_hw_periph[id].spi,
              "%s: peripheral column (slice %u/%u%c adc %u uart%u i2c%u spi%u)", bn, b->carrier_slice, b->dac_slice,
              'A' + b->dac_chan, b->rssi_adc, b->uart_index, b->i2c_index, b->spi_index);
    }
    /* Pico: the 17 signals + the 7 spares + the 2 ID pins + GP23/24/25/29 are
     * all 30 GPIOs, pairwise disjoint */
    uint32_t all = used_mask(&rf_board_table[RF_BOARD_PICO]) | RF_PICO_INTERNAL_MASK;
    unsigned npart = 17u + 4u;
    for (unsigned k = 0; k < sizeof k_spare_pico / sizeof *k_spare_pico; k++, npart++) all |= 1u << k_spare_pico[k];
    for (unsigned k = 0; k < sizeof k_id_pico / sizeof *k_id_pico; k++, npart++) all |= 1u << k_id_pico[k];
    CHECK(all == 0x3FFFFFFFu && npart == 30u && __builtin_popcount(all) == 30,
          "PICO: signals + spares + ID + internal = 0x%08x (%u), not a partition of all 30 GPIOs", (unsigned)all,
          npart);
    /* Zero: the 17 signals, GP3 (UART_RX Hi-Z input), the GND pads 2/7, the
     * no-pad 17..25 are disjoint; with GP16 (the Zero's own WS2812, no shield
     * pad) they are all 30 GPIOs: no Zero spare is left */
    CHECK(rf_board_table[RF_BOARD_PICO].status_rgb == 255u &&
          rf_board_table[RF_BOARD_ZERO].status_rgb == 16u, "on-module status LED must be Zero GP16 only");
    const uint32_t zm = used_mask(&rf_board_table[RF_BOARD_ZERO]);
    CHECK((zm & ((1u << 3) | RF_ZERO_GROUNDED_MASK | RF_ZERO_NO_PAD_MASK)) == 0u, "ZERO: overlap 0x%08x", (unsigned)zm);
    {
        const uint32_t zall = zm | (1u << 3) | RF_ZERO_GROUNDED_MASK | RF_ZERO_NO_PAD_MASK | (1u << 16);
        CHECK(zall == 0x3FFFFFFFu && __builtin_popcount(zm) + 1 + 2 + 9 + 1 == 30,
              "ZERO: signals + GP3 + GND pads + no-pad + GP16 = 0x%08x, not all 30 GPIOs", (unsigned)zall);
    }

    /* board ID: "Pico pins 13 and 18 are GND; they sit on Zero GP7/GP2" */
    CHECK(k_pico_pin12_20[13 - 12] < 0 && k_pico_pin12_20[18 - 12] < 0 && 20 - RF_BOARD_ID2_PIN == 13 &&
              20 - RF_BOARD_ID_PIN == 18,
          "board-ID GND pads");
    /* "Pico GP2/GP7 are reserved as board ID" (no-connect on the shield, never
     * a spare): exactly the firmware's two ID pins, unused by both tables */
    {
        bool sp = false;
        for (unsigned k = 0; k < sizeof k_spare_pico / sizeof *k_spare_pico; k++)
            sp |= k_spare_pico[k] == RF_BOARD_ID_PIN || k_spare_pico[k] == RF_BOARD_ID2_PIN;
        CHECK(!sp && k_id_pico[0] == RF_BOARD_ID_PIN && k_id_pico[1] == RF_BOARD_ID2_PIN &&
                  !(used_mask(&rf_board_table[RF_BOARD_PICO]) & ((1u << RF_BOARD_ID_PIN) | (1u << RF_BOARD_ID2_PIN))),
              "Pico GP2 / GP7 must be the reserved board-ID pins, not spares or signals");
    }
    /* shared pads: Zero GP0..8 <-> Pico pin 20 - k: same signal on both boards */
    const rf_board_t *p = &rf_board_table[RF_BOARD_PICO], *z = &rf_board_table[RF_BOARD_ZERO];
    unsigned ps[NSIG], zs[NSIG], nshared = 0;
    signals(p, ps);
    signals(z, zs);
    for (unsigned i = 0; i < NSIG; i++) {
        if (zs[i] <= 8u) {   /* Zero signal on a shared pad -> Pico GPIO of that pad */
            const int pg = k_pico_pin12_20[(20u - zs[i]) - 12u];
            CHECK(pg >= 0 && (unsigned)pg == ps[i], "signal %u: Zero GP%u on Pico pin %u (GPIO%d), Pico table GPIO%u", i,
                  zs[i], 20u - zs[i], pg, ps[i]);
            nshared++;
        }
        if (ps[i] >= 9u && ps[i] <= 15u && ps[i] != p->uart_rx) {   /* Pico signal on a shared pad -> Zero GPIO
                                                                       * (UART_RX: Zero GP3 Hi-Z, below) */
            unsigned pin = 0;
            for (unsigned k = 0; k < 9; k++)
                if (k_pico_pin12_20[k] == (int)ps[i]) pin = 12u + k;
            CHECK(pin != 0 && zs[i] == 20u - pin, "signal %u: Pico GP%u (pin %u) shares Zero GP%u, Zero table GPIO%u", i,
                  ps[i], pin, 20u - pin, zs[i]);
        }
    }
    CHECK(nshared == 6u, "shared-pad signals %u (TAG_RX, READER_RX, UART_TX, BUSY, I2C_SDA, MOD)", nshared);
    /* the seventh shared pad: Zero GP3 <-> Pico pin 17 = Pico GP13 = UART_RX
     * (the loop above skipped it: Pico GP13 is UART_RX, the Zero's UART_RX
     * signal is GP9) */
    CHECK(k_pico_pin12_20[17 - 12] == 13 && 20u - 17u == 3u && p->uart_rx == 13u,
          "Zero GP3 shares Pico pin 17 = GP13 = UART_RX (Pico table GPIO%u)", p->uart_rx);
    CHECK(z->uart_rx == k_zero_uart_rx_net[0] && z->uart_rx != k_zero_uart_rx_net[1],
          "Zero UART_RX: GP%u receives, not GP%u (table GPIO%u)", k_zero_uart_rx_net[0], k_zero_uart_rx_net[1],
          z->uart_rx);
    CHECK(!(zm >> k_zero_uart_rx_net[1] & 1u), "Zero GP3 must not carry a signal");
    /* every Zero shared pad GP0..8 is a signal, a GND pad or the UART_RX Hi-Z input */
    for (unsigned k = 0; k <= 8u; k++) {
        const bool sig = (zm >> k) & 1u, gnd = (RF_ZERO_GROUNDED_MASK >> k) & 1u,
                   hiz = (RF_ZERO_SHARED_INPUT_MASK >> k) & 1u;
        CHECK((unsigned)sig + (unsigned)gnd + (unsigned)hiz == 1u, "Zero GP%u (Pico pin %u): sig %d gnd %d hiz %d", k,
              20u - k, sig, gnd, hiz);
        CHECK(!hiz || k_pico_pin12_20[(20u - k) - 12u] == (int)p->uart_rx, "Zero Hi-Z GP%u not on the UART_RX pad", k);
    }
}

/* ------------------------------------------------------------------ */
/* 3a. the Rev B6 numeric map, spelled out (a wrong table fails here    */
/*     even if hardware.md rows above were mistyped the same way).      */
/* ------------------------------------------------------------------ */
static void check_rev_b6_numbers(void)
{
    const rf_board_t *p = &rf_board_table[RF_BOARD_PICO], *z = &rf_board_table[RF_BOARD_ZERO];
    /* Pico: CARR_A/B 18/19 (slice 1 A/B), DAC 26 (slice 5A), RSSI 28 (ADC2),
     * UART0 12/13, I2C1 10/27, SPI0 RX/CSn/SCK/TX 4/1/6/3, READER_RX 14,
     * TAG_RX 15, MOD 9, BUSY 11, RGB 20 */
    CHECK(p->carrier_a == 18 && p->carrier_b == 19 && p->carrier_slice == 1, "Pico carrier %u/%u slice %u",
          p->carrier_a, p->carrier_b, p->carrier_slice);
    CHECK(p->dac == 26 && p->dac_slice == 5 && p->dac_chan == 0, "Pico DAC %u slice %u%c", p->dac, p->dac_slice,
          'A' + p->dac_chan);
    CHECK(p->rssi == 28 && p->rssi_adc == 2, "Pico RSSI %u ADC%u", p->rssi, p->rssi_adc);
    CHECK(p->uart_tx == 12 && p->uart_rx == 13 && p->uart_index == 0, "Pico UART%u %u/%u", p->uart_index,
          p->uart_tx, p->uart_rx);
    CHECK(p->i2c_sda == 10 && p->i2c_scl == 27 && p->i2c_index == 1, "Pico I2C%u %u/%u", p->i2c_index, p->i2c_sda,
          p->i2c_scl);
    CHECK(p->spi_mosi == 4 && p->spi_cs == 1 && p->spi_sck == 6 && p->spi_miso == 3 && p->spi_index == 0,
          "Pico SPI%u %u/%u/%u/%u", p->spi_index, p->spi_mosi, p->spi_cs, p->spi_sck, p->spi_miso);
    CHECK(p->reader_rx == 14 && p->tag_rx == 15 && p->modulate == 9 && p->busy == 11 && p->rgb == 20,
          "Pico RX %u/%u MOD %u BUSY %u RGB %u", p->reader_rx, p->tag_rx, p->modulate, p->busy, p->rgb);
    /* Zero: unchanged GPIOs (firmware carrier_a = channel A = GP28 = net CARR_B) */
    CHECK(z->carrier_a == 28 && z->carrier_b == 29 && z->carrier_slice == 6, "Zero carrier %u/%u slice %u",
          z->carrier_a, z->carrier_b, z->carrier_slice);
    CHECK(z->dac == 14 && z->dac_slice == 7 && z->dac_chan == 0 && z->rssi == 26 && z->rssi_adc == 0,
          "Zero DAC %u / RSSI %u", z->dac, z->rssi);
    CHECK(z->uart_tx == 4 && z->uart_rx == 9 && z->uart_index == 1 && z->i2c_sda == 6 && z->i2c_scl == 15 &&
              z->i2c_index == 1, "Zero UART / I2C");
    CHECK(z->spi_mosi == 12 && z->spi_cs == 13 && z->spi_sck == 10 && z->spi_miso == 11 && z->spi_index == 1,
          "Zero SPI");
    CHECK(z->reader_rx == 1 && z->tag_rx == 0 && z->modulate == 8 && z->busy == 5 && z->rgb == 27,
          "Zero RX / MOD / BUSY / RGB");
    /* the masks */
    CHECK(RF_ZERO_SHARED_INPUT_MASK == (1u << 3) && RF_PICO_SHARED_INPUT_MASK == 0u, "shared-input masks 0x%x / 0x%x",
          (unsigned)RF_ZERO_SHARED_INPUT_MASK, (unsigned)RF_PICO_SHARED_INPUT_MASK);
    /* RGB_DIN drives Q2 2N7002 + R21 to Z5V, an inverting shifter on the
     * shield (both boards): the pad output is inverted (hardware.md §3.6 Rev
     * B6; leds.c sets OUTOVER INVERT from this, m0sim checks the register). */
    CHECK(RF_RGB_PAD_INVERT == 1, "RF_RGB_PAD_INVERT %d, want 1 (Rev B6 Q2 inverting shifter)", (int)RF_RGB_PAD_INVERT);
    /* the firmware's channel convention on both boards: A even (channel A), B = A + 1 (channel B) */
    for (int id = 0; id < RF_BOARD_COUNT; id++) {
        const rf_board_t *b = &rf_board_table[id];
        CHECK(g_fs[b->carrier_a].pwm_c == 'A' && g_fs[b->carrier_b].pwm_c == 'B', "%s: carrier_a must be channel A",
              b->name);
    }
}

/* ------------------------------------------------------------------ */
/* 3b. boot pad plan: rf_board_hiz_inputs (rf_board_init step 6).       */
/* ------------------------------------------------------------------ */
static void check_hiz_inputs(void)
{
    /* the Zero row: exactly GP3, which is no signal, no ID pin and on a pad */
    for (int from = 0; from < RF_BOARD_COUNT; from++) {
        rf_board_select((rf_board_id_t)from, RF_BOARD_SRC_DETECTED);
        rf_board_select(RF_BOARD_ZERO, RF_BOARD_SRC_DETECTED);
        CHECK(rf_board_hiz_inputs(&rf_board) == (1u << 3), "ZERO (from %d): hiz 0x%x, want GP3 only", from,
              (unsigned)rf_board_hiz_inputs(&rf_board));
        rf_board_select(RF_BOARD_PICO, RF_BOARD_SRC_DETECTED);
        CHECK(rf_board_hiz_inputs(&rf_board) == 0u, "PICO (from %d): hiz 0x%x, want none", from,
              (unsigned)rf_board_hiz_inputs(&rf_board));
    }
    CHECK(rf_board_hiz_inputs(&rf_board_table[RF_BOARD_ZERO]) == RF_ZERO_SHARED_INPUT_MASK &&
              rf_board_hiz_inputs(&rf_board_table[RF_BOARD_PICO]) == RF_PICO_SHARED_INPUT_MASK,
          "hiz follows the config masks");
    CHECK(rf_board_hiz_inputs(NULL) == 0u, "hiz(NULL)");
    {
        rf_board_t bad = rf_board_table[RF_BOARD_ZERO];
        bad.id = (rf_board_id_t)7;
        CHECK(rf_board_hiz_inputs(&bad) == 0u, "hiz(unknown id)");
    }
    for (int id = 0; id < RF_BOARD_COUNT; id++) {
        const rf_board_t *b = &rf_board_table[id];
        const uint32_t h = rf_board_hiz_inputs(b);
        CHECK((h & used_mask(b)) == 0u && (h & ((1u << RF_BOARD_ID_PIN) | (1u << RF_BOARD_ID2_PIN))) == 0u &&
                  (h >> 30) == 0u, "%s: hiz 0x%x overlaps a signal / ID pin", b->name, (unsigned)h);
        /* never one of the host-detect pins (those get pulls) */
        unsigned hp[RF_HOST_PIN_COUNT];
        rf_host_pins(b, hp);
        for (unsigned i = 0; i < RF_HOST_PIN_COUNT; i++) CHECK(!(h >> hp[i] & 1u), "%s: hiz on host pin GP%u", b->name, hp[i]);
    }
    /* the hardware side, typed: on a Zero the UART_RX net is GP9 + GP3; the
     * firmware pulls only GP9 (host detection), GP3 must be pull-less */
    CHECK(rf_board_hiz_inputs(&rf_board_table[RF_BOARD_ZERO]) == (1u << k_zero_uart_rx_net[1]),
          "Zero UART_RX net: GP%u must be the Hi-Z input", k_zero_uart_rx_net[1]);
}

/* ------------------------------------------------------------------ */
/* 3c. carrier drive per board NET: rf_carrier_derive (Rev B6 swap).    */
/* ------------------------------------------------------------------ */
/* RP2040 datasheet §4.5.2/§4.5.3, typed: a channel's output is high while
 * CTR < CC (CC of channel A in CHn_CC[15:0], B in [31:16]), then XORed with
 * its INV bit (CHn_CSR bit 2 A_INV, bit 3 B_INV). */
#define DS_CSR_A_INV 0x4u
#define DS_CSR_B_INV 0x8u
static int ds_pwm_out(uint32_t cc_word, uint32_t csr, unsigned chan, unsigned ctr)
{
    const uint32_t cc = chan ? (cc_word >> 16) : (cc_word & 0xFFFFu);
    const bool inv = (csr & (chan ? DS_CSR_B_INV : DS_CSR_A_INV)) != 0u;
    return (int)((ctr < cc) != inv);
}

/* Net level per counter value on board `id` (literal hardware.md §2.1 net
 * GPIOs, channel from the typed datasheet table): out[net][ctr], net 0 =
 * CARR_A, 1 = CARR_B. */
static void net_wave(rf_board_id_t id, const rf_carrier_cfg_t *c, bool ask, int out[2][RF_SYS_PER_FC])
{
    const unsigned *pins = id == RF_BOARD_ZERO ? k_hw[0].zero : k_hw[0].pico;   /* CARR_A, CARR_B */
    for (unsigned n = 0; n < 2; n++) {
        const unsigned chan = g_fs[pins[n]].pwm_c == 'B' ? 1u : 0u;
        for (unsigned k = 0; k < RF_SYS_PER_FC; k++)
            out[n][k] = ds_pwm_out(ask ? c->cc_ask : c->cc_nominal, c->csr_inv, chan, k);
    }
}

/* One (differential, level, A, B) setting on both boards: each net's
 * per-count waveform must be the intended one, the same on Pico and Zero,
 * in both carrier states. Returns the number of failed checks. */
static int check_carrier_setting(bool diff, unsigned level, unsigned a, unsigned b, bool verbose)
{
    const int f0 = g_fail;
    int w[RF_BOARD_COUNT][2][2][RF_SYS_PER_FC];   /* [board][ask][net][ctr] */
    for (int id = 0; id < RF_BOARD_COUNT; id++) {
        rf_board_select((rf_board_id_t)id, RF_BOARD_SRC_DETECTED);
        rf_carrier_cfg_t c;
        CHECK(rf_carrier_derive(&rf_board, diff, level, a, b, &c), "%s: derive(%d, %u, %u, %u) false",
              rf_board.name, (int)diff, level, a, b);
        for (int ask = 0; ask < 2; ask++) net_wave((rf_board_id_t)id, &c, ask != 0, w[id][ask]);
        for (unsigned k = 0; k < RF_SYS_PER_FC; k++) {
            /* nominal: CARR_A high 0..level-1; CARR_B its complement (diff) or in phase */
            CHECK(w[id][0][0][k] == (k < level), "%s diff %d: nominal CARR_A ctr %u = %d", rf_board.name, (int)diff,
                  k, w[id][0][0][k]);
            CHECK(w[id][0][1][k] == (diff ? (k >= level) : (k < level)), "%s diff %d: nominal CARR_B ctr %u = %d",
                  rf_board.name, (int)diff, k, w[id][0][1][k]);
            /* ASK: CARR_A high 0..A-1; CARR_B low 0..B-1 (diff) or high 0..B-1 */
            CHECK(w[id][1][0][k] == (k < a), "%s diff %d A %u B %u: ASK CARR_A ctr %u = %d", rf_board.name,
                  (int)diff, a, b, k, w[id][1][0][k]);
            CHECK(w[id][1][1][k] == (diff ? (k >= b) : (k < b)), "%s diff %d A %u B %u: ASK CARR_B ctr %u = %d",
                  rf_board.name, (int)diff, a, b, k, w[id][1][1][k]);
        }
        if (verbose) {
            printf("  %-11s %s: CSR inv 0x%x, CC nominal 0x%08x, ASK 0x%08x\n", rf_board.name,
                   diff ? "differential" : "single-ended", (unsigned)c.csr_inv, (unsigned)c.cc_nominal,
                   (unsigned)c.cc_ask);
        }
    }
    CHECK(memcmp(w[RF_BOARD_PICO], w[RF_BOARD_ZERO], sizeof w[0]) == 0,
          "diff %d A %u B %u: per-net waveforms differ between Pico and Zero", (int)diff, a, b);
    return g_fail - f0;
}

static void check_carrier_drive(void)
{
    /* the data: channel of net CARR_A per row (hardware.md §2.1, typed above) */
    for (int id = 0; id < RF_BOARD_COUNT; id++) {
        const rf_board_t *b = &rf_board_table[id];
        const unsigned *pins = id == RF_BOARD_ZERO ? k_hw[0].zero : k_hw[0].pico;
        CHECK(b->carrier_net_a_chan == (k_carr_net_is_chan_b[id] ? 1u : 0u) &&
                  b->carrier_net_a_chan == (g_fs[pins[0]].pwm_c == 'B' ? 1u : 0u) &&
                  (b->carrier_net_a_chan ? b->carrier_b : b->carrier_a) == pins[0] &&
                  (b->carrier_net_a_chan ? b->carrier_a : b->carrier_b) == pins[1],
              "%s: carrier_net_a_chan %u, net CARR_A must be GP%u", b->name, b->carrier_net_a_chan, pins[0]);
    }
    CHECK(rf_board_table[RF_BOARD_PICO].carrier_net_a_chan == 0u &&
              rf_board_table[RF_BOARD_ZERO].carrier_net_a_chan == 1u,
          "net CARR_A: Pico channel A, Zero channel B (Rev B6)");
    CHECK(RF_PWM_CSR_A_INV == DS_CSR_A_INV && RF_PWM_CSR_B_INV == DS_CSR_B_INV, "CSR INV bits");

    /* this build's numbers (ratio RF_SYS_PER_FC), both drive topologies */
    printf("carrier drive r%d (LEVEL %u, ASK A %u B %u):\n", RF_SYS_PER_FC, (unsigned)RF_CARRIER_LEVEL,
           (unsigned)RF_CARRIER_ASK_CC_A, (unsigned)RF_CARRIER_ASK_CC_B);
    check_carrier_setting(true, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A, RF_CARRIER_ASK_CC_B, true);
    /* single-ended (RF_CARRIER_DIFFERENTIAL 0): ASK B defaults to A */
    check_carrier_setting(false, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A, RF_CARRIER_ASK_CC_A, true);

    /* the exact words: Pico = RF_CARRIER_CC_ASK, Zero = halves swapped */
    {
        rf_carrier_cfg_t p, z, ps, zs;
        CHECK(rf_carrier_derive(&rf_board_table[RF_BOARD_PICO], true, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A,
                                RF_CARRIER_ASK_CC_B, &p) &&
                  rf_carrier_derive(&rf_board_table[RF_BOARD_ZERO], true, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A,
                                    RF_CARRIER_ASK_CC_B, &z),
              "derive (differential)");
        CHECK(p.csr_inv == DS_CSR_B_INV && z.csr_inv == DS_CSR_A_INV, "differential CSR: Pico 0x%x (B_INV), "
              "Zero 0x%x (A_INV)", (unsigned)p.csr_inv, (unsigned)z.csr_inv);
        CHECK(p.cc_ask == RF_CARRIER_CC_ASK &&
                  p.cc_ask == (((uint32_t)RF_CARRIER_ASK_CC_B << 16) | RF_CARRIER_ASK_CC_A),
              "Pico ASK word 0x%08x", (unsigned)p.cc_ask);
        CHECK(z.cc_ask == RF_CARRIER_CC_ASK_NET_A_ON_B &&
                  z.cc_ask == (((uint32_t)RF_CARRIER_ASK_CC_A << 16) | RF_CARRIER_ASK_CC_B),
              "Zero ASK word 0x%08x", (unsigned)z.cc_ask);
        CHECK(p.cc_nominal == RF_CARRIER_CC_NOMINAL && z.cc_nominal == RF_CARRIER_CC_NOMINAL,
              "nominal word is board-independent (symmetric)");
        CHECK(rf_carrier_derive(&rf_board_table[RF_BOARD_PICO], false, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A,
                                RF_CARRIER_ASK_CC_A, &ps) &&
                  rf_carrier_derive(&rf_board_table[RF_BOARD_ZERO], false, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A,
                                    RF_CARRIER_ASK_CC_A, &zs),
              "derive (single-ended)");
        CHECK(ps.csr_inv == 0u && zs.csr_inv == 0u && ps.cc_ask == zs.cc_ask && ps.cc_nominal == zs.cc_nominal,
              "single-ended, B = A: no inversion, the swap is a no-op");
        /* the build wrapper = this build's config */
        for (int id = 0; id < RF_BOARD_COUNT; id++) {
            rf_carrier_cfg_t bw, ref;
            CHECK(rf_carrier_derive_build(&rf_board_table[id], &bw) &&
                      rf_carrier_derive(&rf_board_table[id], RF_CARRIER_DIFFERENTIAL != 0, RF_CARRIER_LEVEL,
                                        RF_CARRIER_ASK_CC_A, RF_CARRIER_ASK_CC_B, &ref) &&
                      memcmp(&bw, &ref, sizeof bw) == 0,
                  "%s: rf_carrier_derive_build != this build's settings", rf_board_table[id].name);
        }
    }

    /* every legal ASK pair (0 < A < LEVEL <= B <= TOP; single-ended also
     * B = A, rf2040_pins.h; there the Zero's half swap is a no-op only for
     * B = A) */
    unsigned pairs = 0, bad = 0;
    for (unsigned a = 1; a < RF_CARRIER_LEVEL; a++) {
        for (unsigned b = RF_CARRIER_LEVEL; b <= RF_CARRIER_TOP; b++, pairs += 2) {
            bad += check_carrier_setting(true, RF_CARRIER_LEVEL, a, b, false) != 0;
            bad += check_carrier_setting(false, RF_CARRIER_LEVEL, a, b, false) != 0;
        }
        pairs++;
        bad += check_carrier_setting(false, RF_CARRIER_LEVEL, a, a, false) != 0;
    }
    CHECK(bad == 0u, "%u of %u ASK settings give different per-net waveforms", bad, pairs);
    printf("carrier drive: %u ASK settings x 2 boards, per-net waveforms equal\n", pairs);

    /* contract violations */
    {
        rf_carrier_cfg_t c;
        rf_board_t bad_row = rf_board_table[RF_BOARD_ZERO];
        bad_row.carrier_net_a_chan = 2;
        CHECK(!rf_carrier_derive(NULL, true, 12, 9, 16, &c) && c.cc_ask == 0u && c.csr_inv == 0u, "derive(NULL)");
        CHECK(!rf_carrier_derive(&bad_row, true, 12, 9, 16, &c) && c.cc_ask == 0u, "derive(chan 2)");
        CHECK(!rf_carrier_derive(&rf_board_table[0], true, 0, 9, 16, &c), "derive(level 0)");
        CHECK(!rf_carrier_derive(&rf_board_table[0], true, 12, 0x10000u, 16, &c) &&
                  !rf_carrier_derive(&rf_board_table[0], true, 12, 9, 0x10000u, &c),
              "derive(CC > 16 bits)");
    }
}

/* ------------------------------------------------------------------ */
/* 4. / 5. rf_board_decide, rf_board_select                             */
/* ------------------------------------------------------------------ */
/* The rule (rf_board.h), typed independently of rf_board.c: both pins
 * unanimous and equal -> that board, DETECTED; anything else -> MAJORITY:
 * ZERO if either pin has at least half its samples low, else PICO. */
static rf_board_id_t ref_decide(unsigned l2, unsigned l7, unsigned n, rf_board_src_t *src)
{
    if (n > 0 && l2 == n && l7 == n) { *src = RF_BOARD_SRC_DETECTED; return RF_BOARD_ZERO; }
    if (n > 0 && l2 == 0 && l7 == 0) { *src = RF_BOARD_SRC_DETECTED; return RF_BOARD_PICO; }
    *src = RF_BOARD_SRC_MAJORITY;
    return (n > 0 && (l2 * 2 >= n || l7 * 2 >= n)) ? RF_BOARD_ZERO : RF_BOARD_PICO;
}

static void check_decide(void)
{
    static const int forced[3] = { -1, (int)RF_BOARD_PICO, (int)RF_BOARD_ZERO };
    unsigned runs = 0;
    for (unsigned n = 1; n <= RF_BOARD_ID_SAMPLES; n++) {
        for (unsigned l2 = 0; l2 <= n; l2++) {
            for (unsigned l7 = 0; l7 <= n; l7++) {
                for (unsigned f = 0; f < 3; f++) {
                    rf_board_src_t wsrc;
                    rf_board_id_t want = ref_decide(l2, l7, n, &wsrc);
                    if (forced[f] >= 0) { want = (rf_board_id_t)forced[f]; wsrc = RF_BOARD_SRC_FORCED; }
                    rf_board_src_t src = (rf_board_src_t)77;
                    const rf_board_id_t got = rf_board_decide(l2, l7, n, forced[f], &src);
                    CHECK(got == want && src == wsrc,
                          "decide(GP2 low %u, GP7 low %u, n %u, forced %d) = %d src %d, want %d src %d", l2, l7, n,
                          forced[f], (int)got, (int)src, (int)want, (int)wsrc);
                    runs++;
                }
            }
        }
    }
    /* n = 8, spelled out (docs/board-design.md §1). The board-ID physics:
     * Pico: both pads unconnected (pull-up -> 0/8 low); Zero: both on shield
     * GND (8/8 low). An open / cold GP2 joint on a Zero reads GP2 0/8 but
     * GP7 8/8: it must NOT pass as a clean Pico (review finding: the
     * single-pin ID returned PICO / DETECTED here). */
    static const struct { unsigned l2, l7; rf_board_id_t id; rf_board_src_t src; const char *what; } k8[] = {
        { 0, 0, RF_BOARD_PICO, RF_BOARD_SRC_DETECTED, "Pico (both unconnected)" },
        { 8, 8, RF_BOARD_ZERO, RF_BOARD_SRC_DETECTED, "Zero (both on GND)" },
        { 0, 8, RF_BOARD_ZERO, RF_BOARD_SRC_MAJORITY, "Zero, GP2 joint open" },
        { 8, 0, RF_BOARD_ZERO, RF_BOARD_SRC_MAJORITY, "Zero, GP7 joint open" },
        { 3, 8, RF_BOARD_ZERO, RF_BOARD_SRC_MAJORITY, "Zero, GP2 joint intermittent" },
        { 4, 0, RF_BOARD_ZERO, RF_BOARD_SRC_MAJORITY, "tie on one pin -> ZERO (no tie-to-Pico)" },
        { 0, 4, RF_BOARD_ZERO, RF_BOARD_SRC_MAJORITY, "tie on GP7 -> ZERO" },
        { 3, 0, RF_BOARD_PICO, RF_BOARD_SRC_MAJORITY, "mostly high, mixed GP2" },
        { 0, 1, RF_BOARD_PICO, RF_BOARD_SRC_MAJORITY, "one stray low on GP7" },
        { 3, 3, RF_BOARD_PICO, RF_BOARD_SRC_MAJORITY, "both mixed, mostly high" },
        { 7, 7, RF_BOARD_ZERO, RF_BOARD_SRC_MAJORITY, "both mixed, mostly low" },
    };
    for (unsigned i = 0; i < sizeof k8 / sizeof *k8; i++) {
        rf_board_src_t src = (rf_board_src_t)77;
        const rf_board_id_t got = rf_board_decide(k8[i].l2, k8[i].l7, RF_BOARD_ID_SAMPLES, -1, &src);
        CHECK(got == k8[i].id && src == k8[i].src, "decide(GP2 %u/8, GP7 %u/8) = %d src %d, want %d src %d (%s)",
              k8[i].l2, k8[i].l7, (int)got, (int)src, (int)k8[i].id, (int)k8[i].src, k8[i].what);
        /* the forced build overrides every reading */
        for (int f = 0; f < RF_BOARD_COUNT; f++) {
            CHECK(rf_board_decide(k8[i].l2, k8[i].l7, RF_BOARD_ID_SAMPLES, f, &src) == (rf_board_id_t)f &&
                      src == RF_BOARD_SRC_FORCED,
                  "forced %d over (%u, %u)", f, k8[i].l2, k8[i].l7);
        }
    }
    /* edges the contract leaves to the implementation (rf_board.c): no
     * samples -> PICO / MAJORITY (forced still wins), low > n clamps to n,
     * a forced value outside {PICO, ZERO} means auto, NULL src is allowed. */
    {
        rf_board_src_t src = (rf_board_src_t)77;
        CHECK(rf_board_decide(0, 0, 0, -1, &src) == RF_BOARD_PICO && src == RF_BOARD_SRC_MAJORITY, "decide(0/0)");
        CHECK(rf_board_decide(0, 0, 0, (int)RF_BOARD_ZERO, &src) == RF_BOARD_ZERO && src == RF_BOARD_SRC_FORCED,
              "decide(0/0, forced ZERO)");
        CHECK(rf_board_decide(9, 12, 8, -1, &src) == RF_BOARD_ZERO && src == RF_BOARD_SRC_DETECTED,
              "decide(9/8, 12/8) clamps");
        CHECK(rf_board_decide(8, 8, 8, 7, &src) == RF_BOARD_ZERO && src == RF_BOARD_SRC_DETECTED,
              "decide(forced 7) = auto");
        CHECK(rf_board_decide(0, 0, 8, -1, NULL) == RF_BOARD_PICO && rf_board_decide(8, 8, 8, -1, NULL) == RF_BOARD_ZERO,
              "decide(src NULL)");
    }
    printf("rf_board_decide: %u cases (n 1..%u x GP2 low 0..n x GP7 low 0..n x forced -1/PICO/ZERO) + the n = 8 "
           "table\n", runs, (unsigned)RF_BOARD_ID_SAMPLES);
}

static bool row_equal(const rf_board_t *a, const rf_board_t *b)
{
    return a->id == b->id && a->name == b->name && a->carrier_a == b->carrier_a && a->carrier_b == b->carrier_b &&
           a->carrier_slice == b->carrier_slice && a->dac == b->dac && a->dac_slice == b->dac_slice &&
           a->dac_chan == b->dac_chan && a->rssi == b->rssi && a->rssi_adc == b->rssi_adc &&
           a->reader_rx == b->reader_rx && a->tag_rx == b->tag_rx && a->modulate == b->modulate &&
           a->uart_tx == b->uart_tx && a->uart_rx == b->uart_rx && a->uart_index == b->uart_index &&
           a->i2c_sda == b->i2c_sda && a->i2c_scl == b->i2c_scl && a->i2c_index == b->i2c_index &&
           a->spi_mosi == b->spi_mosi && a->spi_cs == b->spi_cs && a->spi_sck == b->spi_sck &&
           a->spi_miso == b->spi_miso && a->spi_index == b->spi_index && a->busy == b->busy && a->rgb == b->rgb &&
           a->carrier_net_a_chan == b->carrier_net_a_chan && a->status_rgb == b->status_rgb;
}

static void check_select(void)
{
    static const rf_board_src_t srcs[3] = { RF_BOARD_SRC_DETECTED, RF_BOARD_SRC_MAJORITY, RF_BOARD_SRC_FORCED };
    /* every (from, to, src) transition: the RAM copy is the whole row of `to` */
    for (int from = 0; from < RF_BOARD_COUNT; from++) {
        for (int to = 0; to < RF_BOARD_COUNT; to++) {
            for (unsigned s = 0; s < 3; s++) {
                rf_board_select((rf_board_id_t)from, srcs[(s + 1u) % 3u]);
                rf_board_select((rf_board_id_t)to, srcs[s]);
                CHECK(row_equal(&rf_board, &rf_board_table[to]) && rf_board_src == srcs[s],
                      "select %d -> %d src %d: copy / src %d", from, to, (int)srcs[s], (int)rf_board_src);
                CHECK(&rf_board != &rf_board_table[to], "rf_board must be a RAM copy");
            }
        }
    }
    /* the copy is independent of the table: scribbling on it leaves the table intact */
    rf_board_select(RF_BOARD_ZERO, RF_BOARD_SRC_DETECTED);
    rf_board.tag_rx = 31;
    CHECK(rf_board_table[RF_BOARD_ZERO].tag_rx == RF_ZERO_TAG_RX, "table changed through rf_board");
    rf_board_select(RF_BOARD_ZERO, RF_BOARD_SRC_DETECTED);
    CHECK(rf_board.tag_rx == RF_ZERO_TAG_RX, "re-select restores the row");
    /* decide + select as rf_board_init does it, for each unanimous reading */
    for (unsigned low = 0; low <= RF_BOARD_ID_SAMPLES; low += RF_BOARD_ID_SAMPLES) {
        rf_board_src_t src;
        const rf_board_id_t id = rf_board_decide(low, low, RF_BOARD_ID_SAMPLES, -1, &src);
        rf_board_select(id, src);
        CHECK(rf_board.id == (low ? RF_BOARD_ZERO : RF_BOARD_PICO) && rf_board_src == RF_BOARD_SRC_DETECTED,
              "init path low %u -> %s", low, rf_board.name);
    }
}

int main(void)
{
    parse_fsel();
    check_gpio_fn_macros();
    check_row_macros();
    for (int id = 0; id < RF_BOARD_COUNT; id++) check_row_rules((rf_board_id_t)id);
    check_hardware_md();
    check_rev_b6_numbers();
    check_hiz_inputs();
    check_carrier_drive();
    check_decide();
    check_select();
    printf("test_board: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
