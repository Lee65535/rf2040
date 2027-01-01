// SPDX-License-Identifier: MIT
/* Host test of the LED current budget (docs/board-design.md) against src/board/rf_led_budget.h:
 *
 *  - config per carrier (config/rf2040_carrier.h; run.sh builds B6, C2, C3 and 1.0.0):
 *    RF_RGB_COUNT 12 (B6) or 4 (C2, C3, 1.0.0), the LED program (legacy timing for
 *    B6 and C2, the C3 program for C3/1.0.0), frame wire time and latch gap,
 *    RF_RGB_SUM_MAX 6375 or 1275 for 1.0.0 (the largest channel sum with sum x 12 mA / 255
 *    <= 300 mA or 60 mA), full white before limiting 144 or 432 mA;
 *  - rf_led_budget_scale: every frame (all-white, saturated single
 *    channels, ramps, one-hot, random) ends with its channel sum <= RF_RGB_SUM_MAX;
 *    a frame already at or under the budget is bit-identical afterwards;
 *    the documented formula floor(c x max / s); never brighter; zero stays
 *    zero; order-preserving within a frame; monotonic in max_sum; at most
 *    one count lost per channel to the floors; the return value is the sum;
 *  - rf_led_dim: floor(c x level / 255), monotonic in level and c;
 *  - rf_led_frame_compose: whole-panel roles (every LED shows the role
 *    colour, priority IND > NFC > RSSI, panel colour when none is on), GRB
 *    wire order, dim then budget, every composed frame <= RF_RGB_SUM_MAX.
 *
 * Pure: links src/board/rf_led_budget.c (run.sh PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf2040_pins.h"
#include "rf_led_budget.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define NCH (RF_RGB_COUNT * 3)

static uint32_t g_rng = 0x2040u;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static uint32_t sum(const uint8_t *c, unsigned n)
{
    uint32_t s = 0;
    for (unsigned i = 0; i < n; i++) s += c[i];
    return s;
}

static unsigned g_frames, g_scaled;

/* every property of one rf_led_budget_scale() call on frame in[0..n) */
static void check_scale(const uint8_t *in, unsigned n, uint32_t max, const char *what)
{
    uint8_t out[NCH * 4];
    if (n > sizeof out) return;
    memcpy(out, in, n);
    const uint32_t s = sum(in, n);
    const uint32_t r = rf_led_budget_scale(out, n, max);
    const uint32_t so = sum(out, n);
    g_frames++;
    CHECK(r == so, "%s: returned %u, frame sum %u", what, r, so);
    CHECK(so <= max, "%s: sum %u -> %u > max %u", what, s, so, max);
    CHECK(rf_led_frame_sum(in, n) == s, "%s: rf_led_frame_sum %u, want %u", what, rf_led_frame_sum(in, n), s);
    if (s <= max) {
        CHECK(memcmp(in, out, n) == 0, "%s: frame under budget (%u <= %u) changed", what, s, max);
        return;
    }
    g_scaled++;
    unsigned nz = 0;
    for (unsigned i = 0; i < n; i++) {
        const uint8_t want = (uint8_t)((uint64_t)in[i] * max / s);   /* documented: floor(c * max / s) */
        CHECK(out[i] == want, "%s: ch %u %u -> %u, want %u (s %u max %u)", what, i, in[i], out[i], want, s, max);
        CHECK(out[i] <= in[i], "%s: ch %u brighter %u -> %u", what, i, in[i], out[i]);
        CHECK(in[i] != 0 || out[i] == 0, "%s: ch %u zero -> %u", what, i, out[i]);
        nz += in[i] != 0;
    }
    /* order-preserving within the frame (sorted check over all pairs is
     * n^2 = 1296: cheap) */
    for (unsigned i = 0; i < n; i++)
        for (unsigned j = 0; j < n; j++)
            if (in[i] <= in[j]) CHECK(out[i] <= out[j], "%s: order %u<=%u became %u>%u", what, in[i], in[j], out[i],
                                      out[j]);
    /* proportional: each floor loses < 1, so the result is > max - nonzero channels */
    CHECK(so + nz > max, "%s: sum %u -> %u, max %u, %u nonzero channels (lost too much)", what, s, so, max, nz);
}

/* monotonic in max_sum: a larger budget never makes any channel darker */
static void check_monotonic(const uint8_t *in, unsigned n)
{
    uint8_t prev[NCH], cur[NCH];
    memset(prev, 0, sizeof prev);
    const uint32_t s = sum(in, n);
    for (uint32_t max = 0; max <= s + 2u; max += 1u + max / 64u) {
        memcpy(cur, in, n);
        (void)rf_led_budget_scale(cur, n, max);
        for (unsigned i = 0; i < n; i++)
            CHECK(cur[i] >= prev[i], "monotonic: max %u ch %u %u < %u at a smaller max", max, i, cur[i], prev[i]);
        memcpy(prev, cur, n);
    }
    /* and in the input: brightening one channel never darkens it after scaling */
    uint8_t a[NCH], b[NCH];
    memcpy(a, in, n);
    for (unsigned k = 0; k < 64; k++) {
        const unsigned i = rnd() % n;
        if (a[i] == 255u) continue;
        memcpy(b, a, n);
        b[i] = (uint8_t)(a[i] + 1u + rnd() % (255u - a[i]));
        uint8_t sa[NCH], sb[NCH];
        memcpy(sa, a, n);
        memcpy(sb, b, n);
        (void)rf_led_budget_scale(sa, n, RF_RGB_SUM_MAX);
        (void)rf_led_budget_scale(sb, n, RF_RGB_SUM_MAX);
        /* the brightened channel never ends darker: (c + d) / (s + d) >= c / s
         * since s >= c, and under budget the channel is kept as is */
        CHECK(sb[i] >= sa[i], "monotonic in input: ch %u %u->%u gives %u->%u", i, a[i], b[i], sa[i], sb[i]);
        memcpy(a, b, n);
    }
}

static void fill(uint8_t *c, unsigned n, uint8_t v) { memset(c, v, n); }

static void check_config(void)
{
    CHECK(RF2040_CARRIER_B6 + RF2040_CARRIER_C2 + RF2040_CARRIER_C3 + RF2040_CARRIER_V1_0_0 == 1, "one carrier");
    CHECK(RF_RGB_COUNT == (RF2040_CARRIER_B6 ? 12 : 4), "RF_RGB_COUNT %d", (int)RF_RGB_COUNT);
    const int side = RF2040_CARRIER_C3 || RF2040_CARRIER_V1_0_0;
    CHECK(RF_RGB_PIO_C3 == side && RF2040_C3_LEDS == side &&
          RF_RGB_INIT_LATCH == side, "LED program C3 %d C3_LEDS %d init latch %d",
          (int)RF_RGB_PIO_C3, (int)RF2040_C3_LEDS, (int)RF_RGB_INIT_LATCH);
    /* 24 bits x 1.28 us per pixel, rounded up: 369 us for 12, 123 us for 4; 300 us latch */
    CHECK(RF_RGB_FRAME_US == (RF2040_CARRIER_B6 ? 369u : 123u) && RF_RGB_LATCH_US == 300u,
          "frame %u us latch %u us", (unsigned)RF_RGB_FRAME_US, (unsigned)RF_RGB_LATCH_US);
    CHECK(RF_CARRIER_ID == (RF2040_CARRIER_B6 ? 6u : RF2040_CARRIER_C2 ? 2u : RF2040_CARRIER_C3 ? 3u : 4u) &&
          !strcmp(RF_CARRIER_NAME, RF2040_CARRIER_B6 ? "B6" : RF2040_CARRIER_C2 ? "C2" : RF2040_CARRIER_C3 ? "C3" : "1.0.0"),
          "carrier id %u name %s", (unsigned)RF_CARRIER_ID, RF_CARRIER_NAME);
    CHECK(RF_CARRIER_GP3_HIZ == !RF2040_CARRIER_V1_0_0 && RF_CARRIER_TAG_STEPPED == 0, "GP3 Hi-Z %d, tag stepped %d outside the app",
          (int)RF_CARRIER_GP3_HIZ, (int)RF_CARRIER_TAG_STEPPED);
    const unsigned budget = RF2040_CARRIER_V1_0_0 ? 60u : 300u;
    CHECK(RF_RGB_SUM_MAX * 12u <= budget * 255u && (RF_RGB_SUM_MAX + 1u) * 12u > budget * 255u,
          "incorrect channel sum for %u mA", budget);
    CHECK(RF_RGB_MA_PER_CH_FULL == 12u && RF_RGB_BUDGET_MA == budget, "budget inputs %u mA / %u mA",
          (unsigned)RF_RGB_MA_PER_CH_FULL, (unsigned)RF_RGB_BUDGET_MA);
    CHECK(RF_LED_CH_PER_LED == 3u, "channels per LED %u", (unsigned)RF_LED_CH_PER_LED);
    /* The full-white load before the drive budget is applied. */
    CHECK(NCH * 255u * RF_RGB_MA_PER_CH_FULL / 255u == (RF_RGB_COUNT == 4 ? 144u : 432u), "full white %u mA", NCH * 12u);
}

/* The LED program the carrier selects (CMake picks the same .pio from RF2040_CARRIER): parse the four
 * instructions' delays of src/pio/rf_ws2812[_sk6812d].pio and derive the bit timing at 16 SM cycles per bit
 * (12.5 MHz, 80 ns/cycle). Legacy (B6, C2): T0H 4 cycles = 320 ns, T1H 8 = 640 ns; C3: T0H 4, T1H 10. */
#ifndef RF_LED_PIO_DIR
#define RF_LED_PIO_DIR "../../src/pio/"   /* run.sh runs the tests from tests/host */
#endif
static int pio_delay(const char *text, const char *insn)
{
    const char *p = strstr(text, insn);
    if (!p) return -1;
    const char *eol = strchr(p, '\n');
    const char *lb = strchr(p, '[');
    if (!lb || (eol && lb > eol)) return 0;
    return atoi(lb + 1);
}

static void check_led_program(void)
{
    const char *path = RF_RGB_PIO_C3 ? RF_LED_PIO_DIR "rf_ws2812_sk6812d.pio" : RF_LED_PIO_DIR "rf_ws2812.pio";
    FILE *f = fopen(path, "r");
    CHECK(f != NULL, "open %s", path);
    if (!f) return;
    static char text[8192];
    const size_t n = fread(text, 1, sizeof text - 1u, f);
    fclose(f);
    text[n] = 0;
    const int d_out = pio_delay(text, "out x, 1"), d_jx = pio_delay(text, "jmp !x is_zero"),
              d_j1 = pio_delay(text, "jmp bitloop"), d_nop = pio_delay(text, "nop");
    CHECK(d_out >= 0 && d_jx >= 0 && d_j1 >= 0 && d_nop >= 0, "%s: instructions not found", path);
    const int t0h = 1 + d_jx, t1h = t0h + 1 + d_j1;
    const int bit1 = (1 + d_out) + t1h, bit0 = (1 + d_out) + t0h + (1 + d_nop);
    CHECK(bit1 == 16 && bit0 == 16, "%s: bit %d / %d cycles (want 16)", path, bit0, bit1);
    CHECK(t0h == 4 && t1h == (RF_RGB_PIO_C3 ? 10 : 8), "%s: T0H %d T1H %d cycles (%s timing)", path, t0h, t1h,
          RF_RGB_PIO_C3 ? "C3" : "legacy");
    printf("LED program %s: T0H %d ns, T1H %d ns, bit 1280 ns, %d pixels, frame %u us + latch %u us\n", path,
           t0h * 80, t1h * 80, (int)RF_RGB_COUNT, (unsigned)RF_RGB_FRAME_US, (unsigned)RF_RGB_LATCH_US);
}

static void check_scale_frames(void)
{
    uint8_t f[NCH];
    char what[64];
    /* uniform frames 0..255 */
    for (unsigned v = 0; v <= 255u; v++) {
        fill(f, NCH, (uint8_t)v);
        snprintf(what, sizeof what, "uniform %u", v);
        check_scale(f, NCH, RF_RGB_SUM_MAX, what);
    }
    fill(f, NCH, 255);
    uint8_t w[NCH];
    memcpy(w, f, NCH);
    CHECK(rf_led_budget_scale(w, NCH, RF_RGB_SUM_MAX) <= RF_RGB_SUM_MAX && w[0] == (RF2040_CARRIER_V1_0_0 ? 106u : RF_RGB_COUNT == 4 ? 255u : 177u),
          "all white: channel %u", w[0]);
    /* saturated single channel (all-G, all-R, all-B in wire order) and pairs */
    for (unsigned mask = 1; mask < 8; mask++) {
        for (unsigned i = 0; i < NCH; i++) f[i] = (mask >> (i % 3u) & 1u) ? 255u : 0u;
        snprintf(what, sizeof what, "saturated mask %u", mask);
        check_scale(f, NCH, RF_RGB_SUM_MAX, what);
        check_monotonic(f, NCH);
    }
    /* one LED full white, the rest off: 765 <= 6375, unchanged */
    for (unsigned led = 0; led < RF_RGB_COUNT; led++) {
        fill(f, NCH, 0);
        f[led * 3] = f[led * 3 + 1] = f[led * 3 + 2] = 255;
        snprintf(what, sizeof what, "one white LED %u", led);
        check_scale(f, NCH, RF_RGB_SUM_MAX, what);
    }
    /* the scaler boundary on a budget both chains can exceed: sums 1274, 1275 (unchanged), 1276, 1277
     * (scaled); independent of the configured RF_RGB_SUM_MAX */
    const uint32_t bmax = 1275u;
    for (uint32_t target = bmax - 6u; target <= bmax + 6u; target++) {
        fill(f, NCH, 0);
        uint32_t left = target;
        for (unsigned i = 0; i < NCH && left; i++) {
            const uint32_t v = left > 255u ? 255u : left;
            f[i] = (uint8_t)v;
            left -= v;
        }
        snprintf(what, sizeof what, "boundary sum %u", target);
        check_scale(f, NCH, bmax, what);
        /* and spread evenly */
        fill(f, NCH, 0);
        for (uint32_t k = 0; k < target; k++) f[k % NCH]++;
        snprintf(what, sizeof what, "boundary sum %u spread", target);
        check_scale(f, NCH, bmax, what);
    }
    /* ramps */
    for (unsigned i = 0; i < NCH; i++) f[i] = (uint8_t)(i * 7u);
    check_scale(f, NCH, RF_RGB_SUM_MAX, "ramp up");
    check_monotonic(f, NCH);
    for (unsigned i = 0; i < NCH; i++) f[i] = (uint8_t)(255u - i * 7u);
    check_scale(f, NCH, RF_RGB_SUM_MAX, "ramp down");
    /* random frames: uniform, sparse, bright-biased, dim-biased */
    for (unsigned k = 0; k < 20000; k++) {
        const unsigned kind = k % 4u;
        for (unsigned i = 0; i < NCH; i++) {
            uint32_t v = rnd() & 255u;
            if (kind == 1) v = (rnd() % 5u) ? 0u : v;
            if (kind == 2) v = 255u - ((rnd() & 255u) * (rnd() & 255u) >> 8);
            if (kind == 3) v = (v * v) >> 9;
            f[i] = (uint8_t)v;
        }
        snprintf(what, sizeof what, "random #%u kind %u", k, kind);
        check_scale(f, NCH, RF_RGB_SUM_MAX, what);
        if (k < 200) check_monotonic(f, NCH);
        /* other budgets too, incl. 0 (everything off) */
        if (k % 16u == 0) {
            check_scale(f, NCH, rnd() % 2000u, what);
            uint8_t z[NCH];
            memcpy(z, f, NCH);
            CHECK(rf_led_budget_scale(z, NCH, 0) == 0 && sum(z, NCH) == 0, "max 0 must blank the frame");
        }
    }
    /* other frame lengths, n = 0 with NULL */
    CHECK(rf_led_budget_scale(NULL, 0, RF_RGB_SUM_MAX) == 0, "n 0");
    CHECK(rf_led_frame_sum(NULL, 0) == 0, "sum n 0");
    for (unsigned n = 1; n <= NCH; n++) {
        for (unsigned i = 0; i < n; i++) f[i] = (uint8_t)rnd();
        snprintf(what, sizeof what, "n %u", n);
        check_scale(f, n, RF_RGB_SUM_MAX, what);
        check_scale(f, n, 100, what);
    }
}

static void check_dim(void)
{
    for (unsigned c = 0; c <= 255u; c++) {
        uint8_t prev = 0;
        for (unsigned level = 0; level <= 255u; level++) {
            uint8_t v = (uint8_t)c;
            rf_led_dim(&v, 1, (uint8_t)level);
            CHECK(v == (uint8_t)(c * level / 255u), "dim %u level %u -> %u", c, level, v);
            CHECK(v >= prev, "dim not monotonic in level: c %u level %u", c, level);
            prev = v;
        }
    }
    uint8_t f[NCH], g[NCH];
    for (unsigned i = 0; i < NCH; i++) f[i] = (uint8_t)rnd();
    memcpy(g, f, NCH);
    rf_led_dim(g, NCH, 255);
    CHECK(memcmp(f, g, NCH) == 0, "level 255 must not change the frame");
    rf_led_dim(g, NCH, 0);
    CHECK(sum(g, NCH) == 0, "level 0 must blank the frame");
    rf_led_dim(NULL, 0, 7);   /* n = 0: no access */
}

/* reference composition, written from the header's description */
static void ref_compose(uint8_t *grb, unsigned count, rf_rgb_t panel, const rf_rgb_t *rgb, const bool *on,
                        unsigned roles, uint8_t level, uint32_t max)
{
    rf_rgb_t c = panel;
    for (int k = (int)roles - 1; k >= 0; k--)   /* walk up so the lowest index wins */
        if (on[k]) c = rgb[k];
    for (unsigned i = 0; i < count; i++) {
        grb[i * 3 + 0] = (uint8_t)(c.g * level / 255u);
        grb[i * 3 + 1] = (uint8_t)(c.r * level / 255u);
        grb[i * 3 + 2] = (uint8_t)(c.b * level / 255u);
    }
    const uint32_t s = sum(grb, count * 3u);
    if (s > max)
        for (unsigned i = 0; i < count * 3u; i++) grb[i] = (uint8_t)((uint64_t)grb[i] * max / s);
}

static void expect_panel(const uint8_t *f, uint8_t g, uint8_t r, uint8_t b, const char *what)
{
    for (unsigned i = 0; i < RF_RGB_COUNT; i++)
        CHECK(f[i * 3] == g && f[i * 3 + 1] == r && f[i * 3 + 2] == b, "%s: LED %u is %u,%u,%u (GRB), want %u,%u,%u",
              what, i, f[i * 3], f[i * 3 + 1], f[i * 3 + 2], g, r, b);
}

static void check_compose(void)
{
    const rf_rgb_t role_rgb[3] = { { 0, 0, 255 }, { 0, 255, 0 }, { 255, 0, 0 } };   /* IND, NFC, RSSI */
    static const uint8_t lv[] = { 0, 1, 2, 10, 27, 128, 200, 254, 255 };
    static const uint8_t lv_levels[] = { 0, 1, 64, 128, 254, 255 };
    unsigned n = 0;
    uint8_t f[NCH], r[NCH];
    for (unsigned a = 0; a < sizeof lv; a++)
        for (unsigned b = 0; b < sizeof lv; b++)
            for (unsigned c = 0; c < sizeof lv; c++)
                for (unsigned on_mask = 0; on_mask < 8; on_mask++)
                    for (unsigned l = 0; l < sizeof lv_levels; l++) {
                        const rf_rgb_t panel = { lv[a], lv[b], lv[c] };
                        const bool on[3] = { on_mask & 1u, (on_mask >> 1) & 1u, (on_mask >> 2) & 1u };
                        const uint32_t s = rf_led_frame_compose(f, RF_RGB_COUNT, panel, role_rgb, on, 3,
                                                                lv_levels[l], RF_RGB_SUM_MAX);
                        ref_compose(r, RF_RGB_COUNT, panel, role_rgb, on, 3, lv_levels[l], RF_RGB_SUM_MAX);
                        CHECK(s == sum(f, NCH) && s <= RF_RGB_SUM_MAX, "compose: returned %u, sum %u", s, sum(f, NCH));
                        CHECK(memcmp(f, r, NCH) == 0, "compose panel %u,%u,%u roles 0x%x level %u: frame differs "
                              "from the documented composition", panel.r, panel.g, panel.b, on_mask, lv_levels[l]);
                        n++;
                    }
    /* readable cases (wire order GRB; 12 x 60 = 720 <= 6375) */
    const rf_rgb_t panel = { 10, 20, 30 };
    const bool none[3] = { false, false, false };
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, role_rgb, none, 3, 255, RF_RGB_SUM_MAX);
    expect_panel(f, 20, 10, 30, "no role: panel colour");
    /* A saturated single colour fits on both chains now. */
    const uint8_t single = 255u;
    const bool nfc[3] = { false, true, false };
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, role_rgb, nfc, 3, 255, RF_RGB_SUM_MAX);
    expect_panel(f, single, 0, 0, "NFC alone");
    /* priority IND > NFC > RSSI */
    const bool all[3] = { true, true, true };
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, role_rgb, all, 3, 255, RF_RGB_SUM_MAX);
    expect_panel(f, 0, 0, single, "all roles: IND wins");
    const bool nr[3] = { false, true, true };
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, role_rgb, nr, 3, 255, RF_RGB_SUM_MAX);
    expect_panel(f, single, 0, 0, "NFC + RSSI: NFC wins");
    const bool rs[3] = { false, false, true };
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, role_rgb, rs, 3, 255, RF_RGB_SUM_MAX);
    expect_panel(f, 0, single, 0, "RSSI alone");
    /* role colours under the budget are exact (the real dim colours) */
    const rf_rgb_t dim[3] = { { 16, 16, 0 }, { 0, 0, 16 }, { 0, 16, 0 } };
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, dim, all, 3, 255, RF_RGB_SUM_MAX);
    expect_panel(f, 16, 16, 0, "dim IND yellow, unscaled");
    /* brightness applies to the winning role and to the panel colour */
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, dim, all, 3, 128, RF_RGB_SUM_MAX);
    expect_panel(f, 16u * 128u / 255u, 16u * 128u / 255u, 0, "role at level 128");
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, dim, none, 3, 128, RF_RGB_SUM_MAX);
    expect_panel(f, 20u * 128u / 255u, 10u * 128u / 255u, 30u * 128u / 255u, "panel at level 128");
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, dim, all, 3, 0, RF_RGB_SUM_MAX);
    expect_panel(f, 0, 0, 0, "level 0 blanks");
    /* no roles (NULL arrays) */
    (void)rf_led_frame_compose(f, RF_RGB_COUNT, panel, NULL, NULL, 0, 255, RF_RGB_SUM_MAX);
    expect_panel(f, 20, 10, 30, "roles == 0 with NULL arrays");
    /* full white panel at full brightness: the case the budget exists for */
    const rf_rgb_t white = { 255, 255, 255 };
    const uint32_t s = rf_led_frame_compose(f, RF_RGB_COUNT, white, role_rgb, none, 3, 255, RF_RGB_SUM_MAX);
    CHECK(s <= RF_RGB_SUM_MAX && s * RF_RGB_MA_PER_CH_FULL <= RF_RGB_BUDGET_MA * 255u, "white panel %u", s);
    CHECK(f[0] == (RF2040_CARRIER_V1_0_0 ? 106u : RF_RGB_COUNT == 4 ? 255u : 177u) && s == NCH * f[0], "white panel channel %u sum %u", f[0], s);
    printf("compose: %u frames vs the documented composition, all <= %u\n", n, (unsigned)RF_RGB_SUM_MAX);
}

int main(void)
{
    check_config();
    check_led_program();
    check_scale_frames();
    check_dim();
    check_compose();
    printf("test_led_budget: carrier %s, %d LEDs, %u frames scaled-checked (%u over budget), %d checks, %d failures\n",
           RF_CARRIER_NAME, (int)RF_RGB_COUNT, g_frames, g_scaled,
           g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
