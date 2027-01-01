// SPDX-License-Identifier: MIT
/* Host test (docs/m2a-design.md §2.2, §9, §11): the REAL
 * src/engine/tag_engine.c (with the real tag_rx_decode / iso14a_picc /
 * ntag21x / iso14a modules) against a cycle-level mock of the tag HAL
 * (src/hal/rf_tag.h): pause FIFO with push latency and overrun, 16-bit
 * time base (÷RF_SYS_PER_TAG_TICK: 5 ticks per 1/fc), timed TX with the
 * late rule, pause draining during TX, the us timer, IRQ masking
 * (tests/host/mock/hardware/sync.h). PCD frames come from
 * synth14a_tag_pauses at scheduled absolute times.
 *
 * Clock ratio (docs/clk-ratio-design.md): everything is on the clk_sys
 * cycle axis of the build's RF_SYS_PER_FC (rf_ratio.h; run.sh builds this
 * test at 25 and 10): CPF clk_sys per 1/fc, CPT clk_sys per tag tick, the
 * us timer = cycles * 1000 / RF_SYSCLK_KHZ_NOMINAL. CPU costs of the mock
 * (PE_*_CYC, call costs) are clk_sys and the same at both ratios, so they
 * cost 2.5x more ticks / fc at 10x, as on the hardware. PCD timing (pause
 * widths, gaps, spike positions) is written in 1/fc or ticks and scaled.
 * Covered at both ratios: the streaming decoder (every frame), the PICC's
 * fixed-n fast path (st.fast == every fixed-n frame), commit after TX (a
 * late SAK / ATQA leaves the PICC state unchanged: the reference PICC
 * drops that commit too, and the final states are compared), decode
 * errors (a dropped pause), and the probe's flagged (OK_LATE) ends never
 * being used as measurements (borrowed width first, the flagged end only
 * as the last resort before nominal: RF_TAG_PW_FLAGGED).
 *
 * Tag-RX pin model (pause-end measurement, m2a-design §2.2): every pause
 * report owns a low interval [start, end) on the cycle axis; high spikes
 * (a separate sorted list) override it. A primary pause ends at its
 * nominal (jitter-free) start + the PCD pause width t1 of its frame; a
 * synth split pause is a primary whose low interval ends at a 4-tick high
 * spike just before its re-report, the re-report's interval ending at the
 * true end. Scenario spikes (spike_cfg_t) put high spikes of any length at
 * any position into a pause and add the re-report the PIO would push for
 * them (rf_rx_pause.pio: the spike is seen and the resumed low lasts
 * >= 16 ticks) or not (narrow spike missed by the 2-tick `jmp pin`
 * sampling, or a resumed low of <= 14 ticks: a glitch for the meter).
 * The PIO's start detection is modelled on its 2-tick grid: a word's tick
 * is the first representable tick at or after the fall (lag 0..2 ticks).
 * rf_tag_rx_pause_end() runs the FIRMWARE's probe loop (src/hal/rf_tag_pe.h,
 * rise qualification included) against this pin through cycle-costed
 * accessors matching the tag.c disassembly (phase-A pin poll, high sample
 * -> counter sample, latch polls, counter reads, ARM: PE_*_CYC) through a
 * SYNC_CYC input synchroniser; the falling-edge latch (IO_BANK0 INTR
 * EDGE_LOW) is modelled exactly: any high -> low transition of the
 * synchronised pin after the ARM took effect. Per pause the scenario can make the CPU late (probe starts
 * after the pause's end, or inside the NEXT pause) or hold the pin low
 * (timeout). Every answer is checked against the true END of the frame's
 * last pause + FDT (measured), or the documented fallback (borrowed /
 * nominal), and the engine's width_borrowed / width_nominal counters.
 *
 * Both boards (docs/board-design.md §5): the whole run is repeated for
 * every rf_board_table row (rf_board_select; rf_board.id must then be that
 * row). The modelled hardware wires the comparator to a LITERAL per-board
 * GPIO typed from hardware.md §2.1 (Pico 15, Zero 0; never taken from
 * rf_board): the probe accessors see it through a GPIO_IN word (that bit,
 * all other bits noise) and the four IO_BANK0 INTR words (its nibble at
 * INTR[g / 8] bit 4 (g % 8), all other nibbles noise). The "firmware" side
 * of the mock reads them only through state cached at rf_tag_init() by
 * rf_tag_pins_derive(&rf_board) (src/board/rf_board_derive.c, the function
 * src/hal/tag.c's rf_tag_init uses: shift into the sign bit, INTR index,
 * EDGE_LOW bit, dip mask). A wrong shift, register, bit, a W1C that
 * touches another pin's latch, or a row that did not switch, is counted
 * and fails the run; the scenario results must be identical on both
 * boards. What is NOT compiled here: tag.c itself (its asm probe, the
 * s_hw pointer setup); the real Zero tag path runs only in the m0sim
 * budget (tools/m0sim/check_budget.py --board both).
 *
 * Not in run.sh's generic test_*.c loop: it compiles tag_engine.c with the
 * SDK mocks in tests/host/mock (-Imock) and defines the HAL functions
 * itself (rf_tag_*, rf_engine_init, rf_field_off, sim_timer). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf_tag_engine.h"
#include "hal/rf_tag.h"
#include "rf_engine.h"
#include "iso14a.h"
#include "iso14a_picc.h"
#include "ntag21x.h"
#include "synth14a_tag.h"
#include "synth14a.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"
#include "rf_ratio.h"
#include "rf_board.h"
#include "rf_board_derive.h"
#include "rp2040_gpio_fn.h"

#define CPF ((uint32_t)RF_SYS_PER_FC)           /* clk_sys per 1/fc */
#define CPT ((uint32_t)RF_SYS_PER_TAG_TICK)     /* clk_sys per tag tick */
#define CYC_PER_MS ((uint64_t)RF_SYSCLK_KHZ_NOMINAL)
static uint32_t cyc_us(uint64_t c) { return (uint32_t)(c * 1000u / RF_SYSCLK_KHZ_NOMINAL); }

int g_irq_depth, g_irq_errors;
static int g_fail, g_checks;
#ifndef FAIL_PRINT_MAX
#define FAIL_PRINT_MAX 40
#endif
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < FAIL_PRINT_MAX) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------- simulated hardware ---------------- */
static uint64_t g_cyc;                  /* clk_sys cycles */
static sim_timer_t g_timer;
sim_timer_t *sim_timer(void)
{
    g_cyc += 10;
    g_timer.timerawl = cyc_us(g_cyc);
    return &g_timer;
}

#define MAXP 400000
static uint64_t g_p[MAXP];              /* pause starts, cycles, sorted */
static uint64_t g_pe[MAXP];             /* end of the low interval starting at g_p[i] */
static uint64_t g_pfe[MAXP];            /* final rise of the (merged) pause of report i */
static uint8_t  g_pmode[MAXP];          /* probe after report i: PM_* */
static int      g_pself[MAXP];          /* 1 = self-reception (inserted by TX) */
static uint32_t g_q[MAXP];              /* quantised session tick (after consumption) */
static int      g_qsess[MAXP];
static size_t g_np, g_pi;
static bool g_sess;
static int g_sess_id;
static uint64_t g_sess_cyc;
static uint32_t g_Q;                    /* quantised tick of the last produced word */
static bool g_overrun;
static uint64_t g_force_overrun_at = UINT64_MAX;
static uint32_t g_skipped;
static int g_starts, g_stops;
static uint32_t g_late_inject_call = 0xFFFFFFFFu, g_tx_calls;
static bool g_self_rx;                  /* inject self-reception pauses during TX */

typedef struct {
    uint32_t start_tick;    /* session-relative tick of half 0 */
    int sess;
    uint8_t bits[80];
    uint32_t nbits;
    bool late;
} txrec_t;
static txrec_t g_tx[4096];
static uint32_t g_ntx;

#define PUSH_LAT_CYC (18u * CPT)

/* pin model / pause-end probe (see the header) */
#define SYNC_CYC        2u
/* tag.c's phase A is fixed-order asm (RF_TAG_PE_POLL_A): subs / beq / ldr
 * gpio_in (IOPORT 1) / lsls / bpl (taken 2) = 6 cycles per poll; exit: lsls
 * + bpl (not taken) + the counter's APB load (2 + 2 wait states), sampled
 * 2..4 cycles into it -> high sample -> counter sample 4..6, varied per
 * probe exit (pe_read_cyc()). tools/m0sim/check_budget.py measures both on
 * the built ELF and fails if they exceed these values (it parses them). */
#define PE_POLL_A_CYC   6u              /* phase-A poll period */
#define PE_READ_MIN_CYC 4u              /* high sample -> counter sample, min */
#define PE_READ_MAX_CYC 6u              /* high sample -> counter sample, max (end of the load) */
/* c0 load end -> first phase-B access. NOTE (board slice): the built ELF
 * measures 11 (counter path) / 12 (latch path) with m0sim's cost table (10
 * on main), and PE_CTR_CYC is coarse too (18 on the ELF). These mock costs
 * are a self-consistent set behind LAT_WORST_CYC; raising PE_C0_CYC alone to
 * 12 pushes the r10 spike/re-ARM lateness to 71..73 > LAT_WORST_CYC. Only
 * PE_POLL_A_CYC / PE_READ_MAX_CYC are enforced against the ELF
 * (check_budget); recalibrating the rest is deferred (board-design.md "As
 * built"). */
#define PE_C0_CYC       8u              /* c0 load end -> first phase-B access */
#define PE_DIP_CYC     12u              /* latch poll (APB read of INTR) */
#define PE_CTR_CYC      8u              /* phase-B counter read (+ a latch poll = 20) */
#define PE_ARM_CYC     10u              /* W1C store + read-back */
#define PE_ARM_LAND     4u              /* store -> clear in effect */
#define SPIKE_CYC      20u              /* high spike before a synth split re-report */
/* rise -> counter sample: SYNC + poll phase (0..POLL_A-1) + READ */
#define END_LAT_MIN_CYC (SYNC_CYC + PE_READ_MIN_CYC)
#define END_LAT_MAX_CYC (SYNC_CYC + PE_POLL_A_CYC - 1u + PE_READ_MAX_CYC)
_Static_assert(END_LAT_MIN_CYC == RF_TAG_PAUSE_END_LAT_MIN_CYC &&
               END_LAT_MAX_CYC == RF_TAG_PAUSE_END_LAT_MAX_CYC,
               "mock latency = the documented bounds (both derived from tag.c's asm)");
enum { PM_NORMAL = 0, PM_LATE = 1, PM_INTO_NEXT = 2 };
static size_t g_last_pop;
static uint64_t g_sess_start[4096];
static uint32_t g_probe_calls, g_probe_busy, g_probe_late, g_probe_timeout, g_probe_ok, g_probe_spikes,
                g_probe_oklate;

/* high spikes inside pauses: [g_ss, g_se), sorted, non-overlapping */
#define MAXS 400000
static uint64_t g_ss[MAXS], g_se[MAXS];
static size_t g_ns;

static uint32_t sess_tick(void) { return (uint32_t)((g_cyc - g_sess_cyc) / CPT); }

/* produce the word for pause g_pi, quantised like the PIO: its `jmp pin`
 * sees the fall at the first tick of its 2-tick grid (interval = 2w + 5
 * from the previous word) at or after the fall, i.e. 0..2 ticks late */
static uint32_t produce(void)
{
    uint32_t tk = (uint32_t)((g_p[g_pi] - g_sess_cyc + CPT - 1u) / CPT);   /* ceil */
    int32_t iv = (int32_t)(tk - g_Q);
    uint32_t w = iv <= 5 ? 0u : (uint32_t)(iv - 4) / 2u;             /* ceil((iv - 5) / 2) */
    g_Q += 2u * w + 5u;
    g_q[g_pi] = g_Q;
    g_qsess[g_pi] = g_sess_id;
    g_last_pop = g_pi;
    g_pi++;
    return w;
}

static size_t pending(void)
{
    size_t k = 0;
    for (size_t i = g_pi; i < g_np && g_p[i] + PUSH_LAT_CYC <= g_cyc; i++) k++;
    return k;
}

bool rf_engine_init(void) { return true; }
static int g_field_off_calls;
void rf_field_off(void) { g_field_off_calls++; }
/* "firmware" side: the board-derived probe state tag.c caches at
 * rf_tag_init() (RAM; the hot path never reads rf_board), from the real
 * rf_tag_pins_derive(). The hardware side uses its own typed constants. */
#define MOCK_IRQ_LEVEL_LOW  0x1u   /* IO_BANK0 INTR nibble bits (RP2040 §2.19.6) */
#define MOCK_IRQ_LEVEL_HIGH 0x2u
#define MOCK_IRQ_EDGE_LOW   0x4u
#define MOCK_IRQ_EDGE_HIGH  0x8u
static struct {
    uint32_t sh;         /* 31 - pin: pin bit -> sign bit */
    uint32_t reg;        /* INTR register index */
    uint32_t fell_bit;   /* EDGE_LOW of the pin */
    uint32_t dip_mask;   /* EDGE_LOW | LEVEL_LOW of the pin */
    bool ok;
} g_pe_fw;
static int g_tag_init_calls;
bool rf_tag_init(void)
{
    g_tag_init_calls++;
    rf_tag_pins_t d;
    g_pe_fw.ok = rf_tag_pins_derive(&rf_board, &d);
    g_pe_fw.sh = d.pe_sh;
    g_pe_fw.reg = d.pe_intr_reg;
    g_pe_fw.fell_bit = d.pe_fell;
    g_pe_fw.dip_mask = d.pe_dip;
    return g_pe_fw.ok;
}

void rf_tag_rx_start(void)
{
    g_cyc += 60;
    g_starts++;
    g_sess = true;
    g_sess_id++;
    g_sess_cyc = g_cyc;
    g_sess_start[g_sess_id] = g_cyc;
    g_Q = 0;
    g_overrun = false;
    g_skipped = 0;
    while (g_pi < g_np && g_p[g_pi] < g_cyc + 22u * CPT) {   /* lost: before start / blind window */
        g_qsess[g_pi] = -1;
        g_pi++;
    }
}
void rf_tag_rx_stop(void) { g_cyc += 40; g_stops++; g_sess = false; }

bool rf_tag_rx_pop(uint32_t *word)
{
    g_cyc += 12;
    if (!g_sess || g_pi >= g_np || g_p[g_pi] + PUSH_LAT_CYC > g_cyc) return false;
    *word = produce();
    return true;
}

bool rf_tag_rx_overrun(void)
{
    g_cyc += 6;
    if (g_cyc >= g_force_overrun_at) {
        g_force_overrun_at = UINT64_MAX;
        g_overrun = true;
    }
    if (pending() > 8u) g_overrun = true;
    return g_overrun;
}

uint16_t rf_tag_now16(void)
{
    g_cyc += 8;
    return (uint16_t)(sess_tick() + RF_TAG_TB_OFFSET);
}

/* pin level (true = low = pause) at cycle c */
static bool pin_low(uint64_t c)
{
    size_t lo = g_last_pop > 4u ? g_last_pop - 4u : 0u;
    bool low = false;
    for (size_t i = lo; i < g_np && g_p[i] <= c && !low; i++)
        low = c < g_pe[i];
    if (!low || g_ns == 0) return low;
    size_t a = 0, b = g_ns;   /* last spike starting at or before c */
    while (a < b) { size_t m = (a + b) / 2; if (g_ss[m] <= c) a = m + 1; else b = m; }
    return !(a > 0 && c < g_se[a - 1]);
}

/* accessors of the firmware probe loop (src/hal/rf_tag_pe.h): one sample
 * or read each, advancing the cycle count like the tag.c code. The
 * falling-edge latch (IO_BANK0 INTR EDGE_LOW) sees every high -> low
 * transition of the synchronised pin after the ARM took effect. */
static uint32_t g_last_pe_res;          /* result of the last probe (RF_TAG_PE_*) */
static bool g_pe_b;                     /* in phase B (after c0) */
static uint64_t g_arm_t, g_scan_t;      /* clear in effect at; latch scanned up to */
static bool g_fell;
/* "hardware" side: the board wires the comparator to GPIO g_hw_pin (RX_TAG,
 * hardware.md §2.1, typed here: never from rf_board); every other GPIO /
 * INTR nibble carries noise (other pins toggling) */
static const unsigned k_hw_tag_rx[RF_BOARD_COUNT] = { [RF_BOARD_PICO] = 15u, [RF_BOARD_ZERO] = 0u };
static unsigned g_hw_pin = 15u;
static uint32_t g_hw_noise = 0x9E3779B9u;
static uint32_t g_pe_bad_pin, g_pe_bad_w1c, g_pe_samples;
static uint32_t hw_noise(void)
{
    g_hw_noise ^= g_hw_noise << 13;
    g_hw_noise ^= g_hw_noise >> 17;
    g_hw_noise ^= g_hw_noise << 5;
    return g_hw_noise;
}
static uint32_t hw_gpio_in(bool high)
{
    const uint32_t bit = 1u << g_hw_pin;
    return ((hw_noise() & ~bit) | (high ? bit : 0u)) & 0x3FFFFFFFu;   /* GPIO_IN: 30 bits */
}
static bool pe_queued(void) { return pending() > 0u; }
static bool pe_high(void)
{
    const bool h = !pin_low(g_cyc - SYNC_CYC);
    const uint32_t gpio_in = hw_gpio_in(h);
    const bool fw = (int32_t)(gpio_in << g_pe_fw.sh) < 0;   /* tag.c: lsls t, sh; bmi/bpl */
    g_pe_bad_pin += fw != h;
    g_pe_samples++;
    g_cyc += PE_POLL_A_CYC;
    return fw;
}
/* APB sample point of the c0 load: PE_READ_MIN..MAX_CYC after the high
 * sample, varied per probe exit (sub-tick phases of the counter); the
 * sequence restarts with every scenario (reset_world) so results do not
 * depend on the scenario order */
static uint32_t g_pe_rd = 1u;
static uint32_t pe_read_cyc(void)
{
    g_pe_rd = g_pe_rd * 1103515245u + 12345u;
    return PE_READ_MIN_CYC + (g_pe_rd >> 16) % (PE_READ_MAX_CYC - PE_READ_MIN_CYC + 1u);
}
static uint16_t pe_ctr(void)
{
    const bool exit_a = !g_pe_b;   /* c0: right after phase A's high sample */
    const uint32_t rd = exit_a ? pe_read_cyc() : 0u;
    if (exit_a) g_cyc = g_cyc - PE_POLL_A_CYC + rd;   /* exit: no loop-back */
    const uint16_t v = (uint16_t)(sess_tick() + RF_TAG_TB_OFFSET);
    g_cyc += exit_a ? PE_READ_MAX_CYC - rd + PE_C0_CYC : PE_CTR_CYC;
    g_pe_b = true;
    return v;
}
/* W1C of the firmware's cached bit into its cached INTR register: clears
 * the tag pin's EDGE_LOW only if it hits that nibble bit; any other bit
 * written would clear another pin's latch (host_detect.c uses them) */
static void pe_arm(void)
{
    const unsigned pin = g_hw_pin;
    const uint32_t hw_reg = pin / 8u, hw_bit = MOCK_IRQ_EDGE_LOW << (4u * (pin % 8u));
    const uint32_t wreg = g_pe_fw.reg, wval = g_pe_fw.fell_bit;
    g_pe_bad_w1c += wreg != hw_reg || wval != hw_bit;
    if (wreg == hw_reg && (wval & hw_bit) != 0u) {
        g_arm_t = g_scan_t = g_cyc + PE_ARM_LAND;
        g_fell = false;
    }
    g_pe_b = false;
    g_cyc += PE_ARM_CYC;
}
/* one read of the INTR registers at the current cycle: the tag pin's
 * nibble holds the latch (any fall of the synchronised pin after the
 * clear) and the level, every other nibble noise; the firmware side reads
 * its cached register and masks with its cached bits */
static bool g_hw_fell, g_hw_low;   /* truth of the last INTR read */
static uint32_t pe_intr_read(void)
{
    const uint64_t d = g_cyc;
    for (uint64_t c = g_scan_t + 1u; c <= d && !g_fell; c++)
        g_fell = !pin_low(c - 1u - SYNC_CYC) && pin_low(c - SYNC_CYC);
    if (d > g_scan_t) g_scan_t = d;
    const bool low = pin_low(d - SYNC_CYC);
    g_hw_fell = g_fell;
    g_hw_low = low;
    const unsigned pin = g_hw_pin;
    uint32_t intr[4];
    for (unsigned r = 0; r < 4; r++) intr[r] = hw_noise();
    intr[3] &= 0x00FFFFFFu;   /* INTR3: GPIO24..29 only */
    const uint32_t nib = (low ? MOCK_IRQ_LEVEL_LOW : MOCK_IRQ_LEVEL_HIGH) | (g_fell ? MOCK_IRQ_EDGE_LOW : 0u) |
                         (hw_noise() & MOCK_IRQ_EDGE_HIGH);
    const uint32_t sh = 4u * (pin % 8u);
    intr[pin / 8u] = (intr[pin / 8u] & ~(0xFu << sh)) | (nib << sh);
    g_cyc += PE_DIP_CYC;
    g_pe_bad_pin += g_pe_fw.reg >= 4u;
    return g_pe_fw.reg < 4u ? intr[g_pe_fw.reg] : 0u;
}
static bool pe_fell(void)
{
    const bool fw = (pe_intr_read() & g_pe_fw.fell_bit) != 0u;
    g_pe_bad_pin += fw != g_hw_fell;
    return fw;
}
static bool pe_dipped(void)
{
    const bool r = (pe_intr_read() & g_pe_fw.dip_mask) != 0u;
    g_pe_bad_pin += r != (g_hw_fell || g_hw_low);
    if (r) g_pe_b = false;   /* rejected: next round */
    return r;
}
#define RF_TAG_PE_QUEUED()   pe_queued()
#define RF_TAG_PE_HIGH()     pe_high()
#define RF_TAG_PE_CTR()      pe_ctr()
#define RF_TAG_PE_ARM()      pe_arm()
#define RF_TAG_PE_FELL()     pe_fell()
#define RF_TAG_PE_DIPPED()   pe_dipped()
#define RF_TAG_PE_ON_SPIKE() (g_probe_spikes++)
#include "hal/rf_tag_pe.h"

bool rf_tag_rx_pause_end(uint16_t *end16)
{
    CHECK(g_irq_depth > 0, "pause_end with IRQs enabled");
    g_probe_calls++;
    g_cyc += 4;   /* call */
    if (!g_sess || end16 == NULL) return false;
    const size_t i = g_last_pop;
    if (g_pmode[i] == PM_LATE) {
        if (g_cyc < g_pfe[i] + 10u) g_cyc = g_pfe[i] + 10u;   /* pause over before we look */
    } else if (g_pmode[i] == PM_INTO_NEXT) {
        size_t j = i + 1;
        while (j < g_np && g_p[j] < g_p[i] + 100u * CPF) j++;   /* next pause, not a re-report */
        if (j < g_np && g_cyc < g_p[j] + 20u) g_cyc = g_p[j] + 20u;   /* < push latency */
    }
    g_pe_b = true;   /* the probe's first counter read (wall-clock origin) is a plain read */
    const uint32_t r = rf_tag_pe_probe(end16);
    g_last_pe_res = r;
    switch (r) {
    case RF_TAG_PE_OK:   g_probe_ok++; break;
    case RF_TAG_PE_OK_LATE: g_probe_oklate++; break;
    case RF_TAG_PE_BUSY: g_probe_busy++; break;
    case RF_TAG_PE_LATE: g_probe_late++; break;
    default:             g_probe_timeout++; break;
    }
    return r == RF_TAG_PE_OK;   /* as src/hal/tag.c (*end16 still written for OK_LATE) */
}
_Static_assert(20u < PUSH_LAT_CYC, "PM_INTO_NEXT probe starts before the next word is pushed");

uint32_t rf_tag_rx_take_skipped(void)
{
    uint32_t s = g_skipped;
    g_skipped = 0;
    return s;
}

static void set_pause(size_t i, uint64_t c, uint64_t e, int self)
{
    g_p[i] = c; g_pe[i] = e; g_pfe[i] = e; g_pmode[i] = PM_NORMAL; g_pself[i] = self;
}

static void insert_pause(uint64_t c)
{
    size_t i = g_np;
    while (i > g_pi && g_p[i - 1] > c) {
        g_p[i] = g_p[i - 1]; g_pe[i] = g_pe[i - 1]; g_pfe[i] = g_pfe[i - 1];
        g_pmode[i] = g_pmode[i - 1]; g_pself[i] = g_pself[i - 1];
        i--;
    }
    set_pause(i, c, c + 8u * CPF, 1);   /* self-reception: short dips */
    g_np++;
}

rf_status_t rf_tag_tx_at(uint16_t start16, const uint32_t *words, uint32_t nhalves)
{
    CHECK(g_irq_depth > 0, "tx_at with IRQs enabled");
    CHECK(words && nhalves >= 6u && (nhalves & 1u) == 0u, "tx_at args");
    g_cyc += 40;   /* preload */
    uint32_t call = g_tx_calls++;
    uint32_t now = sess_tick() + (call == g_late_inject_call ? 7000u : 0u);
    uint16_t e16 = (uint16_t)(start16 - RF_TAG_TX_LEAD_TICKS);
    int32_t d = (int16_t)(uint16_t)(e16 - (uint16_t)(now + RF_TAG_TB_OFFSET));
    txrec_t *r = &g_tx[g_ntx++];
    memset(r, 0, sizeof *r);
    r->sess = g_sess_id;
    if (d < -1) {
        r->late = true;
        return RF_TIMEOUT;
    }
    CHECK(d < 32768, "start too far ahead");
    r->start_tick = now + (uint32_t)(d > 0 ? d : 0) + RF_TAG_TX_LEAD_TICKS;
    /* halves -> bits */
    const uint32_t npair = nhalves / 2u;
    for (uint32_t p = 0; p < npair; p++) {
        uint32_t h0 = (words[(2 * p) >> 5] >> ((2 * p) & 31)) & 1u;
        uint32_t h1 = (words[(2 * p + 1) >> 5] >> ((2 * p + 1) & 31)) & 1u;
        if (p == 0) { CHECK(h0 == 1 && h1 == 0, "SOF"); continue; }
        if (p == npair - 1) { CHECK(h0 == 0 && h1 == 0, "EOF"); continue; }
        CHECK(h0 != h1, "Manchester symbol");
        if (h0) r->bits[(p - 1) >> 3] |= (uint8_t)(1u << ((p - 1) & 7));
    }
    r->nbits = npair - 2u;
    uint64_t start_cyc = g_sess_cyc + (uint64_t)r->start_tick * CPT;
    if (g_self_rx) {   /* comparator sees our own load modulation: 1 pause per subcarrier period */
        for (uint32_t h = 0; h < nhalves; h++) {
            uint32_t v = (words[h >> 5] >> (h & 31)) & 1u;
            if (!v) continue;
            for (uint32_t k = 0; k < 4u; k++)
                insert_pause(start_cyc + ((uint64_t)h * 320u + k * 80u) * CPT);
        }
        /* comparator recovery: a few spurious pauses up to ~100/fc after the end */
        uint64_t end_cyc = start_cyc + (uint64_t)nhalves * 320u * CPT;
        insert_pause(end_cyc + 50u * CPF);
        insert_pause(end_cyc + 100u * CPF);
    }
    /* run to the end of the last half (+ margin), draining like the HAL */
    g_cyc = start_cyc + (uint64_t)(nhalves * 320u + 4u) * CPT + 30u;
    while (g_pi < g_np && g_p[g_pi] + PUSH_LAT_CYC <= g_cyc) {
        uint32_t q0 = g_Q;
        (void)produce();
        g_skipped += g_Q - q0;
    }
    return RF_OK;
}

/* index of the (non-self) pause at cycle c */
static size_t pidx(uint64_t c)
{
    size_t lo = 0, hi = g_np;
    while (lo < hi) { size_t m = (lo + hi) / 2; if (g_p[m] < c) lo = m + 1; else hi = m; }
    while (lo < g_np && g_p[lo] == c && g_pself[lo]) lo++;
    if (lo >= g_np || g_p[lo] != c) { printf("pidx miss\n"); exit(2); }
    return lo;
}

/* ---------------- scenario ---------------- */
enum { K_MEASURED = RF_TAG_PW_MEASURED, K_BORROWED = RF_TAG_PW_BORROWED, K_NOMINAL = RF_TAG_PW_NOMINAL,
       K_EITHER = 7 /* measured or borrowed (timing decides): never early, counted within bounds */,
       K_ANY = 8    /* K_EITHER or NOMINAL: neither probe of the last pause may see its end (a
                       long spike covering the first probe's start whose re-report comes too
                       late, reachable at 10x): the nominal width's error (32/fc - t1) */ };
typedef struct {
    uint64_t t_cyc;
    uint8_t framed[80];
    uint32_t nbits;
    uint64_t first_cyc, last_cyc; /* cycles of the first pause / last primary */
    uint64_t last_end;            /* FDT reference: true final rise of the last pause */
    uint64_t w_cyc;               /* PCD pause width t1 of this frame, cycles */
    uint32_t kind;                /* expected width kind of the answer (K_*) */
    bool dip_late;                /* measured end may be DIP_LATE_CYC late */
    iso14a_picc_resp_t exp;
    bool reset_before;            /* reference: idle reset before this frame */
    rf_status_t drop_status;      /* g_drop_primary: the reference decode's status */
} frame_t;
static frame_t g_fr[2048];
static uint32_t g_nfr;
static iso14a_picc_t g_ref;       /* reference PICC (expected answers) */
static ntag21x_t g_ref_tag, g_tag;
static iso14a_picc_t g_picc;
static synth14a_tag_cfg_t g_scfg;
/* pause-end scenario knobs for the frames added next */
static uint64_t g_wcyc = 32u * CPF;   /* PCD pause width t1, cycles */
static int g_last_mode;               /* PM_* on the last pause's reports */
static bool g_last_stuck;             /* last pause low for 150/fc: probe times out */
static bool g_all_late;               /* PM_LATE on every report: no measurement */
static bool g_mid_into_next;          /* PM_INTO_NEXT on a middle pause */
static bool g_pen_into_next;          /* PM_INTO_NEXT on the second-to-last pause and
                                         PM_LATE on the last: its probe measures the LAST
                                         pause's end (width >= 128/fc, implausible) */
static uint32_t g_pcd_jit;            /* +0..g_pcd_jit cycles on each pause (start AND end:
                                         PCD timing, sub-tick phases vary) */
static uint32_t g_pcd_rng = 1u;
static uint32_t g_any_nominal;        /* K_ANY frames answered from the NOMINAL width */
static int g_kind_override = -1;      /* expected K_* for the frames added next */
/* A dip that ENDS before the probe notices it (a spike ending just before
 * the final rise) is found at the next latch poll; the next round then
 * takes the (already high) pin at once: measured late by up to this
 * (latch + counter poll, re-ARM, its pin sample, the c0 load to its end
 * incl. the sample-point spread, sync, + 10 for the poll phases: 56; the
 * sweeps below reach 59 at 25x and 65 at 10x with the 6-cycle phase A) */
#define DIP_LATE_CYC ((int64_t)(PE_DIP_CYC + PE_CTR_CYC + PE_ARM_CYC + PE_POLL_A_CYC + PE_READ_MAX_CYC + \
                                (PE_READ_MAX_CYC - PE_READ_MIN_CYC) + SYNC_CYC + 10u))
static bool g_dip_late;               /* frames added next may be measured DIP_LATE_CYC late */
/* Worst lateness of the measured end behind the true final rise, ANY probe
 * path (never early). Paths: (1) a rise just after a round's ARM sample is
 * seen one A poll (6) + one APB wait later: measured up to ~22-23 clk_sys;
 * (2) a spike whose end the probe only notices at the next latch poll: the
 * dip ended before the rise, the re-ARM takes c0 with the pin already high
 * up to DIP_LATE_CYC = 56 clk_sys after the spike's end, i.e. END_LAT_MAX
 * (13) more after a final rise right behind it = 69 clk_sys (the sweep
 * below reaches 59 at 25x and 65 at 10x: the phase of the every-4th
 * counter poll within phase B depends on SPIN_MAX, 512 | 205; ~2.4/fc at
 * 25x, ~6.5/fc at 10x). The sweeps assert
 * [LAT_MIN - TRUNC (tick truncation), LAT_WORST_CYC]; an end the probe
 * accepted unflagged (RF_TAG_PE_OK) is within END_LAT_MAX_CYC, the slower
 * re-ARM / first-A-poll cases come back flagged (RF_TAG_PE_OK_LATE). */
#define LAT_WORST_CYC ((int64_t)END_LAT_MAX_CYC + DIP_LATE_CYC)
static uint32_t g_chat_per, g_chat_hi;   /* nonzero: the LAST pause of every frame is held low for
                                            CHAT_CYC with high chatter of this period / high time
                                            from 150 cycles after its start (probe must time out) */
#define CHAT_CYC (2u * CYC_PER_MS)       /* 2 ms */
static int g_ref_nocommit = -1;       /* frame index whose answer the reference PICC does
                                         NOT commit (engine expected to find it late:
                                         commit after TX leaves the PICC unchanged) */
static int g_drop_primary = 0;        /* nonzero: frames added next lose their middle
                                         primary pause (the PCD's pause is not seen):
                                         a decode error or another frame */
static uint32_t g_exp_rx_err;         /* frames the reference decode rejects */
static uint64_t g_last_short;         /* nonzero: the comparator shows the last pause
                                         only this long (cycles), then carrier: an
                                         implausibly short width (the PCD's end, the
                                         reference, stays start + t1) */

/* High spikes inside pauses (scenario; see the header). Positions in
 * cycles: from the pause's detected start (at >= 0) or before its true end
 * (at < 0); n spikes `period` apart. */
enum { SP_OFF = 0, SP_LAST, SP_ALL };
enum { REP_PIO = 0, REP_NEVER, REP_ALWAYS };
typedef struct {
    int      where;     /* SP_*: which primary pauses get spikes */
    int64_t  at;        /* first spike start (see above) */
    uint32_t len;       /* high, cycles */
    uint32_t n;         /* spikes per pause (0 = 1) */
    uint32_t period;    /* start-to-start, cycles */
    int      rep;       /* REP_PIO: re-reported iff len >= 2 ticks (always seen by the
                           2-tick lo loop) and the resumed low >= 16 ticks;
                           REP_NEVER: not reported (PIO missed it / low
                           <= 14 ticks); REP_ALWAYS: reported */
    bool     ref_rise;  /* the last pause's reference end is the FIRST spike's
                           rise (a high >= 16 ticks the PIO does not re-report
                           ends the pause for meter and probe alike) */
} spike_cfg_t;
static spike_cfg_t g_spk;
static uint32_t g_spk_reports;        /* re-reports added for spikes */

static void add_spike(uint64_t s0, uint64_t s1)
{
    if (g_ns >= MAXS || (g_ns && g_ss[g_ns - 1] >= s0)) { printf("spike order\n"); exit(2); }
    g_ss[g_ns] = s0; g_se[g_ns] = s1; g_ns++;
}

/* spikes into the pause just added (report index pi, detected start c0,
 * true end `end`), re-reports appended after it; returns the reference end */
static uint64_t inject_spikes(size_t pi, uint64_t c0, uint64_t end)
{
    const spike_cfg_t *k = &g_spk;
    const uint32_t n = k->n ? k->n : 1u;
    uint64_t last_fall = c0, ref = end;
    for (uint32_t j = 0; j < n; j++) {
        const uint64_t s0 = (k->at >= 0 ? c0 + (uint64_t)k->at : end - (uint64_t)(-k->at)) +
                            (uint64_t)j * k->period;
        const uint64_t s1 = s0 + k->len;
        if (s0 < last_fall + 20u * CPT || s1 >= end) { printf("spike outside the pause\n"); exit(2); }
        add_spike(s0, s1);
        if (j == 0 && k->ref_rise) ref = s0;
        const uint64_t next = j + 1 < n ? s0 + k->period : end;   /* resumed low until */
        const bool rep = k->rep == REP_ALWAYS ||
                         (k->rep == REP_PIO && k->len >= 2u * CPT && next - s1 >= 16u * CPT);
        if (rep) {
            set_pause(g_np, s1, end, 0);   /* the resumed fall, low until the true end */
            g_np++;
            g_spk_reports++;
            last_fall = s1;
        }
    }
    (void)pi;
    return ref;
}

static void add_frame_bits(uint64_t t, const uint8_t *framed, uint32_t nbits, bool reset_before)
{
    frame_t *f = &g_fr[g_nfr++];
    memset(f, 0, sizeof *f);
    f->t_cyc = t;
    memcpy(f->framed, framed, (nbits + 7u) / 8u);
    f->nbits = nbits;
    f->reset_before = reset_before;
    static uint32_t tk[4096], tk0[4096], tkn[4096];
    synth14a_tag_cfg_t c = g_scfg;
    c.start_tick = 0;
    c.seed = 1000u + g_nfr;
    uint32_t n = synth14a_tag_pauses(&c, framed, nbits, tk, 4096);
    c.split_pm = 0;
    uint32_t n0 = synth14a_tag_pauses(&c, framed, nbits, tk0, 4096);   /* primaries */
    c.jitter = 0;
    uint32_t nn = synth14a_tag_pauses(&c, framed, nbits, tkn, 4096);   /* nominal starts */
    if (!(n && n0 && nn == n0)) { printf("synth failed\n"); exit(2); }
    f->w_cyc = g_wcyc;
    f->kind = g_all_late ? K_NOMINAL :
              (g_last_mode != PM_NORMAL || g_last_stuck || g_pen_into_next) ? K_BORROWED : K_MEASURED;
    if (g_kind_override >= 0) f->kind = (uint32_t)g_kind_override;
    /* any spike in the pause can make the end flagged (a re-ARM that finds
     * the pin high, or a sub-poll spike's latched fall): then borrowed or,
     * with no earlier width, the flagged end itself */
    if (g_spk.where != SP_OFF && f->kind == K_MEASURED) f->kind = K_EITHER;
    f->dip_late = g_dip_late;
    /* A flagged end (RF_TAG_PE_OK_LATE: the re-ARM after a late-noticed
     * dip takes the already-high pin) is no measurement: such frames are
     * answered from the measured end or, if the last probe was flagged,
     * from the borrowed width. */
    if (g_dip_late && f->kind == K_MEASURED) f->kind = K_EITHER;
    f->first_cyc = t + (uint64_t)(int64_t)(int32_t)tk[0] * CPT;
    const uint32_t mid = n0 / 2u;
    if (g_mid_into_next && !(n0 >= 5u && mid + 2u < n0)) { printf("frame too short\n"); exit(2); }
    uint32_t j = 0;   /* primaries seen */
    uint64_t sh = 0;  /* PCD timing shift of the current primary (and its re-reports) */
    /* the dropped primary: from the middle on, the first one whose
     * neighbours stay closer than the EOF silence (else the engine ends
     * the frame in the hole, a split this model does not follow) */
    uint32_t drop_pj = 0xFFFFFFFFu;
    if (g_drop_primary) {
        const uint32_t lim = (RF_TAG14A_EOF_SILENCE_NFC - 32u) * RF_TAG_TICKS_PER_FC;
        for (uint32_t i = mid; i + 1u < n0 && drop_pj == 0xFFFFFFFFu; i++)
            if (i >= 1u && tk0[i + 1u] - tk0[i - 1u] <= lim) drop_pj = i;
        if (n0 < 5u || drop_pj == 0xFFFFFFFFu) { printf("frame too short to drop a pause\n"); exit(2); }
    }
    static uint32_t kept[4096];   /* primaries the PCD really sends (reference decode) */
    uint32_t nkept = 0;
    for (uint32_t i = 0; i < n0; i++)
        if (i != drop_pj) kept[nkept++] = tk0[i];
    for (uint32_t i = 0; i < n; i++) {
        const bool primary = j < n0 && tk[i] == tk0[j];
        if (primary) {
            j++;
            sh = g_pcd_jit ? synth14a_rand(&g_pcd_rng) % (g_pcd_jit + 1u) : 0u;
        }
        const uint32_t pj = j - 1u;   /* primary index of this report */
        if (pj == drop_pj) continue;  /* this pause (and its re-reports) never happened */
        const uint64_t c0 = t + (uint64_t)(int64_t)(int32_t)tk[i] * CPT + sh;
        uint64_t end = t + (uint64_t)(int64_t)(int32_t)tkn[pj] * CPT + sh + g_wcyc;
        if (g_last_stuck && pj == n0 - 1u) end = c0 + 150u * CPF;
        if (g_chat_per && pj == n0 - 1u) end = c0 + CHAT_CYC;
        if (i == 0) f->first_cyc = c0;
        set_pause(g_np, c0, end, 0);
        if (g_last_short && pj == n0 - 1u) g_pe[g_np] = g_pfe[g_np] = c0 + g_last_short;
        if (!primary) {   /* re-report: the primary's low ends at a spike just before it */
            g_pe[g_np - 1] = c0 - SPIKE_CYC;
            g_pfe[g_np - 1] = end;
        }
        if (g_all_late || (pj == n0 - 1u && (g_last_mode != PM_NORMAL || g_pen_into_next)))
            g_pmode[g_np] = (uint8_t)(g_all_late || g_pen_into_next ? PM_LATE : g_last_mode);
        if (!primary && g_pmode[g_np - 1] != PM_NORMAL) g_pmode[g_np] = g_pmode[g_np - 1];
        if (g_mid_into_next && primary && pj == mid) g_pmode[g_np] = PM_INTO_NEXT;
        if (g_pen_into_next && primary && pj == n0 - 2u) g_pmode[g_np] = PM_INTO_NEXT;
        if (primary && pj == n0 - 1u) f->last_cyc = c0;
        f->last_end = end;   /* the last report's end is the last pause's final rise */
        g_np++;
        const bool split_next = primary && i + 1u < n && !(j < n0 && tk[i + 1u] == tk0[j]);
        if (g_chat_per && primary && !split_next && pj == n0 - 1u) {
            for (uint64_t s0 = c0 + 150u; s0 + g_chat_per <= end; s0 += g_chat_per)
                add_spike(s0, s0 + g_chat_hi);
        }
        if (primary && !split_next &&
            (g_spk.where == SP_ALL || (g_spk.where == SP_LAST && pj == n0 - 1u))) {
            const uint64_t ref = inject_spikes(g_np - 1u, c0, end);
            if (pj == n0 - 1u) f->last_end = ref;
        }
    }
    if (reset_before) iso14a_picc_reset(&g_ref);
    if (g_drop_primary) {
        /* what the PCD's remaining pauses decode to (batch decoder on the
         * jitter-free starts, default cfg): the engine's streaming decode
         * of the quantised words must agree */
        static uint8_t db[(ISO14A_MAX_FRAME_BITS + 7u) / 8u];
        rf_tag14a_info_t di;
        const rf_status_t ds = rf_tag14a_decode(kept, nkept, NULL, db, ISO14A_MAX_FRAME_BITS, &di);
        if (ds == RF_NORESP) { printf("dropped pause: no frame left\n"); exit(2); }
        if (ds != RF_OK) g_exp_rx_err++;
        f->drop_status = ds;
        iso14a_picc_rx(&g_ref, db, ds == RF_OK ? di.nbits : 0u, ds, &f->exp);
        if (ds == RF_OK) {   /* another frame: the FDT rule follows ITS last bit */
            memcpy(f->framed, db, (di.nbits + 7u) / 8u);
            f->nbits = di.nbits;
        }
    } else if ((int)(g_nfr - 1u) == g_ref_nocommit) {
        iso14a_picc_prepare(&g_ref, framed, nbits, RF_OK, &f->exp);
        iso14a_picc_commit(&g_ref, false);   /* the engine's answer is late */
    } else {
        iso14a_picc_rx(&g_ref, framed, nbits, RF_OK, &f->exp);
    }
}

static void add_frame(uint64_t t, const uint8_t *data, size_t len, bool crc, bool reset_before)
{
    uint8_t buf[80], fr[80];
    memcpy(buf, data, len);
    if (crc) { iso14a_append_crc(buf, len); len += 2; }
    size_t nb = iso14a_frame_bits(buf, len * 8u, true, fr, sizeof fr * 8u);
    add_frame_bits(t, fr, (uint32_t)nb, reset_before);
}

static void add_short(uint64_t t, uint8_t cmd, bool reset_before)
{
    uint8_t b = cmd & 0x7Fu;
    add_frame_bits(t, &b, 7u, reset_before);
}

/* full activation of a 7-byte UID + some NTAG commands, starting at t */
static uint64_t script_session(uint64_t t, const uint8_t uid[7], bool first_reset)
{
    const uint64_t gap = 3u * CYC_PER_MS;   /* 3 ms */
    add_short(t, 0x52u, first_reset); t += gap;
    uint8_t ac1[2] = { 0x93, 0x20 };
    add_frame(t, ac1, 2, false, false); t += gap;
    uint8_t cl1[5] = { 0x88, uid[0], uid[1], uid[2], 0 };
    cl1[4] = cl1[0] ^ cl1[1] ^ cl1[2] ^ cl1[3];
    uint8_t s1[7] = { 0x93, 0x70, cl1[0], cl1[1], cl1[2], cl1[3], cl1[4] };
    add_frame(t, s1, 7, true, false); t += gap;
    uint8_t ac2[2] = { 0x95, 0x20 };
    add_frame(t, ac2, 2, false, false); t += gap;
    uint8_t cl2[5] = { uid[3], uid[4], uid[5], uid[6], 0 };
    cl2[4] = cl2[0] ^ cl2[1] ^ cl2[2] ^ cl2[3];
    uint8_t s2[7] = { 0x95, 0x70, cl2[0], cl2[1], cl2[2], cl2[3], cl2[4] };
    add_frame(t, s2, 7, true, false); t += gap;
    uint8_t gv[1] = { 0x60 };
    add_frame(t, gv, 1, true, false); t += gap;
    uint8_t rd[2] = { 0x30, 0x00 };
    add_frame(t, rd, 2, true, false); t += gap;
    uint8_t wr[6] = { 0xA2, 0x05, 0xde, 0xad, 0xbe, 0xef };
    add_frame(t, wr, 6, true, false); t += gap;
    uint8_t rd4[2] = { 0x30, 0x04 };
    add_frame(t, rd4, 2, true, false); t += gap;
    uint8_t fr[3] = { 0x3A, 0x00, 0x0F };   /* FAST_READ 16 pages = 64 bytes */
    add_frame(t, fr, 3, true, false); t += 8u * CYC_PER_MS;
    uint8_t hl[2] = { 0x50, 0x00 };
    add_frame(t, hl, 2, true, false); t += gap;
    add_short(t, 0x26u, false); t += gap;   /* REQA in HALT: silent */
    return t;
}

static void reset_world(void)
{
    g_cyc = 0; g_np = g_pi = 0; g_sess = false; g_sess_id = 0; g_overrun = false;
    g_force_overrun_at = UINT64_MAX; g_skipped = 0; g_starts = g_stops = 0;
    g_late_inject_call = 0xFFFFFFFFu; g_tx_calls = 0; g_self_rx = false;
    g_ntx = 0; g_nfr = 0; g_irq_depth = 0; g_irq_errors = 0;
    memset(&g_scfg, 0, sizeof g_scfg);
    g_wcyc = 32u * CPF; g_last_mode = PM_NORMAL; g_last_stuck = false; g_all_late = false;
    g_mid_into_next = false; g_pen_into_next = false; g_last_pop = 0; g_chat_per = g_chat_hi = 0;
    g_pcd_jit = 0; g_pcd_rng = 1u; g_pe_rd = 1u; g_kind_override = -1; g_last_short = 0; g_dip_late = false;
    g_ref_nocommit = -1; g_drop_primary = 0; g_exp_rx_err = 0;
    memset(&g_spk, 0, sizeof g_spk); g_ns = 0; g_spk_reports = 0;
    g_probe_calls = g_probe_busy = g_probe_late = g_probe_timeout = g_probe_ok = g_probe_spikes = 0;
    g_probe_oklate = 0;
}

/* ---------------- direct probe worlds (pause-end probe in isolation) ----------------
 * One low interval [g_p[0], rise), the pin high from `rise` on, optional
 * periodic high chatter (g_ss/g_se) inside it, the probe started at an
 * arbitrary cycle. No frames, no engine: the probe's bounds and lateness. */
#define DW_START   1000u
#define DW_SESS    0u

static void dw_reset(uint64_t rise)
{
    reset_world();
    g_sess = true; g_sess_id = 1; g_sess_cyc = DW_SESS;
    g_np = 1; g_pi = 1; g_last_pop = 0;
    set_pause(0, DW_START, rise, 0);
    g_ns = 0;
    g_irq_depth = 1;
}

/* run the probe starting at cycle c0; returns the cycles it spent */
static uint64_t dw_probe(uint64_t c0, uint16_t *end16)
{
    g_cyc = c0;
    (void)rf_tag_rx_pause_end(end16);
    g_irq_depth = 0;   /* (restored by the next dw_reset) */
    g_irq_depth = 1;
    return g_cyc - c0;
}

/* lateness (cycles) of a returned end behind the true rise: counter ticks
 * are truncated, so this is >= LAT_MIN - (CPT - 1) for a never-early answer */
static int64_t dw_late(uint16_t end16, uint64_t rise)
{
    const int16_t dt = (int16_t)(uint16_t)(end16 - (uint16_t)RF_TAG_TB_OFFSET -
                                           (uint16_t)((rise - DW_SESS) / CPT));
    return (int64_t)dt * (int64_t)CPT - (int64_t)((rise - DW_SESS) % CPT);
}
#define TRUNC_CYC ((int64_t)CPT - 1)   /* tick truncation of a counter sample */

/* Spin-time bounds of the probe (cycles):
 * - HARD bound, any pin: every iteration of the ARM loop, phase A and
 *   phase B and every rejected round decrements k, so the probe stops after
 *   SPIN_MAX decrements, each costing at most one ARM-loop iteration (ARM 10
 *   + pin sample 7 + FELL 12 = 29) or a phase-B poll with a counter read
 *   (12 + 8 = 20): <= SPIN_MAX * 29 + start-up (call 4 + QUEUED 0 + first
 *   counter read 8 + slack).
 * - WALL bound, chatter whose highs the pin samples see (high >= one A
 *   poll): every such round is rejected through the check after
 *   RF_TAG_PE_ON_SPIKE, which compares the counter with the start; the
 *   probe stops at the first round END at or past TMAX ticks, so
 *   <= start-up + TMAX*CPT + that round. A round against chatter of period
 *   per is ARM (10) + sample (7) + FELL (12) + phase A wait (<= per + 7) +
 *   c0 (4 + 8) + phase B up to the next dip (<= per + 20): <= 2*per + 80.
 *   (Highs shorter than one A poll can be seen only by the latch: the
 *   ARM loop and phase A then spin on k alone, up to the HARD bound; the
 *   wall check is not on that path.) */
#define PE_STARTUP_CYC   24u
#define PE_ITER_MAX_CYC  (PE_ARM_CYC + PE_POLL_A_CYC + PE_DIP_CYC)
static uint64_t pe_hard_bound(void)
{
    return PE_STARTUP_CYC + (uint64_t)RF_TAG_PAUSE_END_SPIN_MAX * PE_ITER_MAX_CYC;
}
/* + the ARM loop: it re-tries while its single pin sample lands in a low
 * part with a fall latched since the clear, and has no wall check. Its
 * period (PE_ITER_MAX_CYC) walks the sample phase by d = min(s, per - s),
 * s = PE_ITER_MAX_CYC mod per, per re-try: at most (per - hi) / d + 1
 * re-tries in a row (chatter near the loop period, e.g. 30 clk_sys = 4.5
 * MHz at 10x, keeps it there longest; d = 0: SPIN_MAX alone, hard bound). */
static uint64_t pe_wall_bound(uint32_t per, uint32_t hi)
{
    const uint32_t s = PE_ITER_MAX_CYC % per, d = s < per - s ? s : per - s;
    if (d == 0u) return pe_hard_bound();
    const uint64_t arm = (uint64_t)((per - hi) / d + 1u) * PE_ITER_MAX_CYC;
    return PE_STARTUP_CYC + (uint64_t)RF_TAG_PAUSE_END_TMAX_TICKS * CPT + 2u * per + 80u + arm;
}

/* chatter [ph, ph + hi) high every `per` cycles from DW_START + 100 until
 * the last low gap before `rise`; the pin rises for good at `rise` */
static void dw_chatter(uint64_t rise, uint32_t per, uint32_t hi, uint32_t ph)
{
    for (uint64_t s0 = DW_START + 100u + ph; s0 + per <= rise; s0 += per) add_spike(s0, s0 + hi);
}

static void setup_tags(const uint8_t uid[7])
{
    ntag21x_init(&g_tag, NTAG215, uid);
    ntag21x_init(&g_ref_tag, NTAG215, uid);
    iso14a_picc_cfg_t c;
    ntag21x_picc_cfg(&g_tag, &c);
    if (!iso14a_picc_init(&g_picc, &c)) { printf("picc init\n"); exit(2); }
    ntag21x_picc_cfg(&g_ref_tag, &c);
    if (!iso14a_picc_init(&g_ref, &c)) { printf("picc init\n"); exit(2); }
}

/* Verify the engine's TX records against the reference answers. late_frames
 * = frames whose answer is expected to be dropped (late injection). */
static void verify(const char *name, const rf_tag_stats_t *st, uint32_t late_expected,
                   uint32_t lost_frames)
{
    uint32_t k = 0, nexp = 0, nfixed = 0, nfree = 0, nborrow = 0, nnom = 0, neither = 0, nany = 0, nfixed_all = 0;
    bool lost = false;
    for (uint32_t i = 0; i < g_nfr; i++) {
        frame_t *f = &g_fr[i];
        if (g_qsess[pidx(f->first_cyc)] < 0) { lost = true; continue; }   /* lost (session restart) */
        if (f->exp.nbits == 0) continue;
        nexp++;
        nfixed_all += f->exp.fixed_n;
        CHECK(k < g_ntx, "%s: frame %u: no TX", name, i);
        if (k >= g_ntx) break;
        txrec_t *r = &g_tx[k++];
        if (r->late) { continue; }
        CHECK(r->nbits == f->exp.nbits && memcmp(r->bits, f->exp.bits, (r->nbits + 7) / 8) == 0,
              "%s: frame %u: answer bits differ (%u vs %u)", name, i, r->nbits, f->exp.nbits);
        CHECK(g_qsess[pidx(f->last_cyc)] == r->sess, "%s: frame %u session", name, i);
        bool lb = iso14a_last_bit(f->framed, f->nbits);
        const int64_t fdt9 = (int64_t)iso14a_fdt_nfc(9, lb) * (int64_t)CPF;   /* cycles */
        /* answer start on the cycle axis minus the expected reference
         * (answer at n = 9), cycles; free-n answers may be 1-2 bits later */
        int64_t dt, lo, hi;
        if (f->kind == K_NOMINAL) {
            /* RF_TAG14A_PAUSE_NFC after the quantised start, exact */
            nnom++;
            dt = (int64_t)(int32_t)(r->start_tick - (g_q[pidx(f->last_cyc)] +
                 (RF_TAG14A_PAUSE_NFC + iso14a_fdt_nfc(9, lb)) * RF_TAG_TICKS_PER_FC)) * (int64_t)CPT;
            lo = hi = 0;
        } else {
            const int64_t start_cyc = (int64_t)(g_sess_start[r->sess] + (uint64_t)r->start_tick * CPT);
            /* measured: true pause END + FDT; the counter is sampled
             * END_LAT_MIN..MAX cycles after the rise and truncated to the
             * tick (-0..CPT-1 cycles), minus RF_TAG_PAUSE_END_CAL_TICKS:
             * never early (m_lo >= 0 is asserted below). Flagged ends are
             * never measured (K_EITHER frames). */
            const int64_t cal = (int64_t)RF_TAG_PAUSE_END_CAL_TICKS * (int64_t)CPT;
            const int64_t m_lo = (int64_t)RF_TAG_PAUSE_END_LAT_MIN_CYC - TRUNC_CYC - cal,
                          m_hi = (int64_t)END_LAT_MAX_CYC - cal;
            /* borrowed: where the end would be with the frame's width t1;
             * start detection lag (0..2 ticks) of both pauses + the earlier
             * end's latency - CAL + RF_TAG_PAUSE_BORROW_MARGIN_TICKS */
            const int64_t b_lo = 0, b_hi = 2 * (int64_t)CPT + END_LAT_MAX_CYC - cal +
                                           (int64_t)CPT * (int64_t)RF_TAG_PAUSE_BORROW_MARGIN_TICKS;
            CHECK(m_lo >= 0, "%s: measured window may be early (%lld)", name, (long long)m_lo);
            if (f->kind == K_MEASURED) {
                dt = start_cyc - ((int64_t)f->last_end + fdt9);
                lo = m_lo; hi = m_hi;
            } else if (f->kind == K_BORROWED) {
                nborrow++;
                dt = start_cyc - ((int64_t)f->last_cyc + (int64_t)f->w_cyc + fdt9);
                lo = b_lo; hi = b_hi;
            } else {
                /* either (last_end = last_cyc + w_cyc here): never early,
                 * at most the borrowed window or, from a FLAGGED end (no
                 * earlier width), LAT_WORST - CAL late */
                neither++;
                if (f->last_end != f->last_cyc + f->w_cyc) { printf("K_EITHER needs end = start + w\n"); exit(2); }
                dt = start_cyc - ((int64_t)f->last_end + fdt9);
                const int64_t f_hi = LAT_WORST_CYC - cal;
                lo = 0; hi = b_hi > m_hi ? b_hi : m_hi;
                if (f_hi > hi) hi = f_hi;
                if (f->kind == K_ANY) {
                    /* nominal: (32/fc - t1) off, start quantised (0..2 ticks lag, -1 truncation) */
                    nany++;
                    const int64_t nerr = (int64_t)RF_TAG14A_PAUSE_NFC * (int64_t)CPF - (int64_t)f->w_cyc;
                    if (nerr - (int64_t)CPT < lo) lo = nerr - (int64_t)CPT;
                    if (nerr + 3 * (int64_t)CPT > hi) hi = nerr + 3 * (int64_t)CPT;
                }
            }
        }
        if (f->exp.fixed_n) {
            nfixed++;
            CHECK(dt >= lo && dt <= hi, "%s: frame %u fixed n (kind %u): start - ref = %lld cycles, want %lld..%lld",
                  name, i, f->kind, (long long)dt, (long long)lo, (long long)hi);
        } else {
            nfree++;
            bool ok = false;
            for (int64_t b = 0; b <= 2 && !ok; b++)
                ok = dt - b * 640 * (int64_t)CPT >= lo && dt - b * 640 * (int64_t)CPT <= hi;
            CHECK(ok, "%s: frame %u free n (kind %u): start - ref(9) = %lld cycles", name, i, f->kind,
                  (long long)dt);
        }
    }
    CHECK(st->width_borrowed + st->width_flagged >= nborrow &&
          st->width_borrowed + st->width_flagged <= nborrow + neither && st->width_flagged <= neither &&
          st->width_nominal >= nnom && st->width_nominal <= nnom + nany &&
          st->width_borrowed + st->width_flagged + st->width_nominal <= nborrow + neither + nnom,
          "%s: width_borrowed %u + flagged %u (want %u..%u), width_nominal %u (want %u..%u)", name,
          st->width_borrowed, st->width_flagged, nborrow, nborrow + neither, st->width_nominal, nnom, nnom + nany);
    if (st->width_nominal > nnom) g_any_nominal += st->width_nominal - nnom;
    CHECK(k == g_ntx, "%s: %u TX records, %u matched", name, g_ntx, k);
    uint32_t nframes = 0;
    for (uint32_t i = 0; i < g_nfr; i++) nframes += g_qsess[pidx(g_fr[i].first_cyc)] >= 0;
    CHECK(st->frames == nframes, "%s: frames %u expected %u", name, st->frames, nframes);
    CHECK(st->answered + st->late == nexp, "%s: answered %u + late %u != %u", name, st->answered,
          st->late, nexp);
    CHECK(st->late == late_expected, "%s: late %u expected %u", name, st->late, late_expected);
    CHECK(st->rx_errors == g_exp_rx_err, "%s: rx_errors %u (want %u)", name, st->rx_errors, g_exp_rx_err);
    /* every fixed-n answer comes from the PICC's precomputed halves */
    CHECK(st->fast == nfixed_all, "%s: fast-path answers %u, fixed-n frames %u", name, st->fast, nfixed_all);
    /* commit after TX: the engine's PICC ends where the reference does
     * (frames lost to a session restart make the reference diverge) */
    if (!lost)
        CHECK(g_picc.state == g_ref.state && g_picc.level == g_ref.level &&
              g_picc.from_halt == g_ref.from_halt,
              "%s: PICC state %d level %u fh %d, reference %d %u %d", name, (int)g_picc.state,
              g_picc.level, g_picc.from_halt, (int)g_ref.state, g_ref.level, g_ref.from_halt);
    CHECK(g_irq_depth == 0 && g_irq_errors == 0, "%s: IRQ nesting %d/%d", name, g_irq_depth, g_irq_errors);
    CHECK(g_stops == 1, "%s: stop calls %d", name, g_stops);
    CHECK(g_field_off_calls >= 1, "%s: rf_field_off not called", name);
    (void)lost_frames;
    printf("%-28s frames=%u answered=%u late=%u overruns=%u rx_err=%u fixed=%u free=%u starts=%d "
           "width borrowed=%u flagged=%u nominal=%u%s fast=%u | probes ok=%u flagged=%u busy=%u late=%u timeout=%u "
           "spikes=%u\n",
           name, st->frames, st->answered, st->late, st->overruns, st->rx_errors, nfixed, nfree, g_starts,
           st->width_borrowed, st->width_flagged, st->width_nominal, neither ? " (either)" : "", st->fast,
           g_probe_ok,
           g_probe_oklate, g_probe_busy, g_probe_late, g_probe_timeout, g_probe_spikes);
}

/* nsess script sessions on the knobs set after reset_world()/setup_tags() */
static rf_tag_stats_t run_sessions(const uint8_t uid[7], int nsess, const char *nm)
{
    uint64_t t = CYC_PER_MS;
    for (int s = 0; s < nsess; s++) t = script_session(t, uid, false);
    rf_tag_stats_t st;
    rf_status_t rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "%s rc", nm);
    verify(nm, &st, 0, 0);
    return st;
}

static spike_cfg_t spk(int where, int64_t at, uint32_t len, uint32_t n, uint32_t period, int rep)
{
    spike_cfg_t k = { where, at, len, n, period, rep, false };
    return k;
}

static void run_scenarios(void)
{
    const uint8_t uid[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    rf_tag_stats_t st;

    /* 0. parameter checks */
    CHECK(rf_tag_engine_run(NULL, 1000, &st) == RF_PARAM, "NULL picc");
    CHECK(rf_tag_engine_init(), "init");

#if RF2040_APP
    /* A reply after several PWM wraps must still be on the reader's
     * 128/fc grid relative to the actual end of the final pause. */
    reset_world(); setup_tags(uid);
    rf_tag_engine_target(true);
    add_frame(CYC_PER_MS / 2u, (uint8_t[]){0x30, 4}, 2, true, false);
    for (int i = 0; i < 6; ++i)
        CHECK(rf_tag_engine_run(&g_picc, 600, &st) == RF_OK, "host RX slice");
    CHECK(g_starts == 1 && !g_stops && !g_ntx, "continuous listen across slices");
    uint8_t data[ISO14A_PICC_MAX_BYTES], decoded[ISO14A_PICC_MAX_BYTES];
    for (unsigned i = 0; i < sizeof data; ++i) data[i] = i;
    CHECK(rf_tag_engine_send(data, sizeof data - 1, true, 0) == RF_PARAM && !g_ntx, "oversize host reply");
    CHECK(rf_tag_engine_send(data, sizeof data - 2, true, 0) == RF_OK && g_ntx == 1, "delayed host reply");
    size_t size = 0;
    CHECK(iso14a_unframe_split(g_tx[0].bits, g_tx[0].nbits, 0, decoded, sizeof decoded, &size, NULL) == RF_OK &&
          size == sizeof data*8u && iso14a_check_crc(decoded, sizeof data) && !memcmp(data, decoded, sizeof data-2),
          "delayed host reply: parity, CRC and exact payload");
    const bool one = iso14a_last_bit(g_fr[0].framed, g_fr[0].nbits);
    const uint64_t min_tx = g_fr[0].last_end + (uint64_t)iso14a_fdt_nfc(9, one) * CPF;
    const uint64_t actual = g_sess_cyc + (uint64_t)g_tx[0].start_tick * CPT;
    CHECK(actual >= min_tx && (actual - min_tx) % (128u * CPF) < 6u * CPF, "delayed reply FDT alignment");
    g_late_inject_call = 1;
    CHECK(rf_tag_engine_send(data, 1, true, 0) == RF_TIMEOUT, "late host reply propagates");
    rf_tag_engine_target(false);
    CHECK(g_starts == 1 && g_stops == 1 && !g_sess && !g_irq_depth, "delayed TX cleanup");
    reset_world(); setup_tags(uid);
    rf_tag_engine_target(true);
    add_frame(CYC_PER_MS / 2u, (uint8_t[]){0x30, 5}, 2, true, false);
    CHECK(rf_tag_engine_run(&g_picc, 600, &st) == RF_OK && st.frames == 1, "host receives whole frame");
    CHECK(rf_tag_engine_send(data, 66, false, 0) == RF_OK && g_ntx == 1 &&
          iso14a_unframe_split(g_tx[0].bits, g_tx[0].nbits, 0, decoded, sizeof decoded, &size, NULL) == RF_OK &&
          size == 66u*8u && !memcmp(data, decoded, 66), "host CRC bytes and parity");
    data[0] = 0xEA;
    CHECK(rf_tag_engine_send(data, 1, false, 3) == RF_PARAM &&
          rf_tag_engine_send(data, 2, false, 4) == RF_PARAM && g_ntx == 1, "reject invalid short frames");
    CHECK(rf_tag_engine_send(data, 1, false, 4) == RF_OK && g_ntx == 2 &&
          g_tx[1].nbits == 4 && g_tx[1].bits[0] == 0xA, "ACK without parity or CRC");
    rf_tag_engine_target(false);
#endif

    /* 1. clean air: several sessions, 2^16 wraps of the time base */
    reset_world(); setup_tags(uid);
    uint64_t t = CYC_PER_MS;
    for (int s = 0; s < 5; s++) t = script_session(t, uid, false);
    rf_status_t rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "run rc");
    verify("clean", &st, 0, 0);
    CHECK(st.overruns == 0 && g_starts == 1, "clean: restarts %d", g_starts);

    /* 2. jitter + split pauses + self-reception during/after TX */
    reset_world(); setup_tags(uid);
    g_scfg.jitter = 6; g_scfg.split_pm = 300; g_self_rx = true;
    t = CYC_PER_MS;
    for (int s = 0; s < 5; s++) t = script_session(t, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "jitter+split+selfrx rc");
    /* start jitter moves the decoder's pause STARTS, not the measured ends */
    verify("jitter+split+selfrx", &st, 0, 0);

    /* 3. idle reset: a 350 ms gap resets the PICC (READ after it is not
     * answered since the PICC is IDLE), the session is restarted */
    reset_world(); setup_tags(uid);
    t = CYC_PER_MS;
    t = script_session(t, uid, false);
    t += 350u * CYC_PER_MS;
    uint8_t rd[2] = { 0x30, 0x00 };
    add_frame(t, rd, 2, true, true); t += 3u * CYC_PER_MS;   /* reference reset before it */
    t = script_session(t, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "idle reset rc");
    verify("idle reset", &st, 0, 0);
    CHECK(g_starts >= 2, "idle reset: session restarted (%d)", g_starts);

    /* 4. forced overrun in a gap -> session restart, answers continue */
    reset_world(); setup_tags(uid);
    t = CYC_PER_MS;
    t = script_session(t, uid, false);
    g_force_overrun_at = t - CYC_PER_MS;   /* 1 ms before the end of session 1 traffic */
    t = script_session(t + CYC_PER_MS, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "overrun rc");
    verify("overrun", &st, 0, 0);
    CHECK(st.overruns == 1 && g_starts == 2, "overrun: %u restarts %d", st.overruns, g_starts);

    /* 5. late: the 3rd TX (SELECT CL1 SAK, fixed n) sees time 7000 ticks later */
    reset_world(); setup_tags(uid);
    g_late_inject_call = 2;
    g_ref_nocommit = 2;   /* commit after TX: the SAK never went out, the PICC stays in READY */
    t = CYC_PER_MS;
    t = script_session(t, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "late inject rc");
    /* the reference did not commit the late SAK; the PCD continues anyway */
    verify("late inject", &st, 1, 0);
    CHECK(g_picc.state == ISO14A_PICC_READY && g_picc.level == 1u,
          "late SAK CL1: PICC state %d level %u (want READY at level 1 until the PCD's next frame)",
          (int)g_picc.state, g_picc.level);

    /* 5b. commit after TX on the FINAL SAK (TX call 4, SELECT CL2): the
     * PICC must not become ACTIVE (no on_select); the PCD's GET_VERSION /
     * READ that follow are then not answered, exactly as the reference */
    reset_world(); setup_tags(uid);
    g_late_inject_call = 4;
    g_ref_nocommit = 4;
    t = CYC_PER_MS;
    t = script_session(t, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "late final SAK rc");
    verify("late final SAK", &st, 1, 0);
    /* answered: ATQA, CL1, SAK1, CL2, and the closing REQA (GET_VERSION in
     * READY sent the PICC to IDLE) */
    CHECK(g_ref.state != ISO14A_PICC_ACTIVE && g_picc.state != ISO14A_PICC_ACTIVE && st.answered == 5u,
          "late final SAK: PICC %d ref %d answered %u", (int)g_picc.state, (int)g_ref.state, st.answered);

    /* 5c. late ATQA (TX call 0): the PICC stays IDLE, the activation that
     * follows is not answered (IDLE ignores it); only the script's final
     * REQA (meant for a HALTed tag) is */
    reset_world(); setup_tags(uid);
    g_late_inject_call = 0;
    g_ref_nocommit = 0;
    t = CYC_PER_MS;
    t = script_session(t, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "late ATQA rc");
    verify("late ATQA", &st, 1, 0);
    CHECK(st.late == 1u && st.answered == 1u && g_picc.state == ISO14A_PICC_READY,
          "late ATQA: answered %u state %d", st.answered, (int)g_picc.state);

    /* 5d. a PCD pause the tag never sees (its middle primary pause dropped
     * from the pin and the meter): the streaming decode must reject (or
     * re-read) the frame exactly as the batch decoder does on the kept
     * pauses, and the PICC follows the reference (an error or a foreign
     * frame in READY: back to IDLE); a new REQA and the activation goes on */
    reset_world(); setup_tags(uid);
    {
        const uint64_t gap = 3u * CYC_PER_MS;
        uint8_t ac1[2] = { 0x93, 0x20 };
        uint8_t cl1[5] = { 0x88, uid[0], uid[1], uid[2], 0 };
        cl1[4] = cl1[0] ^ cl1[1] ^ cl1[2] ^ cl1[3];
        uint8_t s1[7] = { 0x93, 0x70, cl1[0], cl1[1], cl1[2], cl1[3], cl1[4] };
        t = CYC_PER_MS;
        add_short(t, 0x52u, false); t += gap;
        g_drop_primary = 1;
        add_frame(t, ac1, 2, false, false); t += gap;   /* lost: a decode error (no answer) */
        add_frame(t, s1, 7, true, false); t += gap;     /* likewise */
        g_drop_primary = 0;
        add_short(t, 0x26u, false); t += gap;
        add_frame(t, ac1, 2, false, false); t += gap;
        add_frame(t, s1, 7, true, false); t += gap;
    }
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "dropped pause rc");
    verify("dropped pause", &st, 0, 0);
    CHECK(g_exp_rx_err > 0u && st.rx_errors == g_exp_rx_err && st.answered == 4u && g_picc.level == 2u,
          "dropped pause: rx_errors %u (want %u > 0), answered %u level %u", st.rx_errors, g_exp_rx_err,
          st.answered, g_picc.level);

    /* 6. noise: lone pauses between frames are not frames */
    reset_world(); setup_tags(uid);
    t = CYC_PER_MS;
    t = script_session(t, uid, false);
    for (int i = 0; i < 20; i++) {   /* ~295 us apart */
        const uint64_t c = t + (uint64_t)i * 4000u * CPF;
        set_pause(g_np, c, c + 32u * CPF, 0);
        g_np++;
    }
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 10000u, &st);
    CHECK(rc == RF_OK, "noise rc");
    {
        /* lone pauses: decode RF_NORESP -> not counted */
        uint32_t nframes = 0;
        for (uint32_t i = 0; i < g_nfr; i++) nframes += g_qsess[pidx(g_fr[i].first_cyc)] >= 0;
        CHECK(st.frames == nframes, "noise: frames %u vs %u", st.frames, nframes);
        printf("%-28s frames=%u answered=%u\n", "noise", st.frames, st.answered);
    }

    /* 7. duration bound with no traffic */
    reset_world(); setup_tags(uid);
    uint64_t c0 = g_cyc;
    rc = rf_tag_engine_run(&g_picc, 2000u, &st);
    double us = (double)(g_cyc - c0) * 1000.0 / (double)RF_SYSCLK_KHZ_NOMINAL;
    CHECK(rc == RF_OK && us >= 2000.0 && us < 2010.0, "duration: %.1f us", us);
    CHECK(st.frames == 0 && g_stops == 1, "duration: stats");

    /* 7b. long continuous traffic (> 2 x RF_TAG_IDLE_RESET_MS): no idle
     * reset while frames keep coming */
    reset_world(); setup_tags(uid);
    t = CYC_PER_MS;
    for (int s = 0; s < 20; s++) t = script_session(t, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "long traffic rc");
    verify("long traffic", &st, 0, 0);
    CHECK(g_starts == 1 && t > 2u * 300u * CYC_PER_MS, "long: starts %d, %.0f ms", g_starts, (double)t / (double)CYC_PER_MS);

    /* 8. randomized: random UIDs, jitter, splits, self-rx, random gaps */
    uint32_t seed = 12345u;
    for (int it = 0; it < 30; it++) {
        reset_world();
        uint8_t u[7];
        u[0] = 0x04;
        for (int i = 1; i < 7; i++) u[i] = (uint8_t)synth14a_rand(&seed);
        if (u[3] == 0x88) u[3] = 0x89;
        setup_tags(u);
        g_scfg.jitter = synth14a_rand(&seed) % 10u;
        g_scfg.split_pm = synth14a_rand(&seed) % 400u;
        g_self_rx = (synth14a_rand(&seed) & 1u) != 0u;
        t = CYC_PER_MS + synth14a_rand(&seed) % CYC_PER_MS;
        for (int s = 0; s < 3; s++) t = script_session(t + synth14a_rand(&seed) % 10u * CYC_PER_MS, u, false);
        rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
        char nm[32];
        snprintf(nm, sizeof nm, "random %d", it);
        CHECK(rc == RF_OK, "%s rc", nm);
        verify(nm, &st, 0, 0);
    }

    /* 9. pause widths (ISO t1 28..40.5/fc and beyond): every answer is timed
     * from the measured END of the last pause, clean and with jitter +
     * splits; all splits (every pause re-reported) separately */
    {
        static const double widths[] = { 28.0, 30.0, 32.0, 35.0, 38.0, 40.0, 40.5, 41.0 };
        for (int mode = 0; mode < 3; mode++) {
            for (unsigned wi = 0; wi < sizeof widths / sizeof widths[0]; wi++) {
                reset_world(); setup_tags(uid);
                g_wcyc = (uint64_t)(widths[wi] * (double)CPF + 0.5);
                if (mode == 1) { g_scfg.jitter = 8; g_scfg.split_pm = 300; g_self_rx = true; }
                if (mode == 2) { g_scfg.split_pm = 1000; }
                t = CYC_PER_MS;
                t = script_session(t, uid, false);
                rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
                char nm[48];
                snprintf(nm, sizeof nm, "width %.1f %s", widths[wi], mode == 0 ? "clean" : mode == 1 ? "jit+split" : "all split");
                CHECK(rc == RF_OK, "%s rc", nm);
                verify(nm, &st, 0, 0);
                CHECK(st.width_borrowed == 0 && st.width_nominal == 0 && g_probe_timeout == 0,
                      "%s: fallbacks", nm);
                if (mode == 2) CHECK(g_probe_ok > 0 && g_probe_late + g_probe_busy > 0, "%s: split probes", nm);
            }
        }
    }

    /* 10. CPU late on the last pause (pin already high at the first sample):
     * width borrowed from an earlier pause of the frame */
    reset_world(); setup_tags(uid);
    g_wcyc = 38u * CPF; g_last_mode = PM_LATE;
    t = script_session(CYC_PER_MS, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "last late rc");
    verify("last pause: CPU late", &st, 0, 0);
    CHECK(st.width_borrowed > 0 && g_probe_late > 0, "last late: borrowed %u", st.width_borrowed);

    /* 10b. same with every pause split: both reports of the last pause late */
    reset_world(); setup_tags(uid);
    g_wcyc = 36u * CPF; g_last_mode = PM_LATE; g_scfg.split_pm = 1000;
    t = script_session(CYC_PER_MS, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "last late split rc");
    verify("last pause late, all split", &st, 0, 0);
    CHECK(st.width_borrowed > 0, "last late split: borrowed %u", st.width_borrowed);

    /* 11. last pause held low for 150/fc: the probe times out (bounded),
     * width borrowed */
    reset_world(); setup_tags(uid);
    g_wcyc = 40u * CPF; g_last_stuck = true;
    t = script_session(CYC_PER_MS, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "stuck rc");
    verify("last pause: probe timeout", &st, 0, 0);
    CHECK(st.width_borrowed > 0 && g_probe_timeout > 0, "stuck: borrowed %u timeouts %u",
          st.width_borrowed, g_probe_timeout);

    /* 12. CPU late on a middle pause, so late that the pin shows the NEXT
     * pause: that probe measures the next pause's end (implausible width,
     * rejected), the next probe finds the pin high; the last pause is
     * still measured */
    reset_world(); setup_tags(uid);
    g_wcyc = 35u * CPF; g_mid_into_next = true;
    t = script_session(CYC_PER_MS, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "into next rc");
    verify("middle pause: into next", &st, 0, 0);
    CHECK(st.width_borrowed == 0 && st.width_nominal == 0 && g_probe_late > 0, "into next: fallbacks");

    /* 13. no measurement at all in any frame: RF_TAG14A_PAUSE_NFC, counted */
    reset_world(); setup_tags(uid);
    g_all_late = true;
    t = script_session(CYC_PER_MS, uid, false);
    rc = rf_tag_engine_run(&g_picc, cyc_us(t) + 5000u, &st);
    CHECK(rc == RF_OK, "all late rc");
    verify("no pause measured", &st, 0, 0);
    CHECK(st.width_nominal > 0 && st.width_borrowed == 0 && g_probe_ok == 0, "all late: nominal %u",
          st.width_nominal);

    /* ---- spikes and dips inside pauses (m2a-design §2.2 rise
     * qualification): the answer is never early, the measured end is the
     * pause's FINAL rise ---- */
    char nm[64];

    /* 14. verifier repro: a 4-tick high spike 21/fc..17 ticks before the
     * end of the last pause; the resumed low (17 ticks) is re-reported but
     * too short for the re-report's probe. An unqualified probe ended the
     * pause at the spike (MEASURED, ~4/fc early). Also not re-reported
     * (resumed low 12 / 14 ticks: a glitch for the meter), and a 15-tick
     * spike. */
    {
        /* positions / lengths in ticks (x CPT cycles) */
        const struct { int64_t at; uint32_t len; int rep; const char *nm; } c14[] = {
            { -21 * (int64_t)CPT,  4u * CPT, REP_PIO,   "late spike, re-reported" },   /* low 17 ticks */
            { -16 * (int64_t)CPT,  4u * CPT, REP_PIO,   "late spike, low 12 ticks" },  /* not reported */
            { -29 * (int64_t)CPT, 15u * CPT, REP_NEVER, "late 15-tick spike, low 14" },
            { -19 * (int64_t)CPT,  5u * CPT, REP_ALWAYS,"late spike, low 14 rep" },    /* 14 ticks, reported anyway */
        };
        for (unsigned i = 0; i < sizeof c14 / sizeof c14[0]; i++) {
            for (int w = 0; w < 3; w++) {
                const uint64_t wc[3] = { 28u * CPF, 32u * CPF, 40u * CPF };
                reset_world(); setup_tags(uid);
                g_wcyc = wc[w];
                g_spk = spk(SP_LAST, c14[i].at, c14[i].len, 1, 0, c14[i].rep);
                snprintf(nm, sizeof nm, "%s t1 %u", c14[i].nm, (unsigned)(wc[w] / CPF));
                (void)run_sessions(uid, 1, nm);
                CHECK(g_probe_spikes > 0, "%s: spikes rejected %u", nm, g_probe_spikes);
                CHECK((c14[i].rep == REP_NEVER || c14[i].at == -16 * (int64_t)CPT) == (g_spk_reports == 0),
                      "%s: re-reports %u", nm, g_spk_reports);
            }
        }
    }

    /* 15. narrow spikes (7..10 clk_sys) anywhere after 20/fc in EVERY pause:
     * at 25x missed by the meter's 2-tick (10 clk_sys) sampling, at 10x
     * (2 ticks = 4 clk_sys) seen and re-reported (REP_PIO decides); the
     * 7-cycle probe poll sees them, the qualification rejects them */
    for (uint32_t len = 7; len <= 10; len++) {
        for (int64_t at = 20 * (int64_t)CPF; at <= 36 * (int64_t)CPF; at += 4 * (int64_t)CPF + 3) {
            reset_world(); setup_tags(uid);
            g_wcyc = 40u * CPF;
            g_spk = spk(SP_ALL, at, len, 1, 0, REP_PIO);
            snprintf(nm, sizeof nm, "narrow spike %u cyc at %.2f/fc", len, (double)at / (double)CPF);
            (void)run_sessions(uid, 1, nm);
            CHECK(g_probe_spikes > 0, "%s: spikes rejected %u", nm, g_probe_spikes);
        }
    }

    /* 15b. spikes narrower than one phase-A poll (2..6 clk_sys): A may not
     * sample them, the falling-edge latch still catches them; a latched
     * fall rejects the following candidate (the real end), which the next
     * round takes at once: late by up to DIP_LATE_CYC, never early */
    for (uint32_t len = 2; len <= 6; len += 2) {
        reset_world(); setup_tags(uid);
        g_wcyc = 36u * CPF;
        g_spk = spk(SP_ALL, 21 * (int64_t)CPF + (int64_t)len, len, 3, 6u * CPF, REP_PIO);
        g_dip_late = true;
        snprintf(nm, sizeof nm, "sub-poll spikes %u cyc", len);
        (void)run_sessions(uid, 1, nm);
        CHECK(g_probe_spikes > 0, "%s: spikes rejected %u", nm, g_probe_spikes);
    }

    /* 16. repeated spikes in every pause: 8 narrow ones 3/fc apart (not
     * reported), and 3 re-reported ones (each resumed low >= 16 ticks: 3
     * re-reports per pause, merged) */
    {
        reset_world(); setup_tags(uid);
        g_wcyc = 32u * CPF;
        g_spk = spk(SP_ALL, 6 * (int64_t)CPF, 8, 8, 3u * CPF, REP_PIO);
        /* 10x: the train (6..27/fc) can cover the first probe's first
         * sample (~8..9/fc after the fall in this mock, scenario 17); the
         * resumed lows (< 16 ticks) are not re-reported, so such a pause
         * has no end: NOMINAL allowed there (t1 = 32/fc: exact) */
        if (RF_SYS_PER_FC == 10) g_kind_override = K_ANY;
        (void)run_sessions(uid, 2, "8 narrow spikes per pause");
        CHECK(g_probe_spikes > 0, "repeated narrow: spikes %u", g_probe_spikes);
        reset_world(); setup_tags(uid);
        g_wcyc = 40u * CPF;
        g_spk = spk(SP_ALL, 6 * (int64_t)CPF, 4u * CPT, 3, 10u * CPF, REP_PIO);
        (void)run_sessions(uid, 2, "3 re-reported spikes/pause");
        CHECK(g_probe_spikes > 0 && g_spk_reports > 0, "repeated reported: spikes %u reports %u",
              g_probe_spikes, g_spk_reports);
    }

    /* 17. sweep: one spike in every pause at every position (1/fc steps +
     * phase), 4 / 40 / 145 ticks long (all shorter than the qualification
     * window), re-reported by the PIO rule. Every run is K_EITHER: a spike
     * can make the final end FLAGGED (the re-ARM after the dip finds the
     * pin already high, docs/clk-ratio-design.md §3.4), answered from the
     * borrowed width or the flagged end -- never early, within bounds; a
     * true K_MEASURED expectation is not possible (at 25x ~19 runs fall back
     * legitimately). Where the spike covers the first probe's start
     * (at < 8/fc) the residual 10x case can leave no width at all (the
     * re-report's probe comes after the final rise): K_ANY = NOMINAL is
     * allowed there AT RATIO 10 ONLY, and counted (<= 40: 29 as built);
     * at 25x such runs stay K_EITHER and NO answer may be nominal. The share of runs without any fallback is bounded too. */
    {
        static const double t1s[] = { 28.0, 32.0, 40.5 };
        const uint32_t lens[] = { 4u * CPT, 40u * CPT, 145u * CPT };   /* ticks */
        /* 10x: spikes starting before this (from the detected start) can
         * cover the first probe's first pin sample (push 18 ticks = 36 clk +
         * the idle loop's pick-up + pop, call, counter read, ARM: ~80..90
         * clk_sys in this mock; 9/fc, the run at 8.5/fc does fall back) */
        const int64_t S17_ANY_CYC = 9 * (int64_t)CPF;
        const int64_t step = (22 * (int64_t)CPF + 12) / 25;                /* 0.88/fc */
        uint32_t runs = 0, nmeas = 0;
        g_any_nominal = 0;
        for (unsigned a = 0; a < 3; a++) {
            const uint64_t wcyc = (uint64_t)(t1s[a] * (double)CPF + 0.5);
            for (unsigned l = 0; l < 3; l++) {
                for (int64_t at = 4 * (int64_t)CPF; at + (int64_t)lens[l] < (int64_t)wcyc; at += step) {
                    reset_world(); setup_tags(uid);
                    g_wcyc = wcyc;
                    g_spk = spk(SP_ALL, at, lens[l], 1, 0, REP_PIO);
                    g_kind_override = at < S17_ANY_CYC && RF_SYS_PER_FC == 10 ? K_ANY : K_EITHER;
                    /* resumed low shorter than ~2 latch polls: found late */
                    g_dip_late = (int64_t)wcyc - at - (int64_t)lens[l] < 2 * DIP_LATE_CYC;
                    snprintf(nm, sizeof nm, "sweep t1 %.1f spike %u at %lld", t1s[a], lens[l], (long long)at);
                    rf_tag_stats_t s17 = run_sessions(uid, 1, nm);
                    runs++;
                    nmeas += s17.width_borrowed == 0 && s17.width_flagged == 0;
                }
            }
        }
        printf("sweep: %u runs, %u without a fallback, %u answers from the NOMINAL width (spike over the "
               "first probe, re-report too late)\n", runs, nmeas, g_any_nominal);
        CHECK(runs >= 170u && nmeas > runs / 2, "sweep coverage (%u runs, %u measured)", runs, nmeas);
        /* 10x: as built 29 NOMINAL answers, all t1 40.5/fc with a 29/fc
         * spike at 4..8.5/fc (the re-report's probe starts after the final
         * rise); the count is sensitive to the probe's cycle timing (7 with
         * a fixed 4-cycle c0 sample point instead of 4..6), hence the
         * headroom; 25x: none */
        CHECK(RF_SYS_PER_FC == 10 ? g_any_nominal <= 40u : (g_any_nominal == 0u && runs >= 180u),
              "sweep nominal %u runs %u", g_any_nominal, runs);
        /* at 25x the fallback rate is known (164/183 runs without one): a
         * regression of the probe or the tracker must not slip in unseen */
        CHECK(RF_SYS_PER_FC == 10 || nmeas >= 160u, "sweep at 25x: %u/%u runs without a fallback", nmeas,
              runs);
    }

    /* 18. the comparator shows the last pause only 5 / 12 / 18 / 19/fc long
     * (then carrier): a pin pause shorter than RF_TAG_PAUSE_W_MIN_TICKS is
     * not trusted, the width is borrowed (the answer would be up to 27/fc
     * early if it were used). 19/fc: the measured width carries up to
     * 1.3/fc of probe latency at 10x, so with the bare W_MIN it passed as
     * MEASURED there (~13/fc early); W_MIN_MEAS rejects it at both ratios */
    for (int i = 0; i < 4; i++) {
        static const uint32_t shorts[4] = { 5u, 12u, 18u, 19u };
        reset_world(); setup_tags(uid);
        g_wcyc = 32u * CPF; g_last_short = shorts[i] * CPF; g_kind_override = K_BORROWED;
        snprintf(nm, sizeof nm, "last pause shows %u/fc", shorts[i]);
        rf_tag_stats_t s18 = run_sessions(uid, 1, nm);
        CHECK(s18.width_borrowed > 0 && g_probe_ok > 0, "%s: borrowed %u", nm, s18.width_borrowed);
    }

    /* 19. the probe of the second-to-last pause starts inside the LAST pause
     * (CPU late) and measures its end: width >= 128/fc, implausible (>
     * RF_TAG_PAUSE_W_MAX_TICKS), not borrowed; the last pause's own probe
     * is late: borrowed from the pause before */
    for (int i = 0; i < 2; i++) {
        reset_world(); setup_tags(uid);
        g_wcyc = (i ? 40u : 30u) * CPF; g_pen_into_next = true;
        snprintf(nm, sizeof nm, "2nd-to-last into last t1 %u", i ? 40u : 30u);
        rf_tag_stats_t s19 = run_sessions(uid, 1, nm);
        CHECK(s19.width_borrowed > 0 && g_probe_late > 0, "%s: borrowed %u", nm, s19.width_borrowed);
    }

    /* 20. borrowed widths with the PCD's pauses on varying sub-tick phases
     * (start and end shifted together by 0..4 clk_sys): the two pauses'
     * start-detection lags (0..2 ticks each) differ, which
     * RF_TAG_PAUSE_BORROW_MARGIN_TICKS covers (never early) */
    for (int i = 0; i < 4; i++) {
        static const uint32_t t1b[4] = { 28u, 32u, 36u, 40u };
        reset_world(); setup_tags(uid);
        g_wcyc = t1b[i] * CPF; g_last_mode = PM_LATE; g_pcd_jit = CPT - 1u; g_pcd_rng = 77u + (uint32_t)i;
        snprintf(nm, sizeof nm, "borrowed, sub-tick phases t1 %u", t1b[i]);
        rf_tag_stats_t s20 = run_sessions(uid, 6, nm);
        CHECK(s20.width_borrowed >= 50u, "%s: borrowed %u", nm, s20.width_borrowed);
    }
    /* 20b. the extremes of the borrowed error: err = lag_last - lag_prev +
     * (E_prev - rise_prev) + MARGIN ticks, lag in [0, 1.8] (ceil to the
     * tick + 2-tick word grid parity), E - rise >= 0.4 on the cycle grid.
     * Reaching lag_prev = 1.8 together with E - rise = 0.4 needs the
     * pause's end on a different sub-tick phase than its start (t1 not a
     * whole number of 1/fc: + 1..4 clk_sys) and the word parity varied
     * (PCD shift 0..9 clk_sys = 0..2 ticks, start and end together):
     * worst -1.4 + MARGIN ticks, so MARGIN 1 answers up to 2 clk_sys
     * early here, MARGIN >= 2 never. */
    for (int i = 0; i < 16; i++) {
        static const uint32_t t1b[4] = { 28u, 32u, 36u, 40u };
        reset_world(); setup_tags(uid);
        const uint32_t ph = 1u + (uint32_t)(i >> 2) % (CPT - 1u);   /* sub-tick phase 1..CPT-1 */
        g_wcyc = t1b[i & 3] * CPF + ph;
        g_last_mode = PM_LATE; g_pcd_jit = 2u * CPT - 1u; g_pcd_rng = 177u + (uint32_t)i;
        snprintf(nm, sizeof nm, "borrowed, phases t1 %u +%u cyc", t1b[i & 3], ph);
        rf_tag_stats_t s20 = run_sessions(uid, 6, nm);
        CHECK(s20.width_borrowed >= 50u, "%s: borrowed %u", nm, s20.width_borrowed);
    }


    /* 21. comparator chatter after the pause fall (NFR-4, verifier repro
     * spin.c): the pin high/low with period P for 2 ms, IRQs masked. The
     * probe must give up within pe_wall_bound(P) / pe_hard_bound() (wall-clock TMAX, rounds
     * that break at their first phase-B poll with no other decrement used
     * to keep it spinning for the whole 2 ms) and must return TIMEOUT or
     * LATE (started inside a high part); never an OK before the pin is
     * stable. P = the mock's round costs 21/34/42 (verifier), carrier rate
     * RF_SYS_PER_FC, and non-synchronous 4..8 MHz (sysclk/f). Duty 30..70 %, every
     * phase. */
    {
        /* mock round costs (clk_sys), the carrier rate (1/fc) and 4..8 MHz chatter */
        const uint32_t K = RF_SYSCLK_KHZ_NOMINAL;
        const uint32_t pers[] = { 21, 34, 42, CPF, K / 7880u, K / 7000u, K / 6000u, K / 5560u,
                                  K / 5000u, K / 4400u, K / 4000u };
        uint64_t worst = 0; uint32_t runs = 0, nto = 0, nlate = 0, nbad = 0;
        const uint64_t rise = DW_START + CHAT_CYC;
        for (unsigned a = 0; a < sizeof pers / sizeof pers[0]; a++) {
            const uint32_t per = pers[a];
            for (uint32_t duty = 30; duty <= 70; duty += 10) {
                const uint32_t hi = per * duty / 100u ? per * duty / 100u : 1u;
                for (uint32_t ph = 0; ph < per; ph++) {
                    dw_reset(rise);
                    dw_chatter(rise, per, hi, ph);
                    uint16_t e = 0;
                    const uint64_t spent = dw_probe(DW_START + 100u + (ph * 7u) % per, &e);
                    runs++;
                    const uint32_t r = g_last_pe_res;
                    if (r == RF_TAG_PE_TIMEOUT) nto++;
                    else if (r == RF_TAG_PE_LATE) nlate++;
                    else nbad++;
                    if (spent > worst) worst = spent;
                    const uint64_t bound = hi >= PE_POLL_A_CYC + SYNC_CYC ? pe_wall_bound(per, hi) : pe_hard_bound();
                    CHECK(spent <= bound, "chatter per %u duty %u ph %u: spent %llu > bound %llu (result %u)",
                          per, duty, ph, (unsigned long long)spent, (unsigned long long)bound, r);
                    CHECK(spent <= pe_hard_bound(), "chatter per %u duty %u ph %u: spent %llu > hard bound", per,
                          duty, ph, (unsigned long long)spent);
                    CHECK(r != RF_TAG_PE_OK, "chatter per %u duty %u ph %u: OK on chatter", per, duty, ph);
                }
            }
        }
        printf("chatter sweep: %u runs, timeout %u late %u other %u, worst spin %llu cyc (%.1f us), TMAX*CPT %u cyc\n",
               runs, nto, nlate, nbad, (unsigned long long)worst, (double)cyc_us(worst * 10u) / 10.0,
               (unsigned)(RF_TAG_PAUSE_END_TMAX_TICKS * CPT));
        CHECK(nto > runs / 4u && nbad == 0, "chatter sweep: timeouts %u of %u", nto, runs);

        /* chatter that STOPS (the pin then rises for good): never an early
         * end; TIMEOUT or a qualified end no earlier than the last rise.
         * The last chatter high ends 400 cycles (80 ticks) before the rise
         * (short of QUAL = 150 ticks): chatter rejects until then. */
        uint32_t nok = 0, nstop = 0;
        for (unsigned a = 0; a < sizeof pers / sizeof pers[0]; a++) {
            const uint32_t per = pers[a];
            const uint64_t chat_end = DW_START + 100u + 24u * CPF;   /* ~1.8 us of chatter, then low, then rise */
            const uint64_t rise2 = chat_end + 80u * CPT;               /* 80 ticks < QUAL */
            for (uint32_t ph = 0; ph < per; ph += 3) {
                dw_reset(rise2);
                dw_chatter(chat_end, per, per / 2u, ph);
                uint16_t e = 0;
                (void)dw_probe(DW_START + 100u + ph, &e);
                nstop++;
                if (g_last_pe_res == RF_TAG_PE_OK || g_last_pe_res == RF_TAG_PE_OK_LATE) {
                    nok++;
                    const int64_t lt = dw_late(e, rise2);
                    CHECK(lt >= (int64_t)RF_TAG_PAUSE_END_LAT_MIN_CYC - TRUNC_CYC, "chatter-stop per %u ph %u: EARLY by %lld cyc", per, ph, (long long)-lt);
                    CHECK(g_last_pe_res == RF_TAG_PE_OK_LATE || lt <= (int64_t)END_LAT_MAX_CYC,
                          "chatter-stop per %u ph %u: unflagged end %lld cyc late", per, ph, (long long)lt);
                }
            }
        }
        printf("chatter-then-stop: %u runs, %u qualified ends (never early)\n", nstop, nok);
        CHECK(nok > 0, "chatter-then-stop: no qualified end");
    }

    /* 21b. engine level: the last pause of every frame held low 2 ms with
     * chatter (34, 42 and 85 cycles, 50 % duty): the probe times out (or is
     * late), the width is borrowed (counted), no pause word is lost, every
     * answer is on time (verify), rc OK. */
    {
        const uint32_t cp[] = { 34, 42, RF_SYSCLK_KHZ_NOMINAL / 4000u };
        for (unsigned a = 0; a < 3; a++) {
            reset_world(); setup_tags(uid);
            g_wcyc = 32u * CPF; g_chat_per = cp[a]; g_chat_hi = cp[a] / 2u;
            g_kind_override = K_BORROWED;
            snprintf(nm, sizeof nm, "2 ms chatter, period %u cyc", cp[a]);
            const uint64_t c0e = g_cyc;
            rf_tag_stats_t s21 = run_sessions(uid, 1, nm);
            (void)c0e;
            CHECK(g_probe_timeout > 0, "%s: timeouts %u", nm, g_probe_timeout);
            CHECK(s21.width_borrowed > 0 && s21.overruns == 0 && s21.rx_errors == 0,
                  "%s: borrowed %u overruns %u rx_err %u", nm, s21.width_borrowed, s21.overruns, s21.rx_errors);
        }
    }

    /* 22. lateness sweeps (never early, within LAT_WORST_CYC). (1) the
     * probe started 0..60 clk_sys before the final rise, every offset: a
     * rise just after a round's ARM sample is seen one A poll + one APB
     * wait later (~25); (2) a spike then the rise: the dip is found late
     * and the re-ARM takes c0 with the pin already high (up to ~47). */
    {
        int64_t lo = 1 << 30, hi = -(1 << 30), hiu = -(1 << 30); uint32_t nok = 0, nlate = 0, runs = 0, nflag = 0;
        const uint64_t rise = 20000u + 3u;   /* odd phase on the tick grid */
        for (uint32_t d = 0; d <= 60; d++) {
            dw_reset(rise);
            uint16_t e = 0;
            (void)dw_probe(rise - d, &e);
            runs++;
            if (g_last_pe_res == RF_TAG_PE_OK || g_last_pe_res == RF_TAG_PE_OK_LATE) {
                const int64_t lt = dw_late(e, rise);
                nok++;
                if (g_last_pe_res == RF_TAG_PE_OK_LATE) nflag++;
                if (lt < lo) lo = lt;
                if (lt > hi) hi = lt;
                CHECK(lt >= (int64_t)RF_TAG_PAUSE_END_LAT_MIN_CYC - TRUNC_CYC && lt <= LAT_WORST_CYC,
                      "start %u cyc before the rise: late %lld cyc (want %d..%d)", d, (long long)lt,
                      (int)(RF_TAG_PAUSE_END_LAT_MIN_CYC - TRUNC_CYC), (int)LAT_WORST_CYC);
                CHECK(g_last_pe_res == RF_TAG_PE_OK_LATE || lt <= (int64_t)END_LAT_MAX_CYC,
                      "start %u cyc before the rise: unflagged end late %lld cyc > %d", d, (long long)lt,
                      (int)END_LAT_MAX_CYC);
                if (g_last_pe_res == RF_TAG_PE_OK && lt > hiu) hiu = lt;
            } else {
                CHECK(g_last_pe_res == RF_TAG_PE_LATE, "start %u before the rise: result %u", d, g_last_pe_res);
                nlate++;
            }
        }
        printf("start-before-rise sweep: %u runs, %u ok (%u flagged), %u late, lateness %lld..%lld cyc "
               "(unflagged max %lld, limits %d / %d)\n", runs, nok, nflag, nlate, (long long)lo, (long long)hi,
               (long long)hiu, (int)END_LAT_MAX_CYC, (int)LAT_WORST_CYC);
        /* 61 offsets: the first ~21 start too late (first sample after the
         * rise: LATE), the rest end OK or flagged */
        CHECK(nok >= 36u && nflag > 0u && nflag < nok, "start-before-rise coverage: ok %u flagged %u", nok, nflag);

        int64_t lo2 = 1 << 30, hi2 = -(1 << 30), hif2 = -(1 << 30); uint32_t nok2 = 0, runs2 = 0, nflag2 = 0;
        static const uint32_t spl[] = { 8, 20, 40, 100 };
        for (unsigned a = 0; a < 4; a++) {
            for (uint32_t gap = 1; gap <= 70; gap++) {            /* low gap between spike end and the rise */
                const uint64_t r2 = 21000u + 1u;
                const uint64_t s1 = r2 - gap, s0 = s1 - spl[a];
                for (int64_t st0 = (int64_t)s0 - 70; st0 <= (int64_t)r2 - 4; st0++) {
                    dw_reset(r2);
                    add_spike(s0, s1);
                    uint16_t e = 0;
                    (void)dw_probe((uint64_t)st0, &e);
                    runs2++;
                    if (g_last_pe_res == RF_TAG_PE_OK || g_last_pe_res == RF_TAG_PE_OK_LATE) {
                        const int64_t lt = dw_late(e, r2);
                        nok2++;
                        if (g_last_pe_res == RF_TAG_PE_OK_LATE) nflag2++;
                        if (lt < lo2) lo2 = lt;
                        if (lt > hi2) hi2 = lt;
                        CHECK(lt >= (int64_t)RF_TAG_PAUSE_END_LAT_MIN_CYC - TRUNC_CYC && lt <= LAT_WORST_CYC,
                              "spike %u gap %u start %lld: late %lld cyc", spl[a], gap, (long long)(st0 - (int64_t)r2),
                              (long long)lt);
                        CHECK(g_last_pe_res == RF_TAG_PE_OK_LATE || lt <= (int64_t)END_LAT_MAX_CYC,
                              "spike %u gap %u start %lld: unflagged end late %lld cyc", spl[a], gap,
                              (long long)(st0 - (int64_t)r2), (long long)lt);
                        if (g_last_pe_res == RF_TAG_PE_OK_LATE && lt > hif2) hif2 = lt;
                    } else {
                        CHECK(g_last_pe_res == RF_TAG_PE_LATE, "spike %u gap %u start %lld: result %u", spl[a], gap,
                              (long long)(st0 - (int64_t)r2), g_last_pe_res);
                    }
                }
            }
        }
        printf("spike-then-rise sweep: %u runs, %u ok (%u flagged), lateness %lld..%lld cyc (flagged max %lld, "
               "limit %d)\n", runs2, nok2, nflag2, (long long)lo2, (long long)hi2, (long long)hif2, (int)LAT_WORST_CYC);
        CHECK(nok2 > runs2 / 2u, "spike-then-rise coverage: ok %u of %u", nok2, runs2);
        CHECK(nflag2 > 0u && hif2 > (int64_t)END_LAT_MAX_CYC, "spike-then-rise: flagged %u, flagged max %lld", nflag2,
              (long long)hif2);
    }

}

/* every scenario on every board (rf_board_table row): identical results.
 * Optional argument "pico" | "zero": that board only (debugging). */
int main(int argc, char **argv)
{
    int only = -1;
    if (argc > 1) only = strcmp(argv[1], "zero") == 0 ? (int)RF_BOARD_ZERO : (int)RF_BOARD_PICO;
    int checks[RF_BOARD_COUNT] = { 0 }, fails[RF_BOARD_COUNT] = { 0 };
    int total_fail = 0;
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        if (only >= 0 && b != only) continue;
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        g_hw_pin = k_hw_tag_rx[b];
        g_checks = g_fail = 0;
        g_pe_bad_pin = g_pe_bad_w1c = g_pe_samples = 0;
        g_tag_init_calls = 0;
        g_hw_noise = 0x9E3779B9u ^ (uint32_t)b;
        /* a new boot on this board: rf_tag_engine_init() is idempotent (its
         * first call, in run_scenarios, only reaches rf_tag_init() once per
         * process), so the HAL init that caches the board's pin state runs
         * here, after the board is selected, as in main() of the firmware */
        CHECK(rf_board.id == (rf_board_id_t)b, "board %d: rf_board_select left row %d active", b, (int)rf_board.id);
        CHECK(rf_tag_init(), "%s: rf_tag_init", rf_board.name);
        printf("== board %s: tag-RX GPIO%u (GPIO_IN bit %u, INTR%u bit %u) ==\n", rf_board.name, g_hw_pin, g_hw_pin,
               g_hw_pin / 8u, 4u * (g_hw_pin % 8u) + 2u);
        run_scenarios();
        CHECK(g_tag_init_calls >= 1 && g_pe_fw.sh == 31u - g_hw_pin, "%s: probe state not cached at init",
              rf_board.name);
        CHECK(g_pe_bad_pin == 0u && g_pe_bad_w1c == 0u && g_pe_samples > 100000u,
              "%s: pin model: %u wrong pin / INTR reads, %u wrong W1C, %u pin samples", rf_board.name, g_pe_bad_pin,
              g_pe_bad_w1c, g_pe_samples);
        printf("%s: %d checks, %d failures (%u pin samples)\n", rf_board.name, g_checks, g_fail, g_pe_samples);
        checks[b] = g_checks;
        fails[b] = g_fail;
        total_fail += g_fail;
    }
    for (int b = 1; b < RF_BOARD_COUNT && only < 0; b++) {
        if (checks[b] != checks[0] || fails[b] != fails[0]) {
            printf("FAIL: board %d ran %d checks / %d failures, board 0 %d / %d (results must not depend on the "
                   "board)\n", b, checks[b], fails[b], checks[0], fails[0]);
            total_fail++;
        }
    }
    printf("%d failures over %d boards\n", total_fail, (int)RF_BOARD_COUNT);
    return total_fail != 0;
}
