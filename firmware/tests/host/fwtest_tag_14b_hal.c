// SPDX-License-Identifier: MIT
/* Host test of the ISO 14443B tag HAL entry points in src/hal/tag.c
 * (docs/m2c-iso14b-design.md §6.1, §6.2, §7.2): the REAL text of
 * rf_tag_chip_init(), chip_rearm(), rf_tag_tx_chip_at() and
 * rf_tag_env_rx_init(), extracted from tag.c by tests/host/test_tag_14b_hal.py
 * (which also rewrites their PIO1 FIFO / FSTAT / FDEBUG accesses into the
 * mock_* calls below) into tag14b_hal_extract.h, against a clk_sys-level
 * model of PIO1 SM2 running rf_tx_chip (`out pins, 1 [7]`, OUT shift right,
 * autopull 32, joined 8-deep TX FIFO, stall on an empty FIFO holding the
 * pin), the 16-bit tag time base (one tick per RF_SYS_PER_FC / 5 clk_sys),
 * the us timer and IRQ masking (mock/hardware/sync.h). Not on hardware and
 * not cycle-exact for the M0+ (S5 m0sim): each register access costs a few
 * clk_sys (+ per-trial jitter), which is all the TX sequence's timing
 * depends on.
 *
 * Checked on both boards (rf_board_table, real rf_tag_pins_derive()):
 *   - rf_tag_chip_init(): rf_tx_chip_program_init(pio1, 2, off, MOD pin,
 *     oe, clkdiv) with clkdiv = RF_SYS_PER_FC (1 SM cycle = 1/fc), SM2
 *     claimed, re-armed; false (nothing loaded) without rf_tag_init() or with
 *     SM2 already claimed;
 *   - rf_tag_env_rx_init(): rf_rx_env_program_init_nopad(pio0, 2,
 *     rf_capture_env_offset(), tag-RX pin, clkdiv) with clkdiv * 5 =
 *     RF_SYS_PER_FC (1 SM cycle = 1 tag tick, §6.1), the re-arm encodings;
 *     false without rf_tag_init(), without the env program, or with SM2 taken.
 * And rf_tag_tx_chip_at() (§7.2, rf_tag.h), on random frames (1..1500
 * chips, dirty tail bits in half of them, 16-bit counter wrap):
 *   - late rule: RF_TIMEOUT with nothing sent and SM2 re-armed iff the
 *     enable instant is more than 1 tick past at the late check (the first
 *     counter read), else RF_OK;
 *   - never early: the enable is at or after e16 (start16 - lead);
 *   - every chip out, in order, 8/fc each (no stall), and every chip the SM
 *     clocks after the last one before the disable is load off (tail bits of
 *     the last word masked, preload and feed paths);
 *   - the disable is not before e16 + nchips * 40 + 4 ticks (end_el) and
 *     not later than that plus two completion-loop iterations;
 *   - a dead time base: RF_TIMEOUT after limit_us = ahead / 64 + nchips +
 *     100 us (not before, at most 2 us after), nothing sent;
 *   - an underrun (the CPU late with a feed word): RF_TIMEOUT, the stretched
 *     frame is still complete, the disable waits for the stall after the
 *     last word, only load-off tail chips after the frame;
 *   - RF_PARAM without any register access for NULL words, nchips 0 or
 *     > 65535, or no rf_tag_chip_init();
 *   - after every return: SM2 disabled, FIFO empty, OSR empty, TXSTALL
 *     clear, load off; IRQs masked for every register access inside and
 *     restored on every exit; only SM2's CTRL bits touched.
 *
 * ISO 15693 section (docs/m2c-iso15693-design.md §7.2, §13 S3): the model's
 * SM2 runs at the divider the code programmed (rf_tx_chip_program_init()'s
 * clkdiv, then any SMx_CLKDIV register write), so the chip length on the pin
 * follows the real divider, not a constant of this test.
 *   - rf_tag_chip_init_ex(): 8 -> exactly rf_tag_chip_init() (same helper
 *     calls, no CLKDIV write); 16 -> rf_tag_chip_init() then ONE write of
 *     SM2's CLKDIV = RF_SYS_PER_FC * 2 << 16 (50 | 20, fraction 0) while SM2
 *     is disabled and re-armed (by rf_tag_chip_init(); a CLKDIV write
 *     changes no SM state, O-S3.2); the same value again -> true (nothing
 *     touched); another value after either -> false (nothing touched); a
 *     direct rf_tag_chip_init() counts as 8; 0, 1, 7, 9, 15, 17, 24, 32,
 *     UINT32_MAX -> false with nothing loaded; false without rf_tag_init()
 *     or with SM2 claimed; on both boards;
 *   - rf_tag_tx_chip16_at(): RF_PARAM without register access for NULL
 *     words, nchips 0 / > 65535, no init, or the 8/fc chip length (plain
 *     init and _ex(8)); then the rf_tag_tx_chip_at() trials above with
 *     16/fc chips: every chip exactly 16/fc (80 ticks), end_el = nchips * 80
 *     + 4 ticks, limit_us = ahead / 64 + nchips + nchips / 4 + 100 us, the
 *     late rule, tail masking, underrun (a 360 us late feed word) and the
 *     re-arm on every exit.
 *
 * M3 SM2 switch section (docs/m3-design.md §3.6): with fel_rearm(), rf_tag_felica_init(),
 * rf_tag_sm2_preload/_owner/_offset/_release() and rf_tag_env_rx_release() also extracted, the model's SM2
 * remembers which program its last *_program_init() loaded (FeliCa TX or chip TX):
 *   - rf_tag_sm2_preload(): false without rf_tag_init(); else both programs added once, offsets cached
 *     (rf_tag_sm2_offset), a second preload adds nothing;
 *   - every personality -> every other (FeliCa, chip8, chip16), 3 rounds, with and without the preload:
 *     the owner, SM2 claimed, the cached offset passed to *_program_init(), the divider (RF_SYS_PER_FC,
 *     chip16 2 * RF_SYS_PER_FC), re-armed; another SM2 program's init while one holds SM2 -> false with
 *     nothing touched; release -> SM2 unclaimed, disabled, re-armed with ITS OWN program's jmp (load off),
 *     owner NONE, stale chip TX calls RF_PARAM; the PIO program adds never grow past one each;
 *   - rf_tag_env_rx_release(): PIO0 SM2 disabled, FIFOs cleared, flags cleared, unclaimed, re-init works;
 *     a second release does nothing.
 *
 * Exit status 0 = pass. Prints "<checks> checks, <failures> failures".
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico.h"            /* mock: uint, __time_critical_func */
#include "hardware/sync.h"   /* mock: IRQ masking as a nesting depth */
#include "rf_ratio.h"
#include "rf_types.h"
#include "rf_board.h"
#include "rf_board_derive.h"
#include "rf2040_pins.h"     /* RF_MODULATE_HIZ_OFF */
#include "rf_tag.h"          /* the prototypes the extracted definitions must match */

#if defined(__has_include)
#if __has_include("hardware/regs/pio.h")
#ifndef _u
#define _u(x) x##u   /* as pico's platform_defs.h */
#endif
#include "hardware/regs/pio.h"   /* SDK register bit positions (when the SDK is found) */
#endif
#endif
#ifndef PIO_CTRL_SM_ENABLE_LSB   /* RP2040 datasheet §3.7 (PIO registers) */
#define PIO_CTRL_SM_ENABLE_LSB      0u
#define PIO_CTRL_SM_RESTART_LSB     4u
#define PIO_CTRL_CLKDIV_RESTART_LSB 8u
#define PIO_FSTAT_RXEMPTY_LSB       8u
#define PIO_FSTAT_TXFULL_LSB        16u
#define PIO_FSTAT_TXEMPTY_LSB       24u
#define PIO_FDEBUG_RXSTALL_LSB      0u
#define PIO_FDEBUG_RXUNDER_LSB      8u
#define PIO_FDEBUG_TXOVER_LSB       16u
#define PIO_FDEBUG_TXSTALL_LSB      24u
#endif
#ifndef PIO_SM0_CLKDIV_INT_LSB
#define PIO_SM0_CLKDIV_INT_LSB      16u
#define PIO_SM0_CLKDIV_FRAC_LSB     8u
#endif
_Static_assert(PIO_CTRL_SM_ENABLE_LSB == 0u && PIO_CTRL_SM_RESTART_LSB == 4u &&
                   PIO_CTRL_CLKDIV_RESTART_LSB == 8u && PIO_FSTAT_TXFULL_LSB == 16u &&
                   PIO_FSTAT_TXEMPTY_LSB == 24u && PIO_FDEBUG_TXSTALL_LSB == 24u,
               "PIO register bit positions (the model below decodes these)");

int g_irq_depth;
int g_irq_errors;

static unsigned g_checks, g_fails;
#define CHECK(c, ...)                                                   \
    do {                                                                \
        g_checks++;                                                     \
        if (!(c)) {                                                     \
            g_fails++;                                                  \
            if (g_fails <= 25) {                                        \
                printf("FAIL %s:%d: ", __FILE__, __LINE__);             \
                printf(__VA_ARGS__);                                    \
                printf("\n");                                           \
            }                                                           \
        }                                                               \
    } while (0)

/* ---------------- clocks ---------------- */

#define CPF      ((uint64_t)RF_SYS_PER_FC)          /* clk_sys per 1/fc */
#define CPT      ((uint64_t)RF_SYS_PER_FC / 5u)     /* clk_sys per tag tick (67.8 MHz) */
#define CHIP_CYC (8u * CPF)                         /* one chip = 8/fc (14B) */
#define CHIP16_CYC (16u * CPF)                      /* one chip = 16/fc (15693) */
_Static_assert(RF_SYS_PER_FC % 5 == 0, "tag tick = clk_sys / (RF_SYS_PER_FC / 5)");

/* Contract numbers (§7.2, rf_tag.h), written here, not taken from tag.c. */
#define C_CHIP_TICKS   40u
#define C_CHIP16_TICKS 80u
#define C_CHIP16_DIV   (2u * (uint32_t)RF_SYS_PER_FC)   /* §7.2: 50 | 20 */
#define C_END_MARGIN   4u
#define C_MARGIN_US    100u
#define C_MAX_CHIPS    65535u

/* CPU cost of one access, clk_sys (+ 0..g_jit per access). */
#define COST_PIO 2u   /* AHB-Lite PIO load / store */
#define COST_APB 4u   /* PWM counter / timer: APB, 2 + 2 wait states */

static uint64_t g_cyc;
static uint32_t g_jit;
static uint32_t g_rng = 0x14B14B;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}
static uint32_t rnd_in(uint32_t lo, uint32_t hi) { return lo + rnd() % (hi - lo + 1u); }

/* time base: tick(c) = base + (c + phase) / CPT (16 bits) */
static uint64_t g_tb_phase;
static uint32_t g_tb_base;
static bool g_tb_dead;
static uint16_t g_tb_frozen;
static uint16_t tick_at(uint64_t c) { return (uint16_t)(g_tb_base + (c + g_tb_phase) / CPT); }
/* first cycle of the tick `ticks` after the tick e (e = the tick at cycle c
 * minus up to 32767): ticks may exceed 16 bits */
static uint64_t cyc_after_tick(uint64_t c, uint16_t e, uint32_t ticks)
{
    const int32_t d = (int16_t)(uint16_t)(tick_at(c) - e);
    const uint64_t k = (c + g_tb_phase) / CPT;                  /* index of the tick at c */
    return ((uint64_t)((int64_t)k - d) + ticks) * CPT - g_tb_phase;
}

/* ---------------- PIO model ---------------- */

struct mock_pio {
    volatile uint32_t ctrl;
    int idx;
};
typedef struct mock_pio *PIO;
static struct mock_pio g_pio0 = {0u, 0};
static struct mock_pio g_pio1 = {0u, 1};
#define pio0 (&g_pio0)
#define pio1 (&g_pio1)

enum { MAXO = 65535 + 64 };   /* MAX_CHIPS + the tail of the last word */
static struct {
    bool en;
    uint64_t next;          /* clk_sys of the next instruction execution */
    uint32_t fifo[8];
    unsigned n;             /* words in the joined TX FIFO */
    uint32_t osr;
    unsigned cnt;           /* bits left in the OSR (0 = empty) */
    int pin;                /* load: 1 = on */
    bool stall;             /* FDEBUG.TXSTALL */
    uint32_t div;           /* clk_sys per SM cycle (integer divider) */
    uint64_t t_en, t_dis;
    unsigned n_en, n_dis;
    unsigned nouts;
    uint8_t out_bit[MAXO];
    uint64_t out_t[MAXO];
    unsigned stalls;        /* OUT executions that stalled */
    uint64_t t_stall;       /* first stall */
    unsigned errors;
    const char *err;
} S;

static void sm_err(const char *e)
{
    S.errors++;
    if (S.err == NULL) {
        S.err = e;
    }
}

static void sm_pull(void)
{
    S.osr = S.fifo[0];
    memmove(&S.fifo[0], &S.fifo[1], (S.n - 1u) * sizeof S.fifo[0]);
    S.n--;
    S.cnt = 32u;
}

/* rf_tx_chip: `out pins, 1 [7]`, OUT shift right, autopull at 32. */
static void sm_run(uint64_t t)
{
    while (S.en && S.next <= t) {
        if (S.cnt == 0u) {
            if (S.n == 0u) {          /* autopull stall: pin held, retried each SM cycle */
                if (!S.stall) {
                    if (S.stalls++ == 0u) {
                        S.t_stall = S.next;
                    }
                }
                S.stall = true;
                S.next += S.div;
                continue;
            }
            sm_pull();
        }
        const int bit = (int)(S.osr & 1u);
        S.osr >>= 1;
        S.cnt--;
        S.pin = bit;
        if (S.nouts < MAXO) {
            S.out_bit[S.nouts] = (uint8_t)bit;
            S.out_t[S.nouts] = S.next;
        }
        S.nouts++;
        if (S.cnt == 0u && S.n > 0u) {   /* refill at the threshold */
            sm_pull();
        }
        S.next += 8u * (uint64_t)S.div;   /* `out pins, 1 [7]`: 8 SM cycles */
    }
}

static bool g_in_tx;         /* inside rf_tag_tx_chip_at(): accesses must be IRQ-masked */
static unsigned g_access;    /* register accesses (PIO, counter, timer) */
static unsigned g_irq_unmasked;
static unsigned g_bad_sm_bits;

static void cost(uint32_t c)
{
    g_cyc += c + (g_jit ? rnd() % (g_jit + 1u) : 0u);
    g_access++;
    if (g_in_tx && g_irq_depth <= 0) {
        g_irq_unmasked++;
    }
    sm_run(g_cyc);
}

#define SM2_CTRL_BITS ((1u << (PIO_CTRL_SM_ENABLE_LSB + 2u)) | (1u << (PIO_CTRL_SM_RESTART_LSB + 2u)) | \
                       (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + 2u)))

static inline void hw_set_bits(volatile uint32_t *a, uint32_t m)
{
    cost(COST_PIO);
    if (a != &g_pio1.ctrl || (m & ~SM2_CTRL_BITS) != 0u) {
        g_bad_sm_bits++;
        return;
    }
    if (m & (1u << (PIO_CTRL_SM_ENABLE_LSB + 2u))) {
        if (!S.en) {
            S.en = true;
            S.t_en = g_cyc;
            S.n_en++;
            /* CLKDIV_RESTART: SM cycle 0 right after the write; without it the
             * divider phase is arbitrary */
            S.next = g_cyc + 1u + ((m & (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + 2u))) ? 0u : rnd() % S.div);
        }
        *a |= 1u << (PIO_CTRL_SM_ENABLE_LSB + 2u);
    }
}

/* PIO0 SM2 (the tag env meter): only rf_tag_env_rx_release() touches it in the extracted text */
static unsigned g_env_disables, g_env_clears, g_env_flag_clears;

static inline void hw_clear_bits(volatile uint32_t *a, uint32_t m)
{
    cost(COST_PIO);
    if (a == &g_pio0.ctrl && m == (1u << (PIO_CTRL_SM_ENABLE_LSB + 2u))) {
        g_env_disables++;
        *a &= ~m;
        return;
    }
    if (a != &g_pio1.ctrl || (m & ~SM2_CTRL_BITS) != 0u) {
        g_bad_sm_bits++;
        return;
    }
    if ((m & (1u << (PIO_CTRL_SM_ENABLE_LSB + 2u))) && S.en) {
        S.en = false;
        S.t_dis = g_cyc;
        S.n_dis++;
    }
    *a &= ~m;
}

static inline void mock_txf_w(PIO p, uint sm, uint32_t v);
static inline uint32_t mock_fstat_r(PIO p);
static inline uint32_t mock_fdebug_r(PIO p);
static inline void mock_fdebug_w(PIO p, uint32_t v);

static unsigned g_txf_writes;
static unsigned g_inj_at = ~0u;     /* delay the CPU before this TX FIFO write (0-based) */
static uint64_t g_inj_cyc;

static inline void mock_txf_w(PIO p, uint sm, uint32_t v)
{
    if (g_txf_writes == g_inj_at) {
        g_cyc += g_inj_cyc;
    }
    g_txf_writes++;
    cost(COST_PIO);
    if (p != pio1 || sm != 2u) {
        sm_err("TX FIFO write to another SM");
        return;
    }
    if (S.n >= 8u) {
        sm_err("TX FIFO overflow (TXOVER)");
        return;
    }
    S.fifo[S.n++] = v;
}

static inline uint32_t mock_fstat_r(PIO p)
{
    cost(COST_PIO);
    if (p != pio1) {
        sm_err("FSTAT of PIO0");
    }
    uint32_t f = 0u;
    for (uint32_t i = 0; i < 4u; i++) {
        if (i != 2u) {
            f |= 1u << (PIO_FSTAT_TXEMPTY_LSB + i);
        }
    }
    if (S.n == 8u) {
        f |= 1u << (PIO_FSTAT_TXFULL_LSB + 2u);
    }
    if (S.n == 0u) {
        f |= 1u << (PIO_FSTAT_TXEMPTY_LSB + 2u);
    }
    return f;
}

static inline uint32_t mock_fdebug_r(PIO p)
{
    cost(COST_PIO);
    if (p != pio1) {
        sm_err("FDEBUG of PIO0");
    }
    return S.stall ? (1u << (PIO_FDEBUG_TXSTALL_LSB + 2u)) : 0u;
}

static inline void mock_fdebug_w(PIO p, uint32_t v)
{
    cost(COST_PIO);
    if (p == pio0) {
        /* the env SM's flags only (write-1-to-clear: RXSTALL / RXUNDER / TXOVER / TXSTALL of SM2) */
        const uint32_t sm2 = (1u << (PIO_FDEBUG_RXSTALL_LSB + 2u)) | (1u << (PIO_FDEBUG_RXUNDER_LSB + 2u)) |
                             (1u << (PIO_FDEBUG_TXOVER_LSB + 2u)) | (1u << (PIO_FDEBUG_TXSTALL_LSB + 2u));
        if ((v & ~sm2) != 0u || (v & (1u << (PIO_FDEBUG_RXSTALL_LSB + 2u))) == 0u) {
            sm_err("FDEBUG write to PIO0 other than SM2's flags");
        } else {
            g_env_flag_clears++;
        }
        return;
    }
    if (p != pio1) {
        sm_err("FDEBUG write to PIO0");
    }
    if (v & (1u << (PIO_FDEBUG_TXSTALL_LSB + 2u))) {
        S.stall = false;
    }
}

/* SMx_CLKDIV register write (rewritten from `pio->sm[x].clkdiv = v;`) */
static unsigned g_clkdiv_writes;
static uint32_t g_clkdiv_val;
static inline void mock_sm_clkdiv_w(PIO p, uint sm, uint32_t v)
{
    cost(COST_PIO);
    g_clkdiv_writes++;
    g_clkdiv_val = v;
    if (p != pio1 || sm != 2u) {
        sm_err("CLKDIV write to another SM");
        return;
    }
    if (S.en) {
        sm_err("CLKDIV write to the enabled chip SM");
    }
    if ((v & 0xFFFFu) != 0u || (v >> PIO_SM0_CLKDIV_INT_LSB) == 0u) {
        sm_err("CLKDIV not an integer divider >= 1 (fraction / reserved bits set)");
        return;
    }
    S.div = v >> PIO_SM0_CLKDIV_INT_LSB;
}

static inline void pio_sm_clear_fifos(PIO p, uint sm)
{
    cost(COST_PIO);
    if (p == pio0 && sm == 2u) {
        g_env_clears++;
        return;
    }
    if (p != pio1 || sm != 2u) {
        sm_err("clear_fifos of another SM");
        return;
    }
    S.n = 0u;
}

/* encodings (pio_instructions.h values; the words themselves are checked by
 * test_pio_sim.py / pio_prog_check against the SDK) */
enum pio_src_dest { pio_x = 1u, pio_osr = 7u };
static inline uint pio_encode_jmp(uint addr) { return addr; }
static inline uint pio_encode_pull(bool if_empty, bool block)
{
    return 0x8080u | (if_empty ? 0x40u : 0u) | (block ? 0x20u : 0u);
}
static inline uint pio_encode_mov(enum pio_src_dest d, enum pio_src_dest s)
{
    return 0xA000u | ((uint)d << 5) | (uint)s;
}

/* tag.c state rf_tag_init() provides (the 14A TX re-arm words, the board pins) */
static bool s_ready;
static struct {
    uint32_t pe_sh;
} s_hw;
static uint32_t s_tx_off_ins;   /* set pins, 0 | set pindirs, 0 */
static uint32_t s_tx_mov_osr;   /* mov osr, null */
static uint32_t s_tx_out32;     /* out null, 32 */
#define SET_PINS0    0xE000u
#define SET_PINDIRS0 0xE080u

static uint32_t s_chip_jmp;     /* defined by the extract; forward-declared for pio_sm_exec */
static uint32_t s_fel_jmp;      /* (as s_chip_jmp) */
/* the program SM2's last *_program_init() loaded (M3 switch section) */
enum { PROG_NONE, PROG_CHIP, PROG_FEL };
static int g_sm2_prog;
static inline void pio_sm_exec(PIO p, uint sm, uint instr)
{
    cost(COST_PIO);
    if (p != pio1 || sm != 2u) {
        sm_err("exec on another SM");
        return;
    }
    if (S.en) {
        sm_err("exec on the enabled chip SM");
    }
    if (instr == s_tx_off_ins) {
        S.pin = 0;
    } else if (instr == s_tx_mov_osr) {
        S.osr = 0u;
        S.cnt = 32u;
    } else if (instr == s_tx_out32) {
        S.cnt = 0u;
    } else if (instr == s_chip_jmp) {
        /* PC = start */
        if (g_sm2_prog != PROG_CHIP) {
            sm_err("jmp to the chip program while SM2 runs another program");
        }
    } else if (instr == s_fel_jmp) {
        if (g_sm2_prog != PROG_FEL) {
            sm_err("jmp to the FeliCa program while SM2 runs another program");
        }
    } else {
        sm_err("unknown exec word");
    }
}

/* claims */
static bool g_claimed[2][4];
static inline bool pio_sm_is_claimed(PIO p, uint sm) { return g_claimed[p->idx][sm & 3u]; }
static inline void pio_sm_claim(PIO p, uint sm)
{
    if (g_claimed[p->idx][sm & 3u]) {
        sm_err("claim of a claimed SM (panics in the SDK)");
    }
    g_claimed[p->idx][sm & 3u] = true;
}
static unsigned g_unclaims[2];
static inline void pio_sm_unclaim(PIO p, uint sm)
{
    if (!g_claimed[p->idx][sm & 3u] || sm != 2u) {
        sm_err("unclaim of an SM that is not claimed (or not SM2)");
    }
    g_claimed[p->idx][sm & 3u] = false;
    g_unclaims[p->idx]++;
}

/* rf_tx_chip.pio / rf_rx_env.pio c-sdk helpers and capture.c: recorded */
static struct {
    unsigned add_calls, init_calls;
    PIO add_pio, pio;
    bool add_oe, oe;
    uint sm, off, pin;
    uint32_t clkdiv;
} g_chip;
#define CHIP_OFF 23
static inline int rf_tx_chip_add(PIO p, bool oe)
{
    g_chip.add_calls++;
    g_chip.add_pio = p;
    g_chip.add_oe = oe;
    return CHIP_OFF;
}
static inline bool rf_tx_chip_program_init(PIO p, uint sm, uint off, uint pin, bool oe, uint32_t clkdiv)
{
    g_chip.init_calls++;
    g_chip.pio = p;
    g_chip.sm = sm;
    g_chip.off = off;
    g_chip.pin = pin;
    g_chip.oe = oe;
    g_chip.clkdiv = clkdiv;
    S.en = false;
    S.pin = 0;
    S.div = clkdiv;
    g_sm2_prog = PROG_CHIP;
    return true;
}

/* rf_tx_felica.pio c-sdk helpers (M3 switch section): recorded like the chip program's */
static struct {
    unsigned add_calls, init_calls;
    PIO add_pio, pio;
    uint sm, off, pin;
    uint32_t clkdiv;
} g_fel;
#define FEL_OFF 30
static inline int rf_tx_felica_add(PIO p, bool oe)
{
    (void)oe;
    g_fel.add_calls++;
    g_fel.add_pio = p;
    return FEL_OFF;
}
static inline bool rf_tx_felica_program_init(PIO p, uint sm, uint off, uint pin, bool oe, uint32_t clkdiv)
{
    (void)oe;
    g_fel.init_calls++;
    g_fel.pio = p;
    g_fel.sm = sm;
    g_fel.off = off;
    g_fel.pin = pin;
    g_fel.clkdiv = clkdiv;
    S.en = false;
    S.pin = 0;
    S.div = clkdiv;
    g_sm2_prog = PROG_FEL;
    return true;
}

static struct {
    unsigned calls;
    PIO pio;
    uint sm, off, pin;
    uint32_t clkdiv;
} g_env;
static int g_env_off = -1;
#define rf_rx_env_offset_idle 3u
int rf_capture_env_offset(void);
int rf_capture_env_offset(void) { return g_env_off; }
static inline bool rf_rx_env_program_init_nopad(PIO p, uint sm, uint off, uint pin, uint32_t clkdiv)
{
    g_env.calls++;
    g_env.pio = p;
    g_env.sm = sm;
    g_env.off = off;
    g_env.pin = pin;
    g_env.clkdiv = clkdiv;
    return true;
}

/* timer and counter */
static bool g_first_tb_pending;
static int32_t g_force_ahead;      /* first counter read inside the call = e16 - this */
static uint16_t g_e16;
static uint16_t g_first_tb;
static inline uint16_t tb_now(void)
{
    cost(COST_APB);
    if (g_first_tb_pending) {
        g_first_tb_pending = false;
        const uint16_t want = (uint16_t)(g_e16 - (uint16_t)g_force_ahead);
        if (g_tb_dead) {
            g_tb_frozen = want;
        } else {
            g_tb_base = (uint16_t)(g_tb_base + (uint16_t)(want - tick_at(g_cyc)));
        }
        g_first_tb = want;
    }
    return g_tb_dead ? g_tb_frozen : tick_at(g_cyc);
}
static inline uint32_t now_us(void)
{
    cost(COST_APB);
    return (uint32_t)(g_cyc * 1000u / RF_SYSCLK_KHZ_NOMINAL);
}

/* ---------------- the firmware ---------------- */
#include "tag14b_hal_extract.h"

/* ---------------- tests ---------------- */

static void sm_reset_record(void)
{
    S.nouts = 0u;
    S.n_en = S.n_dis = 0u;
    S.stalls = 0u;
    S.errors = 0u;
    S.err = NULL;
}

static void check_rearmed(const char *what)
{
    CHECK(!S.en && S.n == 0u && S.cnt == 0u && !S.stall && S.pin == 0,
          "%s: SM2 not re-armed after return (en %d fifo %u osr bits %u stall %d load %d)", what, S.en,
          S.n, S.cnt, S.stall, S.pin);
    CHECK(g_irq_depth == 0 && g_irq_errors == 0, "%s: IRQ mask not restored (%d, %d)", what, g_irq_depth,
          g_irq_errors);
    CHECK(S.errors == 0u, "%s: PIO model: %s (%u)", what, S.err ? S.err : "", S.errors);
    CHECK(g_bad_sm_bits == 0u, "%s: CTRL bits of another SM / PIO touched", what);
}

static void test_inits(void)
{
    for (int b = 0; b < (int)RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        rf_tag_pins_t d;
        CHECK(rf_tag_pins_derive(&rf_board, &d), "board %d: rf_tag_pins_derive", b);
        memset(g_claimed, 0, sizeof g_claimed);
        memset(&g_chip, 0, sizeof g_chip);
        memset(&g_env, 0, sizeof g_env);
        s_chip_ready = false;
        s_chip_off = -1;   /* a fresh boot per board */
        s_env_ready = false;
        sm_reset_record();
        s_tx_off_ins = RF_MODULATE_HIZ_OFF ? SET_PINDIRS0 : SET_PINS0;
        s_tx_mov_osr = 0xA0E3u;
        s_tx_out32 = 0x6060u;

        /* before rf_tag_init(): false, nothing loaded or claimed */
        s_ready = false;
        g_env_off = 5;
        CHECK(!rf_tag_chip_init() && g_chip.add_calls == 0u && !g_claimed[1][2],
              "board %d: rf_tag_chip_init() without rf_tag_init()", b);
        CHECK(!rf_tag_env_rx_init() && g_env.calls == 0u && !g_claimed[0][2],
              "board %d: rf_tag_env_rx_init() without rf_tag_init()", b);

        /* what rf_tag_init() caches (tag.c: s_hw.pe_sh = d.pe_sh) */
        s_ready = true;
        s_hw.pe_sh = d.pe_sh;

        /* SM2 of PIO1 claimed (FeliCa personality): false before anything is loaded */
        g_claimed[1][2] = true;
        CHECK(!rf_tag_chip_init() && g_chip.add_calls == 0u && g_chip.init_calls == 0u,
              "board %d: rf_tag_chip_init() with PIO1 SM2 claimed must load nothing", b);
        g_claimed[1][2] = false;

        CHECK(rf_tag_chip_init(), "board %d: rf_tag_chip_init() failed", b);
        CHECK(g_chip.add_calls == 1u && g_chip.add_pio == pio1 && g_chip.add_oe == (RF_MODULATE_HIZ_OFF != 0),
              "board %d: rf_tx_chip_add(pio1, oe_mode)", b);
        CHECK(g_chip.init_calls == 1u && g_chip.pio == pio1 && g_chip.sm == 2u && g_chip.off == CHIP_OFF &&
                  g_chip.oe == (RF_MODULATE_HIZ_OFF != 0),
              "board %d: rf_tx_chip_program_init(pio1, 2, off, ..., oe_mode, ...): pio %d sm %u off %u", b,
              g_chip.pio ? g_chip.pio->idx : -1, g_chip.sm, g_chip.off);
        CHECK(g_chip.pin == rf_board.modulate, "board %d: chip TX pin %u, want MOD GP%u", b, g_chip.pin,
              rf_board.modulate);
        CHECK(g_chip.clkdiv == (uint32_t)RF_SYS_PER_FC,
              "board %d: chip TX divider %u, want %u (1 SM cycle = 1/fc: 8 cycles = one 8/fc chip)", b,
              (unsigned)g_chip.clkdiv, (unsigned)RF_SYS_PER_FC);
        CHECK(g_claimed[1][2] && s_chip_jmp == pio_encode_jmp(CHIP_OFF), "board %d: SM2 claimed, jmp start",
              b);
        check_rearmed("rf_tag_chip_init");
        CHECK(rf_tag_chip_init() && g_chip.init_calls == 1u, "board %d: rf_tag_chip_init() not idempotent", b);

        /* env meter */
        g_env_off = -1;
        CHECK(!rf_tag_env_rx_init() && g_env.calls == 0u && !g_claimed[0][2],
              "board %d: rf_tag_env_rx_init() without the env program", b);
        g_env_off = 5;
        g_claimed[0][2] = true;
        CHECK(!rf_tag_env_rx_init() && g_env.calls == 0u, "board %d: rf_tag_env_rx_init() with PIO0 SM2 taken",
              b);
        g_claimed[0][2] = false;
        CHECK(rf_tag_env_rx_init(), "board %d: rf_tag_env_rx_init() failed", b);
        CHECK(g_env.calls == 1u && g_env.pio == pio0 && g_env.sm == 2u && g_env.off == 5u && g_claimed[0][2],
              "board %d: rf_rx_env_program_init_nopad(pio0, 2, rf_capture_env_offset(), ...): pio %d sm %u "
              "off %u",
              b, g_env.pio ? g_env.pio->idx : -1, g_env.sm, g_env.off);
        CHECK(g_env.pin == rf_board.tag_rx, "board %d: env meter pin %u, want tag-RX GP%u", b, g_env.pin,
              rf_board.tag_rx);
        CHECK(g_env.clkdiv * 5u == (uint32_t)RF_SYS_PER_FC,
              "board %d: env meter divider %u, want %u (1 SM cycle = 1 tag tick = 1/(5 fc), §6.1)", b,
              (unsigned)g_env.clkdiv, (unsigned)RF_SYS_PER_FC / 5u);
        CHECK(s_env_pull == 0x80A0u && s_env_mov_x == 0xA027u && s_env_jmp == 5u + rf_rx_env_offset_idle,
              "board %d: env re-arm words pull %04x mov %04x jmp %u", b, (unsigned)s_env_pull,
              (unsigned)s_env_mov_x, (unsigned)s_env_jmp);
        CHECK(rf_tag_env_rx_init() && g_env.calls == 1u, "board %d: rf_tag_env_rx_init() not idempotent", b);
        printf("board %d (%s): chip TX pio1 SM2 GP%u /%u, env meter pio0 SM2 GP%u /%u\n", b, rf_board.name,
               g_chip.pin, (unsigned)g_chip.clkdiv, g_env.pin, (unsigned)g_env.clkdiv);
    }
}

enum kind { K_NORMAL, K_EDGE, K_DEAD, K_UNDERRUN, K_KINDS };
static const char *const kname[K_KINDS] = {"normal", "late edge", "dead time base", "underrun"};

static unsigned g_tail_seen;       /* chips clocked after the frame before the disable */
static unsigned g_tail_dirty;      /* ... of frames whose tail bits were dirty */
static unsigned g_late_n, g_ok_n, g_dead_n, g_under_n;
static int32_t g_max_trunc;        /* clk_sys the disable came before the last chip's end */
static int32_t g_max_after;        /* clk_sys from the end_el instant to the disable */

/* up to MAX_CHIPS: the long trials (tx_long_trials) send whole 15693 cap answers */
static uint32_t g_words[(C_MAX_CHIPS + 31u) / 32u];
static uint8_t g_chips[C_MAX_CHIPS];
static uint64_t g_last_us;   /* the K_DEAD trial's give-up time, for tx_long_trials */

#define AHEAD_RANDOM INT32_MIN

/* c16: rf_tag_tx_chip16_at() (16/fc chips, 15693) instead of rf_tag_tx_chip_at();
 * force_n != 0: that frame length; force_ahead != AHEAD_RANDOM: that lead at the check */
static void tx_trial(int trial, enum kind k, bool c16, uint32_t force_n, int32_t force_ahead)
{
    char what[64];
    snprintf(what, sizeof what, "%s #%d (%s%s)", c16 ? "tx16" : "tx", trial, kname[k], force_n ? ", long" : "");
    const uint64_t chip_cyc = c16 ? CHIP16_CYC : CHIP_CYC;
    const uint32_t chip_ticks = c16 ? C_CHIP16_TICKS : C_CHIP_TICKS;
    uint32_t nchips;
    switch (k) {
    case K_UNDERRUN: nchips = rnd_in(9u * 32u + 1u, 1500u); break;
    default:
        nchips = (rnd() % 4u == 0u) ? (uint32_t[]){1u, 31u, 32u, 33u, 64u, 255u, 256u, 257u}[rnd() % 8u]
                                    : rnd_in(1u, 1500u);
        break;
    }
    if (force_n != 0u) {
        nchips = force_n;
    }
    const uint32_t nwords = (nchips + 31u) / 32u;
    const bool dirty = (rnd() & 1u) != 0u;
    memset(g_words, 0, sizeof g_words);
    for (uint32_t i = 0; i < nchips; i++) {
        g_chips[i] = (uint8_t)(rnd() & 1u);
        g_words[i >> 5] |= (uint32_t)g_chips[i] << (i & 31u);
    }
    if (dirty) {
        for (uint32_t i = nchips; i < nwords * 32u; i++) {
            g_words[i >> 5] |= (rnd() & 1u) << (i & 31u);
        }
    }
    int32_t ahead;
    switch (k) {
    case K_EDGE: ahead = (int32_t)rnd_in(0u, 10u) - 6; break;             /* -6..4 */
    case K_DEAD: ahead = (int32_t)rnd_in(200u, 4000u); break;
    case K_UNDERRUN: ahead = (int32_t)rnd_in(0u, 600u); break;
    default: ahead = (rnd() & 1u) ? (int32_t)rnd_in(0u, 80u) : (int32_t)rnd_in(0u, 6000u); break;
    }
    if (force_ahead != AHEAD_RANDOM) {
        ahead = force_ahead;
    }
    g_jit = (uint32_t[]){0u, 0u, 2u, 4u}[rnd() % 4u];
    g_cyc += rnd_in(1u, 5000u);
    g_tb_phase = rnd() % CPT;
    g_tb_dead = (k == K_DEAD);
    const uint16_t start16 = (uint16_t)rnd();
    g_e16 = (uint16_t)(start16 - (uint16_t)RF_TAG_CHIP_LEAD_TICKS);
    g_force_ahead = ahead;
    g_first_tb_pending = true;
    g_txf_writes = 0u;
    g_inj_at = ~0u;
    if (k == K_UNDERRUN) {
        /* the first feed write (after the 8-word preload) comes 180 | 360 us
         * late: the FIFO (7 words) + OSR (32 chips) last 151 | 302 us */
        g_inj_at = 8u;
        g_inj_cyc = RF_CYC_OF_US(c16 ? 360u : 180u);
    }
    sm_reset_record();
    g_access = 0u;
    g_irq_unmasked = 0u;
    g_bad_sm_bits = 0u;

    const uint64_t c0 = g_cyc;
    g_in_tx = true;
    const rf_status_t st = c16 ? rf_tag_tx_chip16_at(start16, g_words, nchips)
                               : rf_tag_tx_chip_at(start16, g_words, nchips);
    g_in_tx = false;
    const uint64_t c1 = g_cyc;

    CHECK(!g_first_tb_pending, "%s: the counter was never read", what);
    CHECK(g_irq_unmasked == 0u, "%s: %u register accesses with IRQs unmasked", what, g_irq_unmasked);
    check_rearmed(what);

    const bool late = ahead < -1;
    if (k == K_DEAD) {
        g_dead_n++;
        const uint64_t limit = ((uint32_t)ahead >> 6) + nchips + (c16 ? nchips / 4u : 0u) + C_MARGIN_US;
        const uint64_t us = (c1 - c0) * 1000u / RF_SYSCLK_KHZ_NOMINAL;
        g_last_us = us;
        CHECK(st == RF_TIMEOUT && S.n_en == 0u && S.nouts == 0u,
              "%s: dead time base: st %d, enabled %u, chips %u (want RF_TIMEOUT, nothing sent)", what, st,
              S.n_en, S.nouts);
        CHECK(us >= limit && us <= limit + 2u, "%s: gave up after %llu us, want limit_us %llu (+2)", what,
              (unsigned long long)us, (unsigned long long)limit);
        return;
    }
    if (late) {
        g_late_n++;
        CHECK(st == RF_TIMEOUT && S.n_en == 0u && S.nouts == 0u,
              "%s: %d ticks late at the check: st %d, enabled %u, chips %u (want RF_TIMEOUT, nothing sent)",
              what, -ahead, st, S.n_en, S.nouts);
        return;
    }
    CHECK(S.n_en == 1u && S.n_dis == 1u, "%s: enabled %u / disabled %u times (ahead %d)", what, S.n_en, S.n_dis,
          ahead);
    if (S.n_en != 1u || S.n_dis != 1u) {
        return;
    }
    if (k == K_UNDERRUN) {
        g_under_n++;
        CHECK(st == RF_TIMEOUT && S.stalls > 0u, "%s: underrun: st %d, stalls %u (want RF_TIMEOUT)", what, st,
              S.stalls);
    } else {
        g_ok_n++;
        CHECK(st == RF_OK, "%s: st %d, want RF_OK (ahead %d at the check)", what, st, ahead);
        /* a frame of whole words stalls right after its last chip: fine */
        CHECK(S.stalls == 0u || (S.nouts > 0u && S.t_stall >= S.out_t[0] + (uint64_t)nchips * chip_cyc),
              "%s: the SM stalled inside a frame fed in time", what);
    }

    /* never early; the enable instant follows e16 by the tight poll only */
    const int32_t d = (int16_t)(uint16_t)(tick_at(S.t_en) - g_e16);
    const int32_t dmax = (ahead < 0 ? -ahead : 0) +
                         (int32_t)((2u * (COST_APB + g_jit) + COST_PIO + g_jit + CPT - 1u) / CPT) + 1;
    CHECK(d >= 0 && d <= dmax, "%s: enabled %d ticks after e16 (want 0..%d)", what, d, dmax);

    /* the chips */
    CHECK(S.nouts >= nchips, "%s: %u of %u chips clocked before the disable", what, S.nouts, nchips);
    unsigned bad = 0u, firstbad = 0u;
    for (uint32_t i = 0; i < nchips && i < S.nouts; i++) {
        const bool ok = S.out_bit[i] == g_chips[i] &&
                        (k == K_UNDERRUN || S.out_t[i] == S.out_t[0] + (uint64_t)i * chip_cyc);
        if (!ok && bad++ == 0u) {
            firstbad = i;
        }
    }
    CHECK(bad == 0u, "%s: %u chips wrong (first %u of %u)", what, bad, firstbad, nchips);
    CHECK(S.out_t[0] == S.t_en + 1u, "%s: chip 0 not at the enable (lead 0)", what);
    unsigned tail_on = 0u;
    for (uint32_t i = nchips; i < S.nouts; i++) {
        tail_on += S.out_bit[i];
        g_tail_seen++;
        g_tail_dirty += dirty;
    }
    CHECK(tail_on == 0u, "%s: %u load-on chips clocked after the %u-chip frame (tail bits not masked)", what,
          tail_on, nchips);

    if (k == K_UNDERRUN) {
        /* completion waits for the stall after the last word */
        CHECK(S.nouts == nwords * 32u && S.t_dis >= S.out_t[S.nouts - 1u] + chip_cyc,
              "%s: underrun: %u chips (want %u) / disabled before the stall after the last word", what, S.nouts,
              nwords * 32u);
        return;
    }
    /* time-based completion: not before e16 + nchips*40|80 + 4 ticks, then
     * at most two completion-loop iterations later */
    const uint64_t t_end_el = cyc_after_tick(S.t_en, g_e16, nchips * chip_ticks + C_END_MARGIN);
    const uint64_t slack = CPT + 2u * (COST_APB + 2u * COST_PIO + COST_APB + 4u * g_jit);
    CHECK(S.t_dis >= t_end_el, "%s: disabled %llu clk_sys before e16 + nchips*%u + 4 ticks (end_el)", what,
          (unsigned long long)(t_end_el - S.t_dis), chip_ticks);
    CHECK(S.t_dis <= t_end_el + slack, "%s: disabled %llu clk_sys after end_el (want <= %llu)", what,
          (unsigned long long)(S.t_dis - t_end_el), (unsigned long long)slack);
    /* end_el counts from e16, the enable lags it by d ticks: with d > 4 the
     * disable cuts the last chip (a load-off tail chip in every 14B frame,
     * iso14b_picc_chips()) by d - 4 ticks; bounded here to a quarter chip */
    const uint64_t chips_end = S.out_t[0] + (uint64_t)nchips * chip_cyc;
    CHECK(S.t_dis + 10u * CPT >= chips_end, "%s: last chip cut by %llu clk_sys (> 10 ticks)", what,
          (unsigned long long)(chips_end - S.t_dis));
    if (S.t_dis < chips_end && (int32_t)(chips_end - S.t_dis) > g_max_trunc) {
        g_max_trunc = (int32_t)(chips_end - S.t_dis);
    }
    if (S.t_dis >= t_end_el && (int32_t)(S.t_dis - t_end_el) > g_max_after) {
        g_max_after = (int32_t)(S.t_dis - t_end_el);
    }
}

static void tx_trials(bool c16)
{
    g_tail_seen = g_tail_dirty = g_late_n = g_ok_n = g_dead_n = g_under_n = 0u;
    g_max_trunc = g_max_after = 0;
    int t = 0;
    for (int i = 0; i < 600; i++, t++) {
        tx_trial(t, K_NORMAL, c16, 0u, AHEAD_RANDOM);
    }
    for (int i = 0; i < 400; i++, t++) {
        tx_trial(t, K_EDGE, c16, 0u, AHEAD_RANDOM);
    }
    for (int i = 0; i < 40; i++, t++) {
        tx_trial(t, K_DEAD, c16, 0u, AHEAD_RANDOM);
    }
    for (int i = 0; i < 60; i++, t++) {
        tx_trial(t, K_UNDERRUN, c16, 0u, AHEAD_RANDOM);
    }
    /* the test has teeth: late frames, tail chips of dirty frames seen */
    CHECK(g_late_n >= 50u && g_ok_n >= 600u && g_dead_n == 40u && g_under_n >= 50u && g_tail_dirty >= 100u,
          "coverage: late %u ok %u dead %u underrun %u dirty tail chips %u", g_late_n, g_ok_n, g_dead_n,
          g_under_n, g_tail_dirty);
    printf("%s: %d frames: %u RF_OK, %u late (RF_TIMEOUT), %u dead time base, %u underrun; %u tail chips "
           "clocked after frames (%u of dirty-tail frames), all load off; disable %d..%d clk_sys "
           "after end_el, last chip cut by at most %d clk_sys (%.1f ticks)\n",
           c16 ? "tx16 (16/fc chips)" : "tx (8/fc chips)", t, g_ok_n, g_late_n, g_dead_n, g_under_n, g_tail_seen, g_tail_dirty, 0, (int)g_max_after,
           (int)g_max_trunc, (double)g_max_trunc / (double)CPT);
}

/* Whole long frames (rf_tag_tx_chip_at / rf_tag_tx_chip16_at accept up to
 * MAX_CHIPS = 65535): 15693 answers (docs/m2c-iso15693-design.md §7.1: Read
 * Multiple 28 blocks 36818 chips, the high-rate cap 41682, the low-rate cap
 * 41794) and 65535, sent in full (RF_OK, every chip in place, time-based
 * completion), plus the dead-time-base give-up at those lengths with the
 * largest lead (32767 ticks): limit_us = ahead/64 + nchips (+ nchips/4 for
 * 16/fc chips) + 100, at most 52.85 ms at 41794 16/fc chips (§7.2). */
static void tx_long_trials(bool c16)
{
    static const uint32_t n16[] = {36818u, 41682u, 41794u, C_MAX_CHIPS};
    static const uint32_t n8[] = {C_MAX_CHIPS};
    const uint32_t *ns = c16 ? n16 : n8;
    const size_t nn = c16 ? sizeof n16 / sizeof n16[0] : sizeof n8 / sizeof n8[0];
    const unsigned ok0 = g_ok_n, dead0 = g_dead_n;
    int t = 10000;
    for (size_t i = 0; i < nn; i++, t++) {
        tx_trial(t, K_NORMAL, c16, ns[i], AHEAD_RANDOM);
    }
    for (size_t i = 0; i < nn; i++, t++) {
        tx_trial(t, K_DEAD, c16, ns[i], 32767);
        if (c16 && ns[i] == 41794u) {
            CHECK(g_last_us <= 52853u + 2u, "tx16 dead time base at 41794 chips: gave up after %llu us (> limit_us 52853 + 2)",
                  (unsigned long long)g_last_us);
            printf("tx16 (16/fc chips): dead time base at 41794 chips (low-rate cap), lead 32767 ticks: gave up "
                   "after %llu us (contract <= 52.85 ms)\n", (unsigned long long)g_last_us);
        }
    }
    CHECK(g_ok_n - ok0 == nn && g_dead_n - dead0 == nn, "%s long frames: %u RF_OK of %u, %u dead of %u",
          c16 ? "tx16" : "tx", g_ok_n - ok0, (unsigned)nn, g_dead_n - dead0, (unsigned)nn);
    printf("%s long frames: %u sent in full (", c16 ? "tx16 (16/fc chips)" : "tx (8/fc chips)", (unsigned)nn);
    for (size_t i = 0; i < nn; i++) {
        printf("%s%u", i ? ", " : "", (unsigned)ns[i]);
    }
    printf(" chips), the same lengths on a dead time base\n");
}

static void test_tx(void)
{
    /* rf_tag_init + rf_tag_chip_init state from test_inits (last board) */
    CHECK(s_chip_ready, "rf_tag_chip_init() not done");

    /* RF_PARAM: no register access */
    const unsigned a0 = g_access;
    CHECK(rf_tag_tx_chip_at(0u, NULL, 8u) == RF_PARAM, "NULL words");
    CHECK(rf_tag_tx_chip_at(0u, g_words, 0u) == RF_PARAM, "nchips 0");
    CHECK(rf_tag_tx_chip_at(0u, g_words, C_MAX_CHIPS + 1u) == RF_PARAM, "nchips 65536");
    s_chip_ready = false;
    CHECK(rf_tag_tx_chip_at(0u, g_words, 8u) == RF_PARAM, "rf_tag_chip_init() not done");
    s_chip_ready = true;
    /* the 8/fc chip length (plain rf_tag_chip_init()): the 16/fc entry point refuses */
    CHECK(rf_tag_tx_chip16_at(0u, g_words, 8u) == RF_PARAM, "rf_tag_tx_chip16_at() after rf_tag_chip_init()");
    CHECK(g_access == a0 && g_irq_depth == 0, "RF_PARAM paths touched registers / IRQ mask");
    tx_trials(false);
    tx_long_trials(false);
}

/* ---------------- ISO 15693: rf_tag_chip_init_ex() and 16/fc chips ---------------- */

static void reset_chip_state(void)
{
    memset(g_claimed, 0, sizeof g_claimed);
    memset(&g_chip, 0, sizeof g_chip);
    s_chip_ready = false;
    s_chip_nfc = 0u;
    s_chip_jmp = 0u;
    s_chip_off = -1;   /* a fresh boot: nothing loaded yet */
    g_clkdiv_writes = 0u;
    g_clkdiv_val = 0u;
    S.en = false;
    S.div = 1u;
    sm_reset_record();
}

static void test_inits_ex(void)
{
    static const uint32_t bad_len[] = {0u, 1u, 7u, 9u, 15u, 17u, 24u, 32u, 0xFFFFFFFFu};
    for (int b = 0; b < (int)RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        rf_tag_pins_t d;
        CHECK(rf_tag_pins_derive(&rf_board, &d), "board %d: rf_tag_pins_derive", b);
        s_tx_off_ins = RF_MODULATE_HIZ_OFF ? SET_PINDIRS0 : SET_PINS0;
        s_tx_mov_osr = 0xA0E3u;
        s_tx_out32 = 0x6060u;
        s_hw.pe_sh = d.pe_sh;

        /* unsupported chip lengths: false, nothing loaded / claimed / written */
        reset_chip_state();
        s_ready = true;
        for (size_t i = 0; i < sizeof bad_len / sizeof bad_len[0]; i++) {
            CHECK(!rf_tag_chip_init_ex(bad_len[i]), "board %d: rf_tag_chip_init_ex(%u) must be false", b,
                  (unsigned)bad_len[i]);
        }
        CHECK(g_chip.add_calls == 0u && g_chip.init_calls == 0u && !g_claimed[1][2] && g_clkdiv_writes == 0u &&
                  !s_chip_ready && s_chip_nfc == 0u,
              "board %d: an unsupported chip length touched SM2 / the state", b);
        /* without rf_tag_init() / with SM2 claimed: false, nothing loaded or written */
        s_ready = false;
        CHECK(!rf_tag_chip_init_ex(16u) && g_chip.add_calls == 0u && g_clkdiv_writes == 0u && s_chip_nfc == 0u,
              "board %d: rf_tag_chip_init_ex(16) without rf_tag_init()", b);
        s_ready = true;
        g_claimed[1][2] = true;
        CHECK(!rf_tag_chip_init_ex(16u) && g_chip.add_calls == 0u && g_clkdiv_writes == 0u && s_chip_nfc == 0u,
              "board %d: rf_tag_chip_init_ex(16) with PIO1 SM2 claimed", b);
        g_claimed[1][2] = false;

        /* _ex(8) == rf_tag_chip_init(): same helper calls, no CLKDIV write */
        CHECK(rf_tag_chip_init_ex(8u), "board %d: rf_tag_chip_init_ex(8) failed", b);
        CHECK(g_chip.add_calls == 1u && g_chip.add_pio == pio1 && g_chip.init_calls == 1u && g_chip.pio == pio1 &&
                  g_chip.sm == 2u && g_chip.off == CHIP_OFF && g_chip.pin == rf_board.modulate &&
                  g_chip.clkdiv == (uint32_t)RF_SYS_PER_FC && g_clkdiv_writes == 0u && S.div == (uint32_t)RF_SYS_PER_FC,
              "board %d: rf_tag_chip_init_ex(8) is not rf_tag_chip_init() (pin %u clkdiv %u, %u CLKDIV writes)", b,
              g_chip.pin, (unsigned)g_chip.clkdiv, g_clkdiv_writes);
        check_rearmed("rf_tag_chip_init_ex(8)");
        CHECK(rf_tag_chip_init_ex(8u) && g_chip.init_calls == 1u, "board %d: _ex(8) twice not idempotent", b);
        CHECK(!rf_tag_chip_init_ex(16u) && g_clkdiv_writes == 0u && S.div == (uint32_t)RF_SYS_PER_FC,
              "board %d: _ex(16) after _ex(8) must be false and touch nothing", b);
        CHECK(rf_tag_tx_chip16_at(0u, g_words, 8u) == RF_PARAM, "board %d: chip16 TX after _ex(8)", b);

        /* a direct rf_tag_chip_init() fixes 8/fc as well */
        reset_chip_state();
        CHECK(rf_tag_chip_init(), "board %d: rf_tag_chip_init()", b);
        CHECK(!rf_tag_chip_init_ex(16u) && g_clkdiv_writes == 0u && g_chip.init_calls == 1u,
              "board %d: _ex(16) after rf_tag_chip_init() must be false and touch nothing", b);
        CHECK(rf_tag_chip_init_ex(8u) && g_chip.init_calls == 1u, "board %d: _ex(8) after rf_tag_chip_init()", b);

        /* _ex(16): rf_tag_chip_init() (ends re-armed) + one CLKDIV write (doubled, integer) */
        reset_chip_state();
        CHECK(rf_tag_chip_init_ex(16u), "board %d: rf_tag_chip_init_ex(16) failed", b);
        CHECK(g_chip.add_calls == 1u && g_chip.init_calls == 1u && g_chip.pio == pio1 && g_chip.sm == 2u &&
                  g_chip.pin == rf_board.modulate && g_claimed[1][2],
              "board %d: _ex(16) did not run rf_tag_chip_init() (pin %u)", b, g_chip.pin);
        CHECK(g_clkdiv_writes == 1u && g_clkdiv_val == C_CHIP16_DIV << PIO_SM0_CLKDIV_INT_LSB &&
                  S.div == C_CHIP16_DIV,
              "board %d: _ex(16): %u CLKDIV writes, last 0x%08x, want one of 0x%08x (INT %u = 2 * RF_SYS_PER_FC, "
              "8 SM cycles = 16/fc)",
              b, g_clkdiv_writes, (unsigned)g_clkdiv_val, (unsigned)(C_CHIP16_DIV << PIO_SM0_CLKDIV_INT_LSB),
              (unsigned)C_CHIP16_DIV);
        check_rearmed("rf_tag_chip_init_ex(16)");
        CHECK(rf_tag_chip_init_ex(16u) && g_chip.init_calls == 1u && g_clkdiv_writes == 1u,
              "board %d: _ex(16) twice not idempotent", b);
        CHECK(!rf_tag_chip_init_ex(8u) && g_chip.init_calls == 1u && g_clkdiv_writes == 1u &&
                  S.div == C_CHIP16_DIV,
              "board %d: _ex(8) after _ex(16) must be false and touch nothing", b);
        CHECK(rf_tag_chip_init() && g_chip.init_calls == 1u && S.div == C_CHIP16_DIV,
              "board %d: rf_tag_chip_init() after _ex(16) must stay idempotent (divider kept)", b);
        printf("board %d (%s): rf_tag_chip_init_ex(16): chip TX pio1 SM2 GP%u, init /%u, CLKDIV 0x%08x "
               "(/%u: 8 SM cycles = %u clk_sys = 16/fc)\n",
               b, rf_board.name, g_chip.pin, (unsigned)g_chip.clkdiv, (unsigned)g_clkdiv_val, (unsigned)S.div,
               (unsigned)(8u * S.div));
    }
}

static void test_tx16(void)
{
    /* the _ex(16) state of the last board from test_inits_ex */
    CHECK(s_chip_ready && s_chip_nfc == 16u && S.div == C_CHIP16_DIV, "rf_tag_chip_init_ex(16) not done");
    const unsigned a0 = g_access;
    CHECK(rf_tag_tx_chip16_at(0u, NULL, 8u) == RF_PARAM, "chip16: NULL words");
    CHECK(rf_tag_tx_chip16_at(0u, g_words, 0u) == RF_PARAM, "chip16: nchips 0");
    CHECK(rf_tag_tx_chip16_at(0u, g_words, C_MAX_CHIPS + 1u) == RF_PARAM, "chip16: nchips 65536");
    s_chip_nfc = 0u;
    CHECK(rf_tag_tx_chip16_at(0u, g_words, 8u) == RF_PARAM, "chip16: chip length not set");
    s_chip_nfc = 8u;
    CHECK(rf_tag_tx_chip16_at(0u, g_words, 8u) == RF_PARAM, "chip16: chip length 8");
    s_chip_nfc = 16u;
    CHECK(g_access == a0 && g_irq_depth == 0, "chip16: RF_PARAM paths touched registers / IRQ mask");
    tx_trials(true);
    tx_long_trials(true);
}

/* ---------------- M3: SM2 release / re-claim (docs/m3-design.md §3.6) ---------------- */

enum { P_FEL, P_C8, P_C16, P_N };
static const char *const pname[P_N] = {"FeliCa", "chip8", "chip16"};
static const rf_tag_sm2_t powner[P_N] = {RF_TAG_SM2_FELICA, RF_TAG_SM2_CHIP8, RF_TAG_SM2_CHIP16};

static bool p_init(int p)
{
    return p == P_FEL ? rf_tag_felica_init() : rf_tag_chip_init_ex(p == P_C8 ? 8u : 16u);
}

static void sw_fresh(void)
{
    reset_chip_state();
    memset(&g_fel, 0, sizeof g_fel);
    memset(&g_env, 0, sizeof g_env);
    memset(g_unclaims, 0, sizeof g_unclaims);
    s_fel_ready = false;
    s_fel_jmp = 0u;
    s_fel_off = -1;
    s_env_ready = false;
    g_sm2_prog = PROG_NONE;
    g_env_disables = g_env_clears = g_env_flag_clears = 0u;
    g_bad_sm_bits = 0u;
    s_ready = true;
}

static void check_owner(int p, const char *what)
{
    const uint32_t div = p == P_C16 ? C_CHIP16_DIV : (uint32_t)RF_SYS_PER_FC;
    CHECK(rf_tag_sm2_owner() == powner[p] && g_claimed[1][2], "%s: owner %d, want %s, SM2 claimed %d", what,
          (int)rf_tag_sm2_owner(), pname[p], g_claimed[1][2]);
    CHECK(g_sm2_prog == (p == P_FEL ? PROG_FEL : PROG_CHIP), "%s: SM2 runs program %d", what, g_sm2_prog);
    CHECK(S.div == div, "%s: SM2 divider %u, want %u", what, (unsigned)S.div, (unsigned)div);
    if (p == P_FEL) {
        CHECK(g_fel.pio == pio1 && g_fel.sm == 2u && g_fel.off == FEL_OFF && g_fel.pin == rf_board.modulate &&
                  s_fel_jmp == pio_encode_jmp(FEL_OFF),
              "%s: rf_tx_felica_program_init(pio1, 2, cached off %u, MOD) got off %u pin %u", what, FEL_OFF,
              g_fel.off, g_fel.pin);
    } else {
        CHECK(g_chip.pio == pio1 && g_chip.sm == 2u && g_chip.off == CHIP_OFF && g_chip.pin == rf_board.modulate &&
                  s_chip_jmp == pio_encode_jmp(CHIP_OFF),
              "%s: rf_tx_chip_program_init(pio1, 2, cached off %u, MOD) got off %u pin %u", what, CHIP_OFF,
              g_chip.off, g_chip.pin);
    }
    check_rearmed(what);
}

static void test_sm2_switch(void)
{
    char what[96];
    rf_board_select(RF_BOARD_PICO, RF_BOARD_SRC_FORCED);
    rf_tag_pins_t d;
    CHECK(rf_tag_pins_derive(&rf_board, &d), "switch: rf_tag_pins_derive");
    s_hw.pe_sh = d.pe_sh;
    s_tx_off_ins = RF_MODULATE_HIZ_OFF ? SET_PINDIRS0 : SET_PINS0;
    s_tx_mov_osr = 0xA0E3u;
    s_tx_out32 = 0x6060u;

    /* preload */
    sw_fresh();
    s_ready = false;
    CHECK(!rf_tag_sm2_preload() && g_fel.add_calls == 0u && g_chip.add_calls == 0u,
          "preload without rf_tag_init() must add nothing");
    s_ready = true;
    CHECK(rf_tag_sm2_offset(RF_TAG_SM2_FELICA) == -1 && rf_tag_sm2_offset(RF_TAG_SM2_CHIP8) == -1,
          "offsets before any add: -1");
    CHECK(rf_tag_sm2_preload() && g_fel.add_calls == 1u && g_chip.add_calls == 1u && g_fel.add_pio == pio1 &&
              g_chip.add_pio == pio1,
          "preload adds both programs to PIO1 once");
    CHECK(rf_tag_sm2_offset(RF_TAG_SM2_FELICA) == FEL_OFF && rf_tag_sm2_offset(RF_TAG_SM2_CHIP8) == CHIP_OFF &&
              rf_tag_sm2_offset(RF_TAG_SM2_CHIP16) == CHIP_OFF && rf_tag_sm2_offset(RF_TAG_SM2_NONE) == -1,
          "cached offsets");
    CHECK(rf_tag_sm2_preload() && g_fel.add_calls == 1u && g_chip.add_calls == 1u, "second preload adds nothing");
    CHECK(rf_tag_sm2_owner() == RF_TAG_SM2_NONE && !g_claimed[1][2] && g_sm2_prog == PROG_NONE,
          "preload claims / inits nothing");
    const unsigned a0 = g_access;
    rf_tag_sm2_release();
    CHECK(g_access == a0 && g_unclaims[1] == 0u, "release with no owner touches nothing");

    for (int pre = 1; pre >= 0; pre--) {
        if (!pre) {
            sw_fresh();   /* no preload: the first init of each adds its program, later ones reuse it */
        }
        unsigned switches = 0;
        for (int round = 0; round < 3; round++) {
            for (int a = 0; a < P_N; a++) {
                for (int b = 0; b < P_N; b++) {
                    if (a == b) {
                        continue;
                    }
                    snprintf(what, sizeof what, "%s r%d %s -> %s", pre ? "preload" : "lazy", round, pname[a],
                             pname[b]);
                    sm_reset_record();
                    CHECK(p_init(a), "%s: init %s", what, pname[a]);
                    check_owner(a, what);
                    /* the other personality cannot take SM2 while a holds it: false, nothing touched */
                    const unsigned fi = g_fel.init_calls, ci = g_chip.init_calls, cw = g_clkdiv_writes;
                    CHECK(!p_init(b) && g_fel.init_calls == fi && g_chip.init_calls == ci &&
                              g_clkdiv_writes == cw && rf_tag_sm2_owner() == powner[a],
                          "%s: init %s while %s holds SM2 must fail and touch nothing", what, pname[b], pname[a]);
                    const unsigned un = g_unclaims[1];
                    rf_tag_sm2_release();
                    CHECK(rf_tag_sm2_owner() == RF_TAG_SM2_NONE && !g_claimed[1][2] && g_unclaims[1] == un + 1u &&
                              !s_fel_ready && !s_chip_ready && s_chip_nfc == 0u,
                          "%s: release of %s (owner %d, claimed %d)", what, pname[a], (int)rf_tag_sm2_owner(),
                          g_claimed[1][2]);
                    check_rearmed(what);
                    CHECK(rf_tag_tx_chip_at(0u, g_words, 8u) == RF_PARAM &&
                              rf_tag_tx_chip16_at(0u, g_words, 8u) == RF_PARAM,
                          "%s: chip TX after the release must be RF_PARAM", what);
                    CHECK(p_init(b), "%s: init %s after the release", what, pname[b]);
                    check_owner(b, what);
                    rf_tag_sm2_release();
                    CHECK(rf_tag_sm2_owner() == RF_TAG_SM2_NONE && !g_claimed[1][2], "%s: release of %s", what,
                          pname[b]);
                    check_rearmed(what);
                    CHECK(g_fel.add_calls == 1u && g_chip.add_calls == 1u,
                          "%s: PIO instruction memory grew (adds: FeliCa %u, chip %u)", what, g_fel.add_calls,
                          g_chip.add_calls);
                    CHECK(rf_tag_sm2_offset(RF_TAG_SM2_FELICA) == FEL_OFF &&
                              rf_tag_sm2_offset(RF_TAG_SM2_CHIP8) == CHIP_OFF,
                          "%s: cached offsets changed", what);
                    switches++;
                }
            }
        }
        CHECK(switches == 18u, "switch count %u", switches);
        CHECK(g_bad_sm_bits == 0u, "switch: CTRL bits of another SM / PIO touched");
    }

    /* env RX release / re-claim (PIO0 SM2) */
    sw_fresh();
    g_env_off = 5;
    CHECK(rf_tag_env_rx_init() && g_claimed[0][2] && g_env.calls == 1u, "env init");
    rf_tag_env_rx_release();
    CHECK(!g_claimed[0][2] && g_unclaims[0] == 1u && !s_env_ready && g_env_disables == 1u && g_env_clears == 1u &&
              g_env_flag_clears == 1u,
          "env release: unclaimed %u, disabled %u, FIFOs cleared %u, flags cleared %u", g_unclaims[0],
          g_env_disables, g_env_clears, g_env_flag_clears);
    const unsigned a1 = g_access;
    rf_tag_env_rx_release();
    CHECK(g_access == a1 && g_unclaims[0] == 1u, "second env release touches nothing");
    for (int i = 0; i < 3; i++) {
        CHECK(rf_tag_env_rx_init() && g_claimed[0][2] && g_env.calls == 2u + (unsigned)i && g_env.sm == 2u &&
                  g_env.off == 5u,
              "env re-init %d after the release", i);
        rf_tag_env_rx_release();
        CHECK(!g_claimed[0][2] && !s_env_ready, "env release %d", i);
    }
    CHECK(S.errors == 0u && g_bad_sm_bits == 0u, "env: PIO model: %s", S.err ? S.err : "");
    printf("SM2 switch: 3 rounds x 6 ordered pairs of {FeliCa, chip8, chip16}, with and without preload: "
           "1 add per program; env RX release / re-claim x3\n");
}

int main(void)
{
    printf("fwtest_tag_14b_hal: RF_SYS_PER_FC = %d (tick = %u clk_sys, chip = %u | %u clk_sys)\n", RF_SYS_PER_FC,
           (unsigned)CPT, (unsigned)CHIP_CYC, (unsigned)CHIP16_CYC);
    test_inits();
    test_tx();
    test_inits_ex();
    test_tx16();
    test_sm2_switch();
    printf("fwtest_tag_14b_hal: %u checks, %u failures\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
