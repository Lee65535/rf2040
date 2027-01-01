/* SPDX-License-Identifier: MIT
 *
 * Expected encodings of the shipped PIO programs, written by hand from
 * src/pio/rf_rx_period.pio, src/pio/rf_rx_pause.pio and
 * src/pio/rf_tx_manchester.pio, src/pio/rf_rx_env.pio and src/pio/rf_tx_felica.pio
 * (FeliCa, docs/m2c-felica-design.md §5.1/§7.2) and src/pio/rf_tx_chip.pio (ISO 14443B,
 * docs/m2c-iso14b-design.md §6.1/§7.2) using the Pico SDK's own pio_encode_*
 * (independent of tools/pioasm_lite.py).  Compiled with the host compiler
 * against hardware/pio_instructions.h + stubs/pico.h.
 *
 * Output (consumed by run_pio_prog_check.sh):
 *   @<program>            program start
 *   0xHHHH                one line per instruction, in program order
 *   wrap_target N / wrap N / offset_entry N / length N    (key value)
 *   define NAME VALUE     exported #defines
 *   @rf_tx_manchester_csdk  expected calls of the c-sdk helpers (see below)
 *
 * Built with -DRF_TX_CSDK_MOCK instead, this file is the ACTUAL side of the
 * last block: a mock of the few hardware/pio.h calls the c-sdk blocks make,
 * the pioasm_lite generated rf_tx_manchester.pio.h / rf_rx_pause.pio.h /
 * rf_rx_period.pio.h (include path from the script), and a driver that
 * prints what rf_tx_manchester_add() / rf_tx_manchester_program_init()
 * (including the oe_mode SET PINS -> SET PINDIRS patched program),
 * rf_rx_pause_program_init() and rf_rx_period_program_init() did.
 *
 * Clock ratio (docs/clk-ratio-design.md): both sides are built with
 * -DRF_SYS_PER_FC=<25|10> (default 25). The *_program_init() helpers take
 * the clock divider as a parameter (the .pio files define none); the mock
 * driver passes the firmware's values from src/engine/rf_ratio.h
 * (RF_TX_MANCHESTER_CLKDIV, RF_RX_PAUSE_CLKDIV, RF_RX_PERIOD_CLKDIV), the
 * expected side derives them from RF_SYS_PER_FC alone: TX clk_sys/fc, pause
 * meter clk_sys/(5 fc) = 67.8 MHz, period meter /1.
 *
 * Both boards (docs/board-design.md §5): the init-helper traces are
 * produced once per rf_board_table row with that board's pins (MOD for
 * rf_tx_manchester, tag-RX for rf_rx_pause, reader-RX for rf_rx_period),
 * on both sides; no GPIO number is written here. Both builds link
 * src/board/rf_board.c (run_pio_prog_check.sh).
 */
#include <stdio.h>

#include "rf_board.h"

#ifndef RF_SYS_PER_FC
#define RF_SYS_PER_FC 25
#endif
#ifndef RF_TX_CSDK_MOCK
#include "hardware/pio_instructions.h"

static int g_count;
#define E(v) do { printf("0x%04x\n", (unsigned)(v)); g_count++; } while (0)
#define D(n) pio_encode_delay(n)

enum { T_SYM = 0, T_PULSE = 3, T_WRAP = 7, T_IDLE = 8, T_LEN = 10 };

/* rf_tx_manchester; pin_dst = pio_pins (shipped) or pio_pindirs (oe_mode copy) */
static void tx_program(enum pio_src_dest pin_dst) {
    E(pio_encode_out(pio_x, 1));
    E(pio_encode_set(pio_y, 2));
    E(pio_encode_jmp_not_x(T_IDLE));
    E(pio_encode_set(pin_dst, 1) | D(7));
    E(pio_encode_set(pin_dst, 0) | D(6));
    E(pio_encode_jmp_y_dec(T_PULSE));
    E(pio_encode_set(pin_dst, 1) | D(7));
    E(pio_encode_set(pin_dst, 0) | D(4));
    E(pio_encode_nop() | D(31));
    E(pio_encode_jmp(T_SYM) | D(28));
}

int main(void) {
    /* ---- rf_rx_period ----   (.pio line order)
     *  0 rise:   mov isr, ~x
     *  1         push noblock
     *  2 rearm:  mov x, ~null
     *  3 hi_dec: jmp x-- hi         (hi = 4)
     *  4 hi:     jmp pin hi_dec     (hi_dec = 3)
     *  5 lo:     jmp pin rise       (.wrap_target; rise = 0)
     *  6         jmp x-- lo         (.wrap; lo = 5)
     *  7 entry:  jmp rearm [2]      (rearm = 2)
     */
    enum { P_RISE = 0, P_REARM = 2, P_HI_DEC = 3, P_HI = 4, P_LO = 5, P_ENTRY = 7 };
    printf("@rf_rx_period\n");
    E(pio_encode_mov_not(pio_isr, pio_x));
    E(pio_encode_push(false, false));
    E(pio_encode_mov_not(pio_x, pio_null));
    E(pio_encode_jmp_x_dec(P_HI));
    E(pio_encode_jmp_pin(P_HI_DEC));
    E(pio_encode_jmp_pin(P_RISE));
    E(pio_encode_jmp_x_dec(P_LO));
    E(pio_encode_jmp(P_REARM) | D(2));
    printf("wrap_target %d\nwrap %d\noffset_entry %d\nlength 8\n", P_LO, P_LO + 1, P_ENTRY);
    printf("define RF_RX_PERIOD_COUNT_CYCLES 2u\n");
    printf("define RF_RX_PERIOD_COUNT_OFFSET 4u\n");

    /* ---- rf_rx_pause ----   (QUAL_ITER = 4)
     *  0 glitch: jmp x-- g2         (g2 = 1)
     *  1 g2:     set y, 3
     *  2 hi_dec: jmp x-- hi         (hi = 3)
     *  3 hi:     jmp pin hi_dec     (hi_dec = 2)
     *  4 q1:     jmp x-- q2         (q2 = 5)
     *  5 q2:     jmp pin glitch     (glitch = 0)
     *  6         jmp x-- q4         (q4 = 7)
     *  7 q4:     jmp y-- q1         (q1 = 4)
     *  8         mov isr, ~x
     *  9         push noblock
     * 10 rearm:  mov x, ~null
     * 11         set y, 3
     * 12 lo:     jmp pin hi_dec     (.wrap_target)
     * 13         jmp x-- lo         (.wrap)
     * 14 entry:  jmp rearm [18]
     */
    enum { Q_GLITCH = 0, Q_G2 = 1, Q_HI_DEC = 2, Q_HI = 3, Q_Q1 = 4, Q_Q2 = 5, Q_Q4 = 7,
           Q_REARM = 10, Q_LO = 12, Q_ENTRY = 14, QUAL_ITER = 4 };
    printf("@rf_rx_pause\n");
    E(pio_encode_jmp_x_dec(Q_G2));
    E(pio_encode_set(pio_y, QUAL_ITER - 1));
    E(pio_encode_jmp_x_dec(Q_HI));
    E(pio_encode_jmp_pin(Q_HI_DEC));
    E(pio_encode_jmp_x_dec(Q_Q2));
    E(pio_encode_jmp_pin(Q_GLITCH));
    E(pio_encode_jmp_x_dec(Q_Q4));
    E(pio_encode_jmp_y_dec(Q_Q1));
    E(pio_encode_mov_not(pio_isr, pio_x));
    E(pio_encode_push(false, false));
    E(pio_encode_mov_not(pio_x, pio_null));
    E(pio_encode_set(pio_y, QUAL_ITER - 1));
    E(pio_encode_jmp_pin(Q_HI_DEC));
    E(pio_encode_jmp_x_dec(Q_LO));
    E(pio_encode_jmp(Q_REARM) | D(18));
    printf("wrap_target %d\nwrap %d\noffset_entry %d\nlength 15\n", Q_LO, Q_LO + 1, Q_ENTRY);
    printf("define RF_RX_PAUSE_COUNT_CYCLES 2u\n");
    printf("define RF_RX_PAUSE_COUNT_OFFSET 5u\n");
    printf("define RF_RX_PAUSE_QUAL_TICKS 16u\n");
    printf("define RF_RX_PAUSE_REJECT_TICKS 14u\n");

    /* ---- rf_tx_manchester ----
     *  0 sym:   out x, 1            (.wrap_target)
     *  1        set y, 2
     *  2        jmp !x idle         (idle = 8)
     *  3 pulse: set pins, 1 [7]
     *  4        set pins, 0 [6]
     *  5        jmp y-- pulse       (pulse = 3)
     *  6        set pins, 1 [7]
     *  7        set pins, 0 [4]     (.wrap)
     *  8 idle:  nop [31]
     *  9        jmp sym [28]        (sym = 0)
     */
    printf("@rf_tx_manchester\n");
    tx_program(pio_pins);
    printf("wrap_target %d\nwrap %d\nlength %d\n", T_SYM, T_WRAP, T_LEN);
    printf("define RF_TX_MANCHESTER_HALF_CYCLES 64u\n");
    printf("define RF_TX_MANCHESTER_LEAD_CYCLES 3u\n");

    /* ---- rf_rx_env ----   (FeliCa reader RX, PIO0 SM1)
     *  0 h2:     jmp x-- rl [1]     (rl = 5)
     *  1 start2: nop
     *  2 start:  mov isr, ~x
     *  3         push noblock
     *  4         mov x, ~null
     *  5 rl:     mov y, osr
     *  6 s2:     jmp pin h2         (h2 = 0)
     *  7         jmp x-- s0         (s0 = 8)
     *  8 s0:     jmp pin rl         (rl = 5)
     *  9         jmp y-- s2         (s2 = 6)
     * 10         mov isr, ~x
     * 11         push noblock
     * 12         in y, 1
     * 13         mov x, ~isr
     * 14 idle:   jmp pin start      (.wrap_target, public; start = 2)
     * 15         jmp x-- i2         (i2 = 16)
     * 16 i2:     jmp pin start2 [1] (.wrap; start2 = 1)
     */
    enum { V_H2 = 0, V_START2 = 1, V_START = 2, V_RL = 5, V_S2 = 6, V_S0 = 8, V_IDLE = 14,
           V_I2 = 16, V_LEN = 17 };
    printf("@rf_rx_env\n");
    E(pio_encode_jmp_x_dec(V_RL) | D(1));
    E(pio_encode_nop());
    E(pio_encode_mov_not(pio_isr, pio_x));
    E(pio_encode_push(false, false));
    E(pio_encode_mov_not(pio_x, pio_null));
    E(pio_encode_mov(pio_y, pio_osr));
    E(pio_encode_jmp_pin(V_H2));
    E(pio_encode_jmp_x_dec(V_S0));
    E(pio_encode_jmp_pin(V_RL));
    E(pio_encode_jmp_y_dec(V_S2));
    E(pio_encode_mov_not(pio_isr, pio_x));
    E(pio_encode_push(false, false));
    E(pio_encode_in(pio_y, 1));
    E(pio_encode_mov_not(pio_x, pio_isr));
    E(pio_encode_jmp_pin(V_START));
    E(pio_encode_jmp_x_dec(V_I2));
    E(pio_encode_jmp_pin(V_START2) | D(1));
    printf("wrap_target %d\nwrap %d\noffset_idle %d\nlength %d\n", V_IDLE, V_I2, V_IDLE, V_LEN);
    printf("define RF_RX_ENV_COUNT_CYCLES 4u\n");
    printf("define RF_RX_ENV_OFFSET_START 0u\n");
    printf("define RF_RX_ENV_OFFSET_END 9u\n");
    printf("define RF_RX_ENV_KIND_START 0x80000000u\n");
    printf("define RF_RX_ENV_COUNT_MASK 0x7FFFFFFFu\n");
    printf("define RF_RX_ENV_GAP_BASE_CYCLES 12u\n");
    printf("define RF_RX_ENV_GAP_STEP_CYCLES 4u\n");
    printf("define RF_RX_ENV_X0 0x7FFFFFFFu\n");

    /* ---- rf_tx_felica ----   (FeliCa tag TX, PIO1 SM2)
     *  0 out pins, 1 [31]   (.wrap_target, .wrap)
     */
    printf("@rf_tx_felica\n");
    E(pio_encode_out(pio_pins, 1) | D(31));
    printf("wrap_target 0\nwrap 0\nlength 1\n");
    printf("define RF_TX_FELICA_HALF_CYCLES 32u\n");
    printf("define RF_TX_FELICA_LEAD_CYCLES 0u\n");

    /* ---- rf_tx_chip ----   (ISO 14443B tag TX, PIO1 SM2)
     *  0 out pins, 1 [7]    (.wrap_target, .wrap)
     */
    printf("@rf_tx_chip\n");
    E(pio_encode_out(pio_pins, 1) | D(7));
    printf("wrap_target 0\nwrap 0\nlength 1\n");
    printf("define RF_TX_CHIP_CYCLES 8u\n");
    printf("define RF_TX_CHIP_LEAD_CYCLES 0u\n");

    /* ---- rf_tx_manchester c-sdk helpers (expected mock trace) ----
     * The mock's pio_add_program prints the words it is given and returns 5. */
    printf("@rf_tx_manchester_csdk\n");
    for (int oe = 0; oe < 2; oe++) {
        tx_program(oe ? pio_pindirs : pio_pins);   /* oe: SET PINS -> SET PINDIRS */
        printf("origin -1 length %d\n", T_LEN);
        printf("add oe=%d -> 5\n", oe);
    }
    printf("add oe=0 full -> -1 (add calls 0)\n");
    printf("add oe=1 full -> -1 (add calls 0)\n");
    for (int oe = 0; oe < 2; oe++) {
        tx_program(oe ? pio_pindirs : pio_pins);
        printf("origin -1 length %d\n", T_LEN);
        printf("add oe=%d sdk-error -> -1\n", oe);
    }
    /* rf_tx_manchester_program_init(pio, sm 1, offset 5, MOD pin, oe, clk_sys/fc),
     * per board */
    const unsigned tx_div = (unsigned)RF_SYS_PER_FC;          /* 1 SM cycle = 1/fc */
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        const unsigned m = rf_board_table[b].modulate;
        printf("board %s tx\n", rf_board_table[b].name);
        for (int oe = 0; oe < 2; oe++) {
            printf("  set_enabled sm=1 0\n");
            printf("  set_pins_with_mask values=0x0 mask=0x%x\n", 1u << m);
            printf("  set_consecutive_pindirs base=%u count=1 out=%d\n", m, !oe);
            printf("  sm_init pc=5 wrap=%d..%d set=%u/1 out_shift right=1 autopull=1 thresh=32 "
                   "join=tx clkdiv=%u+0/256\n", 5 + T_SYM, 5 + T_WRAP, m, tx_div);
            printf("init sm=1 offset=5 pin=%u oe=%d -> 1\n", m, oe);
        }
        printf("  set_enabled sm=1 0\n");
        printf("  set_pins_with_mask values=0x0 mask=0x%x\n", 1u << m);
        printf("  set_consecutive_pindirs base=%u count=1 out=1\n", m);
        printf("init pindirs-error -> 0 (sm_init calls 0)\n");
        printf("  set_enabled sm=1 0\n");
        printf("  set_pins_with_mask values=0x0 mask=0x%x\n", 1u << m);
        printf("  set_consecutive_pindirs base=%u count=1 out=1\n", m);
        printf("  sm_init pc=5 wrap=%d..%d set=%u/1 out_shift right=1 autopull=1 thresh=32 "
               "join=tx clkdiv=%u+0/256\n", 5 + T_SYM, 5 + T_WRAP, m, tx_div);
        printf("init sm_init-error -> 0\n");
    }

    /* ---- rf_rx_pause / rf_rx_period c-sdk init (expected mock trace) ----
     * rf_rx_pause_program_init(pio, sm 0, offset 3, tag-RX pin, clk_sys/(5 fc)):
     * the meter must tick at 67.8 MHz = 5 ticks per 1/fc at every ratio. */
    printf("@rf_rx_csdk\n");
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        const unsigned t = rf_board_table[b].tag_rx, r = rf_board_table[b].reader_rx;
        printf("board %s rx\n", rf_board_table[b].name);
        printf("  gpio_init pin=%u\n", t);
        printf("  pull_up pin=%u\n", t);
        printf("  set_consecutive_pindirs base=%u count=1 out=0\n", t);
        printf("  sm_init pc=%d wrap=%d..%d jmp_pin=%u in=%u in_shift right=0 autopush=0 thresh=32 "
               "join=rx clkdiv=%u+0/256\n", 3 + Q_ENTRY, 3 + Q_LO, 3 + Q_LO + 1, t, t,
               (unsigned)RF_SYS_PER_FC / 5u);
        printf("pause init sm=0 offset=3 pin=%u -> 1\n", t);
        /* rf_rx_period_program_init(pio, sm 0, offset 0, reader-RX pin, 1): clk_sys counts */
        printf("  gpio_init pin=%u\n", r);
        printf("  pull_down pin=%u\n", r);
        printf("  set_consecutive_pindirs base=%u count=1 out=0\n", r);
        printf("  sm_init pc=%d wrap=%d..%d jmp_pin=%u in=%u in_shift right=0 autopush=0 thresh=32 "
               "join=rx clkdiv=1+0/256\n", P_ENTRY, P_LO, P_LO + 1, r, r);
        printf("period init sm=0 offset=0 pin=%u -> 1\n", r);
    }

    /* ---- rf_tx_felica / rf_rx_env c-sdk helpers (expected mock trace) ----
     * rf_tx_felica_add (oe: OUT PINS -> OUT PINDIRS), then per board
     * rf_tx_felica_program_init(pio, sm 2, offset 5, MOD pin, oe, clk_sys/fc)
     * and rf_rx_env_program_init(pio, sm 1, offset 8, reader-RX pin, 1). */
    printf("@rf_felica_csdk\n");
    for (int oe = 0; oe < 2; oe++) {
        printf("0x%04x\n", (unsigned)(pio_encode_out(oe ? pio_pindirs : pio_pins, 1) | D(31)));
        printf("origin -1 length 1\n");
        printf("felica add oe=%d -> 5\n", oe);
    }
    printf("felica add full -> -1 (add calls 0)\n");
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        const unsigned m = rf_board_table[b].modulate, r = rf_board_table[b].reader_rx;
        printf("board %s felica\n", rf_board_table[b].name);
        for (int oe = 0; oe < 2; oe++) {
            printf("  set_enabled sm=2 0\n");
            printf("  set_pins_with_mask values=0x0 mask=0x%x\n", 1u << m);
            printf("  set_consecutive_pindirs base=%u count=1 out=%d\n", m, !oe);
            printf("  sm_init pc=5 wrap=5..5 set=%u/1 out=%u/1 out_shift right=1 autopull=1 thresh=32 "
                   "join=tx clkdiv=%u+0/256\n", m, m, tx_div);
            printf("felica init sm=2 offset=5 pin=%u oe=%d -> 1\n", m, oe);
        }
        printf("  gpio_init pin=%u\n", r);
        printf("  pull_down pin=%u\n", r);
        printf("  set_consecutive_pindirs base=%u count=1 out=0\n", r);
        printf("  sm_init pc=%d wrap=%d..%d jmp_pin=%u in=%u in_shift right=1 autopush=0 thresh=32 "
               "join=rx clkdiv=1+0/256 out_shift right=1 autopull=0 thresh=32\n",
               8 + V_IDLE, 8 + V_IDLE, 8 + V_I2, r, r);
        printf("env init sm=1 offset=8 pin=%u -> 1\n", r);
    }

    /* ---- rf_tx_chip / rf_rx_env (tag instance) c-sdk helpers (expected mock trace) ----
     * rf_tx_chip_add (oe: OUT PINS -> OUT PINDIRS), then per board
     * rf_tx_chip_program_init(pio, sm 2, offset 5, MOD pin, oe, clk_sys/fc) and
     * rf_rx_env_program_init_nopad(pio, sm 2, offset 8, tag-RX pin, clk_sys/(5 fc)):
     * one SM cycle per tag tick, and NO gpio_init / pull / pindirs line (the
     * tag-RX pin stays PIO1's, docs/m2c-iso14b-design.md §6.1). */
    printf("@rf_chip_csdk\n");
    for (int oe = 0; oe < 2; oe++) {
        printf("0x%04x\n", (unsigned)(pio_encode_out(oe ? pio_pindirs : pio_pins, 1) | D(7)));
        printf("origin -1 length 1\n");
        printf("chip add oe=%d -> 5\n", oe);
    }
    printf("chip add full -> -1 (add calls 0)\n");
    for (int oe = 0; oe < 2; oe++) {
        printf("0x%04x\n", (unsigned)(pio_encode_out(oe ? pio_pindirs : pio_pins, 1) | D(7)));
        printf("origin -1 length 1\n");
        printf("chip add oe=%d sdk-error -> -1\n", oe);
    }
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        const unsigned m = rf_board_table[b].modulate, t = rf_board_table[b].tag_rx;
        printf("board %s chip\n", rf_board_table[b].name);
        for (int oe = 0; oe < 2; oe++) {
            printf("  set_enabled sm=2 0\n");
            printf("  set_pins_with_mask values=0x0 mask=0x%x\n", 1u << m);
            printf("  set_consecutive_pindirs base=%u count=1 out=%d\n", m, !oe);
            printf("  sm_init pc=5 wrap=5..5 set=%u/1 out=%u/1 out_shift right=1 autopull=1 thresh=32 "
                   "join=tx clkdiv=%u+0/256\n", m, m, tx_div);
            printf("chip init sm=2 offset=5 pin=%u oe=%d -> 1\n", m, oe);
        }
        printf("  set_enabled sm=2 0\n");
        printf("  set_pins_with_mask values=0x0 mask=0x%x\n", 1u << m);
        printf("  set_consecutive_pindirs base=%u count=1 out=1\n", m);
        printf("chip init pindirs-error -> 0 (sm_init calls 0)\n");
        printf("  sm_init pc=%d wrap=%d..%d jmp_pin=%u in=%u in_shift right=1 autopush=0 thresh=32 "
               "join=rx clkdiv=%u+0/256 out_shift right=1 autopull=0 thresh=32\n",
               8 + V_IDLE, 8 + V_IDLE, 8 + V_I2, t, t, (unsigned)RF_SYS_PER_FC / 5u);
        printf("tag env init sm=2 offset=8 pin=%u -> 1\n", t);
    }

    fprintf(stderr, "pio_prog_check: %d expected instructions printed\n", g_count);
    return 0;
}
#else /* RF_TX_CSDK_MOCK */
/* ---- minimal mock of the hardware/pio.h API used by the c-sdk block ---- */
#include <string.h>
#include "pico.h"

#define PICO_OK 0
typedef struct { int dummy; } pio_hw_t;
typedef pio_hw_t *PIO;
typedef struct pio_program {
    const uint16_t *instructions;
    uint8_t length;
    int8_t origin;
    uint8_t pio_version;
} pio_program_t;
typedef struct {
    uint wrap_target, wrap, set_base, set_count, out_right, autopull, thresh, join;
    uint jmp_pin, in_base, in_right, autopush, push_thresh;
    uint out_base, out_count;
    uint32_t div_int;
    uint8_t div_frac;
} pio_sm_config;
enum pio_fifo_join { PIO_FIFO_JOIN_NONE = 0, PIO_FIFO_JOIN_TX = 1, PIO_FIFO_JOIN_RX = 2 };

static int m_can_add = 1, m_add_rc = 5, m_add_calls, m_pindirs_rc = PICO_OK,
           m_init_rc = PICO_OK, m_init_calls;

static pio_sm_config pio_get_default_sm_config(void) {
    pio_sm_config c;
    memset(&c, 0xff, sizeof c);   /* "unset" markers show up in the output */
    c.join = 0;
    return c;
}
static void sm_config_set_wrap(pio_sm_config *c, uint wt, uint w) { c->wrap_target = wt; c->wrap = w; }
static void sm_config_set_set_pins(pio_sm_config *c, uint b, uint n) { c->set_base = b; c->set_count = n; }
static void sm_config_set_out_pins(pio_sm_config *c, uint b, uint n) { c->out_base = b; c->out_count = n; }
static void sm_config_set_out_shift(pio_sm_config *c, bool r, bool a, uint t) {
    c->out_right = r; c->autopull = a; c->thresh = t;
}
static void sm_config_set_fifo_join(pio_sm_config *c, enum pio_fifo_join j) { c->join = (uint)j; }
static void sm_config_set_clkdiv_int_frac8(pio_sm_config *c, uint32_t i, uint8_t f) {
    c->div_int = i; c->div_frac = f;
}
static void sm_config_set_jmp_pin(pio_sm_config *c, uint p) { c->jmp_pin = p; }
static void sm_config_set_in_pins(pio_sm_config *c, uint p) { c->in_base = p; }
static void sm_config_set_in_shift(pio_sm_config *c, bool r, bool a, uint t) {
    c->in_right = r; c->autopush = a; c->push_thresh = t;
}
static void pio_gpio_init(PIO pio, uint pin) { (void)pio; printf("  gpio_init pin=%u\n", pin); }
static void gpio_pull_up(uint pin) { printf("  pull_up pin=%u\n", pin); }
static void gpio_pull_down(uint pin) { printf("  pull_down pin=%u\n", pin); }
static bool pio_can_add_program(PIO pio, const pio_program_t *p) { (void)pio; (void)p; return m_can_add; }
static int pio_add_program(PIO pio, const pio_program_t *p) {
    (void)pio;
    m_add_calls++;
    for (uint i = 0; i < p->length; i++) {
        printf("0x%04x\n", (unsigned)p->instructions[i]);
    }
    printf("origin %d length %u\n", p->origin, (unsigned)p->length);
    return m_add_rc;
}
static void pio_sm_set_enabled(PIO pio, uint sm, bool en) {
    (void)pio; printf("  set_enabled sm=%u %d\n", sm, en);
}
static void pio_sm_set_pins_with_mask(PIO pio, uint sm, uint32_t v, uint32_t m) {
    (void)pio; (void)sm; printf("  set_pins_with_mask values=0x%x mask=0x%x\n", (unsigned)v, (unsigned)m);
}
static int pio_sm_set_consecutive_pindirs(PIO pio, uint sm, uint b, uint n, bool out) {
    (void)pio; (void)sm;
    printf("  set_consecutive_pindirs base=%u count=%u out=%d\n", b, n, out);
    return m_pindirs_rc;
}
static int pio_sm_init(PIO pio, uint sm, uint pc, const pio_sm_config *c) {
    (void)pio; (void)sm;
    m_init_calls++;
    if (c->join == PIO_FIFO_JOIN_RX) {
        printf("  sm_init pc=%u wrap=%u..%u jmp_pin=%u in=%u in_shift right=%u autopush=%u "
               "thresh=%u join=rx clkdiv=%u+%u/256", pc, c->wrap_target, c->wrap, c->jmp_pin,
               c->in_base, c->in_right, c->autopush, c->push_thresh,
               (unsigned)c->div_int, (unsigned)c->div_frac);
        if (c->out_right != 0xffffffffu) {   /* set by rf_rx_env only */
            printf(" out_shift right=%u autopull=%u thresh=%u", c->out_right, c->autopull, c->thresh);
        }
        printf("\n");
        return m_init_rc;
    }
    printf("  sm_init pc=%u wrap=%u..%u set=%u/%u", pc, c->wrap_target, c->wrap, c->set_base,
           c->set_count);
    if (c->out_base != 0xffffffffu) {   /* set by rf_tx_felica only */
        printf(" out=%u/%u", c->out_base, c->out_count);
    }
    printf(" out_shift right=%u autopull=%u thresh=%u join=%s clkdiv=%u+%u/256\n", c->out_right,
           c->autopull, c->thresh, c->join == PIO_FIFO_JOIN_TX ? "tx" : "other",
           (unsigned)c->div_int, (unsigned)c->div_frac);
    return m_init_rc;
}

#include "rf_tx_manchester.pio.h"
#include "rf_rx_pause.pio.h"
#include "rf_rx_period.pio.h"
#include "rf_rx_env.pio.h"
#include "rf_tx_felica.pio.h"
#include "rf_tx_chip.pio.h"
#include "rf_ratio.h"   /* the firmware's dividers (src/engine) */

int main(void) {
    static pio_hw_t hw;
    PIO pio = &hw;
    printf("@rf_tx_manchester_csdk\n");
    for (int oe = 0; oe < 2; oe++) {
        printf("add oe=%d -> %d\n", oe, rf_tx_manchester_add(pio, oe != 0));
    }
    m_can_add = 0;
    for (int oe = 0; oe < 2; oe++) {
        m_add_calls = 0;
        int rc = rf_tx_manchester_add(pio, oe != 0);
        printf("add oe=%d full -> %d (add calls %d)\n", oe, rc, m_add_calls);
    }
    m_can_add = 1;
    m_add_rc = -2;   /* e.g. PICO_ERROR_VERSION_MISMATCH */
    for (int oe = 0; oe < 2; oe++) {
        printf("add oe=%d sdk-error -> %d\n", oe, rf_tx_manchester_add(pio, oe != 0));
    }
    bool ok;
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        const unsigned m = rf_board.modulate;
        printf("board %s tx\n", rf_board.name);
        for (int oe = 0; oe < 2; oe++) {
            ok = rf_tx_manchester_program_init(pio, 1, 5, m, oe != 0, RF_TX_MANCHESTER_CLKDIV);
            printf("init sm=1 offset=5 pin=%u oe=%d -> %d\n", m, oe, ok);
        }
        m_pindirs_rc = -1;
        m_init_calls = 0;
        ok = rf_tx_manchester_program_init(pio, 1, 5, m, false, RF_TX_MANCHESTER_CLKDIV);
        printf("init pindirs-error -> %d (sm_init calls %d)\n", ok, m_init_calls);
        m_pindirs_rc = PICO_OK;
        m_init_rc = -1;
        ok = rf_tx_manchester_program_init(pio, 1, 5, m, false, RF_TX_MANCHESTER_CLKDIV);
        printf("init sm_init-error -> %d\n", ok);
        m_init_rc = PICO_OK;
    }

    printf("@rf_rx_csdk\n");
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        printf("board %s rx\n", rf_board.name);
        ok = rf_rx_pause_program_init(pio, 0, 3, rf_board.tag_rx, RF_RX_PAUSE_CLKDIV);
        printf("pause init sm=0 offset=3 pin=%u -> %d\n", (unsigned)rf_board.tag_rx, ok);
        ok = rf_rx_period_program_init(pio, 0, 0, rf_board.reader_rx, RF_RX_PERIOD_CLKDIV);
        printf("period init sm=0 offset=0 pin=%u -> %d\n", (unsigned)rf_board.reader_rx, ok);
    }

    printf("@rf_felica_csdk\n");
    m_add_rc = 5;
    for (int oe = 0; oe < 2; oe++) {
        printf("felica add oe=%d -> %d\n", oe, rf_tx_felica_add(pio, oe != 0));
    }
    m_can_add = 0;
    m_add_calls = 0;
    printf("felica add full -> %d (add calls %d)\n", rf_tx_felica_add(pio, false), m_add_calls);
    m_can_add = 1;
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        const unsigned m = rf_board.modulate;
        printf("board %s felica\n", rf_board.name);
        for (int oe = 0; oe < 2; oe++) {
            ok = rf_tx_felica_program_init(pio, 2, 5, m, oe != 0, RF_TX_FELICA_CLKDIV);
            printf("felica init sm=2 offset=5 pin=%u oe=%d -> %d\n", m, oe, ok);
        }
        ok = rf_rx_env_program_init(pio, 1, 8, rf_board.reader_rx, RF_RX_ENV_CLKDIV);
        printf("env init sm=1 offset=8 pin=%u -> %d\n", (unsigned)rf_board.reader_rx, ok);
    }

    printf("@rf_chip_csdk\n");
    m_add_rc = 5;
    for (int oe = 0; oe < 2; oe++) {
        printf("chip add oe=%d -> %d\n", oe, rf_tx_chip_add(pio, oe != 0));
    }
    m_can_add = 0;
    m_add_calls = 0;
    printf("chip add full -> %d (add calls %d)\n", rf_tx_chip_add(pio, false), m_add_calls);
    m_can_add = 1;
    m_add_rc = -2;   /* e.g. PICO_ERROR_VERSION_MISMATCH */
    for (int oe = 0; oe < 2; oe++) {
        printf("chip add oe=%d sdk-error -> %d\n", oe, rf_tx_chip_add(pio, oe != 0));
    }
    m_add_rc = 5;
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        const unsigned m = rf_board.modulate;
        printf("board %s chip\n", rf_board.name);
        for (int oe = 0; oe < 2; oe++) {
            ok = rf_tx_chip_program_init(pio, 2, 5, m, oe != 0, RF_TX_CHIP_CLKDIV);
            printf("chip init sm=2 offset=5 pin=%u oe=%d -> %d\n", m, oe, ok);
        }
        m_pindirs_rc = -1;
        m_init_calls = 0;
        ok = rf_tx_chip_program_init(pio, 2, 5, m, false, RF_TX_CHIP_CLKDIV);
        printf("chip init pindirs-error -> %d (sm_init calls %d)\n", ok, m_init_calls);
        m_pindirs_rc = PICO_OK;
        ok = rf_rx_env_program_init_nopad(pio, 2, 8, rf_board.tag_rx, RF_TAG_ENV_CLKDIV);
        printf("tag env init sm=2 offset=8 pin=%u -> %d\n", (unsigned)rf_board.tag_rx, ok);
    }
    return 0;
}
#endif /* RF_TX_CSDK_MOCK */
