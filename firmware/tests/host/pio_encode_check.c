/* SPDX-License-Identifier: MIT
 *
 * Host-side reference encodings for the pioasm_lite cross-check.
 *
 * Compiled with the host C compiler against the Pico SDK's own
 * hardware/pio_instructions.h (using the stub tests/host/stubs/pico.h).
 * Prints "@<program>" followed by one 0xHHHH line per instruction, in the
 * same order as the programs in pio_check.pio. run_pio_check.sh compares this
 * output with what pioasm_lite.py assembles from pio_check.pio.
 *
 * Keep this table and pio_check.pio in lock step.
 */
#include <stdio.h>
#include "hardware/pio_instructions.h"

static int g_count;

#define PROG(name) printf("@%s\n", name)
#define E(v) do { printf("0x%04x\n", (unsigned)(v)); g_count++; } while (0)

/* side-set / delay helpers: bits = side_set count (without the opt bit) */
#define S(bits, v)  pio_encode_sideset((bits), (v))
#define SO(bits, v) pio_encode_sideset_opt((bits), (v))
#define D(n)        pio_encode_delay(n)

int main(void) {
    /* ---- chk_flow ---- */
    PROG("chk_flow");
    E(pio_encode_jmp(0));
    E(pio_encode_jmp_not_x(1));
    E(pio_encode_jmp_x_dec(2));
    E(pio_encode_jmp_not_y(3));
    E(pio_encode_jmp_y_dec(4));
    E(pio_encode_jmp_x_ne_y(5));
    E(pio_encode_jmp_pin(6));
    E(pio_encode_jmp_not_osre(7));
    E(pio_encode_wait_gpio(false, 0));
    E(pio_encode_wait_gpio(true, 31));
    E(pio_encode_wait_pin(false, 0));
    E(pio_encode_wait_pin(true, 5));
    E(pio_encode_wait_irq(false, false, 0));
    E(pio_encode_wait_irq(true, false, 7));
    E(pio_encode_wait_irq(true, true, 3));
    E(pio_encode_wait_irq(false, true, 2));
    E(pio_encode_in(pio_pins, 1));
    E(pio_encode_in(pio_x, 32));
    E(pio_encode_in(pio_y, 8));
    E(pio_encode_in(pio_null, 16));
    E(pio_encode_in(pio_status, 7));
    E(pio_encode_in(pio_isr, 4));
    E(pio_encode_in(pio_osr, 31));
    E(pio_encode_out(pio_pins, 1));
    E(pio_encode_out(pio_x, 2));
    E(pio_encode_out(pio_y, 3));
    E(pio_encode_out(pio_null, 32));
    E(pio_encode_out(pio_pindirs, 4));
    E(pio_encode_out(pio_pc, 5));
    E(pio_encode_out(pio_isr, 6));
    E(pio_encode_out(pio_exec, 16));
    E(pio_encode_jmp(31));

    /* ---- chk_misc ---- */
    PROG("chk_misc");
    E(pio_encode_push(false, true));      /* push */
    E(pio_encode_push(true, true));       /* push iffull */
    E(pio_encode_push(false, false));     /* push noblock */
    E(pio_encode_push(true, false));      /* push iffull noblock */
    E(pio_encode_push(false, true));      /* push block */
    E(pio_encode_pull(false, true));      /* pull */
    E(pio_encode_pull(true, true));       /* pull ifempty */
    E(pio_encode_pull(false, false));     /* pull noblock */
    E(pio_encode_pull(true, false));      /* pull ifempty noblock */
    E(pio_encode_pull(false, true));      /* pull block */
    E(pio_encode_mov(pio_pins, pio_x));
    E(pio_encode_mov(pio_x, pio_x));
    E(pio_encode_mov(pio_y, pio_x));
    E(pio_encode_mov(pio_exec, pio_x));
    E(pio_encode_mov(pio_pc, pio_x));
    E(pio_encode_mov(pio_isr, pio_x));
    E(pio_encode_mov(pio_osr, pio_x));
    E(pio_encode_irq_set(false, 0));      /* irq 0 */
    E(pio_encode_irq_set(false, 1));      /* irq set 1 */
    E(pio_encode_irq_set(false, 2));      /* irq nowait 2 */
    E(pio_encode_irq_wait(false, 3));     /* irq wait 3 */
    E(pio_encode_irq_clear(false, 4));    /* irq clear 4 */
    E(pio_encode_irq_set(true, 5));       /* irq 5 rel */
    E(pio_encode_irq_wait(true, 6));      /* irq wait 6 rel */
    E(pio_encode_irq_clear(true, 7));     /* irq clear 7 rel */
    E(pio_encode_irq_set(true, 0));       /* irq nowait 0 rel */
    E(pio_encode_set(pio_pins, 0));
    E(pio_encode_set(pio_x, 31));
    E(pio_encode_set(pio_y, 5));
    E(pio_encode_set(pio_pindirs, 7));
    E(pio_encode_nop());

    /* ---- chk_mov ---- */
    PROG("chk_mov");
    E(pio_encode_mov(pio_x, pio_pins));
    E(pio_encode_mov(pio_x, pio_x));
    E(pio_encode_mov(pio_x, pio_y));
    E(pio_encode_mov(pio_x, pio_null));
    E(pio_encode_mov(pio_x, pio_status));
    E(pio_encode_mov(pio_x, pio_isr));
    E(pio_encode_mov(pio_x, pio_osr));
    E(pio_encode_mov_not(pio_y, pio_pins));
    E(pio_encode_mov_not(pio_y, pio_x));
    E(pio_encode_mov_not(pio_y, pio_y));
    E(pio_encode_mov_not(pio_y, pio_null));
    E(pio_encode_mov_not(pio_y, pio_status));
    E(pio_encode_mov_not(pio_y, pio_isr));
    E(pio_encode_mov_not(pio_y, pio_osr));
    E(pio_encode_mov_not(pio_y, pio_x));            /* "~x" spelling */
    E(pio_encode_mov_reverse(pio_pins, pio_pins));
    E(pio_encode_mov_reverse(pio_pins, pio_x));
    E(pio_encode_mov_reverse(pio_pins, pio_y));
    E(pio_encode_mov_reverse(pio_pins, pio_null));
    E(pio_encode_mov_reverse(pio_pins, pio_status));
    E(pio_encode_mov_reverse(pio_pins, pio_isr));
    E(pio_encode_mov_reverse(pio_pins, pio_osr));
    E(pio_encode_mov_reverse(pio_isr, pio_osr));
    /* SDK quirk: only pio_encode_mov() converts pio_exec -> pio_exec_mov; mov_not/
     * mov_reverse do not, so pass the mov-specific constant explicitly. */
    E(pio_encode_mov_not(pio_exec_mov, pio_y));
    E(pio_encode_mov_not(pio_osr, pio_status));
    E(pio_encode_mov_not(pio_pc, pio_null));
    E(pio_encode_mov_not(pio_x, pio_x));
    E(pio_encode_mov_reverse(pio_y, pio_y));

    /* ---- chk_side2: .side_set 2 ---- */
    PROG("chk_side2");
    E(pio_encode_jmp(0) | S(2, 0));
    E(pio_encode_nop() | S(2, 1) | D(7));
    E(pio_encode_set(pio_pins, 1) | S(2, 2) | D(3));
    E(pio_encode_out(pio_x, 1) | S(2, 3) | D(1));
    E(pio_encode_wait_pin(true, 0) | S(2, 1) | D(5));
    E(pio_encode_irq_set(false, 0) | S(2, 3) | D(2));
    E(pio_encode_mov_not(pio_x, pio_y) | S(2, 2) | D(6));
    E(pio_encode_push(false, true) | S(2, 1) | D(4));
    E(pio_encode_pull(false, false) | S(2, 0) | D(7));
    E(pio_encode_in(pio_pins, 2) | S(2, 3));
    E(pio_encode_jmp_not_x(3) | D(3) | S(2, 2));
    E(pio_encode_jmp_x_dec(1) | D(2) | S(2, 1));
    E(pio_encode_wait_irq(false, true, 2) | S(2, 0) | D(1));
    E(pio_encode_irq_wait(true, 1) | S(2, 2));
    E(pio_encode_irq_clear(false, 3) | S(2, 3) | D(5));
    E(pio_encode_mov_reverse(pio_y, pio_x) | S(2, 1) | D(7));
    E(pio_encode_out(pio_exec, 5) | S(2, 2) | D(0));
    E(pio_encode_set(pio_pindirs, 3) | S(2, 3) | D(2));

    /* ---- chk_side3opt: .side_set 3 opt ---- */
    PROG("chk_side3opt");
    E(pio_encode_nop() | SO(3, 7) | D(1));
    E(pio_encode_nop() | D(1));
    E(pio_encode_nop() | SO(3, 0));
    E(pio_encode_nop() | SO(3, 0) | D(1));
    E(pio_encode_nop());
    E(pio_encode_set(pio_x, 1) | D(1) | SO(3, 5));
    E(pio_encode_set(pio_y, 2) | SO(3, 1) | D(1));
    E(pio_encode_jmp(1) | SO(3, 4));
    E(pio_encode_jmp_not_y(0) | D(1));
    E(pio_encode_out(pio_pins, 8) | SO(3, 6) | D(0));
    E(pio_encode_in(pio_x, 1) | D(1));
    E(pio_encode_mov_not(pio_x, pio_x) | SO(3, 2) | D(1));
    E(pio_encode_wait_gpio(true, 7) | SO(3, 3) | D(1));
    E(pio_encode_pull(false, true) | SO(3, 7));
    E(pio_encode_push(true, true) | D(1));
    E(pio_encode_irq_wait(false, 2) | SO(3, 1));

    /* ---- chk_side5: .side_set 5 ---- */
    PROG("chk_side5");
    E(pio_encode_nop() | S(5, 31));
    E(pio_encode_set(pio_pins, 5) | S(5, 17));
    E(pio_encode_jmp(0) | S(5, 0));
    E(pio_encode_out(pio_null, 1) | S(5, 8));
    E(pio_encode_mov_reverse(pio_y, pio_isr) | S(5, 21));

    /* ---- chk_side4opt: .side_set 4 opt ---- */
    PROG("chk_side4opt");
    E(pio_encode_nop() | SO(4, 15));
    E(pio_encode_nop());
    E(pio_encode_nop() | SO(4, 0));
    E(pio_encode_set(pio_x, 9) | SO(4, 10));
    E(pio_encode_jmp(0));

    /* ---- chk_side1: .side_set 1 ---- */
    PROG("chk_side1");
    E(pio_encode_nop() | S(1, 1) | D(15));
    E(pio_encode_nop() | S(1, 0) | D(15));
    E(pio_encode_jmp(0) | S(1, 1) | D(9));
    E(pio_encode_set(pio_pins, 1) | S(1, 0));

    /* ---- chk_expr: .side_set 1 opt pindirs, defines/labels ---- */
    PROG("chk_expr");
    E(pio_encode_set(pio_x, 4));                                  /* LOCAL = 1<<2 */
    E(pio_encode_set(pio_y, 7));                                  /* (LOCAL | 3) */
    E(pio_encode_set(pio_pins, 3) | D(3));                        /* DLY [DLY] */
    E(pio_encode_jmp_x_dec(0) | SO(1, 1));                        /* top = 0 */
    E(pio_encode_set(pio_x, 0));                                  /* FLAG-10 */
    E(pio_encode_nop() | D(4) | SO(1, 1));                        /* [DLY+1] side (LOCAL-3) */
    E(pio_encode_mov_reverse(pio_x, pio_x));
    E(pio_encode_jmp_not_x(7));                                   /* mid = 7 */
    E(pio_encode_jmp(10));                                        /* end = 10 */
    E(pio_encode_jmp(7) | D(7));
    E(pio_encode_set(pio_x, 0x1f));
    E(pio_encode_set(pio_y, 5));

    fprintf(stderr, "pio_encode_check: %d reference encodings printed\n", g_count);
    return 0;
}
