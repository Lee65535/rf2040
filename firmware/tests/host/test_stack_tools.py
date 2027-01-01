#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Host tests of tools/stack_depth.py and tools/check_pio_budget.py on small synthetic Cortex-M0+ ELFs
(docs/m3-design.md §12.3 "Stacks" / "test_pio_sim", O-10; M3-S7b, §15.16 D-S7b.4 / D-S7b.5).

usage: test_stack_tools.py <firmware dir> <out dir>

The ELFs are built here with arm-none-eabi-gcc (-nostdlib, text at 0x10000000): hand-written Thumb
assembly with known frames (exact expected depths) and GCC -O2 / -Os C (real prologues, a large frame
through `ldr rX, =-N; add sp, rX`). Each positive case checks the exact numbers the tool prints; each
negative control must FAIL (exit 1) with its named reason:
  stack_depth  unknown indirect edge, uncovered function pointer, recursion, unbounded SP writes
               (mov sp / add sp of a non-constant), over the limit (by 1 byte), missing root, declared edge to
               a missing function, a weakref whose holder never calls it, a missing `extern`;
               review cases (test_review): an interior pointer into an object holding a callback, `-`
               declared on a function with two indirect sites, a stored-lr / table_tail_call pop {pc} jump
               without an edge, `mov sp` of a modified / clobbered / one-path-only SP copy, `add sp, rX`
               after a join with two values; known depths for a two-level @obj table, a fall-through into a
               GLOBAL label, code reached only past an unresolved switch, a long call through a constant,
               a guarded switch whose table is followed by the function's own address (§15.20);
  pio_budget   program on the wrong PIO, a PIO over its budget, an unknown program, an unresolved PIO (also
               through a join with PIO0 / PIO1 on its two paths), a contract program missing from an app
               image, a program linked but never loaded.
Exit status 0 when every check passes. SKIP (exit 0, a SKIP line) without arm-none-eabi-gcc.
"""
import os
import re
import shutil
import subprocess
import sys

CC = os.environ.get('ARM_CC', 'arm-none-eabi-gcc')
CFLAGS = ['-mcpu=cortex-m0plus', '-mthumb', '-nostdlib', '-nostartfiles', '-Wl,-Ttext=0x10000000',
          '-Wl,-e,0x10000000', '-Wl,--no-warn-rwx-segments']

checks = fails = 0


def check(cond, msg):
    global checks, fails
    checks += 1
    if not cond:
        fails += 1
        print('  FAIL: ' + msg)


def build(out, name, src, lang, extra=()):
    path = os.path.join(out, name + ('.S' if lang == 'asm' else '.c'))
    with open(path, 'w') as f:
        f.write(src)
    elf = os.path.join(out, name + '.elf')
    cmd = [CC] + CFLAGS + list(extra) + ['-o', elf, path]
    p = subprocess.run(cmd, capture_output=True, text=True)
    if p.returncode != 0 or p.stderr.strip():
        print(' '.join(cmd))
        print(p.stderr)
        raise SystemExit('test_stack_tools: build of %s failed (or warned)' % name)
    return elf


def run(tool, args):
    p = subprocess.run([sys.executable, tool] + args, capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr


def cfg(out, name, text):
    path = os.path.join(out, name + '.cfg')
    with open(path, 'w') as f:
        f.write(text)
    return path


ASM_HDR = r'''
    .syntax unified
    .cpu cortex-m0plus
    .thumb
    .text
    .macro FN name
    .global \name
    .type \name, %function
    .thumb_func
\name:
    .endm
'''

# Frames (bytes below the entry SP) are written next to each function; main's worst path is
# main(+4) > sw(+4) > big(+1032) > leaf(24) = 1064.
ASM_OK = ASM_HDR + r'''
FN entry
    b main
    .size entry, .-entry

FN leaf                 @ push 8 + sub 16 = 24
    push {r4, lr}
    sub sp, #16
    add sp, #16
    pop {r4, pc}
    .size leaf, .-leaf

FN mid                  @ push 20 + sub 8 = 28; bl leaf at 28 -> 52
    push {r4, r5, r6, r7, lr}
    sub sp, #8
    bl leaf
    add sp, #8
    pop {r4, r5, r6, r7, pc}
    .size mid, .-mid

FN big                  @ GCC's large-frame prologue: push 8 + add sp, r3 (-1024) = 1032; bl leaf -> 1056
    push {r4, lr}
    ldr r3, =-1024
    add sp, r3
    bl leaf
    ldr r3, =1024
    add sp, r3
    pop {r4, pc}
    .ltorg
    .size big, .-big

FN fp_copy              @ push 8, mov r7, sp, sub 64 -> 72; bl leaf -> 96; mov sp, r7 restores 8
    push {r7, lr}
    mov r7, sp
    sub sp, #64
    bl leaf
    mov sp, r7
    pop {r7, pc}
    .size fp_copy, .-fp_copy

FN ind                  @ push 8; blx r3 (declared: @obj:ops = cb_a 40, cb_b 12) -> 48
    push {r4, lr}
    ldr r3, =ops
    ldr r3, [r3]
    blx r3
    pop {r4, pc}
    .ltorg
    .size ind, .-ind

FN cb_a                 @ 40
    sub sp, #40
    add sp, #40
    bx lr
    .size cb_a, .-cb_a

FN cb_b                 @ 12
    push {r0, r1, r2}
    pop {r0, r1, r2}
    bx lr
    .size cb_b, .-cb_b

FN sw                   @ push 4; jump table: case 0 -> bl leaf (28), case 1 -> bl big (1060), case 2 -> return
    push {lr}
    ldr r3, =sw_table
    lsls r0, r0, #2
    ldr r3, [r3, r0]
    mov pc, r3
.Lc0:
    bl leaf
    pop {pc}
.Lc1:
    bl big
    pop {pc}
.Lc2:
    pop {pc}
    .ltorg
    .size sw, .-sw

FN tailer               @ a tail call (b out of the function): 0 + leaf 24 = 24
    b leaf
    .size tailer, .-tailer

FN weak_user            @ NULL test of a weak callback, then a direct call: push 8 + cb_w 16 = 24
    push {r4, lr}
    ldr r3, =cb_w
    cmp r3, #0
    beq 1f
    bl cb_w
1:  pop {r4, pc}
    .ltorg
    .size weak_user, .-weak_user

FN cb_w                 @ 16
    sub sp, #16
    add sp, #16
    bx lr
    .size cb_w, .-cb_w

FN rec                  @ rec <-> rec2 with `recursion rec 2`: 4 + 4 + 4 + 4 = 16
    push {lr}
    bl rec2
    pop {pc}
    .size rec, .-rec

FN rec2
    push {lr}
    bl rec
    pop {pc}
    .size rec2, .-rec2

FN romcall              @ push 8; blx r3 -> ~rom 100 -> 108
    push {r4, lr}
    ldr r3, [r0]
    blx r3
    pop {r4, pc}
    .size romcall, .-romcall

FN main                 @ push 4 + max(mid 52, big 1056, fp_copy 96, ind 48, sw 1060, tailer 24, weak_user 24,
    push {lr}           @   rec 16, romcall 108) = 1064
    bl mid
    bl big
    bl fp_copy
    bl ind
    bl sw
    bl tailer
    bl weak_user
    bl rec
    bl romcall
    pop {pc}
    .size main, .-main

FN isr_hi               @ 100
    sub sp, #100
    add sp, #100
    bx lr
    .size isr_hi, .-isr_hi

FN isr_lo               @ push 8 + leaf 24 = 32
    push {r4, lr}
    bl leaf
    pop {r4, pc}
    .size isr_lo, .-isr_lo

FN isr_lo2              @ 16 (same priority as isr_lo: no nesting between them)
    sub sp, #16
    add sp, #16
    bx lr
    .size isr_lo2, .-isr_lo2

    .section .rodata
    .align 2
    .global ops
    .type ops, %object
ops:
    .word cb_a
    .word cb_b
    .size ops, .-ops
    .align 2
sw_table:
    .word .Lc0 + 1
    .word .Lc1 + 1
    .word .Lc2 + 1
'''

CFG_OK = '''
limit 0 24
limit 1 1268            # = 1064 + (36 + 32) + (36 + 100): exactly at the limit
thread 0 leaf
thread 1 main
isr 1 0x80 isr_lo
isr 1 0x80 isr_lo2
isr 1 0x40 isr_hi
extern rom 100
edge ind -> @obj:ops    # ops[] callbacks
edge romcall -> ~rom
weakref cb_w            # weak_user tests it for NULL, then calls it by bl
recursion rec 2
nocall entry            # reset entry, not called
'''

# negative controls: (name, extra asm appended to the OK image or None, config text, reason regex)
ASM_BAD = {
    'unknown_edge': None,
    'ptr': r'''
FN taker                @ passes cb_c's address on (a callback registration): nothing declares a call of it
    push {r4, lr}
    ldr r0, =cb_c
    bl leaf
    pop {r4, pc}
    .ltorg
    .size taker, .-taker
FN cb_c
    bx lr
    .size cb_c, .-cb_c
''',
    'recursion': None,
    'movsp': r'''
FN badsp
    push {r4, lr}
    mov sp, r0
    pop {r4, pc}
    .size badsp, .-badsp
''',
    'addsp': r'''
FN badadd
    push {r4, lr}
    ldr r3, [r0]
    add sp, r3
    pop {r4, pc}
    .size badadd, .-badadd
''',
}


def asm_with(extra_fn, root):
    """The OK image plus extra functions called from a new thread root `root2` (core 0)."""
    return ASM_OK + '\n    .text\nFN root2\n    push {lr}\n    bl %s\n    pop {pc}\n    .size root2, .-root2\n%s\n' % (
        root, extra_fn)


def test_stack_depth(fw, out):
    tool = os.path.join(fw, 'tools', 'stack_depth.py')
    elf = build(out, 'sd_ok', ASM_OK, 'asm')
    rc, txt = run(tool, [elf, '--config', cfg(out, 'sd_ok', CFG_OK), '-v'])
    check(rc == 0, 'stack_depth OK image: exit %d\n%s' % (rc, txt))
    check(re.search(r'core1 thread main\s+1064 B', txt) is not None, 'main 1064 B:\n' + txt)
    check('core1 worst 1268 B = thread main 1064 + [0x80 isr_lo 68] + [0x40 isr_hi 136] <= 1268? OK' in txt,
          'core1 nesting 1268 B:\n' + txt)
    check('core0 worst 24 B = thread leaf 24 <= 24? OK' in txt, 'core0 leaf 24 B:\n' + txt)
    check(re.search(r'main\(\+4\) > sw\(\+4\) > big\(\+1032\) > leaf\(\+24\)', txt) is not None,
          'worst chain main > sw > big > leaf:\n' + txt)
    check('code reached by no path (walked at the largest offset): none' in txt,
          'every instruction reached (the jump table followed):\n' + txt)
    for fn, want in (('leaf', 24), ('mid', 52), ('big', 1056), ('fp_copy', 96), ('ind', 48), ('sw', 1060),
                     ('tailer', 24), ('weak_user', 24), ('rec', 16), ('romcall', 108)):
        c = CFG_OK.replace('thread 0 leaf', 'thread 0 ' + fn).replace('limit 0 24', 'limit 0 %d' % want)
        rc, t = run(tool, [elf, '--config', cfg(out, 'sd_fn_' + fn, c)])
        check(rc == 0 and ('core0 worst %d B = thread %s %d ' % (want, fn, want)) in t,
              '%s: want %d B, exit %d:\n%s' % (fn, want, rc, t))

    # negative controls on the OK image (config changes)
    neg_cfg = [
        ('over_limit', CFG_OK.replace('limit 1 1268', 'limit 1 1267'), r'core1: worst case 1268 B > limit 1267 B'),
        ('over_limit0', CFG_OK.replace('limit 0 24', 'limit 0 23'), r'core0: worst case 24 B > limit 23 B'),
        ('unknown_edge', CFG_OK.replace('edge ind -> @obj:ops', ''),
         r'unknown edge: ind at 0x[0-9a-f]+ \(indirect call\).*pointers near it: cb_a cb_b'),
        ('missing_extern', CFG_OK.replace('extern rom 100', ''), r'edge romcall -> ~rom: no `extern rom'),
        ('no_recursion_bound', CFG_OK.replace('recursion rec 2', ''), r'recursion: rec -> rec2 -> rec'),
        ('missing_root', CFG_OK + 'thread 1 nosuch\n', r'thread root nosuch: not in this ELF'),
        ('missing_target', CFG_OK + 'edge romcall -> nosuch\n', r'edge romcall -> nosuch: no such function'),
        ('no_weakref', CFG_OK.replace('weakref cb_w', ''), r'function pointer not covered: cb_w \(taken in weak_user\)'),
        ('isr_missing', CFG_OK + 'isr 1 0x40 nosuch_isr\n', r'ISR root nosuch_isr: not in this ELF'),
    ]
    for name, c, why in neg_cfg:
        rc, t = run(tool, [elf, '--config', cfg(out, 'sd_neg_' + name, c)])
        check(rc == 1 and re.search(why, t) is not None, 'negative %s: want exit 1 and /%s/, got %d:\n%s'
              % (name, why, rc, t))
    # optional roots: a '?' root that is absent is a note, not a failure
    rc, t = run(tool, [elf, '--config', cfg(out, 'sd_opt', CFG_OK + 'isr 1 0x40 ?nosuch_isr\n')])
    check(rc == 0 and 'note: ISR root ?nosuch_isr: not in this ELF' in t, 'optional root:\n' + t)

    # negative controls that need extra code
    base = CFG_OK.replace('thread 0 leaf', 'thread 0 root2').replace('limit 0 24', 'limit 0 4096')
    for name, root, why in (('ptr', 'taker', r'function pointer not covered: cb_c \(taken in taker\)'),
                            ('movsp', 'badsp', r'mov sp, r0 at 0x[0-9a-f]+: not a copy of sp'),
                            ('addsp', 'badadd', r'add sp, r3 at 0x[0-9a-f]+: the register is not a constant')):
        e = build(out, 'sd_' + name, asm_with(ASM_BAD[name], root), 'asm')
        rc, t = run(tool, [e, '--config', cfg(out, 'sd_' + name, base)])
        check(rc == 1 and re.search(why, t) is not None, 'negative %s: want exit 1 and /%s/, got %d:\n%s'
              % (name, why, rc, t))
    # weakref whose holder never calls it directly: FAIL
    e = build(out, 'sd_ptr2', asm_with(ASM_BAD['ptr'], 'taker'), 'asm')
    rc, t = run(tool, [e, '--config', cfg(out, 'sd_weakbad', base + 'weakref cb_c\n')])
    check(rc == 1 and re.search(r'weakref cb_c: its address is held by taker, which never calls it', t),
          'weakref without a direct call: exit %d\n%s' % (rc, t))
    # ... and covered by an edge instead: OK
    rc, t = run(tool, [e, '--config', cfg(out, 'sd_ptr_ok', base + 'nocall cb_c  # registered, never called here\n')])
    check(rc == 0, 'pointer covered by nocall: exit %d\n%s' % (rc, t))

    # --prune-terminal (informational): a path into a `terminal` halt (panic, also through a linker-style
    # veneer name) is left out; without the flag it counts
    term = ASM_HDR + r'''
FN entry
    b t_root
    .size entry, .-entry
FN t_root               @ push 4 + max(panic 200, __panic_veneer > panic 200, small 8) = 204; pruned: 12
    push {lr}
    bl small
    bl panic
    bl __panic_veneer
    pop {pc}
    .size t_root, .-t_root
FN small
    sub sp, #8
    add sp, #8
    bx lr
    .size small, .-small
FN __panic_veneer
    b panic
    .size __panic_veneer, .-__panic_veneer
FN panic
    sub sp, #200
1:  b 1b
    .size panic, .-panic
'''
    e = build(out, 'sd_term', term, 'asm')
    c = cfg(out, 'sd_term', 'limit 0 4096\nthread 0 t_root\nterminal panic\nnocall entry\n')
    rc, t = run(tool, [e, '--config', c])
    check(rc == 0 and 'core0 worst 204 B' in t, 'terminal counted by default: exit %d\n%s' % (rc, t))
    rc, t = run(tool, [e, '--config', c, '--prune-terminal'])
    check(rc == 0 and 'core0 worst 12 B' in t, '--prune-terminal: exit %d\n%s' % (rc, t))

    # GCC prologues (C, -O2 and -Os): a 2000-byte local array (ldr rX, =-N; add sp, rX) and a 400-byte one
    # (sub sp, #N); depth = frame + saved registers, so within [array, array + 48]
    csrc = r'''
__attribute__((noinline)) void sink(volatile char *p) { p[0] = 1; }
__attribute__((noinline)) int big_frame(int i) { volatile char b[2000]; sink(b); return b[i & 1023]; }
__attribute__((noinline)) int mid_frame(int i) { volatile char b[400]; sink(b); return b[i & 255]; }
int main(void) { return big_frame(3) + mid_frame(5); }
'''
    for opt in ('-O2', '-Os'):
        e = build(out, 'sd_c' + opt[1:], csrc, 'c', [opt, '-ffreestanding'])
        for fn, lo in (('big_frame', 2000), ('mid_frame', 400)):
            c = 'limit 0 %d\nthread 0 %s\n' % (lo + 48, fn)
            rc, t = run(tool, [e, '--config', cfg(out, 'sd_c_' + fn + opt, c), '-v'])
            m = re.search(r'core0 thread %s\s+(\d+) B' % fn, t)
            d = int(m.group(1)) if m else -1
            check(rc == 0 and lo <= d <= lo + 48, 'GCC %s %s: depth %d not in [%d, %d] (exit %d)\n%s'
                  % (opt, fn, d, lo, lo + 48, rc, t))
        c = 'limit 0 4096\nthread 0 main\nnocall _start\n'
        rc, t = run(tool, [e, '--config', cfg(out, 'sd_c_main' + opt, c)])
        m = re.search(r'core0 thread main\s+(\d+) B', t)
        check(rc == 0 and m and 2000 <= int(m.group(1)) <= 2100, 'GCC %s main: %s' % (opt, t))


# Review cases (§15.16 "Review fixes"): soundness paths of stack_depth.py that the first suite left untested,
# each with a known number or a required FAIL. Frames next to each function.
ASM_REV = ASM_HDR + r'''
FN entry
    bx lr
    .size entry, .-entry

FN deep                 @ 200
    sub sp, #200
    add sp, #200
    bx lr
    .size deep, .-deep

FN small8               @ 8
    sub sp, #8
    add sp, #8
    bx lr
    .size small8, .-small8

FN two_level            @ push 8; blx r3, declared @obj:outer = {small8, &inner}, inner = {deep}: 8 + 200
    push {r4, lr}
    ldr r3, =outer
    ldr r3, [r3]
    blx r3
    pop {r4, pc}
    .ltorg
    .size two_level, .-two_level

FN ft                   @ push 8, then runs into the GLOBAL (STT_NOTYPE) label ft_tail: 8 + (bl deep at 0) 200
    push {r4, lr}
    movs r0, #1
    .global ft_tail
ft_tail:
    bl deep
    pop {r4}
    pop {r1}
    bx r1
    .size ft, .-ft

FN shim                 @ the SDK's *_shim_on_use_helper: a store over the saved lr makes pop {.., pc} a jump
    push {r0, r1, r2, lr}   @ (declared -> deep: 0 + 200; undeclared: an unknown edge)
    ldr r0, [r0]
    str r0, [sp, #12]
    pop {r0, r1, r2, pc}
    .size shim, .-shim

FN ttc                  @ the SDK's table_tail_call: push without lr, a stored target, pop {.., pc} (as shim)
    push {r3, r4}
    ldr r3, [r0]
    str r3, [sp, #4]
    pop {r3, pc}
    .size ttc, .-ttc

FN us                   @ a switch whose table is not found: its case code is walked at the largest offset (8):
    push {r4, lr}       @   8 + 200
    ldr r3, [r0]
    lsls r1, r1, #2
    ldr r3, [r3, r1]
    mov pc, r3
.Lus0:
    bl deep
    pop {r4, pc}
    .size us, .-us

FN swg                  @ a guarded switch (cmp #2; bhi) whose table is followed in .rodata by an object holding
    push {r4, lr}       @   swg's own address (be_post's table and rm_backend_t, §15.20): 3 cases, 8 + deep 200
    cmp r0, #2
    bhi .Lgdef
    ldr r3, =swg_table
    lsls r0, r0, #2
    ldr r3, [r3, r0]
    mov pc, r3
.Lg0:
    bl deep
.Lgdef:
    pop {r4, pc}
.Lg1:
    sub sp, #16
    add sp, #16
    pop {r4, pc}
    .ltorg
    .size swg, .-swg

FN sw_other             @ r1 is guarded, r0 is not. Index 1 really does loop through the push.
    push {r4, lr}
    cmp r1, #0
    bhi .Lother_done
    ldr r3, =other_table
    lsls r0, r0, #2
    ldr r3, [r3, r0]
    mov pc, r3
.Lother_done:
    pop {r4, pc}
    .ltorg
    .size sw_other, .-sw_other

FN lcall                @ a long call through a constant: a call (8 + 8), not an address-taken pointer
    push {r4, lr}
    ldr r3, =lc_target
    blx r3
    pop {r4, pc}
    .ltorg
    .size lcall, .-lcall

FN lc_target            @ 8
    sub sp, #8
    add sp, #8
    bx lr
    .size lc_target, .-lc_target

FN qinit                @ TinyUSB tud_rhport_init's &_usbd_qdef + 4: an interior pointer into an object that
    ldr r0, =qdef + 4   @   holds a function pointer (q_lock at offset 0)
    bx lr
    .ltorg
    .size qinit, .-qinit

FN q_lock               @ 16
    sub sp, #16
    add sp, #16
    bx lr
    .size q_lock, .-q_lock

FN two_null             @ two indirect sites: `edge two_null -> -` must not cover both
    push {r4, lr}
    ldr r3, [r0]
    blx r3
    ldr r3, [r0, #4]
    blx r3
    pop {r4, pc}
    .size two_null, .-two_null

FN one_null             @ one indirect site, declared `-` (a NULL hook): 8
    push {r4, lr}
    ldr r3, [r0]
    blx r3
    pop {r4, pc}
    .size one_null, .-one_null

FN sp_alloca            @ copy sp, modify the copy, write it back (alloca / VLA): an unbounded SP write
    push {r7, lr}
    mov r3, sp
    subs r3, r3, r0
    mov sp, r3
    bl small8
    pop {r7, pc}
    .size sp_alloca, .-sp_alloca

FN sp_clobber           @ the copy is in r3, which a call clobbers: mov sp, r3 is not a copy of sp any more
    push {r4, lr}
    mov r3, sp
    bl small8
    mov sp, r3
    pop {r4, pc}
    .size sp_clobber, .-sp_clobber

FN sp_path              @ r4 is a copy of sp on one path only: mov sp, r4 on the other path is unbounded
    push {r4, lr}
    cmp r0, #0
    beq 1f
    mov r4, sp
1:  sub sp, #8
    mov sp, r4
    pop {r4, pc}
    .size sp_path, .-sp_path

FN sp_join              @ add sp, r3 after a join: r3 is -16 on one path, -32 on the other: not a constant
    push {r4, lr}
    ldr r3, =-16
    cmp r0, #0
    beq 1f
    ldr r3, =-32
1:  add sp, r3
    ldr r3, =32
    add sp, r3
    pop {r4, pc}
    .ltorg
    .size sp_join, .-sp_join

FN sp_join_same         @ the same join with -16 on both paths: a constant (push 8 + 16 = 24)
    push {r4, lr}
    ldr r3, =-16
    cmp r0, #0
    beq 1f
    ldr r3, =-16
1:  add sp, r3
    ldr r3, =16
    add sp, r3
    pop {r4, pc}
    .ltorg
    .size sp_join_same, .-sp_join_same

    .section .rodata
    .align 2
    .global inner
    .type inner, %object
inner:
    .word deep
    .size inner, .-inner
    .global outer
    .type outer, %object
outer:
    .word small8
    .word inner
    .size outer, .-outer
    .global qdef
    .type qdef, %object
qdef:
    .word q_lock
    .word 0
    .size qdef, .-qdef
    .align 2
swg_table:
    .word .Lg0 + 1
    .word .Lgdef + 1
    .word .Lg1 + 1
    .global swg_ops
    .type swg_ops, %object
swg_ops:
    .word swg + 1
    .size swg_ops, .-swg_ops
other_table:
    .word .Lother_done + 1
    .word sw_other
'''


def test_review(fw, out):
    tool = os.path.join(fw, 'tools', 'stack_depth.py')
    elf = build(out, 'sd_rev', ASM_REV, 'asm')

    def one(name, root, extra, want=None, why=None):
        c = 'limit 0 4096\nthread 0 %s\n%s\n' % (root, extra)
        rc, t = run(tool, [elf, '--config', cfg(out, 'sd_rev_' + name, c), '-v'])
        if why is None:
            m = re.search(r'core0 thread %s\s+(\d+) B' % root, t)
            check(rc == 0 and m is not None and int(m.group(1)) == want,
                  'review %s: want %d B and exit 0, got exit %d:\n%s' % (name, want, rc, t))
        else:
            check(rc == 1 and re.search(why, t) is not None,
                  'review %s: want exit 1 and /%s/, got %d:\n%s' % (name, why, rc, t))
        return t

    one('two_level', 'two_level', 'edge two_level -> @obj:outer', 208)
    one('fallthrough', 'ft', '', 208)
    one('shim', 'shim', 'edge shim -> deep', 200)
    one('shim_undeclared', 'shim', '', why=r'unknown edge: shim at 0x[0-9a-f]+ \(indirect jump\)')
    one('ttc', 'ttc', 'edge ttc -> deep', 200)
    one('ttc_undeclared', 'ttc', '', why=r'unknown edge: ttc at 0x[0-9a-f]+ \(indirect jump\)')
    t = one('unreached', 'us', '', 208)
    check('walked at the largest offset): us' in t, 'review unreached: us seeded:\n' + t)
    one('const_call', 'lcall', '', 16)
    one('switch_bound', 'swg', '', 208)    # §15.20: the cmp / bhi guard bounds the table to 3 entries
    one('switch_other', 'sw_other', '', why=r'sw_other: stack offset above .*loop that pushes')
    one('interior_ptr', 'qinit', '', why=r'function pointer not covered: q_lock \(taken in qinit\)')
    one('interior_ptr_ok', 'qinit', 'nocall q_lock  # lock hook', 0)
    one('null_two_sites', 'two_null', 'edge two_null -> -',
        why=r'edge two_null -> -: declares no target, but two_null has 2 indirect sites')
    one('null_one_site', 'one_null', 'edge one_null -> -', 8)
    one('sp_alloca', 'sp_alloca', '', why=r'sp_alloca: mov sp, r3 at 0x[0-9a-f]+: not a copy of sp')
    one('sp_clobber', 'sp_clobber', '', why=r'sp_clobber: mov sp, r3 at 0x[0-9a-f]+: not a copy of sp')
    one('sp_path', 'sp_path', '', why=r'sp_path: mov sp, r4 at 0x[0-9a-f]+: not a copy of sp')
    one('sp_join', 'sp_join', '', why=r'sp_join: add sp, r3 at 0x[0-9a-f]+: the register is not a constant')
    one('sp_join_same', 'sp_join_same', '', 24)


PIO_C = r'''
typedef struct { const unsigned short *ins; unsigned char length; signed char origin; unsigned char ver; } pio_program_t;
static const unsigned short words[32];
#define P(name, n) const pio_program_t name##_program = { words, n, -1, 0 };
%(programs)s
__attribute__((noinline)) int pio_can_add_program(void *pio, const pio_program_t *p) { return pio != 0 && p != 0; }
__attribute__((noinline)) int pio_add_program(void *pio, const pio_program_t *p) { return p->length + (pio != 0); }
#define PIO0 ((void *)0x50200000u)
#define PIO1 ((void *)0x50300000u)
%(extra)s
int main(void)
{
    int r = 0;
%(loads)s
    return r;
}
'''
PIO_CONTRACT = [('rf_rx_period', 8, 0), ('rf_rx_env', 17, 0), ('rf_status_pixel', 4, 0), ('rf_rx_pause', 15, 1), ('rf_tx_manchester', 10, 1),
                ('rf_ws2812', 4, 1), ('rf_tx_felica', 1, 1), ('rf_tx_chip', 1, 1)]


def pio_src(progs, extra='', loads=None):
    programs = '\n'.join('P(%s, %d)' % (n, ln) for n, ln, _ in progs)
    if loads is None:
        loads = '\n'.join('    if (pio_can_add_program(PIO%d, &%s_program)) r += pio_add_program(PIO%d, &%s_program);'
                          % (pio, n, pio, n) for n, ln, pio in progs)
    return PIO_C % dict(programs=programs, extra=extra, loads=loads)


def test_pio_budget(fw, out):
    tool = os.path.join(fw, 'tools', 'check_pio_budget.py')
    app = 'void rf_pers_start(void) {}\n'      # marks an RF2040_APP image (--require-all by default)
    e = build(out, 'pio_ok', pio_src(PIO_CONTRACT, app), 'c', ['-O2'])
    rc, t = run(tool, [e])
    check(rc == 0 and 'PIO0 29/32 instructions (budget 29): OK' in t and 'PIO1 31/32 instructions (budget 31): OK' in t,
          'contract image: exit %d\n%s' % (rc, t))
    neg = [
        ('wrong_pio', pio_src([(n, ln, 1 if n == 'rf_rx_env' else p) for n, ln, p in PIO_CONTRACT], app),
         r'program rf_rx_env is loaded on PIO1, the contract \(§1.3\) puts it on PIO0'),
        ('over', pio_src([(n, ln + (1 if n == 'rf_rx_env' else 0), p) for n, ln, p in PIO_CONTRACT], app),
         r'PIO0 holds 30 instructions, budget 29'),
        ('over32', pio_src([(n, ln + (2 if n == 'rf_tx_chip' else 0), p) for n, ln, p in PIO_CONTRACT], app),
         r'PIO1 holds 33 instructions, budget 31'),
        ('unknown', pio_src(PIO_CONTRACT + [('rf_foo', 1, 0)], app), r'program rf_foo \(1 instructions\) is not in'),
        ('missing', pio_src([x for x in PIO_CONTRACT if x[0] != 'rf_tx_chip'], app),
         r'contract program rf_tx_chip is not in this image'),
        ('unloaded', pio_src(PIO_CONTRACT, app + 'const void *keep(void) { return &rf_ws2812_program; }\n',
                             '\n'.join('    r += pio_add_program(PIO%d, &%s_program);' % (p, n)
                                       for n, ln, p in PIO_CONTRACT if n != 'rf_ws2812') + '\n    r += (int)keep();'),
         r'program rf_ws2812 is linked but never loaded'),
        ('unresolved', pio_src(PIO_CONTRACT, app + '__attribute__((noinline)) int load_on(void *pio) '
                               '{ return pio_add_program(pio, &rf_tx_chip_program); }\n') .replace(
             'return r;', 'r += load_on((void *)(unsigned)r); return r;'),
         r'load_on at 0x[0-9a-f]+: pio_add_program on an unresolved PIO'),
    ]
    # GCC's far-branch idiom between pio_can_add_program and pio_add_program ("bne 1f; b fail; 1:"): the
    # program register is a callee-saved one loaded before both calls, and the function also loads a PIO1
    # program, so the literal-pool fallback would put rf_rx_pause on PIO0 (the real rf_capture_init shape)
    far = app + r'''
__asm__(
"   .text\n   .global far_loader\n   .type far_loader, %function\n   .thumb_func\nfar_loader:\n"
"   push {r4, lr}\n   ldr r4, =rf_rx_pause_program\n   ldr r0, =0x50300000\n   movs r1, r4\n"
"   bl pio_add_program\n   ldr r4, =rf_rx_env_program\n   ldr r0, =0x50200000\n   movs r1, r4\n"
"   bl pio_can_add_program\n   cmp r0, #0\n   bne 1f\n   b 2f\n1: movs r1, r4\n   ldr r0, =0x50200000\n"
"   bl pio_add_program\n2: pop {r4, pc}\n   .ltorg\n   .size far_loader, .-far_loader\n");
int far_loader(void);
'''
    loads = '\n'.join('    r += pio_add_program(PIO%d, &%s_program);' % (p, n) for n, ln, p in PIO_CONTRACT
                      if n not in ('rf_rx_pause', 'rf_rx_env')) + '\n    r += far_loader();'
    e = build(out, 'pio_far', pio_src(PIO_CONTRACT, far, loads), 'c', ['-O2'])
    rc, t = run(tool, [e, '-v'])
    check(rc == 0 and re.search(r'far_loader at 0x[0-9a-f]+: pio_add_program\(pio0, rf_rx_env\)$', t, re.M),
          'far-branch idiom: exit %d\n%s' % (rc, t))
    # a join between the PIO constant and the call (review): r0 is PIO1 on one path, PIO0 on the other, so the
    # load site's PIO is unresolved (FAIL); with PIO0 on both paths it resolves
    def join_src(other):
        jl = app + r'''
__asm__(
"   .text\n   .global join_loader\n   .type join_loader, %%function\n   .thumb_func\njoin_loader:\n"
"   push {r4, lr}\n   ldr r1, =rf_rx_env_program\n   ldr r0, =%s\n   cmp r2, #0\n   beq 1f\n"
"   ldr r0, =0x50200000\n1: bl pio_add_program\n   pop {r4, pc}\n   .ltorg\n   .size join_loader, .-join_loader\n");
int join_loader(void);
''' % other
        ld = '\n'.join('    r += pio_add_program(PIO%d, &%s_program);' % (p, n) for n, ln, p in PIO_CONTRACT
                       if n != 'rf_rx_env') + '\n    r += join_loader();'
        return pio_src(PIO_CONTRACT, jl, ld)
    e = build(out, 'pio_join_same', join_src('0x50200000'), 'c', ['-O2'])
    rc, t = run(tool, [e, '-v'])
    check(rc == 0 and re.search(r'join_loader at 0x[0-9a-f]+: pio_add_program\(pio0, rf_rx_env\)$', t, re.M),
          'join with the same PIO on both paths: exit %d\n%s' % (rc, t))
    neg.append(('join', join_src('0x50300000'), r'join_loader at 0x[0-9a-f]+: pio_add_program on an unresolved PIO'))
    for name, src, why in neg:
        e = build(out, 'pio_' + name, src, 'c', ['-O2'])
        rc, t = run(tool, [e])
        check(rc == 1 and re.search(why, t) is not None, 'pio negative %s: want exit 1 and /%s/, got %d:\n%s'
              % (name, why, rc, t))
    # a demo image (no rf_pers_start): a subset of the programs passes
    e = build(out, 'pio_demo', pio_src([x for x in PIO_CONTRACT if x[0] in ('rf_rx_period', 'rf_rx_env', 'rf_ws2812')]),
              'c', ['-O2'])
    rc, t = run(tool, [e])
    check(rc == 0 and 'PIO1 4/32' in t, 'demo subset: exit %d\n%s' % (rc, t))


def main(argv):
    if len(argv) != 3:
        sys.exit(__doc__)
    fw, out = argv[1], argv[2]
    if shutil.which(CC) is None:
        print('SKIP test_stack_tools (%s not found)' % CC)
        return 0
    os.makedirs(out, exist_ok=True)
    test_stack_depth(fw, out)
    test_review(fw, out)
    test_pio_budget(fw, out)
    print('test_stack_tools: %d checks, %d failures' % (checks, fails))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
