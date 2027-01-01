#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_core1_calls.py - core1 call-graph gate (docs/m3-design.md §12.3, §3.4; M3-S1b).

usage: check_core1_calls.py <elf> [--objdump PATH] [--root SYM]... [--isr-root SYM]...
                            [--optional SYM]... [--forbid SYM]... [-v]

Walks the call graph of the linked ELF from the core1 roots and fails when core1 can reach:
  * a default-pool time API (its alarm IRQ belongs to core0, the engines' core): sleep_*,
    add_alarm_*, add_repeating_timer_*, cancel_alarm, alarm_pool_get_default,
    best_effort_wfe_or_timeout;
  * an RF API (core0 owns the RF hardware, §1.2): the engine / tag HAL / reader / carrier / modulate /
    metronome / DAC / threshold / capture / arena entry points, the personality runtime's
    start / run / stop / resume / export, the dispatcher, every *_tag_engine_* and *_reader_rf* function;
    M3-S4: the PN532 backend (rf_pn532_be*), the 14A PCD and its reader binding (iso14a_pcd_*,
    iso14a_reader_*), the PN532 R-command executor (pn532_exec*, pn532_job_*) and the core0-only slice
    hooks (rf_hook_pn532_be / mf1_exec / sniff_* / slot_read / file_read / flash_op);
  * an SDK alarm pool (alarm_pool_create*, alarm_pool_add_*): its IRQ entry alarm_pool_irq_handler runs
    from flash, contrary to §2.4 (the core1 tick has its own SRAM handler; S1 review fix);
  * a flash write (M3-S2, §4.1: core0 owns flash, only the dispatcher's flash lane writes):
    flash_range_erase / flash_range_program, flash_safe_execute, the rf_flash.c writers
    (rf_flash_write*, rf_flash_program, rf_flash_log_append, rf_flash_lane, rf_flash_op_cb), the settings
    save, the slot program, the pure layer's writers (rf_fl_log_append / log_boot / jflush_* / jrnl_boot /
    slot_program / store_boot) and the store backend's rf_store_boot / rf_vol_flush_sector / rf_vol_format
    (reads such as rf_settings_load_dev over a read-only device, rf_slot_load, rf_vol_valid stay allowed);
  * (M3-S8, docs/m3-design.md §15.21) every --forbid SYM: build.sh passes the app's SRAM moves (the
    `moved` functions of tools/codegen_roots.txt: core0's RF / decode code, RF_APP_RAMFUNC), so a core1
    path into them fails even where their names match no pattern above; a --forbid SYM missing from the
    ELF fails too (a stale list would protect nothing);
and, from the ISR roots only, printf / puts / putchar / stdio_* (core1 ISRs never print, §3.9).
The ISR roots themselves (the handlers in core1's vector entries) must lie in SRAM.

Edges: direct branches (bl / b / b<cc> leaving the function, through veneers), plus the possible
indirect calls core1 makes through function pointers, over-approximated as: every function address
(Thumb, odd) found in a literal pool of a reached function, and every function address inside a data
object (nm -S: .rodata / .data symbol with a size) whose address is in such a literal pool, two levels
deep (rm_backend_t, pn532_be_t and their kin are const structs of pointers). A forbidden function is
reported with the chain that reaches it.

Default roots: rf_core1_main (the thread) and the ISR roots rf_core1_tick_isr (the TIMER_IRQ_2 handler),
rf_core1_tick, rf_flash_park_isr (the SIO_IRQ_PROC1 handler, M3-S2; a RF_APP_FLASH_PARK=0 build has
the SDK's multicore_lockout_handler there instead: build.sh passes --isr-root rf_core1_tick_isr
--isr-root rf_core1_tick --isr-root multicore_lockout_handler for it, M3-S2 review fix), rf_i2c_slave_isr
(the I2C1_IRQ handler) and rf_i2c_slave_service (its body, also the park loop's service), required since
M3-S3 (both must lie in SRAM; build.sh adds them to the applock list too); optional roots (skipped with
a note when absent: later slices add them): tud_task (inline in TinyUSB 0.18: tud_task_ext), tud_msc_read10_cb, tud_msc_write10_cb,
tud_cdc_rx_cb; and, since M3-S5, the optional ISR root dcd_rp2040_irq (TinyUSB's USBCTRL_IRQ handler,
registered with irq_add_shared_handler on core1; SRAM through __tusb_irq_path_func because the SDK's
UFRAME fix sets PICO_RP2040_USB_FAST_IRQ): when present it is walked as an ISR root and must lie in
SRAM like the others. The walk stops at the
terminal functions (panic, hard_assertion_failure, __assert_func, abort, _exit): they never return.
Exit status 1 on any failure, 2 on a setup error.
"""
import os
import re
import struct
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_ramfunc import parse, run_objdump, fn_extent  # noqa: E402

DEFAULT_POOL = re.compile(r'^(sleep_(ms|us|until)|add_alarm_(at|in_us|in_ms)|add_repeating_timer_(us|ms)|'
                          r'cancel_alarm|alarm_pool_get_default|best_effort_wfe_or_timeout)$')
RF_API = re.compile(r'^(rf_engine_\w+|rf_tag_\w+|rf_reader_\w+|rf_carrier_\w+|rf_modulate\w*|rf_load_\w+|'
                    r'rf_field_\w+|rf_metronome_\w+|rf_dac_\w+|rf_thresh\w*|rf_capture_\w+|rf_arena_\w+|'
                    r'rf_pers_(start|run|stop|resume|export)\w*|rf_dispatch_\w+|\w+_tag_engine_\w+|'
                    r'\w+_reader_rf\w*|'
                    # M3-S4: the core0 PN532 backend and what only core0 may run through it (§6.2, §1.2)
                    r'rf_pn532_be\w*|iso14a_pcd_\w+|iso14a_reader_\w+|pn532_exec\w*|pn532_job_\w+|'
                    r'rf_hook_(pn532_be|mf1_exec|sniff_\w+|slot_read|file_read|flash_op))$')
ALARM_POOL = re.compile(r'^alarm_pool_(create\w*|add_\w+)$')
FLASH_WRITE = re.compile(r'^(flash_range_(erase|program)|flash_safe_execute|'
                         r'rf_flash_(write\w*|program|log_append|lane|op_cb)|rf_settings_save\w*|rf_slot_program|'
                         r'rf_fl_(log_append|log_boot|jflush_\w+|jrnl_boot|slot_program|store_boot)|rf_store_boot|'
                         r'rf_vol_(flush_sector|format))$')
ISR_PRINT = re.compile(r'^(printf|vprintf|puts|putchar|_?_?wrap_(printf|puts|putchar|vprintf)|stdio_\w+)$')
# Terminal paths: a panic / failed assertion never returns (it halts the core); what it prints is not
# core1's run-time behaviour, so the walk stops there (noted with -v).
TERMINAL = {'panic', 'panic_unsupported', 'hard_assertion_failure', '__assert_func', 'abort', '_exit'}
FN_LO, FN_HI = 0x10000000, 0x20042000
DEFAULT_ROOTS = ['rf_core1_main']
DEFAULT_ISR = ['rf_core1_tick_isr', 'rf_core1_tick', 'rf_flash_park_isr', 'rf_i2c_slave_isr',
               'rf_i2c_slave_service']
SRAM_LO, SRAM_HI = 0x20000000, 0x20042000
OPTIONAL = ['tud_task', 'tud_task_ext',
            'tud_msc_read10_cb', 'tud_msc_write10_cb', 'tud_cdc_rx_cb', 'dcd_rp2040_irq']
OPTIONAL_ISR = {'dcd_rp2040_irq'}   # M3-S5: optional roots that are interrupt handlers


def die(msg):
    print('check_core1_calls: ' + msg, file=sys.stderr)
    sys.exit(2)


class Image:
    """Section contents by virtual address (32-bit little-endian ELF)."""

    def __init__(self, path):
        d = open(path, 'rb').read()
        if d[:4] != b'\x7fELF' or d[4] != 1 or d[5] != 1:
            die('%s: not a 32-bit little-endian ELF' % path)
        shoff, = struct.unpack_from('<I', d, 0x20)
        shentsize, shnum = struct.unpack_from('<HH', d, 0x2E)
        self.secs = []
        for i in range(shnum):
            _, typ, flags, addr, off, size = struct.unpack_from('<IIIIII', d, shoff + i * shentsize)
            if (flags & 2) and typ != 8 and size:          # SHF_ALLOC, not NOBITS
                self.secs.append((addr, size, d[off:off + size]))

    def word(self, addr):
        for a, n, b in self.secs:
            if a <= addr and addr + 4 <= a + n:
                return struct.unpack_from('<I', b, addr - a)[0]
        return None


def data_objects(nm, elf):
    p = subprocess.run([nm, '-S', '--defined-only', elf], capture_output=True, text=True)
    if p.returncode != 0:
        die('nm failed: ' + p.stderr.strip())
    objs = {}
    for line in p.stdout.splitlines():
        w = line.split()
        if len(w) == 4 and w[2] in 'dDrRbB':
            objs[int(w[0], 16)] = (int(w[1], 16), w[3])
    return objs


def main(argv):
    objdump, nm, verbose = 'arm-none-eabi-objdump', 'arm-none-eabi-nm', False
    elf, roots, isr, opt, forbid = None, [], [], [], []
    i = 1
    while i < len(argv):
        a = argv[i]
        if a in ('--objdump', '--root', '--isr-root', '--optional', '--forbid'):
            i += 1
            if i >= len(argv):
                die(a + ' needs an argument')
            {'--objdump': lambda v: None, '--root': roots.append, '--isr-root': isr.append,
             '--optional': opt.append, '--forbid': forbid.append}[a](argv[i])
            if a == '--objdump':
                objdump = argv[i]
                nm = objdump.replace('objdump', 'nm')
        elif a == '-v':
            verbose = True
        elif elf is None:
            elf = a
        else:
            die('unexpected argument ' + a)
        i += 1
    if elf is None:
        sys.exit(__doc__)
    roots = roots or list(DEFAULT_ROOTS)
    isr = isr or list(DEFAULT_ISR)
    opt = opt or list(OPTIONAL)

    fns, by_addr = parse(run_objdump(objdump, elf, '-d'))
    img = Image(elf)
    objs = data_objects(nm, elf)
    failures, notes = [], []
    forbid = set(forbid)
    for n in sorted(forbid):
        if n not in fns:
            failures.append('--forbid %s: symbol not in the ELF (stale list?)' % n)

    def fn_at(v):
        if not (v & 1) or not (FN_LO <= v < FN_HI):
            return None
        return by_addr.get(v & ~1)

    def obj_fns(addr, depth, seen):
        """Function pointers inside the data object at addr (and objects it points to)."""
        out = []
        if addr not in objs or addr in seen or depth == 0:
            return out
        seen.add(addr)
        size, _ = objs[addr]
        for off in range(0, size - 3, 4):
            v = img.word(addr + off)
            if v is None:
                continue
            f = fn_at(v)
            if f is not None:
                out.append(f)
            elif v in objs:
                out.extend(obj_fns(v, depth - 1, seen))
        return out

    def edges(fn):
        end = fn_extent(fn, by_addr)
        out = []
        for mn, tgt, text, ia in fn.calls:
            t = tgt & ~1
            if fn.addr <= t < end and mn != 'bl':
                continue
            f = by_addr.get(t) or fns.get(text.split('+')[0])
            if f is not None and f is not fn:
                out.append(f)
        for ia, v in fn.words:
            f = fn_at(v)
            if f is not None:
                if f is not fn:
                    out.append(f)
            elif v in objs:
                out.extend(obj_fns(v, 2, set()))
        if fn.indirect and fn.words:
            # a veneer / stub: its one literal is the real target (covered above)
            pass
        return out

    def walk(start, bad, label):
        visited = {}
        work = []
        for r in start:
            if r not in fns:
                if r in opt:
                    notes.append('root %s: not in this build, skipped' % r)
                else:
                    failures.append('root %s: symbol not found' % r)
                continue
            work.append((fns[r], [r]))
        while work:
            fn, path = work.pop()
            if fn.addr in visited:
                continue
            visited[fn.addr] = fn
            if fn.name in TERMINAL:
                continue
            if bad.match(fn.name) or fn.name in forbid:
                failures.append('%s: %s reaches %s: %s' % (label, path[0], fn.name, ' -> '.join(path)))
                continue
            for f in edges(fn):
                if f.addr not in visited:
                    work.append((f, path + [f.name]))
        return visited

    thread_bad = re.compile('|'.join(['(?:%s)' % DEFAULT_POOL.pattern, '(?:%s)' % RF_API.pattern,
                                      '(?:%s)' % ALARM_POOL.pattern, '(?:%s)' % FLASH_WRITE.pattern]))
    isr_bad = re.compile('|'.join(['(?:%s)' % DEFAULT_POOL.pattern, '(?:%s)' % RF_API.pattern,
                                   '(?:%s)' % ALARM_POOL.pattern, '(?:%s)' % FLASH_WRITE.pattern,
                                   '(?:%s)' % ISR_PRINT.pattern]))
    present_opt = [r for r in opt if r in fns]
    for r in isr + [r for r in present_opt if r.endswith('_isr') or r in OPTIONAL_ISR]:
        if r in fns and not (SRAM_LO <= fns[r].addr < SRAM_HI):
            failures.append('ISR root %s lies outside SRAM (0x%08x): its vector entry would fetch from XIP'
                            % (r, fns[r].addr))
    t = walk(roots + present_opt, thread_bad, 'core1')
    s = walk(isr + [r for r in present_opt if 'isr' in r or r.endswith('_cb') or r in OPTIONAL_ISR],
             isr_bad, 'core1 ISR')
    for r in opt:
        if r not in fns:
            notes.append('optional root %s: not in this build (later slice), skipped' % r)

    for n in notes:
        print('  note: ' + n)
    if verbose:
        print('  core1 functions reached: %d' % len(t))
        print('  ' + ', '.join(sorted(f.name for f in t.values())))
        print('  core1 ISR functions reached: %d' % len(s))
    for f in failures:
        print('  FAIL: ' + f)
    print('check_core1_calls: %s (%d failure(s); %d thread / %d ISR functions reached%s)'
          % ('OK' if not failures else 'FAILED', len(failures), len(t), len(s),
             ('; %d forbidden by name' % len(forbid)) if forbid else ''))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
