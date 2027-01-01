#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_pio_budget.py - PIO instruction-memory budget of the M3 app image (docs/m3-design.md §1.3, §12.3
"test_pio_sim"; M3-S7b, §15.16 D-S7b.5).

usage: check_pio_budget.py <elf> [--objdump PATH] [--budget PIO=N]... [-v]

L2 (§0.2) keeps every PIO program loaded at once, so the sum of the programs each PIO block holds must fit
its 32-word instruction memory. The contract (§1.3) fixes the assignment and the totals:
    PIO0  rf_rx_period 8 + rf_rx_env 17 + rf_status_pixel 4                     = 29 / 32
    PIO1  rf_rx_pause 15 + rf_tx_manchester 10 + rf_ws2812 4 + rf_tx_felica 1
          + rf_tx_chip 1                                                         = 31 / 32
From the linked ELF (static; nothing runs):
  * programs: every `<name>_program` data object (pio_program_t: instructions, length at byte 4, origin);
  * placement: every call of pio_add_program / pio_add_program_at_offset / pio_can_add_program(_at_offset)
    gives its PIO from r0 (0x50200000 = PIO0, 0x50300000 = PIO1) and its program from r1, both by constant
    propagation over the code before the call (stack_depth.py const_before, crossing calls for callee-saved
    registers; at a join, i.e. a branch target between the constant and the call, every predecessor must
    give the same value, else the site is unresolved). When r1 is not a constant (a patched copy of the program on the stack, as the
    generated rf_tx_felica_add / rf_tx_chip_add build), the program is every `*_program` object the calling
    function's literal pool holds.
FAIL when: a PIO total exceeds its budget (default the §1.3 totals 29 / 31; never more than 32); a program
lands on a PIO other than the contract's; an ELF program object is unknown to the table, never loaded, or
loaded on both PIOs; a load site's PIO cannot be resolved; a contract program is missing (--require-all,
the default for an RF2040_APP ELF, i.e. one that links rf_pers_start).
Exit status 1 on a failure, 2 on a setup error.
"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stack_depth as sd  # noqa: E402

PIO_BASE = {0x50200000: 0, 0x50300000: 1}
CONTRACT = {                     # §1.3: program -> PIO block
    'rf_rx_period': 0, 'rf_rx_env': 0, 'rf_status_pixel': 0,
    'rf_rx_pause': 1, 'rf_tx_manchester': 1, 'rf_ws2812': 1, 'rf_tx_felica': 1, 'rf_tx_chip': 1,
}
BUDGET = {0: 29, 1: 31}          # §1.3 / §12.3 totals
PIO_WORDS = 32
LOADERS = ('pio_add_program', 'pio_add_program_at_offset', 'pio_can_add_program',
           'pio_can_add_program_at_offset')


def main(argv):
    path, objdump, verbose, budget, require = None, 'arm-none-eabi-objdump', False, dict(BUDGET), None
    i = 1
    while i < len(argv):
        a = argv[i]
        if a == '--objdump':
            i += 1
            objdump = argv[i]
        elif a == '--budget':
            i += 1
            k, _, v = argv[i].partition('=')
            budget[int(k)] = int(v, 0)
        elif a == '--require-all':
            require = True
        elif a == '--no-require-all':
            require = False
        elif a == '-v':
            verbose = True
        elif path is None:
            path = a
        else:
            print(__doc__, file=sys.stderr)
            return 2
        i += 1
    if path is None:
        print(__doc__, file=sys.stderr)
        return 2
    try:
        elf = sd.Elf(path)
        p = subprocess.run([objdump, '-d', path], capture_output=True, text=True)
        if p.returncode != 0:
            raise sd.SetupError('objdump failed: ' + p.stderr.strip())
    except (sd.SetupError, OSError) as e:
        print('check_pio_budget: ' + str(e), file=sys.stderr)
        return 2
    fns = sd.parse(p.stdout, elf.bounds)
    an = sd.Analyzer(elf, fns, sd.Config.__new__(sd.Config))
    if require is None:
        require = 'rf_pers_start' in elf.syms

    progs = {}                   # address -> (name without _program, length, origin)
    for a, (n, nm) in elf.objs.items():
        if nm.endswith('_program') and n >= 6:
            w = elf.word(a + 4)
            if w is None:
                continue
            org = (w >> 8) & 0xFF
            progs[a] = (nm[:-len('_program')], w & 0xFF, org - 256 if org & 0x80 else org)
    failures = []
    placed = {}                  # program name -> set of PIO
    loader_addrs = {f.addr: f.name for f in fns.values() if f.name in LOADERS}
    sites = 0
    for fn in fns.values():
        for idx, (ia, sz, mn, ops) in enumerate(fn.insns):
            if mn.split('.')[0] != 'bl':
                continue
            t = sd.TARGET.match(ops)
            if not t or int(t.group(1), 16) not in loader_addrs:
                continue
            sites += 1
            callee = loader_addrs[int(t.group(1), 16)]
            r0 = an.const_before(fn, idx, 'r0', cross_calls=True)
            r1 = an.const_before(fn, idx, 'r1', cross_calls=True)
            if r0 not in PIO_BASE:
                failures.append('%s at 0x%08x: %s on an unresolved PIO (r0 %s)'
                                % (fn.name, ia, callee, 'unknown' if r0 is None else '0x%08x' % r0))
                continue
            pio = PIO_BASE[r0]
            if r1 in progs:
                names = [progs[r1][0]]
            else:
                names = sorted({progs[v][0] for _, v in fn.words if v in progs})
                if not names:
                    failures.append('%s at 0x%08x: %s of an unresolved program (no *_program literal)'
                                    % (fn.name, ia, callee))
                    continue
            for nm in names:
                placed.setdefault(nm, set()).add(pio)
                if verbose:
                    print('  %s at 0x%08x: %s(pio%d, %s%s)' % (fn.name, ia, callee, pio, nm,
                                                               '' if r1 in progs else ' [literal pool]'))
    total = {0: 0, 1: 0}
    rows = {0: [], 1: []}
    for a, (nm, ln, org) in sorted(progs.items(), key=lambda x: x[1][0]):
        where = placed.get(nm)
        if nm not in CONTRACT:
            failures.append('program %s (%d instructions) is not in the §1.3 table' % (nm, ln))
        if not where:
            failures.append('program %s is linked but never loaded by a pio_add_program call' % nm)
            continue
        if len(where) > 1:
            failures.append('program %s is loaded on both PIO blocks' % nm)
        for pio in sorted(where):
            if nm in CONTRACT and CONTRACT[nm] != pio:
                failures.append('program %s is loaded on PIO%d, the contract (§1.3) puts it on PIO%d'
                                % (nm, pio, CONTRACT[nm]))
            total[pio] += ln
            rows[pio].append('%s %d' % (nm, ln))
    if require:
        for nm in sorted(CONTRACT):
            if nm not in placed:
                failures.append('contract program %s is not in this image' % nm)
    for pio in (0, 1):
        lim = min(budget.get(pio, PIO_WORDS), PIO_WORDS)
        ok = total[pio] <= lim
        print('check_pio_budget: PIO%d %d/%d instructions (budget %d): %s  [%s]'
              % (pio, total[pio], PIO_WORDS, lim, 'OK' if ok else 'OVER', ' + '.join(rows[pio]) or '-'))
        if not ok:
            failures.append('PIO%d holds %d instructions, budget %d' % (pio, total[pio], lim))
    for f in failures:
        print('  FAIL: ' + f)
    ok = not failures
    print('check_pio_budget: %s: %s (%d load sites, %d programs)' % (path, 'OK' if ok else 'FAILED', sites,
                                                                     len(progs)))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
