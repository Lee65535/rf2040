#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_sram_budget.py - SRAM budget gate (docs/m3-design.md §12.3 "SRAM", §1.5; M3-S1b, holes M3-S7b).

usage: check_sram_budget.py <elf> [--limit BYTES] [-v]

The main SRAM span of the image: from 0x20000000 to the end of the last allocated section (PROGBITS or
NOBITS, size > 0) that starts below 0x20040000 (SRAM0-3, the striped 256 KB), INCLUDING every
alignment hole and the `.heap` reservation. It must be <= --limit (default 240 KB = 245760 B: 16 KB of
the 256 KB stay free). SCRATCH_X / SCRATCH_Y (0x20040000-0x20041FFF, the per-core default stacks) are
reported but not counted.

Holes (M3-S7b, §15.16 D-S7b.2): the span already contains them; they are REPORTED so the real cost of
every alignment is visible:
  * between sections (e.g. before `.ram_vector_table`, whose VTOR alignment is 256, or before `.bss`);
  * inside NOBITS sections (`.bss`): gaps of >= 16 B between consecutive symbols (every `.bss` object has
    a symbol; SORT_BY_ALIGNMENT leaves only padding gaps), e.g. the 2048-aligned UART RX DMA ring.
    PROGBITS sections (`.data` with the SRAM code) hold unnamed literals and strings, so their internal
    gaps are not attributed.
For each section the "step" line says how much the sections before it may still grow before its
alignment moves it (and everything behind it) up by its alignment: the size of the hole before it.
The arena (`rf_arena`, 16384-aligned for the sniff env DMA ring): reported with its section; in the app
(section `.rf_arena`, src/app/ld/section_ram_vector_table.incl, D-S7b.1) it must start at 0x20000000,
16384-aligned, else FAIL. -v lists the sections and the holes.
Exit status 1 over budget (or a misplaced `.rf_arena`), 2 on a setup error.
"""
import struct
import sys

MAIN_LO, MAIN_HI = 0x20000000, 0x20040000
SCRATCH_HI = 0x20042000
SHT_NOBITS = 8
BSS_GAP_MIN = 16
ARENA_ALIGN = 16384


class Elf:
    def __init__(self, path):
        d = open(path, 'rb').read()
        if d[:4] != b'\x7fELF' or d[4] != 1 or d[5] != 1:
            print('check_sram_budget: %s: not a 32-bit little-endian ELF' % path, file=sys.stderr)
            sys.exit(2)
        shoff, = struct.unpack_from('<I', d, 0x20)
        shentsize, shnum, shstrndx = struct.unpack_from('<HHH', d, 0x2E)
        hdr = [struct.unpack_from('<IIIIIIIIII', d, shoff + i * shentsize) for i in range(shnum)]
        stroff = hdr[shstrndx][4]

        def cstr(base, off):
            return d[base + off:d.index(b'\0', base + off)].decode(errors='replace')

        self.sections = []      # (addr, size, name, type, align, index)
        for i, (name, typ, flags, addr, off, size, link, info, align, entsize) in enumerate(hdr):
            if (flags & 2) and size:            # SHF_ALLOC
                self.sections.append((addr, size, cstr(stroff, name), typ, align, i))
        self.sections.sort()
        self.symbols = []       # (addr, size, name, shndx)
        for name, typ, flags, addr, off, size, link, info, align, entsize in hdr:
            if typ != 2:                        # SHT_SYMTAB
                continue
            strbase = hdr[link][4]
            for k in range(size // 16):
                st_name, value, sz, st_info, st_other, shndx = struct.unpack_from('<IIIBBH', d, off + 16 * k)
                if st_name and (st_info & 0xF) in (1, 2) and 0 < shndx < 0xFF00:   # OBJECT / FUNC
                    self.symbols.append((value & ~1 if (st_info & 0xF) == 2 else value, sz,
                                         cstr(strbase, st_name), shndx))


def bss_gaps(elf, sec):
    """Gaps >= BSS_GAP_MIN between consecutive symbols inside the NOBITS section `sec`."""
    addr, size, name, typ, align, idx = sec
    syms = sorted((a, n, nm) for a, n, nm, sh in elf.symbols if sh == idx and n > 0)
    out, cur = [], addr
    for a, n, nm in syms:
        if a - cur >= BSS_GAP_MIN:
            out.append((cur, a - cur, '%s in %s, at an address aligned to %s' % (nm, name, alignment(a))))
        cur = max(cur, a + n)
    return out


def alignment(a):
    if a == 0:
        return 'max'
    return str(a & -a)


def main(argv):
    path, limit, verbose, i = None, 240 * 1024, False, 1
    while i < len(argv):
        if argv[i] == '--limit':
            i += 1
            limit = int(argv[i], 0)
        elif argv[i] == '-v':
            verbose = True
        elif path is None:
            path = argv[i]
        else:
            sys.exit(__doc__)
        i += 1
    if path is None:
        sys.exit(__doc__)
    elf = Elf(path)
    main_secs = [s for s in elf.sections if MAIN_LO <= s[0] < MAIN_HI]
    scratch = [s for s in elf.sections if MAIN_HI <= s[0] < SCRATCH_HI]
    if not main_secs:
        print('check_sram_budget: no SRAM section in %s' % path, file=sys.stderr)
        return 2
    end = max(s[0] + s[1] for s in main_secs)
    span = end - MAIN_LO
    used = sum(s[1] for s in main_secs)
    holes, inner, steps, cur = [], [], [], MAIN_LO
    for s in main_secs:
        a, n, nm, typ, al = s[:5]
        if a > cur:
            holes.append((cur, a - cur, nm))
        if al >= 64 and a > MAIN_LO:
            steps.append((nm, al, a - cur if a > cur else 0))
        if typ == SHT_NOBITS:
            inner.extend(bss_gaps(elf, s))
        cur = max(cur, a + n)
    failures = []
    arena = [(a, n, nm, sh) for a, n, nm, sh in elf.symbols if nm == 'rf_arena']
    arena_txt = 'no rf_arena'
    if arena:
        a, n, nm, sh = arena[0]
        sec = [s for s in elf.sections if s[5] == sh]
        sname = sec[0][2] if sec else '?'
        arena_txt = 'rf_arena 0x%08x + %d in %s' % (a, n, sname)
        if a % ARENA_ALIGN:
            failures.append('rf_arena at 0x%08x is not %d-aligned' % (a, ARENA_ALIGN))
        if sname == '.rf_arena' and a != MAIN_LO:
            failures.append('.rf_arena at 0x%08x, not first in RAM (0x%08x; D-S7b.1)' % (a, MAIN_LO))
    hole_sum = sum(h[1] for h in holes) + sum(h[1] for h in inner)
    if verbose:
        for a, n, nm, typ, al, _ in main_secs:
            print('  0x%08x %7d  %-20s align %d' % (a, n, nm, al))
        for a, n, nm in holes:
            print('  hole 0x%08x %7d  (before section %s)' % (a, n, nm))
        for a, n, nm in inner:
            print('  hole 0x%08x %7d  (before %s)' % (a, n, nm))
        for nm, al, room in steps:
            print('  step %-20s align %5d: what precedes it may grow %d B before it moves by up to %d B'
                  % (nm, al, room, al))
        for a, n, nm, typ, al, _ in scratch:
            print('  scratch 0x%08x %7d  %s (not counted)' % (a, n, nm))
        print('  ' + arena_txt)
    for f in failures:
        print('  FAIL: ' + f)
    ok = span <= limit and not failures
    print('check_sram_budget: %s: main SRAM span %d B (%.1f KB; sections %d B, holes %d B (%d between sections, '
          '%d inside .bss), .heap incl.) <= %d B? %s; headroom %d B; %s; scratch %d B'
          % (path, span, span / 1024.0, used, hole_sum, sum(h[1] for h in holes), sum(h[1] for h in inner),
             limit, 'OK' if ok else 'FAILED', limit - span, arena_txt, sum(s[1] for s in scratch)))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
