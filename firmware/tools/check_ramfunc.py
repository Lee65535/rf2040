#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_ramfunc.py - prove the tag path never leaves SRAM (m2b-design §10,
m2a-design §2.3).

usage: check_ramfunc.py <elf> [--objdump PATH] [--optional-roots] [--flash-ok SYM[,SYM..]]...
                        [--no-flash-data [--flash-data-ok SYM[,SYM..]]...] [--placed SYM[,SYM..]]...
                        [-v] <root symbol>...

Disassembles the ELF with arm-none-eabi-objdump and walks the static call
graph from each root symbol:
  * bl, b / b<cc> (.n/.w) whose target leaves the current function (a tail
    call or call) is followed;
  * linker veneers (symbols named *veneer*, or tiny stubs that load an
    address from a literal and branch to it) are followed to their final
    target, so a veneer in SRAM that bounces into flash is caught;
  * any reachable function outside SRAM (0x20000000..0x20042000) FAILS (this
    includes flash 0x10xxxxxx and ROM), as does any __aeabi_*div* /
    __aeabi_*mod* / __aeabi_lmul / __aeabi_ldiv* helper (reachable by name,
    wherever it lives);
  * indirect calls (blx rN, bx rN other than bx lr, mov pc, rN, ldr pc, ..)
    are recorded as notes: pass the personality hooks as extra roots;
  * literal-pool words that point into flash (0x10000000..0x10FFFFFF) are
    WARNINGS: they may be const data (.rodata) or a function pointer into
    flash that this tool cannot see being called.
--no-flash-data: (flash-op roots: the park, rf_flash_op_cb, S3's I2C service;
docs/m3-design.md §4.1 rules 1/3, M3-S2 review fix) a literal-pool word that
points into ANY XIP alias (0x10000000..0x13FFFFFF) is a FAILURE, not a
warning: XIP is off while these run, so a load through such a pointer (const
table, flash function pointer) reads garbage or faults. --flash-data-ok SYM:
the literals of function SYM are allowed (noted): a documented exception, e.g.
the SDK's flash_init_boot2_copyout (its literals are a biased SRAM address and
the boot2 source address, read before XIP goes off). Literal-pool words are
the only data references this sees (a pointer built by movs/lsls or loaded
from a data table is not).
--placed SYM (M3-S8, docs/m3-design.md §15.21): SYM must be a function that lies
in SRAM; it is NOT walked (it may call flash: the app's RF_APP_RAMFUNC moves,
e.g. felica_process with its flash MAC callees). build.sh passes the `moved`
names of tools/codegen_roots.txt on the app images, so a listed move that did
not land in SRAM (macro dropped, section renamed) fails; with --placed the
root list may be empty.
--optional-roots: a missing root symbol is skipped with a note (build
variants differ) instead of failing.
--flash-ok SYM: a DOCUMENTED flash boundary: a direct call (or veneer) to SYM
from the walked SRAM code is allowed and noted, SYM itself is not walked
(it may live in flash and call anything). Used for the FeliCa tag engine's
felica_tag_engine_process() (felica_process may run from flash after the
command end, docs/m2c-felica-design.md §2.3 / §15 S4). A listed SYM that is
never reached is noted too (no failure).
Exit status 1 on any failure.
"""
import re
import subprocess
import sys

SRAM_LO, SRAM_HI = 0x20000000, 0x20042000
FLASH_LO, FLASH_HI = 0x10000000, 0x10FFFFFF
XIP_ALIAS_HI = 0x13FFFFFF   # --no-flash-data: every XIP alias (cached, no-alloc, no-cache, no-cache no-alloc)
BAD_NAME = re.compile(r'__aeabi_[a-z]*(div|mod)|__aeabi_lmul|__aeabi_ldiv|__aeabi_uldiv|__aeabi_idiv|__aeabi_uidiv')
COND = 'eq|ne|cs|hs|cc|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le'
BRANCH = re.compile(r'^(bl|b|b(?:%s))(?:\.[nw])?$' % COND)
LABEL = re.compile(r'^([0-9a-f]{8}) <(.+)>:$')
INSN = re.compile(r'^\s*([0-9a-f]+):\s+((?:[0-9a-f]{4}\s?)+)\s*(\S+)\s*(.*)$')
TARGET = re.compile(r'^([0-9a-f]+)\s+<([^>]+)>')


class Fn:
    def __init__(self, name, addr):
        self.name, self.addr = name, addr
        self.calls = []      # (kind, target_addr, target_name_text, insn_addr)
        self.indirect = []   # (insn_addr, text)
        self.words = []      # (insn_addr, value)
        self.ninsn = 0


def run_objdump(objdump, elf, flag):
    p = subprocess.run([objdump, flag, elf], capture_output=True, text=True)
    if p.returncode != 0:
        sys.exit("check_ramfunc: objdump failed: " + p.stderr.strip())
    return p.stdout


def parse(text):
    fns, by_addr, cur = {}, {}, None
    for line in text.splitlines():
        m = LABEL.match(line)
        if m:
            addr = int(m.group(1), 16)
            name = m.group(2)
            if addr in by_addr:           # alias at the same address
                fns[name] = by_addr[addr]
                cur = by_addr[addr]
                continue
            cur = Fn(name, addr)
            fns[name] = cur
            by_addr[addr] = cur
            continue
        m = INSN.match(line)
        if not m or cur is None:
            continue
        ia, mn, ops = int(m.group(1), 16), m.group(3), m.group(4).split('@')[0].strip()
        cur.ninsn += 1
        if mn == '.word':
            try:
                cur.words.append((ia, int(ops.split()[0], 0)))
            except ValueError:
                pass
            continue
        if mn.startswith('.'):
            continue
        if BRANCH.match(mn):
            t = TARGET.match(ops)
            if t:
                cur.calls.append((mn, int(t.group(1), 16), t.group(2), ia))
            continue
        if mn == 'blx' or (mn == 'bx' and ops != 'lr'):
            cur.indirect.append((ia, mn + ' ' + ops))
        elif mn in ('mov', 'ldr') and ops.startswith('pc,'):
            cur.indirect.append((ia, mn + ' ' + ops))
        elif mn == 'pop' and 'pc' in ops:
            pass   # return
    return fns, by_addr


def fn_extent(fn, by_addr):
    """End address of fn = next label above it (for 'is the target inside
    this function' decisions)."""
    nxt = [a for a in by_addr if a > fn.addr]
    return min(nxt) if nxt else fn.addr + 0x10000


def is_veneer(fn):
    if 'veneer' in fn.name:
        return True
    return fn.ninsn <= 8 and len(fn.words) == 1 and bool(fn.indirect)


def main(argv):
    objdump, optional, verbose = 'arm-none-eabi-objdump', False, False
    elf, roots, i = None, [], 1
    flash_ok = set()
    no_flash_data, data_ok = False, set()
    placed = []
    while i < len(argv):
        a = argv[i]
        if a == '--objdump':
            i += 1
            objdump = argv[i]
        elif a == '--optional-roots':
            optional = True
        elif a == '--flash-ok':
            i += 1
            flash_ok.update(x for x in argv[i].split(',') if x)
        elif a == '--no-flash-data':
            no_flash_data = True
        elif a == '--flash-data-ok':
            i += 1
            data_ok.update(x for x in argv[i].split(',') if x)
        elif a == '--placed':
            i += 1
            placed.extend(x for x in argv[i].split(',') if x)
        elif a == '-v':
            verbose = True
        elif elf is None:
            elf = a
        else:
            roots.append(a)
        i += 1
    if not elf or not (roots or placed):
        sys.exit(__doc__)

    fns, by_addr = parse(run_objdump(objdump, elf, '-d'))
    if any(r not in fns for r in roots + placed):      # code in a non-AX section
        fns2, by2 = parse(run_objdump(objdump, elf, '-D'))
        fns, by_addr = fns2, by2

    failures, warnings, notes = [], [], []
    for p in placed:
        if p not in fns:
            failures.append("--placed %s: symbol not found in %s" % (p, elf))
        elif not (SRAM_LO <= fns[p].addr < SRAM_HI):
            failures.append("--placed %s lies outside SRAM (0x%08x)" % (p, fns[p].addr))
    reached_ok = set()
    reached_data_ok = set()
    visited = {}      # addr -> (fn, path)
    work = []
    for r in roots:
        if r not in fns:
            if optional:
                notes.append("root %s: not present in this build, skipped" % r)
                continue
            failures.append("root %s: symbol not found in %s" % (r, elf))
            continue
        work.append((fns[r], [r]))

    def resolve(addr, text):
        """Function object for a call target; None if not disassembled."""
        addr &= ~1
        f = by_addr.get(addr)
        if f is None:
            # target inside a function (offset form <name+0x..>): use the
            # text's base name
            base = text.split('+')[0]
            f = fns.get(base)
        return f

    while work:
        fn, path = work.pop()
        if fn.addr in visited:
            continue
        visited[fn.addr] = (fn, path)
        chain = ' -> '.join(path)
        if not (SRAM_LO <= fn.addr < SRAM_HI):
            failures.append("%s lies outside SRAM (0x%08x): %s" % (fn.name, fn.addr, chain))
            continue          # do not walk into flash/ROM code
        if BAD_NAME.search(fn.name):
            failures.append("%s: forbidden helper: %s" % (fn.name, chain))
            continue
        end = fn_extent(fn, by_addr)
        for ia, v in fn.words:
            if no_flash_data and FLASH_LO <= v <= XIP_ALIAS_HI:
                if fn.name in data_ok:
                    notes.append("%s+0x%x: literal 0x%08x points into XIP: allowed (--flash-data-ok)"
                                 % (fn.name, ia - fn.addr, v))
                    reached_data_ok.add(fn.name)
                else:
                    failures.append("%s+0x%x: literal 0x%08x points into XIP (const data or function pointer "
                                    "read while XIP is off, --no-flash-data): %s" % (fn.name, ia - fn.addr, v, chain))
            elif FLASH_LO <= v <= FLASH_HI:
                warnings.append("%s+0x%x: literal 0x%08x points into flash (const data or "
                                "function pointer?)" % (fn.name, ia - fn.addr, v))
        for ia, txt in fn.indirect:
            notes.append("%s+0x%x: indirect %s (give its targets as extra roots)"
                         % (fn.name, ia - fn.addr, txt))
        for mn, tgt, text, ia in fn.calls:
            t = tgt & ~1
            if fn.addr <= t < end and mn != 'bl':
                continue          # local branch
            if BAD_NAME.search(text):
                failures.append("%s+0x%x: calls forbidden helper %s: %s"
                                % (fn.name, ia - fn.addr, text, chain))
                continue
            callee = resolve(t, text)
            if callee is None:
                if not (SRAM_LO <= t < SRAM_HI):
                    failures.append("%s+0x%x: %s to 0x%08x <%s> outside SRAM (not disassembled): %s"
                                    % (fn.name, ia - fn.addr, mn, t, text, chain))
                else:
                    notes.append("%s+0x%x: target 0x%08x <%s> has no symbol" % (fn.name, ia - fn.addr, t, text))
                continue
            if is_veneer(callee) and callee.words:
                final = callee.words[0][1] & ~1
                f2 = resolve(final, '')
                nm = f2.name if f2 else '0x%08x' % final
                notes.append("%s+0x%x: veneer %s -> %s" % (fn.name, ia - fn.addr, callee.name, nm))
                visited.setdefault(callee.addr, (callee, path + [callee.name]))
                if f2 is None:
                    if not (SRAM_LO <= final < SRAM_HI):
                        failures.append("veneer %s targets 0x%08x outside SRAM: %s"
                                        % (callee.name, final, chain))
                    continue
                callee = f2
            if callee.name in flash_ok:
                notes.append("%s+0x%x: %s to %s: allowed flash boundary (--flash-ok, not walked)"
                             % (fn.name, ia - fn.addr, mn, callee.name))
                reached_ok.add(callee.name)
                continue
            work.append((callee, path + [callee.name]))

    for s_ok in sorted(flash_ok - reached_ok):
        notes.append("--flash-ok %s: not reached from the roots" % s_ok)
    for s_ok in sorted(data_ok - reached_data_ok):
        notes.append("--flash-data-ok %s: no XIP literal reached in it" % s_ok)
    print("check_ramfunc: %s" % elf)
    print("  roots: %s" % ' '.join(roots))
    if placed:
        print("  placed in SRAM (not walked): %s" % ' '.join(placed))
    if flash_ok:
        print("  flash boundaries allowed: %s" % ' '.join(sorted(flash_ok)))
    if no_flash_data:
        print("  --no-flash-data: XIP literals fail%s" % (
            (" except in " + ' '.join(sorted(data_ok))) if data_ok else ""))
    print("  functions visited: %d (%s)" % (len(visited),
          ', '.join(sorted(f.name for f, _ in visited.values()))))
    for n in sorted(set(notes)):
        print("  note: " + n)
    for w in sorted(set(warnings)):
        print("  WARNING: " + w)
    for f in failures:
        print("  FAIL: " + f)
    print("check_ramfunc: %s (%d failure(s), %d warning(s))"
          % ("FAILED" if failures else "OK", len(failures), len(set(warnings))))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
