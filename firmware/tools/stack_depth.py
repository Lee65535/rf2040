#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""stack_depth.py - static worst-case stack depth of an RP2040 (Cortex-M0+, Thumb-1) ELF
(docs/m3-design.md §12.3 "Stacks", §1.5, O-10; M3-S7b, §15.16 D-S7b.4).

usage: stack_depth.py <elf> --config FILE [--objdump PATH] [-v] [--list-pointers] [--list-sites] [--prune-terminal]

--list-sites: every indirect site of the walked code with its source line (addr2line next to objdump) and
the declared targets: an `edge` names targets per FUNCTION, so one list covers every indirect site in it;
this listing is how a reviewer checks that each site's real targets are in its function's list.

--prune-terminal (informational, not the gate): leaves out every path into a `terminal` function (panic and
its linker veneers), i.e. the depth of the paths that do not end in a halt.

Per function (objdump -d of the linked ELF), an abstract walk of its control flow from the entry gives the
stack offset (bytes below the entry SP) at every instruction:
  * push {..}: +4 per register; pop {..}: -4 per register (with pc: a return);
  * sub sp, #N: +N; add sp, #N: -N; add sp, rX: -rX, where rX must be a constant found by a backward walk
    of the code before it (ldr rX, [pc, #..] literal, movs #imm, lsls / lsrs / negs / adds / subs / mov of
    constants; at a join, i.e. an instruction a branch also reaches, every predecessor must give the same
    value): GCC's prologue for frames > 508 B;
  * mov rX, sp / add rX, sp, #N records an SP copy on the path; mov sp, rX restores it. Any later write of
    rX drops the copy (a call drops r0-r3, ip, lr), and at a join only the copies every path agrees on
    survive, so `mov sp` of a modified copy (alloca: mov r3, sp; subs r3, r3, r0; mov sp, r3) fails;
  * any other write of sp (msr msp / psp, ldr sp, ldmia sp!, an add sp, rX without a constant, a mov sp
    of an unknown register) FAILS: the tool cannot bound it.
Successors: fall-through; b / b<cc> inside the function; a b / b<cc> out of it is a tail call; a jump
table (ldr rB, =table ... ldr rX, [rB, rI]; mov pc, rX) is resolved by reading the table words that point
into the function; returns (bx lr, pop {.., pc}) and udf / bkpt end a path. Code reached by no path (after
a noreturn call, an unresolved table) is analysed with the function's largest offset (conservative).
A label in the middle of code (assembler sources) is entered by fall-through at the current offset.
A function's depth = max(its largest offset, offset at each call site + depth of the callee); callees by
bl, by blx / bx rX of a register holding a constant function address (long calls, linker veneers:
ldr ip, =f; bx ip) or, for every other indirect call / jump, by the DECLARED targets of the --config file.
An indirect site in a walked function with no declaration FAILS ("unknown edge"), with the function
pointers the tool finds near it. Recursion FAILS (no bound is declared in M3).

Function pointers found by the tool: every Thumb address of a function start that a walked function's
literal pool holds, or that a data object such a literal points to holds (two levels: const structs of
pointers such as rm_backend_t, pn532_be_t, fat12_dev_t, TinyUSB's driver table). A literal that points
inside an object (TinyUSB's &_usbd_qdef + 4) stands for the whole object. Each must be "covered":
a root, a declared indirect target, or listed with `nocall` (with a reason); otherwise FAIL ("function
pointer not covered"): a new callback cannot slip in without a declared edge. --list-pointers prints them.

Roots and nesting: `thread <core> <fn>` roots run at the bottom of the core's stack; `isr <core> <prio>
<fn>` roots are interrupt handlers at NVIC priority <prio>. A Cortex-M0+ exception pushes 8 words and may
align the SP by 4 more bytes (36 B), and only a strictly higher priority (lower number) preempts, so the
worst case of a core is max(thread roots) + for each distinct priority level (36 + max(ISR roots at that
level)). It must be <= `limit <core> <bytes>`. Config file (one statement per line, # comments):
  limit <core> <bytes>
  thread <core> <fn>               ?fn: optional (absent in some variants: skipped with a note)
  isr <core> <prio> <fn>
  oneof <fn> <fn>...               exactly one of them exists in the ELF
  edge <caller> -> <target>...     targets: fn, ?fn (optional), @obj:SYMBOL (every function pointer in that
                                   data object, two levels), ~extern (an `extern` pseudo function)
  extern <name> <bytes>            code outside the image (bootrom), with a declared depth
  nocall <fn>... # reason          address-taken, never called by walked code (or called as a root)
  terminal <fn>...                 noreturn halts (panic): walked like any function (their stack counts)
  weakref <fn>... # reason         a weak function whose address a walked function only tests for NULL
                                   (`if (tud_cdc_rx_cb) tud_cdc_rx_cb(..)`): covered only where every
                                   function holding the pointer also calls it directly (bl); else FAIL
  recursion <fn> <n>               fn may be active at most n times on one path (deeper entries pruned)
A declaration of `-` alone (no target: a NULL hook) is accepted only for a function with exactly one
indirect site; with more, FAIL (one `-` must not silently cover a real call at another site).
Exit status 1 on any failure (over a limit, an unknown edge or SP write, an uncovered pointer, recursion,
a missing root), 2 on a setup error.
"""
import bisect
import re
import struct
import subprocess
import sys

COND = 'eq|ne|cs|hs|cc|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le'
LABEL = re.compile(r'^([0-9a-f]{8}) <(.+)>:$')
INSN = re.compile(r'^\s*([0-9a-f]+):\s+((?:[0-9a-f]{4}\s?)+)\s*(\S+)\s*(.*)$')
TARGET = re.compile(r'^([0-9a-f]+)\s+<([^>]+)>')
EXC_FRAME = 36          # 8 stacked words + up to 4 bytes of 8-byte SP alignment (ARMv6-M: STKALIGN fixed)
OFFSET_CAP = 1 << 16    # a walk past 64 KB of stack is a loop that pushes: fail
CODE_LO, CODE_HI = 0x10000000, 0x20042000
CALLEE_SAVED = ('r4', 'r5', 'r6', 'r7', 'r8', 'r9', 'r10', 'r11', 'sb', 'sl', 'fp')


class SetupError(Exception):
    pass


def regs_in(ops):
    m = re.search(r'\{([^}]*)\}', ops)
    if not m:
        return []
    out = []
    for part in m.group(1).split(','):
        part = part.strip()
        if '-' in part:
            a, b = part.split('-')
            out.extend('r%d' % k for k in range(int(a[1:]), int(b[1:]) + 1))
        elif part:
            out.append(part)
    return out


def imm(s):
    s = s.strip().lstrip('#')
    return int(s, 0)


NO_WRITE = ('str', 'strb', 'strh', 'stm', 'stmia', 'push', 'cmp', 'cmn', 'tst', 'b', 'bx', 'svc', 'bkpt',
            'udf', 'nop', 'cpsid', 'cpsie', 'dmb', 'dsb', 'isb', 'msr', 'sev', 'wfe', 'wfi', 'yield')
CALL_CLOBBER = {'r0', 'r1', 'r2', 'r3', 'ip', 'r12', 'lr'}


def written(mn, ops):
    """Registers an instruction may write (an over-approximation: a call clobbers the AAPCS caller-saved set)."""
    base = mn.split('.')[0]
    if base in ('bl', 'blx'):
        return set(CALL_CLOBBER)
    if base in NO_WRITE or re.match(r'^b(%s)$' % COND, base) or mn.startswith('.'):
        return set()
    if base in ('pop', 'ldm', 'ldmia'):
        w = set(regs_in(ops))
        if base != 'pop':
            w.add(ops.split(',')[0].strip().rstrip('!'))
        return w
    first = ops.split(',')[0].strip() if ops else ''
    return {first} if first else set()


class Elf:
    def __init__(self, path):
        try:
            d = open(path, 'rb').read()
        except OSError as e:
            raise SetupError(str(e))
        if d[:4] != b'\x7fELF' or d[4] != 1 or d[5] != 1:
            raise SetupError('%s: not a 32-bit little-endian ELF' % path)
        shoff, = struct.unpack_from('<I', d, 0x20)
        shentsize, shnum, shstrndx = struct.unpack_from('<HHH', d, 0x2E)
        hdr = [struct.unpack_from('<IIIIIIIIII', d, shoff + i * shentsize) for i in range(shnum)]
        self.secs = []
        for name, typ, flags, addr, off, size, link, info, align, entsize in hdr:
            if (flags & 2) and typ != 8 and size:
                self.secs.append((addr, size, d[off:off + size]))
        self.objs = {}      # data object address -> (size, name)
        self.objfile = {}   # data object address -> source file basename (LOCAL symbols; '' for globals)
        self.funcfile = {}  # function start -> source file basename (LOCAL symbols)
        self.funcs = {}     # function start (even) -> name (STT_FUNC)
        self.syms = {}      # every named symbol -> value
        self.bounds = set() # label addresses that start a function: STT_FUNC, or a GLOBAL STT_NOTYPE (assembler)
        for name, typ, flags, addr, off, size, link, info, align, entsize in hdr:
            if typ != 2:
                continue
            sb = hdr[link][4]
            cur_file = ''
            for k in range(size // 16):
                st_name, value, sz, st_info, st_other, shndx = struct.unpack_from('<IIIBBH', d, off + 16 * k)
                t, bind = st_info & 0xF, st_info >> 4
                if t == 4:                                  # STT_FILE
                    cur_file = d[sb + st_name:d.index(b'\0', sb + st_name)].decode(errors='replace') if st_name else ''
                    cur_file = cur_file.rsplit('/', 1)[-1]
                    continue
                if not st_name or shndx == 0:
                    continue
                nm = d[sb + st_name:d.index(b'\0', sb + st_name)].decode(errors='replace')
                self.syms.setdefault(nm, value)
                if t == 1 and sz:
                    self.objs[value] = (sz, nm)
                    self.objfile[value] = cur_file if bind == 0 else ''
                elif t == 2:
                    self.funcs.setdefault(value & ~1, nm)
                    if bind == 0:
                        self.funcfile[value & ~1] = cur_file
                    self.bounds.add(value & ~1)
                elif t == 0 and bind != 0 and not nm.startswith('$'):
                    self.bounds.add(value & ~1)

    def obj_containing(self, v):
        """Start of the data object that holds address v (v in [start, start + size)), or None. A literal may
        point inside an object (TinyUSB tud_rhport_init's &_usbd_qdef + 4): it stands for the whole object."""
        if not hasattr(self, '_obj_starts'):
            self._obj_starts = sorted(self.objs)
        k = bisect.bisect_right(self._obj_starts, v) - 1
        while k >= 0:
            a = self._obj_starts[k]
            if v < a + self.objs[a][0]:
                return a
            if v - a > 0x10000:         # objects do not nest; a few overlapping aliases at most
                return None
            k -= 1
        return None

    def word(self, addr):
        for a, n, b in self.secs:
            if a <= addr and addr + 4 <= a + n:
                return struct.unpack_from('<I', b, addr - a)[0]
        return None


class Fn:
    def __init__(self, name, addr):
        self.name, self.addr = name, addr
        self.insns = []         # (addr, size, mnemonic, ops)
        self.words = []         # (addr, value) literal pool words


def parse(text, bounds=None):
    """objdump -d text -> {addr: Fn}. A label whose address is not in `bounds` (a LOCAL STT_NOTYPE assembler
    label such as l44_1 inside the SDK divider) stays inside the current function (listed in fn.inner)."""
    fns, order, cur = {}, [], None
    for line in text.splitlines():
        m = LABEL.match(line)
        if m:
            addr, name = int(m.group(1), 16), m.group(2)
            if bounds is not None and addr not in bounds and cur is not None and addr not in fns:
                cur.inner[name] = addr
                continue
            if addr in fns:
                cur = fns[addr]
                cur.aliases = getattr(cur, 'aliases', []) + [name]
                continue
            cur = Fn(name, addr)
            cur.lo = addr
            cur.inner = {}
            fns[addr] = cur
            order.append(cur)
            continue
        m = INSN.match(line)
        if not m or cur is None:
            continue
        ia = int(m.group(1), 16)
        raw = m.group(2).split()
        size = 2 * len(raw) if all(len(r) == 4 for r in raw) else 4
        mn, ops = m.group(3), m.group(4).split('@')[0].strip()
        if not re.match(r'^([a-z][a-z0-9]*(\.[a-z0-9]+)?|\.[a-z]+)$', mn):   # a data dump line ("1001e5d9  q...")
            cur.insns.append((ia, size, '.data', ''))
            continue
        if mn == '.word':
            try:
                cur.words.append((ia, int(ops.split()[0], 0)))
            except ValueError:
                pass
            cur.insns.append((ia, 4, '.word', ops))
            continue
        if mn.startswith('.'):
            cur.insns.append((ia, size, mn, ops))
            continue
        cur.insns.append((ia, size, mn, ops))
    for i, f in enumerate(order):
        f.end = order[i + 1].addr if i + 1 < len(order) else (f.insns[-1][0] + f.insns[-1][1] if f.insns else f.addr)
        f.next = order[i + 1] if i + 1 < len(order) else None
    return fns


class Config:
    def __init__(self, path):
        self.limits, self.threads, self.isrs, self.oneof = {}, [], [], []
        self.edges, self.externs, self.nocall, self.terminal = {}, {}, {}, set()
        self.recursion = {}
        self.weakref = {}
        try:
            lines = open(path).read().splitlines()
        except OSError as e:
            raise SetupError(str(e))
        for n, raw in enumerate(lines, 1):
            line = raw.split('#', 1)[0].strip()
            reason = raw.split('#', 1)[1].strip() if '#' in raw else ''
            if not line:
                continue
            w = line.split()
            try:
                if w[0] == 'limit':
                    self.limits[int(w[1])] = int(w[2], 0)
                elif w[0] == 'thread':
                    self.threads.append((int(w[1]), w[2]))
                elif w[0] == 'isr':
                    self.isrs.append((int(w[1]), int(w[2], 0), w[3]))
                elif w[0] == 'oneof':
                    self.oneof.append(w[1:])
                elif w[0] == 'edge':
                    if w[2] != '->' or len(w) < 4:
                        raise ValueError('edge <caller> -> <target>...')
                    self.edges.setdefault(w[1], []).extend(w[3:])
                elif w[0] == 'extern':
                    self.externs[w[1]] = int(w[2], 0)
                elif w[0] == 'nocall':
                    for f in w[1:]:
                        self.nocall[f] = reason
                elif w[0] == 'recursion':
                    self.recursion[w[1]] = int(w[2], 0)
                elif w[0] == 'terminal':
                    self.terminal.update(w[1:])
                elif w[0] == 'weakref':
                    if len(w) < 2:
                        raise ValueError('weakref <fn>...')
                    for f in w[1:]:
                        self.weakref[f] = reason
                else:
                    raise ValueError('unknown statement ' + w[0])
            except (ValueError, IndexError) as e:
                raise SetupError('%s:%d: %s' % (path, n, e))


class Analyzer:
    def __init__(self, elf, fns, cfg, prune_terminal=False):
        self.elf, self.fns, self.cfg = elf, fns, cfg
        self.prune_terminal = prune_terminal   # True: paths into a `terminal` function (panic) are left out
        self.by_name = {}
        self.inner = {}
        for f in fns.values():
            for nm in [f.name] + getattr(f, 'aliases', []):
                self.by_name.setdefault(nm, [])
                if f not in self.by_name[nm]:
                    self.by_name[nm].append(f)
            for nm, a in f.inner.items():
                self.inner.setdefault(nm, []).append((f, a))
        self.failures, self.notes = [], []
        self.memo, self.active = {}, []
        self.frames = {}            # fn addr -> (max offset, [(offset, kind, target-desc, insn addr)])
        self.indirect_sites = {}    # fn name -> {insn addr}
        self.walked = set()
        self.const_calls = set()    # (fn addr, target addr): calls through a constant (long call, veneer)
        self.mid = {}               # branch targets in the middle of a label's code -> pseudo Fn
        self.seeded = set()         # functions with code no path reached (walked at their largest offset)
        self._preds = {}            # id(fn.insns) -> preds(fn)
        self._cb_memo, self._cb_active = {}, set()     # const_before results / walks in progress

    # ---- helpers ----
    def is_terminal(self, name):
        """A `terminal` function or a linker veneer to one (__panic_veneer)."""
        if name.startswith('__') and name.endswith('_veneer'):
            name = name[2:-len('_veneer')]
        return name in self.cfg.terminal

    def fail(self, msg):
        if msg not in self.failures:
            self.failures.append(msg)

    def fn_of(self, v):
        """A Thumb function-start address -> Fn (None if v is not one)."""
        if not (v & 1) or not (CODE_LO <= v < CODE_HI):
            return None
        f = self.fns.get(v & ~1)
        if f is None or not f.insns or f.insns[0][2] == '.word':
            return None
        return f

    def preds(self, fn):
        """{instruction index: [indices of the branches to it]} for every in-function branch target of fn's
        code; None in a list = a predecessor the tool cannot see (a jump-table entry, an assembler label that
        other code may enter). Shared by the pseudo functions of one label's code."""
        key = id(fn.insns)
        if key in self._preds:
            return self._preds[key]
        ins = fn.insns
        idx_of = {a: i for i, (a, _, _, _) in enumerate(ins)}
        out = {}
        for i, (ia, sz, mn, ops) in enumerate(ins):
            base = mn.split('.')[0]
            if base in ('b', 'bl') or re.match(r'^b(%s)$' % COND, base):
                t = TARGET.match(ops)
                if t and int(t.group(1), 16) in idx_of:
                    out.setdefault(idx_of[int(t.group(1), 16)], []).append(i)
        for _, v in fn.words:
            for a in self.table_at(fn, v):
                if a in idx_of:
                    out.setdefault(idx_of[a], []).append(None)
        for a in getattr(fn, 'host', fn).inner.values():
            if a in idx_of:
                out.setdefault(idx_of[a], []).append(None)
        self._preds[key] = out
        return out

    @staticmethod
    def falls_through(insn):
        """False only for an instruction after which the next one is never reached on this path (an
        unconditional branch, a return, a jump); True otherwise (conservative for joins)."""
        ia, sz, mn, ops = insn
        base = mn.split('.')[0]
        if mn.startswith('.') or base in ('b', 'bx', 'udf', 'bkpt'):
            return False
        if base == 'pop' and 'pc' in regs_in(ops):
            return False
        return not (base in ('mov', 'ldr') and ops.split(',')[0].strip() == 'pc')

    def const_before(self, fn, idx, reg, depth=0, cross_calls=False, _at_join=False):
        """Value of `reg` just before fn.insns[idx] (None if unknown); see _const_before. Memoised; a walk
        that comes back to a point it is still resolving (a loop) gives None there."""
        key = (id(fn.insns), idx, reg, cross_calls, _at_join)
        if key in self._cb_memo:
            return self._cb_memo[key]
        if key in self._cb_active or depth > 300:
            return None                         # a loop back to this point (or too deep): unknown
        self._cb_active.add(key)
        try:
            v = self._const_before(fn, idx, reg, depth, cross_calls, _at_join)
        finally:
            self._cb_active.discard(key)
        self._cb_memo[key] = v                  # a value is never derived from a cut path (that gives None)
        return v

    def _const_before(self, fn, idx, reg, depth, cross_calls, _at_join):
        """Value of `reg` just before fn.insns[idx], from the code above it (None if unknown). The walk goes
        back over straight-line code; at a join (an instruction that a branch also reaches) the value must be
        the same on every predecessor (the branches and the fall-through), else None; a predecessor the tool
        cannot see (a jump-table entry, an assembler label) gives None.
        cross_calls (check_pio_budget.py): a bl does not end the walk for a callee-saved register (r4-r11,
        AAPCS), and a conditional branch (its fall-through path) does not end it either."""
        preds = self.preds(fn)
        if 0 <= idx < len(fn.insns) and fn.insns[idx][0] in self.mid and fn.insns[idx][0] != fn.addr:
            return None                         # another function branches into the middle here
        if idx in preds and not _at_join:
            srcs = preds[idx]
            if None in srcs:
                return None
            vals = [self.const_before(fn, k, reg, depth + 1, cross_calls) for k in srcs]
            if idx > 0 and self.falls_through(fn.insns[idx - 1]):
                vals.append(self.const_before(fn, idx, reg, depth + 1, cross_calls, _at_join=True))
            return vals[0] if vals and None not in vals and len(set(vals)) == 1 else None
        j = idx - 1
        while j >= 0:
            if j + 1 != idx and (j + 1 in preds or fn.insns[j + 1][0] in self.mid):
                return self.const_before(fn, j + 1, reg, depth + 1, cross_calls)   # a join above: every path
            ia, sz, mn, ops = fn.insns[j]
            if mn.startswith('.'):
                return None
            if cross_calls and (re.match(r'^b(%s)(\.[nw])?$' % COND, mn) or
                                (mn.rstrip('.nw') == 'bl' and reg in CALLEE_SAVED)):
                j -= 1
                continue
            if mn.rstrip('.nw') in ('b', 'bx', 'bl', 'blx') or re.match(r'^b(%s)(\.[nw])?$' % COND, mn):
                return None
            if mn in ('pop', 'ldmia') and reg in regs_in(ops):
                return None
            parts = [p.strip() for p in ops.split(',')]
            if parts and parts[0] == reg:
                base = mn.rstrip('.nw').rstrip('s') if mn not in ('mov', 'movs') else 'mov'
                try:
                    if mn.startswith('ldr') and len(parts) >= 2 and parts[1].startswith('[pc'):
                        m = re.search(r'\[pc, #(\d+)\]', ops)
                        lit = ((ia + 4) & ~3) + (int(m.group(1)) if m else 0)
                        return self.elf.word(lit)
                    if base == 'mov' and len(parts) == 2:
                        if parts[1].startswith('#'):
                            return imm(parts[1]) & 0xFFFFFFFF
                        return self.const_before(fn, j, parts[1], depth + 1, cross_calls)
                    if mn in ('lsls', 'lsrs') and len(parts) == 3 and parts[2].startswith('#'):
                        v = self.const_before(fn, j, parts[1], depth + 1, cross_calls)
                        if v is None:
                            return None
                        return ((v << imm(parts[2])) if mn == 'lsls' else (v >> imm(parts[2]))) & 0xFFFFFFFF
                    if mn == 'negs' and len(parts) == 2:
                        v = self.const_before(fn, j, parts[1], depth + 1, cross_calls)
                        return None if v is None else (-v) & 0xFFFFFFFF
                    if mn in ('adds', 'subs') and len(parts) == 3 and parts[2].startswith('#'):
                        v = self.const_before(fn, j, parts[1], depth + 1, cross_calls)   # adds rd, rn, #imm
                        if v is None:
                            return None
                        return (v + imm(parts[2]) if mn == 'adds' else v - imm(parts[2])) & 0xFFFFFFFF
                    if mn in ('adds', 'subs') and len(parts) == 2 and parts[1].startswith('#'):
                        v = self.const_before(fn, j, parts[0], depth + 1, cross_calls)
                        if v is None:
                            return None
                        return (v + imm(parts[1]) if mn == 'adds' else v - imm(parts[1])) & 0xFFFFFFFF
                except ValueError:
                    return None
                return None
            j -= 1
        return None

    def table_at(self, fn, tb, n_max=1024):
        out, k = [], 0
        while k < n_max:
            v = self.elf.word(tb + 4 * k)
            if v is None or not (fn.lo <= (v & ~1) < fn.end):   # entries: with or without bit 0
                break
            out.append(v & ~1)
            k += 1
        return out

    def table_targets(self, fn, idx, reg):
        """Jump table: mov pc, reg where reg = [rB, rI] (a register-indexed load, GCC's Thumb-1 switch) ->
        in-function targets: the table at the constant base, else every table that a literal of the function
        points to (the base was spilled to the stack); [] = a switch whose table was not found (its code is
        then walked as unreached code); None = not a switch."""
        j = idx - 1
        while j >= max(0, idx - 6):
            ia, sz, mn, ops = fn.insns[j]
            parts = [p.strip() for p in ops.split(',')]
            if mn == 'ldr' and parts and parts[0] == reg:
                m = re.match(r'^\[(r\d+|ip|sl|fp), (r\d+|ip|sl|fp)\]$', ', '.join(parts[1:]))
                if not m:
                    return None
                a, b = m.groups()
                for base, index in ((a, b), (b, a)):
                    tb = self.const_before(fn, j, base)
                    if tb is not None:
                        targets = self.table_at(fn, tb, self.table_bound(fn, j, base, index))
                        if targets:
                            return targets
                out = []
                for _, v in fn.words:
                    out.extend(self.table_at(fn, v))
                if not out:
                    self.notes.append('%s: switch at 0x%08x: table not found (its code walked as unreached code)'
                                      % (fn.name, ia))
                return out
            j -= 1
        return None

    def table_bound(self, fn, j, base, index):
        """Entries of the switch table loaded at fn.insns[j]: GCC guards the index with `cmp rI, #N` and
        `bhi` (N + 1 entries) or `bcs` / `bhs` (N entries) in the straight-line code above the load (M3
        final-review fixes, §15.20: without the bound the walk read on into the next .rodata object, and a
        const struct holding the function's own address, rm_backend_t after be_post's table, became a case
        that re-entered the prologue: a false "loop that pushes"). 1024 when no guard is found."""
        # Recognise only the emitted Thumb-1 sequence. An unrelated nearby
        # comparison or a path entering after the guard cannot bound this load.
        if j < 4 or base == index:
            return 1024
        preds = self.preds(fn)
        if any(k in preds or fn.insns[k][0] in self.mid for k in range(j - 3, j + 1)):
            return 1024
        cmp, branch, load, shift = fn.insns[j - 4:j]
        if load[2] == 'lsls':
            load, shift = shift, load
        if load[2] != 'ldr' or not load[3].startswith(base + ', [pc,'):
            return 1024
        if shift[2:] != ('lsls', f'{index}, {index}, #2'):
            return 1024
        m = re.fullmatch(rf'{index}, #(\d+)', cmp[3])
        cond = branch[2].split('.')[0]
        if cmp[2] != 'cmp' or not m or cond not in ('bhi', 'bcs', 'bhs'):
            return 1024
        return int(m.group(1)) + (cond == 'bhi')

    def popped_lr(self, fn, idx, reg):
        """True if `reg` was last written by a pop in the straight-line code before fn.insns[idx]."""
        j = idx - 1
        while j >= 0:
            ia, sz, mn, ops = fn.insns[j]
            base = mn.split('.')[0]
            if base == 'pop':
                if reg in regs_in(ops):
                    return True
            elif base in ('b', 'bl', 'blx', 'bx') or re.match(r'^b(%s)$' % COND, base) or mn.startswith('.'):
                return False
            else:
                parts = [p.strip() for p in ops.split(',')]
                if parts and parts[0] == reg:
                    return False
            j -= 1
        return False

    def declared(self, fn):
        """Declared indirect targets of fn: list of ('fn', Fn) / ('ext', name, bytes)."""
        out = []
        decl = None
        for f in (fn, getattr(fn, 'host', None)):
            if f is None or decl is not None:
                continue
            ff = self.elf.funcfile.get(f.addr)
            if ff and (f.name + '@' + ff) in self.cfg.edges:
                decl = self.cfg.edges[f.name + '@' + ff]
            elif f.name in self.cfg.edges:
                decl = self.cfg.edges[f.name]
        decl = decl or []
        for t in decl:
            opt = t.startswith('?')
            t = t.lstrip('?')
            if t == '-':
                out.append(('none',))
                continue
            if t.startswith('~'):
                if t[1:] not in self.cfg.externs:
                    self.fail('edge %s -> %s: no `extern %s <bytes>`' % (fn.name, t, t[1:]))
                    continue
                out.append(('ext', t[1:], self.cfg.externs[t[1:]]))
            elif t.startswith('@range:'):
                fl = self.range_fns(t)
                if fl is None:
                    self.fail('edge %s -> %s: needs @range:<start symbol>:<end symbol> present in the ELF' % (fn.name, t))
                    continue
                out.extend(('fn', f) for f in fl)
            elif t.startswith('@obj:'):
                fl = self.obj_target(t)
                if fl is None:
                    if not opt:
                        self.fail('edge %s -> %s: no such data object' % (fn.name, t))
                    continue
                if not fl and not opt:
                    self.fail('edge %s -> %s: no function pointer in it' % (fn.name, t))
                out.extend(('fn', f) for f in fl)
            else:
                fl = self.lookup_all(t)
                if not fl:
                    if not opt:
                        self.fail('edge %s -> %s: no such function' % (fn.name, t))
                    continue
                out.extend(('fn', f) for f in fl)
        return out

    def obj_target(self, t):
        """@obj:SYM or @obj:SYM@file.c -> the function pointers in those data objects (None: no object)."""
        sym, _, file = t[5:].partition('@')
        hits = [a for a, (n, nm) in self.elf.objs.items() if nm == sym and (not file or self.elf.objfile.get(a) == file)]
        if not hits:
            return None
        out = []
        for a in hits:
            out.extend(self.obj_fns(a, 2, set()))
        return out

    def range_fns(self, t):
        """@range:A:B -> every function pointer word in [A, B) (linker tables: __preinit_array_start ..)."""
        try:
            _, a, b = t.split(':')
        except ValueError:
            return None
        lo, hi = self.elf.syms.get(a), self.elf.syms.get(b)
        if lo is None or hi is None:
            return None
        out = []
        for x in range(lo, hi, 4):
            v = self.elf.word(x)
            f = self.fn_of(v) if v is not None else None
            if f is not None:
                out.append(f)
        return out

    def obj_fns(self, addr, depth, seen):
        out = []
        if addr not in self.elf.objs or addr in seen or depth == 0:
            return out
        seen.add(addr)
        size, _ = self.elf.objs[addr]
        for off in range(0, size - 3, 4):
            v = self.elf.word(addr + off)
            if v is None:
                continue
            f = self.fn_of(v)
            if f is not None:
                out.append(f)
            else:
                o = self.elf.obj_containing(v)
                if o is not None:
                    out.extend(self.obj_fns(o, depth - 1, seen))
        return out

    def pointers_near(self, fn):
        out = []
        for _, v in fn.words:
            f = self.fn_of(v)
            if f is not None:
                out.append(f)
            else:
                o = self.elf.obj_containing(v)
                if o is not None:
                    out.extend(self.obj_fns(o, 2, set()))
        return out

    # ---- per-function walk ----
    def frame(self, fn):
        if fn.addr in self.frames:
            return self.frames[fn.addr]
        ins = fn.insns
        idx_of = {a: i for i, (a, _, _, _) in enumerate(ins)}
        off = [None] * len(ins)
        sps = [None] * len(ins)  # per instruction: the SP copies valid on EVERY path into it {reg: offset}
        calls = []
        first = idx_of.get(fn.addr, 0)
        work = [(first, 0, {})] if ins else []   # (index, offset, SP copies of this path)
        maxoff, fall_off = 0, None
        while True:
            while work:
                i, o, sc = work.pop()
                while i is not None and i < len(ins):
                    if off[i] is not None:
                        # a join: walk on with the larger offset and only the copies both paths agree on
                        merged = {r: v for r, v in sps[i].items() if sc.get(r) == v}
                        if off[i] >= o and len(merged) == len(sps[i]):
                            break
                        o, sc = max(o, off[i]), merged
                    if o > OFFSET_CAP:
                        self.fail('%s: stack offset above %d B at 0x%08x (a loop that pushes?)'
                                  % (fn.name, OFFSET_CAP, ins[i][0]))
                        return self.frames.setdefault(fn.addr, (maxoff, calls, fall_off))
                    off[i], sps[i] = o, sc
                    maxoff = max(maxoff, o)
                    i, o, sc = self.step(fn, ins, idx_of, i, o, work, calls, sc)
                if i is not None and i >= len(ins):        # runs off the end: into the next label
                    fall_off = o if fall_off is None else max(fall_off, o)
            # unreached real instructions: walk them from the largest offset seen (conservative), no SP copy
            todo = [i for i in range(first, len(ins)) if off[i] is None and not ins[i][2].startswith('.')
                    and ins[i][2] != 'nop']
            if not todo:
                break
            self.seeded.add(fn.name)
            work.append((todo[0], maxoff, {}))
        # a store over the saved lr makes `pop {.., pc}` an indirect jump (the SDK's *_shim_on_use_helper:
        # str r0, [sp, #12]; pop {r0, r1, r2, pc}). Offsets are entry-relative: push {.., lr} at offset o puts
        # lr at o + 4; str rX, [sp, #k] at offset o writes o - k.
        lr_slots = {off[i] + 4 for i, (_, _, m, op) in enumerate(ins)
                    if off[i] is not None and m.split('.')[0] == 'push' and 'lr' in regs_in(op)}
        if lr_slots and any(off[i] is not None and m.split('.')[0] == 'str' and
                            (lambda g: g is not None and off[i] - int(g.group(1) or 0) in lr_slots)(
                                re.search(r'\[sp(?:, #(\d+))?\]', op))
                            for i, (_, _, m, op) in enumerate(ins)):
            for i, (ia, _, m, op) in enumerate(ins):
                if off[i] is not None and m.split('.')[0] == 'pop' and 'pc' in regs_in(op):
                    calls.append((off[i] - 4 * len(regs_in(op)), 'itail', None, ia))
        self.frames[fn.addr] = (maxoff, calls, fall_off)
        return self.frames[fn.addr]

    def step(self, fn, ins, idx_of, i, o, work, calls, sc):
        """Applies ins[i] at offset o with the path's SP copies sc ({reg: offset}, never changed in place);
        returns (next index or None, offset, SP copies) and queues branch targets with this path's copies."""
        n, o2 = self._step(fn, ins, idx_of, i, o, work, calls, sc)
        ia, sz, mn, ops = ins[i]
        base = mn.split('.')[0]
        parts = [p.strip() for p in ops.split(',')] if ops else []
        if base == 'mov' and len(parts) == 2 and parts[1] == 'sp' and parts[0] != 'sp':
            return n, o2, dict(sc, **{parts[0]: o})
        if base == 'add' and len(parts) == 3 and parts[1] == 'sp' and parts[0] != 'sp' and parts[2].startswith('#'):
            return n, o2, dict(sc, **{parts[0]: o - imm(parts[2])})
        w = written(mn, ops)
        if sc and w & set(sc):
            sc = {r: v for r, v in sc.items() if r not in w}
        return n, o2, sc

    def _step(self, fn, ins, idx_of, i, o, work, calls, spcopy):
        """ins[i] at offset o -> (next index or None, offset); queues branch targets (with the copies spcopy)."""
        ia, sz, mn, ops = ins[i]
        base = mn.split('.')[0]
        parts = [p.strip() for p in ops.split(',')] if ops else []
        nxt = i + 1
        if mn.startswith('.'):
            return None, o                      # data: a path never runs into it
        if base == 'push':
            return nxt, o + 4 * len(regs_in(ops))
        if base == 'pop':
            o2 = o - 4 * len(regs_in(ops))
            if 'pc' in regs_in(ops):
                if not any(m.split('.')[0] == 'push' and 'lr' in regs_in(op) for _, _, m, op in ins):
                    # no push of lr in the function: the popped pc is a stored target, not the return address
                    # (the SDK's table_tail_call: push {r3, r4}; ldr r3, table; str r3, [sp, #4]; pop {r3, pc})
                    calls.append((o2, 'itail', None, ia))
                return None, o2
            return nxt, o2
        if base in ('sub', 'subs') and parts[:1] == ['sp'] and len(parts) == 2 and parts[1].startswith('#'):
            return nxt, o + imm(parts[1])
        if base in ('add', 'adds') and parts[:1] == ['sp'] and len(parts) == 2 and parts[1].startswith('#'):
            return nxt, o - imm(parts[1])
        if base in ('sub', 'add') and parts[:2] == ['sp', 'sp'] and len(parts) == 3 and parts[2].startswith('#'):
            return nxt, o + (imm(parts[2]) if base == 'sub' else -imm(parts[2]))
        if base == 'add' and parts[:1] == ['sp'] and len(parts) == 2:
            v = self.const_before(fn, i, parts[1])
            if v is None:
                self.fail('%s: add sp, %s at 0x%08x: the register is not a constant (unbounded SP write)'
                          % (fn.name, parts[1], ia))
                return nxt, o
            sv = v - (1 << 32) if v & 0x80000000 else v
            return nxt, o - sv
        if base in ('mov', 'add') and len(parts) >= 2 and parts[1] == 'sp' and parts[0] != 'sp':
            return nxt, o                       # an SP copy (recorded by step)
        if base == 'mov' and parts[:1] == ['sp'] and len(parts) == 2:
            if parts[1] in spcopy:
                return nxt, spcopy[parts[1]]
            self.fail('%s: mov sp, %s at 0x%08x: not a copy of sp (unbounded SP write)' % (fn.name, parts[1], ia))
            return nxt, o
        if parts[:1] == ['sp'] or base in ('msr',) and parts and parts[0] in ('msp', 'psp', 'MSP', 'PSP') or \
                (base in ('ldmia', 'stmia') and parts and parts[0].startswith('sp')):
            self.fail('%s: unsupported SP write at 0x%08x: %s %s' % (fn.name, ia, mn, ops))
            return nxt, o
        if base in ('udf', 'bkpt'):
            return None, o
        if base == 'bl':
            t = TARGET.match(ops)
            if t:
                ta = int(t.group(1), 16)
                if fn.lo <= ta < fn.end and ta in idx_of and ta != fn.lo:
                    # GCC's Thumb-1 far jump: a bl to a label of the same function is a branch (lr was saved by
                    # the prologue); it does not return here
                    work.append((idx_of[ta], o, {r: v for r, v in spcopy.items() if r != 'lr'}))
                    return None, o
                calls.append((o, 'bl', ta, ia))
            return nxt, o
        if base == 'b' or re.match(r'^b(%s)$' % COND, base):
            t = TARGET.match(ops)
            cond = base != 'b'
            if t:
                ta = int(t.group(1), 16)
                if fn.lo <= ta < fn.end and ta in idx_of:
                    work.append((idx_of[ta], o, spcopy))
                else:
                    calls.append((o, 'tail', ta, ia))
            return (nxt if cond else None), o
        if base in ('blx', 'bx') or (base in ('mov', 'ldr') and parts[:1] == ['pc']):
            reg = parts[-1] if base in ('blx', 'bx', 'mov') else None
            if base == 'bx' and reg == 'lr':
                return None, o
            is_call = base == 'blx'
            if base == 'mov' and reg is not None:
                tt = self.table_targets(fn, i, reg)
                if tt is not None:
                    for a in tt:
                        if a in idx_of:
                            work.append((idx_of[a], o, spcopy))
                    return None, o
            if base == 'bx' and self.popped_lr(fn, i, reg):
                return None, o                  # pop {rX} of the saved lr, then bx rX: a return (varargs epilogue)
            v = self.const_before(fn, i, reg) if reg else None
            if v is not None and self.fn_of(v) is not None:
                calls.append((o, 'call' if is_call else 'tail', v & ~1, ia))
                self.const_calls.add((fn.addr, v & ~1))     # a literal used as a call target, not a pointer
            else:
                calls.append((o, 'icall' if is_call else 'itail', None, ia))
            return (nxt if is_call else None), o
        return nxt, o

    # ---- depth over the call graph ----
    def depth(self, fn, state=()):
        """(worst depth in bytes from fn's entry SP, chain [(name, offset at the call)]); None when a declared
        recursion bound prunes this entry. `state`: ((name, times active on this path), ...) for the functions
        with a `recursion` bound."""
        bound = self.cfg.recursion.get(fn.name)
        if bound is not None:
            cnt = dict(state).get(fn.name, 0) + 1
            if cnt > bound:
                return None
            state = tuple(sorted(dict(state, **{fn.name: cnt}).items()))
        key = (fn.addr, state)
        if key in self.memo:
            return self.memo[key]
        if fn.addr in self.active:
            seg = self.active[self.active.index(fn.addr):]
            if not any(self.fns[a].name in self.cfg.recursion for a in seg):
                cyc = [self.fns[a].name for a in seg] + [fn.name]
                self.fail('recursion: ' + ' -> '.join(cyc) + ' (no `recursion` bound declared on it)')
                return 0, [(fn.name, 0)]
        self.active.append(fn.addr)
        self.walked.add(fn.addr)
        maxoff, calls, fall_off = self.frame(fn)
        best, chain = maxoff, [(fn.name, maxoff)]
        for o, kind, ta, ia in calls:
            targets = []
            if kind in ('bl', 'tail', 'call'):
                f = self.fns.get(ta)
                if f is not None and self.prune_terminal and self.is_terminal(f.name):
                    continue
                if f is None:
                    host = max((a for a in self.fns if a <= ta), default=None)
                    if host is not None and ta < self.fns[host].end:
                        f = self.entry_at(self.fns[host], ta)
                    else:
                        self.fail('%s: call at 0x%08x to 0x%08x: no code there' % (fn.name, ia, ta))
                        continue
                targets.append(('fn', f))
            else:
                self.indirect_sites.setdefault(fn.name, set()).add(ia)
                d = self.declared(fn)
                if not d:
                    near = sorted({f.name for f in self.pointers_near(fn)})
                    self.fail('unknown edge: %s at 0x%08x (%s): no `edge %s -> ...` declared%s'
                              % (fn.name, ia, 'indirect call' if kind == 'icall' else 'indirect jump', fn.name,
                                 ('; pointers near it: ' + ' '.join(near[:12])) if near else ''))
                    continue
                if d == [('none',)]:
                    n_ind = len({c[3] for c in calls if c[1] in ('icall', 'itail')})
                    if n_ind > 1:
                        self.fail('edge %s -> -: declares no target, but %s has %d indirect sites (`-` covers '
                                  'exactly one; declare the targets of the others)' % (fn.name, fn.name, n_ind))
                targets.extend(d)
            for t in targets:
                if t[0] == 'none':
                    continue
                if t[0] == 'ext':
                    r = t[2], [('~' + t[1], t[2])]
                elif self.prune_terminal and self.is_terminal(t[1].name):
                    continue
                else:
                    r = self.depth(t[1], state)
                if r is None:
                    continue
                if o + r[0] > best:
                    best, chain = o + r[0], [(fn.name, o)] + r[1]
        # fall-through into the next label (a GLOBAL assembler label: irq_handler_chain_*)
        if fall_off is not None and fn.next is not None and fn.next.addr == fn.end and \
                fn.next.addr not in self.elf.funcs:
            r = self.depth(fn.next, state)
            if r is not None and max(fall_off, 0) + r[0] > best:
                best, chain = max(fall_off, 0) + r[0], [(fn.name, max(fall_off, 0))] + r[1]
        self.active.pop()
        self.memo[key] = (best, chain)
        return best, chain

    def lookup_all(self, name):
        """Every function (or inner assembler label) called `name`; `name@file.c` keeps only the LOCAL
        (static) ones of that source file."""
        nm, _, file = name.partition('@')
        out = list(self.by_name.get(nm, []))
        if not out and nm in self.inner:
            out = [self.entry_at(h, a) for h, a in self.inner[nm]]
        if file:
            out = [f for f in out if self.elf.funcfile.get(f.addr) == file]
        return out

    def lookup(self, name):
        """The one function called `name` (None if absent; a failure if it is ambiguous)."""
        out = self.lookup_all(name)
        if len(out) > 1:
            self.fail('%s names %d functions (%s): use name@file.c' % (
                name, len(out), ', '.join(self.elf.funcfile.get(f.addr, '?') for f in out)))
        return out[0] if out else None

    def entry_at(self, host, ta):
        """A pseudo function for a branch into the middle of `host` (assembler)."""
        if ta in self.mid:
            return self.mid[ta]
        nm = [n for n, a in host.inner.items() if a == ta]
        f = Fn(nm[0] if nm else '%s+0x%x' % (host.name, ta - host.addr), ta)
        f.inner = {}
        f.insns, f.words = host.insns, host.words
        f.lo, f.end, f.next = host.lo, host.end, host.next
        f.host = host                       # edges declared on the host apply to its inner entries
        self.mid[ta] = f
        self._cb_memo.clear()               # a new entry in the middle of code: a join const_before must see
        self.fns[ta] = f
        return f


def fmt_chain(chain, limit=14):
    parts = ['%s(+%d)' % (n, o) for n, o in chain]
    if len(parts) > limit:
        parts = parts[:limit // 2] + ['...'] + parts[-limit // 2:]
    return ' > '.join(parts)


def main(argv):
    elf_path, cfg_path, objdump, verbose, listp, prune = None, None, 'arm-none-eabi-objdump', False, False, False
    lists = False
    i = 1
    while i < len(argv):
        a = argv[i]
        if a in ('--config', '--objdump'):
            i += 1
            if i >= len(argv):
                print('stack_depth: %s needs an argument' % a, file=sys.stderr)
                return 2
            if a == '--config':
                cfg_path = argv[i]
            else:
                objdump = argv[i]
        elif a == '-v':
            verbose = True
        elif a == '--list-pointers':
            listp = True
        elif a == '--prune-terminal':
            prune = True
        elif a == '--list-sites':
            lists = True
        elif elf_path is None:
            elf_path = argv[i]
        else:
            print(__doc__, file=sys.stderr)
            return 2
        i += 1
    if elf_path is None or cfg_path is None:
        print(__doc__, file=sys.stderr)
        return 2
    try:
        elf = Elf(elf_path)
        cfg = Config(cfg_path)
        p = subprocess.run([objdump, '-d', elf_path], capture_output=True, text=True)
        if p.returncode != 0:
            raise SetupError('objdump failed: ' + p.stderr.strip())
    except (SetupError, OSError) as e:
        print('stack_depth: ' + str(e), file=sys.stderr)
        return 2
    fns = parse(p.stdout, elf.bounds)
    an = Analyzer(elf, fns, cfg, prune_terminal=prune)

    present = lambda n: an.lookup(n.lstrip('?')) is not None   # noqa: E731
    for group in cfg.oneof:
        hit = [n for n in group if present(n)]
        if len(hit) != 1:
            an.fail('oneof %s: %d present (%s)' % (' '.join(group), len(hit), ' '.join(hit) or 'none'))
    roots_seen = set()
    results = {}            # core -> {'thread': [(depth, name, chain)], 'isr': {prio: [(depth, name, chain)]}}
    for core, name in cfg.threads:
        if not present(name):
            (an.notes if name.startswith('?') else an.failures).append('thread root %s: not in this ELF' % name)
            continue
        f = an.lookup(name.lstrip('?'))
        roots_seen.add(f.addr)
        d, ch = an.depth(f)
        results.setdefault(core, {'thread': [], 'isr': {}})['thread'].append((d, f.name, ch))
    for core, prio, name in cfg.isrs:
        if not present(name):
            (an.notes if name.startswith('?') else an.failures).append('ISR root %s: not in this ELF' % name)
            continue
        f = an.lookup(name.lstrip('?'))
        roots_seen.add(f.addr)
        d, ch = an.depth(f)
        results.setdefault(core, {'thread': [], 'isr': {}})['isr'].setdefault(prio, []).append((d, f.name, ch))

    # function pointers found in walked code: each must be covered
    covered = set(roots_seen)
    for fname, tl in cfg.edges.items():
        for t in tl:
            t = t.lstrip('?')
            if t.startswith('@obj:'):
                covered.update(f.addr for f in (an.obj_target(t) or []))
            elif t.startswith('@range:'):
                covered.update(f.addr for f in (an.range_fns(t) or []))
            elif not t.startswith('~') and t != '-':
                covered.update(f.addr for f in an.lookup_all(t))
    for n in cfg.nocall:
        fl = an.lookup_all(n)
        if fl:
            covered.update(f.addr for f in fl)
        else:
            an.notes.append('nocall %s: not in this ELF' % n)
    found = {}
    for a in sorted(an.walked):
        fn = an.fns[a]
        for f in an.pointers_near(fn):
            if (fn.addr, f.addr) not in an.const_calls:
                found.setdefault(f.addr, set()).add(fn.name)
    # weakref: the pointer is a NULL test of a weak symbol; covered only if each holder calls it by bl
    direct = {}             # fn addr -> set of directly called addresses
    for a in an.walked:
        direct[a] = {ta for o, kind, ta, ia in an.frame(an.fns[a])[1] if kind in ('bl', 'tail', 'call')}
    for n in cfg.weakref:
        fl = an.lookup_all(n)
        if not fl:
            an.notes.append('weakref %s: not in this ELF' % n)
        for f in fl:
            holders = [h for h in found.get(f.addr, ()) if an.by_name.get(h)]
            bad = [h for h in holders if not any(f.addr in direct.get(x.addr, ()) for x in an.by_name[h])]
            if bad:
                an.fail('weakref %s: its address is held by %s, which never calls it directly (an indirect '
                        'use needs an edge)' % (n, ', '.join(sorted(bad))))
            else:
                covered.add(f.addr)
    for a, where in sorted(found.items()):
        if a not in covered:
            an.fail('function pointer not covered: %s (taken in %s): declare an edge to it, a root, or nocall'
                    % (an.fns[a].name, ', '.join(sorted(where)[:4])))
    if listp:
        print('  function pointers found in walked code (%d):' % len(found))
        for a, where in sorted(found.items(), key=lambda x: an.fns[x[0]].name):
            print('    %-36s in %s' % (an.fns[a].name, ', '.join(sorted(where)[:6])))

    if lists:
        sites, declk = {}, {}
        for a in an.walked:
            fn = an.fns[a]
            for o, kind, ta, ia in an.frame(fn)[1]:
                if kind in ('icall', 'itail'):
                    sites.setdefault(fn.name, set()).add(ia)
                    declk.setdefault(fn.name, [k for g in (fn, getattr(fn, 'host', fn))     # as declared()
                                               for k in (g.name + '@' + an.elf.funcfile.get(g.addr, ''), g.name)])
        where = {}
        allsites = sorted({ia for v in sites.values() for ia in v})
        a2l = objdump[:-len('objdump')] + 'addr2line' if objdump.endswith('objdump') else 'addr2line'
        try:
            q = subprocess.run([a2l, '-e', elf_path] + ['0x%x' % x for x in allsites], capture_output=True, text=True)
            where = dict(zip(allsites, [l.rsplit('/', 1)[-1].split(' (')[0] for l in q.stdout.splitlines()]))
        except OSError:
            pass
        print('  indirect sites in walked code (%d):' % len(allsites))
        for name in sorted(sites):
            decl = ' '.join(next((an.cfg.edges[k] for k in declk[name] if k in an.cfg.edges), [])) or '(undeclared)'
            for ia in sorted(sites[name]):
                print('    %-36s 0x%08x %-28s -> %s' % (name, ia, where.get(ia, '?'), decl))

    ok_all = True
    for core in sorted(set(list(results) + list(cfg.limits))):
        r = results.get(core, {'thread': [], 'isr': {}})
        lim = cfg.limits.get(core)
        th = max(r['thread'], default=(0, '-', []))
        for d, n, ch in sorted(r['thread'], reverse=True):
            print('  core%d thread %-28s %5d B  %s' % (core, n, d, fmt_chain(ch) if verbose else ''))
        total = th[0]
        nest = []
        for prio in sorted(r['isr'], reverse=True):      # lowest urgency first
            lv = max(r['isr'][prio])
            for d, n, ch in sorted(r['isr'][prio], reverse=True):
                print('  core%d isr 0x%02x %-25s %5d B (+%d exception frame)  %s'
                      % (core, prio, n, d, EXC_FRAME, fmt_chain(ch) if verbose else ''))
            total += EXC_FRAME + lv[0]
            nest.append('0x%02x %s %d' % (prio, lv[1], EXC_FRAME + lv[0]))
        within = lim is None or total <= lim
        ok_all &= within
        print('stack_depth: core%d worst %d B = thread %s %d%s <= %s? %s'
              % (core, total, th[1], th[0], ''.join(' + [%s]' % x for x in nest),
                 lim if lim is not None else '(no limit)', 'OK' if within else 'OVER'))
        if not within:
            an.failures.append('core%d: worst case %d B > limit %d B' % (core, total, lim))
    if verbose:
        print('  functions walked: %d; indirect sites resolved by declaration: %d; code reached by no path '
              '(walked at the largest offset): %s' % (len(an.walked), sum(len(v) for v in an.indirect_sites.values()),
                                                      ' '.join(sorted(an.seeded)) or 'none'))
    for n in an.notes:
        print('  note: ' + n)
    for f in an.failures:
        print('  FAIL: ' + f)
    ok = ok_all and not an.failures
    print('stack_depth: %s: %s (%d failure(s))' % (elf_path, 'OK' if ok else 'FAILED', len(an.failures)))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
