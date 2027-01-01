#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 rf2040 contributors
"""pioasm_lite: a small, independent assembler for the RP2040 (PIO version 0)
instruction set, accepting a subset of the pioasm .pio language and emitting a
C header in the same layout as the Pico SDK's `pioasm -o c-sdk`.

Usage:  pioasm_lite.py [-o c-sdk|hex] [-v 0] [-p opt] input.pio [output.h|-]

Only first-generation PIO (RP2040) is supported. See README-pioasm_lite.md.
"""
import re
import sys

VERSION = "pioasm_lite 1.0"
MAX_INSTRUCTIONS = 32


class AsmError(Exception):
    def __init__(self, msg, line=None):
        Exception.__init__(self, msg)
        self.msg = msg
        self.line = line


# --------------------------------------------------------------------------
# Lexing
# --------------------------------------------------------------------------

KEYWORDS = set("""jmp wait in out push pull mov irq set nop public optional opt
side sideset side_set pin gpio osre pins null pindirs x y pc exec isr osr status
block noblock iffull ifempty rel clear nowait jmppin next prev txrx tx rx txput
txget putget one zero rp2040 rp2350 rxfifo txfifo left right auto manual""".split())

V1_ONLY = {"jmppin", "next", "prev", "rxfifo", "txput", "txget", "putget"}

TOKEN_RE = re.compile(r"""
    (?P<ws>[ \t\r]+)
  | (?P<float>\d*\.\d+)
  | (?P<hex>0[xX][0-9a-fA-F]+)
  | (?P<bin>0[bB][01]+)
  | (?P<int>\d+)
  | (?P<dir>\.[A-Za-z_][A-Za-z0-9_]*)
  | (?P<id>[A-Za-z_][A-Za-z0-9_]*)
  | (?P<op>::|--|−−|!=|>>|<<|[:,\[\]()+\-*/|&^!~<])
""", re.X)

DIRECTIVES = {".program", ".wrap_target", ".wrap", ".word", ".define",
              ".side_set", ".origin", ".lang_opt", ".pio_version",
              ".clock_div", ".fifo", ".mov_status", ".set", ".out", ".in"}


class Tok(object):
    __slots__ = ("kind", "val", "col")

    def __init__(self, kind, val, col):
        self.kind, self.val, self.col = kind, val, col

    def __repr__(self):
        return "%s(%r)" % (self.kind, self.val)


def tokenize(text, lineno):
    toks = []
    pos = 0
    while pos < len(text):
        m = TOKEN_RE.match(text, pos)
        if not m:
            raise AsmError("invalid character: %r" % text[pos], lineno)
        k = m.lastgroup
        s = m.group(k)
        if k == "ws":
            pass
        elif k == "int":
            toks.append(Tok("INT", int(s, 10), pos))
        elif k == "hex":
            toks.append(Tok("INT", int(s, 16), pos))
        elif k == "bin":
            toks.append(Tok("INT", int(s, 2), pos))
        elif k == "float":
            toks.append(Tok("FLOAT", float(s), pos))
        elif k == "dir":
            low = s.lower()
            if low not in DIRECTIVES:
                raise AsmError("unknown directive %s" % s, lineno)
            toks.append(Tok(low, s, pos))
        elif k == "id":
            low = s.lower()
            if low == "one":
                toks.append(Tok("INT", 1, pos))
            elif low == "zero":
                toks.append(Tok("INT", 0, pos))
            elif low in KEYWORDS:
                if low in ("opt",):
                    low = "optional"
                if low in ("sideset", "side_set"):
                    low = "side"
                toks.append(Tok(low, s, pos))
            else:
                toks.append(Tok("ID", s, pos))
        else:
            if s == "−−":
                s = "--"
            if s == "~":
                s = "!"
            toks.append(Tok(s, s, pos))
        pos = m.end()
    return toks


def preprocess(src):
    """Strip comments, extract '% fmt { ... %}' blocks.

    Returns a list of items: ("line", lineno, text) or
    ("code", lineno, fmt, text)."""
    out = []
    lines = src.split("\n")
    i = 0
    in_c_comment = False
    while i < len(lines):
        raw = lines[i]
        lineno = i + 1
        i += 1
        # block comments (may span lines)
        buf = ""
        pos = 0
        code_start = None
        while pos < len(raw):
            if in_c_comment:
                end = raw.find("*/", pos)
                if end < 0:
                    pos = len(raw)
                else:
                    in_c_comment = False
                    pos = end + 2
                continue
            c = raw[pos]
            if raw.startswith("//", pos) or c == ";":
                break
            if raw.startswith("/*", pos):
                in_c_comment = True
                pos += 2
                continue
            if c == "%":
                m = re.match(r"%[ \t\r]*([^%\n]+?)[ \t\r]*\{", raw[pos:])
                if m:
                    code_start = (m.group(1).strip(), pos + m.end())
                    break
            buf += c
            pos += 1
        if code_start is not None:
            if buf.strip():
                out.append(("line", lineno, buf))
            fmt = code_start[0]
            content = []
            first = raw[code_start[1]:]
            cur = first
            while True:
                idx = cur.find("%}")
                if idx >= 0:
                    pre = cur[:idx]
                    if pre.strip():
                        content.append(pre)
                    break
                if cur.strip():
                    content.append(cur)
                if i >= len(lines):
                    raise AsmError("unterminated code block (missing '%}')", lineno)
                cur = lines[i].rstrip("\r")
                i += 1
            out.append(("code", lineno, fmt, "".join(c + "\n" for c in content)))
            continue
        out.append(("line", lineno, buf))
    return out


# --------------------------------------------------------------------------
# Expressions
# --------------------------------------------------------------------------

def s32(v):
    v &= 0xffffffff
    return v - (1 << 32) if v & 0x80000000 else v


BINOPS = {
    "<<": (2, lambda a, b: s32(a << b) if 0 <= b < 32 else 0),
    ">>": (2, lambda a, b: s32(a >> b) if 0 <= b < 32 else 0),
    "+": (3, lambda a, b: s32(a + b)),
    "-": (3, lambda a, b: s32(a - b)),
    "*": (4, lambda a, b: s32(a * b)),
    "/": (4, None),
    "&": (5, lambda a, b: a & b),
    "|": (5, lambda a, b: a | b),
    "^": (5, lambda a, b: a ^ b),
}
# NOTE: pioasm gives & | ^ the tightest binding, then * /, then + -, then
# shifts, then the unary '::' (bit reverse) loosest. Reproduced here.
PREC_NEG = 3
PREC_REV = 1


class Symbol(object):
    def __init__(self, name, node, is_label, public, line):
        self.name, self.node, self.is_label = name, node, is_label
        self.public, self.line = public, line
        self.resolving = False


class Program(object):
    def __init__(self, name, line, glob=None):
        self.name = name
        self.line = line
        self.glob = glob
        self.symbols = {}
        self.ordered = []
        self.instrs = []
        self.sideset_node = None
        self.sideset_opt = False
        self.sideset_pindirs = False
        self.sideset_line = None
        self.sideset_bits = 0           # including opt bit
        self.sideset_max = 0
        self.delay_max = 31
        self.origin = None
        self.wrap = None
        self.wrap_target = None
        self.code_blocks = []
        self.used_gpio_ranges = 0
        self.pio_version = 0
        self.in_cfg = None
        self.out_cfg = None
        self.set_count = None
        self.clock_div = None
        self.fifo = "txrx"
        self.mov_status = None

    def lookup(self, name):
        s = self.symbols.get(name)
        if s is None and self.glob is not None:
            s = self.glob.symbols.get(name)
        return s

    def add_symbol(self, sym):
        old = self.lookup(sym.name)
        if old is not None:
            kind = "label" if old.is_label else "value"
            if sym.is_label != old.is_label:
                raise AsmError("'%s' was already defined as a %s at line %d"
                               % (sym.name, kind, old.line), sym.line)
            raise AsmError("%s '%s' was already defined at line %d"
                           % (kind, sym.name, old.line), sym.line)
        self.symbols[sym.name] = sym
        self.ordered.append(sym)

    # --- evaluation -----------------------------------------------------
    def ev(self, node):
        t = node[0]
        if t == "int":
            return node[1]
        if t == "name":
            sym = self.lookup(node[1])
            if sym is None:
                raise AsmError("undefined symbol '%s'" % node[1], node[2])
            if sym.resolving:
                raise AsmError("circular dependency in definition of '%s'" % node[1], node[2])
            sym.resolving = True
            try:
                return self.ev(sym.node)
            finally:
                sym.resolving = False
        if t == "neg":
            return s32(-self.ev(node[1]))
        if t == "rev":
            v = self.ev(node[1]) & 0xffffffff
            return s32(int("{:032b}".format(v)[::-1], 2))
        if t == "bin":
            op, a, b = node[1], self.ev(node[2]), self.ev(node[3])
            if op == "/":
                if b == 0:
                    raise AsmError("division by zero", node[4])
                q = abs(a) // abs(b)
                return s32(q if (a < 0) == (b < 0) else -q)
            return BINOPS[op][1](a, b)
        raise AsmError("internal error: bad expression", None)

    def node_line(self, node):
        return node[-1] if isinstance(node[-1], int) else None


# --------------------------------------------------------------------------
# Parsing
# --------------------------------------------------------------------------

class Parser(object):
    """Parses the tokens of one logical line."""

    def __init__(self, toks, lineno):
        self.t = toks
        self.i = 0
        self.line = lineno

    def peek(self, k=0):
        j = self.i + k
        return self.t[j].kind if j < len(self.t) else None

    def next(self):
        tk = self.t[self.i]
        self.i += 1
        return tk

    def accept(self, kind):
        if self.peek() == kind:
            self.i += 1
            return True
        return False

    def expect(self, kind, what=None):
        if self.peek() != kind:
            raise AsmError("expected %s but found %s" % (what or "'%s'" % kind, self.found()), self.line)
        return self.next()

    def found(self):
        if self.i >= len(self.t):
            return "end of line"
        return "'%s'" % str(self.t[self.i].val)

    def comma(self):
        self.accept(",")

    def v1(self, what):
        raise AsmError("'%s' requires PIO version 1 (RP2350), which pioasm_lite does not support" % what, self.line)

    # expression grammar (see precedence note above)
    def value(self):
        k = self.peek()
        if k == "INT":
            return ("int", self.next().val, self.line)
        if k == "ID":
            return ("name", self.next().val, self.line)
        if k == "(":
            self.next()
            e = self.expression()
            self.expect(")")
            return e
        raise AsmError("expected a value (integer, symbol or parenthesised expression) but found %s" % self.found(), self.line)

    def expression(self, minp=0):
        k = self.peek()
        if k == "-":
            self.next()
            left = ("neg", self.expression(PREC_NEG + 1), self.line)
        elif k == "::":
            self.next()
            left = ("rev", self.expression(PREC_REV + 1), self.line)
        else:
            left = self.value()
        while True:
            op = self.peek()
            if op not in BINOPS:
                break
            p = BINOPS[op][0]
            if p < minp:
                break
            self.next()
            right = self.expression(p + 1)
            left = ("bin", op, left, right, self.line)
        return left

    def done(self):
        if self.i < len(self.t):
            raise AsmError("unexpected %s" % self.found(), self.line)


class Instr(object):
    def __init__(self, line):
        self.line = line
        self.sideset = None
        self.delay = ("int", 0, line)
        self.has_delay = False
        self.raw = None      # callable(prog) -> (type, arg1, arg2)
        self.word = None


def parse_instruction(p, prog):
    """Parse one instruction (after an optional label). p is positioned at the mnemonic."""
    ins = Instr(p.line)
    first = p.next()
    k = first.kind
    if k == "nop":
        ins.raw = lambda pr: (5, 2, 2)  # mov y, y
    elif k == "jmp":
        cond = 0
        if p.accept("!"):
            if p.accept("x"):
                cond = 1
            elif p.accept("y"):
                cond = 3
            elif p.accept("osre"):
                cond = 7
            else:
                raise AsmError("expected x, y or osre after '!'", p.line)
        elif p.peek() == "x" and p.peek(1) == "--":
            p.next(); p.next(); cond = 2
        elif p.peek() == "y" and p.peek(1) == "--":
            p.next(); p.next(); cond = 4
        elif p.peek() == "x" and p.peek(1) == "!=":
            p.next(); p.next()
            p.expect("y", "'y'")
            cond = 5
        elif p.peek() == "pin":
            p.next(); cond = 6
        p.comma()
        target = p.expression()

        def raw(pr, cond=cond, target=target):
            d = pr.ev(target)
            if d < 0:
                raise AsmError("jmp target address must be positive", p_line)
            if d >= len(pr.instrs):
                raise AsmError("jmp target address %d is beyond the end of the program" % d, p_line)
            return (0, cond, d)
        p_line = p.line
        ins.raw = raw
    elif k == "wait":
        if p.peek() in ("irq", "gpio", "pin", "jmppin", "next", "prev"):
            pol = ("int", 1, p.line)
        else:
            pol = p.value()
        src = p.peek()
        if src == "irq":
            p.next()
            if p.peek() in ("prev", "next"):
                p.v1("irq " + p.peek())
            p.comma()
            num = p.value()
            rel = p.accept("rel")
            kind = 2
        elif src in ("gpio", "pin"):
            p.next(); p.comma()
            num = p.value()
            rel = False
            kind = 0 if src == "gpio" else 1
        elif src == "jmppin":
            p.v1("wait jmppin")
        else:
            raise AsmError("expected irq, gpio or pin but found %s" % p.found(), p.line)
        wl = p.line

        def raw(pr, pol=pol, num=num, rel=rel, kind=kind):
            pv = pr.ev(pol)
            if pv not in (0, 1):
                raise AsmError("'wait' polarity must be 0 or 1", wl)
            n = pr.ev(num)
            if kind == 2:
                if not 0 <= n <= 7:
                    raise AsmError("irq number must be >= 0 and <= 7", wl)
                n |= 0x10 if rel else 0
            elif kind == 0:
                if not 0 <= n <= 31:
                    raise AsmError("absolute GPIO number must be >= 0 and <= 31", wl)
                pr.used_gpio_ranges |= 1 << (n >> 4)
            else:
                if not 0 <= n <= 31:
                    raise AsmError("pin number must be >= 0 and <= 31", wl)
            return (1, (pv << 2) | kind, n)
        ins.raw = raw
    elif k in ("in", "out", "set"):
        tbl = {
            "in": {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 5, "isr": 6, "osr": 7},
            "out": {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6, "exec": 7},
            "set": {"pins": 0, "x": 1, "y": 2, "pindirs": 4},
        }[k]
        d = p.peek()
        if d not in tbl:
            raise AsmError("invalid operand '%s' for %s; expected one of: %s"
                           % (p.t[p.i].val if p.i < len(p.t) else "<end>", k, ", ".join(sorted(tbl))), p.line)
        p.next(); p.comma()
        val = p.value()
        a1 = tbl[d]
        ll = p.line
        mtype = {"in": 2, "out": 3, "set": 7}[k]

        def raw(pr, val=val, a1=a1, k=k, mtype=mtype):
            v = pr.ev(val)
            if k == "set":
                if not 0 <= v <= 31:
                    raise AsmError("'set' value must be >= 0 and <= 31", ll)
                return (mtype, a1, v)
            if not 1 <= v <= 32:
                raise AsmError("'%s' bit count must be >= 1 and <= 32" % k, ll)
            return (mtype, a1, v & 0x1f)
        ins.raw = raw
    elif k == "push":
        iff = p.accept("iffull")
        blk = True
        if p.accept("block"):
            blk = True
        elif p.accept("noblock"):
            blk = False
        a1 = (1 if blk else 0) | (2 if iff else 0)
        ins.raw = lambda pr: (4, a1, 0)
    elif k == "pull":
        ife = p.accept("ifempty")
        blk = True
        if p.accept("block"):
            blk = True
        elif p.accept("noblock"):
            blk = False
        a1 = (1 if blk else 0) | (2 if ife else 0) | 4
        ins.raw = lambda pr: (4, a1, 0)
    elif k == "mov":
        dests = {"pins": 0, "x": 1, "y": 2, "exec": 4, "pc": 5, "isr": 6, "osr": 7}
        srcs = {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 5, "isr": 6, "osr": 7}
        d = p.peek()
        if d == "rxfifo":
            p.v1("mov rxfifo[]")
        if d == "pindirs":
            p.v1("mov pindirs")
        if d not in dests:
            raise AsmError("invalid mov destination %s; expected one of: %s"
                           % (p.found(), ", ".join(sorted(dests))), p.line)
        p.next(); p.comma()
        op = 0
        if p.accept("!"):
            op = 1
        elif p.accept("::"):
            op = 2
        s = p.peek()
        if s == "rxfifo":
            p.v1("mov rxfifo[]")
        if s not in srcs:
            raise AsmError("invalid mov source %s; expected one of: %s"
                           % (p.found(), ", ".join(sorted(srcs))), p.line)
        p.next()
        ins.raw = lambda pr, a1=dests[d], a2=srcs[s] | (op << 3): (5, a1, a2)
    elif k == "irq":
        mod = 0
        if p.peek() in ("prev", "next"):
            p.v1("irq " + p.peek())
        if p.accept("clear"):
            mod = 2
        elif p.accept("wait"):
            mod = 1
        elif p.accept("nowait"):
            mod = 0
        elif p.accept("set"):
            mod = 0
        num = p.value()
        rel = p.accept("rel")
        il = p.line

        def raw(pr, num=num, rel=rel, mod=mod):
            n = pr.ev(num)
            if not 0 <= n <= 7:
                raise AsmError("irq number must be >= 0 and <= 7", il)
            return (6, mod, n | (0x10 if rel else 0))
        ins.raw = raw
    else:
        raise AsmError("unknown instruction or unexpected token '%s'" % first.val, p.line)

    # trailing side/delay in either order
    for _ in range(2):
        if p.peek() == "side" and ins.sideset is None:
            p.next()
            ins.sideset = p.value()
        elif p.peek() == "[" and not ins.has_delay:
            p.next()
            ins.delay = p.expression()
            p.expect("]")
            ins.has_delay = True
    p.done()
    return ins


def encode(ins, prog):
    typ, a1, a2 = ins.raw(prog)
    d = prog.ev(ins.delay)
    if d < 0:
        raise AsmError("instruction delay must be positive", ins.line)
    if d > prog.delay_max:
        if prog.delay_max == 31:
            raise AsmError("instruction delay must be <= 31", ins.line)
        raise AsmError("the instruction delay limit is %d because of the side set specified at line %d"
                       % (prog.delay_max, prog.sideset_line), ins.line)
    ss = 0
    if ins.sideset is not None:
        ss = prog.ev(ins.sideset)
        if ss < 0:
            raise AsmError("side set value must be >=0", ins.line)
        if ss > prog.sideset_max:
            raise AsmError("the maximum side set value is %d based on the configuration%s"
                           % (prog.sideset_max,
                              " specified at line %d" % prog.sideset_line if prog.sideset_line else
                              " (no .side_set directive)"), ins.line)
        ss <<= (5 - prog.sideset_bits)
        if prog.sideset_opt:
            ss |= 0x10
    return (typ << 13) | ((d | ss) << 8) | (a1 << 5) | (a2 & 0x1f)


# --------------------------------------------------------------------------
# Disassembly (for the comments in the generated header)
# --------------------------------------------------------------------------

def disassemble(inst, ss_bits, ss_opt):
    major = (inst >> 13) & 7
    a1 = (inst >> 5) & 7
    a2 = inst & 0x1f
    invalid = False
    if major == 0:
        conds = ["", "!x, ", "x--, ", "!y, ", "y--, ", "x != y, ", "pin, ", "!osre, "]
        op, guts = "jmp", conds[a1] + str(a2)
    elif major == 1:
        s = a1 & 3
        if s == 0:
            g = "gpio, %d" % a2
        elif s == 1:
            g = "pin, %d" % a2
        elif s == 2:
            g = "irq, %d%s" % (a2 & 7, " rel" if a2 & 0x10 else "")
        else:
            invalid = True
            g = ""
        op, guts = "wait", ("1 " if a1 & 4 else "0 ") + g
    elif major == 2:
        srcs = ["pins", "x", "y", "null", "", "status", "isr", "osr"]
        if not srcs[a1]:
            invalid = True
        op, guts = "in", "%s, %d" % (srcs[a1], a2 or 32)
    elif major == 3:
        dsts = ["pins", "x", "y", "null", "pindirs", "pc", "isr", "exec"]
        op, guts = "out", "%s, %d" % (dsts[a1], a2 or 32)
    elif major == 4:
        if a2:
            invalid = True
            op, guts = "", ""
        elif a1 & 4:
            op, guts = "pull", ("ifempty " if a1 & 2 else "") + ("block" if a1 & 1 else "noblock")
        else:
            op, guts = "push", ("iffull " if a1 & 2 else "") + ("block" if a1 & 1 else "noblock")
    elif major == 5:
        dsts = ["pins", "x", "y", "", "exec", "pc", "isr", "osr"]
        srcs = ["pins", "x", "y", "null", "", "status", "isr", "osr"]
        d, s, o = dsts[a1], srcs[a2 & 7], a2 >> 3
        if not d or not s or o == 3:
            invalid = True
        if d == s and o == 0 and (a1 == 1 or a2 == 2):
            op, guts = "nop", ""
        else:
            op, guts = "mov", d + ", " + ("~" if o == 1 else "::" if o == 2 else "") + s
    elif major == 6:
        if a1 & 4:
            invalid = True
            op, guts = "", ""
        else:
            op = "irq"
            guts = ("clear " if a1 & 2 else "wait " if a1 & 1 else "nowait ") + str(a2 & 7)
            if a2 & 0x18 == 0x10:
                guts += " rel"
    else:
        dsts = ["pins", "x", "y", "", "pindirs", "", "", ""]
        if not dsts[a1]:
            invalid = True
        op, guts = "set", "%s, %d" % (dsts[a1], a2)
    if invalid:
        return "reserved"
    delay = (inst >> 8) & 0x1f
    s = op.ljust(7) + guts.ljust(16)
    if ss_bits and (not ss_opt or (delay & 0x10)):
        s += ("side %d" % ((delay & (0xf if ss_opt else 0x1f)) >> (5 - ss_bits))).ljust(7)
    else:
        s += "".ljust(7)
    delay &= (1 << (5 - ss_bits)) - 1
    s += ("[%d]" % delay if delay else "").ljust(4)
    return s.rstrip()


# --------------------------------------------------------------------------
# Top level assembly
# --------------------------------------------------------------------------

class Assembly(object):
    def __init__(self):
        self.glob = Program("<global>", 0)
        self.programs = []
        self.errors = []

    def cur(self, what, line, before_instr=False, allow_global=False):
        if not self.programs:
            if allow_global:
                return self.glob
            raise AsmError("%s is invalid outside of a program" % what, line)
        p = self.programs[-1]
        if before_instr and p.instrs:
            raise AsmError("%s must precede any program instructions" % what, line)
        return p


def parse_symbol_def(p):
    public = False
    if p.accept("public") or p.accept("*"):
        public = True
    tk = p.expect("ID", "a symbol name")
    return tk.val, public


def parse_line(asm, lineno, text):
    if re.match(r"\s*\.lang_opt\b", text, re.I):
        return  # language options for other pioasm back ends; ignored (as c-sdk does)
    toks = tokenize(text, lineno)
    if not toks:
        return
    p = Parser(toks, lineno)
    k = p.peek()

    if k == ".program":
        p.next()
        name = p.expect("ID", "a program name").val
        p.done()
        if any(pr.name == name for pr in asm.programs):
            raise AsmError("program %s already exists" % name, lineno)
        asm.programs.append(Program(name, lineno, asm.glob))
        return
    if k == ".define":
        p.next()
        name, public = parse_symbol_def(p)
        e = p.expression()
        p.done()
        asm.cur(".define", lineno, allow_global=True).add_symbol(Symbol(name, e, False, public, lineno))
        return
    if k == ".origin":
        p.next(); v = p.value(); p.done()
        asm.cur(".origin", lineno, True).origin = (v, lineno)
        return
    if k == ".pio_version":
        p.next()
        t = p.peek()
        if t == "rp2040":
            p.next(); ver = 0
        elif t == "rp2350":
            p.next(); ver = 1
        else:
            ver = p.expect("INT", "0 or rp2040").val
        p.done()
        if ver != 0:
            raise AsmError("only PIO version 0 (rp2040) is supported by pioasm_lite", lineno)
        if asm.programs:
            asm.cur(".pio_version", lineno, True)
        return
    if k == ".side_set":
        p.next()
        v = p.value()
        opt = p.accept("optional")
        pind = p.accept("pindirs")
        p.done()
        pr = asm.cur(".side_set", lineno, True)
        pr.sideset_node, pr.sideset_opt, pr.sideset_pindirs, pr.sideset_line = v, opt, pind, lineno
        return
    if k == ".wrap_target":
        p.next(); p.done()
        pr = asm.cur(".wrap_target", lineno)
        if pr.wrap_target is not None:
            raise AsmError(".wrap_target was already specified at line %d" % pr.wrap_target[1], lineno)
        pr.wrap_target = (len(pr.instrs), lineno)
        return
    if k == ".wrap":
        p.next(); p.done()
        pr = asm.cur(".wrap", lineno)
        if pr.wrap is not None:
            raise AsmError(".wrap was already specified at line %d" % pr.wrap[1], lineno)
        if not pr.instrs:
            raise AsmError(".wrap cannot be placed before the first program instruction", lineno)
        pr.wrap = (len(pr.instrs) - 1, lineno)
        return
    if k == ".word":
        p.next(); v = p.value(); p.done()
        pr = asm.cur("instruction", lineno)
        ins = Instr(lineno)
        ins.word = v
        add_instruction(pr, ins)
        return
    if k == ".lang_opt":
        return  # accepted and ignored (c-sdk output ignores them too)
    if k == ".clock_div":
        p.next()
        t = p.peek()
        if t not in ("INT", "FLOAT"):
            raise AsmError("expected a number after .clock_div", lineno)
        d = float(p.next().val); p.done()
        if d < 1.0 or d >= 65536.0:
            raise AsmError("clock divider must be between 1 and 65535", lineno)
        asm.cur(".clock_div", lineno).clock_div = (int(d), int((d - int(d)) * 256))
        return
    if k == ".fifo":
        p.next()
        t = p.peek()
        if t in ("txrx", "tx", "rx"):
            p.next()
        elif t in V1_ONLY:
            p.v1(t)
        else:
            raise AsmError("expected txrx, tx or rx", lineno)
        p.done()
        asm.cur(".fifo", lineno, True).fifo = t
        return
    if k == ".mov_status":
        p.next()
        t = p.peek()
        if t in ("txfifo", "rxfifo"):
            p.next()
            p.expect("<", "'<'")
            n = p.value(); p.done()
            asm.cur(".mov_status", lineno, True).mov_status = (0 if t == "txfifo" else 1, n, lineno)
            return
        raise AsmError("expected 'txfifo < N' or 'rxfifo < N' (irq set status needs PIO version 1)", lineno)
    if k in (".in", ".out", ".set"):
        p.next()
        cnt = p.value()
        right, autop, thr = True, False, ("int", 32, lineno)
        if k != ".set":
            if p.accept("left"):
                right = False
            elif p.accept("right"):
                right = True
            if p.accept("auto"):
                autop = True
            elif p.accept("manual"):
                autop = False
            if p.peek() is not None:
                thr = p.value()
        p.done()
        pr = asm.cur(k, lineno, True)
        if k == ".set":
            pr.set_count = (cnt, lineno)
        elif k == ".in":
            pr.in_cfg = (cnt, right, autop, thr, lineno)
        else:
            pr.out_cfg = (cnt, right, autop, thr, lineno)
        return
    if k in DIRECTIVES:
        raise AsmError("unsupported directive %s" % toks[0].val, lineno)

    # label and/or instruction
    labels = []
    while True:
        j = 0
        if p.peek() in ("public", "*"):
            j = 1
        if p.peek(j) == "ID" and p.peek(j + 1) == ":":
            public = j == 1
            if public:
                p.next()
            name = p.next().val
            p.next()
            labels.append((name, public))
        else:
            break
    pr = asm.cur("label" if p.peek() is None else "instruction", lineno)
    for name, public in labels:
        pr.add_symbol(Symbol(name, ("int", len(pr.instrs), lineno), True, public, lineno))
    if p.peek() is None:
        return
    ins = parse_instruction(p, pr)
    add_instruction(pr, ins)


def add_instruction(pr, ins):
    if len(pr.instrs) >= MAX_INSTRUCTIONS:
        raise AsmError("program instruction limit of %d instruction(s) exceeded" % MAX_INSTRUCTIONS, ins.line)
    pr.instrs.append(ins)


def finalize(pr):
    """Resolve configuration and encode; returns dict of results."""
    if pr.sideset_node is not None:
        bits = pr.ev(pr.sideset_node)
        if bits < 0:
            raise AsmError("number of side set bits must be positive", pr.sideset_line)
        pr.sideset_max = (1 << bits) - 1
        if pr.sideset_opt:
            bits += 1
        pr.sideset_bits = bits
        if bits > 5:
            raise AsmError("maximum number of side set bits with optional is 4" if pr.sideset_opt
                           else "maximum number of side set bits is 5", pr.sideset_line)
        pr.delay_max = (1 << (5 - bits)) - 1
    for ins in pr.instrs:
        if pr.sideset_node is not None and not pr.sideset_opt and ins.sideset is None:
            raise AsmError("instruction requires 'side' to specify side set value because non optional "
                           "sideset was specified for the program at line %d" % pr.sideset_line, ins.line)
    words = []
    for ins in pr.instrs:
        if ins.word is not None:
            v = pr.ev(ins.word)
            if not 0 <= v <= 0xffff:
                raise AsmError(".word value must be a positive 16 bit value", ins.line)
            words.append(v)
        else:
            words.append(encode(ins, pr))
    n = len(pr.instrs)
    wrap = pr.wrap[0] if pr.wrap else max(n - 1, 0)
    wt = 0
    if pr.wrap_target:
        wt = pr.wrap_target[0]
        if wt >= n:
            raise AsmError(".wrap_target cannot be placed after the last program instruction", pr.wrap_target[1])
    origin = -1
    if pr.origin:
        origin = pr.ev(pr.origin[0])
        if not 0 <= origin <= 31:
            raise AsmError(".origin must be between 0 and 31", pr.origin[1])
    cfg = {}
    for key, c in (("in", pr.in_cfg), ("out", pr.out_cfg)):
        if c:
            cnt = pr.ev(c[0])
            lo = 1 if key == "in" else 0
            if not lo <= cnt <= 32:
                raise AsmError("%s pin count should be >= %d and <= 32" % (key, lo), c[4])
            thr = pr.ev(c[3])
            if not 1 <= thr <= 32:
                raise AsmError("threshold should be >= 1 and <= 32", c[4])
            cfg[key] = (cnt, c[1], c[2], thr)
    if pr.set_count:
        sc = pr.ev(pr.set_count[0])
        if not 0 <= sc <= 5:
            raise AsmError("set pin count should be >= 0 and <= 5", pr.set_count[1])
        cfg["set"] = sc
    if pr.mov_status:
        cfg["mov_status"] = (pr.mov_status[0], pr.ev(pr.mov_status[1]))
    pub = []
    for s in pr.ordered:
        if s.public:
            pub.append((s.name, pr.ev(s.node), s.is_label))
    return dict(words=words, wrap=wrap, wrap_target=wt, origin=origin, cfg=cfg, pub=pub)


def assemble(src, source_name="<input>"):
    """Assemble source text; returns (asm, [results]) or raises list of errors."""
    asm = Assembly()
    errors = []
    try:
        items = preprocess(src)
    except AsmError as e:
        raise_errors([e])
    for it in items:
        try:
            if it[0] == "line":
                parse_line(asm, it[1], it[2])
            else:
                pr = asm.cur("code block", it[1])
                pr.code_blocks.append((it[2] or "c-sdk", it[3]))
        except AsmError as e:
            errors.append(e)
    results = []
    if not errors:
        for pr in asm.programs:
            try:
                results.append(finalize(pr))
            except AsmError as e:
                errors.append(e)
        try:
            asm.glob_pub = [(s.name, asm.glob.ev(s.node), s.is_label)
                            for s in asm.glob.ordered if s.public]
        except AsmError as e:
            errors.append(e)
    if errors:
        raise_errors(errors)
    return asm, results


class AsmErrors(Exception):
    def __init__(self, errs):
        Exception.__init__(self, "assembly failed")
        self.errs = errs


def raise_errors(errs):
    raise AsmErrors(errs)


# --------------------------------------------------------------------------
# c-sdk output
# --------------------------------------------------------------------------

def emit_symbols(out, prefix, syms):
    vals = [s for s in syms if not s[2]]
    for name, v, _ in vals:
        out.append("#define %s%s %d\n" % (prefix, name, v))
    if vals:
        out.append("\n")
    labs = [s for s in syms if s[2]]
    for name, v, _ in labs:
        out.append("#define %soffset_%s %du\n" % (prefix, name, v))
    if labs:
        out.append("\n")


def emit_header_banner(out, msg):
    out.append("// %s //\n// %s //\n// %s //\n\n" % ("-" * len(msg), msg, "-" * len(msg)))


def output_csdk(asm, results):
    out = []
    emit_header_banner(out, "This file is autogenerated by %s; do not edit!" % VERSION)
    out.append("#pragma once\n\n#if !PICO_NO_HARDWARE\n#include \"hardware/pio.h\"\n#endif\n\n")
    out.append("#ifdef __cpp_constexpr\n#define __pio_const constexpr\n#else\n#define __pio_const const\n#endif\n\n")
    emit_symbols(out, "", asm.glob_pub)
    for pr, r in zip(asm.programs, results):
        pre = pr.name + "_"
        emit_header_banner(out, pr.name)
        out.append("#define %swrap_target %d\n#define %swrap %d\n#define %spio_version %d\n\n"
                   % (pre, r["wrap_target"], pre, r["wrap"], pre, pr.pio_version))
        emit_symbols(out, pre, r["pub"])
        out.append("static __pio_const uint16_t %sprogram_instructions[] = {\n" % pre)
        for i, w in enumerate(r["words"]):
            if i == r["wrap_target"]:
                out.append("            //     .wrap_target\n")
            out.append("    0x%04x, // %2d: %s\n" % (w, i, disassemble(w, pr.sideset_bits, pr.sideset_opt)))
            if i == r["wrap"]:
                out.append("            //     .wrap\n")
        out.append("};\n\n")
        out.append("#if !PICO_NO_HARDWARE\n")
        out.append("static __pio_const struct pio_program %sprogram = {\n" % pre)
        out.append("    .instructions = %sprogram_instructions,\n" % pre)
        out.append("    .length = %d,\n" % len(r["words"]))
        out.append("    .origin = %d,\n" % r["origin"])
        out.append("    .pio_version = %spio_version,\n" % pre)
        out.append("#if PICO_PIO_VERSION > 0\n    .used_gpio_ranges = 0x%x\n#endif\n};\n\n" % pr.used_gpio_ranges)
        out.append("static inline pio_sm_config %sprogram_get_default_config(uint offset) {\n" % pre)
        out.append("    pio_sm_config c = pio_get_default_sm_config();\n")
        out.append("    sm_config_set_wrap(&c, offset + %swrap_target, offset + %swrap);\n" % (pre, pre))
        cfg = r["cfg"]
        for key in ("in", "out"):
            if key in cfg:
                cnt, right, autop, thr = cfg[key]
                out.append("    sm_config_set_%s_pin_count(&c, %d);\n" % (key, cnt))
                out.append("    sm_config_set_%s_shift(&c, %d, %d, %d);\n" % (key, int(right), int(autop), thr))
        if "set" in cfg:
            out.append("    sm_config_set_set_pin_count(&c, %d);\n" % cfg["set"])
        if pr.sideset_node is not None:
            out.append("    sm_config_set_sideset(&c, %d, %s, %s);\n"
                       % (pr.sideset_bits, "true" if pr.sideset_opt else "false",
                          "true" if pr.sideset_pindirs else "false"))
        if "mov_status" in cfg:
            t, n = cfg["mov_status"]
            out.append("    sm_config_set_mov_status(&c, %s, %d);\n"
                       % (("STATUS_TX_LESSTHAN", "STATUS_RX_LESSTHAN")[t], n))
        if pr.fifo != "txrx":
            out.append("    sm_config_set_fifo_join(&c, %s);\n"
                       % ("PIO_FIFO_JOIN_TX" if pr.fifo == "tx" else "PIO_FIFO_JOIN_RX"))
        if pr.clock_div and pr.clock_div != (1, 0):
            out.append("    sm_config_set_clkdiv_int_frac(&c, %d, %d);\n" % pr.clock_div)
        out.append("    return c;\n}\n")
        for fmt, text in pr.code_blocks:
            out.append("\n")
            if fmt == "c-sdk":
                out.append(text)
                out.append("\n")
        out.append("#endif\n\n")
    return "".join(out)


def output_hex(asm, results):
    if len(results) > 1:
        raise AsmErrors([AsmError("hex output only supports a single program input")])
    return "".join("%04x\n" % w for w in results[0]["words"])


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def usage():
    sys.stderr.write("usage: pioasm_lite.py [-o c-sdk|hex] [-v 0] [-p <opt>] <input> [<output>|-]\n")


def main(argv):
    fmt = "c-sdk"
    i = 1
    while i < len(argv) and argv[i].startswith("-") and argv[i] != "-":
        a = argv[i]
        if a in ("-o", "-p", "-v"):
            i += 1
            if i >= len(argv):
                sys.stderr.write("error: %s requires a value\n" % a)
                return 1
            if a == "-o":
                fmt = argv[i]
            elif a == "-v" and argv[i] != "0":
                sys.stderr.write("error: unsupported PIO version '%s' (only 0 is supported)\n" % argv[i])
                return 1
        elif a == "--version":
            print(VERSION)
            return 0
        elif a in ("-?", "--help", "-h"):
            usage()
            return 0
        else:
            sys.stderr.write("error: unknown option %s\n" % a)
            usage()
            return 1
        i += 1
    if fmt not in ("c-sdk", "hex"):
        sys.stderr.write("error: unknown output format '%s' (supported: c-sdk, hex)\n" % fmt)
        return 1
    if i >= len(argv):
        sys.stderr.write("error: expected input filename\n")
        usage()
        return 1
    inp = argv[i]; i += 1
    outp = argv[i] if i < len(argv) else "-"
    if i + 1 < len(argv):
        sys.stderr.write("unexpected command line argument %s\n" % argv[i + 1])
        return 1
    try:
        with open(inp, "r", encoding="utf-8") as f:
            src = f.read()
    except (IOError, OSError) as e:
        sys.stderr.write("error: cannot read '%s': %s\n" % (inp, e))
        return 1
    lines = src.split("\n")
    try:
        asm, results = assemble(src, inp)
        text = output_csdk(asm, results) if fmt == "c-sdk" else output_hex(asm, results)
    except AsmErrors as ee:
        for e in ee.errs:
            if e.line:
                sys.stderr.write("%s:%d: error: %s\n" % (inp, e.line, e.msg))
                if 0 < e.line <= len(lines):
                    sys.stderr.write("%5d | %s\n" % (e.line, lines[e.line - 1].rstrip("\r")))
            else:
                sys.stderr.write("%s: error: %s\n" % (inp, e.msg))
        return 1
    if not asm.programs:
        sys.stderr.write("warning: input contained no programs\n")
    if outp == "-":
        sys.stdout.write(text)
    else:
        try:
            with open(outp, "w", encoding="utf-8", newline="\n") as f:
                f.write(text)
        except (IOError, OSError) as e:
            sys.stderr.write("error: cannot write '%s': %s\n" % (outp, e))
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
