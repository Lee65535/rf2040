#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_codegen_identity.py - the codegen-identity gate (docs/m3-design.md §12.3, §3.6, L2).

Proves that the timed functions of a build are byte-identical to a baseline build of the same
variant and clock ratio, on the RELOCATABLE objects (build-*/CMakeFiles/rf2040.dir/src/**/*.c.o),
not on the linked ELF (a linked-ELF diff differs by addresses and literal-pool words alone).

usage:
  check_codegen_identity.py [options] <baseline build dir> <current build dir>
  check_codegen_identity.py --app-pair [-v] [--objdump PATH] <baseline app build dir> <current app build dir>
  check_codegen_identity.py [options] --base-root DIR --cur-root DIR [--variants "tag mf1 ..."]
                            [--ratios "25 10"]       (compares DIR/build-<variant><ratio> pairs)
options:
  --roots FILE      root list (default: tools/codegen_roots.txt next to this script)
  --objdump PATH    default arm-none-eabi-objdump
  --allow-define N  extra allowed -D name (repeatable; the roots file has the documented ones)
  -v                print every compared function

--app-pair checks two distinct app builds of the same carrier and clock ratio, using the
target definitions in compile_commands.json. It uses the standard roots, requires the named
and moved functions in SRAM on both sides, rejects new RAM functions and compares flags
without demo/app exceptions. See docs/app-codegen.md. The default mode is unchanged.

What is compared, per function (the roots file: every function the BASELINE object puts in a
`.time_critical.*` section when it says `auto-ramfuncs`, plus every `fn <name>`):
  * `objdump -dr -j <section>` of the function's own section (-ffunction-sections: one function per
    section, so addresses start at 0 in both): every instruction's bytes, the disassembly text and
    every relocation BY SYMBOL NAME (ARM REL relocations keep their addend in the instruction or
    literal word, so a moved symbol offset shows up in the bytes);
  * the section's size and alignment (objdump -h).
A function in the baseline that is missing from the current object (renamed, moved to another
object or out of its section) fails.
Reach (review fix S1 finding 13): the roots' relocations are followed transitively, resolved by symbol
in the baseline's src/** objects (local symbols in the same object first, then the global definition):
  * a function reached (called, or its address taken: the flash callees of the flash-ok boundaries such
    as felica_process / felica_poll_tsn under felica_tag_engine_process, and theirs) is compared like a
    root;
  * a data section reached (.rodata / .data / .bss: const tables such as felica_des_sp, the engines' and
    capture's state, rf_carrier_hw) is compared as data: size, alignment, `objdump -s -r` (bytes, none
    for NOBITS, and relocations by symbol name); its own relocations are followed too.
Symbols outside src/** (memcpy, SDK, libgcc) are listed in a note, not compared. A NEW .time_critical function in the current build is listed
as a note (it has no baseline).
Moved functions (M3-S8, docs/m3-design.md §15.21; `moved <name> [<object>]` in the roots file): a function
the app places in SRAM with RF_APP_RAMFUNC (src/engine/rf_types.h) is compared against its baseline
`.text.<name>` body although it now sits in `.time_critical.<name>` (a build that did not move it, a demo
image, keeps `.text.<name>` and is compared as before). The ONLY differences allowed, per object holding a
moved function, are section renames that the move itself causes:
  * the function's own section: `.text.<name>` -> `.time_critical.<name>` (the disassembly banner, and any
    relocation against that section symbol, in every compared function of the object);
  * its function-local read-only data (a switch table): GCC names it `.rodata.<name>` only for a function
    in a `.text.*` section (default_function_rodata_section); with the explicit section it goes to the
    object's `.rodata`. Then the current `.rodata` must be exactly the baseline pieces (`.rodata` and each
    moved `.rodata.<name>`) laid end to end in some order at their alignments (zero padding): bytes equal,
    every relocation equal by offset, type and (renamed) symbol. A relocation against such a piece may
    point at `.rodata` instead, and its literal word (ARM REL: the addend is in the word) may differ by
    exactly the piece's offset K in the current `.rodata`; nothing else.
No veneer or long-call relocation appears in the objects (Thumb `bl` keeps R_ARM_THM_CALL; the linker adds
the veneers), so none is allowed. A current `.time_critical.<name>` whose baseline object has
`.text.<name>` without a `moved` line FAILS (an undeclared move), as does a `moved` name that is not a
`.text.<name>` of exactly one baseline object (give the object to disambiguate a static name).
Per object holding a compared function (and per `object` line): the compile command from
compile_commands.json, with the build and source directories replaced by placeholders, the output
and input file arguments dropped, and every -D of an allowed name removed from both sides; the
remaining token lists must be equal (same order).

Exit status: 0 all identical, 1 any difference or missing function, 2 setup error.
"""
import difflib
import itertools
import json
import os
import re
import shlex
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OBJ_SUB = os.path.join('CMakeFiles', 'rf2040.dir')


def die(msg):
    print('check_codegen_identity: ' + msg, file=sys.stderr)
    sys.exit(2)


def parse_roots(path):
    cfg = {'auto': False, 'fns': [], 'allow': set(), 'objects': [], 'allow_inc': [], 'moved': []}
    with open(path) as f:
        for ln, line in enumerate(f, 1):
            line = line.split('#', 1)[0].strip()
            if not line:
                continue
            w = line.split()
            if w[0] == 'auto-ramfuncs' and len(w) == 1:
                cfg['auto'] = True
            elif w[0] == 'fn' and len(w) == 2:
                cfg['fns'].append(w[1])
            elif w[0] == 'moved' and len(w) in (2, 3):
                cfg['moved'].append((w[1], w[2] if len(w) == 3 else None))
            elif w[0] == 'allow-define' and len(w) == 2:
                cfg['allow'].add(w[1])
            elif w[0] == 'allow-include' and len(w) == 2:
                cfg['allow_inc'].append(w[1])
            elif w[0] == 'object' and len(w) == 2:
                cfg['objects'].append(w[1])
            else:
                die('%s:%d: cannot parse "%s"' % (path, ln, line))
    return cfg


class Build:
    """One build dir: its objects, their sections and its compile commands."""

    def __init__(self, bdir, objdump, app_pair=False):
        self.dir = os.path.abspath(bdir)
        self.objdump = objdump
        self.app_pair = app_pair
        root = os.path.join(self.dir, OBJ_SUB)
        if not os.path.isdir(root):
            die('%s: no %s (not a CMake build of rf2040?)' % (bdir, OBJ_SUB))
        self.objs = {}
        for dp, _, fs in os.walk(os.path.join(root, 'src')):
            for fn in fs:
                if fn.endswith('.c.o'):
                    p = os.path.join(dp, fn)
                    self.objs[os.path.relpath(p, root)] = p
        self.src_dir = None
        # Moved build trees retain the original directory in their compile
        # commands. Normalise both locations to <B>.
        self.cmake_dir = None
        cache = os.path.join(self.dir, 'CMakeCache.txt')
        if os.path.isfile(cache):
            with open(cache) as f:
                for line in f:
                    if line.startswith('CMAKE_HOME_DIRECTORY:INTERNAL='):
                        self.src_dir = line.split('=', 1)[1].strip()
                    elif line.startswith('CMAKE_CACHEFILE_DIR:INTERNAL='):
                        self.cmake_dir = line.split('=', 1)[1].strip()
        if self.src_dir is None:
            if app_pair:
                die('%s: missing CMAKE_HOME_DIRECTORY in CMakeCache.txt' % self.dir)
            self.src_dir = os.path.dirname(self.dir)
        cc = os.path.join(self.dir, 'compile_commands.json')
        self.cmds = {}
        # The build dir as recorded by CMake (M3-S3): a build tree moved after the build (e.g. a baseline
        # built in a scratch dir and kept elsewhere) still names its original path in every command, so the
        # <B> normalisation uses the recorded 'directory', not the path the tree has now.
        self.cc_dirs = set()
        if os.path.isfile(cc):
            with open(cc) as f:
                entries = json.load(f)
            for e in entries:
                if app_pair and (not isinstance(e, dict) or 'directory' not in e or 'file' not in e
                                 or not ('command' in e or 'arguments' in e)):
                    die('%s: incomplete compile command' % cc)
                self.cc_dirs.add(e['directory'])
                f = os.path.abspath(os.path.join(e['directory'], e['file']))
                rel = os.path.relpath(f, self.src_dir)
                if app_pair and rel.startswith('src/') and rel in self.cmds:
                    die('%s: multiple compile commands for %s' % (cc, rel))
                self.cmds[rel] = e['command'] if 'command' in e else ' '.join(map(shlex.quote, e['arguments']))
        self._sec = {}
        self._sym = {}
        self._glob = None

    def sections(self, obj):
        """{section name: (size, align)} of the object."""
        if obj not in self._sec:
            out = subprocess.run([self.objdump, '-h', self.objs[obj]], capture_output=True, text=True,
                                 check=True).stdout
            secs = {}
            for m in re.finditer(r'^\s*\d+\s+(\S+)\s+([0-9a-f]+)\s+[0-9a-f]+\s+[0-9a-f]+\s+[0-9a-f]+\s+2\*\*(\d+)',
                                 out, re.M):
                secs[m.group(1)] = (int(m.group(2), 16), int(m.group(3)))
            self._sec[obj] = secs
        return self._sec[obj]

    def symtab(self, obj):
        """{name: section} of the symbols the object DEFINES (local and global), plus '*UND*' entries."""
        if obj not in self._sym:
            out = subprocess.run([self.objdump, '-t', self.objs[obj]], capture_output=True, text=True,
                                 check=True).stdout
            syms = {}
            for m in re.finditer(r'^[0-9a-f]{8}\s(.{7})\s(\S+)\s+[0-9a-f]+\s+(\S+)\s*$', out, re.M):
                flags, sec, name = m.group(1), m.group(2), m.group(3)
                if 'd' in flags or 'f' in flags[6:]:
                    continue   # section / file symbols
                if name not in syms or syms[name] == '*UND*':
                    syms[name] = (sec, flags[0] in 'gu' or flags[1] == 'w')
            self._sym[obj] = syms
        return self._sym[obj]

    def global_def(self, name):
        """(object, section) of the global definition of name in any src/** object, or None."""
        if self._glob is None:
            self._glob = {}
            for obj in sorted(self.objs):
                for n, (sec, glob) in self.symtab(obj).items():
                    if glob and not sec.startswith('*'):
                        self._glob.setdefault(n, (obj, sec))
        return self._glob.get(name)

    def resolve(self, obj, sym):
        """(object, section) a relocation of obj against sym refers to; None if outside src/** (SDK, libgcc)."""
        if sym.startswith('.'):
            return (obj, sym) if sym in self.sections(obj) else None   # section symbol (local statics)
        ent = self.symtab(obj).get(sym)
        if ent is not None and not ent[0].startswith('*'):
            return (obj, ent[0])
        return self.global_def(sym)

    def relocs(self, obj, sec):
        """Symbol names the relocations of one section refer to (addends stay in the bytes: ARM REL)."""
        out = subprocess.run([self.objdump, '-r', '-j', sec, self.objs[obj]], capture_output=True, text=True,
                             check=True).stdout
        names = []
        for m in re.finditer(r'^[0-9a-f]{8}\s+R_\S+\s+(\S+?)(?:[+-]0x[0-9a-f]+)?\s*$', out, re.M):
            names.append(m.group(1))
        return names

    def contents(self, obj, sec):
        """objdump -s -r of one (data) section: its bytes (none for NOBITS) and relocations by symbol name."""
        out = subprocess.run([self.objdump, '-s', '-r', '-j', sec, self.objs[obj]], capture_output=True,
                             text=True, check=True).stdout
        lines = out.splitlines()
        for i, ln in enumerate(lines):
            if ln.startswith('RELOCATION RECORDS') or ln.startswith('Contents of section'):
                return [l.rstrip() for l in lines[i:] if l.strip()]
        return []

    def raw(self, obj, sec):
        """The section's bytes (objdump -s; empty for NOBITS)."""
        out = subprocess.run([self.objdump, '-s', '-j', sec, self.objs[obj]], capture_output=True, text=True,
                             check=True).stdout
        b = bytearray()
        for ln in out.splitlines():
            m = re.match(r'^ ([0-9a-f]+) (.{35})', ln)
            if m and int(m.group(1), 16) == len(b):
                b += bytes.fromhex(m.group(2).replace(' ', ''))
        return bytes(b)

    def reloc_list(self, obj, sec):
        """[(offset, type, symbol)] of the section's relocations."""
        out = subprocess.run([self.objdump, '-r', '-j', sec, self.objs[obj]], capture_output=True, text=True,
                             check=True).stdout
        return [(int(m.group(1), 16), m.group(2), m.group(3)) for m in
                re.finditer(r'^([0-9a-f]{8})\s+(R_\S+)\s+(\S+)\s*$', out, re.M)]

    def disasm(self, obj, sec):
        out = subprocess.run([self.objdump, '-dr', '-j', sec, self.objs[obj]], capture_output=True, text=True,
                             check=True).stdout
        lines = out.splitlines()
        # drop the header (file name / format) up to the section banner
        for i, ln in enumerate(lines):
            if ln.startswith('Disassembly of section'):
                return [l.rstrip() for l in lines[i:] if l.strip()]
        return []

    def app_target(self):
        """Use CMake's effective definitions, including defaults and carrier aliases."""
        sources = {s + '.o' for s in self.cmds if s.startswith('src/') and s.endswith('.c')}
        if not sources:
            die('%s: no src/** C commands in compile_commands.json' % self.dir)
        mismatch = sources.symmetric_difference(self.objs)
        if mismatch:
            die('%s: compile_commands.json and objects disagree at %s (use a clean build)'
                % (self.dir, min(mismatch)))
        carriers = ('B6', 'C2', 'C3', 'V1_0_0')
        target = None
        for obj in sorted(sources):
            flags = iter(shlex.split(self.cmds[obj[:-2]]))
            defs = {}
            for t in flags:
                if t in ('-D', '-U'):
                    t += next(flags, '')
                if t[:2] not in ('-D', '-U'):
                    continue
                name, _, value = t[2:].partition('=')
                if name not in ('RF2040_APP', 'RF_SYS_PER_FC') and not name.startswith('RF2040_CARRIER_'):
                    continue
                if t.startswith('-U') or name in defs:
                    die('%s: ambiguous %s in %s' % (self.dir, name, obj))
                defs[name] = value
            if defs.pop('RF2040_APP', None) != '1':
                die('%s: %s is not an RF2040_APP=1 build' % (self.dir, obj))
            ratio = defs.pop('RF_SYS_PER_FC', None)
            if ratio not in ('10', '25'):
                die('%s: missing or invalid RF_SYS_PER_FC in %s' % (self.dir, obj))
            selectors = [defs.pop('RF2040_CARRIER_' + c, None) for c in carriers]
            if defs or selectors.count('1') != 1 or selectors.count('0') != len(carriers) - 1:
                die('%s: missing or invalid carrier definitions in %s' % (self.dir, obj))
            carrier = carriers[selectors.index('1')]
            if target and target != (carrier, ratio):
                die('%s: inconsistent carrier or clock ratio in %s' % (self.dir, obj))
            target = (carrier, ratio)
        return target

    def flags(self, obj_rel):
        """Normalised compile command tokens of the source behind obj_rel (src/x/y.c.o)."""
        src = obj_rel[:-2]   # src/x/y.c
        cmd = self.cmds.get(src)
        if cmd is None:
            return None
        # M3-S3 + M3-S4: both the compile commands' recorded 'directory' and CMakeCache's CMAKE_CACHEFILE_DIR
        # name the original build dir of a moved tree; all of them normalise to <B> (longest first).
        dirs = set(self.cc_dirs) | {self.dir}
        if self.cmake_dir:
            dirs.add(self.cmake_dir)
        for d in sorted(dirs, key=len, reverse=True):
            cmd = cmd.replace(d, '<B>')
        cmd = cmd.replace(self.src_dir, '<S>')
        # Legacy moved trees put the build under the source directory. An external
        # app build's parent may instead contain unrelated SDK or tool paths.
        if not self.app_pair:
            for d in self.cc_dirs:
                cmd = cmd.replace(os.path.dirname(d), '<S>')
        toks = shlex.split(cmd)
        out = []
        skip = False
        for t in toks:
            if skip:
                skip = False
                continue
            # GCC -c takes no argument. In a strict comparison keep the
            # normalized source and any flags between -c and that source.
            # The legacy demo gate historically drops "-c source".
            if t == '-o' or (not self.app_pair and t == '-c'):
                skip = True
                continue
            out.append(t)
        return out


def find_fn(build, name):
    """(object, section) holding function name in build (.time_critical.<name> first, then .text.<name>)."""
    for kind in ('.time_critical.', '.text.'):
        for obj in sorted(build.objs):
            if kind + name in build.sections(obj):
                return obj, kind + name
    return None


def strip_allowed(toks, allow, allow_inc):
    out = []
    skip_next = False
    for i, t in enumerate(toks):
        if skip_next:
            skip_next = False
            continue
        if t.startswith('-D'):
            name = t[2:].split('=', 1)[0]
            if name in allow:
                continue
        if t in ('-I', '-isystem') and i + 1 < len(toks) and any(s in toks[i + 1] for s in allow_inc):
            skip_next = True
            continue
        if (t.startswith('-I') or t.startswith('-isystem')) and len(t) > 2 and t not in ('-isystem',) and \
                any(s in t for s in allow_inc):
            continue
        out.append(t)
    return out


RELOC_LINE = re.compile(r'^\s+([0-9a-f]+): (R_\w+)\s+(\S+)$')
WORD_LINE = re.compile(r'^\s*([0-9a-f]+):\s+([0-9a-f]{8})\s+\.word\s+0x([0-9a-f]+)\s*$')


def tile_rodata(base, cur, obj, pieces, fnmap):
    """M3-S8: the current object's `.rodata` must be exactly the baseline pieces (section names) laid end to
    end in some order at their alignments, zero padding between, bytes and relocations equal (relocation
    symbols renamed by fnmap). -> ({piece: offset K}, None) or (None, reason)."""
    if '.rodata' not in cur.sections(obj):
        return None, 'no .rodata in the current object'
    cb = cur.raw(obj, '.rodata')
    cr = sorted(cur.reloc_list(obj, '.rodata'))
    ps = []
    for p in pieces:
        size, al = base.sections(obj)[p]
        rel = [(o, t, fnmap.get(sym, sym)) for o, t, sym in base.reloc_list(obj, p)]
        ps.append((p, base.raw(obj, p), rel, 1 << al, size))
    for perm in itertools.permutations(ps):
        off, place, ok = 0, {}, True
        for p, b, rel, al, size in perm:
            pad = (-off) % al
            if cb[off:off + pad] != b'\0' * pad or cb[off + pad:off + pad + size] != b:
                ok = False
                break
            off += pad
            place[p] = off
            off += size
        if not ok or off != len(cb):
            continue
        want = sorted((place[p] + o, t, sym) for p, b, rel, al, size in ps for o, t, sym in rel)
        if want == cr:
            return place, None
    return None, ('current .rodata (%d B, %d relocations) is not the baseline pieces %s laid end to end'
                  % (len(cb), len(cr), ' + '.join('%s (%d B)' % (p[0], p[4]) for p in ps)))


def compare(base_dir, cur_dir, cfg, objdump, verbose, label, app_pair=False):
    base = Build(base_dir, objdump, app_pair)
    cur = Build(cur_dir, objdump, app_pair)
    if app_pair:
        if os.path.samefile(base.dir, cur.dir):
            die('--app-pair needs two distinct build directories')
        bt, ct = base.app_target(), cur.app_target()
        if bt != ct:
            die('app carrier/clock mismatch: baseline %s r%s, current %s r%s' % (bt + ct))
        label = 'app %s r%s' % bt
        cfg = dict(cfg, allow=set(), allow_inc=[])
    fails = []
    notes = []
    todo = {}   # (obj, sec) -> function name
    if cfg['auto']:
        for obj in sorted(base.objs):
            for sec in base.sections(obj):
                if sec.startswith('.time_critical.'):
                    todo[(obj, sec)] = sec[len('.time_critical.'):]
    for name in cfg['fns']:
        loc = find_fn(base, name)
        if loc is None:
            fails.append('fn %s: not in any baseline object (roots file stale?)' % name)
            continue
        if app_pair and loc[1] != '.time_critical.' + name:
            fails.append('fn %s: missing from baseline SRAM' % name)
        todo[loc] = name
    # M3-S8 (§15.21): locate each `moved` function in exactly one baseline object.
    # These functions are already in SRAM in an app baseline.
    moved = {}   # name -> (obj, '.text.<name>')
    for name, hint in cfg['moved']:
        section = ('.time_critical.' if app_pair else '.text.') + name
        locs = [(o, section) for o in sorted(base.objs) if section in base.sections(o)]
        if hint is not None:
            locs = [l for l in locs if l[0] in (hint, hint + '.o', 'src/' + hint, 'src/' + hint + '.o')]
        if len(locs) != 1:
            fails.append('moved %s%s: %s' % (name, (' ' + hint) if hint else '',
                                              'no %s in any baseline object' % section if not locs else
                                              'in %d baseline objects (%s): name the object'
                                              % (len(locs), ' '.join(l[0] for l in locs))))
            continue
        if not app_pair:  # Only a demo baseline allows section and rodata renames.
            moved[name] = locs[0]
        todo[locs[0]] = name
    secmaps = {}

    def secmap(obj):
        """{baseline section: (current section, shift)} for the renames the moves of this object cause."""
        if obj in secmaps:
            return secmaps[obj]
        m = {}
        here = [n for n, (o, s) in moved.items() if o == obj and obj in cur.objs]
        cs = cur.sections(obj) if obj in cur.objs else {}
        for n in here:
            if '.text.' + n not in cs and '.time_critical.' + n in cs:
                m['.text.' + n] = ('.time_critical.' + n, 0)
        fnmap = dict((k, v[0]) for k, v in m.items())
        bs = base.sections(obj) if m else {}
        pieces = [s for s in ('.rodata.' + k[len('.text.'):] for k in m) if s in bs and s not in cs]
        if pieces:
            if '.rodata' in bs:
                pieces.insert(0, '.rodata')
            place, why = tile_rodata(base, cur, obj, pieces, fnmap)
            if place is None:
                fails.append('%s: moved functions\' read-only data: %s' % (obj, why))
            else:
                for p, k in place.items():
                    m[p] = ('.rodata', k)
                notes.append('%s: moved functions\' read-only data in .rodata: %s' % (
                    obj, ', '.join('%s at +%d' % (p, k) for p, k in sorted(place.items(), key=lambda x: x[1]))))
        secmaps[obj] = m
        return m

    def same_code(obj, bsec, csec):
        """Disassembly equal up to the renames secmap(obj) allows (banner, relocation symbols, and literal
        words of shifted pieces by exactly their shift)."""
        bd = base.disasm(obj, bsec)
        cd = cur.disasm(obj, csec)
        m = secmap(obj)
        if len(bd) != len(cd) or not m:
            return bd == cd, bd, cd
        shifts = {}
        for b in bd:
            r = RELOC_LINE.match(b)
            if r and r.group(3) in m and m[r.group(3)][1]:
                if r.group(2) != 'R_ARM_ABS32':
                    return False, bd, cd
                shifts[int(r.group(1), 16)] = m[r.group(3)][1]
        for b, c in zip(bd, cd):
            # An unchanged addend is wrong when its piece moved within .rodata.
            # Require a literal for every shift, even if both dumps are identical.
            wb = WORD_LINE.match(b)
            if wb and int(wb.group(1), 16) in shifts:
                delta = shifts.pop(int(wb.group(1), 16))
                wc = WORD_LINE.match(c)
                if not (wc and wb.group(1) == wc.group(1) and
                        wb.group(2) == wb.group(3).zfill(8) and wc.group(2) == wc.group(3).zfill(8) and
                        int(wc.group(3), 16) == (int(wb.group(3), 16) + delta) & 0xFFFFFFFF):
                    return False, bd, cd
                continue
            rb = RELOC_LINE.match(b)
            if rb and rb.group(3) in m:
                rc = RELOC_LINE.match(c)
                if not (rc and rb.group(1, 2) == rc.group(1, 2) and m[rb.group(3)][0] == rc.group(3)):
                    return False, bd, cd
                continue
            if b == c:
                continue
            if b == 'Disassembly of section %s:' % bsec and c == 'Disassembly of section %s:' % csec:
                continue
            return False, bd, cd
        return not shifts, bd, cd

    # Reach (review fix S1 finding 13): what the roots reach through their relocations, resolved by
    # symbol in the BASELINE (src/** objects only): every function they call or take the address of
    # (the flash callees of the flash-ok boundaries, e.g. felica_process under felica_tag_engine_process,
    # and their callees, transitively) joins the function comparison; every data section they read or
    # write (const tables such as felica_des_sp, the capture/engine state, the board table) is compared
    # as data: size, alignment, bytes (NOBITS: none) and relocations by symbol name, and its own
    # relocations are followed too (a const table of function pointers reaches its functions).
    data = {}   # (obj, sec) -> what reached it
    outside = set()
    queue = [(loc, nm) for loc, nm in todo.items()]
    seen = set(todo)
    while queue:
        (obj, sec), name = queue.pop()
        name = name.split(' (via ', 1)[-1].rstrip(')')   # the root it hangs off
        for sym in base.relocs(obj, sec):
            loc = base.resolve(obj, sym)
            if loc is None:
                outside.add(sym)
                continue
            if loc in seen:
                continue
            seen.add(loc)
            tsec = loc[1]
            if tsec.startswith('.text') or tsec.startswith('.time_critical'):
                todo[loc] = '%s (via %s)' % (sym, name)
                queue.append((loc, todo[loc]))
            else:
                data[loc] = '%s (via %s)' % (sym, name)
                queue.append((loc, data[loc]))
    n_same = 0
    n_moved = 0
    n_data = 0
    objs_used = set()
    for (obj, sec), name in sorted(data.items()):
        objs_used.add(obj)
        m = secmap(obj) if obj in cur.objs else {}
        if sec in m:
            # a moved function's read-only data, now a piece of .rodata: proven by tile_rodata
            n_data += 1
            if verbose:
                print('  same data %-40s %-48s %5d B (in .rodata at +%d)' % (name, obj, base.sections(obj)[sec][0],
                                                                           m[sec][1]))
            continue
        if obj not in cur.objs or sec not in cur.sections(obj):
            fails.append('data %s: section %s missing from current %s' % (name, sec, obj))
            continue
        bs = base.sections(obj).get(sec)
        cs = cur.sections(obj).get(sec)
        bd = base.contents(obj, sec)
        cd = cur.contents(obj, sec)
        if m and bd != cd:   # relocations against a moved function's own section (shift 0) are renamed
            ren = dict((k, v[0]) for k, v in m.items() if not v[1])
            bd = [re.sub(r'(?<=\s)(\.text\.\S+)$', lambda x: ren.get(x.group(1), x.group(1)), l) for l in bd]
        if bs != cs or bd != cd:
            diff = list(difflib.unified_diff(bd, cd, 'baseline', 'current', n=2, lineterm=''))
            fails.append('data %s (%s %s): size/align %s -> %s, %d diff lines\n    %s' %
                         (name, obj, sec, bs, cs, len(diff), '\n    '.join(diff[:40])))
            continue
        n_data += 1
        if verbose:
            print('  same data %-40s %-48s %5d B' % (name, obj, bs[0]))
    if outside:
        notes.append('referenced outside src/** (SDK / libgcc / linker; not compared): %s' %
                     ' '.join(sorted(outside)))
    for (obj, sec), name in sorted(todo.items()):
        objs_used.add(obj)
        if obj not in cur.objs:
            fails.append('%s: object %s missing from the current build' % (name, obj))
            continue
        csec = sec
        if sec not in cur.sections(obj):
            csec = secmap(obj).get(sec, (None, 0))[0]
            if csec is None:
                fails.append('%s: section %s missing from current %s%s' % (
                    name, sec, obj, ' (moved to SRAM without a `moved` line in the roots file?)'
                    if sec.startswith('.text.') and '.time_critical.' + sec[6:] in cur.sections(obj) else ''))
                continue
        bs = base.sections(obj).get(sec)
        cs = cur.sections(obj).get(csec)
        ok, bd, cd = same_code(obj, sec, csec)
        if bs != cs or not ok:
            diff = list(difflib.unified_diff(bd, cd, 'baseline', 'current', n=2, lineterm=''))
            fails.append('%s (%s %s%s): size/align %s -> %s, %d diff lines\n    %s' %
                         (name, obj, sec, (' -> ' + csec) if csec != sec else '', bs, cs, len(diff),
                          '\n    '.join(diff[:40])))
            continue
        n_same += 1
        if csec != sec:
            n_moved += 1
        if verbose:
            print('  same %-36s %-48s %5d B, %d lines%s' % (name, obj, bs[0], len(bd),
                                                           (' (moved: %s)' % csec) if csec != sec else ''))
    # new .time_critical functions (no baseline); an undeclared move FAILS (M3-S8)
    for obj in sorted(cur.objs):
        for sec in cur.sections(obj):
            if not sec.startswith('.time_critical.') or (obj, sec) in todo:
                continue
            n = sec[len('.time_critical.'):]
            if app_pair:
                fails.append('new RAM function %s in %s (no baseline)' % (n, obj))
                continue
            if n in moved and moved[n][0] == obj:
                continue
            if obj in base.objs and '.text.' + n in base.sections(obj):
                fails.append('%s: %s is .text.%s in the baseline: moved to SRAM without a `moved %s` line '
                             '(tools/codegen_roots.txt, m3-design.md §15.21)' % (obj, sec, n, n))
            else:
                notes.append('new RAM function %s in %s (no baseline)' % (n, obj))
    # compile flags of every object with a compared function, plus the listed objects
    for o in cfg['objects']:
        objs_used.add(o if o.endswith('.c.o') else o + '.o')
    n_flags = 0
    for obj in sorted(objs_used):
        bf = base.flags(obj)
        cf = cur.flags(obj)
        if bf is None or cf is None:
            fails.append('%s: no compile command (%s)' % (obj, 'baseline' if bf is None else 'current'))
            continue
        bf2 = strip_allowed(bf, cfg['allow'], cfg['allow_inc'])
        cf2 = strip_allowed(cf, cfg['allow'], cfg['allow_inc'])
        if bf2 != cf2:
            diff = list(difflib.unified_diff(bf2, cf2, 'baseline', 'current', n=1, lineterm=''))
            fails.append('%s: compile flags differ\n    %s' % (obj, '\n    '.join(diff[:30])))
            continue
        if bf != cf:
            extra = sorted(set(cf) ^ set(bf))
            notes.append('%s: flags differ only in allowed definitions %s' % (obj, ' '.join(extra)))
        n_flags += 1
    for n in notes:
        print('  note: ' + n)
    for f in fails:
        print('  FAIL ' + f)
    ok = not fails
    moves = '' if app_pair else ' (%d moved to .time_critical, %d `moved` declared)' % (n_moved, len(moved))
    print('%s %s: %d functions identical%s, %d data sections identical, %d objects with identical flags, '
          '%d failures' % ('PASS' if ok else 'FAIL', label, n_same, moves, n_data, n_flags, len(fails)))
    return ok


def main():
    args = sys.argv[1:]
    app_pair = '--app-pair' in args
    opts = {'roots': os.path.join(HERE, 'codegen_roots.txt'), 'objdump': 'arm-none-eabi-objdump',
            'base_root': None, 'cur_root': None,
            'variants': 'reader tag mf1 felica tagfelica iso14b tag14b iso15693 tag15693', 'ratios': '25 10'}
    extra_allow = set()
    verbose = False
    pos = []
    i = 0
    while i < len(args):
        a = args[i]
        if a in ('--roots', '--objdump', '--base-root', '--cur-root', '--variants', '--ratios', '--allow-define'):
            if app_pair and a != '--objdump':
                die('--app-pair cannot be combined with %s' % a)
            if i + 1 >= len(args):
                die('%s needs a value' % a)
            v = args[i + 1]
            if a == '--allow-define':
                extra_allow.add(v)
            else:
                opts[a[2:].replace('-', '_')] = v
            i += 2
        elif a == '--app-pair':
            i += 1
        elif a == '-v':
            verbose = True
            i += 1
        elif a in ('-h', '--help'):
            print(__doc__)
            return 0
        else:
            pos.append(a)
            i += 1
    cfg = parse_roots(opts['roots'])
    cfg['allow'] |= extra_allow
    pairs = []
    if opts['base_root'] or opts['cur_root']:
        if not (opts['base_root'] and opts['cur_root']) or pos:
            die('--base-root and --cur-root go together, without positional build dirs')
        for v in opts['variants'].split():
            for r in opts['ratios'].split():
                d = 'build-%s%s' % (v, r)
                pairs.append((os.path.join(opts['base_root'], d), os.path.join(opts['cur_root'], d), d))
    else:
        if len(pos) != 2:
            die('need <baseline build dir> <current build dir> (see --help)')
        pairs.append((pos[0], pos[1], os.path.basename(os.path.normpath(pos[1]))))
    ok = True
    for b, c, label in pairs:
        for d in (b, c):
            if not os.path.isdir(d):
                print('FAIL %s: %s missing' % (label, d))
                ok = False
                break
        else:
            ok = compare(b, c, cfg, opts['objdump'], verbose, label, app_pair) and ok
    return 0 if ok else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        die(str(error))
