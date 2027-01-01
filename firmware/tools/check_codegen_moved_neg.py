#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_codegen_moved_neg.py - negative controls of check_codegen_identity.py's `moved` directive (M3-S8,
docs/m3-design.md §15.21).

usage: check_codegen_moved_neg.py <baseline build dir> <app build dir> [--roots FILE] [--objdump PATH]

The `moved <fn>` directive lets an app SRAM move (RF_APP_RAMFUNC) differ from its baseline `.text.<fn>`
body in section names only. These controls prove that the comparison behind it is live. On a scratch copy
of the app build's objects (under $TMPDIR; the build itself, its compile_commands.json and its sources are
not touched) each control recompiles ONE source with a one-token mutation using the object's own compile
command (output into the copy), or patches one byte, runs check_codegen_identity.py on (baseline, copy),
and requires the stated outcome:

  0  unmodified copy                                        -> PASS (the copy is a faithful stand-in)
  1  env_half (moved, static, felica_codec.c): `da < -tol` -> `da <= -tol` -> FAIL naming env_half
  2  felica_process (moved, felica_card.c): `command[0] < 2` -> `< 3` -> FAIL naming felica_process
  3  rx_use given RF_APP_RAMFUNC without a `moved` line (an undeclared move)
                                                            -> FAIL "without a `moved rx_use` line"
  4  roots file + `moved s8_no_such_fn` (a stale list)      -> FAIL "moved s8_no_such_fn"
  5  one byte of felica_card.c.o's `.rodata` flipped (a moved function's switch table, now a piece of
     .rodata)                                               -> FAIL "read-only data"
  6/7  felica_default_pmm as an extra root, with its correct shifted .rodata literal and then
       the original, unshifted literal                       -> PASS then FAIL naming felica_default_pmm

Exit 0 when every control behaves, 1 otherwise, 2 on a setup error. build.sh runs it on each app image
when RF2040_CODEGEN_BASE is set.
"""
import json
import os
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
OBJ_SUB = os.path.join('CMakeFiles', 'rf2040.dir')
TOOL = os.path.join(HERE, 'check_codegen_identity.py')


def die(msg):
    print('check_codegen_moved_neg: ERROR ' + msg)
    sys.exit(2)


def flip_section_bit(obj, section, offset, mask):
    """Mutate one byte of a PROGBITS section (ELF32 LE relocatable)."""
    b = bytearray(open(obj, 'rb').read())
    if b[:4] != b'\x7fELF' or b[4] != 1 or b[5] != 1:
        die('%s: not an ELF32 LE object' % obj)
    shoff, = struct.unpack_from('<I', b, 0x20)
    shentsize, shnum, shstrndx = struct.unpack_from('<HHH', b, 0x2e)
    strtab_off = struct.unpack_from('<I', b, shoff + shstrndx * shentsize + 0x10)[0]
    for k in range(shnum):
        h = shoff + k * shentsize
        name, typ = struct.unpack_from('<II', b, h)
        off, size = struct.unpack_from('<II', b, h + 0x10)
        nm = b[strtab_off + name:b.index(0, strtab_off + name)].decode()
        if nm == section and typ == 1 and size > offset:
            b[off + offset] ^= mask
            open(obj, 'wb').write(bytes(b))
            return
    die('%s: no PROGBITS %s at offset %d' % (obj, section, offset))


def main(argv):
    roots, objdump, pos = os.path.join(HERE, 'codegen_roots.txt'), 'arm-none-eabi-objdump', []
    i = 1
    while i < len(argv):
        if argv[i] in ('--roots', '--objdump') and i + 1 < len(argv):
            if argv[i] == '--roots':
                roots = argv[i + 1]
            else:
                objdump = argv[i + 1]
            i += 2
        else:
            pos.append(argv[i])
            i += 1
    if len(pos) != 2:
        sys.exit(__doc__)
    base, cur = (os.path.abspath(p) for p in pos)
    cc = json.load(open(os.path.join(cur, 'compile_commands.json')))
    cmds = {}
    for e in cc:
        src = os.path.abspath(os.path.join(e['directory'], e['file']))
        cmds[src] = e
    srcroot = None
    for line in open(os.path.join(cur, 'CMakeCache.txt')):
        if line.startswith('CMAKE_HOME_DIRECTORY:INTERNAL='):
            srcroot = line.split('=', 1)[1].strip()
    if srcroot is None:
        die('%s: no CMAKE_HOME_DIRECTORY in CMakeCache.txt' % cur)

    scratch = tempfile.mkdtemp(prefix='codegen-moved-neg-')
    try:
        copy = os.path.join(scratch, os.path.basename(cur))
        os.makedirs(copy)
        for f in ('compile_commands.json', 'CMakeCache.txt'):
            shutil.copy2(os.path.join(cur, f), copy)
        shutil.copytree(os.path.join(cur, OBJ_SUB, 'src'), os.path.join(copy, OBJ_SUB, 'src'))
        pristine = os.path.join(scratch, 'pristine')
        shutil.copytree(os.path.join(copy, OBJ_SUB, 'src'), pristine)

        def restore():
            shutil.rmtree(os.path.join(copy, OBJ_SUB, 'src'))
            shutil.copytree(pristine, os.path.join(copy, OBJ_SUB, 'src'))

        def objpath(rel_src):
            return os.path.join(copy, OBJ_SUB, rel_src + '.o')

        def recompile(rel_src, old, new):
            src = os.path.join(srcroot, rel_src)
            text = open(src).read()
            if text.count(old) != 1:
                die('%s: mutation anchor %r found %d times (update the control)' % (rel_src, old, text.count(old)))
            mdir = os.path.join(scratch, 'mut')
            os.makedirs(mdir, exist_ok=True)
            msrc = os.path.join(mdir, os.path.basename(src))
            open(msrc, 'w').write(text.replace(old, new))
            e = cmds.get(src)
            if e is None:
                die('%s: no compile command' % rel_src)
            argv_ = shlex.split(e['command'])
            out = []
            k = 0
            while k < len(argv_):
                a = argv_[k]
                if a == '-o':
                    out += ['-o', objpath(rel_src)]
                    k += 2
                    continue
                if a == '-c':
                    out += ['-iquote', os.path.dirname(src), '-c', msrc]
                    k += 2
                    continue
                out.append(a)
                k += 1
            p = subprocess.run(out, cwd=e['directory'], capture_output=True, text=True)
            if p.returncode != 0 or p.stderr.strip():
                die('%s: mutated compile failed or warned:\n%s' % (rel_src, p.stderr))

        def gate(roots_file):
            p = subprocess.run([sys.executable, TOOL, '--roots', roots_file, '--objdump', objdump, base, copy],
                               capture_output=True, text=True)
            return p.returncode, p.stdout + p.stderr

        results = []

        def expect(n, what, rc, out, want_rc, needles):
            ok = rc == want_rc and all(s in out for s in needles)
            results.append(ok)
            print('%s check_codegen_moved_neg control %d: %s -> rc %d (want %d%s)' % (
                'PASS' if ok else 'FAIL', n, what, rc, want_rc,
                (', output naming ' + ' / '.join(repr(s) for s in needles)) if needles else ''))
            if not ok:
                print('    ' + '\n    '.join(out.strip().splitlines()[-25:]))

        rc, out = gate(roots)
        expect(0, 'unmodified copy', rc, out, 0, [])
        recompile('src/felica/felica_codec.c', 'if (db < 0 && da < -tol) {', 'if (db < 0 && da <= -tol) {')
        rc, out = gate(roots)
        expect(1, 'moved env_half edited (< -> <=)', rc, out, 1, ['FAIL env_half'])
        restore()
        recompile('src/felica/felica_card.c', 'card == NULL || command[0] < 2)', 'card == NULL || command[0] < 3)')
        rc, out = gate(roots)
        expect(2, 'moved felica_process edited (< 2 -> < 3)', rc, out, 1, ['felica_process'])
        restore()
        recompile('src/iso14b/iso14b_codec.c', 'static void rx_use(rx_t *r, int c, int32_t err)',
                  'static void RF_APP_RAMFUNC(rx_use)(rx_t *r, int c, int32_t err)')
        rc, out = gate(roots)
        expect(3, 'undeclared move (rx_use with RF_APP_RAMFUNC, no moved line)', rc, out, 1,
               ['without a `moved rx_use` line'])
        restore()
        stale = os.path.join(scratch, 'roots_stale.txt')
        open(stale, 'w').write(open(roots).read() + '\nmoved s8_no_such_fn\n')
        rc, out = gate(stale)
        expect(4, 'stale `moved s8_no_such_fn` line', rc, out, 1, ['moved s8_no_such_fn'])
        card = objpath('src/felica/felica_card.c')
        flip_section_bit(card, '.rodata', 0, 1)
        rc, out = gate(roots)
        expect(5, 'felica_card.c.o .rodata byte flipped', rc, out, 1, ["read-only data"])
        restore()
        extra = os.path.join(scratch, 'roots_pmm.txt')
        open(extra, 'w').write(open(roots).read() + '\nfn felica_default_pmm\n')
        rc, out = gate(extra)
        expect(6, 'PMm after 128-byte switch table', rc, out, 0, [])
        # The last word of this 16-byte function is the R_ARM_ABS32 addend.
        flip_section_bit(card, '.text.felica_default_pmm', 12, 0x80)
        rc, out = gate(extra)
        expect(7, 'PMm literal points into switch table', rc, out, 1, ['FAIL felica_default_pmm'])
        ok = all(results)
        print('check_codegen_moved_neg: %s %s (%d/%d controls)' % ('PASS' if ok else 'FAIL', cur,
                                                                   sum(results), len(results)))
        return 0 if ok else 1
    finally:
        shutil.rmtree(scratch, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main(sys.argv))
