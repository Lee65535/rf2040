#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise the codegen gate on tiny relocatable ARM objects, without the SDK."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

TOOLS = Path(__file__).resolve().parents[2] / 'tools'
CC = os.environ.get('ARM_CC', 'arm-none-eabi-gcc')
OBJDUMP = os.environ.get('ARM_OBJDUMP', 'arm-none-eabi-objdump')
SOURCE = 'src/felica/felica_codec.c'  # the two object-qualified roots live here


def build(root, *, app=True, carrier='C2', ratio=10, extra=(), flash=(), change='', table=7, new=False):
    """Give each real gate root a tiny body, plus an unnamed RAM root with flash dependencies."""
    directory = root / 'build'
    source = root / SOURCE
    obj = directory / 'CMakeFiles/rf2040.dir' / (SOURCE + '.o')
    source.parent.mkdir(parents=True, exist_ok=True)
    obj.parent.mkdir(parents=True, exist_ok=True)
    roots = [s.split() for s in (TOOLS / 'codegen_roots.txt').read_text().splitlines()
             if s.startswith(('fn ', 'moved '))]
    moved = {name for kind, name, *_ in roots if kind == 'moved'}
    names = {r[1] for r in roots}
    if new:
        names.add('new_root')
    code = [
        '#define RAM(fn) __attribute__((section(".time_critical." #fn)))',
        'const unsigned lookup[] = {1, %d};' % table,
        'unsigned helper(unsigned x) { return x + %d; }' % (2 if change == 'helper' else 1),
        'RAM(timed) unsigned timed(unsigned x) { return helper(x) + lookup[x & 1]; }',
    ]
    for name in sorted(names):
        ram = name not in flash and (app or name not in moved)
        code.append('%s unsigned %s(unsigned n) { return n + %d; }' %
                    (('RAM(%s)' % name) if ram else '', name, 2 if change == name else 1))
    source.write_text('\n'.join(code) + '\n')
    flags = ['-DRF2040_APP=1'] if app else []
    flags += ['-DRF2040_CARRIER_%s=%d' % (c, c == carrier) for c in ('B6', 'C2', 'C3', 'V1_0_0')]
    flags += ['-DRF_SYS_PER_FC=%d' % ratio, *extra]
    args = [CC, '-mcpu=cortex-m0plus', '-mthumb', '-ffunction-sections', '-fdata-sections',
            '-I' + str(root), '-I' + str(directory), *flags, '-o', str(obj), '-c', str(source)]
    subprocess.run(args, check=True)
    (directory / 'CMakeCache.txt').write_text('CMAKE_HOME_DIRECTORY:INTERNAL=%s\n' % root)
    (directory / 'compile_commands.json').write_text(json.dumps([
        dict(directory=str(directory), file=str(source), arguments=args)]))
    return directory


@unittest.skipUnless(shutil.which(CC) and shutil.which(OBJDUMP), 'needs Arm GCC and objdump')
class CodegenTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name) / 'baseline'
        self.cur = Path(tmp.name) / 'candidate'

    def check(self, base, cur, status, expected, *options, legacy=False):
        args = [sys.executable, '-B', TOOLS / 'check_codegen_identity.py', '--objdump', OBJDUMP]
        if not legacy:
            args.append('--app-pair')
        p = subprocess.run([*args, *options, base, cur], capture_output=True, text=True)
        output = p.stdout + p.stderr
        self.assertEqual(p.returncode, status, output)
        self.assertIn(expected, output)

    def test_identity_and_targets(self):
        for carrier, ratio in [('C2', 10), ('V1_0_0', 25)]:
            base = build(self.base, carrier=carrier, ratio=ratio)
            cur = build(self.cur, carrier=carrier, ratio=ratio)
            self.check(base, cur, 0, 'PASS app %s r%d' % (carrier, ratio))
        self.check(base, base, 2, 'distinct build directories')
        self.check(base, build(self.cur, carrier='C2', ratio=25), 2, 'carrier/clock mismatch')
        self.check(base, build(self.cur, carrier='V1_0_0', ratio=10), 2, 'carrier/clock mismatch')
        self.check(base, build(self.cur, app=False), 2, 'RF2040_APP=1')
        self.check(base, build(self.cur, carrier='unknown'), 2, 'carrier definitions')
        self.check(base, build(self.cur, extra=['-URF_SYS_PER_FC']), 2, 'ambiguous RF_SYS_PER_FC')

    def test_incomplete_build_and_overrides(self):
        base, cur = build(self.base), build(self.cur)
        self.check(base, cur, 2, 'cannot be combined', '--allow-define', 'RF2040_APP')
        self.check(base, cur, 2, 'cannot be combined', '--roots', '/dev/null')
        commands = cur / 'compile_commands.json'
        entries = json.loads(commands.read_text())
        commands.write_text(json.dumps(entries * 2))
        self.check(base, cur, 2, 'multiple compile commands')
        commands.unlink()
        self.check(base, cur, 2, 'compile_commands.json')
        (cur / 'CMakeCache.txt').unlink()
        self.check(base, cur, 2, 'CMakeCache.txt')

    def test_flag_immediately_after_compile_only(self):
        base, cur = build(self.base), build(self.cur)
        for directory, value in [(base, 1), (cur, 2)]:
            commands = directory / 'compile_commands.json'
            entries = json.loads(commands.read_text())
            args = entries[0]['arguments']
            args.insert(args.index('-c') + 1, '-DWHICH=%d' % value)
            subprocess.run(args, check=True)
            commands.write_text(json.dumps(entries))
        self.check(base, cur, 1, 'compile flags differ')

    def test_strict_roots_and_reach(self):
        base = build(self.base)
        self.check(base, build(self.cur, change='env_half'), 1, 'FAIL env_half')
        self.check(base, build(self.cur, change='helper'), 1, 'FAIL helper (via timed)')
        self.check(base, build(self.cur, table=8), 1, 'FAIL data')
        self.check(base, build(self.cur, new=True), 1, 'new RAM function new_root')
        self.check(base, build(self.cur, flash=['env_half']), 1, 'section .time_critical.env_half missing')
        self.check(build(self.base, flash=['env_half']), build(self.cur), 1, 'FAIL moved env_half')

    def test_legacy_demo_exception_only(self):
        cur = build(self.cur, extra=['-DPICO_STACK_SIZE=4096'])
        self.check(build(self.base), cur, 1, 'compile flags differ')
        self.check(build(self.base), cur, 1, 'FAIL moved env_half', legacy=True)
        self.check(build(self.base, app=False), cur, 0, 'moved to .time_critical', legacy=True)


if __name__ == '__main__':
    unittest.main()
