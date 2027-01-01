#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The ISO 14443B and ISO 15693 chip-TX tag HAL entry points of src/hal/tag.c
on the host (docs/m2c-iso14b-design.md §6.1, §6.2, §7.2;
docs/m2c-iso15693-design.md §7.2, §13 S3): extracts the REAL text of
chip_rearm(), rf_tag_chip_init(), rf_tag_tx_chip_at(), rf_tag_chip_init_ex(),
rf_tag_tx_chip16_at() and rf_tag_env_rx_init(), and (M3, docs/m3-design.md
§3.6) fel_rearm(), rf_tag_felica_init(), rf_tag_sm2_preload/_owner/_offset/
_release() and rf_tag_env_rx_release() (plus the #defines and statics
they use) from tag.c, rewrites their PIO1 register accesses (TX FIFO writes,
FSTAT, FDEBUG, SM2 CLKDIV) into calls of the model in
tests/host/fwtest_tag_14b_hal.c, compiles that harness with the host compiler
(-Wall -Wextra -Werror, the ratio under test) and runs it. The harness checks
the init calls' pins and dividers on both boards (incl. the 15693 SM2 CLKDIV
write, 2 * RF_SYS_PER_FC) and both TX sequences' late rule, chip stream (8/fc
| 16/fc chips at the divider the code programmed), tail masking, completion
time, limit_us and underrun behaviour (see its header).

Then it re-runs the harness on mutated copies of the extracted text and
requires every mutation to FAIL (the review findings of 14B S3: env divider
and pin, chip pin and divider, the late threshold, end_el, the tail mask on
the preload and the feed path, the re-arm on the late exit; 15693 S3: the
doubled divider and its field, the chip-length rules of _ex, the 80-tick
end_el, the nchips / 4 of limit_us, the chip-length check and the copied
late / tail / re-arm rules of rf_tag_tx_chip16_at).

Any register access in the extracted functions this model does not know
(another `pio->` field, pwm_hw / timer_hw / sio_hw) fails the test: extend
the model with it.

Usage: test_tag_14b_hal.py [--ratio N] [--out DIR] [firmware dir]
  ratio: --ratio N, else env RF_SYS_PER_FC, else 25; HOSTCC (default gcc);
  build files go to DIR (default: a temporary directory), never the tree.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from pio_sim import sys_per_fc  # noqa: E402

ARGS = sys.argv[1:]
RATIO = sys_per_fc(ARGS)
OUT = None
if '--out' in ARGS:
    i = ARGS.index('--out')
    OUT = ARGS[i + 1]
    del ARGS[i:i + 2]
FW = os.path.abspath(ARGS[0]) if ARGS else os.path.abspath(os.path.join(HERE, '..', '..'))
CC = os.environ.get('HOSTCC', 'gcc')
TAG_C = os.path.join(FW, 'src', 'hal', 'tag.c')

FUNCS = [
    ('chip_rearm', r'TAG_INLINE void chip_rearm\(void\)'),
    ('rf_tag_chip_init', r'\nbool rf_tag_chip_init\(void\)'),
    ('rf_tag_tx_chip_at', r'\nrf_status_t __time_critical_func\(rf_tag_tx_chip_at\)\('),
    ('rf_tag_chip_init_ex', r'\nbool rf_tag_chip_init_ex\(uint32_t chip_nfc\)'),
    ('rf_tag_tx_chip16_at', r'\nrf_status_t __time_critical_func\(rf_tag_tx_chip16_at\)\('),
    ('rf_tag_env_rx_init', r'\nbool rf_tag_env_rx_init\(void\)'),
    # M3 (docs/m3-design.md §3.6): SM2 release / re-claim between tag personalities
    ('fel_rearm', r'TAG_INLINE void fel_rearm\(void\)'),
    ('rf_tag_felica_init', r'\nbool rf_tag_felica_init\(void\)'),
    ('rf_tag_sm2_preload', r'\nbool rf_tag_sm2_preload\(void\)'),
    ('rf_tag_sm2_owner', r'\nrf_tag_sm2_t rf_tag_sm2_owner\(void\)'),
    ('rf_tag_sm2_offset', r'\nint rf_tag_sm2_offset\(rf_tag_sm2_t which\)'),
    ('rf_tag_sm2_release', r'\nvoid rf_tag_sm2_release\(void\)'),
    ('rf_tag_env_rx_release', r'\nvoid rf_tag_env_rx_release\(void\)'),
]
DEFINES = ['TAG_INLINE', 'RF_TAG_RX_PIO', 'TAG_PIO', 'TX_FIFO_DEPTH', 'TIGHT_SPIN_CYC', 'TIGHT_SPIN_TICKS',
           'TIGHT_SPIN_MAX', 'END_MARGIN_TICKS', 'TX_MARGIN_US', 'FDEBUG_SM', 'CHIP_SM', 'CHIP_TXFULL_BIT',
           'CHIP_TXEMPTY_BIT', 'CHIP_TXSTALL_BIT', 'MAX_CHIPS', 'ENV_PIO', 'ENV_SM', 'FEL_SM']

# (name, function, old, new): each `old` must occur exactly once in that function
MUTATIONS = [
    ('env divider /1 (RF_RX_ENV_CLKDIV)', 'rf_tag_env_rx_init', 'RF_TAG_ENV_CLKDIV)', 'RF_RX_ENV_CLKDIV)'),
    ('env pin = pe_sh', 'rf_tag_env_rx_init', '31u - (uint)s_hw.pe_sh', '(uint)s_hw.pe_sh'),
    ('chip pin = tag-RX', 'rf_tag_chip_init', '(uint)d.mod_pin', '(uint)(31u - d.pe_sh)'),
    ('chip divider = tag tick', 'rf_tag_chip_init', 'RF_TX_CHIP_CLKDIV)', 'RF_TAG_ENV_CLKDIV)'),
    ('late threshold -400', 'rf_tag_tx_chip_at', 'if (ahead < -1)', 'if (ahead < -400)'),
    ('late threshold 0', 'rf_tag_tx_chip_at', 'if (ahead < -1)', 'if (ahead < 0)'),
    ('end_el nchips*8', 'rf_tag_tx_chip_at', 'nchips * RF_TAG_CHIP_TICKS', 'nchips * 8u'),
    ('end_el without margin - 8', 'rf_tag_tx_chip_at', '+ END_MARGIN_TICKS;', '- 8u;'),
    ('limit_us without margin', 'rf_tag_tx_chip_at', '+ nchips + TX_MARGIN_US;', '+ nchips;'),
    ('preload tail not masked', 'rf_tag_tx_chip_at',
     'for (; i < nwords && i < TX_FIFO_DEPTH; i++) {\n        pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];',
     'for (; i < nwords && i < TX_FIFO_DEPTH; i++) {\n        pio->txf[CHIP_SM] = words[i];'),
    ('feed tail not masked', 'rf_tag_tx_chip_at',
     'if (!(pio->fstat & CHIP_TXFULL_BIT)) {\n            pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];',
     'if (!(pio->fstat & CHIP_TXFULL_BIT)) {\n            pio->txf[CHIP_SM] = words[i];'),
    ('no re-arm on the late exit', 'rf_tag_tx_chip_at',
     'if (ahead < -1) {\n        chip_rearm();', 'if (ahead < -1) {'),
    ('tight poll enables 3 ticks early', 'rf_tag_tx_chip_at',
     'if ((int16_t)(uint16_t)(e16 - tb_now()) <= 0) {', 'if ((int16_t)(uint16_t)(e16 - tb_now()) <= 3) {'),
    # ISO 15693 (docs/m2c-iso15693-design.md §7.2): rf_tag_chip_init_ex / rf_tag_tx_chip16_at
    ('_ex(16) divider not doubled', 'rf_tag_chip_init_ex',
     'RF_TX_CHIP16_CLKDIV << PIO_SM0_CLKDIV_INT_LSB', 'RF_TX_CHIP_CLKDIV << PIO_SM0_CLKDIV_INT_LSB'),
    ('_ex(16) divider in the FRAC field', 'rf_tag_chip_init_ex',
     'RF_TX_CHIP16_CLKDIV << PIO_SM0_CLKDIV_INT_LSB', 'RF_TX_CHIP16_CLKDIV << 8u'),
    ('_ex(16) divider write dropped', 'rf_tag_chip_init_ex',
     'pio->sm[CHIP_SM].clkdiv = RF_TX_CHIP16_CLKDIV << PIO_SM0_CLKDIV_INT_LSB;', '(void)pio;'),
    ('_ex accepts other chip lengths', 'rf_tag_chip_init_ex',
     'if (chip_nfc != 8u && chip_nfc != 16u) {', 'if (chip_nfc == 0u) {'),
    ('_ex: another length after the first is true', 'rf_tag_chip_init_ex',
     'return cur == chip_nfc;', 'return true;'),
    ('_ex ignores a direct rf_tag_chip_init()', 'rf_tag_chip_init_ex',
     '(s_chip_ready ? 8u : 0u)', '0u'),
    ('_ex does not record the chip length', 'rf_tag_chip_init_ex',
     's_chip_nfc = chip_nfc;', ''),
    ('chip16 accepts the 8/fc init', 'rf_tag_tx_chip16_at',
     'if (s_chip_nfc != 16u ||', 'if (!s_chip_ready ||'),
    ('chip16 end_el with 40-tick chips', 'rf_tag_tx_chip16_at',
     'nchips * RF_TAG_CHIP16_TICKS', 'nchips * RF_TAG_CHIP_TICKS'),
    ('chip16 limit_us without nchips / 4', 'rf_tag_tx_chip16_at',
     '+ nchips + nchips / 4u + TX_MARGIN_US;', '+ nchips + TX_MARGIN_US;'),
    ('chip16 late threshold 0', 'rf_tag_tx_chip16_at', 'if (ahead < -1)', 'if (ahead < 0)'),
    ('chip16 preload tail not masked', 'rf_tag_tx_chip16_at',
     'for (; i < nwords && i < TX_FIFO_DEPTH; i++) {\n        pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];',
     'for (; i < nwords && i < TX_FIFO_DEPTH; i++) {\n        pio->txf[CHIP_SM] = words[i];'),
    ('chip16 feed tail not masked', 'rf_tag_tx_chip16_at',
     'if (!(pio->fstat & CHIP_TXFULL_BIT)) {\n            pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];',
     'if (!(pio->fstat & CHIP_TXFULL_BIT)) {\n            pio->txf[CHIP_SM] = words[i];'),
    ('chip16 no re-arm on the late exit', 'rf_tag_tx_chip16_at',
     'if (ahead < -1) {\n        chip_rearm();', 'if (ahead < -1) {'),
    ('chip16 no re-arm at the end', 'rf_tag_tx_chip16_at',
     'PIO_CTRL_SM_ENABLE_LSB + CHIP_SM));\n    chip_rearm();', 'PIO_CTRL_SM_ENABLE_LSB + CHIP_SM));'),
    ('chip16 tight poll enables 3 ticks early', 'rf_tag_tx_chip16_at',
     'if ((int16_t)(uint16_t)(e16 - tb_now()) <= 0) {', 'if ((int16_t)(uint16_t)(e16 - tb_now()) <= 3) {'),
    # long frames (§7.1: 15693 cap answers 41682 | 41794 chips, MAX_CHIPS 65535)
    ('chip16 rejects > 32767 chips', 'rf_tag_tx_chip16_at', 'nchips > MAX_CHIPS', 'nchips > 32767u'),
    ('chip16 rejects > 41794 chips', 'rf_tag_tx_chip16_at', 'nchips > MAX_CHIPS', 'nchips > 41794u'),
    ('chip8 rejects > 32767 chips', 'rf_tag_tx_chip_at', 'nchips > MAX_CHIPS', 'nchips > 32767u'),
    # M3 SM2 release / re-claim (docs/m3-design.md §3.6)
    ('release keeps SM2 claimed', 'rf_tag_sm2_release', 'pio_sm_unclaim(pio, FEL_SM);', '(void)pio;'),
    ('release keeps the chip length', 'rf_tag_sm2_release', 's_chip_nfc = 0u;', ''),
    ('release keeps the chip ready flag', 'rf_tag_sm2_release', 's_chip_ready = false;', ''),
    ('release re-arms FeliCa with the chip program', 'rf_tag_sm2_release',
     'if (s_fel_ready) {\n        fel_rearm();', 'if (s_fel_ready) {\n        chip_rearm();'),
    ('felica re-init adds its program again', 'rf_tag_felica_init',
     '(s_fel_off >= 0) ? s_fel_off : rf_tx_felica_add(pio, oe_mode)', 'rf_tx_felica_add(pio, oe_mode)'),
    ('chip re-init adds its program again', 'rf_tag_chip_init',
     '(s_chip_off >= 0) ? s_chip_off : rf_tx_chip_add(pio, oe_mode)', 'rf_tx_chip_add(pio, oe_mode)'),
    ('preload does not cache the FeliCa offset', 'rf_tag_sm2_preload', 's_fel_off = off;', ''),
    ('owner never reports chip16', 'rf_tag_sm2_owner',
     's_chip_nfc == 16u ? RF_TAG_SM2_CHIP16 : RF_TAG_SM2_CHIP8', 'RF_TAG_SM2_CHIP8'),
    ('env release keeps PIO0 SM2 claimed', 'rf_tag_env_rx_release', 'pio_sm_unclaim(pio, ENV_SM);', ''),
    ('env release keeps the ready flag', 'rf_tag_env_rx_release', 's_env_ready = false;', ''),
]

fails = []


def fail(msg):
    fails.append(msg)
    print('FAIL ' + msg)


def code_only(txt):
    txt = re.sub(r'/\*.*?\*/', lambda m: '\n' * m.group(0).count('\n'), txt, flags=re.S)
    return re.sub(r'//[^\n]*', '', txt)


def extract_func(src, sig):
    m = re.search(sig, src)
    if not m:
        return None
    a = m.start() + (1 if src[m.start()] == '\n' else 0)
    b = src.index('{', m.end())
    depth = 0
    for j in range(b, len(src)):
        if src[j] == '{':
            depth += 1
        elif src[j] == '}':
            depth -= 1
            if depth == 0:
                return src[a:j + 1]
    return None


def extract_define(src, name):
    m = re.search(r'^#define %s\b(?:[^\n]*\\\n)*[^\n]*$' % re.escape(name), src, re.M)
    return m.group(0) if m else None


def rewrite(body, name):
    """PIO1 FIFO / status accesses -> model calls; anything else unknown fails."""
    b = re.sub(r'pio->txf\[([^\]]+)\]\s*=\s*([^;]+);', r'mock_txf_w(pio, \1, \2);', body)
    b = re.sub(r'pio->fdebug\s*=(?!=)\s*([^;]+);', r'mock_fdebug_w(pio, \1);', b)
    b = re.sub(r'pio->sm\[([^\]]+)\]\.clkdiv\s*=(?!=)\s*([^;]+);', r'mock_sm_clkdiv_w(pio, \1, \2);', b)
    b = b.replace('pio->fdebug', 'mock_fdebug_r(pio)').replace('pio->fstat', 'mock_fstat_r(pio)')
    left = sorted(set(re.findall(r'\bpio->(\w+)', b)) - {'ctrl'})
    hw = sorted(set(re.findall(r'\b(\w+_hw)\b', b)) - {'s_hw'})
    if left or hw:
        fail('%s: register accesses the host model does not know: %s' % (name, left + hw))
    return b


def gen_extract(funcs, defines, statics):
    out = ['/* generated by tests/host/test_tag_14b_hal.py from src/hal/tag.c: do not edit */']
    out += [d for d in defines]
    out += statics
    for name, _ in FUNCS:
        out.append(rewrite(funcs[name], name))
    return '\n\n'.join(out) + '\n'


def build_run(tag, text, bdir, sdk_inc, quiet):
    gdir = os.path.join(bdir, tag)
    os.makedirs(gdir, exist_ok=True)
    with open(os.path.join(gdir, 'tag14b_hal_extract.h'), 'w') as f:
        f.write(text)
    exe = os.path.join(gdir, 'fwtest_tag_14b_hal')
    inc = ['-I' + gdir, '-I' + os.path.join(HERE, 'mock')] + \
          ['-I' + os.path.join(FW, p) for p in ('src', 'src/hal', 'src/engine', 'src/proto', 'src/board', 'config')] + sdk_inc
    cmd = [CC, '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-DRF_SYS_PER_FC=%d' % RATIO] + inc + \
          ['-o', exe, os.path.join(HERE, 'fwtest_tag_14b_hal.c'),
           os.path.join(FW, 'src', 'board', 'rf_board.c'), os.path.join(FW, 'src', 'board', 'rf_board_derive.c')]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        return 'build', r.stdout + r.stderr
    r = subprocess.run([exe], capture_output=True, text=True, timeout=300)
    return r.returncode, r.stdout + r.stderr


def main():
    print('test_tag_14b_hal: RF_SYS_PER_FC = %d' % RATIO)
    src = open(TAG_C).read()
    code = code_only(src)
    funcs = {}
    for name, sig in FUNCS:
        body = extract_func(code, sig)
        if body is None:
            fail('%s not found in src/hal/tag.c' % name)
            return 1
        funcs[name] = body
    defines = []
    for d in DEFINES:
        t = extract_define(code, d)
        if t is None:
            fail('#define %s not found in src/hal/tag.c' % d)
            return 1
        defines.append(t)
    statics = re.findall(r'^static (?:bool|uint32_t|int)\s+s_(?:fel|chip|env)_\w+(?:\s*=\s*-1)?;[^\n]*$',
                         src, re.M)
    if len(statics) != 11:
        fail('tag.c: want the 11 statics s_fel_ready/s_fel_jmp/s_fel_off/s_chip_ready/s_chip_jmp/s_chip_nfc/'
             's_chip_off/s_env_ready/s_env_pull/s_env_mov_x/s_env_jmp, found %s' % statics)
    # the state the harness provides in rf_tag_init()'s place
    init = extract_func(code, r'\nbool rf_tag_init\(void\)') or ''
    if 's_hw.pe_sh = d.pe_sh;' not in ' '.join(init.split()):
        fail('rf_tag_init(): s_hw.pe_sh = d.pe_sh (the harness sets the cached pin state that way)')

    sdk = os.environ.get('PICO_SDK_PATH', '')
    regs = os.path.join(sdk, 'src', 'rp2040', 'hardware_regs', 'include')
    sdk_inc = ['-I' + regs] if sdk and os.path.isfile(os.path.join(regs, 'hardware', 'regs', 'pio.h')) else []

    tmp = None
    bdir = OUT
    if bdir is None:
        tmp = bdir = tempfile.mkdtemp()
    else:
        bdir = os.path.join(os.path.abspath(bdir), 'tag14b_hal')
        os.makedirs(bdir, exist_ok=True)
    try:
        rc, log = build_run('real', gen_extract(funcs, defines, statics), bdir, sdk_inc, False)
        sys.stdout.write(log)
        if rc != 0:
            fail('fwtest_tag_14b_hal on the real tag.c text: %s' % ('build failed' if rc == 'build' else 'exit %s' % rc))
        caught = 0
        for k, (mname, fn, old, new) in enumerate(MUTATIONS):
            n = funcs[fn].count(old)
            if n != 1:
                fail('mutation "%s": anchor found %d times in %s (update this test)' % (mname, n, fn))
                continue
            mf = dict(funcs)
            mf[fn] = funcs[fn].replace(old, new)
            mrc, mlog = build_run('mut%02d' % k, gen_extract(mf, defines, statics), bdir, sdk_inc, True)
            if mrc == 'build':
                fail('mutation "%s": does not build\n%s' % (mname, mlog))
            elif mrc == 0:
                fail('mutation "%s" NOT caught' % mname)
            else:
                first = next((l for l in mlog.splitlines() if l.startswith('FAIL')), '?')
                print('mutation "%s" caught: %s' % (mname, first.split(': ', 1)[-1][:110]))
                caught += 1
        print('test_tag_14b_hal: %d of %d mutations caught' % (caught, len(MUTATIONS)))
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)
    print('test_tag_14b_hal: %d failures' % len(fails))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
