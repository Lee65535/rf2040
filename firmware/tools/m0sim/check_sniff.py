#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_sniff.py — tag-on 14A sniff decode budget on the real app ELF (docs/m3-design.md §8.2, M3-S6).

  check_sniff.py <app elf> <capture> [--ratio 25|10] [--xip always-miss|cold] [--max-clk-per-word N]
                 [--glue-clk N] [--xip-contention N] [--apb-wait N] [--corrupt-frame I] [-v]

<capture> is a synthetic air capture written by the host test (tests/host/test_sniff14a_dec.c with
SNIFF_CAPTURE=<file>, same ratio): the meter words of both channels with their clk_sys push times (PIO0
SM1 rf_rx_env START/END run words, PIO1 SM0 rf_rx_pause words) and the frames on the air.

The bench runs the ELF's own decode path in the m0sim core (cycle model, XIP model):
  * rf_sniff_tagon_dec() (src/sniff/sniff14a.c) configures the decoder over the arena exactly as a tag-on
    session does; rf_sniff_ring_init arms the record ring over the arena's record buffer;
  * the two DMA write rings are modelled in Python: a word is in its ring once the CPU clock passed its
    push time, the absolute write positions are those counts;
  * the CPU loop is the session body's: rf_sniff_dec_poll(d, env_wr, pw_wr, now, RF_SNIFF_POLL_WORDS) with
    now = CPU clock - RF_SNIFF_NOW_MARGIN_US; the CPU clock advances by each poll's cycles plus a glue
    estimate (--glue-clk: the flash glue of tagon_poll, time read + DMA positions + overrun checks, not
    simulated) and, when caught up, idles to the next push.

Gates (exit 1 on a violation):
  G1 budget: poll cycles / env words <= 435 clk at ratio 25, <= 174 at ratio 10 (§8.2: 50 % of the
     ~390 k words/s worst case), with --xip always-miss (the default: every flash fetch misses, 30 SCK x
     the boot2 divider per 8-byte line) — the decode path must live in SRAM (D-S6.6);
  G2 no ring overrun: check the firmware's 16-word margin before and after each productive poll,
     using the pre-poll read positions in both checks;
  G3 decode: the records drained with rf_sniff_rec_get equal the capture's frames (count, order, dir,
     nbits, data, odd parity of every whole byte, CRC_OK exactly on the CRC frames, no ERR / COLL / TRUNC /
     PAR_ERR / OVERFLOW flag, t_nfc within 16/fc of the frame's SOF);
  G4 no library stub but the ROM-backed mem* (division, 64-bit multiply, ...: flash routines) is called
     inside the polls. memcpy / memset (struct copies in rx_decode.c) are allowed: their SDK wrapper is 3
     flash instructions + 1 literal into the boot ROM routine; each call is charged 4 XIP misses + 10 + n
     clk (always-miss) and counted in the report.
  G5 meter enable skew (M3-S6 review fix): rf_sniff_meters_start (src/hal/capture.c) run alone with both
     ring flags set and every flash fetch missing: exactly one store to PIO0 CTRL (SET alias, SM1 enable)
     then one to PIO1 CTRL (SET alias, SM0 enable + its CLKDIV_RESTART), both with PRIMASK set, at most
     SKEW_MAX clk apart (the channels' common time base, test_sniff_meters.py models 1-3 clk; 1/fc = 25 clk
     at ratio 25). A flash-resident version measured 246 clk here (a literal-pool and an instruction miss
     between the stores).
Bus models (M3-S7a, m3-design.md §2.4, §15.15): --xip-contention N makes every XIP miss (always-miss:
every flash access) wait for N core1 line refills too (N = 1 bounds the core1 / core1-sa models: a core0 miss
there waits for at most the one core1 refill in flight); --apb-wait N adds N clk to every core0 APB access.
S7a review fix: a configured part must act, or the run FAILs. XIP contention charges every flash miss,
including the 64 default glue misses (r10 can execute the poll entirely from SRAM, without ROM calls).
The polls make no APB access (SRAM decoder + PIO / DMA on the AHB), so --apb-wait N is charged
on the unsimulated glue instead, GLUE_APB_READS x N clk per poll (tagon_poll's time_us_64 = 3 TIMER reads and
the session loop's time_us_32 = 1), and reported; an APB access inside the polls is charged by the model.
--corrupt-frame I (negative control of G3): the capture's frame I gets its first data byte's bit 0 flipped
before the check, so G3 must FAIL at record I (tests/host/run.sh runs it).
Exit 0 pass, 1 violation, 2 setup / simulation error, 3 Python dependencies missing.
"""
import argparse
from bisect import bisect_right
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import m0sim
    from m0sim import Core, Elf, SimError, install_sdk_stubs
    from elftools.elf.elffile import ELFFile
except ImportError as ex:
    print('check_sniff: SKIP (%s)' % ex)
    sys.exit(3)

BUDGET = {25: 435, 10: 174}         # §8.2 gate, clk_sys per env word
SKEW_MAX = 8                        # G5: clk between the two meter enables
GLUE_APB_READS = 4                  # APB (TIMER) reads of the unsimulated glue per poll (see the docstring)
PIO_CTRL_SET = {0x50202000: 'PIO0', 0x50302000: 'PIO1'}   # PIOx_BASE + CTRL (0) + the SET alias (0x2000)
FC_HZ = 13.56e6
NOW_MARGIN_US = 8                   # RF_SNIFF_NOW_MARGIN_US (src/sniff/sniff14a.h)
POLL_WORDS = 512                    # RF_SNIFF_POLL_WORDS
OVR_MARGIN = 16                     # RF_SNIFF_OVR_MARGIN
SCRATCH = 0x20060000                # rec_get output (mapped, above the 264 KB SRAM: m0sim scratch)
ROM_MEM = ('memcpy', 'memset', '__aeabi_memcpy', '__aeabi_memcpy4', '__aeabi_memcpy8', '__aeabi_memset',
           '__aeabi_memclr', '__aeabi_memclr4', '__aeabi_memclr8')
F_DIR, F_CRC, F_PAR, F_OVF, F_TRUNC, F_ERR, F_COLL = 1, 2, 4, 8, 16, 32, 64


class AlwaysMiss:
    """xip_lines stand-in: no line is ever cached (every flash fetch pays the miss)."""
    def __contains__(self, _):
        return False

    def add(self, _):
        pass


def load_capture(path):
    with open(path, 'rb') as f:
        b = f.read()
    if len(b) < 20 or b[:4] != b'SNF1':
        raise SimError('%s: not a SNF1 capture' % path)
    ratio, n_env, n_pw, n_exp = struct.unpack_from('<4I', b, 4)
    o = 20
    if not n_env or not n_pw or 12 * (n_env + n_pw + n_exp) > len(b) - o:
        raise SimError('%s: empty meter or truncated SNF1 capture' % path)
    env, pw, exp = [], [], []
    for meter, count in ((env, n_env), (pw, n_pw)):
        for _ in range(count):
            word = struct.unpack_from('<QI', b, o)
            if meter and word[0] < meter[-1][0]:
                raise SimError('%s: non-monotonic meter timestamps' % path)
            meter.append(word)
            o += 12
    for _ in range(n_exp):
        if o + 12 > len(b):
            raise SimError('%s: truncated frame header' % path)
        sof, dr, crc, nb = struct.unpack_from('<QBBH', b, o)
        o += 12
        k = (nb + 7) // 8
        if o + k > len(b):
            raise SimError('%s: truncated frame payload' % path)
        exp.append((sof, dr, crc, nb, b[o:o + k]))
        o += k
    if o != len(b):
        raise SimError('%s: trailing bytes after SNF1 frames' % path)
    return ratio, env, pw, exp


def dwarf_structs(path, names):
    elf = Elf.__new__(Elf)
    elf.WANT = tuple(names)
    with open(path, 'rb') as f:
        return elf._scan_dwarf(ELFFile(f))


def parse_records(raw):
    out, o = [], 0
    while o + 8 <= len(raw):
        t, fl, pr, nb = struct.unpack_from('<IBBH', raw, o)
        k = (nb + 7) // 8
        data = raw[o + 8:o + 8 + k]
        par = raw[o + 8 + k:o + 8 + k + (k + 7) // 8]
        out.append((t, fl, pr, nb, data, par))
        o += 8 + k + (k + 7) // 8
    return out


def meter_skew(elf, flash_div):
    """G5: (fails, report line). rf_sniff_meters_start alone, both ring flags set, every flash fetch missing."""
    fn = elf.func.get('rf_sniff_meters_start')
    if fn is None:
        return ['G5 no rf_sniff_meters_start in the ELF'], ''
    core = Core(flash_div, trace_irq=True, bus=m0sim.bus_model())
    core.load_elf(elf)
    core.xip_lines = AlwaysMiss()
    for n in ('s_env_ring_on', 's_pw_ring_on'):
        loc = elf.obj.get(n)
        if not loc or len(loc) != 1:
            return ['G5 no unique %s symbol (capture.c ring flags)' % n], ''
        core.uc.mem_write(loc[0][0], b'\x01')
    log = []

    class Periph:
        def read(self, a, t):
            return None

        def write(self, a, v, t):
            if a in PIO_CTRL_SET:
                log.append((PIO_CTRL_SET[a], v, t, core.irq_masked))

    core.periph = Periph()
    r = core.call(fn)
    fails = []
    if r & 0xFF != 1:
        fails.append('G5 rf_sniff_meters_start returned %d with both rings armed' % r)
    names = [x[0] for x in log]
    if names != ['PIO0', 'PIO1']:
        fails.append('G5 PIO CTRL SET stores %s, want PIO0 then PIO1' % names)
        return fails, ''
    (_, v0, t0, m0), (_, v1, t1, m1) = log
    if v0 != 1 << 1 or v1 != (1 << 0) | (1 << 8):
        fails.append('G5 enable values 0x%x / 0x%x, want 0x2 (SM1) / 0x101 (SM0 + CLKDIV_RESTART)' % (v0, v1))
    if not (m0 and m1):
        fails.append('G5 IRQs not masked across the enables (%s, %s)' % (m0, m1))
    if t1 - t0 > SKEW_MAX:
        fails.append('G5 meter enable skew %d clk > %d (XIP misses between the stores?)' % (t1 - t0, SKEW_MAX))
    line = ('  meter enables (rf_sniff_meters_start, xip always-miss): PIO0 SM1 at clk %d, PIO1 SM0 at clk %d: '
            'skew %d clk (limit %d), IRQs masked' % (t0, t1, t1 - t0, SKEW_MAX))
    return fails, line


def run(args):
    elf = Elf(args.elf)
    for n in ('rf_sniff_tagon_dec', 'rf_sniff_dec_poll', 'rf_sniff_ring_init', 'rf_sniff_rec_get'):
        if n not in elf.func:
            raise SimError('%s: no %s (not an RF2040_APP build with the S6 sniffer)' % (args.elf, n))
    det = elf.detect_ratio()
    R = args.ratio or det
    if R is None:
        raise SimError('cannot detect the clock ratio; pass --ratio')
    if det is not None and det != R:
        raise SimError('ELF built for ratio %d, --ratio %d' % (det, R))
    cratio, env, pw, exp = load_capture(args.capture)
    if cratio != R:
        raise SimError('capture written for ratio %d, ELF ratio %d' % (cratio, R))
    if args.corrupt_frame is not None:
        i = args.corrupt_frame
        if not 0 <= i < len(exp) or not exp[i][4]:
            raise SimError('--corrupt-frame %d: the capture has %d frames (or frame %d has no data byte)'
                           % (i, len(exp), i))
        sof, dr, crc, nb, data = exp[i]
        exp[i] = (sof, dr, crc, nb, bytes([data[0] ^ 1]) + data[1:])
        print('check_sniff: negative control: capture frame %d data byte 0 bit 0 flipped (G3 must FAIL)' % i)
    st = dwarf_structs(args.elf, ('rf_sniff_dec_cfg_t', 'rf_sniff_dec_t', 'rf_sniff_dec_stats_t'))
    for n in ('rf_sniff_dec_cfg_t', 'rf_sniff_dec_t', 'rf_sniff_dec_stats_t'):
        if n not in st:
            raise SimError('no DWARF layout of %s in %s' % (n, args.elf))
    cfg = st['rf_sniff_dec_cfg_t'][1]
    dec = st['rf_sniff_dec_t'][1]
    sts = st['rf_sniff_dec_stats_t'][1]

    flash_div = 4 if R == 25 else 2
    skew_fails, skew_line = meter_skew(elf, flash_div)
    core = Core(flash_div, bus=m0sim.bus_model())
    core.load_elf(elf)
    stubs = []
    in_poll = [False]

    rom_calls = [0]

    def on_stub(name):
        if not in_poll[0]:
            return
        if name in ROM_MEM:
            # ROM-backed: the SDK wrapper is 3 flash instructions + 1 literal (ldr, ldr, bx), the copy runs
            # in the boot ROM (no XIP). The stub charged its first instruction's miss + 10 + n clk; add
            # the other 3 misses (always-miss) so the wrapper is paid in full.
            rom_calls[0] += 1
            core.cyc += 3 * core.flash_miss
            return
        stubs.append('%s (from %s)' % (name, elf.fname(core.uc.reg_read(m0sim.UC_ARM_REG_LR) & ~1)))
    install_sdk_stubs(core, elf, on_stub)
    uc = core.uc

    def u32(a):
        return struct.unpack('<I', bytes(uc.mem_read(a, 4)))[0]

    d = core.call(elf.func['rf_sniff_tagon_dec'])
    if d == 0:
        raise SimError('rf_sniff_tagon_dec() returned NULL (rf_sniff_dec_init refused the arena config)')
    c0 = d + dec['c']
    env_base, env_words = u32(c0 + cfg['env']), u32(c0 + cfg['env_words'])
    pw_base, pw_words = u32(c0 + cfg['pw']), u32(c0 + cfg['pw_words'])
    ring = u32(c0 + cfg['ring'])
    arena = elf.obj.get('rf_arena')
    if not arena:
        raise SimError('no rf_arena symbol')
    a_base, a_size = arena[0]
    rec_buf, rec_cap = pw_base + 4 * pw_words, 16384
    if not (a_base <= env_base and rec_buf + rec_cap <= a_base + a_size):
        raise SimError('record buffer 0x%08x + %d outside rf_arena 0x%08x + %d' % (rec_buf, rec_cap, a_base, a_size))
    if not core.call(elf.func['rf_sniff_ring_init'], (ring, rec_buf, rec_cap)):
        raise SimError('rf_sniff_ring_init refused')
    print('check_sniff: %s r%d, xip %s: env ring 0x%08x (%d words), pause ring 0x%08x (%d words), '
          'records 0x%08x (%d B); capture %d env + %d pause words, %d frames, %.1f ms of air'
          % (args.elf, R, args.xip, env_base, env_words, pw_base, pw_words, rec_buf, rec_cap,
             len(env), len(pw), len(exp), (max(env[-1][0], pw[-1][0]) / (R * FC_HZ)) * 1e3))
    if args.xip == 'always-miss':
        core.xip_lines = AlwaysMiss()
    else:
        core.xip_lines = set()

    clk_per_us = R * FC_HZ / 1e6
    margin = int(NOW_MARGIN_US * clk_per_us)
    glue = args.glue_clk if args.glue_clk is not None else 64 * core.flash_miss + 200
    glue_contention = 64 * (core.flash_miss - core.line_clk) if args.glue_clk is None else 0
    bm = m0sim.bus_model()
    glue_apb = GLUE_APB_READS * bm.apb_wait
    glue += glue_apb
    bus0 = dict(core.bus_stats)
    poll = elf.func['rf_sniff_dec_poll']
    T = 0                     # CPU clock, clk_sys since the meters' enable
    ei = pi = 0               # words pushed into the rings
    rd_env = d + dec['env_rd']
    rd_pw = d + dec['pw_rd']
    poll_clk = 0
    polls = 0
    max_env_bl = max_pw_bl = 0
    worst_poll = 0
    t_end = max(env[-1][0], pw[-1][0]) + 2 * 384 * R + margin + 1000 * R
    guard = 0
    overrun = False
    while True:
        while ei < len(env) and env[ei][0] <= T:
            uc.mem_write(env_base + 4 * (ei & (env_words - 1)), struct.pack('<I', env[ei][1]))
            ei += 1
        while pi < len(pw) and pw[pi][0] <= T:
            uc.mem_write(pw_base + 4 * (pi & (pw_words - 1)), struct.pack('<I', pw[pi][1]))
            pi += 1
        er, pr = u32(rd_env), u32(rd_pw)
        max_env_bl = max(max_env_bl, (ei - er) & 0xFFFFFFFF)
        max_pw_bl = max(max_pw_bl, (pi - pr) & 0xFFFFFFFF)
        if max_env_bl > env_words - OVR_MARGIN or max_pw_bl > pw_words - OVR_MARGIN:
            overrun = True   # the firmware would restart and flag bit3
            break
        now = max(0, T - margin)
        c = core.cyc
        in_poll[0] = True
        k = core.call(poll, (d, ei & 0xFFFFFFFF, pi & 0xFFFFFFFF, 0, now & 0xFFFFFFFF, now >> 32, POLL_WORDS))
        in_poll[0] = False
        dc = core.cyc - c
        poll_clk += dc
        polls += 1
        worst_poll = max(worst_poll, dc)
        if k:
            # tagon_poll compares the DMA positions *after* decoding to the original read cursors.
            # A slow burst decode can cross the guard even if the next poll sees a smaller backlog.
            end = (T + dc, 0xffffffff)
            max_env_bl = max(max_env_bl, bisect_right(env, end, lo=ei) - er)
            max_pw_bl = max(max_pw_bl, bisect_right(pw, end, lo=pi) - pr)
            if max_env_bl > env_words - OVR_MARGIN or max_pw_bl > pw_words - OVR_MARGIN:
                T += dc
                overrun = True
                break
        T += dc + glue
        if k == 0:
            if ei == len(env) and pi == len(pw):
                if T >= t_end:
                    break
                T = max(T, t_end)
            else:
                nxt = min(env[ei][0] if ei < len(env) else 1 << 62, pw[pi][0] if pi < len(pw) else 1 << 62)
                T = max(T, nxt)
        guard += 1
        if guard > 10000000:
            raise SimError('bench stuck')
    bus = dict((k, core.bus_stats[k] - bus0[k]) for k in bus0)
    words_env = u32(d + dec['st'] + sts['env_words'])
    words_pw = u32(d + dec['st'] + sts['pw_words'])
    stat = {n: u32(d + dec['st'] + o) for n, o in sts.items()}

    # drain (cycles not counted: the fetch op runs between polls on core0, outside the decode budget)
    raw = b''
    while True:
        n = core.call(elf.func['rf_sniff_rec_get'], (ring, SCRATCH, 4096))
        if n == 0:
            break
        raw += bytes(uc.mem_read(SCRATCH, n))
    recs = parse_records(raw)

    fails = []
    per_word = poll_clk / max(1, words_env)
    lim = args.max_clk_per_word or BUDGET[R]
    print('  polls %d, poll clk %d (worst %d), env words %d, pause words %d: %.1f clk / env word '
          '(%.1f clk / word of both), limit %d (%s)'
          % (polls, poll_clk, worst_poll, words_env, words_pw, per_word, poll_clk / max(1, words_env + words_pw),
             lim, 'xip always-miss' if args.xip == 'always-miss' else 'xip cold'))
    print('  ROM-backed mem* calls inside the polls: %d (charged 4 XIP misses each)' % rom_calls[0])
    print('  ring backlog max: env %d / %d words, pause %d / %d words (glue estimate %d clk per poll)'
          % (max_env_bl, env_words, max_pw_bl, pw_words, glue))
    print('  decoder stats: %s' % ', '.join('%s %d' % (n, v) for n, v in sorted(stat.items())))
    if not bm.plain():
        print('  XIP contention in glue estimate: +%d clk per poll' % glue_contention)
        print('  bus model in the polls: %d XIP misses, contention +%d clk; %d APB accesses, +%d clk; glue '
              'estimate +%d clk per poll (%d APB reads x %d)' % (bus['xip_miss'], bus['xip_contention_clk'],
                                                                bus['apb_access'], bus['apb_wait_clk'], glue_apb,
                                                                GLUE_APB_READS, bm.apb_wait))
    if skew_line:
        print(skew_line)
    fails.extend(skew_fails)
    if overrun:
        fails.append('G2 ring overrun at %.2f ms of air (backlog env %d / %d, pause %d / %d); G3 not checked'
                     % (T / (R * FC_HZ) * 1e3, max_env_bl, env_words, max_pw_bl, pw_words))
    elif words_env != len(env) or words_pw != len(pw):
        fails.append('G2 words consumed %d / %d of %d / %d' % (words_env, words_pw, len(env), len(pw)))
    if per_word > lim:
        fails.append('G1 %.1f clk per env word > %d' % (per_word, lim))
    if stubs:
        fails.append('G4 library stubs called inside the polls: %s' % ', '.join(sorted(set(stubs))))
    if bm.xip_contention and not (bus['xip_contention_clk'] or glue_contention):
        fails.append('bus model never acted: --xip-contention %d charged no clk in polls or glue'
                     % bm.xip_contention)
    # G3
    bad = None
    if overrun:
        recs = exp = []
    if len(recs) != len(exp):
        bad = 'record count %d, frames %d' % (len(recs), len(exp))
    for i, (x, g) in enumerate(zip(exp, recs)):
        sof, dr, crc, nb, data = x
        t, fl, pr, gnb, gdata, gpar = g
        why = None
        if pr != 1:
            why = 'proto %d' % pr
        elif bool(fl & F_DIR) != bool(dr):
            why = 'dir'
        elif gnb != nb or gdata != data:
            why = 'data %s (%d bits) want %s (%d bits)' % (gdata.hex(), gnb, data.hex(), nb)
        elif bool(fl & F_CRC) != bool(crc):
            why = 'CRC_OK flag'
        elif fl & (F_PAR | F_OVF | F_TRUNC | F_ERR | F_COLL):
            why = 'flags 0x%02x' % fl
        else:
            for j in range(nb // 8):
                if ((gpar[j >> 3] >> (j & 7)) & 1) != (1 ^ (bin(data[j]).count('1') & 1)):
                    why = 'parity bit %d' % j
                    break
        if why is None:
            dt = (t - int(sof // R)) & 0xFFFFFFFF
            dt = dt - (1 << 32) if dt & 0x80000000 else dt
            if abs(dt) > 16:
                why = 't_nfc %d vs SOF %d (%+d/fc)' % (t, sof // R, dt)
        if why:
            bad = bad or 'record %d: %s' % (i, why)
            if args.verbose:
                print('  record %d: %s' % (i, why))
    if bad:
        fails.append('G3 %s' % bad)
    elif not overrun:
        print('  records: %d, all equal to the capture frames (t_nfc within 16/fc)' % len(recs))
    if fails:
        for f in fails:
            print('  FAIL %s' % f)
        print('check_sniff: FAIL %s r%d' % (args.elf, R))
        return 1
    print('check_sniff: PASS %s r%d (%.1f <= %d clk per env word, %s)' % (args.elf, R, per_word, lim, args.xip))
    return 0


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('elf')
    ap.add_argument('capture')
    ap.add_argument('--ratio', type=int, choices=(25, 10))
    ap.add_argument('--xip', choices=('always-miss', 'cold'), default='always-miss')
    ap.add_argument('--max-clk-per-word', type=int, default=None, help='override the §8.2 limit (what-if)')
    ap.add_argument('--glue-clk', type=int, default=None,
                    help='CPU clk added per poll for the unsimulated flash glue (default 64 XIP misses + 200)')
    # M3-S7a core1 contention on top of --xip (m3-design.md §2.4, §15.15): each XIP miss (always-miss: every
    # flash access) also waits for N core1 line refills; every core0 APB access +N clk. --xip core1 is not
    # offered here: per-access always-miss with contention >= 1 already charges more than it (D-S7a.4).
    ap.add_argument('--xip-contention', type=int, default=0)
    ap.add_argument('--apb-wait', type=int, default=0)
    ap.add_argument('--corrupt-frame', type=int, default=None, metavar='I',
                    help='negative control: flip a bit of capture frame I (G3 must FAIL)')
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args(argv)
    try:
        m0sim.set_bus_model(m0sim.BusModel(xip_contention=args.xip_contention, apb_wait=args.apb_wait))
        if not m0sim.bus_model().plain():
            print('check_sniff: %s (on top of --xip %s)' % (m0sim.bus_model().describe(), args.xip))
        return run(args)
    except (SimError, OSError) as ex:
        print('check_sniff: ERROR %s' % ex)
        return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
