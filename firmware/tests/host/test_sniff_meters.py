#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""test_sniff_meters.py — the tag-on sniff's two meters started back to back (docs/m3-design.md §8.2
"Time base", §11 S6 / §12.1 "PIO sim of PIO0 SM1 env + PIO1 SM0 pause started back to back"; M3-S6).

  RF_SYS_PER_FC=25|10 python3 test_sniff_meters.py

The REAL programs (src/pio/rf_rx_env.pio, src/pio/rf_rx_pause.pio, assembled by tools/pioasm_lite.py)
run on the cycle model (pio_sim.py) over ONE air timeline:
  * reader tap (PIO0 SM1 rf_rx_env, ÷1, gap G = 4/fc as sniff14a.c arms it): the external reader's
    carrier as comparator pulses (high R//2 of every R clk_sys period, R = clk_sys per 1/fc); no pulse
    during a reader pause or a card subcarrier dip (load modulation: 8/fc low every 16/fc, 4 per
    modulated half-bit);
  * tag tap (PIO1 SM0 rf_rx_pause, ÷RF_SYS_PER_TAG_TICK): low during each reader pause.
Both SMs are started as capture.c does for the sniff (env: X = RF_RX_ENV_X0, OSR = g, PC = idle; pause:
restart, jmp entry) and enabled as rf_sniff_meters_start does: PIO0 SM1 at clk_sys E, PIO1 SM0 (with
its clock-divider restart) at E + skew, skew = the second store a few clk_sys later.

The words are then read the way the sniff decoder does (src/sniff/sniff14a_dec.c, env_edges.h): env
event times = prefix sums of count x RF_RX_ENV_COUNT_CYCLES + offset, pause times = prefix sums of
(2 w + 5) ticks x RF_SYS_PER_TAG_TICK, BOTH from the same zero (the env enable). Checks, for skew in
0..3 clk_sys and for a pause SM enabled 1/fc late (a negative control that must be visible):
  1. every reader pause gives one pause word and one env END / START pair; every card subcarrier dip
     one env END / START pair; no FIFO drop;
  2. env START = dip end + 0..3 clk, env END = last pulse + G_eff -3..+3 clk (the env contract);
  3. decoded pause time = true pause start - skew + 0 .. 2 ticks (the decoder counts from the env
     enable; the falling edge is seen on the next tick of the SM's own phase + its 0..1 tick lag);
  4. cross-channel: for each reader pause, (pause time) - (env END time - G_eff) is the same constant
     for every pause within 1 tick + 6 clk; a back-to-back skew of 0..3 clk moves it by <= 1 tick, a
     pause SM enabled 1/fc late moves it by -1/fc (the check is sensitive); the decoder's cross-channel
     gating window (RF_ENV_GATE_PRE_NFC / _POST_NFC, several 1/fc) absorbs a few clk;
  5. order: every reader pause and card dip that are >= 1/fc apart on air come out in air order on the
     decoder's common time line.
"""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.normpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
from pio_sim import PioSM, Wave, load_header, run, sys_per_fc, sys_per_tag_tick  # noqa: E402

R = sys_per_fc(sys.argv)
TICK = sys_per_tag_tick(R)
ENV_X0 = 0x7FFFFFFF
KIND = 0x80000000
CC, OFF_S, OFF_E = 4, 0, 9
GAP_BASE, GAP_STEP = 12, 4
g = (4 * R - GAP_BASE + GAP_STEP // 2) // GAP_STEP      # rf_rx_env_gap_counts(4/fc), nearest step
G_EFF = GAP_BASE + GAP_STEP * g

fails = []
checks = 0


def check(cond, msg):
    global checks
    checks += 1
    if not cond:
        fails.append(msg)
        if len(fails) <= 30:
            print('FAIL ' + msg)
    return cond


def assemble(name, tmp):
    src = os.path.join(FW, 'src', 'pio', name + '.pio')
    out = os.path.join(tmp, name + '.h')
    subprocess.check_call([sys.executable, os.path.join(FW, 'tools', 'pioasm_lite.py'), '-o', 'c-sdk', '-v', '0',
                           src, out])
    return load_header(out)[name]


def air(e_env):
    """One exchange: a reader frame (Miller pauses) then a card burst (subcarrier dips). Returns (reader-tap
    Wave, tag-tap Wave, [(start, end, 'R'|'C')] of every dip in clk_sys, end)."""
    fc = R
    dips = []
    t = e_env + 600 * fc                  # well after the pause meter's start-up blind window (~22 ticks)
    for k, w in enumerate((28, 32, 36, 40, 30, 34)):
        s = t + k * 128 * fc + (64 * fc if k % 2 else 0)
        dips.append((s, s + w * fc, 'R'))
    t = dips[-1][1] + 1172 * fc
    for b in range(6):                    # 6 Manchester halves (64/fc), modulated ones: 4 subcarrier cycles
        if b % 3 == 2:
            continue
        for c in range(4):
            s = t + b * 64 * fc + c * 16 * fc
            dips.append((s, s + 8 * fc, 'C'))
    end = dips[-1][1] + 400 * fc
    dips.sort()
    # reader tap: carrier pulses of every 1/fc period not touching a dip
    tog = []
    di = 0
    for p in range(0, end // fc + 1):
        a = p * fc
        while di < len(dips) and dips[di][1] <= a:
            di += 1
        if di < len(dips) and dips[di][0] < a + fc and a < dips[di][1]:
            continue                       # this period overlaps a dip: no pulse
        tog += [a, a + fc // 2]
    rx = Wave(0, tog)
    tag_tog = []
    for s, e, k in dips:
        if k == 'R':
            tag_tog += [s, e]
    tg = Wave(1, tag_tog)
    return rx, tg, dips, end, tog


def env_run(prog, wave, e, n):
    sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=1, in_shift_right=True, push_thresh=32)
    sm.restart()
    sm.x, sm.osr = ENV_X0, g
    sm.exec_untimed(0x0000 | prog['offsets']['idle'])
    sm.tick = 0
    for i in range(n):
        sm.step(wave, e + i)
        sm.rx.clear()
    return sm


def scenario(env_p, pau_p, skew, tag):
    e_env = 1000
    e_pw = e_env + skew
    rx, tg, dips, end, tog = air(e_env)
    env = env_run(env_p, rx, e_env, end - e_env)
    pw = run(pau_p, tg, (end - e_pw) // TICK, TICK, start=e_pw)
    check(env.dropped == 0 and pw.dropped == 0, '%s: FIFO drops' % tag)
    # the decoder's reading, zero = the env enable
    ev, t = [], 0
    for (w, _, _, _) in env.pushed:
        st = 1 if w & KIND else 0
        t += CC * (w & 0x7FFFFFFF) + (OFF_S if st else OFF_E)
        ev.append((st, t))
    pt, tk = [], 0
    for (w, _, _, _) in pw.pushed:
        tk += 2 * w + 5
        pt.append(tk * TICK)
    reader = [d for d in dips if d[2] == 'R']
    # 1. counts: the enable START, then END / START per dip
    ok = check(len(pt) == len(reader), '%s: %d pause words for %d reader pauses' % (tag, len(pt), len(reader)))
    ok &= check(len(ev) == 1 + 2 * len(dips) and ev[0][0] == 1,
                '%s: %d env words for %d dips (+ the enable START)' % (tag, len(ev), len(dips)))
    if not ok:
        return None
    # 2. env contract per dip
    pulses_hi = set()
    for i in range(0, len(tog), 2):
        pulses_hi.add(tog[i + 1] - 1)      # last high cycle of each pulse
    last_hi = sorted(pulses_hi)
    import bisect
    for j, (s, e, k) in enumerate(dips):
        te, ts = ev[1 + 2 * j][1], ev[2 + 2 * j][1]
        lh = last_hi[bisect.bisect_left(last_hi, s) - 1] - e_env
        rise = None
        for i in range(0, len(tog), 2):
            if tog[i] >= e:
                rise = tog[i] - e_env
                break
        check(-3 <= te - G_EFF - lh <= 3, '%s dip %d (%s): END %d - G_eff - last high %d = %d' %
              (tag, j, k, te, lh, te - G_EFF - lh))
        check(0 <= ts - rise <= 3, '%s dip %d (%s): START %d - rise %d = %d' % (tag, j, k, ts, rise, ts - rise))
    # 3. pause time vs the true start (rel. to the env enable)
    # (the decoder counts the pause words from ITS zero, the env enable: a later pause enable makes every
    # decoded pause earlier by the skew; the edge is seen on the SM's next tick, + 0..1 tick lag)
    lags = [p - (s - e_env) for p, (s, _, _) in zip(pt, reader)]
    check(all(-skew <= x <= 2 * TICK - skew for x in lags),
          '%s: decoded pause - true start %s not in [-skew, 2 ticks - skew]' % (tag, lags))
    # 4. cross-channel constant
    cc = []
    for j, (s, e, k) in enumerate(dips):
        if k == 'R':
            cc.append(pt[len(cc)] - (ev[1 + 2 * j][1] - G_EFF))
    check(max(cc) - min(cc) <= TICK + 6, '%s: cross-channel offsets spread %s' % (tag, cc))
    # 5. order on the common time line (reader: pause time; card: env END - G_eff of its dip)
    tl = []
    ri = 0
    for j, (s, e, k) in enumerate(dips):
        if k == 'R':
            tl.append((pt[ri], s, k))
            ri += 1
        else:
            tl.append((ev[1 + 2 * j][1] - G_EFF, s, k))
    for a in range(len(tl)):
        for b in range(len(tl)):
            if tl[a][1] + R <= tl[b][1]:
                if not check(tl[a][0] < tl[b][0], '%s: order %s@%d / %s@%d swapped on the decoder line' %
                             (tag, tl[a][2], tl[a][1], tl[b][2], tl[b][1])):
                    return None
    return sum(cc) / len(cc)


def main():
    print('test_sniff_meters: RF_SYS_PER_FC = %d (TICK %d, G = 4/fc -> g %d, G_eff %d clk)' % (R, TICK, g, G_EFF))
    with tempfile.TemporaryDirectory() as tmp:
        env_p = assemble('rf_rx_env', tmp)
        pau_p = assemble('rf_rx_pause', tmp)
    base = {}
    for skew in (0, 1, 2, 3):
        c = scenario(env_p, pau_p, skew, 'skew %d' % skew)
        if c is not None:
            base[skew] = c
            print('  skew %d clk: cross-channel constant %.1f clk' % (skew, c))
    late = scenario(env_p, pau_p, R, 'pause SM 1/fc late')
    if 0 in base and late is not None:
        check(abs((late - base[0]) + R) <= TICK, 'a 1/fc late pause enable must move the cross-channel constant '
              'by -1/fc (%.1f -> %.1f)' % (base[0], late))
    for sk in (1, 2, 3):
        if 0 in base and sk in base:
            check(abs(base[sk] - base[0]) <= TICK, 'back-to-back skew %d clk moves the cross-channel constant by '
                  '<= 1 tick (%.1f -> %.1f)' % (sk, base[0], base[sk]))
    print('test_sniff_meters: %d checks, %d failures' % (checks, len(fails)))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
