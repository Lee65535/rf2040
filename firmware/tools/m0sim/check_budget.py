#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_budget — tag-side timing budget of a real rf2040 tag ELF
(docs/clk-ratio-design.md §4), on the m0sim M0+ cycle model.

  check_budget.py <elf> [--ratio 25|10] [--variant ntag|mf1|felica|iso14b|iso15693] [--t1 28,40]
                  [--edges F/R[/J],...] [--pcd SOF0/SOF1/EGT/EOF[/F/R/J],...]
                  [--vcd PAUSE/F/R/J[/RIPPLE],...] [--id HEX,...]
                  [--board pico|zero|both] [--src FIRMWARE_DIR] [--force-ratio] [--profile] [-v]
                  [--first-only]
  check_budget.py <app elf> [--variant V [--switch-from V2] [--isr-us US] [--chunk-ms MS]]
                  [--app-only benches|switch|matrix|gap|carrier] [--carrier B6|C2|C3|1.0.0]
  check_budget.py --selftest

M3 app ELF (RF2040_APP, docs/m3-design.md §12.3; tools/m0sim/README.md "M3 app ELF"): no demo entry, so
each variant's bench below runs through rf_pers_lookup + rf_pers_start on an injected slot image of the
demo's card and rf_pers_run (one chunk = the demo's single engine run), with one injected TIMER_IRQ_3
entry per 1 ms (--isr-us, measured handler cost). Without --variant: the app suite (every variant, the
switch bench, the switch matrix, the dispatcher chunk gap, the carrier check; app_suite). The carrier
(B6 / C2 / C3 / 1.0.0) is the image's rf_carrier_id flash byte (m0sim.Elf.detect_carrier; --carrier pins it).

ISO 15693 (--variant iso15693, detected from an RF2040_DEMO_TAG_15693 ELF;
docs/m2c-iso15693-design.md §13 S5, §15 "S5 as built"): drives
demo_15693_tag_run -> iso15693_tag_engine_run (m0sim.Iso15693Bench) with VCD
frames (1-of-4 and 1-of-256 pause positions, m0sim.iso15693_vcd_falls) as the
tag-ENV comparator's lows -> PIO0 SM2 rf_rx_env words (m0sim.EnvMeter; --vcd
sets the pause width, the comparator's fall / rise delay and jitter in 1/fc
and optional chatter next to the crossings = a 10 % ASK trace) and decodes
PIO1 SM2's 16/fc chips (CLKDIV decoded from the firmware's write, 2R) with
the reference VICC decoder m0sim.iso15693_vicc_decode. Script
(iso15693_script, the generic SLIX-like card of demo_15693, UID from --id):
1-slot and 16-slot inventory + 15 lone EOFs, sub-carrier and bad-CRC
inventories, stay quiet + an inventory in QUIET, select, system info, read
multiple 28 + security, an option-1 write and its EOF, a 1-of-256 read, a
low-rate inventory and read multiple, and the 162-byte answer on a patched
card. Asserts per case (board x VCD shape x id): first chip at t_eof_rise +
21760 - lag ticks (env START of the EOF rise), first load-on chip 768/fc
(3072/fc low rate) later, t1 in 4320 .. 4384/fc of the air EOF pause end,
never early; 80-tick chips, SOF / 8-pulse halves / EOF, load off at the end,
no SM2 underrun; bytes + CRC = the card oracle (iso15693_vicc of the same
ELF on a second core); answers only in the card's slot, silence for stay
quiet / bad CRC, the option write answered only after its EOF; the 162-byte
encode within the t1 budget at 10·fc; <= 200 clk per decoder call at 10·fc;
IRQ-masked stretches <= 50 ms (and <= the frames + answers they overlap +
20 us); no env-FIFO overrun; engine counters; e16 within +-4 ticks. See
iso15693_evaluate() and tools/m0sim/README.md.

ISO 14443B (--variant iso14b, detected from an RF2040_DEMO_TAG_14B ELF;
docs/m2c-iso14b-design.md §13 S5, §15 "S5 as built"): drives demo_14b_tag_run
-> iso14b_tag_engine_run with Type B 106 kbit/s reader frames (10 % ASK NRZ-L
as the tag-ENV comparator's lows -> PIO0 SM2 rf_rx_env words, m0sim.EnvMeter;
--pcd sets the SOF / EGT / EOF lengths in etu and the comparator's fall/rise
delay and jitter in 1/fc) and decodes PIO1 SM2's rf_tx_chip pin with a
reference BPSK decoder (m0sim.iso14b_picc_decode). Script (CHINA_II, demo
UID = --id): REQB, WUPB, REQB N=16 until a slot > 1 is drawn, a Slot-MARKER of
another slot (silent) and back to back the drawn one, ATTRIB, the raw UID
command 00 36 00 00 08, an unknown command (silent), the UID command with a bad
CRC (silent) and back to back the good one, HLTB TR2 after that answer, REQB in
HALT (silent), WUPB with a bad CRC (silent) and back to back WUPB, REQB with the
extended-ATQB bit. Asserts per case (board x PCD shape x UID): ATQB first chip
in [T_end + TR0min, T_end + TR0max_ATQB] (1024 .. 4096/fc after the ideal PCD
EOF rise), never early; other answers >= T_end + 1024/fc and <= FWT(card FWI);
every first chip on schedule (T_end + TR0 1152/fc + the comparator rise delay,
-1 .. +8/fc beyond the jitter: no late-path fallback); TR1 / SOF / EGT / EOF chip counts = the iso14b_codec.h defaults, every bit
constant for 1 etu on the grid of the first start bit, load off after the EOF;
answer bytes = iso14b_picc of the same ELF on a second core (card oracle) and
the CHINA_II facts (§9.3), CRC_B good; silent frames silent; engine counters;
no env-FIFO overrun, no SM2 underrun / overflow; one env restart per answer,
every env arm (X0, OSR = g, PC, CLKDIV, JMP pin) right; the e16 time-base
anchor within +-4 ticks; every IRQ-masked stretch <= the frames + answers it
overlaps + 20 us; and, at 10·fc, <= 150 clk per decoder call (§6.3). See
iso14b_evaluate() and tools/m0sim/README.md.

FeliCa (--variant felica, detected from an RF2040_DEMO_TAG_FELICA ELF;
docs/m2c-felica-design.md §13, §15.4): drives demo_felica_tag_run ->
felica_tag_engine_run with FeliCa 212 kbit/s reader frames (10 % ASK
Manchester as tag-ENV comparator dips -> rf_rx_pause words; --edges sets the
comparator's fall/rise delay and jitter) and decodes PIO1 SM2's pin with a
reference Manchester decoder. Script: Polling FFFF TSN 0 / TSN 3 / TSN 3 rc 1,
Polling of a foreign system code (silent), Read Without Encryption of 1 and 4
blocks, Write Without Encryption + read-back, a CRC-error frame (silent), two
back-to-back pairs (gap 0 / 0.2 ms: the Polling answer is abandoned), a final
Polling. It asserts, per case (board x edges x id): Polling first load-on in
[slot start + FELICA_TAG_SLOT_OFFSET_NFC, +64/fc], never early; other answers
>= T_end + FELICA_TAG_MIN_TURN_NFC and within the PMm limit of the command;
answer bytes = felica_process() of the same ELF on a second core (card
oracle) plus structural checks, 47-zero preamble, CRC, load off after the
frame; no pause-FIFO overrun, no SM2 underrun/overflow; engine counters;
every IRQ-masked stretch <= frames + 0.3 ms + answers (PRIMASK traced). See
felica_evaluate() and tools/m0sim/README.md.

ISO 14443-A (ntag, mf1):

Drives scripted reader frames into demo14a_tag_run (REQA, WUPA,
ANTICOLL NVB 0x20/0x41/0x57/0x67 with the 7-byte UID cascade, SELECT
CL1/CL2, HLTA; NTAG READ/GET_VERSION; MF1: AUTH, {nr}{ar} with a
reader-side crypto1, encrypted READ, WRITE command + data, read-back,
nested AUTH, encrypted HALT) and ASSERTS, per case (board x t1 x tag id;
--board both, the default, runs every case on the Pico AND on the
RP2040-Zero map: tag-RX pin 15 | 0, GP2/GP7 high | low, the firmware's own
rf_board_init() detects the board, docs/board-design.md §5):

  * every fixed-n answer (ATQA, anticollision, SAK) starts its first
    modulation within [FDT(n=9), FDT(9) + 0.4 us] after the end of the last
    reader pause: never early, error printed in 1/fc;
  * every non-fixed answer (NTAG commands, MF1) starts on the bit grid
    (same [0, +0.4 us] window around FDT(n)) at an n with
    FDT(n) <= FDT(9) + limit: MF1 limit = MF1_RX_WAIT_NFC
    (src/mf1/mf1_reader.h), NTAG limit = NTAG_ANSWER_WAIT_NFC
    (src/app/demo14a_cfg.h);
  * frames that must stay silent (HLTA, REQA in HALT, encrypted HALT) do;
  * answer content is right (parity, BCC, CRC_A, UID, SAK cascade bit,
    MF1 {at} = suc96(nt), READ-back of the WRITE);
  * init (the real main.c calls, m0sim TagBench.firmware_init): the carrier
    pads never follow the PWM during rf_carrier_init (OUTOVER LOW on every
    CTRL write once FUNCSEL is routed; end state PWM / LOW / OEOVER HIGH),
    and rf_board_init detects the modelled board (not MAJORITY);
  * board-ID faults: the firmware's own rf_board_init() alone, with GP2/GP7
    both high (Pico), both low (Zero), and one of them open on a Zero: an
    open joint must give ZERO with src MAJORITY (banner warning), never a
    clean Pico detection (skipped for a forced RF2040_BOARD build); from
    the pad registers at RP2040 reset values: on a Zero GP3 (UART_RX net,
    Rev B6) ends Hi-Z with no pull, on a Pico it stays untouched (every
    board-aware ELF; a pre-Rev-B6 one fails); then rf_leds_init(): the
    selected board's RGB pad is PIO1 with OUTOVER INVERT (Rev B6 Q2
    inverting shifter, hardware.md §3.6) and no other pad CTRL moved;
  * engine counters: late = overruns = rx_errors = 0, frames = frames sent,
    answered = answers seen; no pause-FIFO overflow, TX underrun/overflow or
    truncated answer;
  * pause-end probe codegen (rf_tag_rx_pause_end, src/hal/tag.c): for every
    steady end (a high pin sample right after a low phase-A sample, then
    the time-base counter read: the RF_TAG_PE_OK path), pad rise -> counter
    read within [RF_TAG_PAUSE_END_LAT_MIN_CYC, _MAX_CYC]
    (src/engine/rf_tag_engine.h), the phase-A poll period <= PE_POLL_A_CYC
    and high sample -> counter read <= PE_READ_MAX_CYC (the host mock's
    costs, tests/host/fwtest_tag_engine.c), so the documented latency and
    the mock cannot drift from the compiled code.

Prints a table per case; exit 0 = all pass, 1 = violation, 2 = usage /
setup error (unreadable ELF, unknown ratio, missing symbol), 3 = the
optional Python dependencies are missing (callers skip with a note).
"""
import argparse
import itertools
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

FC_MHZ = 13.56
TOL_FC = 0.4 * FC_MHZ          # ISO/IEC 14443-3 PICC FDT tolerance: +0.4 us
DEFAULT_IDS = ('000000000000', '5a3cc39669a5')
DEFAULT_T1 = (28.0, 40.0)


# ================================================================ ISO 14443-A
def oddpar(b):
    return (bin(b & 0xFF).count('1') & 1) ^ 1


def crc_a(data):
    crc = 0x6363
    for d in data:
        crc ^= d
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return [crc & 0xFF, crc >> 8]


def with_crc(data):
    return list(data) + crc_a(data)


def framed(data, partial=None):
    """bytes LSB first + odd parity; optional trailing partial byte
    (value, nbits) without parity (bit-oriented anticollision)."""
    out = []
    for b in data:
        out += [(b >> j) & 1 for j in range(8)] + [oddpar(b)]
    if partial:
        v, n = partial
        out += [(v >> j) & 1 for j in range(n)]
    return out


def short_frame(cmd):
    return [(cmd >> j) & 1 for j in range(7)]


def bits_to_bytes(bits):
    """framed plain PICC bits (8 data + odd parity per byte) ->
    (bytes, parity_errors, error|None)."""
    if len(bits) % 9:
        return [], 0, '%d bits is not a whole number of bytes' % len(bits)
    out, perr = [], 0
    for i in range(0, len(bits), 9):
        v = sum(bits[i + j] << j for j in range(8))
        out.append(v)
        perr += bits[i + 8] != oddpar(v)
    return out, perr, None


# ================================================================ crypto1
LF_POLY_ODD = 0x29CE5C
LF_POLY_EVEN = 0x870804


def _par32(x):
    x ^= x >> 16
    x ^= x >> 8
    x ^= x >> 4
    x ^= x >> 2
    x ^= x >> 1
    return x & 1


def _filter(x):
    f = (0xf22c0 >> (x & 0xf)) & 16
    f |= (0x6c9c0 >> ((x >> 4) & 0xf)) & 8
    f |= (0x3c8b0 >> ((x >> 8) & 0xf)) & 4
    f |= (0x1e458 >> ((x >> 12) & 0xf)) & 2
    f |= (0x0d938 >> ((x >> 16) & 0xf)) & 1
    return (0xEC57E80A >> f) & 1


def _swap32(x):
    return int.from_bytes(x.to_bytes(4, 'little'), 'big')


def prng_successor(x, n):
    x = _swap32(x)
    for _ in range(n):
        x = (x >> 1) | ((((x >> 16) ^ (x >> 18) ^ (x >> 19) ^ (x >> 21)) & 1) << 31)
    return _swap32(x)


class Crypto1:
    """Reader-side crypto1 (public description; odd/even LFSR split)."""

    def __init__(self, key):
        odd = even = 0
        for i in range(47, 0, -2):
            odd = (odd << 1) | ((key >> ((i - 1) ^ 7)) & 1)
            even = (even << 1) | ((key >> (i ^ 7)) & 1)
        self.odd, self.even = odd, even

    def bit(self, inb, enc=False):
        ret = _filter(self.odd)
        feed = (ret if enc else 0) ^ (inb & 1)
        feed ^= LF_POLY_ODD & self.odd
        feed ^= LF_POLY_EVEN & self.even
        even = ((self.even << 1) | _par32(feed)) & 0xFFFFFFFF
        self.odd, self.even = even, self.odd
        return ret

    def byte(self, inb, enc=False):
        r = 0
        for i in range(8):
            r |= self.bit((inb >> i) & 1, enc) << i
        return r

    def word(self, inw, enc=False, par_ks=None):
        """32-bit word in air order (byte 0 = MSB, LSB first). par_ks, if a
        list, receives the parity keystream bit after each byte."""
        r = 0
        for i in range(32):
            r |= self.bit((inw >> (i ^ 24)) & 1, enc) << (i ^ 24)
            if par_ks is not None and (i & 7) == 7:
                par_ks.append(_filter(self.odd))
        return r

    def peek(self):
        return _filter(self.odd)

    def enc_bytes(self, data, feed=False):
        """encrypt plain bytes (feed=True: {nr}, fed into the LFSR)."""
        out = []
        for b in data:
            k = self.byte(b if feed else 0)
            e = b ^ k
            out += [(e >> j) & 1 for j in range(8)] + [oddpar(b) ^ self.peek()]
        return out

    def dec_bits(self, bits):
        """encrypted PICC answer -> (bytes, parity_errors, error). A 4-bit
        answer (ACK/NAK) returns [nibble]."""
        if len(bits) == 4:
            return [sum((bits[i] ^ self.bit(0)) << i for i in range(4))], 0, None
        if len(bits) % 9:
            return [], 0, '%d bits is not a whole number of bytes' % len(bits)
        out, perr = [], 0
        for i in range(0, len(bits), 9):
            e = sum(bits[i + j] << j for j in range(8))
            b = e ^ self.byte(0)
            out.append(b)
            if bits[i + 8] ^ self.peek() != oddpar(b):
                perr += 1
        return out, perr, None


def be32(b):
    return (b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3]


def be_bytes(v):
    return [(v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF]


# ================================================================ PCD scripts
class Frame:
    def __init__(self, name, bits, kind, limit_nfc=0):
        assert kind in ('fixed', 'nonfixed', 'none')
        self.name, self.bits, self.kind, self.limit_nfc = name, bits, kind, limit_nfc
        self.errors = []
        self.info = ''

    def err(self, msg):
        self.errors.append(msg)


def plain_answer(fr, a, nbytes, crc=False):
    """parse a plain PICC answer of nbytes (+2 CRC) bytes; records errors."""
    if a is None:
        return None
    want = nbytes + (2 if crc else 0)
    b, perr, e = bits_to_bytes(a)
    if e or len(b) != want:
        fr.err('answer %d bits, expected %d bytes%s' % (len(a), want, (' (' + e + ')') if e else ''))
        return None
    if perr:
        fr.err('%d parity errors' % perr)
    if crc and crc_a(b[:nbytes]) != b[nbytes:]:
        fr.err('CRC_A wrong')
    fr.info = ' '.join('%02x' % x for x in b[:nbytes][:8]) + (' ..' if nbytes > 8 else '')
    return b[:nbytes]


def anticoll_frame(sel, nvb, cl):
    nbytes, nbits = (nvb >> 4) - 2, nvb & 7
    part = (cl[nbytes] & ((1 << nbits) - 1), nbits) if nbits else None
    return framed([sel, nvb] + cl[:nbytes], part)


def check_anticoll(fr, a, nvb, cl_exp):
    """answer to ANTICOLL with NVB: the rest of CLn+BCC from bit (known)."""
    if a is None:
        return None
    nbytes, nbits = (nvb >> 4) - 2, nvb & 7
    known_bits = 8 * nbytes + nbits
    want = (40 - known_bits) + (5 - nbytes)          # data bits + one parity per touched byte
    if len(a) != want:
        fr.err('anticollision answer %d bits, expected %d' % (len(a), want))
        return None
    full = list(cl_exp[:nbytes])
    i = 0
    perr = 0
    for k in range(nbytes, 5):
        lo = nbits if k == nbytes else 0
        v = cl_exp[k] & ((1 << lo) - 1) if lo else 0
        for j in range(lo, 8):
            v |= a[i] << j
            i += 1
        if a[i] != oddpar(v):
            perr += 1
        i += 1
        full.append(v)
    if perr:
        fr.err('%d parity errors' % perr)
    if full[4] != full[0] ^ full[1] ^ full[2] ^ full[3]:
        fr.err('BCC wrong')
    if full != list(cl_exp):
        fr.err('CL %s, expected %s' % (bytes(full).hex(), bytes(cl_exp).hex()))
    fr.info = 'CL ' + bytes(full).hex()
    return full


def check_sak(fr, a, cascade):
    b = plain_answer(fr, a, 1, crc=True)
    if b is None:
        return None
    if bool(b[0] & 0x04) != cascade:
        fr.err('SAK %02x: cascade bit %s' % (b[0], 'missing' if cascade else 'set'))
    fr.info = 'SAK %02x' % b[0]
    return b[0]


def select_frame(sel, cl):
    return framed(with_crc([sel, 0x70] + list(cl)))


def check_silent(fr, a):
    if a is not None:
        fr.err('answered (%d bits) but must stay silent' % len(a))


def ntag_script(ctx):
    """NTAG215, 7-byte UID 04 id0..id5 (demo14a.c tag_setup)."""
    uid = ctx['uid']
    cl1 = [0x88, uid[0], uid[1], uid[2], 0x88 ^ uid[0] ^ uid[1] ^ uid[2]]
    cl2 = [uid[3], uid[4], uid[5], uid[6], uid[3] ^ uid[4] ^ uid[5] ^ uid[6]]
    W = ctx['limit_nfc']

    def level(sel, cl, nvbs, cascade):
        for nvb in nvbs:
            f = Frame('ANTICOLL %02x NVB %02x' % (sel, nvb), anticoll_frame(sel, nvb, cl), 'fixed')
            a = yield f
            check_anticoll(f, a, nvb, cl)
        f = Frame('SELECT %s' % ('CL1' if sel == 0x93 else 'CL2'), select_frame(sel, cl), 'fixed')
        a = yield f
        check_sak(f, a, cascade)

    f = Frame('REQA', short_frame(0x26), 'fixed')
    plain_answer(f, (yield f), 2)
    yield from level(0x93, cl1, (0x20,), True)
    yield from level(0x95, cl2, (0x20,), False)
    f = Frame('NTAG READ 30 00', framed(with_crc([0x30, 0x00])), 'nonfixed', W)
    b = plain_answer(f, (yield f), 16, crc=True)
    if b is not None and b[:4] != cl1[1:5]:
        f.err('page 0 %s, expected uid0..2 + BCC0' % bytes(b[:4]).hex())
    f = Frame('NTAG GET_VERSION 60', framed(with_crc([0x60])), 'nonfixed', W)
    plain_answer(f, (yield f), 8, crc=True)
    f = Frame('HLTA', framed(with_crc([0x50, 0x00])), 'none')
    check_silent(f, (yield f))
    f = Frame('REQA (HALT: silent)', short_frame(0x26), 'none')
    check_silent(f, (yield f))
    f = Frame('WUPA', short_frame(0x52), 'fixed')
    plain_answer(f, (yield f), 2)
    yield from level(0x93, cl1, (0x41, 0x57, 0x67, 0x20), True)
    yield from level(0x95, cl2, (0x41, 0x57, 0x67, 0x20), False)
    f = Frame('HLTA', framed(with_crc([0x50, 0x00])), 'none')
    check_silent(f, (yield f))


def mf1_script(ctx):
    """MF1 1K, 4-byte UID id2..id5, transport keys (demo14a.c tag_setup):
    plain AUTH, encrypted READ / WRITE / read-back, nested AUTH, HALT,
    WUPA + bit-oriented anticollision."""
    uid = ctx['uid']
    key = ctx['key']
    cl = list(uid) + [uid[0] ^ uid[1] ^ uid[2] ^ uid[3]]
    uid32 = be32(uid)
    W = ctx['limit_nfc']

    f = Frame('REQA', short_frame(0x26), 'fixed')
    plain_answer(f, (yield f), 2)
    f = Frame('ANTICOLL 93 NVB 20', anticoll_frame(0x93, 0x20, cl), 'fixed')
    check_anticoll(f, (yield f), 0x20, cl)
    f = Frame('SELECT', select_frame(0x93, cl), 'fixed')
    check_sak(f, (yield f), False)

    def auth(name, cmd, cs):
        """AUTH (plain if cs is None, else nested) + {nr}{ar}; returns the new
        cipher or None."""
        if cs is None:
            f = Frame('AUTH %s' % name, framed(with_crc(cmd)), 'nonfixed', W)
        else:
            f = Frame('AUTH %s (enc, nested)' % name, cs.enc_bytes(with_crc(cmd)), 'nonfixed', W)
        a = yield f
        if a is None or len(a) != 36:
            if a is not None:
                f.err('nonce answer %d bits, expected 36' % len(a))
            return None
        raw = [sum(a[i + j] << j for j in range(8)) for i in range(0, 36, 9)]
        pbits = [a[i + 8] for i in range(0, 36, 9)]
        s = Crypto1(key)
        if cs is None:
            nt = be32(raw)
            if any(p != oddpar(b) for p, b in zip(pbits, raw)):
                f.err('nt parity')
            s.word(uid32 ^ nt)
        else:
            nt_enc = be32(raw)
            pks = []
            nt = nt_enc ^ s.word(uid32 ^ nt_enc, enc=True, par_ks=pks)
            if any((p ^ k) != oddpar(b) for p, k, b in zip(pbits, pks, be_bytes(nt))):
                f.err('{nt} encrypted parity')
        f.info = 'nt %08x' % nt
        nr = 0x01020304 ^ nt
        f2 = Frame('{nr}{ar} %s' % name,
                   s.enc_bytes(be_bytes(nr), feed=True) + s.enc_bytes(be_bytes(prng_successor(nt, 64))),
                   'nonfixed', W)
        a = yield f2
        if a is None:
            return None
        b, perr, e = s.dec_bits(a)
        if e or len(b) != 4:
            f2.err('{at} %d bits' % len(a))
            return None
        if perr:
            f2.err('{at} %d parity errors' % perr)
        at = be32(b)
        if at != prng_successor(nt, 96):
            f2.err('{at} decrypts to %08x, expected suc96(nt) %08x' % (at, prng_successor(nt, 96)))
            return None
        f2.info = 'at %08x ok' % at
        return s

    def enc_cmd(s, name, data, kind='nonfixed'):
        return Frame(name, s.enc_bytes(with_crc(data)), kind, W)

    def read(s, blk, expect=None):
        f = enc_cmd(s, 'READ %d (enc)' % blk, [0x30, blk])
        a = yield f
        if a is None:
            return None
        b, perr, e = s.dec_bits(a)
        if e or len(b) != 18:
            f.err('READ answer %d bits' % len(a))
            return None
        if perr:
            f.err('%d encrypted parity errors' % perr)
        if crc_a(b[:16]) != b[16:]:
            f.err('CRC_A wrong')
        if expect is not None and b[:16] != list(expect):
            f.err('data %s, expected %s' % (bytes(b[:16]).hex(), bytes(expect).hex()))
        f.info = bytes(b[:8]).hex() + '..'
        return b[:16]

    def ack(s, f, a):
        if a is None:
            return
        b, _, e = s.dec_bits(a)
        if e or len(a) != 4 or b[0] != 0x0A:
            f.err('expected ACK (4 bits 0xA), got %d bits %s' % (len(a), b))
        else:
            f.info = 'ACK'

    s = yield from auth('A blk 3', [0x60, 0x03], None)
    if s is None:
        return
    yield from read(s, 1)
    yield from read(s, 3)
    f = enc_cmd(s, 'WRITE 1 cmd (enc)', [0xA0, 0x01])
    ack(s, f, (yield f))
    data = [(0x5A + 17 * i) & 0xFF for i in range(16)]
    f = enc_cmd(s, 'WRITE 1 data (enc)', data)
    ack(s, f, (yield f))
    yield from read(s, 1, data)
    s2 = yield from auth('A blk 7', [0x60, 0x07], s)
    if s2 is None:
        return
    yield from read(s2, 4)
    f = enc_cmd(s2, 'HALT (enc)', [0x50, 0x00], 'none')
    check_silent(f, (yield f))
    f = Frame('REQA (HALT: silent)', short_frame(0x26), 'none')
    check_silent(f, (yield f))
    f = Frame('WUPA', short_frame(0x52), 'fixed')
    plain_answer(f, (yield f), 2)
    for nvb in (0x41, 0x57, 0x67, 0x20):
        f = Frame('ANTICOLL 93 NVB %02x' % nvb, anticoll_frame(0x93, nvb, cl), 'fixed')
        check_anticoll(f, (yield f), nvb, cl)
    f = Frame('SELECT', select_frame(0x93, cl), 'fixed')
    check_sak(f, (yield f), False)
    f = Frame('HLTA', framed(with_crc([0x50, 0x00])), 'none')
    check_silent(f, (yield f))


# ================================================================ evaluation
def read_limit(src, variant):
    if variant == 'mf1':
        path, name = os.path.join(src, 'src', 'mf1', 'mf1_reader.h'), 'MF1_RX_WAIT_NFC'
    else:
        path, name = os.path.join(src, 'src', 'app', 'demo14a_cfg.h'), 'NTAG_ANSWER_WAIT_NFC'
    try:
        txt = open(path).read()
    except OSError as ex:
        raise SetupError('cannot read %s: %s' % (path, ex))
    m = re.search(r'#define\s+%s\s+\(?\s*(\d+)u?\s*\)?' % name, txt)
    if not m:
        raise SetupError('%s not found in %s' % (name, path))
    return name, int(m.group(1))


class SetupError(Exception):
    pass


def read_define(path, name):
    try:
        txt = open(path).read()
    except OSError as ex:
        raise SetupError('cannot read %s: %s' % (path, ex))
    m = re.search(r'#define\s+%s\s+\(?\s*(\d+)u?\s*\)?' % name, txt)
    if not m:
        raise SetupError('%s not found in %s' % (name, path))
    return int(m.group(1))


def read_probe_limits(src):
    """Documented pause-end latency (rf_tag_engine.h) and the host mock's
    probe costs (fwtest_tag_engine.c), all clk_sys."""
    eng = os.path.join(src, 'src', 'engine', 'rf_tag_engine.h')
    mock = os.path.join(src, 'tests', 'host', 'fwtest_tag_engine.c')
    return dict(lat_min=read_define(eng, 'RF_TAG_PAUSE_END_LAT_MIN_CYC'),
                lat_max=read_define(eng, 'RF_TAG_PAUSE_END_LAT_MAX_CYC'),
                poll_a=read_define(mock, 'PE_POLL_A_CYC'),
                read_max=read_define(mock, 'PE_READ_MAX_CYC'))


class ProbeTrace:
    """Pause-end probe instrumentation: every SIO GPIO_IN and PWM CTR read
    made from rf_tag_rx_pause_end, per call, against the pad (pin model).
    Times are the m0sim read instants (end of the load incl. wait states;
    the SIO read sees the pin 2 clk earlier through the synchroniser).
    A steady end is a [SIO low, SIO high, CTR] run of consecutive reads of
    one call: the phase-A exit of a round whose high sample was preceded by
    a low phase-A sample (rf_tag_pe.h: the only RF_TAG_PE_OK candidates)."""
    FN = 'rf_tag_rx_pause_end'

    def __init__(self, bench, limits):
        import m0sim
        self.m0 = m0sim
        self.bench = bench
        self.lim = limits
        e = bench.elf
        rng = [(a, b) for a, b, n in e.funcs if n == self.FN]
        if not rng:
            raise SetupError('ELF lacks %s' % self.FN)
        self.lo, self.hi = rng[0]
        self.calls = []
        self.lat, self.period, self.exit = [], [], []
        per = bench.per
        self.per = per
        orig = per.read

        def rd(a, t):
            v = orig(a, t)
            pc = bench.core.uc.reg_read(m0sim.UC_ARM_REG_PC)
            if self.lo <= pc < self.hi:
                b, _ = per._base(a)
                if b == m0sim.SIO + 0x004:   # GPIO_IN also carries GP2/GP7: the pin's bit only
                    self._add(t, 'sio', bool((v >> per.pin_no) & 1))
                elif per.pwm.handles(b) and (b - per.pwm.BASE) % 0x14 == 0x08:
                    self._add(t, 'ctr', None)
                else:
                    self._add(t, 'other', None)
            return v
        per.read = rd
        bench.core.hooks[self.lo] = self._enter   # function entry

    def _enter(self, core):
        self.calls.append([])

    def _add(self, t, kind, high):
        if not self.calls:
            self.calls.append([])
        c = self.calls[-1]
        c.append((t, kind, high))
        if kind == 'sio' and len(c) >= 2 and c[-2][1] == 'sio':
            self.period.append(t - c[-2][0])
        if kind == 'ctr' and len(c) >= 3 and c[-2][1] == 'sio' and c[-2][2] and \
                c[-3][1] == 'sio' and not c[-3][2]:
            rises = self.per.pin.rises
            i = self.m0.bisect.bisect_right(rises, t) - 1
            if i >= 0:
                self.lat.append(t - rises[i])
            self.exit.append(t - c[-2][0])

    def apb_wait(self):
        """M3-S7a (m3-design.md §2.4, §15.15 D-S7a.8): under the APB core1-contention model the time-base
        counter read (one APB load, PWM CTR) is late by up to the model's wait. The documented latency
        describes the uncontended bus, so the codegen check allows exactly that shift (and the summary says
        so); the shift's effect on the answer is what the err/fc window checks end to end."""
        bus = self.bench.core.bus
        return bus.apb_wait if bus is not None else 0

    def violations(self):
        L, v = self.lim, []
        w = self.apb_wait()
        if not self.lat:
            v.append('pause-end probe: no steady (RF_TAG_PE_OK) end observed')
            return v
        if min(self.lat) < L['lat_min'] or max(self.lat) > L['lat_max'] + w:
            v.append('pause-end probe: rise -> counter read %d..%d clk_sys outside '
                     'RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC [%d, %d]%s' % (
                         min(self.lat), max(self.lat), L['lat_min'], L['lat_max'] + w,
                         ' (incl. the +%d APB core1 wait)' % w if w else ''))
        if self.period and max(self.period) > L['poll_a']:
            v.append('pause-end probe: phase-A poll period %d clk_sys > PE_POLL_A_CYC %d (host mock)' % (
                max(self.period), L['poll_a']))
        if max(self.exit) > L['read_max'] + w:
            v.append('pause-end probe: high sample -> counter read %d clk_sys > PE_READ_MAX_CYC %d '
                     '(host mock)%s' % (max(self.exit), L['read_max'] + w,
                                        ' (incl. the +%d APB core1 wait)' % w if w else ''))
        return v

    def summary(self):
        if not self.lat:
            return 'pause-end probe: no steady end'
        w = self.apb_wait()
        return ('pause-end probe: %d steady ends, rise -> counter read %d..%d clk_sys (documented '
                '[%d, %d]%s), phase-A period %s, high sample -> counter read %d..%d' % (
                    len(self.lat), min(self.lat), max(self.lat), self.lim['lat_min'],
                    self.lim['lat_max'], ' + %d APB core1 wait' % w if w else '',
                    '%d..%d' % (min(self.period), max(self.period)) if self.period else '-',
                    min(self.exit), max(self.exit)))


def evaluate(bench, frames_sent, stats, R):
    """-> (rows, violations)."""
    from m0sim import TxSm, fdt_nfc
    rows, viol = [], []
    answered = 0
    for i, rec in enumerate(bench.frames):
        fr = rec['frame']
        tx = rec['tx']
        res = []
        n = err = slack = cpu = None
        if tx is not None:
            answered += 1
            d_fc = (tx['first_mod'] - rec['ref']) / R
            c = fdt_nfc(0, rec['last_one'])
            n = int(round((d_fc - c) / 128.0))
            if fr.kind == 'fixed':
                n_eval = 9
            else:
                n_eval = n
            err = d_fc - fdt_nfc(n_eval, rec['last_one'])
            en_deadline = rec['ref'] + (fdt_nfc(9 if fr.kind != 'nonfixed' else
                                                9 + fr.limit_nfc // 128, rec['last_one'])
                                        - TxSm.LEAD) * R
            if rec['txat'] is not None:
                slack = en_deadline - rec['txat']
                cpu = rec['txat'] - rec['ref']
            if fr.kind == 'none':
                res.append('answered (must stay silent)')
            elif fr.kind == 'fixed':
                if n != 9 or err < 0 or err > TOL_FC:
                    res.append('fixed n=9: %s by %+.2f/fc (n=%d)' % (
                        'EARLY' if err < 0 else 'LATE', err, n))
            else:
                if err < 0 or err > TOL_FC:
                    res.append('off the bit grid by %+.2f/fc at n=%d' % (err, n))
                if n < 9:
                    res.append('n=%d < 9' % n)
                if fdt_nfc(n, rec['last_one']) > fdt_nfc(9, rec['last_one']) + fr.limit_nfc:
                    res.append('n=%d beyond FDT(9)+%d/fc (n<=%d)' % (
                        n, fr.limit_nfc, 9 + fr.limit_nfc // 128))
            if tx['underrun']:
                res.append('TX FIFO underrun')
            if rec['ans_err']:
                res.append('answer: ' + rec['ans_err'])
            need_end = tx['first_mod'] + 2 * (1 + len(rec['answer'] or [])) * TxSm.HALF * R
            if tx['dis'] < need_end and not tx['underrun']:
                res.append('TX disabled %d clk before the last half ended' % (need_end - tx['dis']))
            for x in rec.get('extra_tx', []):
                res.append('second answer to one frame')
        else:
            if rec['txat'] is not None:
                slack = rec['ref'] + (fdt_nfc(9, rec['last_one']) - TxSm.LEAD) * R - rec['txat']
                cpu = rec['txat'] - rec['ref']
            if fr.kind != 'none':
                why = []
                a0, a1 = rec.get('st_start'), rec.get('st_end')
                if a0 and a1:
                    for k in ('late', 'rx_errors', 'overruns'):
                        if a1.get(k, 0) > a0.get(k, 0):
                            why.append('engine %s +%d' % (k, a1[k] - a0[k]))
                if rec['txat'] is None:
                    why.append('no rf_tag_tx_at call')
                elif slack is not None and slack < 0:
                    why.append('rf_tag_tx_at entered %d clk after the enable deadline' % -slack)
                res.append('NO ANSWER' + (' (%s)' % ', '.join(why) if why else ''))
        res += fr.errors
        rows.append(dict(i=i, name=fr.name, kind=fr.kind, nbits=len(fr.bits), npause=rec['npause'],
                         n=n, err=err, slack=slack, cpu=cpu, info=fr.info, res=res, stubs=rec['stubs']))
        for r in res:
            viol.append('#%d %s: %s' % (i, fr.name, r))
    if stats is None:
        viol.append('engine stats not captured (rf_tag_engine_run not entered?)')
    else:
        for k in ('late', 'overruns', 'rx_errors'):
            if stats.get(k, 0):
                viol.append('engine counter %s = %d' % (k, stats[k]))
        if stats.get('frames') != frames_sent:
            viol.append('engine frames = %s, %d sent' % (stats.get('frames'), frames_sent))
        if stats.get('answered') != answered:
            viol.append('engine answered = %s, %d answers seen on air' % (stats.get('answered'), answered))
    m = bench.per.meter
    if m.dropped:
        viol.append('pause FIFO overflow: %d words dropped' % m.dropped)
    if bench.per.tx.over:
        viol.append('TX FIFO overflow (push while full)')
    if len(bench.rx_enables) > 1:
        viol.append('RX session restarted %d times' % (len(bench.rx_enables) - 1))
    return rows, viol


def fmt(v, f):
    return '-' if v is None else f % v


def print_table(rows, R, verbose):
    print(' %-3s %-26s %-8s %4s %3s %3s %8s %8s %8s  %-22s %s' % (
        '#', 'frame', 'kind', 'bits', 'np', 'n', 'err/fc', 'slack', 'cpu', 'answer', 'result'))
    for r in rows:
        print(' %-3d %-26s %-8s %4d %3d %3s %8s %8s %8s  %-22s %s' % (
            r['i'], r['name'][:26], r['kind'], r['nbits'], r['npause'], fmt(r['n'], '%d'),
            fmt(r['err'], '%+.2f'), fmt(r['slack'], '%d'), fmt(r['cpu'], '%d'),
            r['info'][:22], 'ok' if not r['res'] else 'FAIL: ' + '; '.join(r['res'])))
        if verbose and r['stubs']:
            print('      library stubs before TX: %s' % ', '.join(sorted(set(r['stubs']))))


def watch_nfca_startup(bench):
    from m0sim import UC_ARM_REG_R0

    def startup(c):
        # A switch-from bench starts two personalities. Keep the target's observations.
        bench.start_duty = None
        bench.start_probes = 0

    def set_duty(c):
        if bench.st_ptr is None and hasattr(bench, 'start_duty'):
            bench.start_duty = c.reg(UC_ARM_REG_R0)

    def probe(c):
        if bench.st_ptr is None and hasattr(bench, 'start_probes'):
            bench.start_probes += 1

    funcs = bench.elf.func
    bench.core.add_hook(funcs['rf_pers_start'], startup)
    for name, hook in (('rf_threshold_set', set_duty), ('rf_thresh_search', probe)):
        if name in funcs:
            bench.core.add_hook(funcs[name], hook)


def run_case(args, elf, R, variant, t1, tag_id, limit, verbose, board='pico', check_startup=False):
    from m0sim import TagBench
    if variant == 'mf1':
        uid = list(tag_id[2:6])
        if uid[0] == 0x88:
            uid[0] = 0x89
        script = mf1_script
    else:
        uid = [0x04] + list(tag_id)
        if uid[3] == 0x88:
            uid[3] = 0x89
        script = ntag_script
    ctx = dict(uid=uid, key=args.key, limit_nfc=limit)
    app = getattr(args, 'app', False)
    bench = TagBench(elf, R, t1_fc=t1, tag_id=list(tag_id), profile=args.profile,
                     gap_us=args.gap_us, elf_ratio=args.elf_ratio, board=board,
                     trace_irq=bool(app and args.isr_us))
    if app:
        img = m0sim_mod().app_image_mf1(uid) if variant == 'mf1' else m0sim_mod().app_image_ntag(uid)
        bench.app = app_spec(args, elf, variant, img)
        if check_startup:
            watch_nfca_startup(bench)
    probe = ProbeTrace(bench, args.probe_limits)
    gen = script(ctx)
    # the bench needs frame.kind / limit_nfc; frames carry them
    stats = bench.run(gen)
    rows, viol = evaluate(bench, len(bench.frames), stats, R)
    viol += probe.violations()
    viol += getattr(bench, 'init_violations', [])
    if app:
        viol += app_violations(bench, stats)
        if check_startup:
            want_duty = 480 if (args.elf_ratio or R) == 10 else 960  # RF_DAC_DEFAULT
            if bench.start_duty != want_duty or bench.start_probes != 0:
                viol.append('NFC-A %s startup requested DAC duty %s and ran %d automatic field probes '
                            '(expected duty %d and 0 probes)' % (
                                variant, bench.start_duty, bench.start_probes, want_duty))
    bench.probe_summary = probe.summary()
    return bench, rows, viol, stats


# ================================================================ M3 app bench entry (m3-design.md §12.3, S1c)
def m0sim_mod():
    import m0sim
    return m0sim


APP_ISR_US = 1000.0     # §12.3: one injected TIMER_IRQ_3 entry per 1 ms (app benches; --isr-us 0: off)
# switch bench (§11 S1 "all personalities switch"): each variant's timing bench after a start of another
# personality that held a different PIO1 SM2 program / env SM (rf_pers.c §3.6 sequence in between)
APP_SWITCH_RING = dict(ntag='iso15693', mf1='felica', felica='iso15693', iso14b='iso15693', iso15693='felica')


def felica_card_fields(elf, core, addr):
    """felica_card_t at addr (DWARF layout) -> dict of byte lists."""
    lay = elf.struct('felica_card_t')
    if not lay:
        raise SetupError('no felica_card_t DWARF layout in %s' % elf.path)
    size, o = lay
    raw = bytes(core.uc.mem_read(addr, size))
    f = dict(idm=8, pmm=8, system_code=8, service_code=8, id_tail=8, block=256, ckv=2, ck=16)
    out = {k: list(raw[o[k]:o[k] + n]) for k, n in f.items()}
    out['block'] = [out['block'][16 * i:16 * i + 16] for i in range(16)]
    return out, raw


def felica_oracle_image(oracle):
    """The slot image of the oracle's card (felica_defaults(idm) + felica_init: demo_felica.c's card)."""
    fields, _ = felica_card_fields(oracle.elf, oracle.core, oracle.card)
    return m0sim_mod().app_image_felica(fields)


def app_default_image(elf, variant):
    """A slot image of `variant` for a switch-from start (the second default id of its bench)."""
    m = m0sim_mod()
    if variant == 'ntag':
        uid = [0x04] + list(bytes.fromhex(DEFAULT_IDS[1]))
        return m.app_image_ntag(uid[:3] + [0x89 if uid[3] == 0x88 else uid[3]] + uid[4:])
    if variant == 'mf1':
        uid = list(bytes.fromhex(DEFAULT_IDS[1])[2:6])
        return m.app_image_mf1([0x89 if uid[0] == 0x88 else uid[0]] + uid[1:])
    if variant == 'felica':
        return felica_oracle_image(m.FelicaCardOracle(elf, bytes.fromhex(DEFAULT_FELICA_IDS[1])))
    if variant == 'iso14b':
        return m.app_image_china2(bytes.fromhex(DEFAULT_14B_IDS[1]))
    return m.app_image_15693(m.app_generic15693(list(bytes.fromhex(DEFAULT_15693_IDS[1]))))


def app_spec(args, elf, variant, image):
    m = m0sim_mod()
    sw = None
    if args.switch_from:
        if args.switch_from == variant:
            raise SetupError('--switch-from %s is the variant itself' % variant)
        sw = m.AppSpec(args.switch_from, app_default_image(elf, args.switch_from))
    chunk = int(args.chunk_ms * 1000) if args.chunk_ms else None
    return m.AppSpec(variant, image, switch_from=sw, chunk_us=chunk, isr_us=args.isr_us)


def app_violations(bench, stats):
    """App-entry checks of one case: the start(s), one rf_pers_run chunk per session (unless --chunk-ms)
    returning RF_OK, the rf_pers_stats_t sum = the engine's counters, the injected ISR taken."""
    v = []
    spec = bench.app
    for r in bench.app_log:
        if r['rc'] != 0:
            v.append('app: rf_pers_start(%s) = %d' % (r['variant'], r['rc']))
    ch = bench.app_chunks
    if spec.chunk_us is None and len(ch) != 1:
        v.append('app: %d rf_pers_run chunks, expected 1 (the demo\'s single engine run)' % len(ch))
    for t0, t1, rc in ch:
        if rc != 0:
            v.append('app: rf_pers_run returned %d at clk %d (RF_OK expected)' % (rc, t0))
    acc = bench.app_acc
    if acc['chunks'] != len(ch):
        v.append('app: rf_pers_stats_t.chunks %d, %d calls' % (acc['chunks'], len(ch)))
    if stats is not None and len(ch) == 1:
        ov = 'overruns' if 'overruns' in stats else 'rx_overrun'
        for a, k in (('frames', 'frames'), ('answered', 'answered'), ('late', 'late'), ('rx_overrun', ov)):
            if acc[a] != stats.get(k):
                v.append('app: rf_pers_stats_t.%s %d != engine %s %s' % (a, acc[a], k, stats.get(k)))
        if acc['field_resets'] != stats.get('field_resets', 0):   # no idle reset with frames in the chunk
            v.append('app: rf_pers_stats_t.field_resets %d != engine %s' % (acc['field_resets'],
                                                                           stats.get('field_resets', 0)))
    if spec.isr_us:
        taken = [x for x in bench.isr['log'] if any(a <= x[1] <= (b or x[1]) for a, b in bench.app_eng)]
        if not taken:
            v.append('app: no injected timer ISR was taken inside the engine (IRQs never enabled?)')
    return v


def app_summary(bench):
    """Lines describing the app entry of a case."""
    out = []
    starts = ', '.join('%s rc %d SM2 owner %s (%d clk)' % (r['variant'], r['rc'], r['sm2'], r['clk'])
                       for r in bench.app_log)
    out.append('app: rf_pers_start %s; %d rf_pers_run chunk(s), acc %s' % (
        starts, len(bench.app_chunks), ' '.join('%s=%d' % kv for kv in bench.app_acc.items())))
    if bench.isr:
        isr = bench.isr
        lo_hi = [(a, b) for a, b in bench.app_eng]
        inside = [x for x in isr['log'] if any(a <= x[1] <= (b or x[1]) for a, b in lo_hi)]
        lat = [t - d for d, t in isr['log']]
        out.append('app: timer ISR injected every %d clk (%.0f us), %d clk each (handler %d + entry/exit %d), '
                   '%d taken (%d inside the engine), pend delay max %d clk (%.1f us)' % (
                       isr['period'], isr['period'] / bench.clk_per_us, isr['cost'], isr['handler'],
                       isr['cost'] - isr['handler'], len(isr['log']), len(inside), max(lat) if lat else 0,
                       (max(lat) if lat else 0) / bench.clk_per_us))
    return out


def felica_app_card_check(bench, oracle):
    """The FeliCa card rf_pers_start built from the image (captured at its felica_init) = the oracle's
    felica_defaults + felica_init card (demo_felica.c), byte for byte: checked before the session."""
    return getattr(bench, 'app_card_viol', [])


def felica_app_card_compare(bench, oracle):
    if bench.app_card is None:
        return ['app: felica_init not seen in rf_pers_start']
    _, fw = felica_card_fields(bench.elf, bench.core, bench.app_card)
    _, orc = felica_card_fields(oracle.elf, oracle.core, oracle.card)
    if fw != orc:
        diff = [i for i in range(len(fw)) if fw[i] != orc[i]]
        return ['app: FeliCa card from the image != the demo card at bytes %s (fw %s, demo %s)' % (
            diff[:8], fw[diff[0]:diff[0] + 8].hex(), orc[diff[0]:diff[0] + 8].hex())]
    return []


def i15_app_card_check(bench, oracle, raw0):
    """The 15693 card at the engine entry = the oracle's (app_generic15693 = iso15693_generic_card)
    byte for byte except the memory pointer (block memory compared by iso15693_evaluate)."""
    if bench.fw_card_raw is None:
        return ['app: firmware card not captured']
    raw = bench.fw_card_raw[0]
    lay = bench.elf.struct('iso15693_card_t')
    mo = lay[1]['mem'] if lay else 28
    a = bytearray(raw[:len(raw0)])
    b = bytearray(raw0[:len(raw)])
    a[mo:mo + 4] = b[mo:mo + 4] = b'\0' * 4
    if a != b:
        diff = [i for i in range(len(a)) if a[i] != b[i]]
        return ['app: 15693 card from the image != the demo card at struct bytes %s' % diff[:8]]
    return []


# ================================================================ FeliCa (m2c-felica-design.md §13)
DEFAULT_FELICA_IDS = ('0123456789abcdef', 'a55a3cc3966900ff')
# comparator edge delays fall/rise[/jitter] in 1/fc: ideal, and a slow ENV
# comparator (fall late 3, rise late 8, +-2 jitter on every edge)
DEFAULT_EDGES = ('0/0', '3/8/2')
FELICA_SVC_RO = 0x000B          # Lite-S read-only service (every block)
FELICA_SVC_RW = 0x0009          # Lite-S read/write service
B2B_GAP_US = 200.0              # second back-to-back case: next command 0.2 ms after the end
IRQ_GUARD_CONTRACT_US = 300.0   # §13: "IRQ-masked stretch <= frame + 0.3 ms guard + answer"


class FFrame:
    """One FeliCa reader frame (see m0sim.FelicaBench)."""

    def __init__(self, name, pkt, kind, wait_nfc, expect=None, tsn=0, limit_nfc=0, crc_xor=0,
                 follow_gap_nfc=None):
        from m0sim import felica_body
        assert kind in ('poll', 'cmd', 'none')
        self.name, self.pkt, self.kind = name, list(pkt), kind
        self.body = felica_body(pkt, crc_xor)
        self.wait_nfc, self.expect, self.tsn, self.limit_nfc = wait_nfc, expect, tsn, limit_nfc
        self.follow_gap_nfc = follow_gap_nfc
        self.crc_xor = crc_xor
        self.errors = []
        self.info = ''

    def err(self, msg):
        self.errors.append(msg)


def felica_consts(src, elf_path):
    """Timing constants from the firmware tree (felica_frame.h, felica_codec.h,
    felica_tag_engine.h) and the SM2 program's HALF / LEAD cycles from the
    generated header next to the ELF (build dir rf2040_pio/), else from the
    .pio's c-sdk block. -D overrides given to the build are not seen."""
    fh = os.path.join(src, 'src', 'felica', 'felica_frame.h')
    ch = os.path.join(src, 'src', 'felica', 'felica_codec.h')
    eh = os.path.join(src, 'src', 'engine', 'felica_tag_engine.h')
    c = dict(slot0=read_define(fh, 'FELICA_SLOT0_NFC'), slot=read_define(fh, 'FELICA_SLOT_NFC'),
             offset=read_define(fh, 'FELICA_TAG_SLOT_OFFSET_NFC'),
             min_turn=read_define(fh, 'FELICA_TAG_MIN_TURN_NFC'),
             rd_tail=read_define(fh, 'FELICA_RD_TAIL_NFC'),
             preamble=read_define(ch, 'FELICA_PICC_PREAMBLE_BITS'),
             guard_ticks=read_define(eh, 'FELICA_IRQ_GUARD_TICKS'))
    gen = os.path.join(os.path.dirname(os.path.abspath(elf_path)), 'rf2040_pio', 'rf_tx_felica.pio.h')
    if not os.path.isfile(gen):
        gen = os.path.join(src, 'src', 'pio', 'rf_tx_felica.pio')
    c['tx_half'] = read_define(gen, 'RF_TX_FELICA_HALF_CYCLES')
    c['tx_lead'] = read_define(gen, 'RF_TX_FELICA_LEAD_CYCLES')
    c['tx_src'] = gen
    return c


def felica_script(ctx):
    """FeliCa Lite-S (demo_felica.c: felica_defaults image, IDm = the id with its
    upper nibble cleared). Polling FFFF TSN 0 / TSN 3 / TSN 3 with request
    code 1, Polling for a foreign system code (silent), Read Without
    Encryption of 1 and 4 blocks, Write Without Encryption, read-back, a
    CRC-error frame (silent), two back-to-back pairs (a Polling whose answer
    the next command must abandon: gap 0 and gap 0.2 ms), a final Polling.
    Expected responses come from the card oracle (felica_process of the same
    ELF); the script adds its own structural checks."""
    orc, C = ctx['oracle'], ctx['c']

    def check(f, a):
        """answer vs the oracle's response; returns a (or None)."""
        if a is None:
            return None
        if f.expect is not None and a != f.expect:
            f.err('answer %s, expected %s' % (bytes(a).hex(), bytes(f.expect).hex()))
        return a

    def poll(name, sc, rc, tsn, follow=None):
        pkt = [6, 0x00, sc >> 8, sc & 0xFF, rc, tsn]
        exp = orc.process(pkt)
        return FFrame(name, pkt, 'poll' if exp else 'none',
                      C['slot0'] + C['slot'] * (tsn + 1) + C['rd_tail'], expect=exp, tsn=tsn,
                      follow_gap_nfc=follow)

    def check_poll(f, a, rc):
        a = check(f, a)
        if a is None:
            return
        want = 20 if rc else 18
        if len(a) != want or a[1] != 0x01 or a[2:10] != ctx['idm']:
            f.err('Polling response %s: want LEN %d, code 01, IDm %s' % (
                bytes(a).hex(), want, bytes(ctx['idm']).hex()))
        f.info = 'PMm ' + bytes(a[10:18]).hex() + (' SC ' + bytes(a[18:20]).hex() if rc else '')

    def read(name, idm, pmm, blocks, crc_xor=0, follow=None):
        pkt = [14 + 2 * len(blocks), 0x06] + list(idm) + [1, FELICA_SVC_RO & 0xFF, FELICA_SVC_RO >> 8,
                                                          len(blocks)]
        for b in blocks:
            pkt += [0x80, b]
        lim = felica_pmm_timeout_nfc(pmm[5], len(blocks))
        exp = orc.process(pkt) if not crc_xor else None    # a CRC error is never processed
        return FFrame(name, pkt, 'cmd' if exp else 'none', lim + C['rd_tail'], expect=exp,
                      limit_nfc=lim, crc_xor=crc_xor, follow_gap_nfc=follow)

    def check_read(f, a, n, data=None):
        a = check(f, a)
        if a is None:
            return None
        if len(a) != 13 + 16 * n or a[1] != 0x07 or a[2:10] != ctx['idm'] or a[10:13] != [0, 0, n]:
            f.err('Read response %s: want LEN %d, code 07, IDm, status 00 00, %d blocks' % (
                bytes(a[:13]).hex(), 13 + 16 * n, n))
            return None
        blk = [a[13 + 16 * i:29 + 16 * i] for i in range(n)]
        if data is not None:
            for i, d in data.items():
                if blk[i] != d:
                    f.err('block #%d %s, expected %s' % (i, bytes(blk[i]).hex(), bytes(d).hex()))
        f.info = ' '.join(bytes(b[:4]).hex() for b in blk)
        return blk

    from m0sim import felica_pmm_timeout_nfc
    # 1-3 Polling FFFF: TSN 0, TSN 3 (the cached halves), TSN 3 with request code 1
    f = poll('POLL FFFF rc0 TSN0', 0xFFFF, 0, 0)
    if f.expect is None or len(f.expect) < 18:
        f.err('the card oracle does not answer Polling FFFF: cannot continue')
        yield f
        return
    pmm = f.expect[10:18]
    check_poll(f, (yield f), 0)
    f = poll('POLL FFFF rc0 TSN3', 0xFFFF, 0, 3)
    check_poll(f, (yield f), 0)
    f = poll('POLL FFFF rc1 TSN3', 0xFFFF, 1, 3)
    check_poll(f, (yield f), 1)
    # 4 foreign system code: silent
    f = poll('POLL ABCD (silent)', 0xABCD, 0, 0)
    if f.kind != 'none':
        f.err('the card oracle answers Polling ABCD: pick another foreign system code')
    a = yield f
    if a is not None:
        f.err('answered (%s) but must stay silent' % bytes(a).hex())
    idm = ctx['idm']
    # 5-6 Read Without Encryption, 1 and 4 blocks
    f = read('READ 1 blk (82)', idm, pmm, [0x82])
    blk = check_read(f, (yield f), 1)
    if blk is not None and blk[0][:8] != idm:
        f.err('ID block 82 bytes 0..7 %s, expected the IDm' % bytes(blk[0][:8]).hex())
    f = read('READ 4 blk (00..03)', idm, pmm, [0, 1, 2, 3])
    blk0 = check_read(f, (yield f), 4)
    # 7 Write Without Encryption (block 1), 8 read-back
    data = [(0x5A + 17 * i) & 0xFF for i in range(16)]
    pkt = [32, 0x08] + list(idm) + [1, FELICA_SVC_RW & 0xFF, FELICA_SVC_RW >> 8, 1, 0x80, 0x01] + data
    lim = felica_pmm_timeout_nfc(pmm[6], 1)
    exp = orc.process(pkt)
    f = FFrame('WRITE 1 blk (01)', pkt, 'cmd' if exp else 'none', lim + C['rd_tail'], expect=exp,
               limit_nfc=lim)
    if exp is None:
        f.err('the card oracle does not answer the write')
    a = check(f, (yield f))
    if a is not None:
        if len(a) != 12 or a[1] != 0x09 or a[2:10] != idm or a[10:12] != [0, 0]:
            f.err('Write response %s: want LEN 12, code 09, IDm, status 00 00' % bytes(a).hex())
        else:
            f.info = 'status 00 00'
    f = read('READ 4 blk (read-back)', idm, pmm, [0, 1, 2, 3])
    want = {1: data}
    if blk0 is not None:
        want.update({0: blk0[0], 2: blk0[2], 3: blk0[3]})
    check_read(f, (yield f), 4, want)
    # 9 CRC error: silent
    f = read('READ 1 blk CRC error', idm, pmm, [0x82], crc_xor=0x0001)
    a = yield f
    if a is not None:
        f.err('answered (%s) a frame with a CRC error' % bytes(a).hex())
    # 10-13 back to back: a Polling whose answer the next command abandons
    for gap_nfc, tag in ((0, 'gap 0'), (int(round(B2B_GAP_US * FC_MHZ)), 'gap %g us' % B2B_GAP_US)):
        f = poll('POLL FFFF b2b %s' % tag, 0xFFFF, 0, 0, follow=gap_nfc)
        f.kind = 'none'      # its answer must be abandoned (the next frame starts in its slot wait)
        a = yield f
        if a is not None:
            f.err('answered (%s) although the next frame started before slot 0' % bytes(a).hex())
        f = read('READ 1 blk after b2b %s' % tag, idm, pmm, [0x82])
        check_read(f, (yield f), 1)
    # 14 the tag is still fine
    f = poll('POLL FFFF rc0 TSN0 (end)', 0xFFFF, 0, 0)
    check_poll(f, (yield f), 0)



def tx_clkdiv_viol(bench, sm, want, what):
    """[S5] the chip SM's CLKDIV as the firmware wrote it (m0sim TagPeriph
    decodes it at every TX enable and clocks the TX model with it): integer,
    = want at every enable."""
    v = list(bench.per.tx_clkdiv_errors)
    divs = sorted(set(raw >> 16 for _, s, raw in bench.per.tx_clkdiv_log if s == sm))
    if divs and divs != [want]:
        v.append('PIO1 SM%d CLKDIV INT %s at the TX enables, want %s = %d' % (sm, divs, what, want))
    return v

def _felica_where(bench, ts):
    """M3-S7a: ' at <ms> (<us> after frame #i end)' for event times ts (clk), to localize an overflow or an
    RX restart against the script (bench.frames' t_end)."""
    out = []
    for t in ts:
        prev = None
        for i, rec in enumerate(bench.frames):
            te = rec.get('t_end')
            if te is not None and te <= t:
                prev = (i, te)
        out.append('%.3f ms%s' % (t / bench.clk_per_us / 1000.0, '' if prev is None else
                                  ' = %.1f us after frame #%d end' % ((t - prev[1]) / bench.clk_per_us, prev[0])))
    return (' at ' + ', '.join(out)) if out else ''


def felica_evaluate(bench, stats, C, R):
    """-> (rows, violations, irq summary). Per frame (m2c-felica-design.md §2.2,
    §13): Polling: first load-on in [slot start + OFFSET, +64/fc] of a slot
    0..TSN, never early; other answers: first load-on >= T_end + MIN_TURN and
    <= T_end + the PMm limit of the command; decoded bytes = the oracle's,
    preamble = FELICA_PICC_PREAMBLE_BITS zeros, CRC good, load off after the
    CRC (tail halves, and the held level at the disable), no TX underrun, TX
    not disabled before the last CRC half ended; silent frames silent.
    Session: engine counters (late, rx_overrun, frame_err, field_resets 0;
    frames = frames sent; crc_err = CRC-error frames; answered = answers on
    air; abandoned = back-to-back frames), no pause-FIFO overflow, no TX
    FIFO overflow, one RX session, one calibration, SM1 never enabled.
    IRQ-masked stretches (§11, §13): each <= the air time of the reader frames
    it overlaps (first dip .. command end) + the contract's 0.3 ms guard
    (IRQ_GUARD_CONTRACT_US; or FELICA_IRQ_GUARD_TICKS if larger) + the SM2
    enable..disable time of the answers it overlaps. The engine masks at
    FELICA_IRQ_GUARD_TICKS (0.295 ms) before T_tx; the TX epilogue after the
    SM2 disable (re-arm, drain, return, unmask) is what the 5 us difference
    absorbs: the margin against FELICA_IRQ_GUARD_TICKS alone is reported."""
    rows, viol = [], []
    hc = 32 * R
    answered = 0
    want_abandon = want_crc = 0
    for i, rec in enumerate(bench.frames):
        fr = rec['frame']
        res = []
        slot = err = d_nfc = None
        txs = rec['tx']
        if fr.follow_gap_nfc is not None:
            want_abandon += 1
        if fr.crc_xor:
            want_crc += 1
        if txs:
            answered += len(txs)
            tx = txs[0]
            dec = tx['dec']
            fo = tx['first_on']
            if fr.kind == 'none':
                res.append('answered (must stay silent)')
            if fo is None:
                res.append('TX enabled but no load-on half')
            elif fr.kind == 'poll':
                rel = fo - rec['t_end'] - (C['slot0'] + C['offset']) * R
                slot = int(round(rel / (C['slot'] * R)))
                err = (rel - slot * C['slot'] * R) / R
                if slot < 0 or slot > fr.tsn:
                    res.append('slot %d outside 0..TSN %d' % (slot, fr.tsn))
                if err < 0:
                    res.append('EARLY by %.2f/fc in slot %d' % (-err, slot))
                elif err > 64:
                    res.append('LATE by %.2f/fc in slot %d (> 64/fc)' % (err, slot))
            elif fr.kind == 'cmd':
                d_nfc = (fo - rec['t_end']) / R
                if d_nfc < C['min_turn']:
                    res.append('answer %.1f/fc after the command end < MIN_TURN %d/fc' % (
                        d_nfc, C['min_turn']))
                if d_nfc > fr.limit_nfc:
                    res.append('answer %.1f/fc after the command end > PMm limit %d/fc' % (
                        d_nfc, fr.limit_nfc))
            if tx['underrun']:
                res.append('TX FIFO underrun (SM2 stalled mid-frame)')
            if dec['err']:
                res.append('answer: ' + dec['err'])
            else:
                if not dec['crc_ok']:
                    res.append('answer CRC wrong')
                if dec['zeros'] != C['preamble']:
                    res.append('answer preamble %d zero bits, expected %d' % (dec['zeros'], C['preamble']))
                if not dec['tail_ok'] or tx['level_at_dis']:
                    res.append('load on after the last CRC half (tail / held level)')
                need_end = fo + dec['nhalves'] * hc
                if tx['dis'] < need_end:
                    res.append('TX disabled %d clk before the last CRC half ended' % (need_end - tx['dis']))
                if fr.kind != 'none' and fr.expect is None:
                    res.append('answer without an expected response')
            for _ in txs[1:]:
                res.append('second answer to one frame')
        elif fr.kind != 'none':
            why = []
            a0, a1 = rec.get('st_start'), rec.get('st_end')
            if a0 and a1:
                for k in ('late', 'abandoned', 'rx_overrun', 'crc_err', 'frame_err'):
                    if a1.get(k, 0) > a0.get(k, 0):
                        why.append('engine %s +%d' % (k, a1[k] - a0[k]))
            if rec['txat'] is None:
                why.append('no rf_tag_tx_felica_at call')
            res.append('NO ANSWER' + (' (%s)' % ', '.join(why) if why else ''))
        res += fr.errors
        cpu = None if rec['proc'] is None else (rec['proc'] - rec['t_end']) / bench.clk_per_us
        txat = None if rec['txat'] is None else (rec['txat'] - rec['t_end']) / bench.clk_per_us
        rows.append(dict(i=i, name=fr.name, kind=fr.kind, nbytes=len(fr.pkt), npause=rec['npause'],
                         slot=slot, err=err, d=d_nfc, cpu=cpu, txat=txat, info=fr.info, res=res))
        for r in res:
            viol.append('#%d %s: %s' % (i, fr.name, r))
    if bench.orphan_tx:
        viol.append('%d TX before the first frame' % len(bench.orphan_tx))
    if stats is None:
        viol.append('engine stats not captured (felica_tag_engine_run not entered?)')
    else:
        want = dict(frames=len(bench.frames), crc_err=want_crc, frame_err=0, answered=answered,
                    late=0, abandoned=want_abandon, rx_overrun=0, field_resets=0)
        for k, v in want.items():
            if stats.get(k) != v:
                viol.append('engine %s = %s, expected %d' % (k, stats.get(k), v))
        if stats.get('polls', 0) < 1:
            viol.append('engine polls = 0: the cached Polling answer was never reused')
    m = bench.per.meter
    if m.dropped:
        viol.append('pause FIFO overflow: %d words dropped%s' % (m.dropped, _felica_where(bench, m.drop_t[:1])))
    if bench.tx2.over:
        viol.append('SM2 TX FIFO overflow (push while full)')
    viol += tx_clkdiv_viol(bench, bench.FEL_SM, R, 'R (one SM cycle per 1/fc)')
    if bench.sm1_enables:
        viol.append('SM1 (14A TX) enabled %d times in FeliCa mode' % len(bench.sm1_enables))
    n_rx = sum(1 for t in bench.rx_enables if bench.done_t is None or t <= bench.done_t)
    if n_rx != 1:
        viol.append('RX session started %d times (restarts%s)' % (
            n_rx, _felica_where(bench, bench.rx_enables[1:n_rx][:2])))
    if bench.engine_calls != 1 or bench.cal_calls != 1:
        viol.append('engine runs %d, calibrations %d (expected 1 / 1)' % (bench.engine_calls,
                                                                         bench.cal_calls))
    # IRQ-masked stretches
    guard_eng = C['guard_ticks'] * R // 5
    guard = max(guard_eng, int(IRQ_GUARD_CONTRACT_US * bench.clk_per_us))
    worst = None
    worst_eng = None
    st_list = bench.irq_stretches()
    for a, b in st_list:
        fr_air = sum(min(b, r['t_end']) - max(a, r['first_fall']) for r in bench.frames
                     if r['first_fall'] is not None and r['first_fall'] < b and r['t_end'] > a)
        ans = sum(min(b, x['dis']) - max(a, x['en']) for r in bench.frames for x in r['tx']
                  if x['en'] < b and x['dis'] > a)
        bound = fr_air + guard + ans
        if worst is None or (b - a) - bound > worst[0]:
            worst = ((b - a) - bound, a, b, bound)
        ex = (b - a) - (fr_air + guard_eng + ans)
        if worst_eng is None or ex > worst_eng:
            worst_eng = ex
        if b - a > bound:
            viol.append('IRQs masked %.1f us at %.3f ms > bound %.1f us (frames %.1f + guard %.1f + '
                        'answers %.1f)' % ((b - a) / bench.clk_per_us, (a - bench.engine_t0) /
                                           bench.clk_per_us / 1000, bound / bench.clk_per_us,
                                           fr_air / bench.clk_per_us, guard / bench.clk_per_us,
                                           ans / bench.clk_per_us))
    longest = max((b - a for a, b in st_list), default=0)
    irq = ('%d IRQ-masked stretches, longest %.1f us; tightest margin to frames + %.0f us + answers: '
           '%.1f us (to frames + FELICA_IRQ_GUARD_TICKS %.1f us + answers: %.2f us)' % (
               len(st_list), longest / bench.clk_per_us, guard / bench.clk_per_us,
               (-worst[0] / bench.clk_per_us) if worst else 0.0, guard_eng / bench.clk_per_us,
               (-worst_eng / bench.clk_per_us) if worst_eng is not None else 0.0))
    return rows, viol, irq


def print_felica_table(rows):
    print(' %-3s %-26s %-5s %3s %3s %4s %8s %9s %8s %8s  %-28s %s' % (
        '#', 'frame', 'kind', 'len', 'np', 'slot', 'err/fc', 'turn/fc', 'proc_us', 'txat_us',
        'answer', 'result'))
    for r in rows:
        print(' %-3d %-26s %-5s %3d %3d %4s %8s %9s %8s %8s  %-28s %s' % (
            r['i'], r['name'][:26], r['kind'], r['nbytes'], r['npause'], fmt(r['slot'], '%d'),
            fmt(r['err'], '%+.2f'), fmt(r['d'], '%.1f'), fmt(r['cpu'], '%.1f'), fmt(r['txat'], '%.1f'),
            r['info'][:28], 'ok' if not r['res'] else 'FAIL: ' + '; '.join(r['res'])))


def parse_edges(spec):
    v = [float(x) for x in spec.split('/')]
    if len(v) not in (2, 3) or any(x < 0 for x in v):
        raise SetupError('--edges takes fall/rise[/jitter] in 1/fc (>= 0), got %r' % spec)
    if len(v) == 2:
        v.append(0.0)
    if v[2] > v[0]:
        raise SetupError('--edges %s: jitter > fall delay could make a fall early (reference = '
                         'ideal air)' % spec)
    return tuple(v)


def run_felica_case(args, elf, R, C, edges, idm8, board):
    from m0sim import FelicaBench, FelicaCardOracle
    oracle = FelicaCardOracle(elf, idm8)
    exp_idm = [idm8[0] & 0x0F] + list(idm8[1:8])   # felica_defaults: upper nibble cleared
    ctx = dict(oracle=oracle, c=C, idm=exp_idm)
    bench = FelicaBench(elf, R, board=board, idm=list(idm8), gap_us=args.gap_us, edges=edges,
                        tx_half=C['tx_half'], tx_lead=C['tx_lead'])
    app = getattr(args, 'app', False)
    if app:
        from m0sim import app_prepare
        bench.app = app_spec(args, elf, 'felica', felica_oracle_image(oracle))
        app_prepare(bench)
        bench.app_card_viol = felica_app_card_compare(bench, oracle)   # before any command
    stats = bench.run(felica_script(ctx))
    rows, viol, irq = felica_evaluate(bench, stats, C, R)
    viol += getattr(bench, 'init_violations', [])
    if app:
        viol += app_violations(bench, stats)
        viol += felica_app_card_check(bench, oracle)
    return bench, rows, viol, stats, irq


# ================================================================ ISO 14443B (m2c-iso14b-design.md §13 S5)
DEFAULT_14B_IDS = ('0123456789abcdef', 'a55a3cc3966900ff')
# PCD frame shapes sof0/sof1/egt/eof (etu) [/fall/rise/jitter (1/fc) of the tag
# ENV comparator]: ISO minimum SOF / EOF (10 etu) on ideal air, and ISO maximum
# SOF / EOF (11 etu) with a 1-etu PCD EGT on a slow comparator (fall 3, rise 8,
# +-2 jitter on every edge)
DEFAULT_14B_PCD = ('10/2/0/10', '11/3/1/11/3/8/2')
CHINA2_ATQB = [0x50, 0x00, 0x00, 0x00, 0x00, 0xD1, 0x03, 0x86, 0x0C, 0x00, 0x80, 0x80]   # §9.3
CHINA2_UID_CMD = [0x00, 0x36, 0x00, 0x00, 0x08]
B14_B2B_NFC = 128          # back to back after a silent frame: the next SOF 1 etu after its EOF rise
B14_TR2_NFC = 1792         # back to back after an answer: TR2 min (§2.1 [std-check]) after its EOF
DEC_BUDGET_CLK = 150       # §6.3 / §15 S1 open item: <= 150 clk per decoder call at 10·fc
# On schedule (§2.4, §11): the first chip at t_eof_rise + ISO14B_PICC_TR0_NFC, i.e. TR0 + the comparator
# rise delay after the ideal EOF rise, within -(jitter + SCHED_LO) .. +(jitter + SCHED_HI) /fc (env START
# latency 0..3 ticks + the 2-clk synchroniser, e16 anchor +-1 tick, the TX poll granularity). An answer
# that fell back to `now + ISO14B_TAG_TX_AHEAD_TICKS` (CPU late; the ATQB chips are cached so that this
# never happens, contract §2.4 "m0sim proves it") lands later and fails it.
SCHED_LO_NFC = 1.0
SCHED_HI_NFC = 8.0          # one chip
IRQ_GUARD_14B_US = 20.0    # masked time beyond frames + answers (EOF -> TX setup is in the span; the
                           # guard covers the TX epilogue: SM2 re-arm, env restart, unmask)


class BFrame:
    """One 14B reader frame (see m0sim.Iso14bBench). payload without CRC; wire
    = payload + CRC_B (crc_xor corrupts it). kind 'atqb' | 'other' | 'none'."""

    def __init__(self, name, payload, kind, wait_nfc, expect=None, crc_xor=0, follow_nfc=None):
        from m0sim import crc_b
        assert kind in ('atqb', 'other', 'none')
        self.name, self.payload, self.kind = name, list(payload), kind
        c = crc_b(payload)
        c = [c[0] ^ (crc_xor & 0xFF), c[1] ^ (crc_xor >> 8)]
        self.wire = list(payload) + c
        self.wait_nfc, self.expect, self.crc_xor, self.follow_nfc = wait_nfc, expect, crc_xor, follow_nfc
        self.errors = []
        self.info = ''

    def err(self, msg):
        self.errors.append(msg)


def load_pio_program(path, name):
    """{words, wrap_target, wrap, offsets} of program `name` from a pioasm(-lite)
    c-sdk header (None if absent)."""
    try:
        txt = open(path).read()
    except OSError:
        return None
    m = re.search(r'static __pio_const uint16_t %s_program_instructions\[\] = \{(.*?)\};' % name, txt, re.S)
    if not m:
        return None
    d = dict(words=[int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]{4})\s*,', m.group(1))], offsets={})
    for key in ('wrap_target', 'wrap'):
        k = re.search(r'#define %s_%s (\d+)' % (name, key), txt)
        d[key] = int(k.group(1)) if k else None
    for e in re.finditer(r'#define %s_offset_(\w+) (\d+)u' % name, txt):
        d['offsets'][e.group(1)] = int(e.group(2))
    return d


def iso14b_consts(src, elf_path):
    """Timing constants from the firmware tree (iso14b_codec.h, iso14b_frame.h,
    iso14b_tag_engine.h) and the chip SM's CYCLES / LEAD and the env program
    from the generated headers next to the ELF (build dir rf2040_pio/), else
    from the .pio's c-sdk block. -D overrides given to the build are not seen."""
    ch = os.path.join(src, 'src', 'iso14b', 'iso14b_codec.h')
    fh = os.path.join(src, 'src', 'iso14b', 'iso14b_frame.h')
    eh = os.path.join(src, 'src', 'engine', 'iso14b_tag_engine.h')
    c = dict(tr0=read_define(ch, 'ISO14B_PICC_TR0_NFC'), tr1=read_define(ch, 'ISO14B_PICC_TR1_CHIPS'),
             sof0=read_define(ch, 'ISO14B_PICC_SOF0_CHIPS'), sof1=read_define(ch, 'ISO14B_PICC_SOF1_CHIPS'),
             egt=read_define(ch, 'ISO14B_PICC_EGT_CHIPS'), eof=read_define(ch, 'ISO14B_PICC_EOF_CHIPS'),
             tail=read_define(ch, 'ISO14B_PICC_TAIL_CHIPS'), gap=read_define(ch, 'ISO14B_TAG_ENV_GAP_TICKS'),
             tr0_min=read_define(fh, 'ISO14B_TR0_MIN_NFC'), tr0_atqb=read_define(fh, 'ISO14B_TR0_ATQB_MAX_NFC'),
             atqb_margin=read_define(eh, 'ISO14B_TAG_ATQB_MARGIN_NFC'))
    gdir = os.path.join(os.path.dirname(os.path.abspath(elf_path)), 'rf2040_pio')
    gen = os.path.join(gdir, 'rf_tx_chip.pio.h')
    if not os.path.isfile(gen):
        gen = os.path.join(src, 'src', 'pio', 'rf_tx_chip.pio')
    c['chip_cycles'] = read_define(gen, 'RF_TX_CHIP_CYCLES')
    c['chip_lead'] = read_define(gen, 'RF_TX_CHIP_LEAD_CYCLES')
    c['tx_src'] = gen
    c['env_prog'] = load_pio_program(os.path.join(gdir, 'rf_rx_env.pio.h'), 'rf_rx_env')
    return c


def parse_pcd14b(spec):
    v = [float(x) for x in spec.split('/')]
    if len(v) not in (4, 7) or any(x < 0 for x in v):
        raise SetupError('--pcd takes sof0/sof1/egt/eof (etu)[/fall/rise/jitter (1/fc)], got %r' % spec)
    if len(v) == 4:
        v += [0.0, 0.0, 0.0]
    if not (10 <= v[0] <= 11 and 2 <= v[1] <= 3 and 0 <= v[2] <= 6 and 10 <= v[3] <= 11):
        raise SetupError('--pcd %s: outside ISO/IEC 14443-3 (SOF 10..11 + 2..3, EGT 0..6, EOF 10..11 etu)'
                         % spec)
    if v[6] > v[5]:
        raise SetupError('--pcd %s: jitter > rise delay could make the EOF rise (the TR0 reference) early'
                         % spec)
    to = lambda etu: int(round(etu * 128))
    return dict(sof0=to(v[0]), sof1=to(v[1]), egt=to(v[2]), eof=to(v[3]), fall=v[4], rise=v[5], jit=v[6],
                spec=spec)


def b14_seed(uid):
    """demo_14b.c tag_setup: the PICC seed derived from the UID."""
    s = 0
    for b in uid:
        s = ((s << 5) ^ (s >> 27) ^ b) & 0xFFFFFFFF
    return s


def iso14b_script(ctx):
    """CHINA_II (demo_14b.c: iso14b_china2_card with the 8-byte UID; contract
    §9.3: PUPI 00000000, AppData D1 03 86 0C, ProtInfo 00 80 80, `00 36 00 00
    08` -> UID 90 00): REQB N=1, WUPB N=1, REQB N=16 until the card draws a
    slot > 1, a Slot-MARKER of another slot (silent) and, back to back 1 etu
    later, the Slot-MARKER of the drawn slot, ATTRIB, the UID command, an
    unknown command (silent), the UID command with a bad CRC (silent) and, back
    to back 1 etu later, the good one, HLTB TR2 min after that answer, REQB in
    HALT (silent), WUPB with a bad CRC (silent) and, back to back, WUPB (wakes),
    REQB N=1 with the extended-ATQB bit (3-byte ProtInfo: still 12 bytes).
    Expected answers come from the card oracle (iso14b_picc of the same ELF);
    the script checks them against the CHINA_II facts independently."""
    orc, C, uid = ctx['oracle'], ctx['c'], list(ctx['uid'])
    wait = C['tr0_atqb']

    def fr(name, payload, crc_xor=0, follow=None, want=None, want_kind=None):
        if crc_xor:
            kind, exp = 'none', None       # the engine drops a bad CRC before prepare
        else:
            k, exp, _ = orc.process(payload)
            kind = ('none', 'atqb', 'other')[k]
        f = BFrame(name, payload, kind, wait, expect=exp, crc_xor=crc_xor, follow_nfc=follow)
        if want_kind is not None and kind != want_kind:
            f.err('card oracle: %s, script expects %s' % (kind, want_kind))
        if want is not None and exp != want:
            f.err('card oracle answer %s, CHINA_II (contract §9.3) %s' % (
                bytes(exp or []).hex(), bytes(want).hex()))
        return f

    def check(f, a):
        if a is None:
            return None
        if f.expect is not None and a != f.expect:
            f.err('answer %s, expected %s' % (bytes(a).hex(), bytes(f.expect).hex()))
        f.info = bytes(a).hex()
        return a

    def silent(f, a):
        if a is not None:
            f.err('answered (%s) but must stay silent' % bytes(a).hex())

    f = fr('REQB N=1', [0x05, 0x00, 0x00], want=CHINA2_ATQB, want_kind='atqb')
    check(f, (yield f))
    f = fr('WUPB N=1', [0x05, 0x00, 0x08], want=CHINA2_ATQB, want_kind='atqb')
    check(f, (yield f))
    slot = None
    for k in range(8):
        f = fr('REQB N=16 #%d' % (k + 1), [0x05, 0x00, 0x04])
        if f.kind == 'none':
            slot = orc.picc_state()['slot']
            f.info = 'drew slot %d' % slot
            silent(f, (yield f))
            break
        check(f, (yield f))
    if slot is None or not 2 <= slot <= 16:
        f.err('the card never drew a slot > 1 in 8 REQB N=16 (slot %s): no Slot-MARKER case' % slot)
        return
    other = 3 if slot == 2 else 2
    f = fr('SLOT-MARKER %d (not drawn)' % other, [((other - 1) << 4) | 5], follow=B14_B2B_NFC,
           want_kind='none')
    silent(f, (yield f))
    f = fr('SLOT-MARKER %d (b2b)' % slot, [((slot - 1) << 4) | 5], want=CHINA2_ATQB, want_kind='atqb')
    check(f, (yield f))
    f = fr('ATTRIB', [0x1D, 0, 0, 0, 0, 0x00, 0x02, 0x00, 0x00], want=[0x00], want_kind='other')
    check(f, (yield f))
    f = fr('UID 00 36 00 00 08', CHINA2_UID_CMD, want=uid + [0x90, 0x00], want_kind='other')
    check(f, (yield f))
    f = fr('unknown 00 84 00 00 08', [0x00, 0x84, 0x00, 0x00, 0x08], want_kind='none')
    silent(f, (yield f))
    f = fr('UID bad CRC', CHINA2_UID_CMD, crc_xor=0x0001, follow=B14_B2B_NFC)
    silent(f, (yield f))
    f = fr('UID (b2b after bad CRC)', CHINA2_UID_CMD, follow=B14_TR2_NFC, want=uid + [0x90, 0x00],
           want_kind='other')
    check(f, (yield f))
    f = fr('HLTB (TR2 after answer)', [0x50, 0, 0, 0, 0], want=[0x00], want_kind='other')
    check(f, (yield f))
    f = fr('REQB in HALT', [0x05, 0x00, 0x00], want_kind='none')
    silent(f, (yield f))
    f = fr('WUPB bad CRC (HALT)', [0x05, 0x00, 0x08], crc_xor=0x0100, follow=B14_B2B_NFC)
    silent(f, (yield f))
    f = fr('WUPB (b2b, wakes)', [0x05, 0x00, 0x08], want=CHINA2_ATQB, want_kind='atqb')
    check(f, (yield f))
    f = fr('REQB N=1 ext (b5)', [0x05, 0x00, 0x10], want=CHINA2_ATQB, want_kind='atqb')
    check(f, (yield f))


def iso14b_evaluate(bench, stats, C, R, fwi, orc_rng0):
    """-> (rows, violations, summary lines). Per frame (§2.4, §13 S5; T_end =
    the PCD EOF rise on ideal air): ATQB first chip in [T_end + TR0min, T_end +
    TR0max_ATQB] (1024 .. 4096/fc), never early; other answers >= T_end +
    1024/fc and <= T_end + FWT(card FWI); every answer on schedule (first chip
    = T_end + ISO14B_PICC_TR0_NFC + the comparator rise delay, -(jitter +
    SCHED_LO_NFC) .. +(jitter + SCHED_HI_NFC): no late-path fallback, the ATQB
    cache works); the answer decoded by the reference
    BPSK decoder: chip 0 load on, TR1 / SOF0 / SOF1 / EGT / EOF chip counts =
    the iso14b_codec.h defaults, every phase reversal on a subcarrier period
    and every bit constant for 1 etu, characters on the etu grid of the first
    start bit, >= TAIL load-off chips after the EOF and load off at the SM2
    disable, SM2 not disabled before the EOF ended, no SM2 underrun; bytes =
    the oracle's, CRC_B good; silent frames silent. Session: engine counters,
    no env-FIFO overrun, no SM2 TX FIFO overflow, SM0 (pause meter) and SM1
    (14A TX) never enabled, one env start per answer + 1, every env arm
    correct (Pio0Env), one engine run and one calibration, the firmware PICC
    seeded as the oracle, the e16 error of every env start within the
    contract's +-4 ticks for every tick-0 lag, every IRQ-masked stretch <=
    the frames + answers it overlaps + IRQ_GUARD_14B_US, and at 10·fc the
    decoder calls <= DEC_BUDGET_CLK clk."""
    rows, viol, summ = [], [], []
    cc = C['chip_cycles'] * R
    fwt = 4096 << fwi
    answered = atqb = crc = ignored = 0
    tr0s = []
    cpu = []
    sh = bench.shape
    for i, rec in enumerate(bench.frames):
        fr = rec['frame']
        res = []
        d_nfc = None
        txs = rec['tx']
        if fr.crc_xor:
            crc += 1
        elif fr.kind == 'none':
            ignored += 1
        if txs:
            answered += len(txs)
            tx = txs[0]
            dec = tx['dec']
            if fr.kind == 'none':
                res.append('answered (must stay silent)')
            if fr.kind == 'atqb':
                atqb += 1
            d_nfc = (tx['first'] - rec['t_end']) / R
            tr0s.append((fr.kind, d_nfc, rec['eof_nfc']))
            exc = d_nfc - C['tr0'] - sh['rise']
            if exc < -(sh['jit'] + SCHED_LO_NFC) or exc > sh['jit'] + SCHED_HI_NFC:
                res.append('OFF SCHEDULE: first chip %.1f/fc after the EOF rise, expected TR0 %d + rise %g '
                           '(-%g .. +%g)/fc (late-path fallback?)' % (d_nfc, C['tr0'], sh['rise'],
                                                                      sh['jit'] + SCHED_LO_NFC,
                                                                      sh['jit'] + SCHED_HI_NFC))
            if rec['txat'] is not None:
                cpu.append((fr.kind, (rec['txat'] - rec['t_end']) / bench.clk_per_us))
            if d_nfc < C['tr0_min']:
                res.append('EARLY: first chip %.1f/fc after the EOF rise < TR0min %d/fc' % (d_nfc, C['tr0_min']))
            lim = C['tr0_atqb'] if fr.kind == 'atqb' else fwt
            if d_nfc > lim:
                res.append('LATE: first chip %.1f/fc after the EOF rise > %d/fc (%s)' % (
                    d_nfc, lim, 'TR0max ATQB' if fr.kind == 'atqb' else 'FWT(%d)' % fwi))
            if tx['underrun']:
                res.append('SM2 underrun (the TX FIFO ran dry mid-frame)')
            if dec['err']:
                res.append('answer: ' + dec['err'])
            else:
                for k, want in (('tr1', C['tr1']), ('sof0', C['sof0']), ('sof1', C['sof1']), ('eof', C['eof'])):
                    if dec[k] != want:
                        res.append('%s %d chips, expected %d' % (k.upper(), dec[k], want))
                if any(x != C['egt'] for x in dec['egt']):
                    res.append('EGT %s chips, expected %d' % (dec['egt'], C['egt']))
                if dec['off_grid']:
                    res.append('%d character(s) off the etu grid of the first start bit' % dec['off_grid'])
                if not dec['tail_ok'] or dec['tail'] < C['tail'] or tx['level_at_dis']:
                    res.append('load on after the EOF (tail %d chips, ok %s, level at disable %d)' % (
                        dec['tail'], dec['tail_ok'], tx['level_at_dis']))
                if tx['dis'] < tx['eof_end']:
                    res.append('SM2 disabled %d clk before the EOF ended' % (tx['eof_end'] - tx['dis']))
                if not dec['crc_ok']:
                    res.append('answer CRC_B wrong')
                if fr.kind != 'none' and fr.expect is not None and dec['bytes'][:-2] != fr.expect:
                    pass    # reported by the script (answer vs oracle)
            for _ in txs[1:]:
                res.append('second answer to one frame')
        elif fr.kind != 'none':
            why = []
            a0, a1 = rec.get('st_start'), rec.get('st_end')
            if a0 and a1:
                for k in ('late', 'crc_err', 'frame_err', 'rx_overrun', 'ignored'):
                    if a1.get(k, 0) > a0.get(k, 0):
                        why.append('engine %s +%d' % (k, a1[k] - a0[k]))
            if rec['txat'] is None:
                why.append('no rf_tag_tx_chip_at call')
            res.append('NO ANSWER' + (' (%s)' % ', '.join(why) if why else ''))
        res += fr.errors
        us = bench.clk_per_us
        proc = None if rec['proc'] is None else (rec['proc'] - rec['t_end']) / us
        txat = None if rec['txat'] is None else (rec['txat'] - rec['t_end']) / us
        rows.append(dict(i=i, name=fr.name, kind=fr.kind, nbytes=len(fr.wire), eof=rec['eof_nfc'] / 128.0,
                         d=d_nfc, proc=proc, txat=txat, info=fr.info, res=res))
        for r in res:
            viol.append('#%d %s: %s' % (i, fr.name, r))
    if bench.orphan_tx:
        viol.append('%d TX before the first frame' % len(bench.orphan_tx))
    if stats is None:
        viol.append('engine stats not captured (iso14b_tag_engine_run not entered?)')
    else:
        want = dict(frames=len(bench.frames), crc_err=crc, frame_err=0, answered=answered, late=0,
                    rx_overrun=0, field_resets=0, atqb=atqb, ignored=ignored)
        for k, v in want.items():
            if stats.get(k) != v:
                viol.append('engine %s = %s, expected %d' % (k, stats.get(k), v))
    env = bench.env
    if env.dropped or env.stall:
        viol.append('env FIFO overrun: %d words dropped' % env.dropped)
    if bench.tx2.over:
        viol.append('SM2 TX FIFO overflow (push while full)')
    viol += tx_clkdiv_viol(bench, bench.CHIP_SM, R, 'R (one SM cycle per 1/fc)')
    if bench.sm1_enables:
        viol.append('SM1 (14A TX) enabled %d times in 14B mode' % len(bench.sm1_enables))
    if bench.rx_enables:
        viol.append('PIO1 SM0 (pause meter) enabled %d times in 14B mode' % len(bench.rx_enables))
    n_env = sum(1 for t in bench.env_enables if bench.done_t is None or t <= bench.done_t)
    if n_env != answered + 1:
        viol.append('env RX started %d times, expected %d (session + one restart per answer)' % (
            n_env, answered + 1))
    for e in bench.pio0.errors:
        viol.append('env arm: ' + e)
    if bench.engine_calls != 1 or bench.cal_calls != 1:
        viol.append('engine runs %d, calibrations %d (expected 1 / 1)' % (bench.engine_calls, bench.cal_calls))
    if bench.fw_picc is None or bench.fw_picc['rng'] != orc_rng0 or bench.fw_picc['state'] != 0:
        viol.append('firmware PICC at the engine entry %s, oracle rng %08x state IDLE (demo seed changed?)'
                    % (bench.fw_picc, orc_rng0))
    # e16 (RF_TAG_ENV_TB_OFFSET): the firmware's counter estimate at env tick 0
    # minus the modelled counter there, for every tick-0 lag a = 1..div clk
    errs = []
    for s in bench.env_starts:
        if s['e16'] is None or None in s['ctr']:
            viol.append('env start at clk %d: e16 or the time base not captured' % s['t_en'])
            continue
        errs.append([((s['e16'] - c + 0x8000) & 0xFFFF) - 0x8000 for c in s['ctr']])
    if errs:
        lo = [min(e[a] for e in errs) for a in range(len(errs[0]))]
        hi = [max(e[a] for e in errs) for a in range(len(errs[0]))]
        if min(lo) < -4 or max(hi) > 4:
            viol.append('e16 error %d..%d ticks outside the contract +-4' % (min(lo), max(hi)))
        summ.append('env starts %d: e16 - counter at tick 0 = %s ticks for a tick-0 lag of %s clk '
                    '(the model runs a = %d)' % (len(errs), ', '.join(
                        '%+d..%+d' % (l, h) if l != h else '%+d' % l for l, h in zip(lo, hi)),
                        '/'.join(str(a) for a in range(1, len(lo) + 1)), len(lo)))
    # IRQ-masked stretches
    us = bench.clk_per_us
    guard = int(IRQ_GUARD_14B_US * us)
    spans = []
    for rec in bench.frames:
        if rec['first_fall'] is None:
            continue
        end = max([rec['t_end']] + [x['dis'] for x in rec['tx']])
        spans.append((rec['first_fall'], end))
    st_list = bench.irq_stretches()
    worst = None
    for a, b in st_list:
        cov = sum(min(b, s1) - max(a, s0) for s0, s1 in spans if s0 < b and s1 > a)
        ex = (b - a) - cov
        if worst is None or ex > worst[0]:
            worst = (ex, a, b, cov)
        if ex > guard:
            viol.append('IRQs masked %.1f us at %.3f ms: %.1f us beyond the frames + answers it overlaps '
                        '(guard %.0f us)' % ((b - a) / us, (a - bench.engine_t0) / us / 1000, ex / us,
                                              IRQ_GUARD_14B_US))
    longest = max((b - a for a, b in st_list), default=0)
    summ.append('%d IRQ-masked stretches, longest %.1f us; worst excess over the frames + answers it overlaps '
                '%.2f us (guard %.0f us)' % (len(st_list), longest / us, (worst[0] / us) if worst else 0.0,
                                             IRQ_GUARD_14B_US))
    # decoder per-call cycles
    parts = []
    for name, v in bench.calls.items():
        if not v:
            parts.append('%s -' % name)
            continue
        parts.append('%s max %d mean %.0f (n %d)' % (name, max(v), sum(v) / len(v), len(v)))
        if R == 10 and name != 'iso14b_env_acc_step' and max(v) > DEC_BUDGET_CLK:
            viol.append('%s takes up to %d clk per call > %d (§6.3 budget at 10·fc)' % (
                name, max(v), DEC_BUDGET_CLK))
    summ.append('clk per call (entry -> return): ' + '; '.join(parts) +
                ('  [budget %d at 10·fc]' % DEC_BUDGET_CLK))
    if cpu:
        tr0_us = C['tr0'] / FC_MHZ
        parts = []
        for k in ('atqb', 'other'):
            v = [x for kk, x in cpu if kk == k]
            if v:
                parts.append('%s max %.1f us' % (k, max(v)))
        summ.append('CPU: PCD EOF rise -> rf_tag_tx_chip_at entry %s (the first chip is due TR0 = %.1f us '
                    'after the rise: slack >= %.1f us)' % (', '.join(parts), tr0_us,
                                                         tr0_us - max(x for _, x in cpu)))
    if tr0s:
        for k in ('atqb', 'other'):
            v = [d for kk, d, _ in tr0s if kk == k]
            if v:
                summ.append('TR0 %s: %.1f .. %.1f /fc after the EOF rise (window [%d, %d])' % (
                    k, min(v), max(v), C['tr0_min'], C['tr0_atqb'] if k == 'atqb' else fwt))
    summ.append('env meter: %d words, FIFO max %d of %d, longest word wait (visible -> popped) %.2f us '
                '(%.0f ticks); %d env starts' % (env.pushed, env.max_level, env.DEPTH, env.max_lat / us,
                                                 env.max_lat / max(1, R // 5), n_env))
    return rows, viol, summ


def print_14b_table(rows):
    print(' %-3s %-26s %-5s %3s %4s %8s %8s %8s  %-26s %s' % (
        '#', 'frame', 'kind', 'len', 'eof', 'tr0/fc', 'prep_us', 'txat_us', 'answer', 'result'))
    for r in rows:
        print(' %-3d %-26s %-5s %3d %4g %8s %8s %8s  %-26s %s' % (
            r['i'], r['name'][:26], r['kind'], r['nbytes'], r['eof'], fmt(r['d'], '%.1f'),
            fmt(r['proc'], '%.1f'), fmt(r['txat'], '%.1f'), r['info'][:26],
            'ok' if not r['res'] else 'FAIL: ' + '; '.join(r['res'])))


def run_14b_case(args, elf, R, C, shape, uid, board):
    from m0sim import Iso14bBench, Iso14bCardOracle, app_prepare
    bench = Iso14bBench(elf, R, board=board, uid=list(uid), gap_us=args.gap_us, shape=shape,
                        chip_cycles=C['chip_cycles'], chip_lead=C['chip_lead'], env_prog=C['env_prog'])
    app = getattr(args, 'app', False)
    if app:
        # rf_pers.c seeds the PICC with a UID hash xor the start time: the oracle takes the seed
        # iso14b_picc_init got in the firmware's start (the demo's is b14_seed(uid))
        bench.app = app_spec(args, elf, 'iso14b', m0sim_mod().app_image_china2(uid))
        app_prepare(bench)
        if bench.app_seed is None:
            raise m0sim_mod().SimError('app: iso14b_picc_init not seen in rf_pers_start')
        seed = bench.app_seed
    else:
        seed = b14_seed(uid)
    oracle = Iso14bCardOracle(elf, uid, seed)
    rng0 = oracle.picc_state()['rng']
    ctx = dict(oracle=oracle, c=C, uid=uid)
    stats = bench.run(iso14b_script(ctx))
    fwi = CHINA2_ATQB[11] >> 4
    rows, viol, summ = iso14b_evaluate(bench, stats, C, R, fwi, rng0)
    viol += getattr(bench, 'init_violations', [])
    if app:
        viol += app_violations(bench, stats)
    return bench, rows, viol, stats, summ


# ================================================================ ISO 15693 (m2c-iso15693-design.md §13 S5)
# demo flash-ID sources (demo_15693_set_id): card UID = fid[3..7] 01 04 E0 (uid[4] type bits SLIX), so the
# 16-slot inventory slot (uid[0] & 0x0F) is fid[3] & 0x0F: slot 0 (answer to the request itself) and 13
DEFAULT_15693_IDS = ('5a3cc3a0123456ff', '0123456d89abcdef')
# VCD air shapes pause/fall/rise/jitter[/ripple] (1/fc): 100 % ASK, ISO's maximum 128/fc pause on ideal air;
# 100 % ASK, ISO's minimum 81/fc pause on a slow comparator; 10 % ASK, slow crossings (fall 10, rise 12 +- 2)
# with comparator chatter next to both crossings (ripple)
DEFAULT_15693_VCD = ('128/0/0/0', '81/3/6/2', '128/10/12/2/1')
I15_DEC_BUDGET_CLK = 200    # §6.3: <= 200 clk per decoder call at 10·fc
I15_IRQ_MAX_US = 50000.0    # §2.5 / §11: masked stretch <= 50 ms
IRQ_GUARD_15693_US = 20.0   # masked time beyond the frames + answers it overlaps (TX epilogue, as 14B)
# On schedule (§2.5, O-S5.3): first chip - (env START of the EOF rise + t1 ticks - lag) within
# [-I15_SCHED_TICKS, +I15_SCHED_TICKS ticks + I15_SCHED_HAL_CLK]: the e16 anchor (+-1 tick, contract +-4
# checked separately) and the HAL's enable latency in CPU time (rf_tag_tx_chip16_at's tight poll: one
# 13-clk iteration of an APB counter load + compare + branch, then ~6 clk to the CTRL store)
I15_SCHED_TICKS = 2
I15_SCHED_HAL_CLK = 24


class VFrame:
    """One 15693 VCD frame (see m0sim.Iso15693Bench): payload without CRC (None = a lone EOF), coding 4 |
    256; wire = payload + CRC (crc_xor corrupts it). kind 'now' | 'none' | 'on_eof' (the oracle's answer
    kind), low = the answer's data rate, next_nfc = the gap to the next frame (after the answer's EOF end,
    else after this frame's EOF rise; None = t2 / t3), patch = (nblocks, bsize, mem) of the card."""

    def __init__(self, name, payload, kind, expect=None, low=False, coding=4, crc_xor=0, next_nfc=None,
                 patch=None, cap=False):
        from m0sim import crc_b
        self.name, self.payload, self.kind, self.expect, self.low = name, payload, kind, expect, low
        self.coding, self.crc_xor, self.next_nfc, self.patch, self.cap = coding, crc_xor, next_nfc, patch, cap
        if payload is None:
            self.wire = None
        else:
            c = crc_b(payload)
            self.wire = list(payload) + [c[0] ^ (crc_xor & 0xFF), c[1] ^ (crc_xor >> 8)]
        self.errors = []
        self.info = ''

    def err(self, msg):
        self.errors.append(msg)


def iso15693_consts(src, elf_path, R):
    """Timing constants from the firmware tree (iso15693_frame.h, iso15693_codec.h, iso15693_tag_engine.h,
    iso15693_vcd.h, rf_tag_engine.h) and the chip SM's CYCLES / LEAD and the env program from the generated
    headers next to the ELF. -D overrides given to the build are not seen."""
    d = os.path.join(src, 'src', 'iso15693')
    fh, ch, vh = (os.path.join(d, x) for x in ('iso15693_frame.h', 'iso15693_codec.h', 'iso15693_vcd.h'))
    eh = os.path.join(src, 'src', 'engine', 'iso15693_tag_engine.h')
    th = os.path.join(src, 'src', 'engine', 'rf_tag_engine.h')
    c = dict(t1=read_define(fh, 'ISO15693_T1_NOM_NFC'), t1_min=read_define(fh, 'ISO15693_T1_MIN_NFC'),
             t1_max=read_define(fh, 'ISO15693_T1_MAX_NFC'), t2=read_define(fh, 'ISO15693_T2_MIN_NFC'),
             t3=read_define(fh, 'ISO15693_T3_MIN_NFC'), tx_max=read_define(fh, 'ISO15693_VICC_TX_MAX'),
             tx_max_low=read_define(fh, 'ISO15693_VICC_TX_MAX_LOW'),
             chip_nfc=read_define(ch, 'ISO15693_VICC_CHIP_NFC'), tail=read_define(ch, 'ISO15693_VICC_TAIL_CHIPS'),
             gap=read_define(ch, 'ISO15693_TAG_ENV_GAP_TICKS'), lag=read_define(eh, 'ISO15693_TAG_RISE_LAG_TICKS'),
             opt_delay_us=read_define(vh, 'ISO15693_VCD_OPT_EOF_DELAY_US'),
             ahead_cyc=read_define(th, 'RF_TAG_TX_MIN_AHEAD_CYC'))
    tick = max(1, R // 5)
    c['ahead_ticks'] = -(-c['ahead_cyc'] // tick)                 # RF_TICKS_CEIL_OF_CYC
    c['budget_clk'] = (c['t1'] * 5 - c['ahead_ticks']) * tick     # §2.5: EOF rise -> SM2 enable
    gdir = os.path.join(os.path.dirname(os.path.abspath(elf_path)), 'rf2040_pio')
    gen = os.path.join(gdir, 'rf_tx_chip.pio.h')
    if not os.path.isfile(gen):
        gen = os.path.join(src, 'src', 'pio', 'rf_tx_chip.pio')
    c['chip_cycles'] = read_define(gen, 'RF_TX_CHIP_CYCLES')
    c['chip_lead'] = read_define(gen, 'RF_TX_CHIP_LEAD_CYCLES')
    c['tx_src'] = gen
    c['env_prog'] = load_pio_program(os.path.join(gdir, 'rf_rx_env.pio.h'), 'rf_rx_env')
    return c


def parse_vcd15693(spec):
    v = [float(x) for x in spec.split('/')]
    if len(v) not in (4, 5) or any(x < 0 for x in v):
        raise SetupError('--vcd takes pause/fall/rise/jitter[/ripple] (1/fc), got %r' % spec)
    if len(v) == 4:
        v.append(0.0)
    if not 81 <= v[0] <= 128:
        raise SetupError('--vcd %s: pause outside ISO/IEC 15693-2 100 %% ASK 81..128/fc' % spec)
    if v[3] > v[2]:
        raise SetupError('--vcd %s: jitter > rise delay could make the EOF rise (the t1 reference) early' % spec)
    if v[2] > 24:
        raise SetupError('--vcd %s: rise delay > 24/fc leaves t1 (+-32/fc) no room' % spec)
    return dict(pause=v[0], fall=v[1], rise=v[2], jit=v[3], ripple=int(v[4]), spec=spec)


def i15_uid(fid):
    """iso15693_generic.h: the card UID (air order) from the flash unique ID."""
    u = list(fid[3:8]) + [0x01, 0x04, 0xE0]
    u[4] = (fid[7] & 0xE7) | 0x10
    return u


def iso15693_script(ctx):
    """The generic SLIX-like card (demo_15693.c: iso15693_generic_card from the flash ID; contract §9.3:
    28 x 4 B, CC E1 40 0D 01 / 03 00 FE 00, DSFID 00, AFI 00, IC ref 01). §13 S5 list: 1-slot inventory,
    16-slot inventory + 15 lone EOFs (the answer only in the card's slot), an inventory with the
    Sub-carrier flag (silent), an inventory with a bad CRC (silent), stay quiet (silent), an inventory in
    QUIET (silent), select, system information, read multiple 28 blocks + security, an option-1 write (silent)
    and its lone EOF ISO15693_VCD_OPT_EOF_DELAY_US later (the answer), read single of that block as a 1-of-256
    request, a low-rate inventory and a low-rate read multiple of 9 blocks, then the 162-byte answer
    (TX_MAX 160 + CRC: read multiple of 53 blocks of 3 B on a patched card image). Expected answers come
    from the card oracle (iso15693_vicc of the same ELF); the script checks them against the generic-card
    facts independently. Every request after an answer starts t2 after its EOF, after a silent one t3
    after its EOF rise (the bench)."""
    orc, C, fid = ctx['oracle'], ctx['c'], ctx['fid']
    uid = i15_uid(fid)
    slot = uid[0] & 0x0F
    mem0 = [0xE1, 0x40, 0x0D, 0x01, 0x03, 0x00, 0xFE, 0x00] + [0] * (26 * 4)

    def fr(name, payload, want=None, want_kind=None, coding=4, crc_xor=0, next_nfc=None, patch=None, cap=False):
        if patch is not None:
            orc.patch(*patch)
        if payload is None:
            k, exp, low, _ = orc.eof()
        elif crc_xor:
            orc.frame_error()             # the engine drops a bad CRC before prepare (vicc_frame_error)
            k, exp, low = 0, None, 0
        else:
            k, exp, low, _ = orc.process(payload)
        kind = ('none', 'now', 'on_eof')[k]
        f = VFrame(name, payload, kind, expect=exp if kind == 'now' else None, low=bool(low), coding=coding,
                   crc_xor=crc_xor, next_nfc=next_nfc, patch=patch, cap=cap)
        if want_kind is not None and kind != want_kind:
            f.err('card oracle: %s, script expects %s' % (kind, want_kind))
        if want is not None and kind == 'now' and exp != want:
            f.err('card oracle answer %s, generic card (contract §9.3) %s' % (bytes(exp or []).hex(),
                                                                             bytes(want).hex()))
        return f

    def check(f, a):
        if a is None:
            return None
        if f.expect is not None and a != f.expect:
            f.err('answer %s, expected %s' % (bytes(a).hex(), bytes(f.expect).hex()))
        f.info = bytes(a).hex()
        return a

    def silent(f, a):
        if a is not None:
            f.err('answered (%s) but must stay silent' % bytes(a).hex())

    inv = [0x00, 0x00] + uid
    f = fr('INVENTORY 1 slot', [0x26, 0x01, 0x00], want=inv, want_kind='now')
    check(f, (yield f))
    f = fr('INVENTORY 16 slots', [0x06, 0x01, 0x00], want=inv, want_kind='now' if slot == 0 else 'none')
    f.info = 'card slot %d' % slot
    (check if slot == 0 else silent)(f, (yield f))
    for k in range(1, 16):
        f = fr('EOF slot %d' % k, None, want=inv, want_kind='now' if k == slot else 'none')
        (check if k == slot else silent)(f, (yield f))
    f = fr('INVENTORY sub-carrier 1', [0x27, 0x01, 0x00], want_kind='none')
    silent(f, (yield f))
    f = fr('INVENTORY bad CRC', [0x26, 0x01, 0x00], crc_xor=0x0001, want_kind='none')
    silent(f, (yield f))
    f = fr('STAY QUIET', [0x22, 0x02] + uid, want_kind='none')
    silent(f, (yield f))
    f = fr('INVENTORY in QUIET', [0x26, 0x01, 0x00], want_kind='none')
    silent(f, (yield f))
    f = fr('SELECT', [0x22, 0x25] + uid, want=[0x00], want_kind='now')
    check(f, (yield f))
    f = fr('SYSINFO (selected)', [0x12, 0x2B], want=[0x00, 0x0F] + uid + [0x00, 0x00, 0x1B, 0x03, 0x01],
           want_kind='now')
    check(f, (yield f))
    rm = [0x00]
    for b in range(28):
        rm += [0x00] + mem0[4 * b:4 * b + 4]
    f = fr('READ MULTIPLE 28 + sec', [0x52, 0x23, 0x00, 0x1B], want=rm, want_kind='now')
    check(f, (yield f))
    data = [0xDE, 0xAD, 0xBE, 0xEF]
    opt_nfc = int(round(C['opt_delay_us'] * FC_MHZ))
    f = fr('WRITE 05 option 1', [0x52, 0x21, 0x05] + data, want_kind='on_eof', next_nfc=opt_nfc)
    silent(f, (yield f))
    f = fr('EOF (option-1 answer)', None, want=[0x00], want_kind='now')
    check(f, (yield f))
    f = fr('READ 05 (1-of-256)', [0x12, 0x20, 0x05], want=[0x00] + data, want_kind='now', coding=256)
    check(f, (yield f))
    f = fr('INVENTORY low rate', [0x24, 0x01, 0x00], want=inv, want_kind='now')
    check(f, (yield f))
    rm9 = [0x00] + mem0[:20] + data + mem0[24:36]
    f = fr('READ MULTIPLE 9 low rate', [0x10, 0x23, 0x00, 0x08], want=rm9, want_kind='now')
    check(f, (yield f))
    nb, bs = 53, 3
    pm = [(0x5A + 7 * i) & 0xFF for i in range(nb * bs)]
    f = fr('READ MULT 53x3 (162 B)', [0x12, 0x23, 0x00, nb - 1], want=[0x00] + pm, want_kind='now',
           patch=(nb, bs, pm), cap=True)
    check(f, (yield f))


def iso15693_evaluate(bench, stats, C, R, orc_card):
    """-> (rows, violations, summary lines). Per frame (§2.5, §13 S5; T_end = the VCD EOF pause end on the
    air): first chip in [T_end + t1min, T_end + t1max] (4320 .. 4384/fc), never early; on schedule (first
    chip = the env START the firmware took as the EOF rise + t1 ticks - lag, I15_SCHED_*); the
    first load-on chip 768/fc (3072/fc low rate) after it; chips 16/fc = 80 ticks (SM2 CLKDIV 2R decoded,
    every pin segment on the chip grid); the reference decoder: SOF / bits with exactly 8m pulses per
    modulated half / EOF, >= TAIL load-off chips and load off at the SM2 disable, SM2 not disabled before
    the EOF ended, no underrun; bytes = the oracle's, CRC good; silent frames silent; EOF rise ->
    rf_tag_tx_chip16_at entry <= the §2.5 budget (t1 - RF_TAG_TX_MIN_AHEAD_TICKS). Session: engine
    counters, no env-FIFO overrun, no SM2 overflow, PIO1 SM0 / SM1 and the 8/fc and FeliCa TX never used,
    one env start per answer + 1, every env arm right, e16 within +-4 ticks, every IRQ-masked stretch <= 50
    ms and <= the frames + answers it overlaps + IRQ_GUARD_15693_US, the 162-byte encode (prepare + CRC +
    chips) within the budget, at 10·fc the decoder calls <= I15_DEC_BUDGET_CLK clk."""
    rows, viol, summ = [], [], []
    tick = max(1, R // 5)
    t1t = C['t1'] * 5 - C['lag']
    answered = low_rate = crc = ignored = lone = dual = c256 = nreq = 0
    t1s, sched, cpu, onl = [], [], [], []
    enc = []
    for i, rec in enumerate(bench.frames):
        fr = rec['frame']
        res = []
        d_nfc = None
        txs = rec['tx']
        if fr.payload is None:
            lone += 1
        else:
            nreq += 1
            if fr.coding == 256:
                c256 += 1
            if fr.crc_xor:
                crc += 1
            else:
                if fr.kind == 'none':
                    ignored += 1
                if fr.payload[0] & 0x01:      # Sub-carrier_flag (counted for every good-CRC request)
                    dual += 1
        if txs:
            answered += len(txs)
            tx = txs[0]
            dec = tx['dec']
            if fr.low:
                low_rate += 1
            if fr.kind != 'now':
                res.append('answered (must stay silent: %s)' % fr.kind)
            d_nfc = (tx['first'] - rec['t_end']) / R
            t1s.append((fr.low, d_nfc))
            if d_nfc < C['t1_min']:
                res.append('EARLY: first chip %.2f/fc after the EOF rise < t1min %d/fc' % (d_nfc, C['t1_min']))
            if d_nfc > C['t1_max']:
                res.append('LATE: first chip %.2f/fc after the EOF rise > t1max %d/fc' % (d_nfc, C['t1_max']))
            er = bench.env_rise_clk(rec)
            if er is None:
                res.append('no env START after the EOF fall')
            else:
                ex = (tx['first'] - er) / tick - t1t
                sched.append(ex)
                rec['sched'] = ex
                hi = I15_SCHED_TICKS + I15_SCHED_HAL_CLK / tick
                if not -I15_SCHED_TICKS <= ex <= hi:
                    res.append('OFF SCHEDULE: first chip = env EOF rise + t1 %+.1f ticks (window %+d..%+.1f)' % (
                        ex, -I15_SCHED_TICKS, hi))
            if tx['chip_clk'] != C['chip_nfc'] * R:
                res.append('chip %d clk (SM2 CLKDIV %d x %d cycles), want 16/fc = %d clk (80 ticks)' % (
                    tx['chip_clk'], tx['div'], C['chip_cycles'], C['chip_nfc'] * R))
            if tx['seg_bounds_off']:
                res.append('%d pin level changes off the 16/fc chip grid' % tx['seg_bounds_off'])
            want_pre = (768 if not fr.low else 3072) * R
            if tx['first_on'] is None or tx['first_on'] - tx['first'] != want_pre:
                res.append('first load-on chip %s clk after the first chip, want %d (768 | 3072/fc)' % (
                    None if tx['first_on'] is None else tx['first_on'] - tx['first'], want_pre))
            else:
                onl.append((tx['first_on'] - rec['t_end']) / R)
            if tx['underrun']:
                res.append('SM2 underrun (the TX FIFO ran dry mid-frame)')
            if dec['err']:
                res.append('answer (%s rate): %s' % ('low' if fr.low else 'high', dec['err']))
            else:
                if not dec['tail_ok'] or dec['tail'] < C['tail'] or tx['level_at_dis']:
                    res.append('load on after the EOF (tail %d chips, ok %s, level at disable %d)' % (
                        dec['tail'], dec['tail_ok'], tx['level_at_dis']))
                if tx['dis'] < tx['eof_end']:
                    res.append('SM2 disabled %d clk before the EOF ended' % (tx['eof_end'] - tx['dis']))
                if not dec['crc_ok']:
                    res.append('answer CRC wrong')
                nw = len(dec['bytes'])
                want_chips = (512 + 1024 * nw + 320 if fr.low else 128 + 256 * nw + 80) + C['tail']
                if rec['txat_args'] is not None and rec['txat_args'][1] != want_chips:
                    res.append('nchips %d, want ISO15693_VICC_CHIPS(%d) = %d' % (rec['txat_args'][1], nw,
                                                                                 want_chips))
            if rec['txat'] is not None:
                c = rec['txat'] - rec['t_end']
                cpu.append((fr.payload is None, fr.cap, c))
                if c > C['budget_clk']:
                    res.append('CPU: EOF rise -> rf_tag_tx_chip16_at %d clk > the §2.5 budget %d' % (
                        c, C['budget_clk']))
            for _ in txs[1:]:
                res.append('second answer to one frame')
        elif fr.kind == 'now':
            why = []
            a0, a1 = rec.get('st_start'), rec.get('st_end')
            if a0 and a1:
                for k in ('late', 'crc_err', 'frame_err', 'rx_overrun', 'ignored'):
                    if a1.get(k, 0) > a0.get(k, 0):
                        why.append('engine %s +%d' % (k, a1[k] - a0[k]))
            if rec['txat'] is None:
                why.append('no rf_tag_tx_chip16_at call')
            res.append('NO ANSWER' + (' (%s)' % ', '.join(why) if why else ''))
        if fr.cap:
            # the 162-byte encode: prepare + CRC append + chips, in this frame's EOF -> TX window
            lo, hi = rec['t_cpu'], rec['txat'] if rec['txat'] is not None else rec['t_end'] + C['budget_clk']
            parts = {}
            for nm in ('iso15693_vicc_prepare', 'iso14b_crc_ok', 'iso14b_crc_append', 'iso15693_vicc_chips'):
                parts[nm] = sum(d for t0, d in bench.timed[nm] if lo <= t0 <= hi)
            tot = sum(parts.values())
            enc.append((len(fr.expect or []) + 2, tot, parts))
            if tot > C['budget_clk']:
                res.append('162-byte encode %d clk > the §2.5 budget %d' % (tot, C['budget_clk']))
        res += fr.errors
        us = bench.clk_per_us
        rows.append(dict(i=i, name=fr.name, kind=fr.kind, low=fr.low, coding=fr.coding,
                         nbytes=0 if fr.wire is None else len(fr.wire), d=d_nfc, sched=rec.get('sched'),
                         proc=None if rec['proc'] is None else (rec['proc'] - rec['t_end']) / us,
                         txat=None if rec['txat'] is None else (rec['txat'] - rec['t_end']) / us,
                         info=fr.info, res=res))
        for r in res:
            viol.append('#%d %s: %s' % (i, fr.name, r))
    if bench.orphan_tx:
        viol.append('%d TX before the first frame' % len(bench.orphan_tx))
    if bench.other_tx:
        viol.append('8/fc / FeliCa / 14A TX called in 15693 mode: %s' % sorted(set(n for _, n in bench.other_tx)))
    if stats is None:
        viol.append('engine stats not captured (iso15693_tag_engine_run not entered?)')
    else:
        want = dict(frames=nreq, lone_eofs=lone, crc_err=crc, frame_err=0, answered=answered, late=0,
                    rx_overrun=0, field_resets=0, dual_sub=dual, low_rate=low_rate, coding256=c256,
                    ignored=ignored, too_long=0, clock_gaps=0)
        # [R-3] the counters as the script left them (the bench's 100 s session-end timer jump may be read
        # as one clock gap + one catch-up after it, depending on the loop phase); nothing else may change after
        st_done = getattr(bench, 'st_done', None) or stats
        for k, v in want.items():
            if st_done.get(k) != v:
                viol.append('engine %s = %s, expected %d' % (k, st_done.get(k), v))
        for k in stats:
            dk = stats[k] - st_done.get(k, 0)
            if dk and not (k in ('clock_gaps', 'clock_catchups') and dk == 1):
                viol.append('engine %s changed by %d after the script ended' % (k, dk))
        if stats.get('clock_gaps', 0) != st_done.get('clock_gaps', 0):
            summ.append('session end: the bench\'s 100 s timer jump was read as a clock gap (after the script)')
    env = bench.env
    if env.dropped or env.stall:
        viol.append('env FIFO overrun: %d words dropped' % env.dropped)
    if bench.tx2.over:
        viol.append('SM2 TX FIFO overflow (push while full)')
    if bench.sm1_enables:
        viol.append('SM1 (14A TX) enabled %d times in 15693 mode' % len(bench.sm1_enables))
    if bench.rx_enables:
        viol.append('PIO1 SM0 (pause meter) enabled %d times in 15693 mode' % len(bench.rx_enables))
    viol += tx_clkdiv_viol(bench, bench.CHIP_SM, 2 * R, 'RF_TX_CHIP16_CLKDIV = 2R')
    if not any(s == bench.CHIP_SM for _, s, _ in bench.per.tx_clkdiv_log):
        viol.append('PIO1 SM2 CLKDIV never decoded (no TX enable seen)')
    n_env = sum(1 for t in bench.env_enables if bench.done_t is None or t <= bench.done_t)
    if n_env != answered + 1:
        viol.append('env RX started %d times, expected %d (session + one restart per answer)' % (n_env, answered + 1))
    for e in bench.pio0.errors:
        viol.append('env arm: ' + e)
    app = getattr(bench, 'app', None) is not None
    want_cal = 0 if app else 1
    if bench.engine_calls != 1 or bench.cal_calls != want_cal:
        viol.append('engine runs %d, calibrations %d (expected 1 / %d)' % (
            bench.engine_calls, bench.cal_calls, want_cal))
    if app:
        want_duty = 480 if R == 10 else 960   # RF_DAC_DEFAULT = 15/128 full scale
        if bench.start_duty != want_duty:
            viol.append('NFC-V starting DAC duty %s, expected %d' % (bench.start_duty, want_duty))
        summ.append('NFC-V starting DAC duty %s, ENV calibrations %d' % (bench.start_duty, bench.cal_calls))
    if bench.fw_card_raw is None or orc_card is None:
        viol.append('firmware card at the engine entry not captured')
    else:
        lay = bench.elf.struct('iso15693_card_t')
        o = lay[1] if lay else dict(uid=0, nblocks=11, bsize=12)
        raw, mem = bench.fw_card_raw
        got = dict(uid=list(raw[o['uid']:o['uid'] + 8]), nblocks=raw[o['nblocks']], bsize=raw[o['bsize']], mem=mem)
        if got != orc_card:
            viol.append('firmware card at the engine entry %s != oracle %s (demo UID rule changed?)' % (
                got, orc_card))
    errs = []
    for s in bench.env_starts:
        if s['e16'] is None or None in s['ctr']:
            viol.append('env start at clk %d: e16 or the time base not captured' % s['t_en'])
            continue
        errs.append([((s['e16'] - c + 0x8000) & 0xFFFF) - 0x8000 for c in s['ctr']])
    if errs:
        lo = [min(e[a] for e in errs) for a in range(len(errs[0]))]
        hi = [max(e[a] for e in errs) for a in range(len(errs[0]))]
        if min(lo) < -4 or max(hi) > 4:
            viol.append('e16 error %d..%d ticks outside the contract +-4' % (min(lo), max(hi)))
        summ.append('env starts %d: e16 - counter at tick 0 = %s ticks for a tick-0 lag of %s clk '
                    '(the model runs a = %d)' % (len(errs), ', '.join(
                        '%+d..%+d' % (l, h) if l != h else '%+d' % l for l, h in zip(lo, hi)),
                        '/'.join(str(a) for a in range(1, len(lo) + 1)), len(lo)))
    us = bench.clk_per_us
    guard = int(IRQ_GUARD_15693_US * us)
    spans = []
    for rec in bench.frames:
        if rec['first_fall'] is None:
            continue
        spans.append((rec['first_fall'], max([rec['t_end']] + [x['dis'] for x in rec['tx']])))
    st_list = bench.irq_stretches()
    worst = None
    for a, b in st_list:
        cov = sum(min(b, s1) - max(a, s0) for s0, s1 in spans if s0 < b and s1 > a)
        ex = (b - a) - cov
        if worst is None or ex > worst[0]:
            worst = (ex, a, b, cov)
        if ex > guard:
            viol.append('IRQs masked %.1f us at %.3f ms: %.1f us beyond the frames + answers it overlaps '
                        '(guard %.0f us)' % ((b - a) / us, (a - bench.engine_t0) / us / 1000, ex / us,
                                              IRQ_GUARD_15693_US))
        if (b - a) / us > I15_IRQ_MAX_US:
            viol.append('IRQs masked %.1f us at %.3f ms > %.0f us (§2.5)' % ((b - a) / us, (a - bench.engine_t0)
                                                                           / us / 1000, I15_IRQ_MAX_US))
    longest = max((b - a for a, b in st_list), default=0)
    summ.append('%d IRQ-masked stretches, longest %.1f us (limit %.0f); worst excess over the frames + answers '
                'it overlaps %.2f us (guard %.0f us)' % (len(st_list), longest / us, I15_IRQ_MAX_US,
                                                         (worst[0] / us) if worst else 0.0, IRQ_GUARD_15693_US))
    parts = []
    for name, v in bench.calls.items():
        if not v:
            parts.append('%s -' % name)
            viol.append('%s never called (not measured)' % name)
            continue
        parts.append('%s max %d mean %.0f (n %d)' % (name, max(v), sum(v) / len(v), len(v)))
        if R == 10 and max(v) > I15_DEC_BUDGET_CLK:
            viol.append('%s takes up to %d clk per call > %d (§6.3 budget at 10·fc)' % (
                name, max(v), I15_DEC_BUDGET_CLK))
    summ.append('clk per call (entry -> return): ' + '; '.join(parts) + '  [budget %d at 10·fc]' % I15_DEC_BUDGET_CLK)
    for nw, tot, p in enc:
        summ.append('%d-byte answer encode: %d clk = prepare %d + crc_ok %d + crc_append %d + vicc_chips %d '
                    '(budget %d clk, EOF rise -> SM2 enable)' % (
                        nw, tot, p['iso15693_vicc_prepare'], p['iso14b_crc_ok'], p['iso14b_crc_append'],
                        p['iso15693_vicc_chips'], C['budget_clk']))
    if cpu:
        for what, sel in (('request', lambda x: not x[0] and not x[1]), ('lone EOF', lambda x: x[0]),
                          ('162 B', lambda x: x[1])):
            v = [c for x in cpu if sel(x) for c in [x[2]]]
            if v:
                summ.append('CPU: EOF rise -> rf_tag_tx_chip16_at entry, %s answers max %d clk = %.1f us '
                            '(budget %d clk: slack >= %d clk)' % (what, max(v), max(v) / us, C['budget_clk'],
                                                                 C['budget_clk'] - max(v)))
    for lowr in (False, True):
        v = [d for l, d in t1s if l == lowr]
        if v:
            summ.append('t1 (%s rate): %.2f .. %.2f /fc after the EOF rise on the air (window [%d, %d])' % (
                'low' if lowr else 'high', min(v), max(v), C['t1_min'], C['t1_max']))
    if sched:
        summ.append('schedule: first chip - (env EOF rise + %d ticks) = %+.1f .. %+.1f ticks (window %+d .. %+.1f)'
                    % (t1t, min(sched), max(sched), -I15_SCHED_TICKS, I15_SCHED_TICKS + I15_SCHED_HAL_CLK / tick))
    summ.append('env meter: %d words, FIFO max %d of %d, longest word wait (visible -> popped) %.2f us '
                '(%.0f ticks); %d env starts' % (env.pushed, env.max_level, env.DEPTH, env.max_lat / us,
                                                 env.max_lat / tick, n_env))
    return rows, viol, summ


def print_15693_table(rows):
    print(' %-3s %-26s %-6s %-4s %4s %4s %9s %7s %8s %8s  %-24s %s' % (
        '#', 'frame', 'kind', 'rate', 'cod', 'len', 't1/fc', 'sched', 'prep_us', 'txat_us', 'answer', 'result'))
    for r in rows:
        print(' %-3d %-26s %-6s %-4s %4s %4d %9s %7s %8s %8s  %-24s %s' % (
            r['i'], r['name'][:26], r['kind'], 'low' if r['low'] else 'high', r['coding'], r['nbytes'],
            fmt(r['d'], '%.2f'), fmt(r['sched'], '%+.1f'), fmt(r['proc'], '%.1f'), fmt(r['txat'], '%.1f'),
            r['info'][:24], 'ok' if not r['res'] else 'FAIL: ' + '; '.join(r['res'])))


def run_15693_case(args, elf, R, C, shape, fid, board):
    from m0sim import Iso15693Bench, Iso15693CardOracle
    app = getattr(args, 'app', False)
    card = m0sim_mod().app_generic15693(list(fid)) if app else None
    oracle = Iso15693CardOracle(elf, fid, card=card)
    card0 = oracle.card_info()
    ctx = dict(oracle=oracle, c=C, fid=list(fid))
    bench = Iso15693Bench(elf, R, board=board, fid=list(fid), shape=shape, chip_cycles=C['chip_cycles'],
                          chip_lead=C['chip_lead'], env_prog=C['env_prog'], t2_nfc=C['t2'], t3_nfc=C['t3'])
    if app:
        bench.app = app_spec(args, elf, 'iso15693', m0sim_mod().app_image_15693(card))
        card_raw0 = oracle.card_bytes()
    stats = bench.run(iso15693_script(ctx))
    rows, viol, summ = iso15693_evaluate(bench, stats, C, R, card0)
    viol += getattr(bench, 'init_violations', [])
    if app:
        viol += app_violations(bench, stats)
        viol += i15_app_card_check(bench, oracle, card_raw0)
    return bench, rows, viol, stats, summ


def env_meter_crosscheck(trials=24, seed=144432, verbose=False):
    """m0sim.EnvMeter (the analytic rf_rx_env event model the 14B bench runs)
    against tests/host/pio_sim.py executing the program's REAL instruction
    words (src/pio/rf_rx_env.pio assembled by tools/pioasm_lite.py), at the
    tag dividers 5 and 2: random tag-RX traces (field high, PCD lows of 1..11
    etu, dips and highs of 1..120 ticks around G_eff, edges at any clk
    phase), random enable phase; every pushed word and its push tick must be
    identical. -> (ok, info) or (None, skip reason)."""
    import random
    import subprocess
    import tempfile
    fw = os.path.normpath(os.path.join(HERE, '..', '..'))
    host = os.path.join(fw, 'tests', 'host')
    asm = os.path.join(fw, 'tools', 'pioasm_lite.py')
    src = os.path.join(fw, 'src', 'pio', 'rf_rx_env.pio')
    if not all(os.path.isfile(p) for p in (os.path.join(host, 'pio_sim.py'), asm, src)):
        return None, 'tests/host/pio_sim.py, tools/pioasm_lite.py or rf_rx_env.pio not found'
    sys.path.insert(0, host)
    try:
        import pio_sim
    finally:
        sys.path.remove(host)
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'rf_rx_env.h')
        subprocess.check_call([sys.executable, asm, '-o', 'c-sdk', '-v', '0', src, out])
        prog = pio_sim.load_header(out)['rf_rx_env']
    import m0sim
    rng = random.Random(seed)
    n_words = 0
    for div in (5, 2):
        for trial in range(trials):
            g = rng.choice([17, 17, 17, 3, 8])
            geff = 12 + 4 * g
            pin = m0sim.Pin()
            t = rng.randrange(40 * div)
            toggles = []
            end = t + rng.randint(20000, 60000) * div // 5
            while t < end:
                t += rng.choice([rng.randint(1, 3 * geff), rng.randint(geff - 12, geff + 12),
                                 rng.randint(1, 30)]) * div + rng.randrange(div)
                w = rng.choice([rng.randint(1, 30), rng.randint(geff - 12, geff + 12),
                                rng.randint(640, 7040)]) * div + rng.randrange(div)
                pin.add_pause(t, t + w)
                toggles += [t + m0sim.Pin.SYNC, t + w + m0sim.Pin.SYNC]
                t += w
            t_en = rng.randrange(200 * div)
            a = rng.randint(1, div)
            ticks = (end + 3 * geff * div - t_en) // div
            m = m0sim.EnvMeter(pin)
            m.enable(t_en, div, g, a)
            m._advance(t_en + a + ticks * div)
            mine = [(w, (vis - m.t0) // div - 1) for vis, w, _, _ in m.log]
            sm = pio_sim.PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=div,
                               in_shift_right=True, push_thresh=32)
            sm.restart()
            sm.x, sm.osr = m0sim.ENV_X0, g
            sm.exec_untimed(0x0000 | prog['offsets']['idle'])
            sm.tick = 0
            wave = pio_sim.Wave(1, toggles)
            t0 = t_en + a
            for n in range(ticks):
                sm.step(wave, t0 + n * div)
                sm.rx.clear()
            ref = [(w, tk) for (w, tk, _, _) in sm.pushed]
            # the model only commits words visible by the end: compare the common prefix
            # and require the model to have every word pushed before its horizon
            ref = [x for x in ref if t0 + (x[1] + 1) * div <= t_en + a + ticks * div]
            if mine != ref:
                k = next((i for i, (x, y) in enumerate(zip(mine, ref)) if x != y), min(len(mine), len(ref)))
                return False, ('div %d trial %d (g %d, a %d): word %d differs: model %s, pio_sim %s '
                               '(%d vs %d words)' % (div, trial, g, a, k, mine[k:k + 2], ref[k:k + 2],
                                                     len(mine), len(ref)))
            n_words += len(mine)
    return True, '%d traces x 2 dividers, %d words identical (word and push tick)' % (trials, n_words)


def selftest():
    import m0sim
    fails = m0sim.selftest()
    checks = []
    # Hooks run before IRQ injection. Only ticks taken in [return, entry)
    # count, regardless of when they were due. Never bill a measured tick twice.
    tick = m0sim.gap_with_tick
    checks.append(('chunk gap tick phase and boundary accounting',
                   tick(100, 200, [], 23) == 123 and tick(100, 200, [(90, 100)], 23) == 100 and
                   tick(100, 200, [(95, 99), (190, 200)], 23) == 123 and
                   tick(100, 200, [(110, 111), (149, 150)], 23) == 100))
    # crypto1 / PRNG: public mfkey64 trace + donor KATs (tests/host/test_crypto1.c)
    checks.append(('prng suc64/96', prng_successor(0x50829cd6, 64) == 0x73ba72d6 and
                   prng_successor(0x50829cd6, 96) == 0x93c7b940))
    for key, feed, enc, a, b in ((0xFFFFFFFFFFFF, 0, False, 0xFF3FE936, 0xDBD948EB),
                                 (0xA0A1A2A3A4A5, 0, False, 0x70FDEA9D, 0xF5D18F5C),
                                 (0x123456789ABC, 0xDEADBEEF, True, 0x62A62A12, 0x483229FC)):
        s = Crypto1(key)
        checks.append(('crypto1 KAT key %012x' % key, s.word(feed, enc) == a and s.word(0) == b))
    uid, nt, nr_enc, ar_enc, at_enc = 0x9c599b32, 0x82a4166c, 0xa1e458ce, 0x6eea41e0, 0x5cadf439
    s = Crypto1(0xFFFFFFFFFFFF)
    s.word(uid ^ nt)
    ks1 = s.word(nr_enc, True)                     # tag side: decrypt {nr} while feeding
    ok = (ar_enc ^ s.word(0)) == prng_successor(nt, 64) and (at_enc ^ s.word(0)) == prng_successor(nt, 96)
    r = Crypto1(0xFFFFFFFFFFFF)
    r.word(uid ^ nt)
    nr = nr_enc ^ ks1
    ok = ok and (nr ^ r.word(nr)) == nr_enc
    checks.append(('mfkey64 public trace', ok))
    checks.append(('CRC_A HLTA 50 00 -> 57 cd', crc_a([0x50, 0x00]) == [0x57, 0xCD]))
    checks.append(('CRC_A READ 30 00 -> 02 a8', crc_a([0x30, 0x00]) == [0x02, 0xA8]))
    from m0sim import miller_pauses, decode_halves
    p, last = miller_pauses(short_frame(0x26))
    checks.append(('Miller REQA pauses', p == [0, 128, 320, 448, 640, 832, 1024] and not last))
    # SOF (1 0) = pair 0b01, '1' = 0b01, '0' = 0b10, EOF = 0b00 (bit 0 = first half)
    checks.append(('Manchester decode', decode_halves([0b01 | 0b01 << 2 | 0b10 << 4 | 0b01 << 6]) ==
                   ([1, 0, 1], None)))
    # FeliCa: CRC check value, reader TX levels, reference answer decoder
    from m0sim import felica_crc, felica_pcd_levels, felica_dips, felica_picc_decode, felica_body
    checks.append(('FeliCa CRC "123456789" -> 31c3', felica_crc(b'123456789') == 0x31C3))
    lv, n = felica_pcd_levels([0xB2], preamble_bytes=1)
    checks.append(('FeliCa reader Manchester 00 B2 + H', n == 32 and lv[:2] == [0, 1] and
                   lv[16:32] == [1, 0, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1] and lv[32] == 1 and
                   felica_dips(lv[14:20]) == [(0, 1), (3, 5)]))
    body = felica_body([6, 0x00, 0xFF, 0xFF, 0x00, 0x00])
    hv = []
    for b in [0] * 6 + body:
        for k in range(7, -1, -1):
            hv += [0, 1] if (b >> k) & 1 else [1, 0]
    d = felica_picc_decode(hv + [0, 0])
    checks.append(('FeliCa answer decoder', d['pkt'] == [6, 0, 0xFF, 0xFF, 0, 0] and d['crc_ok'] and
                   d['zeros'] == 48 and d['tail_ok'] and
                   felica_picc_decode(hv + [1, 0])['tail_ok'] is False))
    # ISO 14443B: CRC_B vectors (contract §3), PCD frame lows, the reference
    # BPSK decoder on chips built here from the §2.2 / §7.1 rules, and the
    # env meter model against pio_sim on the real program words
    from m0sim import crc_b, iso14b_pcd_lows, iso14b_picc_decode
    checks.append(('CRC_B 123456789 / REQB / HLTB / 00 36 00 00 08',
                   crc_b(b'123456789') == [0x6E, 0x90] and crc_b([5, 0, 0]) == [0x71, 0xFF] and
                   crc_b([0x50, 0x12, 0x34, 0x56, 0x78]) == [0xE5, 0xDD] and
                   crc_b(CHINA2_UID_CMD) == [0x57, 0x44]))
    lows, tot = iso14b_pcd_lows([0x05], 1280, 256, 0, 1280)
    # SOF 0..1280 low, high to 1536, start bit 1536..1664 low, bits 1 0 1 0 0 0 0 0, stop, EOF
    checks.append(('14B PCD lows (SOF, 05, EOF)', lows == [(0, 1280), (1536, 1664), (1792, 1920),
                                                         (2048, 2688), (2816, 4096)] and tot == 4096))

    def chips_ref(wire, tr1=192, sof0=168, sof1=40, egt=0, eof=168, tail=2):
        lv = [1] * (tr1 // 2) + [0] * (sof0 // 2) + [1] * (sof1 // 2)
        for b in wire:
            for x in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
                lv += [x] * 8
            lv += [1] * (egt // 2)
        lv += [0] * (eof // 2)
        out = []
        for x in lv:
            out += [1, 0] if x else [0, 1]
        return out + [0] * tail
    w = CHINA2_ATQB + crc_b(CHINA2_ATQB)
    d = iso14b_picc_decode(chips_ref(w) + [0] * 9)
    d2 = iso14b_picc_decode(chips_ref([0x00, 0x78, 0xF0], egt=4))
    bad = chips_ref(w)
    bad[192 + 168 + 40 + 16 * 9 + 2], bad[192 + 168 + 40 + 16 * 9 + 3] = 0, 1   # stop bit: one period reversed
    checks.append(('14B reference BPSK decoder', d['err'] is None and d['bytes'] == w and d['crc_ok'] and
                   (d['tr1'], d['sof0'], d['sof1'], d['eof'], d['tail']) == (192, 168, 40, 168, 11) and
                   d['egt'] == [0] * 14 and d['tail_ok'] and not d['off_grid'] and
                   d2['err'] is None and d2['egt'] == [4, 4, 4] and d2['off_grid'] == 3 and
                   iso14b_picc_decode(bad)['err'] is not None and
                   iso14b_picc_decode([0] + chips_ref(w))['err'] is not None))
    # ISO 15693 (m2c-iso15693 S5): CRC, VCD pause positions (1-of-4 E1 = pairs
    # 1 0 2 3 -> 384 / 128 / 640 / 896 in their symbols; 1-of-256), and the
    # reference VICC decoder on chips built here from the §2.2 / §7.1 rules
    from m0sim import iso15693_vcd_falls, iso15693_vicc_decode
    checks.append(('15693 CRC inventory 26 01 00 -> f6 0a', crc_b([0x26, 0x01, 0x00]) == [0xF6, 0x0A]))
    checks.append(('15693 VCD falls 1-of-4 E1 / 1-of-256 01',
                   iso15693_vcd_falls([0xE1], 4) == [0, 640, 1408, 2176, 3712, 4992, 5376] and
                   iso15693_vcd_falls([0x01], 256) == [0, 896, 1408, 66816]))

    def vicc_ref(wire, m=1, tail=2):
        P, N = [1, 0], [0, 0]                      # one fs pulse period / unmodulated period
        out = N * (24 * m) + P * (24 * m) + N * (8 * m) + P * (8 * m)
        for b in wire:
            for k in range(8):
                out += (N * (8 * m) + P * (8 * m)) if (b >> k) & 1 else (P * (8 * m) + N * (8 * m))
        return out + P * (8 * m) + N * (8 * m) + P * (24 * m) + [0] * tail
    w = [0x00, 0x00, 0xFF, 0x34, 0x12, 0x00, 0x01, 0x04, 0xE0, 0x00]
    w += crc_b(w)
    hi, lo = vicc_ref(w), vicc_ref(w, m=4)
    dh, dl = iso15693_vicc_decode(hi), iso15693_vicc_decode(lo, low=True)
    bad = list(hi)
    bad[176], bad[177] = 0, 1                      # byte 0 bit 1 (a 0): its unmodulated half gets (0, 1)
    checks.append(('15693 reference VICC decoder (high / low rate, bad period, early first pulse)',
                   len(hi) == 128 + 256 * len(w) + 80 + 2 and len(lo) == 512 + 1024 * len(w) + 320 + 2 and
                   dh['err'] is None and dh['bytes'] == w and dh['crc_ok'] and dh['prefix'] == 48 and
                   dh['nmod'] == len(hi) - 2 and dh['tail'] == 2 and dh['tail_ok'] and
                   dl['err'] is None and dl['bytes'] == w and dl['crc_ok'] and dl['prefix'] == 192 and
                   iso15693_vicc_decode(bad)['err'] is not None and
                   iso15693_vicc_decode([1, 0] + hi)['err'] is not None and
                   iso15693_vicc_decode(hi + [1])['tail_ok'] is False))
    ok, info = env_meter_crosscheck()
    if ok is None:
        print('SKIP  14B env meter model vs pio_sim (%s)' % info)
    else:
        checks.append(('14B env meter model vs pio_sim: ' + info, ok))
    for name, ok in checks:
        print('%s  %s' % ('PASS' if ok else 'FAIL', name))
        fails += 0 if ok else 1
    print('check_budget selftest: %s' % ('PASS' if not fails else 'FAIL (%d)' % fails))
    return 1 if fails else 0


APP_GAP_MAX_US = 200.0    # m3-design.md §2.3: run -> return -> mailbox check -> run <= 200 us (ratio 10)


def bus_report(bench):
    """M3-S7a: print the core1 bus model's counters of one case and require the model to have acted
    (a model that never touched the session proves nothing: negative control built into every case)."""
    core = bench.core
    bm = core.bus
    if bm is None:
        return []
    st = core.bus_stats
    print(' %s: xip misses %d (%d clk, of which %d core1 wait / contention), core1 refills %d evicting %d '
          'core0 lines, APB accesses %d (+%d clk core1 wait)' % (
              bm.describe(), st['xip_miss'], core.xip_miss_clk, st['xip_contention_clk'], st['c1_refills'],
              st['c1_evictions'], st['apb_access'], st['apb_wait_clk']))
    v = []
    if bm.xip != 'cold' or bm.xip_contention:
        if not st['xip_miss']:
            v.append('bus model: no core0 XIP miss in the case (the XIP model never acted)')
        elif bm.xip_contention and not st['xip_contention_clk']:
            v.append('bus model: XIP contention configured but never charged')
    if bm.xip.startswith('core1') and (not st['c1_refills'] or not st['c1_evictions']):
        v.append('bus model: --xip core1 issued %d core1 refills, %d evictions (inactive)' % (
            st['c1_refills'], st['c1_evictions']))
    if bm.apb_wait and not st['apb_wait_clk']:
        v.append('bus model: APB +%d configured but no core0 APB access was delayed' % bm.apb_wait)
    return v


def _app_setup(args):
    """(m0sim, elf, R, boards, 15693 consts) for the app suite's model-only parts."""
    m = m0sim_mod()
    elf = m.Elf(args.elf)
    R = args.ratio or elf.detect_ratio()
    if R is None:
        raise SetupError('cannot detect the clock ratio from %s; pass --ratio' % args.elf)
    boards = elf.test_boards(args.board)
    return m, elf, R, boards, iso15693_consts(args.src, args.elf, R)


def app_switch_matrix(args):
    """Every ordered personality pair back to back (m0sim.app_switch_matrix), per board."""
    try:
        m, elf, R, boards, C = _app_setup(args)
        images = {v: app_default_image(elf, v) for v in m.APP_VARIANTS}
    except (SetupError, OSError, ValueError) as ex:
        print('check_budget: ERROR %s' % ex)
        return 2
    fail = 0
    for board in boards:
        print('=== %s  app switch matrix  r%d  board %s: start A, %d us idle chunk, start B, idle chunk' % (
            args.elf, R, board, 1000))
        try:
            rows, glob, b = m.app_switch_matrix(elf, R, board, C, images)
        except m.SimError as ex:
            print('check_budget: ERROR simulation (board %s): %s' % (board, ex))
            return 2
        for a, bb, prob in rows:
            print(' %-8s -> %-8s %s' % (a, bb, 'ok' if not prob else 'FAIL: ' + '; '.join(prob)))
            fail += 1 if prob else 0
        starts = {}
        for r in b.app_log:
            starts.setdefault(r['variant'], []).append(r['clk'])
        print(' rf_pers_start clk (min..max): %s' % ', '.join(
            '%s %d..%d' % (v, min(c), max(c)) for v, c in starts.items()))
        for g in glob:
            print(' VIOLATION %s' % g)
        fail += len(glob)
    print('check_budget: %s r%d app switch matrix [%s] %s (%d ordered pairs x %d board(s))' % (
        'FAIL' if fail else 'PASS', R, ','.join(boards), args.elf, 20, len(boards)))
    return 1 if fail else 0


def app_chunk_gap(args):
    """The dispatcher's chunk gap per personality (m0sim.app_chunk_gap), per board; <= APP_GAP_MAX_US."""
    try:
        m, elf, R, boards, C = _app_setup(args)
        chunk_us = read_define(os.path.join(args.src, 'src', 'app', 'rf_app_cfg.h'), 'RF_APP_TAG_CHUNK_US')
        images = {v: app_default_image(elf, v) for v in m.APP_VARIANTS}
    except (SetupError, OSError, ValueError) as ex:
        print('check_budget: ERROR %s' % ex)
        return 2
    isr_us = APP_ISR_US if args.isr_us is None else args.isr_us
    fail = 0
    # Six chunks cover the idle resets on the fixed schedule. Exercise the
    # dithered A/V windows long enough to include the reset and both DAC changes.
    readings = (0, 2000) if 'rf_rssi_init' in elf.func else (0,)
    if args.rssi is not None:
        readings = (args.rssi,)
    for board in boards:
        for v, rssi in itertools.product(m.APP_VARIANTS, readings):
            chunks = 12 if v in ('ntag', 'mf1', 'iso15693') else 6
            try:
                g = m.app_chunk_gap(elf, R, board, C, v, images[v], chunk_us, chunks=chunks,
                                    isr_us=isr_us, rssi=rssi)
            except m.SimError as ex:
                print('check_budget: ERROR simulation (%s, board %s): %s' % (v, board, ex))
                return 2
            cpu = g['clk_per_us']
            gaps = g['gaps']
            worst = max(gaps) if gaps else None
            guarded = max(g['guarded']) if gaps else None
            rk = sorted(k for k in g['resets'] if 0 < k <= len(gaps))
            reset_gaps = [gaps[k - 1] for k in rk]
            prob = list(g['problems'])
            if worst is None:
                prob.append('no gap measured')
            elif guarded > APP_GAP_MAX_US * cpu:
                prob.append('chunk gap with timer allowance %d clk = %.1f us > %g us' %
                            (guarded, guarded / cpu, APP_GAP_MAX_US))
            if not rk:
                prob.append('no §2.3 idle reset in %d measured gaps' % len(gaps))
            # A silent receiver with a field should try HIGH and return to LOW.
            # Otherwise a cheap path can pass without timing a single DAC switch.
            # Explicit --rssi is also used with custom dwell/threshold settings.
            steps = g['gap_duties']
            if args.rssi is None and rssi >= m.APP_RSSI_FIELD and steps is not None:
                scale = 2 if R == 25 else 1
                high = (880 if v == 'iso15693' else 950) * scale
                low = 480 * scale
                if high not in steps or low not in steps[steps.index(high) + 1:]:
                    prob.append('expected duty %d then %d in measured gaps, got %s' % (high, low, steps))
            prob += bus_report(g['bench'])
            duty = '; initial silent DAC duty %d' % g['silent_duty'] if g['silent_duty'] is not None else ''
            if g.get('adc_reads') is not None:
                sw = None if g['duty_writes'] is None else [d for k, d in g['duty_writes'] if k > 0]
                duty += '; RSSI %d: %d ADC reads, DAC writes after the start %s' % (
                    rssi, g['adc_reads'], 'not traced' if sw is None else '/'.join(str(d) for d in sw) or 'none')
            print('%s r%d gap %-8s %s: %d chunks of %d..%d us (timer-jumped), gaps %s clk, worst %s clk = %s us, '
                  'with timer allowance %s us '
                  '(<= %g us), idle reset in chunk(s) %s (gap %s clk), timer ISR %s%s%s' % (
                      'FAIL' if prob else 'PASS', R, v, board, len(g['log']),
                      min(g['durations'], default=0), max(g['durations'], default=0),
                      '/'.join(str(x) for x in gaps), worst, '%.1f' % (worst / cpu) if worst else '-',
                      '%.1f' % (guarded / cpu) if guarded else '-', APP_GAP_MAX_US,
                      rk, '/'.join(str(x) for x in reset_gaps) or '-',
                      ('%d clk x %d' % (g['isr']['cost'], g['isr']['taken'])) if g['isr'] else 'off',
                      duty,
                      ('; ' + '; '.join(prob)) if prob else ''))
            fail += 1 if prob else 0
    print('check_budget: %s r%d app chunk gap [%s] %s' % ('FAIL' if fail else 'PASS', R, ','.join(boards),
                                                          args.elf))
    return 1 if fail else 0


def app_carrier(args):
    """The image's carrier (docs/c2-fix-contract.md §3 C3: the rf_carrier_id flash byte, m0sim.carrier_check)
    and its consistency with the LED program, the info text and the LED frame; --carrier pins the
    expected one. The stepped C2 tag policy's silent-duty check in the chunk gap follows it."""
    m = m0sim_mod()
    try:
        facts, prob = m.carrier_check(m.Elf(args.elf), warn=lambda msg: print('check_budget: %s' % msg))
    except (m.SimError, OSError) as ex:
        print('check_budget: ERROR carrier: %s' % ex)
        return 2
    if args.carrier is not None and facts['carrier'] != args.carrier:
        prob.append('built for carrier %s, expected %s' % (facts['carrier'], args.carrier))
    print('%s carrier %s (rf_carrier_id %s): %d LEDs, LED program %s, info carrier=%s, LED frame %s bytes, '
          'stepped C2 tag policy %s%s' % (
              'FAIL' if prob else 'PASS', facts['carrier'], facts['id'], facts['leds'], facts['led_program'],
              facts['info'], facts['frame_bytes'], 'yes' if facts['tag_stepped'] else 'no',
              ('; ' + '; '.join(prob)) if prob else ''))
    print('check_budget: %s app carrier %s' % ('FAIL' if prob else 'PASS', args.elf))
    return 1 if prob else 0


def app_suite(argv, args):
    """An RF2040_APP ELF without --variant: every personality's timing bench (rf_pers_start +
    rf_pers_run, the demo benches' scripts and assertions, the timer ISR injected), the switch bench
    (each variant after a start of APP_SWITCH_RING[variant], first shape / id), the switch matrix and
    the chunk gap and the carrier check (app_carrier). Exit: the worst of the parts (2 > 1 > 0)."""
    m = m0sim_mod()
    parts = []
    want = args.app_only
    if want in (None, 'benches'):
        parts += [(v, ['--variant', v]) for v in m.APP_VARIANTS]
    if want in (None, 'switch'):
        parts += [('%s<-%s' % (v, APP_SWITCH_RING[v]), ['--variant', v, '--switch-from', APP_SWITCH_RING[v],
                                                         '--first-only']) for v in m.APP_VARIANTS]
    if want in (None, 'matrix'):
        parts.append(('matrix', None))
    if want in (None, 'gap'):
        parts.append(('gap', None))
    if want in (None, 'carrier'):
        parts.append(('carrier', None))
    res = []
    for name, extra in parts:
        print('check_budget: app suite part %s' % name)
        sys.stdout.flush()
        if extra is not None:
            rc = main(list(argv) + extra)
        elif name == 'matrix':
            rc = app_switch_matrix(args)
        elif name == 'carrier':
            rc = app_carrier(args)
        else:
            rc = app_chunk_gap(args)
        res.append((name, rc))
        print()
    worst = 2 if any(rc not in (0, 1) for _, rc in res) else (1 if any(rc == 1 for _, rc in res) else 0)
    print('check_budget: app suite %s %s: %s' % ('PASS' if worst == 0 else 'FAIL', args.elf,
                                                 ', '.join('%s %s' % (n, {0: 'PASS', 1: 'FAIL'}.get(rc, 'ERROR'))
                                                           for n, rc in res)))
    return worst


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('elf', nargs='?')
    ap.add_argument('--ratio', type=int, choices=(25, 10),
                    help='clk_sys per 1/fc (default: detected from the ELF)')
    ap.add_argument('--variant', choices=('ntag', 'mf1', 'felica', 'iso14b', 'iso15693'),
                    help='default: detected from the ELF')
    ap.add_argument('--t1', default=','.join('%g' % x for x in DEFAULT_T1),
                    help='reader pause widths in 1/fc, comma list (ISO 28..40.5)')
    ap.add_argument('--id', default=None,
                    help='demo tag ids (hex), comma list: 6 bytes (UID per demo14a.c; default %s) or, '
                         'felica, 8 bytes (IDm source per demo_felica.c; default %s) or, iso14b, 8 bytes '
                         '(CHINA_II UID per demo_14b.c; default %s) or, iso15693, 8 bytes (flash-ID source of '
                         'the generic card per demo_15693.c; default %s)' % (
                             ','.join(DEFAULT_IDS), ','.join(DEFAULT_FELICA_IDS), ','.join(DEFAULT_14B_IDS),
                             ','.join(DEFAULT_15693_IDS)))
    ap.add_argument('--edges', default=','.join(DEFAULT_EDGES),
                    help='felica: tag ENV comparator edge delays fall/rise[/jitter] in 1/fc, comma list '
                         '(default %(default)s)')
    ap.add_argument('--pcd', default=','.join(DEFAULT_14B_PCD),
                    help='iso14b: PCD frame shapes sof0/sof1/egt/eof (etu)[/fall/rise/jitter of the tag ENV '
                         'comparator, 1/fc], comma list (default %(default)s)')
    ap.add_argument('--vcd', default=','.join(DEFAULT_15693_VCD),
                    help='iso15693: VCD air shapes pause/fall/rise/jitter[/ripple] (1/fc; ripple 1 = 10 %% ASK '
                         'comparator chatter), comma list (default %(default)s)')
    ap.add_argument('--board', choices=('pico', 'zero', 'both'), default='both',
                    help='board map to simulate (tag-RX pin, GP2/GP7 level); default both. A '
                         'pre-board single-map ELF runs as pico only')
    ap.add_argument('--key', type=lambda s: int(s, 16), default=0xFFFFFFFFFFFF,
                    help='MF1 key A (hex), default transport key')
    ap.add_argument('--src', default=os.path.normpath(os.path.join(HERE, '..', '..')),
                    help='firmware tree for the reader-side limits (default: this tool\'s tree)')
    ap.add_argument('--force-ratio', action='store_true',
                    help='run at --ratio even if the ELF was built for another one (what-if)')
    ap.add_argument('--gap-us', type=float, default=100.0, help='PICC answer end -> next PCD frame')
    ap.add_argument('--profile', action='store_true', help='per-frame CPU profile (slower)')
    ap.add_argument('--skip-non-tag', action='store_true',
                    help='exit 0 with SKIP for an ELF without the tag demo (reader builds)')
    ap.add_argument('-v', '--verbose', action='store_true')
    ap.add_argument('--selftest', action='store_true', help='instruction-timing + protocol self-test')
    # M3 app ELF (RF2040_APP, m3-design.md §12.3): the bench entry rf_pers_start + rf_pers_run
    ap.add_argument('--switch-from', choices=('ntag', 'mf1', 'felica', 'iso14b', 'iso15693'),
                    help='app: start this personality first, then the variant (switch bench)')
    ap.add_argument('--isr-us', type=float, default=None,
                    help='app: inject one TIMER_IRQ_3 entry every this many us while IRQs are enabled '
                         '(default %g; 0 = off); demo ELFs: off' % APP_ISR_US)
    ap.add_argument('--rssi', type=int, default=None,
                    help='app chunk gap: use just this 12-bit ADC reading (default: 0 and, on RSSI builds, '
                         '2000); >= 400 = a field (the deaf rule switches in silence)')
    ap.add_argument('--chunk-ms', type=float, default=None,
                    help='app: rf_pers_run chunk length (default: the whole session in one chunk)')
    ap.add_argument('--first-only', action='store_true',
                    help='only the first t1 / edges / pcd / vcd shape and the first id')
    ap.add_argument('--app-only', choices=('benches', 'switch', 'matrix', 'gap', 'carrier'), default=None,
                    help='app ELF without --variant: run only this part of the app suite')
    ap.add_argument('--carrier', choices=('B6', 'C2', 'C3', '1.0.0'), default=None,
                    help='app: the carrier the ELF must be built for (rf_carrier_id; default: any)')
    try:
        import m0sim
    except ImportError as ex:
        print('check_budget: SKIP (%s)' % ex)
        return 3
    m0sim.add_bus_args(ap)           # M3-S7a core1 bus models (m3-design.md §2.4, §15.15); default plain
    args = ap.parse_args(argv[1:])
    if args.rssi is not None and not 0 <= args.rssi <= 4095:
        ap.error('--rssi must be a 12-bit ADC reading (0..4095)')
    if not 0 <= args.gap_us <= 0xffffffff:
        ap.error('--gap-us must fit a nonnegative 32-bit duration in microseconds')
    if args.chunk_ms is not None and not 0.001 <= args.chunk_ms <= 0xffffffff / 1000:
        ap.error('--chunk-ms must fit a positive 32-bit duration in microseconds')
    if args.selftest:
        return selftest()
    try:
        m0sim.set_bus_model(m0sim.bus_from_args(args))
    except m0sim.SimError as ex:
        print('check_budget: ERROR %s' % ex)
        return 2
    if not m0sim.bus_model().plain():
        print('check_budget: %s' % m0sim.bus_model().describe())
    if not args.elf:
        ap.error('an ELF is required (or --selftest)')
    try:
        elf = m0sim.Elf(args.elf)
        app = m0sim.is_app_elf(elf)
        args.app = app
        if app and args.board == 'pico':
            elf.test_boards(args.board)   # reject a forced-Zero image before dispatching the suite
        # Matrix, gap and carrier run directly in app_suite, without
        # recursing through the per-personality checks below.
        det = elf.detect_ratio()
        if det is not None and args.ratio and det != args.ratio and not args.force_ratio:
            raise SetupError('ELF built for ratio %d, --ratio %d (use --force-ratio for a what-if run)'
                             % (det, args.ratio))
        if app and args.variant is None:
            return app_suite(argv, args)
        if not app and (args.switch_from or args.chunk_ms or args.isr_us):
            raise SetupError('--switch-from / --chunk-ms / --isr-us are for an RF2040_APP ELF')
        if args.isr_us is None:
            args.isr_us = APP_ISR_US if app else 0.0
        if args.skip_non_tag and not app and not all(n in elf.func for n in ('demo14a_tag_run', 'rf_tag_engine_run')) \
                and not all(n in elf.func for n in ('demo_felica_tag_run', 'felica_tag_engine_run')) \
                and not all(n in elf.func for n in ('demo_14b_tag_run', 'iso14b_tag_engine_run')) \
                and not all(n in elf.func for n in ('demo_15693_tag_run', 'iso15693_tag_engine_run')):
            print('check_budget: SKIP %s (no tag demo: RF2040_DEMO_TAG / _TAG_FELICA / _TAG_14B / _TAG_15693=OFF '
                  'build)' % args.elf)
            return 0
        R = args.ratio or det
        if R is None:
            raise SetupError('cannot detect the clock ratio from %s; pass --ratio' % args.elf)
        vdet = elf.detect_variant()
        variant = args.variant or vdet
        if variant is None:
            raise SetupError('cannot detect ntag/mf1 from %s; pass --variant' % args.elf)
        if app:
            print('check_budget: %s is an RF2040_APP build: bench entry rf_pers_start + rf_pers_run, variant %s'
                  '%s, timer ISR %s' % (args.elf, variant,
                                        ' after a switch from %s' % args.switch_from if args.switch_from else '',
                                        'every %g us' % args.isr_us if args.isr_us else 'off'))
        if vdet is not None and vdet != variant:
            raise SetupError('ELF is a %s build, --variant %s' % (vdet, variant))
        args.elf_ratio = det
        felica = variant == 'felica'
        b14 = variant == 'iso14b'
        v15 = variant == 'iso15693'
        if v15:
            if det is not None and det != R:
                raise SetupError('--force-ratio what-if runs are 14A only')
            C = iso15693_consts(args.src, args.elf, R)
            t1s = [parse_vcd15693(x) for x in args.vcd.split(',') if x]
            ids = [bytes.fromhex(x) for x in (args.id or ','.join(DEFAULT_15693_IDS)).split(',') if x]
            if any(len(x) != 8 for x in ids):
                raise SetupError('--id takes 8-byte hex flash-ID sources for the iso15693 variant')
        elif b14:
            if det is not None and det != R:
                raise SetupError('--force-ratio what-if runs are 14A only')
            C = iso14b_consts(args.src, args.elf)
            t1s = [parse_pcd14b(x) for x in args.pcd.split(',') if x]
            ids = [bytes.fromhex(x) for x in (args.id or ','.join(DEFAULT_14B_IDS)).split(',') if x]
            if any(len(x) != 8 for x in ids):
                raise SetupError('--id takes 8-byte hex UIDs for the iso14b variant')
        elif felica:
            if det is not None and det != R:
                raise SetupError('--force-ratio what-if runs are 14A only')
            C = felica_consts(args.src, args.elf)
            edges = [parse_edges(x) for x in args.edges.split(',') if x]
            ids = [bytes.fromhex(x) for x in (args.id or ','.join(DEFAULT_FELICA_IDS)).split(',') if x]
            if any(len(x) != 8 for x in ids):
                raise SetupError('--id takes 8-byte hex ids for the felica variant')
            t1s = edges
        else:
            lname, limit = read_limit(args.src, variant)
            args.probe_limits = read_probe_limits(args.src)
            t1s = [float(x) for x in args.t1.split(',') if x]
            ids = [bytes.fromhex(x) for x in (args.id or ','.join(DEFAULT_IDS)).split(',') if x]
            if any(len(x) != 6 for x in ids):
                raise SetupError('--id takes 6-byte hex ids')
        if args.first_only:
            t1s, ids = t1s[:1], ids[:1]
        boards = elf.test_boards(args.board)
        if not elf.has_board():
            if args.board == 'zero':
                raise SetupError('%s is a single-board (pre-board) build: no RP2040-Zero map' % args.elf)
            if args.board == 'both':
                print('check_budget: note: %s has no rf_board (pre-board build): pico only' % args.elf)
            boards = ['pico']
        binfo = {b: m0sim.board_pins(elf, b) for b in boards}
    except (SetupError, m0sim.SimError, OSError, ValueError) as ex:
        print('check_budget: ERROR %s' % ex)
        return 2

    total_fail = 0
    ncase = 0
    nfca_boards_checked = set()
    for board, t1, tid in [(b, t, i) for b in boards for t in t1s for i in ids]:
        bi = binfo[board]
        ncase += 1
        if v15:
            print('=== %s  iso15693  r%d (clk_sys %.1f MHz)  board %s (tag-RX GP%d, %s)  VCD %s  fid %s  '
                  'SM2 chip %d cycles lead %d (%s)' % (
                      os.path.basename(os.path.dirname(os.path.abspath(args.elf))) + '/' +
                      os.path.basename(args.elf), R, R * FC_MHZ, board, bi['tag_rx'], bi['source'],
                      t1['spec'], tid.hex(), C['chip_cycles'], C['chip_lead'], os.path.basename(C['tx_src'])))
            try:
                bench, rows, viol, stats, summ = run_15693_case(args, elf, R, C, t1, tid, board)
            except m0sim.SimError as ex:
                print('check_budget: ERROR simulation (board %s): %s' % (board, ex))
                return 2
            print_15693_table(rows)
            print(' stats %s' % ' '.join('%s=%d' % kv for kv in (stats or {}).items()))
            if app:
                for line in app_summary(bench):
                    print(' %s' % line)
            for line in summ:
                print(' %s' % line)
            print(' (t1/fc: first chip - VCD EOF pause end on the air, window [%d, %d]; sched: first chip - (env '
                  'START of the EOF rise + t1 - lag) in ticks; prep/txat: us from the EOF rise to '
                  'iso15693_vicc_prepare(_eof) / rf_tag_tx_chip16_at, negative = before it)' % (
                      C['t1_min'], C['t1_max']))
            viol = viol + bus_report(bench)
            tag = 'r%d iso15693 %s vcd=%s fid=%s' % (R, board, t1['spec'], tid.hex())
            if viol:
                total_fail += 1
                for v in viol:
                    print(' VIOLATION %s' % v)
                print('FAIL %s (%d violations)' % (tag, len(viol)))
            else:
                print('PASS %s (%d frames)' % (tag, len(rows)))
            continue
        if b14:
            print('=== %s  iso14b  r%d (clk_sys %.1f MHz)  board %s (tag-RX GP%d, %s)  PCD %s  uid %s  '
                  'SM2 chip %d lead %d (%s)' % (
                      os.path.basename(os.path.dirname(os.path.abspath(args.elf))) + '/' +
                      os.path.basename(args.elf), R, R * FC_MHZ, board, bi['tag_rx'], bi['source'],
                      t1['spec'], tid.hex(), C['chip_cycles'], C['chip_lead'], os.path.basename(C['tx_src'])))
            try:
                bench, rows, viol, stats, summ = run_14b_case(args, elf, R, C, t1, tid, board)
            except m0sim.SimError as ex:
                print('check_budget: ERROR simulation (board %s): %s' % (board, ex))
                return 2
            print_14b_table(rows)
            print(' stats %s' % ' '.join('%s=%d' % kv for kv in (stats or {}).items()))
            if app:
                for line in app_summary(bench):
                    print(' %s' % line)
            for line in summ:
                print(' %s' % line)
            print(' (tr0/fc: first chip - PCD EOF rise on ideal air, window [%d, %d] for ATQB, [%d, FWT] '
                  'otherwise; prep/txat: us from the EOF rise to iso14b_picc_prepare / rf_tag_tx_chip_at)' % (
                      C['tr0_min'], C['tr0_atqb'], C['tr0_min']))
            viol = viol + bus_report(bench)
            tag = 'r%d iso14b %s pcd=%s uid=%s' % (R, board, t1['spec'], tid.hex())
            if viol:
                total_fail += 1
                for v in viol:
                    print(' VIOLATION %s' % v)
                print('FAIL %s (%d violations)' % (tag, len(viol)))
            else:
                print('PASS %s (%d frames)' % (tag, len(rows)))
            continue
        if felica:
            print('=== %s  felica  r%d (clk_sys %.1f MHz)  board %s (tag-RX GP%d, %s)  edges %s/fc  idm src %s  '
                  'SM2 half %d lead %d (%s)' % (
                      os.path.basename(os.path.dirname(os.path.abspath(args.elf))) + '/' +
                      os.path.basename(args.elf), R, R * FC_MHZ, board, bi['tag_rx'], bi['source'],
                      '/'.join('%g' % x for x in t1), tid.hex(), C['tx_half'], C['tx_lead'],
                      os.path.basename(C['tx_src'])))
            try:
                bench, rows, viol, stats, irq = run_felica_case(args, elf, R, C, t1, tid, board)
            except m0sim.SimError as ex:
                print('check_budget: ERROR simulation (board %s): %s' % (board, ex))
                return 2
            print_felica_table(rows)
            print(' stats %s' % ' '.join('%s=%d' % kv for kv in (stats or {}).items()))
            if app:
                for line in app_summary(bench):
                    print(' %s' % line)
            print(' %s' % irq)
            pd = [(r.get('proc_clk'), i, r['frame'].name) for i, r in enumerate(bench.frames)
                  if r.get('proc_clk') is not None]
            if pd:      # M3-S7a: felica_tag_engine_process (flash hook) duration per frame, ISR time included
                w = max(pd)
                # M3-S8 (m3-design.md §15.21): the app runs the hook from SRAM (RF_APP_RAMFUNC); print where it is
                fa = elf.func.get('felica_tag_engine_process', 0) & ~1
                print(' felica_tag_engine_process (%s): longest call %.1f us (#%d %s); per frame us: %s' % (
                    'SRAM' if 0x20000000 <= fa < 0x20042000 else 'flash',
                    w[0] / bench.clk_per_us, w[1], w[2], ' '.join('#%d %.1f' % (i, n / bench.clk_per_us)
                                                                for n, i, _ in pd)))
            print(' (err/fc: Polling first load-on - (T_end + slot0 + slot * slot len + offset), window '
                  '[0, 64]; turn/fc: other answers, first load-on - T_end, window [%d, PMm limit]; '
                  'proc/txat: us from T_end to felica_tag_engine_process / rf_tag_tx_felica_at)' %
                  C['min_turn'])
            viol = viol + bus_report(bench)
            tag = 'r%d felica %s edges=%s idm=%s' % (R, board, '/'.join('%g' % x for x in t1), tid.hex())
            if viol:
                total_fail += 1
                for v in viol:
                    print(' VIOLATION %s' % v)
                print('FAIL %s (%d violations)' % (tag, len(viol)))
            else:
                print('PASS %s (%d frames)' % (tag, len(rows)))
            continue
        print('=== %s  %s  r%d (clk_sys %.1f MHz%s)  board %s (tag-RX GP%d, %s)  t1 %g/fc  id %s  '
              '%s %d/fc (n <= %d)' % (
                  os.path.basename(os.path.dirname(os.path.abspath(args.elf))) + '/' +
                  os.path.basename(args.elf), variant, R, R * FC_MHZ,
                  '' if det == R else ', ELF r%s what-if: tag-tick dividers R/5' % det,
                  board, bi['tag_rx'], bi['source'], t1, tid.hex(), lname, limit,
                  9 + limit // 128))
        try:
            check_startup = app and board not in nfca_boards_checked
            bench, rows, viol, stats = run_case(args, elf, R, variant, t1, tid, limit, args.verbose,
                                                board=board, check_startup=check_startup)
            if check_startup:
                nfca_boards_checked.add(board)
        except m0sim.SimError as ex:
            print('check_budget: ERROR simulation (board %s): %s' % (board, ex))
            return 2
        print_table(rows, R, args.verbose)
        if args.profile:
            for r, rec in zip(rows, bench.frames):
                prof = bench.profile_of(rec)
                if prof:
                    print('  #%d %s: %s' % (r['i'], r['name'], ', '.join('%s %d' % kv for kv in prof)))
        print(' stats %s' % ' '.join('%s=%d' % kv for kv in (stats or {}).items()))
        print(' %s' % bench.probe_summary)
        if app:
            for line in app_summary(bench):
                print(' %s' % line)
        print(' (err/fc: first modulation - ideal FDT, window [0, %+.3f]; slack/cpu: clk_sys from '
              'rf_tag_tx_at entry to the enable deadline / from the end of the last pause)' % TOL_FC)
        viol = viol + bus_report(bench)
        if viol:
            total_fail += 1
            for v in viol:
                print(' VIOLATION %s' % v)
            print('FAIL r%d %s %s t1=%g id=%s (%d violations)' % (R, variant, board, t1, tid.hex(),
                                                                  len(viol)))
        else:
            print('PASS r%d %s %s t1=%g id=%s (%d frames)' % (R, variant, board, t1, tid.hex(),
                                                              len(rows)))
    # Board-ID faults (docs/board-design.md §1): the firmware's own
    # rf_board_init() with the ID pads clean and with one joint open. A
    # forced build (src FORCED) ignores the pads: noted, not checked.
    id_cases = ((True, True, 0, 0, 'Pico (GP2/GP7 unconnected)'),
                (False, False, 1, 0, 'Zero (GP2/GP7 on GND)'),
                (True, False, 1, 1, 'Zero with an open GP2 joint'),
                (False, True, 1, 1, 'Zero with an open GP7 joint'))
    for g2, g7, want_id, want_src, what in id_cases:
        try:
            got = m0sim.board_id_probe(elf, R, g2, g7)
        except m0sim.SimError as ex:
            print('check_budget: ERROR board-ID probe: %s' % ex)
            return 2
        if got is None:
            print('check_budget: note: no rf_board_init in %s: board-ID probe skipped' % args.elf)
            break
        if got['src'] == 2:
            print('check_budget: note: forced board build (rf_board_src FORCED): board-ID probe skipped')
            break
        ncase += 1
        ok = got['id'] == want_id and got['src'] == want_src
        # Pulls follow each pin's MEASURED level (board-design.md §1 step 4):
        # read high (unconnected / open joint) -> pull-up kept; read low (GND
        # pad) -> pulls off. Never a pull-down.
        want_pulls = ((g2, False), (g7, False))
        if got.get('pulls2') is not None and (got['pulls2'], got['pulls7']) != want_pulls:
            print('FAIL r%d %s board-ID %s: pulls GP2 %s GP7 %s, want %s' % (
                R, variant, what, got['pulls2'], got['pulls7'], want_pulls))
            ok = False
        # Rev B6: Zero GP3 shares the UART_RX net (Pico pin 17 pad): on a
        # Zero rf_board_init leaves it Hi-Z with NO pull (FUNCSEL NULL); on a
        # Pico (GP3 = SPI0 TX) it is untouched (reset pull-down, NULL).
        # Checked for EVERY board-aware ELF, not gated on a symbol of the fix
        # (rf_board_hiz_inputs is gc'd when the call is dropped, which would
        # silently skip the check): an ELF from before Rev B6 fails here, as
        # it would load the host's TX line on a Rev B6 Zero.
        want3 = ((False, False), 31) if got['id'] == 1 else ((False, True), 31)
        if (got['pulls3'], got['fsel3']) != want3:
            print('FAIL r%d %s board-ID %s: GP3 pulls %s FUNCSEL %d, want %s' % (
                R, variant, what, got['pulls3'], got['fsel3'], want3))
            ok = False
        # Rev B6 RGB_DIN (hardware.md §3.6, Q2 inverting shifter): after
        # rf_board_init() + rf_leds_init() the selected board's RGB pad is
        # FUNCSEL PIO1 with OUTOVER INVERT and no other override, and no
        # other pad's CTRL moved (ID pins aside).
        try:
            rgb = m0sim.rgb_pad_probe(elf, R, g2, g7)
        except m0sim.SimError as ex:
            print('check_budget: ERROR RGB pad probe: %s' % ex)
            return 2
        if rgb is None:
            print('FAIL r%d %s board-ID %s: no rf_leds_init / rf_board_t.rgb in the ELF: RGB pad '
                  'inversion not checkable' % (R, variant, what))
            ok = False
        elif rgb['ctrl'] != m0sim.RGB_CTRL_WANT or rgb['other']:
            print('FAIL r%d %s board-ID %s: RGB GP%d CTRL 0x%08x (want 0x%08x: PIO1, OUTOVER INVERT)%s' % (
                R, variant, what, rgb['rgb'], rgb['ctrl'], m0sim.RGB_CTRL_WANT,
                ''.join(', GP%d CTRL 0x%08x moved' % kv for kv in sorted(rgb['other'].items()))))
            ok = False
        print('%s board-ID %s: GP2 %s GP7 %s -> id %s src %s (GP2 low %s/8, GP7 low %s/8), want id %d src %d, '
              'GP3 pulls %s FUNCSEL %d%s' % (
                  'PASS' if ok else 'FAIL', what, 'high' if g2 else 'low', 'high' if g7 else 'low', got['id'],
                  got['src'], got['low2'], got['low7'], want_id, want_src, got['pulls3'], got['fsel3'],
                  ', RGB GP%d CTRL 0x%x' % (rgb['rgb'], rgb['ctrl']) if rgb else ''))
        if not ok:
            total_fail += 1
    print('check_budget: %s r%d %s%s [%s] %s (%d/%d cases pass)' % (
        'FAIL' if total_fail else 'PASS', R, 'app ' if app else '', variant +
        (' (switch from %s)' % args.switch_from if args.switch_from else ''), ','.join(boards), args.elf,
        ncase - total_fail, ncase))
    return 1 if total_fail else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
