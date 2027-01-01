#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""m0sim — cycle-approximate RP2040 (Cortex-M0+) model of the rf2040 tag path.

Runs the REAL firmware ELF (demo14a_tag_run -> rf_tag_engine_run, or, FeliCa,
demo_felica_tag_run -> felica_tag_engine_run: FelicaBench, or, ISO 14443B,
demo_14b_tag_run -> iso14b_tag_engine_run: Iso14bBench, or, ISO 15693,
demo_15693_tag_run -> iso15693_tag_engine_run: Iso15693Bench) in unicorn,
charges Cortex-M0+ cycles per executed instruction (capstone decode, the
Cortex-M0+ TRM timing table below, bus wait states), and models the
peripherals the tag engine touches:

  * PIO1 SM0 rf_rx_pause   qualified-pause interval meter: tick grid (enable
                           + CLKDIV restart), 2-tick edge-sampling phase,
                           2w+5 words, push at tick 18, 8-deep joined RX FIFO,
                           RXSTALL on overflow, 2-clk input synchroniser
  * PIO1 SM1 rf_tx_manchester  TX FIFO (8 deep joined), autopull per 32
                           halves, LEAD 3 SM cycles, TXFULL/TXEMPTY/TXSTALL,
                           underrun and truncation detection, answer decode
  * PIO1 SM2 rf_tx_felica  (FelicaBench) 32-cycle halves at clk_sys / R,
                           autopull 32, LEAD from the generated header, stall
                           holds the pin level; pin waveform per half
  * PIO1 SM2 rf_tx_chip    (Iso14bBench) the same model with 8-cycle chips
                           (BPSK, decoded by iso14b_picc_decode); Iso15693Bench:
                           16/fc chips (fc/32 Manchester, iso15693_vicc_decode).
                           Every extra TX SM runs at the SMx_CLKDIV the
                           firmware wrote, decoded at each enable (R for 14B /
                           FeliCa, RF_TX_CHIP16_CLKDIV = 2R for 15693)
  * PIO0 SM2 rf_rx_env     (Iso15693Bench) the same env meter, VCD pauses
                           (1-of-4 / 1-of-256, 100 % and 10 % ASK)
  * PIO0 SM2 rf_rx_env     (Iso14bBench, EnvMeter + Pio0Env) the 14B tag env
                           meter at clk_sys / (R/5): START/END words from the
                           program's cycle accounting (cross-checked against
                           tests/host/pio_sim.py), 8-deep joined RX FIFO,
                           RXSTALL; the re-arm execs, CLKDIV and JMP pin
                           checked at every enable
  * PRIMASK                (Core(trace_irq=True)) every CPSID/CPSIE/MSR
                           PRIMASK change, for the IRQ-masked stretch check
  * PWM slices             CSR/DIV/CTR/TOP (the tag time base, any slice)
  * SIO gpio_in            tag-RX comparator pin, 2-clk synchroniser; GP2 and
                           GP7 (board ID: high on a Pico, low on an RP2040-Zero)
  * IO_BANK0 GPIOx_CTRL    write trace of the carrier pads during
                           rf_carrier_init (OUTOVER must stay LOW once routed)
  * IO_BANK0 INTR          LEVEL_LOW / EDGE_LOW / EDGE_HIGH latches (W1C) of
                           the board's tag-RX pin (INTR0..3 register, shift)
  * SIO spinlocks          always free (SDK claim locks in the real init)
  * TIMER                  TIMERAWL/TIMELR (1 MHz from clk_ref)
  * atomic register aliases (XOR/SET/CLR) on APB and AHB-Lite

The air side (the reader's Miller pauses, or the FeliCa reader's ASK dips) is
a list of (fall, rise) times in clk_sys cycles; the frame scheduler lives in
TagBench / FelicaBench and is driven by a PCD script object (see
check_budget.py). The 14A path is unchanged by the FeliCa additions (its
outputs were diffed byte for byte against the pre-S5 tool).

Board (docs/board-design.md): --board pico|zero picks the tag-RX pin (15 |
0, read from the ELF's rf_board_table when present) and the GP2/GP7 level;
the firmware's own rf_board_init() then detects the board from them exactly as on
hardware, followed by the main.c init calls the tag session depends on.

Clock: R = clk_sys cycles per 1/fc (25 -> 339 MHz, 10 -> 135.6 MHz); tag
tick = R/5 clk (67.8 MHz at both ratios, src/engine/rf_ratio.h); TX SMs at
the firmware's CLKDIV (R clk per SM cycle for 14A / FeliCa / 14B, 2R for the
15693 16/fc chips).

Limits (see README.md): wait states are assumed, not measured (APB +2, SIO
load/store 1 cycle, AHB-Lite PIO 0, SRAM 0, no bus contention, no SRAM bank
conflicts), XIP cache infinite (cold per session), no comparator delay, no
interrupts, the tag's own modulation is not seen by its RX comparator.

M3 app ELF (RF2040_APP, docs/m3-design.md §12.3): no demo entry; the same benches run it through
rf_pers_start + rf_pers_run on an injected slot image (AppSpec, app_prepare / app_session), with an
injected TIMER_IRQ_3 entry per 1 ms (Core.isr_start, cost measured by timer_isr_cost); plus the switch
matrix (app_switch_matrix) and the dispatcher chunk gap (app_chunk_gap). See README.md "M3 app ELF".

Usage as a tool:
  m0sim.py --selftest            instruction-timing self-test
  m0sim.py info <elf>            detected ratio / variant / key symbols
  m0sim.py carrier <elf> [B6|C2|C3|1.0.0]  carrier check: rf_carrier_id vs LED program, info text, LED frame
"""
import bisect
import math
from pathlib import Path
import struct
import sys

try:
    from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB, CS_MODE_MCLASS
    from elftools.elf.elffile import ELFFile
    from unicorn import (Uc, UcError, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS,
                         UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE,
                         UC_HOOK_MEM_UNMAPPED, UC_PROT_ALL)
    from unicorn import arm_const as _arm_const
    from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
                                   UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR,
                                   UC_ARM_REG_PC)
except ImportError as _ex:   # optional dependency: callers report and skip
    raise ImportError('m0sim needs unicorn, capstone and pyelftools '
                      '(pip install -r tools/m0sim/requirements.txt): %s' % _ex)

FC_MHZ = 13.56
TAG_TICKS_PER_FC = 5          # rf_ratio.h RF_TAG_TICKS_PER_FC_RATIO

# Boards (config/rf2040_pins.h, src/board/rf_board.h):
# rf_board_id_t, the default tag-RX GPIO (used when the ELF has no
# rf_board_table, i.e. a pre-board single-map build: Pico only) and the level
# of the two board-ID pins GP2 and GP7 with the pull-up on (Pico: both
# unconnected -> high; Zero: both on shield GND pads -> low).
BOARD_ID_PIN = 2
BOARD_ID2_PIN = 7
BOARDS = {
    'pico': dict(id=0, tag_rx=15, id_high=True),
    'zero': dict(id=1, tag_rx=0, id_high=False),
}

# ---------------------------------------------------------------- bus model
APB_EXTRA = 2       # 0x40xxxxxx: APB bridge wait states added to LDR/STR (assumed)
AHB_EXTRA = 0       # 0x50xxxxxx: AHB-Lite (PIO, DMA), assumed zero-wait
SIO_ADJ = -1        # 0xd0xxxxxx: IOPORT, single-cycle load/store
XIP_SCK_PER_LINE = 30   # QSPI continuous read of one 8-byte XIP line (~SCK)


# ---------------------------------------------------------------- core1 bus models (M3-S7a)
# docs/m3-design.md §2.4, §12.3, §15.15 (D-S7a.n). Opt-in: the default model (BusModel()) is the
# pre-S7 one, and a Core built without a bus model keeps its pre-S7 code path (no per-instruction
# overhead, identical cycle counts). The benches pass bus_model() (set once by the CLI) to the cores
# that run timed code; card oracles and probes stay on the plain model.
XIP_MODES = ('cold', 'always-miss', 'core1', 'core1-sa')
XIP_SETS = 1024           # RP2040 XIP cache: 16 KB, 8-byte lines, 2-way set-associative -> 1024 sets
XIP_WAYS = 2


class BusModel:
    """What core1 does to core0's bus while core0 runs (m3-design.md §2.4):

    xip   'cold'        (default) infinite XIP cache, emptied where the bench says (per session / per
                        chunk gap): core1 traffic ignored.
          'always-miss' core1 thrashes the shared 16 KB cache: a core0 flash access misses unless it
                        falls in the line core0's instruction stream (or, for a load, its data stream)
                        touched last, i.e. every line ENTRY misses, in loops too. (A fetch inside the
                        line just filled hits: core1 cannot refill the same set/way within the few
                        clk it takes core0 to reach the next halfword; check_sniff's AlwaysMiss is the
                        stricter per-access form, kept for its §8.2 gate.)
          'core1'       continuous core1 XIP traffic, time-accurate: core1 issues one line refill per
                        `core1_every` core0 instructions (the §2.4 "one miss per 8 core0 fetches";
                        far above the QSPI's capacity, so the QSPI is saturated), at most one refill
                        in flight (an M0+ stalls on its own miss); every core1 refill evicts core0's
                        least recently used cached line (pessimistic: core1's line always lands on a
                        core0 way); a core0 miss first waits for the refill in flight (BUSCTRL
                        priority PROC0 wins the next slot, not the one in flight).
          'core1-sa'    the same core1 traffic on the real cache geometry (S7a, §15.15 D-S7a.7): 1024
                        sets x 2 ways of 8-byte lines, LRU per set (set = line & 1023); each core1
                        refill lands in a pseudo-random set (seeded) and evicts that set's LRU way,
                        which is a core0 line only if core0 holds it; core0 misses fill their own set.
                        The realistic continuous-core1 case for long flash-resident work (the binding
                        decode, check_decode.py), where 'core1' drains every core0 line.
    xip_contention N    every core0 miss also waits for N whole core1 line refills queued ahead of it
                        (cost (1 + N) lines; the §2.4 gate uses N = 2).
    apb_wait N          a core1 APB access (I2C slave registers, UART, ...) delays a core0 APB load or
                        store by up to N clk (§2.4: <= 4). apb_pattern 'all': every core0 APB access
                        is delayed N (the worst bound); 'random': U{0..N} per access (seeded).
    """

    def __init__(self, xip='cold', xip_contention=0, core1_every=8, apb_wait=0, apb_pattern='all',
                 seed=1):
        if xip not in XIP_MODES:
            raise SimError('unknown XIP mode %r (%s)' % (xip, ', '.join(XIP_MODES)))
        if apb_pattern not in ('all', 'random'):
            raise SimError('unknown APB pattern %r' % apb_pattern)
        if xip_contention < 0 or apb_wait < 0 or core1_every < 1:
            raise SimError('bus model: negative wait / core1_every < 1')
        self.xip, self.xip_contention, self.core1_every = xip, int(xip_contention), int(core1_every)
        self.apb_wait, self.apb_pattern, self.seed = int(apb_wait), apb_pattern, seed

    def plain(self):
        return self.xip == 'cold' and not self.xip_contention and not self.apb_wait

    def key(self):
        return (self.xip, self.xip_contention, self.core1_every if self.xip.startswith('core1') else 0,
                self.apb_wait, self.apb_pattern if self.apb_wait else '', self.seed)

    def describe(self):
        if self.plain():
            return 'bus: plain (xip cold per session, no core1 contention, APB +%d)' % APB_EXTRA
        parts = ['xip %s' % self.xip]
        if self.xip.startswith('core1'):
            parts[-1] += ' (one core1 refill per %d core0 instructions)' % self.core1_every
        if self.xip_contention:
            parts.append('xip contention %d' % self.xip_contention)
        if self.apb_wait:
            parts.append('APB +%d core1 wait (%s)' % (self.apb_wait, self.apb_pattern))
        return 'bus: ' + ', '.join(parts)

    def __repr__(self):
        return 'BusModel(%s)' % ', '.join('%s=%r' % kv for kv in zip(
            ('xip', 'xip_contention', 'core1_every', 'apb_wait', 'apb_pattern', 'seed'), self.key()))


_BUS = BusModel()


def set_bus_model(bm):
    """The bus model every bench core built from now on uses (check_budget.py / check_carrier.py
    CLI); None = plain."""
    global _BUS
    _BUS = bm if bm is not None else BusModel()


def bus_model():
    return _BUS


def add_bus_args(ap):
    """The bus-model options (argparse) shared by check_budget.py, check_carrier.py and check_sniff.py."""
    ap.add_argument('--xip', choices=XIP_MODES, default=None,
                    help='core0 XIP model under core1 traffic (default cold: the pre-S7 model; '
                         'm3-design.md §2.4, §15.15)')
    ap.add_argument('--xip-contention', type=int, default=0,
                    help='each core0 XIP miss waits for N core1 line refills (gate: 2)')
    ap.add_argument('--xip-core1-every', type=int, default=8,
                    help='--xip core1 / core1-sa: one core1 line refill per N core0 instructions (default 8)')
    ap.add_argument('--apb-wait', type=int, default=0,
                    help='core1 APB contention: +N clk per core0 APB access (gate: 4)')
    ap.add_argument('--apb-pattern', choices=('all', 'random'), default='all',
                    help="'all': every core0 APB access +N (worst); 'random': U{0..N} per access")


def bus_from_args(args, default_xip='cold'):
    return BusModel(xip=args.xip or default_xip, xip_contention=args.xip_contention,
                    core1_every=args.xip_core1_every, apb_wait=args.apb_wait, apb_pattern=args.apb_pattern)


def bus_cli(bm):
    """The CLI options that reproduce bm (for sub-invocations)."""
    out = []
    if bm.xip != 'cold':
        out += ['--xip', bm.xip]
        if bm.xip.startswith('core1'):
            out += ['--xip-core1-every', str(bm.core1_every)]
    if bm.xip_contention:
        out += ['--xip-contention', str(bm.xip_contention)]
    if bm.apb_wait:
        out += ['--apb-wait', str(bm.apb_wait), '--apb-pattern', bm.apb_pattern]
    return out

CONDS = frozenset(('beq', 'bne', 'bcs', 'bhs', 'bcc', 'blo', 'bmi', 'bpl', 'bvs', 'bvc',
                   'bhi', 'bls', 'bge', 'blt', 'bgt', 'ble'))
LDST = frozenset(('ldr', 'ldrb', 'ldrh', 'ldrsb', 'ldrsh', 'str', 'strb', 'strh'))


class SimError(Exception):
    pass


def isr_period_clk(us, clk_per_us):
    """Convert an enabled interrupt period. Callers handle the zero (off) option."""
    cycles = us * clk_per_us
    if not math.isfinite(cycles) or round(cycles) < 1:
        raise SimError('--isr-us must be 0 or round to at least one clock cycle')
    return round(cycles)


def reglist_len(ops):
    s = ops[ops.index('{') + 1:ops.index('}')]
    n = 0
    for part in s.split(','):
        part = part.strip()
        if '-' in part:
            a, b = part.split('-')
            n += int(b.strip()[1:]) - int(a.strip()[1:]) + 1
        elif part:
            n += 1
    return n


def m0plus_cycles(mnemonic, ops):
    """(cycles, conditional) of one instruction, Cortex-M0+ TRM r0p1 table 3-1
    with the RP2040's single-cycle multiplier. A conditional branch is charged
    1 here and +1 when taken (TagBench/Core does that)."""
    m = mnemonic.split('.')[0]
    if m in LDST:
        return 2, False                       # incl. LDR literal
    if m in ('ldm', 'ldmia', 'stm', 'stmia', 'push'):
        return 1 + reglist_len(ops), False
    if m == 'pop':
        n = reglist_len(ops)
        return (3 + n, False) if 'pc' in ops else (1 + n, False)
    if m in CONDS:
        return 1, True
    if m == 'b':
        return 2, False
    if m == 'bl':
        return 3, False
    if m in ('bx', 'blx'):
        return 2, False
    if m in ('mrs', 'msr', 'dmb', 'dsb', 'isb'):
        return 3, False
    if m in ('wfi', 'wfe'):
        return 2, False
    if ops.split(',')[0].strip() == 'pc':     # mov pc, rX / add pc, rX
        return 2, False
    return 1, False                           # ALU, MULS, CPSID/IE, NOP, SEV, ADR...


# ---------------------------------------------------------------- ELF
# Carrier revision (docs/c2-fix-contract.md §3; config/rf2040_carrier.h RF_CARRIER_ID_*): the value of the
# image's rf_carrier_id flash byte -> name. Per carrier: LED pixels, LED program, the stepped C2 NFC-A / V
# tag policy (RF_CARRIER_TAG_STEPPED, app images on the Zero only).
CARRIER_BY_ID = {6: 'B6', 2: 'C2', 3: 'C3', 4: '1.0.0'}
CARRIER_LEDS = {'B6': 12, 'C2': 4, 'C3': 4, '1.0.0': 4}
CARRIER_LED_PROGRAM = {'B6': 'legacy', 'C2': 'legacy', 'C3': 'c3', '1.0.0': 'c3'}
CARRIER_TAG_STEPPED = {'B6': False, 'C2': True, 'C3': False, '1.0.0': False}


class Elf:
    def __init__(self, path):
        self.path = path
        with open(path, 'rb') as f:
            e = ELFFile(f)
            self.sections = []
            for s in e.iter_sections():
                if s['sh_flags'] & 2 and s['sh_type'] == 'SHT_PROGBITS' and s['sh_size']:
                    self.sections.append((s['sh_addr'], s.data()))
            self.funcs = []           # (start, end, name)
            self.func = {}            # name -> addr (first)
            self.obj = {}             # name -> [(addr, size)] (statics may repeat)
            st = e.get_section_by_name('.symtab')
            if st is None:
                raise SimError('%s: no .symtab (stripped ELF)' % path)
            for sy in st.iter_symbols():
                typ = sy['st_info']['type']
                if typ == 'STT_FUNC' and sy['st_value']:
                    a = sy['st_value'] & ~1
                    self.funcs.append((a, a + max(sy['st_size'], 2), sy.name))
                    self.func.setdefault(sy.name, a)
                elif typ in ('STT_OBJECT', 'STT_NOTYPE') and sy.name and not sy.name.startswith('$'):
                    self.obj.setdefault(sy.name, []).append((sy['st_value'], sy['st_size']))
            self.funcs.sort()
            self._starts = [a for a, _, _ in self.funcs]
            self._dwarf_structs = None
            # struct layouts read from DWARF: only those this build can have
            # (a full DWARF walk for an absent typedef is slow)
            self.WANT = tuple(n for n, need in (('rf_tag_stats_t', 'rf_tag_engine_run'),
                                                 ('rf_board_t', None),
                                                 ('felica_tag_stats_t', 'felica_tag_engine_run'),
                                                 ('iso14b_tag_stats_t', 'iso14b_tag_engine_run'),
                                                 ('iso14b_ans_t', 'iso14b_tag_engine_run'),
                                                 ('iso14b_picc_t', 'iso14b_tag_engine_run'),
                                                 ('iso15693_tag_stats_t', 'iso15693_tag_engine_run'),
                                                 ('iso15693_ans_t', 'iso15693_tag_engine_run'),
                                                 ('iso15693_vicc_t', 'iso15693_tag_engine_run'),
                                                 ('iso15693_card_t', 'iso15693_tag_engine_run'),
                                                 ('felica_card_t', 'rf_pers_start'))
                              if need is None or need in self.func)
            self._has_dwarf = e.has_dwarf_info()
            if self._has_dwarf:
                self._dwarf_structs = self._scan_dwarf(e)

    def fname(self, a):
        i = bisect.bisect_right(self._starts, a) - 1
        if i >= 0 and a < self.funcs[i][1]:
            return self.funcs[i][2]
        return '?%08x' % a

    def func_bytes(self, name):
        for a, end, n in self.funcs:
            if n == name:
                return a, self.read(a, end - a)
        return None, b''

    def read(self, addr, n):
        for base, data in self.sections:
            if base <= addr and addr + n <= base + len(data):
                return data[addr - base:addr - base + n]
        return b''

    # -- DWARF: struct member offsets of a few typedefs (robust against field
    #    additions); absent -> caller falls back to the documented layout.
    WANT = ('rf_tag_stats_t', 'rf_board_t')   # narrowed per build in __init__

    def _scan_dwarf(self, e):
        out = {}
        try:
            d = e.get_dwarf_info()
            for cu in d.iter_CUs():
                for die in cu.iter_DIEs():
                    if die.tag != 'DW_TAG_typedef':
                        continue
                    nm = die.attributes.get('DW_AT_name')
                    if nm is None or nm.value.decode() not in self.WANT or nm.value.decode() in out:
                        continue
                    t = die.get_DIE_from_attribute('DW_AT_type')
                    if t.tag != 'DW_TAG_structure_type':
                        continue
                    mem = {}
                    for c in t.iter_children():
                        if c.tag == 'DW_TAG_member' and 'DW_AT_data_member_location' in c.attributes:
                            mem[c.attributes['DW_AT_name'].value.decode()] = \
                                c.attributes['DW_AT_data_member_location'].value
                    out[nm.value.decode()] = (t.attributes['DW_AT_byte_size'].value, mem)
                if len(out) == len(self.WANT):
                    break
        except Exception:   # DWARF is a convenience only
            return {}
        return out

    def struct(self, typedef):
        if self._dwarf_structs:
            return self._dwarf_structs.get(typedef)
        return None

    # -- clock ratio of the build: rf_clock_init compares against
    #    RF_SYSCLK_KHZ_NOMINAL (kHz or Hz literal in its pool).
    def detect_ratio(self):
        found = set()
        for fn in ('rf_clock_init', 'rf_sysclk_measured_khz', 'rf_clock_check'):
            a, code = self.func_bytes(fn)
            if a is None:
                continue
            start = (4 - (a & 3)) & 3
            for off in range(start, len(code) - 3, 4):
                v = struct.unpack_from('<I', code, off)[0]
                for r in (25, 10):
                    if v in (13560 * r, 13560000 * r):
                        found.add(r)
        if len(found) == 1:
            return found.pop()
        return None

    def has_board(self):
        """True for a dual-board build (rf_board / rf_board_table present)."""
        return 'rf_board_table' in self.obj and 'rf_board' in self.obj

    def led_program(self):
        """'c3' (rf_ws2812_sk6812d.pio), 'legacy' (rf_ws2812.pio) or None: both
        LED programs use the symbol rf_ws2812_program_instructions; the opening
        OUT X, 1 has a side-0 delay of 5 (C3) or 7 (legacy)."""
        for addr, size in self.obj.get('rf_ws2812_program_instructions', []):
            if size != 8:
                continue
            first = self.read(addr, 2)
            if first in (b'\x21\x65', b'\x21\x67'):
                return 'c3' if first == b'\x21\x65' else 'legacy'
        return None

    def detect_c3_leds(self):
        """Pre-carrier ELFs only (no rf_carrier_id; detect_carrier's fallback): True for
        RF2040_C3_LEDS, False for the standard build, None if unknown. From the LED program's
        opcodes, else the build dir's CMakeCache.txt."""
        prog = self.led_program()
        if prog is not None:
            return prog == 'c3'
        cache = Path(self.path).with_name('CMakeCache.txt')
        if cache.is_file():
            for line in cache.read_text().splitlines():
                if line == 'RF2040_C3_LEDS:BOOL=ON':
                    return True
                if line == 'RF2040_C3_LEDS:BOOL=OFF':
                    return False
        return None

    def info_carrier(self):
        """The carrier name in the image's USB `info` text (" carrier=<name> ", src/host/usb_cdc.c),
        or None (no USB console in this image, or a pre-carrier ELF)."""
        for _, data in self.sections:
            i = data.find(b' carrier=')
            if i >= 0:
                j = i + len(b' carrier=')
                k = j
                while k < len(data) and 0x21 <= data[k] < 0x7F:
                    k += 1
                return data[j:k].decode('ascii')
        return None

    def detect_carrier(self, warn=None):
        """The carrier revision the image was built for (docs/c2-fix-contract.md §3 C3): 'B6', 'C2',
        'C3' or '1.0.0' from the one-byte flash constant rf_carrier_id (src/board/rf_board.c; 6 / 2 / 3 / 4).
        A missing symbol is an error (SimError) for an image built with carriers (its info text names
        one); an older ELF falls back to the LED program / CMakeCache (detect_c3_leds) with a warning
        through warn(msg) (default: stderr): C3 LEDs -> 'C3', otherwise 'C2' (the pre-carrier
        standard build was the C2 bench image; B6 cannot be told apart)."""
        locs = self.obj.get('rf_carrier_id')
        if locs:
            addr, size = locs[0]
            if size != 1:
                raise SimError('%s: rf_carrier_id is %d bytes (want 1)' % (self.path, size))
            raw = self.read(addr, 1)
            if len(raw) != 1:
                raise SimError('%s: rf_carrier_id (0x%08x) is not in a loaded section' % (self.path, addr))
            if raw[0] not in CARRIER_BY_ID:
                raise SimError('%s: rf_carrier_id = %d is not a known carrier (%s)' % (
                    self.path, raw[0], ', '.join('%s=%d' % (n, i) for i, n in sorted(CARRIER_BY_ID.items()))))
            return CARRIER_BY_ID[raw[0]]
        if self.info_carrier() is not None:
            raise SimError('%s: no rf_carrier_id symbol, but the info text names carrier=%s (gc-sections '
                           'dropped it? CMakeLists.txt links with --require-defined=rf_carrier_id)' % (
                               self.path, self.info_carrier()))
        c3 = self.detect_c3_leds()
        if c3 is None:
            raise SimError('%s: no rf_carrier_id symbol and no LED program / CMakeCache to fall back on'
                           % self.path)
        name = 'C3' if c3 else 'C2'
        msg = ('m0sim: WARNING %s: no rf_carrier_id (pre-carrier ELF); carrier %s inferred from the %s'
               % (self.path, name, 'LED program' if self.led_program() else 'CMakeCache'))
        (warn or (lambda m: print(m, file=sys.stderr)))(msg)
        return name

    def test_boards(self, requested):
        """Expand 'both' to the module maps this carrier supports.
        An explicit Pico request must never pass by simulating a Zero."""
        if 'rf_carrier_id' in self.obj and self.detect_carrier() == '1.0.0':
            if requested == 'pico':
                raise SimError('1.0.0 requires --board zero')
            return ('zero',)
        if requested == 'both':
            return ('pico', 'zero')
        return (requested or 'pico',)

    def board_row(self, board_id):
        """{field: value} of rf_board_table[board_id] (uint8 fields + id), or
        None (no table, or no DWARF layout)."""
        lay = self.struct('rf_board_t')
        tab = self.obj.get('rf_board_table')
        if not lay or not tab:
            return None
        size, mem = lay
        raw = self.read(tab[0][0] + board_id * size, size)
        if len(raw) != size:
            return None
        return {n: (struct.unpack_from('<I', raw, o)[0] if n in ('id', 'name') else raw[o])
                for n, o in mem.items()}

    def detect_variant(self):
        if 's_mf1' in self.obj:
            return 'mf1'
        if 's_ntag' in self.obj:
            return 'ntag'
        if 'demo_felica_tag_run' in self.func and 'felica_tag_engine_run' in self.func:
            return 'felica'
        if 'demo_14b_tag_run' in self.func and 'iso14b_tag_engine_run' in self.func:
            return 'iso14b'
        if 'demo_15693_tag_run' in self.func and 'iso15693_tag_engine_run' in self.func:
            return 'iso15693'
        return None


# ---------------------------------------------------------------- core
class Core:
    """unicorn + M0+ cycle model. `periph` (optional) gets read(addr, t)
    -> value|None and write(addr, value, t) for 0x4/0x5/0xd regions."""
    MEMMAP = [(0x00000000, 0x10000), (0x10000000, 0x1000000), (0x20000000, 0x100000),
              (0x40000000, 0x100000), (0x50000000, 0x400000), (0xd0000000, 0x1000),
              (0xe0000000, 0x100000)]

    def __init__(self, flash_div=4, trace_irq=False, bus=None):
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        for base, size in self.MEMMAP:
            self.uc.mem_map(base, size, UC_PROT_ALL)
        self.md = Cs(CS_ARCH_ARM, CS_MODE_THUMB | CS_MODE_MCLASS)
        self.cyc = 0
        self.line_clk = XIP_SCK_PER_LINE * flash_div
        self.flash_miss = self.line_clk
        self.xip_lines = set()
        self.xip_miss_clk = 0
        # core1 bus model (M3-S7a, BusModel); None / plain: the pre-S7 code path
        self.bus = bus if bus is not None and not bus.plain() else None
        self.bus_stats = dict(xip_miss=0, xip_wait_clk=0, xip_contention_clk=0, c1_refills=0, c1_evictions=0,
                              apb_access=0, apb_wait_clk=0)
        if self.bus is not None:
            b = self.bus
            self.flash_miss = self.line_clk * (1 + b.xip_contention)   # cost of one miss (cold / always-miss)
            self._apb_n = b.apb_wait
            self._apb_rand = None
            if b.apb_wait and b.apb_pattern == 'random':
                import random
                self._apb_rand = random.Random(b.seed)
            self._last_iline = self._last_dline = None   # always-miss: the line each stream holds
            self._lru = None
            self._sets = None
            if b.xip.startswith('core1'):
                from collections import OrderedDict
                self._lru = OrderedDict()                 # core0's cached lines, oldest first ('core1')
                self._c1_cnt = 0
                self._qspi_free = 0                       # clk the QSPI finishes the refill in flight
                if b.xip == 'core1-sa':
                    import random
                    self._sets = {}                       # set -> [tag, ...] LRU first; core1 tags < 0
                    self._c1_rand = random.Random(b.seed)
                    self._c1_tag = 0
        self.icache = {}
        self.prev_ft = None       # fall-through address of a pending cond. branch
        self.hooks = {}           # addr -> fn(core)
        self.periph = None
        self.next_event = float('inf')
        self.on_event = None
        self.prof = None          # addr -> cycles (profiling window)
        self.elf = None
        self.err = None
        # PRIMASK trace (trace_irq): [(clk, masked)] on every change, from the
        # CPSID i / CPSIE i / MSR PRIMASK instructions executed (hooked at
        # their first decode, so it must be on before any code runs).
        self.irq_log = [] if trace_irq else None
        self.irq_masked = False
        # Timer-ISR injection (M3 app bench, m3-design.md §12.3): isr_start(period, cost) makes one
        # TIMER_IRQ_3 entry due every `period` clk; it is taken (its `cost` clk added) at the first
        # instruction with PRIMASK clear at or after the due time (a masked stretch pends it, later
        # due times coalesce, as one NVIC pending bit does). Needs trace_irq (PRIMASK tracking).
        self.isr_next = None
        self.isr_period = self.isr_cost = 0
        self.isr_log = []         # (due clk, taken clk)
        self.isr_clk = 0          # clk of every injected entry so far (per-call CPU measures subtract it)
        uc = self.uc
        if self.bus is not None:
            self._bus = self._bus_model                   # instance attribute: the read / write hooks use it
        uc.hook_add(UC_HOOK_CODE, self._hook_code if self.bus is None else self._hook_code_bus)
        uc.hook_add(UC_HOOK_MEM_READ, self._hook_rd, begin=0x10000000, end=0x10ffffff)
        uc.hook_add(UC_HOOK_MEM_READ, self._hook_rd, begin=0x40000000, end=0x5fffffff)
        uc.hook_add(UC_HOOK_MEM_READ, self._hook_rd, begin=0xd0000000, end=0xd0000fff)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._hook_wr, begin=0x40000000, end=0x5fffffff)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._hook_wr, begin=0xd0000000, end=0xd0000fff)
        uc.hook_add(UC_HOOK_MEM_UNMAPPED, self._hook_unmapped)

    def load_elf(self, elf):
        self.elf = elf
        for base, data in elf.sections:
            self.uc.mem_write(base, data)

    def load_raw(self, addr, data):
        self.uc.mem_write(addr, data)

    def _decode(self, addr, size):
        code = bytes(self.uc.mem_read(addr, size))
        ins = next(self.md.disasm(code, addr), None)
        c = (1, False) if ins is None else m0plus_cycles(ins.mnemonic, ins.op_str)
        self.icache[addr] = c
        if self.irq_log is not None and ins is not None:
            self._irq_hook(addr, ins)
        return c

    def add_hook(self, addr, fn):
        """Chain fn(core) to the hook at addr (runs before the instruction)."""
        old = self.hooks.get(addr)
        if old is None:
            self.hooks[addr] = fn
        else:
            def both(c, a=old, b=fn):
                a(c)
                b(c)
            self.hooks[addr] = both

    def _irq_set(self, masked):
        if masked != self.irq_masked:
            self.irq_masked = masked
            self.irq_log.append((self.cyc, masked))

    def _irq_hook(self, addr, ins):
        m = ins.mnemonic.split('.')[0]
        ops = ins.op_str.lower().replace(' ', '')
        if m == 'cpsid' and ops == 'i':
            fn = lambda c: c._irq_set(True)
        elif m == 'cpsie' and ops == 'i':
            fn = lambda c: c._irq_set(False)
        elif m == 'msr' and ops.startswith('primask,'):
            rid = getattr(_arm_const, 'UC_ARM_REG_' + ops.split(',')[1].upper())
            fn = lambda c: c._irq_set(bool(c.uc.reg_read(rid) & 1))
        else:
            return
        self.add_hook(addr, fn)

    def _hook_code(self, uc, addr, size, _):
        ft = self.prev_ft
        if ft is not None:
            if addr != ft:
                self.cyc += 1                   # conditional branch taken
                if self.prof is not None:
                    self.prof[self._prev_addr] = self.prof.get(self._prev_addr, 0) + 1
            self.prev_ft = None
        c = self.icache.get(addr)
        if c is None:
            c = self._decode(addr, size)
        n = c[0]
        if addr >> 24 == 0x10:
            line = addr >> 3
            if line not in self.xip_lines:
                self.xip_lines.add(line)
                n += self.flash_miss
                self.xip_miss_clk += self.flash_miss
        self.cyc += n
        if c[1]:
            self.prev_ft = addr + size
            self._prev_addr = addr
        if self.prof is not None:
            self.prof[addr] = self.prof.get(addr, 0) + n
        h = self.hooks.get(addr)
        if h is not None:
            h(self)
        if self.isr_next is not None and self.cyc >= self.isr_next and not self.irq_masked:
            self._isr_take()
        if self.cyc >= self.next_event:
            self.on_event(self)

    # ---- core1 bus model (M3-S7a): used only when self.bus is set
    def xip_flush(self):
        """Empty core0's XIP cache (the benches' "cold per session / per gap" points)."""
        self.xip_lines = set()
        if self.bus is not None:
            self._last_iline = self._last_dline = None
            if self._lru is not None:
                self._lru.clear()
            if self._sets is not None:
                self._sets.clear()

    def _xip(self, line, data):
        """clk core0 stalls for one flash access to `line` under self.bus (0 on a hit)."""
        b = self.bus
        st = self.bus_stats
        if b.xip == 'cold':
            if line in self.xip_lines:
                return 0
            self.xip_lines.add(line)
        elif b.xip == 'always-miss':
            if data:
                if line == self._last_dline or line == self._last_iline:
                    return 0
                self._last_dline = line
            else:
                if line == self._last_iline:
                    return 0
                self._last_iline = line
        else:   # core1: LRU of core0's lines, evicted by core1's refills; the QSPI timeline
            if self._sets is not None:          # core1-sa: the set of the line, LRU per set
                ways = self._sets.get(line & (XIP_SETS - 1))
                if ways is None:
                    ways = self._sets[line & (XIP_SETS - 1)] = []
                if line in ways:
                    if ways[-1] != line:
                        ways.remove(line)
                        ways.append(line)
                    return 0
                if len(ways) >= XIP_WAYS:
                    del ways[0]
                ways.append(line)
            else:
                lru = self._lru
                if line in lru:
                    lru.move_to_end(line)
                    return 0
                lru[line] = True
            wait = self._qspi_free - self.cyc
            wait = wait if wait > 0 else 0
            n = wait + self.line_clk * (1 + b.xip_contention)
            self._qspi_free = self.cyc + n
            st['xip_miss'] += 1
            st['xip_wait_clk'] += wait
            st['xip_contention_clk'] += wait + self.line_clk * b.xip_contention
            self.xip_miss_clk += n
            return n
        st['xip_miss'] += 1
        st['xip_contention_clk'] += self.flash_miss - self.line_clk
        self.xip_miss_clk += self.flash_miss
        return self.flash_miss

    def _core1_tick(self):
        """--xip core1: one core1 refill per core1_every core0 instructions, issued when the QSPI is free."""
        self._c1_cnt += 1
        if self._c1_cnt >= self.bus.core1_every and self.cyc >= self._qspi_free:
            self._c1_cnt = 0
            self._qspi_free = self.cyc + self.line_clk
            st = self.bus_stats
            st['c1_refills'] += 1
            if self._sets is not None:
                s = self._c1_rand.randrange(XIP_SETS)
                ways = self._sets.get(s)
                if ways is None:
                    ways = self._sets[s] = []
                if len(ways) >= XIP_WAYS:
                    if ways.pop(0) >= 0:
                        st['c1_evictions'] += 1    # a core0 line lost
                self._c1_tag -= 1
                ways.append(self._c1_tag)
            elif self._lru:
                self._lru.popitem(last=False)
                st['c1_evictions'] += 1

    def _hook_code_bus(self, uc, addr, size, _):
        """_hook_code with the core1 bus model (XIP and the core1 refill timeline)."""
        ft = self.prev_ft
        if ft is not None:
            if addr != ft:
                self.cyc += 1
                if self.prof is not None:
                    self.prof[self._prev_addr] = self.prof.get(self._prev_addr, 0) + 1
            self.prev_ft = None
        c = self.icache.get(addr)
        if c is None:
            c = self._decode(addr, size)
        n = c[0]
        if self._lru is not None:
            self._core1_tick()
        if addr >> 24 == 0x10:
            n += self._xip(addr >> 3, False)
        self.cyc += n
        if c[1]:
            self.prev_ft = addr + size
            self._prev_addr = addr
        if self.prof is not None:
            self.prof[addr] = self.prof.get(addr, 0) + n
        h = self.hooks.get(addr)
        if h is not None:
            h(self)
        if self.isr_next is not None and self.cyc >= self.isr_next and not self.irq_masked:
            self._isr_take()
        if self.cyc >= self.next_event:
            self.on_event(self)

    def _bus_model(self, a):
        top = a >> 28
        if top == 4:
            w = self._apb_n
            if self._apb_rand is not None:
                w = self._apb_rand.randint(0, w)
            self.cyc += APB_EXTRA + w
            st = self.bus_stats
            st['apb_access'] += 1
            st['apb_wait_clk'] += w
        elif top == 5:
            self.cyc += AHB_EXTRA
        elif top == 0xd:
            self.cyc += SIO_ADJ
        elif top == 1:
            self.cyc += self._xip(a >> 3, True)

    def isr_start(self, period, cost):
        if self.irq_log is None:
            raise SimError('timer-ISR injection needs Core(trace_irq=True)')
        self.isr_period, self.isr_cost = int(period), int(cost)
        self.isr_next = self.cyc + self.isr_period

    def isr_stop(self):
        self.isr_next = None

    def _isr_take(self):
        due = self.isr_next
        self.isr_log.append((due, self.cyc))
        self.cyc += self.isr_cost
        self.isr_clk += self.isr_cost
        nxt = due + self.isr_period
        if nxt <= self.cyc:
            nxt = due + ((self.cyc - due) // self.isr_period + 1) * self.isr_period
        self.isr_next = nxt

    def _bus(self, a):
        top = a >> 28
        if top == 4:
            self.cyc += APB_EXTRA
        elif top == 5:
            self.cyc += AHB_EXTRA
        elif top == 0xd:
            self.cyc += SIO_ADJ
        elif top == 1:
            line = a >> 3
            if line not in self.xip_lines:
                self.xip_lines.add(line)
                self.cyc += self.flash_miss
                self.xip_miss_clk += self.flash_miss

    def _hook_rd(self, uc, access, a, size, value, _):
        self._bus(a)
        if self.periph is not None and a >> 28 != 1:
            v = self.periph.read(a & ~3, self.cyc)
            if v is not None:
                uc.mem_write(a & ~3, struct.pack('<I', v & 0xFFFFFFFF))

    def _hook_wr(self, uc, access, a, size, value, _):
        self._bus(a)
        if self.periph is not None:
            self.periph.write(a & ~3, value & 0xFFFFFFFF, self.cyc)

    def _hook_unmapped(self, uc, access, a, size, value, _):
        self.err = 'unmapped access 0x%08x at pc 0x%08x (%s)' % (
            a, uc.reg_read(UC_ARM_REG_PC), self.where())
        return False

    def where(self):
        pc = self.uc.reg_read(UC_ARM_REG_PC)
        return self.elf.fname(pc) if self.elf else '%08x' % pc

    def reg(self, r):
        return self.uc.reg_read(r)

    def stub_return(self, r0=0, cycles=0):
        self.uc.reg_write(UC_ARM_REG_R0, r0 & 0xFFFFFFFF)
        self.uc.reg_write(UC_ARM_REG_PC, self.uc.reg_read(UC_ARM_REG_LR) | 1)
        self.cyc += cycles

    def call(self, addr, args=(), sp=0x20041000, timeout_s=0):
        uc = self.uc
        RET = 0x20080000 - 4
        for i, v in enumerate(args[:4]):
            uc.reg_write((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)[i], v)
        if len(args) > 4:      # AAPCS: arguments 5.. on the stack at [sp], 8-byte aligned
            sp = (sp - 4 * (len(args) - 4)) & ~7
            for i, v in enumerate(args[4:]):
                uc.mem_write(sp + 4 * i, struct.pack('<I', v & 0xFFFFFFFF))
        uc.reg_write(UC_ARM_REG_SP, sp)
        uc.reg_write(UC_ARM_REG_LR, RET | 1)
        self.run(addr, RET, timeout_s)
        return uc.reg_read(UC_ARM_REG_R0)

    def run(self, start, until, timeout_s=0):
        try:
            self.uc.emu_start(start | 1, until, timeout=int(timeout_s * 1e6))
        except UcError as ex:
            raise SimError('%s at pc 0x%08x (%s)%s' % (
                ex, self.uc.reg_read(UC_ARM_REG_PC), self.where(),
                ('; ' + self.err) if self.err else ''))
        if self.err:
            raise SimError(self.err)

    def stop(self):
        self.uc.emu_stop()


# ---------------------------------------------------------------- SDK stubs
def f32_val(bits):
    """IEEE single in a register -> Python float."""
    return struct.unpack('<f', struct.pack('<I', bits & 0xFFFFFFFF))[0]


def f32_bits(v):
    """Python float -> IEEE single register bits (round to nearest; the
    double intermediate of one +, -, *, / rounds the same as single)."""
    try:
        return struct.unpack('<I', struct.pack('<f', v))[0]
    except OverflowError:
        return 0x7F800000 if v > 0 else 0xFF800000


def install_sdk_stubs(core, elf, on_stub=None):
    """Replace the SDK's ROM-backed wrappers (mem*, division, bit ops: their
    ROM tables are filled by runtime init, which is not run) and stdio by
    Python. `on_stub(name)` is told of every call (a stub inside a timing
    window means the SRAM path called a library function)."""
    uc = core.uc
    R0, R1, R2, R3 = UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3

    def rd(*regs):
        return [uc.reg_read(r) for r in regs]

    def ret64(v, rem=None):
        uc.reg_write(R1, (v >> 32) & 0xFFFFFFFF)
        if rem is not None:
            uc.reg_write(R2, rem & 0xFFFFFFFF)
            uc.reg_write(R3, (rem >> 32) & 0xFFFFFFFF)
        core.stub_return(v & 0xFFFFFFFF, 20)

    def s32(v):
        return v - (1 << 32) if v & 0x80000000 else v

    def tdiv(a, b):
        if b == 0:
            return 0, a
        q = abs(a) // abs(b)
        if (a < 0) != (b < 0):
            q = -q
        return q, a - q * b

    def mk(name):
        n = name[len('__wrap_'):] if name.startswith('__wrap_') else name

        def f(c):
            if on_stub:
                on_stub(n)
            if n in ('memcpy', 'memmove', '__aeabi_memcpy', '__aeabi_memcpy4', '__aeabi_memcpy8',
                     '__aeabi_memmove'):
                d, s, k = rd(R0, R1, R2)
                if k:
                    uc.mem_write(d, bytes(uc.mem_read(s, k)))
                c.stub_return(d, 10 + k)
            elif n == 'memset':
                d, v, k = rd(R0, R1, R2)
                if k:
                    uc.mem_write(d, bytes([v & 0xFF]) * k)
                c.stub_return(d, 10 + k // 2)
            elif n.startswith('__aeabi_memset'):          # (dest, n, c)
                d, k, v = rd(R0, R1, R2)
                if k:
                    uc.mem_write(d, bytes([v & 0xFF]) * k)
                c.stub_return(d, 10 + k // 2)
            elif n.startswith('__aeabi_memclr'):          # (dest, n)
                d, k = rd(R0, R1)
                if k:
                    uc.mem_write(d, b'\0' * k)
                c.stub_return(d, 10 + k // 2)
            elif n in ('__aeabi_uidiv', '__aeabi_uidivmod'):
                a, b = rd(R0, R1)
                q, r = (a // b, a % b) if b else (0xFFFFFFFF, a)
                uc.reg_write(R1, r)
                c.stub_return(q, 20)
            elif n in ('__aeabi_idiv', '__aeabi_idivmod'):
                a, b = rd(R0, R1)
                q, r = tdiv(s32(a), s32(b))
                uc.reg_write(R1, r & 0xFFFFFFFF)
                c.stub_return(q, 20)
            elif n == '__aeabi_uldivmod':
                a0, a1, b0, b1 = rd(R0, R1, R2, R3)
                a, b = a0 | a1 << 32, b0 | b1 << 32
                q, r = (a // b, a % b) if b else (2 ** 64 - 1, a)
                ret64(q, r)
            elif n == '__aeabi_ldivmod':
                a0, a1, b0, b1 = rd(R0, R1, R2, R3)
                a, b = a0 | a1 << 32, b0 | b1 << 32
                a -= (1 << 64) if a >> 63 else 0
                b -= (1 << 64) if b >> 63 else 0
                q, r = tdiv(a, b)
                ret64(q & (2 ** 64 - 1), r & (2 ** 64 - 1))
            elif n == '__aeabi_lmul':
                a0, a1, b0, b1 = rd(R0, R1, R2, R3)
                ret64(((a0 | a1 << 32) * (b0 | b1 << 32)) & (2 ** 64 - 1))
            elif n in ('__aeabi_ui2f', '__aeabi_i2f'):   # single float (rf_leds_init clkdiv)
                (a,) = rd(R0)
                c.stub_return(f32_bits(float(s32(a) if n == '__aeabi_i2f' else a)), 20)
            elif n in ('__aeabi_fadd', '__aeabi_fsub', '__aeabi_fmul', '__aeabi_fdiv'):
                a, b = (f32_val(x) for x in rd(R0, R1))
                if n == '__aeabi_fadd':
                    v = a + b
                elif n == '__aeabi_fsub':
                    v = a - b
                elif n == '__aeabi_fmul':
                    v = a * b
                else:
                    v = a / b if b else (float('inf') if a > 0 else float('-inf') if a < 0 else float('nan'))
                c.stub_return(f32_bits(v), 20)
            elif n == '__aeabi_f2uiz':
                (a,) = rd(R0)
                v = f32_val(a)
                c.stub_return(0 if not v > 0 else 0xFFFFFFFF if v >= 2.0 ** 32 else int(v), 20)
            elif n == '__ctzsi2':
                (a,) = rd(R0)
                c.stub_return((a & -a).bit_length() - 1 if a else 32, 10)
            elif n == '__clzsi2':
                (a,) = rd(R0)
                c.stub_return(32 - a.bit_length(), 10)
            elif n == '__popcountsi2':
                (a,) = rd(R0)
                c.stub_return(bin(a).count('1'), 10)
            elif n in ('printf', 'vprintf', 'puts', 'putchar', 'stdio_flush', 'putchar_raw',
                       'puts_raw', 'stdio_putchar'):
                c.stub_return(0, 10)
            elif n in ('panic', 'hard_assertion_failure', '__assert_func', 'panic_unsupported'):
                raise_stop(c, 'firmware called %s' % n)
            else:
                raise_stop(c, 'unmodelled SDK helper %s called from %s' % (
                    name, elf.fname(uc.reg_read(UC_ARM_REG_LR) & ~1)))
        return f

    def raise_stop(c, msg):
        c.err = msg
        c.stop()

    for a, _, name in elf.funcs:
        if name.startswith('__wrap_') or name in ('stdio_flush', 'panic', 'hard_assertion_failure',
                                                  '__assert_func', 'panic_unsupported'):
            core.hooks[a] = mk(name)
    for name in ('printf', 'puts', 'putchar', 'vprintf'):
        if name in elf.func and ('__wrap_' + name) not in elf.func:
            core.hooks[elf.func[name]] = mk(name)


# ---------------------------------------------------------------- air (pin)
class Pin:
    """Tag-RX comparator output at the pad: high = field, low = reader pause.
    Times in clk_sys cycles; the 2-flop synchroniser is applied by readers."""
    SYNC = 2

    def __init__(self):
        self.falls = []
        self.rises = []

    def add_pause(self, fall, rise):
        assert not self.falls or fall > self.rises[-1]
        self.falls.append(fall)
        self.rises.append(rise)

    def low(self, t):
        i = bisect.bisect_right(self.falls, t) - 1
        return i >= 0 and t < self.rises[i]

    @staticmethod
    def any_in(lst, t0, t1):
        i = bisect.bisect_right(lst, t0)
        return i < len(lst) and lst[i] <= t1


class PauseMeter:
    """PIO1 SM0 running src/pio/rf_rx_pause.pio at clk_sys / div (tick =
    div clk). Event model of the program's documented cycle accounting:
    tick 0 = `hi` sees the pin low; `hi` samples on ticks A + 23 + 2j after
    the previous qualified edge A; qualification needs the pin low at ticks
    2/6/10/14; word = (A_k - A_{k-1} - 5) / 2 is pushed at tick A_k + 18
    (in the FIFO from the end of that tick); word 0 counts from the enable
    (tick 0) like any other; edges in the start-up blind window (< 22 ticks
    after enable) are dropped."""
    BLIND_TICKS = 22
    PUSH_TICK = 18
    DEPTH = 8

    def __init__(self, pin):
        self.pin = pin
        self.en = None
        self.fifo = []
        self.stall = False
        self.under = False
        self.dropped = 0
        self.drop_t = []          # M3-S7a: clk of the first dropped words (analysis of an overflow)
        self.pushed = 0

    def enable(self, t, div):
        self.en = t
        self.div = div
        self.A = 0
        self.fifo = []
        sync = Pin.SYNC
        self.fi = bisect.bisect_left(self.pin.falls, t + self.BLIND_TICKS * div - sync)

    def disable(self, t):
        self._advance(t)
        self.en = None

    def _advance(self, t):
        if self.en is None:
            return
        falls, rises, en, div = self.pin.falls, self.pin.rises, self.en, self.div
        while self.fi < len(falls):
            f = falls[self.fi] + Pin.SYNC
            r = rises[self.fi] + Pin.SYNC
            t0 = self.A + 23
            tf = -((en - f) // div)               # ceil((f - en) / div)
            T = max(t0, tf)
            if (T - t0) & 1:
                T += 1
            if en + T * div >= r:                 # rose before it was seen
                self.fi += 1
                continue
            tpush = en + (T + self.PUSH_TICK + 1) * div
            if tpush > t:
                break
            if en + (T + 14) * div >= r:          # qualification failed: ignored
                self.fi += 1
                continue
            w = (T - self.A - 5) >> 1
            self.A = T
            self.fi += 1
            self.pushed += 1
            if len(self.fifo) >= self.DEPTH:
                self.stall = True
                self.dropped += 1
                if len(self.drop_t) < 4:
                    self.drop_t.append(tpush)
            else:
                self.fifo.append(w & 0xFFFFFFFF)

    def level(self, t):
        self._advance(t)
        return len(self.fifo)

    def clear_fifo(self, t):
        self._advance(t)
        self.fifo = []

    def pop(self, t):
        self._advance(t)
        if self.fifo:
            return self.fifo.pop(0)
        self.under = True
        return 0


class TxSm:
    """PIO1 SM1 running src/pio/rf_tx_manchester.pio at clk_sys / R: 64 SM
    cycles per half, 32 halves per word (autopull), LEAD SM cycles from
    enable to the first symbol. `div` = clk_sys per SM cycle: R unless the
    bench decodes the SM's CLKDIV register at every enable (TagPeriph does
    for the extra TX SMs, i.e. PIO1 SM2: set_div)."""
    DEPTH = 8
    LEAD = 3
    HALF = 64

    def __init__(self, R):
        self.R = R
        self.set_div(R)
        self.reset()
        self.over = False
        self.stall_flag = False
        self.done = []
        self.cleared = 0          # words dropped by FIFO clears while stopped

    def set_div(self, div):
        """clk_sys per SM cycle (the integer CLKDIV of the SM)."""
        self.div = div
        self.word_clk = 32 * self.HALF * div

    def reset(self):
        self.push_t = []
        self.vals = []
        self.en = None
        self.pull_t = []

    def _pulls(self):
        """pull times of the words pushed so far (and the need time of the
        next one)."""
        need = self.en
        pulls = []
        under = False
        for k, p in enumerate(self.push_t):
            if p > need:
                if k:
                    under = True
                need = p
            pulls.append(need)
            need = need + self.word_clk
        return pulls, need, under

    def count(self, t):
        n = sum(1 for p in self.push_t if p <= t)
        if self.en is None or t < self.en:
            return n
        pulls, _, _ = self._pulls()
        return n - sum(1 for q in pulls if q <= t)

    def stalled(self, t):
        if self.en is None or t < self.en:
            return False
        _, need, _ = self._pulls()
        return need <= t

    def push(self, t, v):
        if self.count(t) >= self.DEPTH:
            self.over = True
            return
        self.push_t.append(t)
        self.vals.append(v)

    def enable(self, t):
        self.en = t

    def clear_fifo(self, t):
        """FIFO cleared (pio_sm_clear_fifos). Words already pulled into the
        OSR of a running SM keep going; a stopped SM forgets everything."""
        if self.en is None:
            self.cleared += len(self.push_t)
            self.push_t, self.vals = [], []
        else:
            pulls, _, _ = self._pulls()
            keep = sum(1 for q in pulls if q <= t)
            self.push_t, self.vals = self.push_t[:keep], self.vals[:keep]

    def disable(self, t):
        pulls, _, under = self._pulls()
        rec = None
        if self.en is not None:
            rec = dict(en=self.en, dis=t, words=list(self.vals), push_t=list(self.push_t),
                       pulls=pulls, underrun=under, div=self.div,
                       first_mod=(pulls[0] if pulls else self.en) + self.LEAD * self.div)
            self.done.append(rec)
        self.reset()
        return rec


class TxSmFelica(TxSm):
    """PIO1 SM2 running src/pio/rf_tx_felica.pio at clk_sys / R (1 SM cycle =
    1/fc): `out pins, 1 [31]`, one half-bit = HALF (32) SM cycles, OUT shift
    right with autopull at 32 (a word = 32 halves; the refill happens in the
    OUT's own cycle, so word boundaries add no gap), LEAD SM cycles from the
    enable to half 0 (RF_TX_FELICA_LEAD_CYCLES of the generated header), TX
    FIFO joined (8 deep). On an empty FIFO the SM stalls at the OUT and the
    pin HOLDS its last level (TXSTALL), unlike rf_tx_manchester. The word
    bookkeeping (pull times, underrun, FIFO clears) is TxSm's. One SM cycle
    = rec['div'] clk: the SM2 CLKDIV decoded at the enable (R for FeliCa /
    14B, 2R for the 15693 16/fc chips), not assumed."""

    def __init__(self, R, half=32, lead=0):
        self.HALF = half
        self.LEAD = lead
        TxSm.__init__(self, R)

    def segments(self, rec):
        """Pin level of a TX record from enable to disable: [(t0, t1, level)],
        one entry per half (word k's half j at pull_k + LEAD + j*HALF SM
        cycles), the last half before a stall held until the next pull
        (underrun) or the disable; load off (0) before half 0."""
        hc = self.HALF * rec['div']
        lead = self.LEAD * rec['div']
        dis = rec['dis']
        pulls, words = rec['pulls'], rec['words']
        segs = []
        if pulls and pulls[0] + lead > rec['en']:
            segs.append((rec['en'], min(dis, pulls[0] + lead), 0))
        for k, (p, w) in enumerate(zip(pulls, words)):
            t0 = p + lead
            for j in range(32):
                a = t0 + j * hc
                if a >= dis:
                    return segs
                b = a + hc
                if j == 31:
                    nxt = pulls[k + 1] + lead if k + 1 < len(pulls) else dis
                    b = max(b, nxt)
                segs.append((a, min(b, dis), (w >> j) & 1))
        return segs


# ---------------------------------------------------------------- FeliCa air
def felica_crc(data):
    """CRC-16/XMODEM (poly 0x1021, init 0, MSB first): FeliCa, over LEN..data."""
    crc = 0
    for d in data:
        crc ^= (d & 0xFF) << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def felica_body(pkt, crc_xor=0):
    """Wire bytes after the preamble: B2 4D, LEN..data, CRC hi, lo (crc_xor
    corrupts the CRC)."""
    c = felica_crc(pkt) ^ crc_xor
    return [0xB2, 0x4D] + list(pkt) + [c >> 8, c & 0xFF]


def felica_pcd_levels(body, preamble_bytes=6):
    """Reader -> tag 10 % ASK, Manchester MSB first (JIS X 6319-4; contract
    §4.1): 1 = H,L; 0 = L,H (H = full carrier, L = ASK dip). -> (levels per
    32/fc half, n_cmd): preamble_bytes x 00, then body, then one terminating
    H half (the reader encoder's rule). The command end (contract §2.1) is
    half n_cmd = the start of the terminating half."""
    lv = []
    for b in [0] * preamble_bytes + list(body):
        for i in range(7, -1, -1):
            lv += [1, 0] if (b >> i) & 1 else [0, 1]
    n = len(lv)
    return lv + [1], n


def felica_dips(levels):
    """L runs of a half sequence -> [(first half, end half)] (end exclusive)."""
    out, i = [], 0
    while i < len(levels):
        if levels[i] == 0:
            j = i
            while j < len(levels) and levels[j] == 0:
                j += 1
            out.append((i, j))
            i = j
        else:
            i += 1
    return out


def felica_picc_decode(halves, min_preamble=16):
    """Reference decoder of a tag -> reader answer (BEH-FELICA-4: Manchester
    MSB first, 0 = load on, off; 1 = off, on), half levels from the first
    load-on half. -> dict(zeros, pkt (LEN..data), crc_ok, tail_ok, nhalves
    (through the last CRC half), err)."""
    r = dict(zeros=0, pkt=None, crc_ok=False, tail_ok=False, nhalves=0, err=None)
    bits = []
    for k in range(0, len(halves) - 1, 2):
        a, b = halves[k], halves[k + 1]
        if (a, b) == (1, 0):
            bits.append(0)
        elif (a, b) == (0, 1):
            bits.append(1)
        else:
            bits.append(None)
    z = 0
    while z < len(bits) and bits[z] == 0:
        z += 1
    r['zeros'] = z
    if z < min_preamble:
        r['err'] = 'preamble %d zero bits' % z
        return r

    def byte(i):
        v = 0
        for j in range(8):
            x = bits[i + j] if i + j < len(bits) else None
            if x is None:
                return None
            v = (v << 1) | x
        return v
    if byte(z) != 0xB2 or byte(z + 8) != 0x4D:
        r['err'] = 'no B2 4D after %d preamble zeros' % z
        return r
    p = z + 16
    ln = byte(p)
    if ln is None or ln < 2:
        r['err'] = 'LEN %s' % ln
        return r
    pkt = []
    for i in range(ln + 2):
        v = byte(p + 8 * i)
        if v is None:
            r['err'] = 'invalid Manchester pair / truncated at byte %d of %d' % (i, ln + 2)
            return r
        pkt.append(v)
    r['pkt'] = pkt[:ln]
    r['crc_ok'] = (felica_crc(pkt[:ln]) == (pkt[ln] << 8 | pkt[ln + 1]))
    r['nhalves'] = 2 * (p + 8 * (ln + 2))
    r['tail_ok'] = all(h == 0 for h in halves[r['nhalves']:])
    return r


def felica_pmm_timeout_nfc(mrti, n):
    """PMm MRTI byte -> response time limit in 1/fc (contract §9.4):
    T * ((B + 1) * n + (A + 1)) * 4^E, T = 4096/fc."""
    e, b, a = mrti >> 6, (mrti >> 3) & 7, mrti & 7
    return 4096 * ((b + 1) * n + (a + 1)) * (4 ** e)


class FelicaCardOracle:
    """felica_process() of the SAME ELF on a separate core (no peripherals):
    the expected response of every command the tag is meant to process, on a
    card image built like demo_felica.c's tag_setup (felica_defaults(idm) +
    felica_init), MAC session state 0. Checks the radio path (RX decode ->
    card -> halves -> SM2) end to end; the card logic itself is host-tested."""
    BUF = 0x20090000          # scratch outside the RP2040's 264 KB (model RAM)

    def __init__(self, elf, idm):
        need = ('felica_defaults', 'felica_init', 'felica_process')
        miss = [n for n in need if n not in elf.func]
        if miss:
            raise SimError('ELF lacks %s (card oracle)' % ', '.join(miss))
        self.elf = elf
        self.core = Core(4)
        self.core.load_elf(elf)
        install_sdk_stubs(self.core, elf)
        self.card, self.idm, self.cmd = self.BUF, self.BUF + 0x400, self.BUF + 0x500
        self.resp, self.sess = self.BUF + 0x800, self.BUF + 0xA00
        uc = self.core.uc
        uc.mem_write(self.BUF, b'\0' * 0x1000)
        uc.mem_write(self.idm, bytes(idm))
        self.core.call(elf.func['felica_defaults'], [self.card, self.idm], timeout_s=60)
        self.core.call(elf.func['felica_init'], [self.card], timeout_s=60)

    def process(self, pkt):
        """-> response LEN..data (list), or None for no response."""
        uc = self.core.uc
        uc.mem_write(self.cmd, bytes(pkt))
        n = self.core.call(self.elf.func['felica_process'], [self.cmd, self.resp, self.sess],
                           timeout_s=60) & 0xFF
        return list(bytes(uc.mem_read(self.resp, n))) if n else None


def decode_halves(words):
    """Manchester halves (iso14a_manchester_halves format: LSB first, pair
    bit0 = first half) -> PICC frame bits after the SOF, up to the EOF.
    Returns (bits, error|None)."""
    halves = []
    for w in words:
        for j in range(32):
            halves.append((w >> j) & 1)
    if len(halves) < 2 or (halves[0], halves[1]) != (1, 0):
        return [], 'no SOF'
    bits = []
    for p in range(1, len(halves) // 2):
        a, b = halves[2 * p], halves[2 * p + 1]
        if (a, b) == (1, 0):
            bits.append(1)
        elif (a, b) == (0, 1):
            bits.append(0)
        elif (a, b) == (0, 0):
            return bits, None
        else:
            return bits, 'invalid Manchester pair at half %d' % (2 * p)
    return bits, 'no EOF'


class PwmSlices:
    BASE = 0x40050000

    def __init__(self, div_map=None):
        self.s = [dict(en=None, ctr0=0, div=1, top=0xFFFF, csr=0) for _ in range(8)]
        self.enabled_log = []     # (t, slice, div) on every enable
        self.div_map = div_map or {}   # what-if: integer divider written -> divider used

    def _ctr(self, sl, t):
        if sl['en'] is None:
            return sl['ctr0']
        return (sl['ctr0'] + (t - sl['en']) // sl['div']) % (sl['top'] + 1)

    def _rebase(self, sl, t):
        if sl['en'] is not None:
            sl['ctr0'] = self._ctr(sl, t)
            sl['en'] = t

    def handles(self, a):
        return self.BASE <= a < self.BASE + 8 * 0x14

    def read(self, a, t):
        i, off = divmod(a - self.BASE, 0x14)
        if off == 0x08:
            return self._ctr(self.s[i], t)
        return None

    def write(self, a, v, t):
        i, off = divmod(a - self.BASE, 0x14)
        sl = self.s[i]
        if off == 0x00:
            if (v & 1) and sl['en'] is None:
                sl['en'] = t
                self.enabled_log.append((t, i, sl['div']))
            elif not (v & 1) and sl['en'] is not None:
                sl['ctr0'] = self._ctr(sl, t)
                sl['en'] = None
            sl['csr'] = v
        elif off == 0x04:
            self._rebase(sl, t)
            frac = v & 0xF
            if frac:
                raise SimError('PWM slice %d fractional divider (DIV=0x%x) not modelled' % (i, v))
            d = (v >> 4) & 0xFF or 256
            sl['div'] = self.div_map.get(d, d)
        elif off == 0x08:
            sl['ctr0'] = v & 0xFFFF
            if sl['en'] is not None:
                sl['en'] = t
        elif off == 0x10:
            self._rebase(sl, t)
            sl['top'] = v & 0xFFFF


def snap_stats_at_return(bench, c, reg, struct_name, default_size):
    """At an engine entry: bench.st_ptr = the stats pointer in `reg`, and a hook at the return address
    that copies the struct into bench.st_raw when the engine returns. The benches read the stats after
    the caller returned; the app's rf_pers_run may reuse the dead stack slot by then (c2-fix track T:
    the policy input shares it), so the copy at the return is the engine's own result."""
    bench.st_ptr = c.reg(reg)
    bench.st_raw = None
    lr = c.reg(UC_ARM_REG_LR) & ~1
    hooked = bench.__dict__.setdefault('_st_ret_hooked', set())
    if lr in hooked:
        return
    hooked.add(lr)
    lay = bench.elf.struct(struct_name)
    size = lay[0] if lay else default_size

    def ret(c2):
        if bench.st_ptr is not None and bench.st_raw is None:
            bench.st_raw = bytes(c2.uc.mem_read(bench.st_ptr, size))
    c.add_hook(lr, ret)


def stats_raw(bench, size):
    """The engine's stats bytes: the copy taken at its return, else the struct now."""
    raw = getattr(bench, 'st_raw', None)
    return raw[:size] if raw is not None and len(raw) >= size else bytes(bench.core.uc.mem_read(bench.st_ptr, size))


# ---------------------------------------------------------------- tag peripherals
PIO0 = 0x50200000
PIO1 = 0x50300000
RESETS = 0x4000c000
ADC = 0x4004c000          # c2-fix §2 T1 / §9: the free-running RSSI ADC (rf_rssi.c)
ADC_CS_READY = 1 << 8
IO_BANK0 = 0x40014000
PADS_BANK0 = 0x4001c000
TIMER = 0x40054000
SIO = 0xd0000000


class TagPeriph:
    """Register-level model of what the tag path touches. Atomic aliases
    (+0x1000 XOR, +0x2000 SET, +0x3000 CLR) are folded onto the base
    register for APB and AHB-Lite peripherals."""

    def __init__(self, core, R, pin_no=15, rx_sm=0, tx_sm=1, elf_ratio=None, id_high=True,
                 extra_tx=None):
        self.core = core
        self.R = R
        self.pin_no = pin_no
        # board-ID pin levels (pull-up on): Pico both high, RP2040-Zero both low
        self.id_bits = ((1 << BOARD_ID_PIN) | (1 << BOARD_ID2_PIN)) if id_high else 0
        if pin_no in (BOARD_ID_PIN, BOARD_ID2_PIN):
            raise SimError('tag-RX pin cannot be a board-ID pin (GP%d, GP%d)' % (BOARD_ID_PIN, BOARD_ID2_PIN))
        self.pin = Pin()
        self.meter = PauseMeter(self.pin)
        self.tx = TxSm(R)
        # TX SMs by index: SM tx_sm (rf_tx_manchester) plus extra_tx {sm: model}
        # (the FeliCa bench adds SM2 rf_tx_felica). The listener hears SM tx_sm
        # through tx_enabled/tx_disabled and the others through
        # sm_tx_enabled/sm_tx_disabled(sm, ...).
        self.txs = {tx_sm: self.tx}
        for sm, m in (extra_tx or {}).items():
            if sm in (rx_sm, tx_sm):
                raise SimError('extra TX SM %d collides with SM %d/%d' % (sm, rx_sm, tx_sm))
            self.txs[sm] = m
        # What-if (an ELF built for another ratio run at R, the audit's
        # "option A"): the tag-tick dividers follow R, i.e. the PWM time base
        # divider the ELF writes (elf_ratio / 5) is replaced by R / 5. The
        # pause meter (SM0) and the 14A TX (SM1) dividers follow R (the real
        # init writes their CLKDIV registers, the model does not decode them);
        # the extra TX SMs (SM2: FeliCa, 14B, 15693) run at the CLKDIV the
        # firmware wrote, decoded at every enable (tx_clkdiv_log; a fraction
        # or an unwritten register -> tx_clkdiv_errors; m2c-iso15693 S5).
        dm = {}
        if elf_ratio and elf_ratio != R:
            dm[elf_ratio // TAG_TICKS_PER_FC] = max(1, R // TAG_TICKS_PER_FC)
        self.pwm = PwmSlices(dm)
        self.rx_sm, self.tx_sm = rx_sm, tx_sm
        self.tx_clkdiv_log = []       # (clk, sm, SMx_CLKDIV) at every extra TX SM enable
        self.tx_clkdiv_errors = []
        self.ctrl = 0
        self.timer_off_us = 0
        self.edge_low_clr = -10 ** 12
        self.edge_high_clr = -10 ** 12
        self.us_per_clk = 1.0 / (R * FC_MHZ)
        self.intr_addr = IO_BANK0 + 0x0f0 + 4 * (pin_no // 8)
        self.intr_shift = 4 * (pin_no % 8)
        self.listener = None      # TagBench: rx_enabled / tx_enabled / tx_disabled
        self.rx_en_t = None
        self.ctrl_watch = {}      # IO_BANK0 GPIOx_CTRL address -> GPIO (write trace)
        self.ctrl_log = []        # (clk, gpio, value after the write)
        # PIO0 delegate (Iso14bBench: the 14B tag env meter on PIO0 SM2,
        # Pio0Env). None for every other bench: PIO0 accesses then stay
        # plain memory, as before.
        self.pio0 = None
        # c2-fix §9: the RSSI ADC (rf_rssi_init / rf_rssi_read). RESULT returns this scenario value
        # (12 bit; default 0 = no field), CS always READY (adc_init polls it), RESETS.RESET_DONE all done
        # (adc_init resets the ADC block); adc_reads counts the RESULT reads.
        self.adc_result = 0
        self.adc_reads = 0

    # -- helpers
    def _decode_tx_clkdiv(self, sm, txm, t):
        """SMx_CLKDIV of PIO1 SM `sm` at its enable -> the model's clk per SM
        cycle (integer part; INT 0 means 65536 on hardware but here it means
        the register was never written: an error, as is a fraction)."""
        raw = struct.unpack('<I', bytes(self.core.uc.mem_read(PIO1 + 0x0c8 + 0x18 * sm, 4)))[0]
        div, frac = raw >> 16, (raw >> 8) & 0xFF
        self.tx_clkdiv_log.append((t, sm, raw))
        if div == 0 or frac:
            self.tx_clkdiv_errors.append('PIO1 SM%d CLKDIV 0x%08x at clk %d: %s' % (
                sm, raw, t, 'never written (INT 0)' if div == 0 else 'fractional divider'))
        txm.set_div(div or 65536)

    def _base(self, a):
        top = a >> 28
        if top in (4, 5):
            return a & ~0x3000, (a >> 12) & 3
        return a, 0

    def now_us(self, t):
        return int(t * self.us_per_clk) + self.timer_off_us

    def read(self, a, t):
        a, alias = self._base(a)
        if self.pio0 is not None and PIO0 <= a < PIO0 + 0x1000:
            return self.pio0.read(a, t)
        if a == PIO1 + 0x004:            # FSTAT
            rxlvl = self.meter.level(t)
            v = 0
            for sm in range(4):
                if sm == self.rx_sm:
                    v |= (1 << sm) if rxlvl >= PauseMeter.DEPTH else 0
                    v |= (1 << (8 + sm)) if rxlvl == 0 else 0
                else:
                    v |= 1 << (8 + sm)
                txm = self.txs.get(sm)
                if txm is not None:
                    txn = txm.count(t)
                    v |= (1 << (16 + sm)) if txn >= txm.DEPTH else 0
                    v |= (1 << (24 + sm)) if txn == 0 else 0
                else:
                    v |= 1 << (24 + sm)
            return v
        if a == PIO1 + 0x008:            # FDEBUG
            self.meter._advance(t)
            v = 0
            if self.meter.stall:
                v |= 1 << (0 + self.rx_sm)
            if self.meter.under:
                v |= 1 << (8 + self.rx_sm)
            for sm, txm in self.txs.items():
                if txm.over:
                    v |= 1 << (16 + sm)
                if txm.stall_flag or txm.stalled(t):
                    txm.stall_flag = True
                    v |= 1 << (24 + sm)
            return v
        if a == PIO1 + 0x00c:            # FLEVEL
            rx = min(self.meter.level(t), 15)
            v = rx << (8 * self.rx_sm + 4)
            for sm, txm in self.txs.items():
                v |= min(txm.count(t), 15) << (8 * sm)
            return v
        if a == PIO1 + 0x020 + 4 * self.rx_sm:
            return self.meter.pop(t)
        if self.pwm.handles(a):
            return self.pwm.read(a, t)
        if a == SIO + 0x004:             # GPIO_IN: tag-RX pin + board-ID pins
            low = self.pin.low(t - Pin.SYNC)
            return (0 if low else (1 << self.pin_no)) | self.id_bits
        if SIO + 0x100 <= a < SIO + 0x180:   # SPINLOCKn: always free (claimed on read)
            return 1 << ((a - SIO - 0x100) >> 2)
        if a == self.intr_addr:
            s = self.intr_shift
            v = 0
            ts = t - Pin.SYNC
            if self.pin.low(ts):
                v |= 1 << s
            else:
                v |= 2 << s
            if Pin.any_in(self.pin.falls, self.edge_low_clr - Pin.SYNC, ts):
                v |= 4 << s
            if Pin.any_in(self.pin.rises, self.edge_high_clr - Pin.SYNC, ts):
                v |= 8 << s
            return v
        if a in (TIMER + 0x028, TIMER + 0x00c):
            return self.now_us(t) & 0xFFFFFFFF
        if a in (TIMER + 0x024, TIMER + 0x008):
            return (self.now_us(t) >> 32) & 0xFFFFFFFF
        if a == ADC + 0x004:             # RESULT: the latest conversion of the free-running ADC
            self.adc_reads += 1
            return self.adc_result & 0xFFF
        if a == ADC + 0x000:             # CS: READY (one conversion done, the next one running)
            return struct.unpack('<I', bytes(self.core.uc.mem_read(a, 4)))[0] | ADC_CS_READY
        if a == RESETS + 0x008:          # RESET_DONE: every block out of reset
            return 0x01FFFFFF
        return None

    def write(self, a, v, t):
        a, alias = self._base(a)
        uc = self.core.uc
        old = struct.unpack('<I', bytes(uc.mem_read(a, 4)))[0]   # hook runs before the store
        if alias:
            v = (old ^ v, old | v, old & ~v)[alias - 1] & 0xFFFFFFFF
            uc.mem_write(a, struct.pack('<I', v))
        if a in self.ctrl_watch:
            self.ctrl_log.append((t, self.ctrl_watch[a], v & 0xFFFFFFFF))
        if self.pio0 is not None and PIO0 <= a < PIO0 + 0x1000:
            self.pio0.write(a, v & 0xFFFFFFFF, t, old)
            return
        if PIO1 + 0x0d0 <= a < PIO1 + 0x0d0 + 4 * 0x18 and (a - PIO1 - 0x0d0) % 0x18 == 0 and \
                ((a - PIO1 - 0x0d0) // 0x18 in self.txs or a == PIO1 + 0x0d0 + 0x18 * self.rx_sm):
            # SMx_SHIFTCTRL: changing FJOIN_RX/FJOIN_TX clears both FIFOs of
            # the SM (pio_sm_clear_fifos toggles FJOIN_RX twice)
            if (old ^ v) & 0xC0000000:
                sm = (a - PIO1 - 0x0d0) // 0x18
                if sm in self.txs:
                    self.txs[sm].clear_fifo(t)
                else:
                    self.meter.clear_fifo(t)
        elif a == PIO1 + 0x000:          # CTRL
            new = v & 0xF
            old = self.ctrl
            rb, tb = 1 << self.rx_sm, 1 << self.tx_sm
            if (new & rb) and not (old & rb):
                self.rx_en_t = t
                self.meter.enable(t, max(1, self.R // TAG_TICKS_PER_FC))
                if self.listener:
                    self.listener.rx_enabled(t)
            if (old & rb) and not (new & rb):
                self.meter.disable(t)
            if (new & tb) and not (old & tb):
                self.tx.enable(t)
                if self.listener:
                    self.listener.tx_enabled(t)
            if (old & tb) and not (new & tb):
                rec = self.tx.disable(t)
                if rec is not None and self.listener:
                    self.listener.tx_disabled(t, rec)
            for sm, txm in self.txs.items():
                if sm == self.tx_sm:
                    continue
                b = 1 << sm
                if (new & b) and not (old & b):
                    self._decode_tx_clkdiv(sm, txm, t)
                    txm.enable(t)
                    if self.listener and hasattr(self.listener, 'sm_tx_enabled'):
                        self.listener.sm_tx_enabled(sm, t)
                if (old & b) and not (new & b):
                    rec = txm.disable(t)
                    if rec is not None and self.listener and hasattr(self.listener, 'sm_tx_disabled'):
                        self.listener.sm_tx_disabled(sm, t, rec)
            self.ctrl = new
            if alias == 0:
                uc.mem_write(a, struct.pack('<I', new))
        elif a == PIO1 + 0x008:          # FDEBUG W1C
            if v & (1 << self.rx_sm):
                self.meter.stall = False
            if v & (1 << (8 + self.rx_sm)):
                self.meter.under = False
            for sm, txm in self.txs.items():
                if v & (1 << (16 + sm)):
                    txm.over = False
                if v & (1 << (24 + sm)):
                    txm.stall_flag = False
                    if txm.stalled(t):
                        txm.stall_flag = True   # still stalled: re-asserts
        elif PIO1 + 0x010 <= a < PIO1 + 0x020 and (a - PIO1 - 0x010) // 4 in self.txs:
            self.txs[(a - PIO1 - 0x010) // 4].push(t, v)
        elif self.pwm.handles(a):
            self.pwm.write(a, v, t)
        elif a == self.intr_addr:        # W1C edge latches
            s = self.intr_shift
            if v & (4 << s):
                self.edge_low_clr = t
            if v & (8 << s):
                self.edge_high_clr = t


# ---------------------------------------------------------------- bench
def miller_pauses(bits):
    """PCD frame (framed bits, 106 kbit/s modified Miller) -> pause start
    offsets in 1/fc relative to the SOF pause, and whether the last bit is 1.
    Bit s (1-based) occupies [128 s, 128 (s + 1)); 1 = X (pause at 64),
    0 after 0 / SOF = Z (pause at 0), 0 after 1 = Y (none); EOF = logic 0."""
    p = [0]
    prev_zero = True
    for s, b in enumerate(bits, start=1):
        if b:
            p.append(128 * s + 64)
            prev_zero = False
        else:
            if prev_zero:
                p.append(128 * s)
            prev_zero = True
    if prev_zero:
        p.append(128 * (len(bits) + 1))
    return p, bool(bits) and bits[-1] == 1


def fdt_nfc(n, last_one):
    """ISO/IEC 14443-3 PCD->PICC frame delay time, 1/fc, from the end of the
    last pause to the first PICC modulation edge."""
    return 128 * n + (84 if last_one else 20)


def board_pins(elf, board):
    """Board parameters for the model: rf_board_id_t, tag-RX GPIO (from the
    ELF's rf_board_table when it has one, else the hardware.md default) and
    the GP2/GP7 level. A pre-board ELF (single compile-time map) runs as Pico only."""
    if board not in BOARDS:
        raise SimError('unknown board %r (pico | zero)' % board)
    b = dict(BOARDS[board])
    if not elf.has_board():
        if board != 'pico':
            raise SimError('%s is a single-board (pre-board) build: --board pico only' % elf.path)
        b['source'] = 'default (pre-board ELF)'
        return b
    row = elf.board_row(b['id'])
    if row is None or 'tag_rx' not in row:
        b['source'] = 'default (no rf_board_t DWARF)'
        return b
    if row.get('id', b['id']) != b['id']:
        raise SimError('rf_board_table[%d].id = %s' % (b['id'], row.get('id')))
    b['tag_rx'] = row['tag_rx']
    b['source'] = 'rf_board_table'
    return b


def board_id_probe(elf, R, gp2_high, gp7_high, timeout_s=120):
    """Run ONLY the firmware's own rf_board_init() with the given board-ID pin
    levels (an ID-pad fault, e.g. an open GP2 joint on a Zero: GP2 high, GP7
    low) -> dict(id, src, low2, low7, pulls2, pulls7, pulls3, fsel3) read back
    from RAM / the pad registers (None where the ELF lacks the symbol), or
    None for an ELF without rf_board_init. The pad and IO_BANK0 CTRL
    registers start at their RP2040 reset values (PADS GPIOn 0x56: IE,
    4 mA, pull-down, Schmitt; CTRL FUNCSEL 31 = NULL), so a pin the init
    leaves alone reads back with the reset pull-down (Zero GP3 rule,
    docs/board-design.md "Rev B6 pin map")."""
    elf = elf if isinstance(elf, Elf) else Elf(elf)
    if 'rf_board_init' not in elf.func or not elf.has_board():
        return None
    bench = TagBench(elf, R, board='pico')
    bench.per.id_bits = ((1 << BOARD_ID_PIN) if gp2_high else 0) | ((1 << BOARD_ID2_PIN) if gp7_high else 0)
    uc = bench.core.uc
    for g in range(30):
        uc.mem_write(PADS_BANK0 + 4 + 4 * g, struct.pack('<I', 0x56))
        uc.mem_write(IO_BANK0 + 8 * g + 4, struct.pack('<I', 0x1f))
    bench.core.call(elf.func['rf_board_init'], [], timeout_s=timeout_s)

    def rd(name, size):
        o = elf.obj.get(name)
        if not o:
            return None
        raw = bytes(uc.mem_read(o[0][0], size))
        return struct.unpack('<I', raw)[0] if size == 4 else raw[0]
    lay = elf.struct('rf_board_t')
    got_id = None
    if lay and 'id' in lay[1] and elf.obj.get('rf_board'):
        got_id = struct.unpack('<I', bytes(uc.mem_read(elf.obj['rf_board'][0][0] + lay[1]['id'], 4)))[0]
    def pulls(pin):   # PADS_BANK0 GPIOn: PUE bit 3, PDE bit 2 -> (pull_up, pull_down)
        v = struct.unpack('<I', bytes(uc.mem_read(PADS_BANK0 + 4 + 4 * pin, 4)))[0]
        return bool(v & 8), bool(v & 4)
    fsel3 = struct.unpack('<I', bytes(uc.mem_read(IO_BANK0 + 8 * 3 + 4, 4)))[0] & 0x1f
    return dict(id=got_id, src=rd('rf_board_src', 4), low2=rd('rf_board_id_low_samples', 1),
                low7=rd('rf_board_id2_low_samples', 1),
                pulls2=pulls(BOARD_ID_PIN), pulls7=pulls(BOARD_ID2_PIN), pulls3=pulls(3), fsel3=fsel3)


# IO_BANK0 GPIOn_CTRL of the RGB pad after rf_leds_init(): FUNCSEL 7 (PIO1),
# OUTOVER 1 (INVERT: the Rev B6 Q2 shifter inverts, hardware.md §3.6), OEOVER,
# INOVER and IRQOVER 0.
RGB_CTRL_WANT = (1 << 8) | 7


def rgb_pad_probe(elf, R, gp2_high, gp7_high, timeout_s=120):
    """Run the firmware's rf_board_init() (with the given ID levels) and
    then its rf_leds_init(), from the RP2040 pad / CTRL reset values ->
    dict(id, rgb, ctrl, other) with the selected board id, that row's RGB pin
    (rf_board_table), its IO_BANK0 CTRL after the init, and {gpio: CTRL} of
    every other pin whose CTRL left the reset value (0x1f) apart from the ID
    pins, or None for an ELF without rf_board_init / rf_leds_init / a board
    table."""
    elf = elf if isinstance(elf, Elf) else Elf(elf)
    if 'rf_board_init' not in elf.func or 'rf_leds_init' not in elf.func or not elf.has_board():
        return None
    bench = TagBench(elf, R, board='pico')
    bench.per.id_bits = ((1 << BOARD_ID_PIN) if gp2_high else 0) | ((1 << BOARD_ID2_PIN) if gp7_high else 0)
    uc = bench.core.uc
    for g in range(30):
        uc.mem_write(PADS_BANK0 + 4 + 4 * g, struct.pack('<I', 0x56))
        uc.mem_write(IO_BANK0 + 8 * g + 4, struct.pack('<I', 0x1f))
    bench.core.call(elf.func['rf_board_init'], [], timeout_s=timeout_s)
    lay = elf.struct('rf_board_t')
    if not lay or 'id' not in lay[1] or not elf.obj.get('rf_board'):
        return None
    got_id = struct.unpack('<I', bytes(uc.mem_read(elf.obj['rf_board'][0][0] + lay[1]['id'], 4)))[0]
    row = elf.board_row(got_id)
    if row is None or 'rgb' not in row:
        return None
    bench.core.call(elf.func['rf_leds_init'], [], timeout_s=timeout_s)

    def ctrl(g):
        return struct.unpack('<I', bytes(uc.mem_read(IO_BANK0 + 8 * g + 4, 4)))[0]
    other = {g: ctrl(g) for g in range(30)
             if g not in (row['rgb'], BOARD_ID_PIN, BOARD_ID2_PIN) and ctrl(g) != 0x1f}
    return dict(id=got_id, rgb=row['rgb'], ctrl=ctrl(row['rgb']), other=other)


class TagBench:
    """Runs demo14a_tag_run(session) of a tag ELF against a PCD script.

    The PCD script is a generator: it yields frame objects (attributes:
    name, bits, kind in {'fixed', 'nonfixed', 'none'}, limit_nfc) and is sent
    the decoded PICC answer (list of bits after SOF, or None) of the frame it
    yielded last. Each sent frame gets a record in self.frames:
      start/p_last/ref  clk of first pause, last pause fall, last pause end
      last_one          last PCD bit (FDT 1236 vs 1172 at n = 9)
      tx                TxSm record (en, dis, first_mod, words, underrun) or None
      answer/ans_err    decoded PICC bits / decode error
      txat              clk of the first rf_tag_tx_at entry after `ref`
      prof              {function: clk} from the frame start to TX enable (profile)
    """
    START_US = 50          # first frame after the session's RX enable
    NOANS_US = 300         # extra wait past the answer window before the next frame
    END_SLEW_US = 10

    def __init__(self, elf, R, t1_fc=28.0, flash_div=None, board='pico', tag_id=None, gap_us=100,
                 profile=False, max_sim_ms=400, elf_ratio=None, trace_irq=False):
        self.elf = elf if isinstance(elf, Elf) else Elf(elf)
        self.board = board
        self.board_info = board_pins(self.elf, board)
        pin = self.board_info['tag_rx']
        self.R = R
        self.clk_per_us = R * FC_MHZ
        self.t1 = t1_fc
        self.tag_id = tag_id
        self.gap = int(gap_us * self.clk_per_us)
        self.profile = profile
        self.max_sim = int(max_sim_ms * 1000 * self.clk_per_us)
        self.core = Core(flash_div or (4 if R == 25 else 2), trace_irq=trace_irq, bus=bus_model())
        self.core.load_elf(self.elf)
        self.per = TagPeriph(self.core, R, pin, elf_ratio=elf_ratio,
                             id_high=self.board_info['id_high'])
        self.per.listener = self
        self.core.periph = self.per
        self.core.on_event = self._event
        self.stub_calls = []
        install_sdk_stubs(self.core, self.elf, self._stub)
        self.frames = []
        self.cur = None
        self.pcd = None
        self.started = False
        self.done = False
        self.rx_enables = []
        self.st_ptr = None
        self.tb_divs = []

    # -- listener callbacks (TagPeriph)
    def rx_enabled(self, t):
        self.rx_enables.append(t)
        if not self.started:
            self.started = True
            self.core.next_event = t + int(self.START_US * self.clk_per_us)

    def tx_enabled(self, t):
        if self.cur is not None and self.profile and self.core.prof is not None:
            self.cur.setdefault('prof_raw', dict(self.core.prof))
            self.core.prof = None

    def tx_disabled(self, t, rec):
        cur = self.cur
        if cur is None:
            return
        words = rec['words']
        bits, err = decode_halves(words)
        rec['nbits'] = len(bits)
        if cur['tx'] is None:
            cur['tx'] = rec
            cur['answer'] = bits
            cur['ans_err'] = err
        else:
            cur.setdefault('extra_tx', []).append(rec)
        end_phys = rec['first_mod'] + (2 * (1 + len(bits)) + 2) * TxSm.HALF * self.R
        self.core.next_event = max(t, end_phys) + self.gap

    # -- scheduler
    def _event(self, core):
        t = core.cyc
        if self.done:
            core.next_event = float('inf')
            return
        if t > self.max_sim:
            core.err = 'simulated time limit (%d ms) exceeded' % (self.max_sim / self.clk_per_us / 1000)
            core.next_event = float('inf')
            core.stop()
            return
        if self.per.tx.en is not None:          # an answer is still on air
            core.next_event = t + int(self.END_SLEW_US * self.clk_per_us)
            return
        prev = None if self.cur is None else self.cur['answer']
        snap = self.stats()
        if self.cur is not None:
            self.cur['st_end'] = snap
        try:
            fr = next(self.pcd) if self.cur is None else self.pcd.send(prev)
        except StopIteration:
            self.done = True
            self.cur = None
            core.next_event = float('inf')
            self.per.timer_off_us += 100 * 1000 * 1000   # end the session
            return
        R = self.R
        start = t + 4 * R
        offs, last_one = miller_pauses(fr.bits)
        t1 = int(round(self.t1 * R))
        for o in offs:
            f = start + o * R
            self.per.pin.add_pause(f, f + t1)
        p_last = start + offs[-1] * R
        rec = dict(frame=fr, start=start, p_last=p_last, ref=p_last + t1, last_one=last_one,
                   npause=len(offs), tx=None, answer=None, ans_err=None, txat=None,
                   xip0=core.xip_miss_clk, stubs=[], st_start=snap, st_end=None)
        self.frames.append(rec)
        self.cur = rec
        wait = fdt_nfc(9, last_one) + (fr.limit_nfc if fr.kind == 'nonfixed' else 0)
        core.next_event = rec['ref'] + wait * R + int(self.NOANS_US * self.clk_per_us)
        if self.profile:
            core.prof = {}

    def _stub(self, name):
        self.stub_calls.append((self.core.cyc, name))
        if self.cur is not None and self.cur['tx'] is None:
            self.cur['stubs'].append(name)

    # -- firmware init, as main.c does it on hardware
    # (name, result checked): the calls main() makes before demo14a_tag_run()
    # that the tag session depends on, in main.c's order. rf_board_init()
    # comes first and reads GP2/GP7 from the model, so the board is DETECTED by
    # the firmware's own code; every hot-path cache (tag.c s_hw, carrier,
    # modulate) is then filled by the real inits. Not run: clocks, UART,
    # LEDs, host detection, DAC (not touched by the tag session).
    INIT_SEQ = (('rf_board_init', None), ('rf_carrier_init', bool), ('rf_modulate_init', None),
                ('rf_load_off', None), ('rf_metronome_init', None), ('rf_engine_init', bool),
                ('rf_tag_engine_init', bool))

    def firmware_init(self, timeout_s=120):
        e, core = self.elf, self.core
        if self.INIT_SEQ[-1][0] not in e.func:
            raise SimError('ELF lacks %s' % self.INIT_SEQ[-1][0])
        bi = self.board_info
        self.init_violations = []
        if e.has_board() and 'rf_board_init' not in e.func:
            if 'rf_board_select' not in e.func:
                raise SimError('ELF has rf_board but neither rf_board_init nor rf_board_select')
            core.call(e.func['rf_board_select'], [bi['id'], 2])   # RF_BOARD_SRC_FORCED
        for name, check in self.INIT_SEQ:
            if name not in e.func:
                if check == 'opt':
                    continue   # optional init (an image built without it)
                if name == 'rf_board_init' and e.has_board():
                    continue   # rf_board_select done above
                if name in ('rf_board_init',):
                    continue   # pre-board ELF: compile-time pins (Pico map)
                raise SimError('ELF lacks %s (init sequence of main.c)' % name)
            if name == 'rf_carrier_init':
                self._watch_carrier_pads()
            r = core.call(e.func[name], [], timeout_s=timeout_s)
            if name == 'rf_carrier_init':
                self._check_carrier_pads()
            if check is bool and (r & 0xFF) == 0:
                raise SimError('%s() returned false in the simulated init (board %s)' % (name, self.board))
            if name == 'rf_board_init':
                self._check_board()
        self.init_cyc = core.cyc

    # IO_BANK0 GPIOx_CTRL fields (RP2040 datasheet §2.19.6.1)
    CTRL_FUNCSEL_NULL = 0x1f
    CTRL_OUTOVER_LOW = 2
    CTRL_OEOVER_HIGH = 3
    CTRL_FUNC_PWM = 4

    def _watch_carrier_pads(self):
        """Trace every write to the carrier pads' CTRL during rf_carrier_init
        (pins from the ELF's rf_board_table row of this board)."""
        row = self.elf.board_row(self.board_info['id']) if self.elf.has_board() else None
        if not row or 'carrier_a' not in row or 'carrier_b' not in row:
            return
        self.carrier_pins = (row['carrier_a'], row['carrier_b'])
        self.per.ctrl_log = []
        self.per.ctrl_watch = {IO_BANK0 + 8 * g + 4: g for g in self.carrier_pins}

    def _check_carrier_pads(self):
        """rf_carrier_init must never let a carrier pad drive high: from the
        first CTRL write that routes a pad (FUNCSEL != NULL) to the end of the
        call, OUTOVER must read LOW after EVERY write (gpio_set_function()
        alone writes OUTOVER = NORMAL: the PWM output, inverted channel B
        high, reaches the pad). The pads must end routed to the PWM, OUTOVER
        LOW, OEOVER HIGH (field off, driven low)."""
        per = self.per
        if not per.ctrl_watch:
            return
        last = {}
        for t, g, v in per.ctrl_log:
            fs, ov = v & 0x1f, (v >> 8) & 3
            if fs != self.CTRL_FUNCSEL_NULL and ov != self.CTRL_OUTOVER_LOW:
                self.init_violations.append(
                    'rf_carrier_init: GP%d CTRL = 0x%04x at clk %d: routed (FUNCSEL %d) with OUTOVER %d, '
                    'not LOW (pad follows the PWM during setup)' % (g, v, t, fs, ov))
            last[g] = v
        for g in self.carrier_pins:
            v = last.get(g)
            if v is None or (v & 0x1f) != self.CTRL_FUNC_PWM or ((v >> 8) & 3) != self.CTRL_OUTOVER_LOW or \
                    ((v >> 12) & 3) != self.CTRL_OEOVER_HIGH:
                self.init_violations.append(
                    'rf_carrier_init: GP%d CTRL ends %s, want FUNCSEL PWM, OUTOVER LOW, OEOVER HIGH' % (
                        g, 'unwritten' if v is None else '0x%04x' % v))
        self.carrier_ctrl_writes = len(per.ctrl_log)
        per.ctrl_watch = {}

    def _check_board(self):
        """rf_board (RAM) after rf_board_init(): the firmware must have
        selected the requested board from the modelled GP2/GP7 levels, and
        (unless forced) as a unanimous DETECTED reading: the model's ID pins
        are ideal, so MAJORITY means one of them was not modelled / read."""
        e, uc = self.elf, self.core.uc
        lay = e.struct('rf_board_t')
        objs = e.obj.get('rf_board')
        if not lay or not objs:
            return
        size, mem = lay
        raw = bytes(uc.mem_read(objs[0][0], size))
        got_id = struct.unpack_from('<I', raw, mem['id'])[0] if 'id' in mem else None
        got_rx = raw[mem['tag_rx']] if 'tag_rx' in mem else None
        bi = self.board_info
        if got_id != bi['id'] or (got_rx is not None and got_rx != bi['tag_rx']):
            raise SimError('rf_board_init() selected board id %s (tag_rx %s), expected %s (id %d, '
                           'tag_rx %d): forced build (RF2040_BOARD)?' % (
                               got_id, got_rx, self.board, bi['id'], bi['tag_rx']))
        got_src = None
        so = e.obj.get('rf_board_src')
        if so and 'rf_board_init' in e.func:
            got_src = struct.unpack('<I', bytes(uc.mem_read(so[0][0], 4)))[0]
            if got_src == 1:   # RF_BOARD_SRC_MAJORITY: the ID pins disagreed
                raise SimError('rf_board_init() found the board-ID pins inconsistent (src MAJORITY) on the '
                               'modelled %s: GP%d/GP%d level not modelled or not read' % (
                                   self.board, BOARD_ID_PIN, BOARD_ID2_PIN))
        self.board_selected = dict(id=got_id, tag_rx=got_rx, src=got_src)

    # -- run
    def install_hooks(self):
        """The bench's firmware hooks (once; run() and app_prepare() call it)."""
        if getattr(self, '_hooked', False):
            return
        self._hooked = True
        e, core = self.elf, self.core
        app = getattr(self, 'app', None)
        need = ('rf_tag_engine_init', 'rf_tag_engine_run') + (() if app else ('demo14a_tag_run',))
        missing = [n for n in need if n not in e.func]
        if missing:
            raise SimError('ELF lacks %s (not a tag-demo build? RF2040_DEMO_TAG=ON)' % ', '.join(missing))

        def engine_run(c):
            snap_stats_at_return(self, c, UC_ARM_REG_R2, 'rf_tag_stats_t', 28)
            c.xip_flush()               # cold XIP cache per session
        core.add_hook(e.func['rf_tag_engine_run'], engine_run)

        if 'rf_tag_tx_at' in e.func:
            def tx_at(c):
                cur = self.cur
                if cur is not None and cur['txat'] is None and c.cyc > cur['ref']:
                    cur['txat'] = c.cyc
            core.add_hook(e.func['rf_tag_tx_at'], tx_at)

    def run(self, pcd, session_ms=10000, timeout_s=1800):
        e, core, uc = self.elf, self.core, self.core.uc
        self.pcd = pcd
        self.install_hooks()
        if getattr(self, 'app', None) is not None:
            app_session(self, session_ms, timeout_s)
            if not self.done:
                raise SimError('session ended before the PCD script finished (%d frames sent)' %
                               len(self.frames))
            return self.stats()

        if self.tag_id is not None:
            ids = [o for o in e.obj.get('s_id', []) if o[1] == len(self.tag_id)]
            flags = e.obj.get('s_id_set', [])
            if not ids or not flags:
                raise SimError('cannot set the tag id: s_id[%d] / s_id_set not found' % len(self.tag_id))
            uc.mem_write(ids[0][0], bytes(self.tag_id))
            uc.mem_write(flags[0][0], b'\x01')

        self.firmware_init()
        core.call(e.func['demo14a_tag_run'], [session_ms], timeout_s=timeout_s)
        if not self.done:
            raise SimError('session ended before the PCD script finished (%d frames sent)' %
                           len(self.frames))
        return self.stats()

    def stats(self):
        if self.st_ptr is None:
            return None
        layout = self.elf.struct('rf_tag_stats_t')
        names = ('frames', 'answered', 'rx_errors', 'late', 'overruns', 'width_borrowed',
                 'width_nominal')
        if layout is None:
            layout = (28, {n: 4 * i for i, n in enumerate(names)})
        size, mem = layout
        raw = stats_raw(self, size)
        return {n: struct.unpack_from('<I', raw, off)[0] for n, off in mem.items()}

    def profile_of(self, rec, top=8):
        raw = rec.get('prof_raw')
        if not raw:
            return []
        acc = {}
        for a, n in raw.items():
            f = self.elf.fname(a)
            acc[f] = acc.get(f, 0) + n
        return sorted(acc.items(), key=lambda kv: -kv[1])[:top]


class FelicaBench(TagBench):
    """Runs demo_felica_tag_run(session_ms) of a FeliCa tag ELF
    (RF2040_DEMO_TAG_FELICA; docs/m2c-felica-design.md §11, §13) against a
    FeliCa PCD script: demo -> felica_tag_engine_run -> pause words of PIO1
    SM0 -> felica_tag_dec -> felica_process -> felica_picc_halves -> PIO1 SM2.

    Air (reader -> tag): the reader's 10 % ASK Manchester (felica_pcd_levels)
    seen by the tag ENV comparator: low during every L half, so each L run is
    one dip of 160 / 320 ticks whose FALL the pause meter (PauseMeter, the
    same rf_rx_pause model as 14A: qualified falling edge, word = (interval -
    5) / 2) reports. Comparator delays edges=(fall, rise, jitter) in 1/fc:
    every fall is late by `fall`, every rise by `rise`, each +- a seeded
    uniform jitter. A dip continuing into the next frame (back-to-back, gap 0)
    is one dip.

    Air (tag -> reader): SM2's pin (TxSmFelica.segments), sampled at the
    middle of each half from the first load-on and decoded by
    felica_picc_decode (independent of the firmware's encoder).

    The PCD script is a generator of frame objects (attributes: name, body
    (wire bytes after the preamble), kind 'poll' | 'cmd' | 'none', wait_nfc
    (how long after the command end an answer may start), follow_gap_nfc
    (None, or: the next frame starts this long after this frame's command
    end, whatever the tag does)); it is sent the decoded answer packet (LEN..data
    list) of the frame it yielded last, or None. Each frame gets a record in
    self.frames:
      start / t_end / first_fall  clk of the first half, the command end
                         (contract §2.1: end of the last CRC bit, ideal air
                         time), the first dip's fall at the pin
      tx                 [TX records] whose enable lies after t_end and before
                         the next frame's t_end (rec['seg'], rec['dec'],
                         rec['first_on'])
      txat / proc        clk of the first rf_tag_tx_felica_at /
                         felica_tag_engine_process entry after the frame's
                         command end - 64/fc (and before the next frame's)
    Not modelled (README.md): IRQs (none are raised; PRIMASK is traced),
    the tag's own load modulation at its ENV comparator, the threshold
    calibration (rf_thresh_cal_tag_env is stubbed: flash, before the engine
    run, needs the DAC + 2-pole filter), field gaps.
    """
    START_US = 50
    NOANS_US = 300
    END_SLEW_US = 10
    INIT_SEQ = (('rf_board_init', None), ('rf_carrier_init', bool), ('rf_modulate_init', None),
                ('rf_load_off', None), ('rf_metronome_init', None), ('rf_engine_init', bool),
                ('felica_tag_engine_init', bool))
    FEL_SM = 2
    CAL_DUTY = 300       # what the stubbed rf_thresh_cal_tag_env() returns (not RF_THRESH_NONE)
    SCRATCH = 0x20090000

    def __init__(self, elf, R, board='pico', idm=None, gap_us=100, edges=(0.0, 0.0, 0.0), seed=1,
                 tx_half=32, tx_lead=0, max_sim_ms=800, flash_div=None):
        import random
        self.elf = elf if isinstance(elf, Elf) else Elf(elf)
        self.board = board
        self.board_info = board_pins(self.elf, board)
        self.R = R
        self.clk_per_us = R * FC_MHZ
        self.idm = idm
        self.gap = int(gap_us * self.clk_per_us)
        self.max_sim = int(max_sim_ms * 1000 * self.clk_per_us)
        self.core = Core(flash_div or (4 if R == 25 else 2), trace_irq=True, bus=bus_model())
        self.core.load_elf(self.elf)
        self.tx2 = TxSmFelica(R, tx_half, tx_lead)
        self.per = TagPeriph(self.core, R, self.board_info['tag_rx'],
                             id_high=self.board_info['id_high'], extra_tx={self.FEL_SM: self.tx2})
        self.per.listener = self
        self.core.periph = self.per
        self.core.on_event = self._event
        self.stub_calls = []
        install_sdk_stubs(self.core, self.elf, self._stub)
        self.d_fall = int(round(edges[0] * R))
        self.d_rise = int(round(edges[1] * R))
        self.jit = int(round(edges[2] * R))
        self.rng = random.Random(seed)
        self.frames = []
        self.cur = None
        self.pcd = None
        self.started = False
        self.done = False
        self.done_t = None
        self.rx_enables = []
        self.st_ptr = None
        self.engine_t0 = None
        self.engine_calls = 0
        self.cal_calls = 0
        self.sm1_enables = []
        self.orphan_tx = []
        self.planned = None        # (start clk) of a back-to-back next frame
        self.last_ideal_rise = None
        self.profile = False

    # -- listener (TagPeriph)
    def rx_enabled(self, t):
        self.rx_enables.append(t)
        if not self.started:
            self.started = True
            self.core.next_event = t + int(self.START_US * self.clk_per_us)

    def tx_enabled(self, t):
        self.sm1_enables.append(t)          # SM1 (14A TX) must stay off in FeliCa mode

    def tx_disabled(self, t, rec):
        pass

    def sm_tx_enabled(self, sm, t):
        pass

    def _frame_at(self, t, key='t_end'):
        """The last frame whose command end (key 't_cpu': command end - one
        bit) lies before t. CPU events (processing, TX call) are attributed by
        't_cpu': the decoder completes a frame on its last 1 bit's mid-bit
        edge, i.e. up to 32/fc (+ tolerance) BEFORE the ideal command end
        (O-S1.9)."""
        for rec in reversed(self.frames):
            if rec[key] <= t:
                return rec
        return None

    def sm_tx_disabled(self, sm, t, rec):
        if sm != self.FEL_SM:
            return
        seg = self.tx2.segments(rec)
        rec['seg'] = seg
        on = [a for a, b, lv in seg if lv]
        rec['first_on'] = on[0] if on else None
        hc = self.tx2.HALF * rec['div']
        halves = []
        if on:
            k = 0
            while True:
                tm = on[0] + k * hc + hc // 2
                if tm >= rec['dis']:
                    break
                lv = 0
                for a, b, x in seg:            # few hundred segments: linear is fine
                    if a <= tm < b:
                        lv = x
                        break
                halves.append(lv)
                k += 1
        rec['halves'] = halves
        rec['dec'] = felica_picc_decode(halves)
        rec['level_at_dis'] = seg[-1][2] if seg else 0
        fr = self._frame_at(rec['en'])
        if fr is None:
            self.orphan_tx.append(rec)
        else:
            fr['tx'].append(rec)
        if not self.done and self.planned is None:
            end_phys = (rec['first_on'] or rec['en']) + len(halves) * hc
            self.core.next_event = max(t, end_phys) + self.gap

    # -- air
    def _jit(self):
        return self.rng.randint(-self.jit, self.jit) if self.jit else 0

    def _add_dip(self, f_ideal, r_ideal):
        pin = self.per.pin
        if self.last_ideal_rise is not None and f_ideal <= self.last_ideal_rise:
            # the L run continues from the previous frame (back-to-back, gap 0)
            pin.rises[-1] = max(pin.rises[-1], r_ideal + self.d_rise + self._jit())
        else:
            f = f_ideal + self.d_fall + self._jit()
            r = max(f + self.R, r_ideal + self.d_rise + self._jit())
            pin.add_pause(f, r)
        self.last_ideal_rise = r_ideal

    # -- scheduler
    def _event(self, core):
        t = core.cyc
        if self.done:
            core.next_event = float('inf')
            return
        if t > self.max_sim:
            core.err = 'simulated time limit (%d ms) exceeded' % (self.max_sim / self.clk_per_us / 1000)
            core.next_event = float('inf')
            core.stop()
            return
        if self.tx2.en is not None and self.planned is None:   # an answer is still on air
            core.next_event = t + int(self.END_SLEW_US * self.clk_per_us)
            return
        prev = None
        if self.cur is not None:
            txs = self.cur['tx']
            prev = txs[0]['dec']['pkt'] if txs and txs[0]['dec'] else None
            self.cur['st_end'] = self.stats()
        try:
            fr = next(self.pcd) if self.cur is None else self.pcd.send(prev)
        except StopIteration:
            self.done = True
            self.done_t = t
            self.cur = None
            core.next_event = float('inf')
            self.per.timer_off_us += 100 * 1000 * 1000   # end the session (duration_us passed)
            return
        R = self.R
        hc = 32 * R
        start = t + 4 * R
        if self.planned is not None:
            start = max(start, self.planned)
            self.planned = None
        levels, n_cmd = felica_pcd_levels(fr.body)
        dips = felica_dips(levels)
        for a, b in dips:
            self._add_dip(start + a * hc, start + b * hc)
        t_end = start + n_cmd * hc
        rec = dict(frame=fr, start=start, t_end=t_end, t_cpu=t_end - 2 * hc, n_cmd=n_cmd, npause=len(dips),
                   first_fall=start + dips[0][0] * hc + self.d_fall if dips else None,
                   tx=[], txat=None, proc=None, st_start=self.stats(), st_end=None,
                   xip0=core.xip_miss_clk, stubs=[])
        self.frames.append(rec)
        self.cur = rec
        if fr.follow_gap_nfc is not None:
            # the next frame starts at t_end + gap whatever the tag does: fetch it
            # two bits before (its first dip may continue this frame's last one)
            self.planned = t_end + fr.follow_gap_nfc * R
            core.next_event = max(t + R, self.planned - 4 * hc)
        else:
            core.next_event = t_end + fr.wait_nfc * R + int(self.NOANS_US * self.clk_per_us)

    def _stub(self, name):
        self.stub_calls.append((self.core.cyc, name))

    # -- run
    def install_hooks(self):
        if getattr(self, '_hooked', False):
            return
        self._hooked = True
        e, core = self.elf, self.core
        demo = () if getattr(self, 'app', None) else ('demo_felica_tag_run', 'demo_felica_set_id')
        need = demo + ('felica_tag_engine_init', 'felica_tag_engine_run', 'rf_tag_tx_felica_at',
                       'rf_thresh_cal_tag_env')
        missing = [n for n in need if n not in e.func]
        if missing:
            raise SimError('ELF lacks %s (not a FeliCa tag build? RF2040_DEMO_TAG_FELICA=ON)' %
                           ', '.join(missing))

        def engine_run(c):
            snap_stats_at_return(self, c, UC_ARM_REG_R1, 'felica_tag_stats_t', 4 * len(self.STATS_NAMES))
            self.engine_t0 = c.cyc
            self.engine_calls += 1
            c.xip_flush()               # cold XIP cache per session
        core.add_hook(e.func['felica_tag_engine_run'], engine_run)

        def tx_at(c):
            fr = self._frame_at(c.cyc, 't_cpu')
            if fr is not None and fr['txat'] is None:
                fr['txat'] = c.cyc
        core.add_hook(e.func['rf_tag_tx_felica_at'], tx_at)

        if 'felica_tag_engine_process' in e.func:
            ret_hooked = set()
            pend = [None]

            def proc_ret(c):     # M3-S7a: the duration of each process call (stolen ISR time included)
                t = pend[0]
                if t is not None:
                    pend[0] = None
                    if t[1] is not None:
                        t[1]['proc_clk'] = max(t[1].get('proc_clk', 0), c.cyc - t[0])

            def proc(c):
                fr = self._frame_at(c.cyc, 't_cpu')
                if fr is not None and fr['proc'] is None:
                    fr['proc'] = c.cyc
                pend[0] = (c.cyc, fr)
                lr = c.reg(UC_ARM_REG_LR) & ~1
                if lr not in ret_hooked:
                    ret_hooked.add(lr)
                    c.add_hook(lr, proc_ret)
            core.add_hook(e.func['felica_tag_engine_process'], proc)

        def cal(c):
            self.cal_calls += 1
            c.stub_return(self.CAL_DUTY, 0)
        core.add_hook(e.func['rf_thresh_cal_tag_env'], cal)

    def run(self, pcd, session_ms=2000, timeout_s=3600):
        e, core, uc = self.elf, self.core, self.core.uc
        self.pcd = pcd
        self.install_hooks()
        if getattr(self, 'app', None) is not None:
            app_session(self, session_ms, timeout_s)
            if not self.done:
                raise SimError('session ended before the PCD script finished (%d frames sent)' %
                               len(self.frames))
            return self.stats()
        self.firmware_init()
        if self.idm is not None:
            uc.mem_write(self.SCRATCH, bytes(self.idm))
            core.call(e.func['demo_felica_set_id'], [self.SCRATCH, len(self.idm)], timeout_s=60)
        core.call(e.func['demo_felica_tag_run'], [session_ms], timeout_s=timeout_s)
        if not self.done:
            raise SimError('session ended before the PCD script finished (%d frames sent)' %
                           len(self.frames))
        return self.stats()

    STATS_NAMES = ('frames', 'crc_err', 'frame_err', 'answered', 'late', 'abandoned', 'rx_overrun',
                   'polls', 'field_resets', 'clock_catchups')

    def stats(self):
        if self.st_ptr is None:
            return None
        layout = self.elf.struct('felica_tag_stats_t')
        if layout is None:
            layout = (4 * len(self.STATS_NAMES), {n: 4 * i for i, n in enumerate(self.STATS_NAMES)})
        size, mem = layout
        raw = stats_raw(self, size)
        return {n: struct.unpack_from('<I', raw, off)[0] for n, off in mem.items()}

    def irq_stretches(self):
        """IRQ-masked stretches [(t0, t1)] inside the engine session (from
        felica_tag_engine_run's entry to the end of the script)."""
        out, t0 = [], None
        lo, hi = self.engine_t0, self.done_t
        if lo is None or hi is None:
            return out
        masked = False
        for t, m in self.core.irq_log:
            if t < lo:
                masked = m
                continue
            if t > hi:
                break
            if m and not masked:
                t0 = t
            elif masked and not m:
                out.append((t0 if t0 is not None else lo, t))
                t0 = None
            masked = m
        if masked:
            out.append((t0 if t0 is not None else lo, hi))
        return out


# ---------------------------------------------------------------- ISO 14443B (m2c-iso14b-design.md S5)
ENV_X0 = 0x7FFFFFFF               # rf_rx_env.pio RF_RX_ENV_X0 (X before an enable)
ENV_KIND_START = 0x80000000       # START word kind bit


class EnvMeter:
    """PIO0 SM2 running src/pio/rf_rx_env.pio at clk_sys / div (one SM cycle =
    one tag tick, ÷RF_TAG_ENV_CLKDIV) on the tag-RX pin (docs/m2c-iso14b-design.md
    §6.1): an EVENT model of the program's documented cycle accounting (the
    comment block of rf_rx_env.pio), cross-checked word for word and push tick
    for push tick against tests/host/pio_sim.py executing the program's real
    instruction words (check_budget.py --selftest).

    Ticks count from tick 0 = the first `idle` after the enable (the enable
    acts as R = -1); tick T samples the pad at clk t0 + T*div - SYNC (2-flop
    synchroniser), t0 = enable store + `a` clk. CLKDIV_RESTART puts tick 0 1..div
    clk after the store (not measurable here); the model takes a = div, the
    LATEST tick 0, which makes the firmware's e16 estimate (counter at tick 0)
    look the most early (rf_tag.h RF_TAG_ENV_TB_OFFSET; Iso14bBench reports
    the e16 error for every a in 1..div).
      idle: samples at I + 2m (I = R_prev + 1; A at even m, B at odd m); the
            first high sample d -> START word 0x80000000 | c, c = m/2 (A) or
            (m+1)/2 (B), R_S = R_prev + 4c + 4, pushed at R_S - 1 (visible from
            the end of that tick), event T_S = R_S - 3 (= d | d + 2);
      run:  rl = R_S + 1; samples at rl + 1 + 2m, m = 0..2g+1 (s2 / s0); the
            first high one reloads at rl' = rl + 4 + 4*floor(m/2) (the phase
            never moves); none -> END word c = (R_E - R_S - 5)/4 with R_E =
            rl + 4g + 8, pushed at R_E - 2, event T_E = R_E + 1, then idle
            with R_prev = R_E.
    RX FIFO joined, 8 deep, `push noblock`: a push into a full FIFO drops the
    word and sets RXSTALL (sticky until W1C). Lazy: words are committed only
    once their visible time has passed (pin lows added later, for later
    frames, cannot change a committed word)."""
    DEPTH = 8

    def __init__(self, pin):
        self.pin = pin
        self.en = None
        self.fifo = []
        self.stall = False
        self.under = False
        self.dropped = 0
        self.pushed = 0
        self.max_level = 0
        self.log = []            # (visible clk, word, event tick, tick-0 clk) of every committed word
        self.vis = []            # visible clk of every word in the FIFO (parallel to self.fifo)
        self.max_lat = 0         # longest visible -> popped time of a word (clk)

    def enable(self, t, div, g, a=None):
        self.en = t
        self.div = div
        self.g = g
        self.t0 = t + (div if a is None else a)
        self.Rp = -1
        self.RS = None           # tick of the open run's START (None: idle)

    def disable(self, t):
        self._advance(t)
        self.en = None

    def _first_high(self, T0, limit):
        """First tick T >= T0 with (T - T0) even whose sample is high, <= limit
        (None: unbounded); None if there is none."""
        falls, rises, div, base = self.pin.falls, self.pin.rises, self.div, self.t0 - Pin.SYNC
        T = T0
        while limit is None or T <= limit:
            c = base + T * div
            i = bisect.bisect_right(falls, c) - 1
            if i >= 0 and c < rises[i]:
                tn = -((base - rises[i]) // div)          # first tick sampling at/after the rise
                if (tn - T0) & 1:
                    tn += 1
                T = max(tn, T + 2)
                continue
            return T
        return None

    def _high_until(self, T):
        """Last tick sampling before the next fall after tick T's sample (T is
        high), or None if no fall is known."""
        base = self.t0 - Pin.SYNC
        j = bisect.bisect_right(self.pin.falls, base + T * self.div)
        if j >= len(self.pin.falls):
            return None
        return -((base - self.pin.falls[j]) // self.div) - 1

    def _push(self, vis, w, T):
        self.pushed += 1
        self.log.append((vis, w, T, self.t0))
        if len(self.fifo) >= self.DEPTH:
            self.stall = True
            self.dropped += 1
        else:
            self.fifo.append(w)
            self.vis.append(vis)
            self.max_level = max(self.max_level, len(self.fifo))

    def _advance(self, t):
        if self.en is None:
            return
        g, div = self.g, self.div
        while True:
            if self.RS is None:
                I = self.Rp + 1
                d = self._first_high(I, None)
                m = (d - I) >> 1
                if m & 1:
                    c, RS = (m + 1) >> 1, d + 5
                else:
                    c, RS = m >> 1, d + 3
                vis = self.t0 + RS * div
                if vis > t:
                    return
                self._push(vis, ENV_KIND_START | c, RS - 3)
                self.RS = RS
            else:
                rl = self.RS + 1
                while True:
                    s = self._first_high(rl + 1, rl + 4 * g + 3)
                    if s is None:
                        break
                    rl += 4 + 4 * (((s - rl - 1) >> 1) >> 1)
                    th = self._high_until(s)
                    if th is None:
                        return                            # endless run so far: no END yet
                    if rl + 1 <= th:                      # continuous high: one reload per pass
                        rl += 4 * ((th - rl - 1) // 4 + 1)
                RE = rl + 4 * g + 8
                vis = self.t0 + (RE - 1) * div
                if vis > t:
                    return
                self._push(vis, (RE - self.RS - 5) >> 2, RE + 1)
                self.Rp = RE
                self.RS = None

    def level(self, t):
        self._advance(t)
        return len(self.fifo)

    def clear_fifo(self, t):
        self._advance(t)
        self.fifo = []
        self.vis = []

    def pop(self, t):
        self._advance(t)
        if self.fifo:
            self.max_lat = max(self.max_lat, t - self.vis.pop(0))
            return self.fifo.pop(0)
        self.under = True
        return 0


def env_words_events(words, count=4, off_start=0, off_end=9):
    """rf_rx_env words -> [(kind 1 START / 0 END, prefix-sum tick)] (the word
    formula of rf_rx_env.pio, as iso14b_env_acc_step)."""
    t, out = 0, []
    for w in words:
        k = 1 if w & ENV_KIND_START else 0
        t += count * (w & 0x7FFFFFFF) + (off_start if k else off_end)
        out.append((k, t))
    return out


class Pio0Env:
    """PIO0 registers as the 14B tag env RX (rf_tag_env_rx_*, src/hal/tag.c)
    uses them, for SM `sm` (2): CTRL (enable, SM_RESTART / CLKDIV_RESTART
    strobes), FSTAT / FLEVEL / FDEBUG (RXSTALL, RXUNDER; W1C), RXF (pop), TXF
    (the X0 / g load words), SHIFTCTRL FJOIN changes (flush both FIFOs) and
    SMx_INSTR (pio_sm_exec of `pull`, `mov x, osr`, `jmp`: the re-arm). At each
    enable it checks the arm state against the program: X = RF_RX_ENV_X0, the
    OSR = g, the PC on `idle` of a loaded copy of the header's words, the
    integer CLKDIV of SMx_CLKDIV = R / 5 and EXECCTRL JMP_PIN = the board's
    tag-RX pin (problems -> self.errors). The other SMs read as idle (RX/TX
    empty); every other register stays plain memory."""
    SM_BASE, SM_STRIDE = 0x0c8, 0x18

    def __init__(self, core, meter, sm, div_want, pin_want, prog=None, listener=None):
        self.core, self.meter, self.sm = core, meter, sm
        self.div_want, self.pin_want, self.prog = div_want, pin_want, prog
        self.listener = listener
        self.ctrl = 0
        self.txq = []
        self.x = self.osr = self.pc = None
        self.errors = []
        self.enables = []          # (clk, div, g)

    def _mem(self, off):
        return struct.unpack('<I', bytes(self.core.uc.mem_read(PIO0 + off, 4)))[0]

    def read(self, a, t):
        off, sm = a - PIO0, self.sm
        if off == 0x004:                                   # FSTAT
            lvl = self.meter.level(t)
            v = 0
            for k in range(4):
                if k == sm:
                    v |= (1 << k) if lvl >= EnvMeter.DEPTH else 0
                    v |= (1 << (8 + k)) if lvl == 0 else 0
                    v |= (1 << (24 + k)) if not self.txq else 0
                else:
                    v |= (1 << (8 + k)) | (1 << (24 + k))
            return v
        if off == 0x008:                                   # FDEBUG
            self.meter._advance(t)
            return ((1 << sm) if self.meter.stall else 0) | ((1 << (8 + sm)) if self.meter.under else 0)
        if off == 0x00c:                                   # FLEVEL
            return min(self.meter.level(t), 15) << (8 * sm + 4) | min(len(self.txq), 15) << (8 * sm)
        if off == 0x020 + 4 * sm:                          # RXF
            return self.meter.pop(t)
        return None

    def _exec(self, w):
        major = w >> 13
        if major == 4 and (w & 0x80):                      # PULL
            if not self.txq:
                self.errors.append('exec pull on an empty TX FIFO (the SM would stall)')
                return
            self.osr = self.txq.pop(0)
        elif major == 5:                                   # MOV
            dst, op, src = (w >> 5) & 7, (w >> 3) & 3, w & 7
            if dst == 1 and op == 0 and src == 7:          # mov x, osr
                self.x = self.osr
            else:
                self.errors.append('exec MOV 0x%04x not modelled' % w)
        elif major == 0 and ((w >> 5) & 7) == 0:           # jmp (always)
            self.pc = w & 0x1f
        else:
            self.errors.append('exec 0x%04x not modelled' % w)

    def _check_arm(self):
        """-> (div, g) of this enable; problems appended to self.errors."""
        b = self.SM_BASE + self.SM_STRIDE * self.sm
        cd = self._mem(b)
        div, frac = cd >> 16, (cd >> 8) & 0xFF
        if frac or div != self.div_want:
            self.errors.append('PIO0 SM%d CLKDIV 0x%08x: want integer %d (RF_TAG_ENV_CLKDIV)' % (
                self.sm, cd, self.div_want))
        div = div or 65536
        jp = (self._mem(b + 4) >> 24) & 0x1F
        if jp != self.pin_want:
            self.errors.append('PIO0 SM%d JMP_PIN GP%d, want the tag-RX pin GP%d' % (self.sm, jp, self.pin_want))
        if self.x != ENV_X0:
            self.errors.append('env SM enabled with X = %s, want RF_RX_ENV_X0' % self.x)
        g = self.osr if self.osr is not None else 0
        if self.prog is not None and self.pc is not None:
            idle = self.prog['offsets']['idle']
            base = self.pc - idle
            want = []
            for w in self.prog['words']:
                want.append((w & ~0x1f) | ((w & 0x1f) + base) if (w >> 13) == 0 else w)
            got = [self._mem(0x048 + 4 * ((base + i) & 31)) & 0xFFFF for i in range(len(want))]
            if base < 0 or got != want:
                self.errors.append('PIO0 instruction memory at %d is not rf_rx_env (PC %d on `idle`)' % (
                    base, self.pc))
        elif self.prog is not None:
            self.errors.append('env SM enabled without a jmp exec (PC unknown)')
        return div, g

    def write(self, a, v, t, old):
        off, sm = a - PIO0, self.sm
        b = self.SM_BASE + self.SM_STRIDE * sm
        if off == 0x000:                                   # CTRL
            new = v & 0xF
            bit = 1 << sm
            if (new & bit) and not (self.ctrl & bit):
                div, g = self._check_arm()
                if not (v & (1 << (8 + sm))):
                    self.errors.append('env SM enabled without CLKDIV_RESTART')
                self.meter.enable(t, div, g)
                self.enables.append((t, div, g))
                if self.listener is not None:
                    self.listener.env_enabled(t)
            elif (self.ctrl & bit) and not (new & bit):
                self.meter.disable(t)
            self.ctrl = new
            # SM_RESTART / CLKDIV_RESTART are self-clearing strobes: keep only the
            # enables in the register, so the next SET/CLR-alias write (folded
            # on this value by TagPeriph) cannot inherit a stale strobe and the
            # CLKDIV_RESTART check above sees only this write's bits
            self.core.uc.mem_write(PIO0, struct.pack('<I', new))
        elif off == 0x008:                                 # FDEBUG W1C
            if v & (1 << sm):
                self.meter.stall = False
            if v & (1 << (8 + sm)):
                self.meter.under = False
        elif off == 0x010 + 4 * sm:                        # TXF
            self.txq.append(v)
        elif off == b + 8:                                 # SHIFTCTRL: FJOIN change flushes both FIFOs
            if (old ^ v) & 0xC0000000:
                self.meter.clear_fifo(t)
                self.txq = []
        elif off == b + 0x10:                              # INSTR (pio_sm_exec)
            self._exec(v & 0xFFFF)


def crc_b(data):
    """CRC_B (ISO/IEC 14443-3: CRC-16/X-25, reflected 0x8408, init 0xFFFF,
    xorout 0xFFFF) -> [low, high] as on the wire."""
    crc = 0xFFFF
    for d in data:
        crc ^= d & 0xFF
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    crc ^= 0xFFFF
    return [crc & 0xFF, crc >> 8]


def iso14b_pcd_lows(wire, sof0_nfc, sof1_nfc, egt_nfc, eof_nfc):
    """PCD -> PICC frame (ISO/IEC 14443-2/-3 Type B, 106 kbps NRZ-L, 10 % ASK,
    logic 0 = modulated = the tag comparator LOW): SOF (sof0 low, sof1 high),
    per byte start 0, 8 data bits LSB first, stop 1, then egt high; EOF low.
    -> ([(low start, low end)] in 1/fc from the SOF fall, total length = the
    EOF end, i.e. the carrier rise)."""
    lv = [(0, sof0_nfc), (1, sof1_nfc)]
    for b in wire:
        for x in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
            lv.append((x, 128))
        if egt_nfc:
            lv.append((1, egt_nfc))
    lv.append((0, eof_nfc))
    lows, t = [], 0
    for x, d in lv:
        if x == 0:
            if lows and lows[-1][1] == t:
                lows[-1][1] = t + d
            else:
                lows.append([t, t + d])
        t += d
    return [tuple(x) for x in lows], t


def iso14b_picc_decode(chips):
    """Reference decoder of a PICC -> PCD answer (ISO/IEC 14443-2 Type B: BPSK
    of the fs = fc/16 subcarrier; contract §2.2 / §7.1; written from the rules,
    independent of iso14b_picc_chips). chips = the 8/fc chip levels from the TX
    enable (1 = load on). Subcarrier period p = chips 2p, 2p+1: (1,0) = the TR1
    phase = logic 1, (0,1) = the reversed phase = logic 0, (0,0) = no
    subcarrier; anything else (a reversal inside a period) is invalid. TR1 =
    leading 1s, SOF = 0s then 1s, characters (start 0, 8 data LSB first, stop
    1, 8 periods = 1 etu per bit, every bit constant) each followed by an EGT
    (1s), EOF = a 0 run of >= 10 etu at a character position, then no
    subcarrier. -> dict(err, tr1, sof0, sof1, egt [chips per gap], eof, tail
    (load-off chips after the EOF up to the disable), tail_ok, bytes (incl.
    CRC), crc_ok, nmod (chips through the EOF), off_grid (character starts
    not a whole number of etu after the first one))."""
    r = dict(err=None, tr1=0, sof0=0, sof1=0, egt=[], eof=0, tail=0, tail_ok=False, bytes=[],
             crc_ok=False, nmod=0, off_grid=0)
    if not chips or chips[0] != 1:
        r['err'] = 'chip 0 (the first TR1 chip) is not load on'
        return r
    per = []
    for p in range(len(chips) // 2):
        per.append({(1, 0): 1, (0, 1): 0, (0, 0): None}.get((chips[2 * p], chips[2 * p + 1]), 'X'))
    n = len(per)

    def run(i, v):
        j = i
        while j < n and per[j] == v:
            j += 1
        return j
    i = run(0, 1)
    r['tr1'] = 2 * i
    j = run(i, 0)
    r['sof0'] = 2 * (j - i)
    i = j
    j = run(i, 1)
    r['sof1'] = 2 * (j - i)
    i = j
    if not r['sof0'] or not r['sof1']:
        r['err'] = 'no SOF (TR1 %d chips, then %r)' % (r['tr1'], per[i:i + 4])
        return r
    grid0 = i
    while True:
        if i + 80 > n:
            r['err'] = 'truncated at byte %d (period %d of %d)' % (len(r['bytes']), i, n)
            return r
        if all(x == 0 for x in per[i:i + 80]):
            j = run(i, 0)
            r['eof'] = 2 * (j - i)
            i = j
            break
        bits = []
        for k in range(10):
            blk = per[i + 8 * k:i + 8 * k + 8]
            if blk[0] not in (0, 1) or any(x != blk[0] for x in blk):
                r['err'] = 'byte %d bit %d: phase reversal inside the bit (off the etu grid) or no ' \
                           'subcarrier: %r' % (len(r['bytes']), k, blk)
                return r
            bits.append(blk[0])
        if bits[0] != 0 or bits[9] != 1:
            r['err'] = 'byte %d: start bit %d, stop bit %d' % (len(r['bytes']), bits[0], bits[9])
            return r
        r['bytes'].append(sum(bits[1 + k] << k for k in range(8)))
        i += 80
        j = run(i, 1)
        r['egt'].append(2 * (j - i))
        i = j
        if (i - grid0) % 8:
            r['off_grid'] += 1
    r['nmod'] = 2 * i
    rest = chips[2 * i:]
    z = 0
    while z < len(rest) and rest[z] == 0:
        z += 1
    r['tail'] = z
    r['tail_ok'] = z == len(rest)
    b = r['bytes']
    r['crc_ok'] = len(b) >= 3 and crc_b(b[:-2]) == b[-2:]
    return r


class Iso14bCardOracle:
    """iso14b_picc of the SAME ELF on a separate core (no peripherals), on a
    card built as demo_14b.c's tag_setup does: iso14b_china2_card(card, uid)
    + iso14b_picc_init(picc, card, seed). process(payload) -> (kind 0 NONE /
    1 ATQB / 2 OTHER, answer bytes without CRC, drawn slot) after prepare +
    commit(sent = an answer is due). It checks the radio path (env words ->
    decoder -> CRC -> prepare -> chips -> SM2) end to end with the same card
    logic; the state machine itself is host-tested (test_iso14b_picc.c) and
    the script adds independent CHINA_II checks."""
    BUF = 0x20090000          # scratch outside the RP2040's 264 KB (model RAM)

    def __init__(self, elf, uid, seed):
        need = ('iso14b_china2_card', 'iso14b_picc_init', 'iso14b_picc_prepare', 'iso14b_picc_commit')
        miss = [x for x in need if x not in elf.func]
        if miss:
            raise SimError('ELF lacks %s (card oracle)' % ', '.join(miss))
        self.elf = elf
        self.core = Core(4)
        self.core.load_elf(elf)
        install_sdk_stubs(self.core, elf)
        self.uid, self.card, self.picc = self.BUF, self.BUF + 0x100, self.BUF + 0x200
        self.ans, self.inp = self.BUF + 0x300, self.BUF + 0x400
        uc = self.core.uc
        uc.mem_write(self.BUF, b'\0' * 0x1000)
        uc.mem_write(self.uid, bytes(uid))
        self.core.call(elf.func['iso14b_china2_card'], [self.card, self.uid], timeout_s=60)
        self.core.call(elf.func['iso14b_picc_init'], [self.picc, self.card, seed & 0xFFFFFFFF], timeout_s=60)
        lay = elf.struct('iso14b_ans_t')
        self.ans_off = lay[1] if lay else dict(kind=0, next_state=1, len=2, slot=3, ext=4, buf=5)
        lay = elf.struct('iso14b_picc_t')
        self.picc_off = lay[1] if lay else dict(card=0, state=4, slot=5, ext=6, rng=8)

    def picc_state(self):
        raw = bytes(self.core.uc.mem_read(self.picc, 12))
        o = self.picc_off
        return dict(state=raw[o['state']], slot=raw[o['slot']], rng=struct.unpack_from('<I', raw, o['rng'])[0])

    def process(self, payload):
        uc, f = self.core.uc, self.elf.func
        uc.mem_write(self.inp, bytes(payload))
        self.core.call(f['iso14b_picc_prepare'], [self.picc, self.inp, len(payload), self.ans], timeout_s=60)
        raw = bytes(uc.mem_read(self.ans, 69))
        o = self.ans_off
        kind, n, slot = raw[o['kind']], raw[o['len']], raw[o['slot']]
        out = list(raw[o['buf']:o['buf'] + n]) if kind else None
        self.core.call(f['iso14b_picc_commit'], [self.picc, self.ans, 1 if kind else 0], timeout_s=60)
        return kind, out, slot


class Iso14bBench(FelicaBench):
    """Runs demo_14b_tag_run(session_ms) of a 14B tag ELF (RF2040_DEMO_TAG_14B;
    docs/m2c-iso14b-design.md §11, §13 S5) against a 14B PCD script: demo ->
    iso14b_tag_engine_run -> env words of PIO0 SM2 (EnvMeter) ->
    iso14b_env_acc -> iso14b_tag_dec -> CRC_B -> iso14b_picc_prepare/commit ->
    iso14b_picc_chips -> PIO1 SM2 rf_tx_chip (TxSmFelica with 8-cycle chips,
    lead from the generated header).

    Air (reader -> tag): iso14b_pcd_lows of each frame (SOF / EGT / EOF from
    `shape`), the tag ENV comparator LOW during every logic-0 stretch, high
    otherwise (the field is on for the whole session); comparator delays
    shape fall / rise / jit in 1/fc (every fall late by `fall`, every rise by
    `rise`, each +- a seeded uniform jitter <= rise: the EOF rise, the TR0
    reference, is never seen early).
    Air (tag -> reader): SM2's pin per chip (TxSmFelica.segments), sampled at
    the middle of every chip from the enable, decoded by iso14b_picc_decode.

    The PCD script yields frame objects (name, wire (payload + CRC_B), kind
    'atqb' | 'other' | 'none', wait_nfc, follow_nfc: None or the next frame
    starts follow_nfc after this frame's EOF end (kind 'none') / after the
    answer's EOF end (else)); it is sent the decoded answer (bytes without CRC)
    or None. Records per frame (self.frames): start, t_end (the PCD EOF rise
    on ideal air: the TR0 reference), t_cpu (the EOF fall: CPU events after
    it belong to the frame), first_fall, eof_nfc, tx [records with seg,
    chips, dec, first_on, eof_end], txat / txat_args (rf_tag_tx_chip_at entry
    and start16 / nchips), proc (iso14b_picc_prepare entry).
    Also measured: the e16 error of every env start (rf_tag_env_rx_start's
    return value vs the modelled counter at tick 0, for every tick-0 lag 1..div
    clk) and the per-call cycles of the decoder functions (self.calls)."""
    INIT_SEQ = (('rf_board_init', None), ('rf_carrier_init', bool), ('rf_modulate_init', None),
                ('rf_load_off', None), ('rf_metronome_init', None), ('rf_engine_init', bool),
                ('iso14b_tag_engine_init', bool))
    CHIP_SM = 2
    ENV_SM = 2
    CAL_DUTY = 300       # what the stubbed rf_thresh_cal_tag_env_14b() returns (not RF_THRESH_NONE)
    SCRATCH = 0x20090000
    MEASURE = ('iso14b_tag_dec_edge', 'iso14b_tag_dec_idle', 'iso14b_env_acc_step')
    STATS_NAMES = ('frames', 'crc_err', 'frame_err', 'answered', 'late', 'rx_overrun', 'field_resets',
                   'atqb', 'ignored', 'clock_catchups')

    def __init__(self, elf, R, board='pico', uid=None, gap_us=200, shape=None, seed=1, chip_cycles=8,
                 chip_lead=0, env_prog=None, max_sim_ms=600, flash_div=None):
        import random
        self.elf = elf if isinstance(elf, Elf) else Elf(elf)
        self.board = board
        self.board_info = board_pins(self.elf, board)
        self.R = R
        self.clk_per_us = R * FC_MHZ
        self.uid = uid
        self.gap = int(gap_us * self.clk_per_us)
        self.max_sim = int(max_sim_ms * 1000 * self.clk_per_us)
        self.shape = dict(sof0=1280, sof1=256, egt=0, eof=1280, fall=0.0, rise=0.0, jit=0.0)
        self.shape.update(shape or {})
        self.core = Core(flash_div or (4 if R == 25 else 2), trace_irq=True, bus=bus_model())
        self.core.load_elf(self.elf)
        self.tx2 = TxSmFelica(R, chip_cycles, chip_lead)
        self.chip_clk = chip_cycles * R
        self.per = TagPeriph(self.core, R, self.board_info['tag_rx'],
                             id_high=self.board_info['id_high'], extra_tx={self.CHIP_SM: self.tx2})
        self.per.listener = self
        self.env = EnvMeter(self.per.pin)
        self.pio0 = Pio0Env(self.core, self.env, self.ENV_SM, max(1, R // TAG_TICKS_PER_FC),
                            self.board_info['tag_rx'], prog=env_prog, listener=self)
        self.per.pio0 = self.pio0
        self.core.periph = self.per
        self.core.on_event = self._event
        self.stub_calls = []
        install_sdk_stubs(self.core, self.elf, self._stub)
        sh = self.shape
        self.d_fall = int(round(sh['fall'] * R))
        self.d_rise = int(round(sh['rise'] * R))
        self.jit = int(round(sh['jit'] * R))
        self.rng = random.Random(seed)
        self.frames = []
        self.cur = None
        self.pcd = None
        self.started = False
        self.done = False
        self.done_t = None
        self.rx_enables = []         # PIO1 SM0 (pause meter): must stay off in 14B mode
        self.env_enables = []
        self.st_ptr = None
        self.engine_t0 = None
        self.engine_calls = 0
        self.cal_calls = 0
        self.sm1_enables = []
        self.orphan_tx = []
        self.planned = None
        self.fw_picc = None          # firmware picc (state, slot, rng) at the engine entry
        self.env_starts = []         # dict(t_en, ctr (by tick-0 lag a = 1..div), e16)
        self.calls = {n: [] for n in self.MEASURE}
        self._ret = {}
        self.profile = False

    # -- listener (TagPeriph / Pio0Env)
    def rx_enabled(self, t):
        self.rx_enables.append(t)            # the pause meter must not run in 14B mode

    def env_enabled(self, t):
        self.env_enables.append(t)
        div = self.env.div
        sl = self._tb_slice(t)
        ctr = [None if sl is None else self.per.pwm._ctr(self.per.pwm.s[sl], t + a) for a in range(1, div + 1)]
        self.env_starts.append(dict(t_en=t, ctr=ctr, e16=None))
        if not self.started:
            self.started = True
            self.core.next_event = t + int(self.START_US * self.clk_per_us)

    def _tb_slice(self, t):
        """The tag time base: the PWM slice last enabled at ÷R/5 before t."""
        want = max(1, self.R // TAG_TICKS_PER_FC)
        for tt, sl, div in reversed(self.per.pwm.enabled_log):
            if tt <= t and div == want and self.per.pwm.s[sl]['en'] is not None:
                return sl
        return None

    def sm_tx_disabled(self, sm, t, rec):
        if sm != self.CHIP_SM:
            return
        seg = self.tx2.segments(rec)
        rec['seg'] = seg
        cc = self.tx2.HALF * rec['div']
        first = (rec['pulls'][0] if rec['pulls'] else rec['en']) + self.tx2.LEAD * rec['div']
        chips = []
        k, si = 0, 0
        while True:
            tm = first + k * cc + cc // 2
            if tm >= rec['dis']:
                break
            while si < len(seg) and seg[si][1] <= tm:
                si += 1
            chips.append(seg[si][2] if si < len(seg) and seg[si][0] <= tm else 0)
            k += 1
        rec['first'] = first
        rec['chips'] = chips
        on = [a for a, b, lv in seg if lv]
        rec['first_on'] = on[0] if on else None
        rec['dec'] = iso14b_picc_decode(chips)
        rec['eof_end'] = first + rec['dec']['nmod'] * cc
        rec['level_at_dis'] = seg[-1][2] if seg else 0
        fr = self._frame_at(rec['en'], 't_cpu')
        if fr is None:
            self.orphan_tx.append(rec)
        else:
            fr['tx'].append(rec)
        if not self.done and self.planned is None:
            end = rec['eof_end'] if rec['dec']['nmod'] else t
            ff = fr['frame'].follow_nfc if fr is not None else None
            if ff is not None:
                self.planned = end + ff * self.R
                self.core.next_event = max(t + self.R, self.planned - 4 * self.R)
            else:
                self.core.next_event = max(t, end) + self.gap

    # -- air
    def _add_low(self, f_ideal, r_ideal):
        f = f_ideal + self.d_fall + self._jit()
        r = max(f + self.R, r_ideal + self.d_rise + self._jit())
        self.per.pin.add_pause(f, r)
        return f, r

    # -- scheduler
    def _event(self, core):
        t = core.cyc
        if self.done:
            core.next_event = float('inf')
            return
        if t > self.max_sim:
            core.err = 'simulated time limit (%d ms) exceeded' % (self.max_sim / self.clk_per_us / 1000)
            core.next_event = float('inf')
            core.stop()
            return
        if self.tx2.en is not None and self.planned is None:   # an answer is still on air
            core.next_event = t + int(self.END_SLEW_US * self.clk_per_us)
            return
        prev = None
        if self.cur is not None:
            txs = self.cur['tx']
            if txs and txs[0]['dec']['bytes'] and txs[0]['dec']['err'] is None:
                prev = txs[0]['dec']['bytes'][:-2]
            self.cur['st_end'] = self.stats()
        try:
            fr = next(self.pcd) if self.cur is None else self.pcd.send(prev)
        except StopIteration:
            self.done = True
            self.done_t = t
            self.cur = None
            core.next_event = float('inf')
            self.per.timer_off_us += 100 * 1000 * 1000   # end the session (duration_us passed)
            return
        R, sh = self.R, self.shape
        start = t + 4 * R
        if self.planned is not None:
            start = max(start, self.planned)
            self.planned = None
        lows, total = iso14b_pcd_lows(fr.wire, sh['sof0'], sh['sof1'], sh['egt'], sh['eof'])
        first_fall = None
        for a, b in lows:
            f, _ = self._add_low(start + a * R, start + b * R)
            if first_fall is None:
                first_fall = f
        t_end = start + total * R
        rec = dict(frame=fr, start=start, t_end=t_end, t_cpu=t_end - sh['eof'] * R, eof_nfc=sh['eof'],
                   npause=len(lows), first_fall=first_fall, tx=[], txat=None, txat_args=None, proc=None,
                   st_start=self.stats(), st_end=None, xip0=core.xip_miss_clk, stubs=[])
        self.frames.append(rec)
        self.cur = rec
        if fr.follow_nfc is not None and fr.kind == 'none':
            self.planned = t_end + fr.follow_nfc * R
            core.next_event = max(t + R, self.planned - 4 * R)
        else:
            core.next_event = t_end + fr.wait_nfc * R + int(self.NOANS_US * self.clk_per_us)

    # -- per-call cycles (entry -> return; the BL and the argument set-up excluded)
    def _measure(self, name):
        core, e = self.core, self.elf
        a = e.func[name]
        out = self.calls[name]

        def entry(c):
            lr = c.reg(UC_ARM_REG_LR) & ~1
            t0 = c.cyc - c.icache[a][0]
            sp = c.reg(UC_ARM_REG_SP)
            pend = self._ret.get(lr)
            if pend is None:
                pend = self._ret[lr] = []

                def ret(c2, lr=lr):
                    p = self._ret[lr]
                    if p and c2.reg(UC_ARM_REG_SP) == p[-1][2]:
                        nm, s0, _, i0 = p.pop()
                        # CPU of the call: an injected timer ISR taken inside it is not the decoder's
                        self.calls[nm].append(c2.cyc - c2.icache[lr][0] - s0 - (c2.isr_clk - i0))
                core.add_hook(lr, ret)
            pend.append((name, t0, sp, c.isr_clk))
        core.add_hook(a, entry)

    # -- run
    def install_hooks(self):
        if getattr(self, '_hooked', False):
            return
        self._hooked = True
        e, core = self.elf, self.core
        demo = () if getattr(self, 'app', None) else ('demo_14b_tag_run', 'demo_14b_set_id')
        need = demo + ('iso14b_tag_engine_init', 'iso14b_tag_engine_run', 'rf_tag_tx_chip_at',
                       'rf_thresh_cal_tag_env_14b', 'rf_tag_env_rx_start') + self.MEASURE
        missing = [n for n in need if n not in e.func]
        if missing:
            raise SimError('ELF lacks %s (not a 14B tag build? RF2040_DEMO_TAG_14B=ON)' % ', '.join(missing))

        def engine_run(c):
            snap_stats_at_return(self, c, UC_ARM_REG_R2, 'iso14b_tag_stats_t', 4 * len(self.STATS_NAMES))
            self.engine_t0 = c.cyc
            self.engine_calls += 1
            p = c.reg(UC_ARM_REG_R0)
            raw = bytes(c.uc.mem_read(p, 12))
            lay = e.struct('iso14b_picc_t')
            o = lay[1] if lay else dict(state=4, slot=5, rng=8)
            self.fw_picc = dict(state=raw[o['state']], slot=raw[o['slot']],
                                rng=struct.unpack_from('<I', raw, o['rng'])[0])
            c.xip_flush()               # cold XIP cache per session
        core.add_hook(e.func['iso14b_tag_engine_run'], engine_run)

        def tx_at(c):
            fr = self._frame_at(c.cyc, 't_cpu')
            if fr is not None and fr['txat'] is None:
                fr['txat'] = c.cyc
                fr['txat_args'] = (c.reg(UC_ARM_REG_R0) & 0xFFFF, c.reg(UC_ARM_REG_R2))
        core.add_hook(e.func['rf_tag_tx_chip_at'], tx_at)

        if 'iso14b_picc_prepare' in e.func:
            def proc(c):
                fr = self._frame_at(c.cyc, 't_cpu')
                if fr is not None and fr['proc'] is None:
                    fr['proc'] = c.cyc
            core.add_hook(e.func['iso14b_picc_prepare'], proc)

        def cal(c):
            self.cal_calls += 1
            c.stub_return(self.CAL_DUTY, 0)
        core.add_hook(e.func['rf_thresh_cal_tag_env_14b'], cal)

        # e16 of every env start: rf_tag_env_rx_start's return value
        ea = e.func['rf_tag_env_rx_start']
        hooked = set()

        def env_start(c):
            lr = c.reg(UC_ARM_REG_LR) & ~1
            n = len(self.env_starts)
            if lr not in hooked:
                hooked.add(lr)

                def ret(c2):
                    for s in reversed(self.env_starts):
                        if s['e16'] is None:
                            s['e16'] = c2.reg(UC_ARM_REG_R0) & 0xFFFF
                        break
                core.add_hook(lr, ret)
        core.add_hook(ea, env_start)
        for name in self.MEASURE:
            self._measure(name)

    def run(self, pcd, session_ms=2000, timeout_s=3600):
        e, core, uc = self.elf, self.core, self.core.uc
        self.pcd = pcd
        self.install_hooks()
        if getattr(self, 'app', None) is not None:
            app_session(self, session_ms, timeout_s)
            if not self.done:
                raise SimError('session ended before the PCD script finished (%d frames sent)' %
                               len(self.frames))
            return self.stats()
        self.firmware_init()
        if self.uid is not None:
            uc.mem_write(self.SCRATCH, bytes(self.uid))
            core.call(e.func['demo_14b_set_id'], [self.SCRATCH, len(self.uid)], timeout_s=60)
        core.call(e.func['demo_14b_tag_run'], [session_ms], timeout_s=timeout_s)
        if not self.done:
            raise SimError('session ended before the PCD script finished (%d frames sent)' %
                           len(self.frames))
        return self.stats()

    def stats(self):
        if self.st_ptr is None:
            return None
        layout = self.elf.struct('iso14b_tag_stats_t')
        if layout is None:
            layout = (4 * len(self.STATS_NAMES), {n: 4 * i for i, n in enumerate(self.STATS_NAMES)})
        size, mem = layout
        raw = stats_raw(self, size)
        return {n: struct.unpack_from('<I', raw, off)[0] for n, off in mem.items()}


# ---------------------------------------------------------------- ISO 15693 (m2c-iso15693-design.md S5)
I15_SOF2_NFC = {4: 640, 256: 896}     # second SOF pause fall after the first (1-of-4 / 1-of-256)


def iso15693_vcd_falls(wire, coding):
    """VCD -> VICC frame (ISO/IEC 15693-2; contract §2.2):
    the pause FALL offsets in 1/fc from the first SOF fall, the EOF fall last.
    SOF: pauses at 0 and 640 (1-of-4) | 896 (1-of-256), data from 1024/fc.
    1-of-4: per byte 4 symbols of 1024/fc, least significant pair first, value
    v -> pause at 256 v + 128 in its symbol; 1-of-256: one 65536/fc symbol per
    byte, value k -> pause at 256 k + 128; EOF: pause 256/fc after the last
    symbol. coding 4 | 256."""
    falls = [0, I15_SOF2_NFC[coding]]
    t = 1024
    for b in wire:
        if coding == 4:
            for k in range(4):
                falls.append(t + 256 * ((b >> (2 * k)) & 3) + 128)
                t += 1024
        else:
            falls.append(t + 256 * (b & 0xFF) + 128)
            t += 65536
    falls.append(t + 256)
    return falls


def iso15693_vicc_decode(chips, low=False):
    """Reference decoder of a VICC -> VCD answer (ISO/IEC 15693-2, one
    subcarrier fs = fc/32, Manchester; contract §2.2 / §7.1, written from the
    rules, independent of iso15693_vicc_chips). chips = the 16/fc chip levels
    from the first chip (1 = load on; chip 0 = the start of the SOF's
    unmodulated prefix = t1). Period p = chips 2p, 2p+1: (1, 0) = one fs
    pulse, (0, 0) = no subcarrier, anything else is invalid. m = 1 (high rate)
    | 4 (low rate). SOF = 24m unmodulated + 24m pulses + 8m unmodulated + 8m
    pulses (the logic-1 half pair); data bits LSB first, 0 = 8m pulses + 8m
    unmodulated, 1 = 8m unmodulated + 8m pulses; EOF at a byte boundary = 8m
    pulses + 8m unmodulated + 24m pulses; then load off to the end (the EOF's
    trailing 24m unmodulated periods are the tail). -> dict(err, prefix
    (unmodulated chips before the first pulse), bytes (incl. CRC), crc_ok,
    nmod (chips through the EOF's last pulse), tail (load-off chips after it
    up to the disable), tail_ok, m)."""
    m = 4 if low else 1
    r = dict(err=None, prefix=0, bytes=[], crc_ok=False, nmod=0, tail=0, tail_ok=False, m=m)
    per = []
    for p in range(len(chips) // 2):
        per.append({(1, 0): 1, (0, 0): 0}.get((chips[2 * p], chips[2 * p + 1]), None))
    n = len(per)

    def run(i, k, v):
        return i + k <= n and all(x == v for x in per[i:i + k])
    z = 0
    while z < n and per[z] == 0:
        z += 1
    r['prefix'] = 2 * z
    if not (run(0, 24 * m, 0) and run(24 * m, 24 * m, 1) and run(48 * m, 8 * m, 0) and run(56 * m, 8 * m, 1)):
        r['err'] = 'SOF: want %d unmodulated, %d pulses, %d unmodulated, %d pulses (periods): %s' % (
            24 * m, 24 * m, 8 * m, 8 * m, ''.join('.' if x is None else str(x) for x in per[:64 * m + 8]))
        return r
    i = 64 * m
    h = 8 * m
    while True:
        if run(i, h, 1) and run(i + h, h, 0) and run(i + 2 * h, 3 * h, 1):
            i += 5 * h
            break
        v = 0
        for k in range(8):
            a, b = i + 2 * h * k, i + 2 * h * k + h
            if run(a, h, 1) and run(b, h, 0):
                bit = 0
            elif run(a, h, 0) and run(b, h, 1):
                bit = 1
            else:
                r['err'] = 'byte %d bit %d: not 8m pulses + 8m unmodulated or the reverse (period %d of %d)' % (
                    len(r['bytes']), k, a, n)
                return r
            v |= bit << k
        r['bytes'].append(v)
        i += 16 * h
        if len(r['bytes']) > 400:
            r['err'] = 'no EOF'
            return r
    r['nmod'] = 2 * i
    rest = chips[2 * i:]
    t = 0
    while t < len(rest) and rest[t] == 0:
        t += 1
    r['tail'] = t
    r['tail_ok'] = t == len(rest)
    b = r['bytes']
    r['crc_ok'] = len(b) >= 3 and crc_b(b[:-2]) == b[-2:]
    return r


class Iso15693CardOracle:
    """iso15693_vicc of the SAME ELF on a separate core (no peripherals), on a
    card built as demo_15693.c's tag_setup does: iso15693_generic_card(card,
    mem, fid) + iso15693_vicc_init(v, card). process(payload) -> (kind 0 NONE /
    1 NOW / 2 ON_EOF, answer bytes without CRC or None, low_rate, ign) after
    prepare + commit(sent = kind NOW), as the engine does for a good-CRC frame;
    eof() the same through prepare_eof / commit_eof (a lone EOF);
    frame_error() for a bad CRC. patch(nblocks, bsize, mem) re-points the card
    at another memory image (the bench applies the same patch to the
    firmware's card). The state machine itself is host-tested
    (test_iso15693_vicc.c); the script adds independent facts."""
    BUF = 0x20090000          # scratch outside the RP2040's 264 KB (model RAM)

    def __init__(self, elf, fid, card=None):
        need = ('iso15693_vicc_init', 'iso15693_vicc_prepare', 'iso15693_vicc_commit',
                'iso15693_vicc_prepare_eof', 'iso15693_vicc_commit_eof', 'iso15693_vicc_frame_error') + (
                    ('iso15693_generic_card',) if card is None else ())
        miss = [x for x in need if x not in elf.func]
        if miss:
            raise SimError('ELF lacks %s (card oracle)' % ', '.join(miss))
        self.elf = elf
        self.core = Core(4)
        self.core.load_elf(elf)
        install_sdk_stubs(self.core, elf)
        B = self.BUF
        self.fid, self.card, self.v, self.ans, self.inp, self.mem = B, B + 0x100, B + 0x200, B + 0x300, \
            B + 0x500, B + 0x600
        uc = self.core.uc
        uc.mem_write(B, b'\0' * 0x1000)
        uc.mem_write(self.fid, bytes(fid))
        lay = elf.struct('iso15693_card_t')
        self.card_lay = lay if lay else (40, dict(uid=0, dsfid=8, afi=9, ic_ref=10, nblocks=11, bsize=12, mem=28))
        if card is None:
            self.core.call(elf.func['iso15693_generic_card'], [self.card, self.mem, self.fid], timeout_s=60)
        else:
            # the app ELF (M3 S1c): the same card written field by field (m0sim.app_generic15693); the
            # zeroed struct keeps every lock / on_custom / ctx at 0 as iso15693_generic_card does
            if not lay:
                raise SimError('oracle: no iso15693_card_t DWARF layout for a field-built card')
            o = lay[1]
            uc.mem_write(self.card + o['uid'], bytes(card['uid']))
            for k in ('dsfid', 'afi', 'ic_ref', 'nblocks', 'bsize'):
                uc.mem_write(self.card + o[k], bytes([card[k]]))
            uc.mem_write(self.mem, bytes(card['mem']))
            uc.mem_write(self.card + o['mem'], struct.pack('<I', self.mem))
        ok = self.core.call(elf.func['iso15693_vicc_init'], [self.v, self.card], timeout_s=60) & 0xFF
        if not ok:
            raise SimError('oracle: iso15693_vicc_init rejected the generic card')
        lay = elf.struct('iso15693_ans_t')
        self.ans_off = lay[1] if lay else dict(kind=0, low_rate=1, next_state=2, ign=3, len=12, buf=14)
        lay = elf.struct('iso15693_vicc_t')
        self.vicc_off = lay[1] if lay else dict(card=0, state=4, inv_slot=5, inv_cur=6)

    def card_bytes(self):
        return bytes(self.core.uc.mem_read(self.card, self.card_lay[0]))

    def card_info(self):
        raw, o = self.card_bytes(), self.card_lay[1]
        mem = struct.unpack_from('<I', raw, o['mem'])[0]
        nb, bs = raw[o['nblocks']], raw[o['bsize']]
        return dict(uid=list(raw[o['uid']:o['uid'] + 8]), nblocks=nb, bsize=bs,
                    mem=bytes(self.core.uc.mem_read(mem, nb * bs)))

    def state(self):
        raw, o = bytes(self.core.uc.mem_read(self.v, 16)), self.vicc_off
        return dict(state=raw[o['state']], inv_slot=raw[o['inv_slot']])

    def _ans(self):
        raw = bytes(self.core.uc.mem_read(self.ans, 180))
        o = self.ans_off
        kind, low, ign = raw[o['kind']], raw[o['low_rate']], raw[o['ign']]
        n = struct.unpack_from('<H', raw, o['len'])[0]
        return kind, (list(raw[o['buf']:o['buf'] + n]) if kind else None), low, ign

    def process(self, payload):
        uc, f = self.core.uc, self.elf.func
        uc.mem_write(self.inp, bytes(payload))
        self.core.call(f['iso15693_vicc_prepare'], [self.v, self.inp, len(payload), self.ans], timeout_s=60)
        out = self._ans()
        self.core.call(f['iso15693_vicc_commit'], [self.v, self.inp, len(payload), self.ans,
                                                   1 if out[0] == 1 else 0], timeout_s=60)
        return out

    def eof(self):
        f = self.elf.func
        self.core.call(f['iso15693_vicc_prepare_eof'], [self.v, self.ans], timeout_s=60)
        out = self._ans()
        self.core.call(f['iso15693_vicc_commit_eof'], [self.v, self.ans, 1 if out[0] == 1 else 0], timeout_s=60)
        return out

    def frame_error(self):
        self.core.call(self.elf.func['iso15693_vicc_frame_error'], [self.v], timeout_s=60)

    def patch(self, nblocks, bsize, mem):
        o = self.card_lay[1]
        uc = self.core.uc
        addr = self.BUF + 0x800
        uc.mem_write(addr, bytes(mem))
        uc.mem_write(self.card + o['nblocks'], bytes([nblocks]))
        uc.mem_write(self.card + o['bsize'], bytes([bsize]))
        uc.mem_write(self.card + o['mem'], struct.pack('<I', addr))


class Iso15693Bench(Iso14bBench):
    """Runs demo_15693_tag_run(session_ms) of a 15693 tag ELF
    (RF2040_DEMO_TAG_15693; docs/m2c-iso15693-design.md §11, §13 S5) against a
    VCD script: demo -> iso15693_tag_engine_run -> env words of PIO0 SM2
    (EnvMeter + Pio0Env, the 14B models) -> rf_env_acc -> iso15693_tag_dec ->
    CRC -> iso15693_vicc_prepare/_commit (+ _eof) -> iso15693_vicc_chips ->
    PIO1 SM2 rf_tx_chip at the CLKDIV the firmware wrote (TagPeriph decodes it
    at every enable: 2R = 16/fc chips).

    Air (VCD -> VICC): iso15693_vcd_falls of each frame (1-of-4 or 1-of-256)
    or a lone EOF pause; the tag ENV comparator low during every pause
    (`pause` /fc wide on the air), its crossings late by `fall` / `rise` /fc
    +- a seeded jitter <= rise (the EOF rise, the t1 reference, is never seen
    before the air rise); `ripple` adds the 10 % ASK comparator chatter: one
    short high (4..30 ticks) inside the low 2..20 ticks after the fall
    crossing and one 2..20 ticks before the rise crossing (O-S3.5: the rise
    START moves early by up to the high + its distance).
    Air (VICC -> VCD): SM2's pin sampled mid-chip from the first pull,
    decoded by iso15693_vicc_decode at the oracle's data rate.

    Frames (self.frames): start, t_end (the VCD EOF pause end on the air: the
    t1 reference), t_cpu (the EOF fall: CPU events after it belong to the
    frame), eof_fall_pin / eof_rise_pin (the comparator's EOF low), first_fall,
    tx [records: seg, chips, dec, first, first_on, eof_end], txat / txat_args
    (rf_tag_tx_chip16_at entry, start16 / nchips), proc (the first
    iso15693_vicc_prepare / _prepare_eof entry). Scheduling: after an answer
    the next frame's first pause falls `next_nfc` (default t2 = 4192/fc)
    after the answer's EOF end; after a silent frame `next_nfc` (default t3 =
    6432/fc) after its EOF rise. A frame may carry `patch` = (nblocks, bsize,
    mem): the firmware's card (v->card, captured at the engine entry) is
    re-pointed at that image in model RAM before the frame (the oracle does
    the same) - used for the 162-byte (TX_MAX + CRC) answer the 28 x 4 B
    generic card cannot produce."""
    INIT_SEQ = (('rf_board_init', None), ('rf_carrier_init', bool), ('rf_modulate_init', None),
                ('rf_load_off', None), ('rf_metronome_init', None), ('rf_engine_init', bool),
                ('iso15693_tag_engine_init', bool))
    MEASURE = ('iso15693_tag_dec_edge', 'iso15693_tag_dec_idle')
    TIMED = ('iso15693_vicc_prepare', 'iso15693_vicc_prepare_eof', 'iso15693_vicc_chips', 'iso14b_crc_append',
             'iso14b_crc_ok')
    STATS_NAMES = ('frames', 'lone_eofs', 'crc_err', 'frame_err', 'answered', 'late', 'rx_overrun',
                   'field_resets', 'dual_sub', 'low_rate', 'coding256', 'ignored', 'too_long', 'clock_catchups',
                   'clock_gaps')
    PATCH_MEM = 0x200a0000     # model RAM outside the RP2040's 264 KB: a patched card's memory
    T1_WAIT_NFC = 4384 + 256   # no TX enabled this long after the EOF rise: silent

    def __init__(self, elf, R, board='pico', fid=None, shape=None, seed=1, chip_cycles=8, chip_lead=0,
                 env_prog=None, max_sim_ms=1500, flash_div=None, t2_nfc=4192, t3_nfc=6432):
        sh = dict(pause=128.0, fall=0.0, rise=0.0, jit=0.0, ripple=0)
        sh.update(shape or {})
        Iso14bBench.__init__(self, elf, R, board=board, uid=None, gap_us=0, shape=sh, seed=seed,
                             chip_cycles=chip_cycles, chip_lead=chip_lead, env_prog=env_prog,
                             max_sim_ms=max_sim_ms, flash_div=flash_div)
        self.shape = sh
        self.fid = fid
        self.t2_nfc, self.t3_nfc = t2_nfc, t3_nfc
        self.fw_card = None          # firmware card address (v->card at the engine entry)
        self.fw_card_raw = None      # its bytes + memory at the engine entry
        self.timed = {n: [] for n in self.TIMED}   # (entry clk, clk) per call
        self.calls_t = {n: [] for n in self.MEASURE}

    # -- per-call cycles with the entry time (entry -> return)
    def _measure(self, name, store=None):
        core, e = self.core, self.elf
        a = e.func[name]
        out = self.timed[name] if store is None else store

        def entry(c):
            lr = c.reg(UC_ARM_REG_LR) & ~1
            t0 = c.cyc - c.icache[a][0]
            sp = c.reg(UC_ARM_REG_SP)
            pend = self._ret.get(lr)
            if pend is None:
                pend = self._ret[lr] = []

                def ret(c2, lr=lr):
                    p = self._ret[lr]
                    if p and c2.reg(UC_ARM_REG_SP) == p[-1][2]:
                        nm, s0, _, lst, i0 = p.pop()
                        d = c2.cyc - c2.icache[lr][0] - s0 - (c2.isr_clk - i0)   # minus injected ISR time
                        lst.append((s0, d))
                        if nm in self.calls:
                            self.calls[nm].append(d)
                core.add_hook(lr, ret)
            pend.append((name, t0, sp, out, c.isr_clk))
        core.add_hook(a, entry)

    def sm_tx_disabled(self, sm, t, rec):
        if sm != self.CHIP_SM:
            return
        seg = self.tx2.segments(rec)
        rec['seg'] = seg
        cc = self.tx2.HALF * rec['div']
        first = (rec['pulls'][0] if rec['pulls'] else rec['en']) + self.tx2.LEAD * rec['div']
        chips = []
        k, si = 0, 0
        while True:
            tm = first + k * cc + cc // 2
            if tm >= rec['dis']:
                break
            while si < len(seg) and seg[si][1] <= tm:
                si += 1
            chips.append(seg[si][2] if si < len(seg) and seg[si][0] <= tm else 0)
            k += 1
        rec['first'] = first
        rec['chip_clk'] = cc
        rec['chips'] = chips
        on = [a for a, b, lv in seg if lv]
        rec['first_on'] = on[0] if on else None
        rec['seg_bounds_off'] = sum(1 for a, b, lv in seg if (a - first) % cc and a > first)
        fr = self._frame_at(rec['en'], 't_cpu')
        low = bool(fr is not None and fr['frame'].low)
        rec['dec'] = iso15693_vicc_decode(chips, low)
        rec['eof_end'] = first + rec['dec']['nmod'] * cc
        rec['level_at_dis'] = seg[-1][2] if seg else 0
        if fr is None:
            self.orphan_tx.append(rec)
        else:
            fr['tx'].append(rec)
        if not self.done:
            end = rec['eof_end'] if rec['dec']['nmod'] else t
            gap = fr['frame'].next_nfc if fr is not None and fr['frame'].next_nfc is not None else self.t2_nfc
            self.planned = end + gap * self.R
            self.core.next_event = max(t + self.R, self.planned - 4 * self.R)

    # -- air
    def _ticks(self, lo, hi):
        """a seeded whole number of tag ticks in lo..hi, in clk"""
        return self.rng.randint(lo, hi) * max(1, self.R // TAG_TICKS_PER_FC)

    def _add_pause(self, f_ideal, r_ideal):
        f = f_ideal + self.d_fall + self._jit()
        r = max(f + self.R, r_ideal + self.d_rise + self._jit())
        pin = self.per.pin
        if self.shape['ripple']:
            a = f + self._ticks(2, 20)
            ah = a + self._ticks(4, 30)
            b = r - self._ticks(2, 20)
            bh = b - self._ticks(4, 30)
            if ah < bh:
                pin.add_pause(f, a)
                pin.add_pause(ah, bh)
                pin.add_pause(b, r)
                return f, r
        pin.add_pause(f, r)
        return f, r

    # -- scheduler
    def _event(self, core):
        t = core.cyc
        if self.done:
            core.next_event = float('inf')
            return
        if t > self.max_sim:
            core.err = 'simulated time limit (%d ms) exceeded' % (self.max_sim / self.clk_per_us / 1000)
            core.next_event = float('inf')
            core.stop()
            return
        if self.tx2.en is not None:            # an answer is still on air
            core.next_event = t + int(self.END_SLEW_US * self.clk_per_us)
            return
        prev = None
        R = self.R
        start = t + 4 * R
        if self.cur is not None:
            txs = self.cur['tx']
            if txs and txs[0]['dec']['err'] is None and txs[0]['dec']['bytes']:
                prev = txs[0]['dec']['bytes'][:-2]
            self.cur['st_end'] = self.stats()
            if not txs and self.planned is None:
                gap = self.cur['frame'].next_nfc
                self.planned = self.cur['t_end'] + (self.t3_nfc if gap is None else gap) * R
        try:
            fr = next(self.pcd) if self.cur is None else self.pcd.send(prev)
        except StopIteration:
            self.done = True
            self.done_t = t
            self.cur = None
            core.next_event = float('inf')
            # engine counters at the end of the script, before the session-end jump below: an engine that reads
            # its clock between its run-end test and the jump sees a 100 s gap (clock_gaps, a session restart
            # and a catch-up) that no VCD caused (15693 review fixes [R-3]: [R-1] moved the loop phase onto it)
            self.st_done = self.stats()
            self.per.timer_off_us += 100 * 1000 * 1000   # end the session (duration_us passed)
            return
        if self.planned is not None:
            start = max(start, self.planned)
            self.planned = None
        if fr.patch is not None:
            self._patch(*fr.patch)
        p = self.shape['pause']
        falls = [0] if fr.wire is None else iso15693_vcd_falls(fr.wire, fr.coding)
        first_fall = ef = er = None
        for a in falls:
            f, r = self._add_pause(start + a * R, start + int(round((a + p) * R)))
            if first_fall is None:
                first_fall = f
            ef, er = f, r
        t_end = start + int(round((falls[-1] + p) * R))
        rec = dict(frame=fr, start=start, t_end=t_end, t_cpu=start + falls[-1] * R, first_fall=first_fall,
                   eof_fall_pin=ef, eof_rise_pin=er, npause=len(falls), tx=[], txat=None, txat_args=None,
                   proc=None, st_start=self.stats(), st_end=None, xip0=core.xip_miss_clk, stubs=[])
        self.frames.append(rec)
        self.cur = rec
        core.next_event = t_end + self.T1_WAIT_NFC * R

    def _patch(self, nblocks, bsize, mem):
        if self.fw_card is None:
            raise SimError('card patch before the engine entry (v->card unknown)')
        uc = self.core.uc
        o = self.elf.struct('iso15693_card_t')
        o = o[1] if o else dict(nblocks=11, bsize=12, mem=28)
        uc.mem_write(self.PATCH_MEM, bytes(mem))
        uc.mem_write(self.fw_card + o['nblocks'], bytes([nblocks]))
        uc.mem_write(self.fw_card + o['bsize'], bytes([bsize]))
        uc.mem_write(self.fw_card + o['mem'], struct.pack('<I', self.PATCH_MEM))

    # -- run
    def install_hooks(self):
        if getattr(self, '_hooked', False):
            return
        self._hooked = True
        e, core = self.elf, self.core
        demo = () if getattr(self, 'app', None) else ('demo_15693_tag_run', 'demo_15693_set_id')
        need = demo + ('iso15693_tag_engine_init', 'iso15693_tag_engine_run', 'rf_tag_tx_chip16_at',
                       'rf_thresh_cal_tag_env', 'rf_tag_env_rx_start') + self.MEASURE + self.TIMED
        missing = [n for n in need if n not in e.func]
        if missing:
            raise SimError('ELF lacks %s (not a 15693 tag build? RF2040_DEMO_TAG_15693=ON)' % ', '.join(missing))
        if 'rf_tag_tx_chip_at' in e.func or 'rf_tag_tx_felica_at' in e.func:
            pass   # linked but must never run in 15693 mode: checked through the TX hooks below
        lay = e.struct('iso15693_card_t')
        clen = lay[0] if lay else 40
        co = lay[1] if lay else dict(nblocks=11, bsize=12, mem=28)

        # Observe the actual DAC setter argument before NFC-V starts listening.
        # Leave the firmware's PWM write and settle delay in the simulated path.
        self.start_duty = None
        if getattr(self, 'app', None) and 'rf_threshold_set' in e.func:
            def set_duty(c):
                if not self.engine_calls:
                    self.start_duty = c.reg(UC_ARM_REG_R0)
            core.add_hook(e.func['rf_threshold_set'], set_duty)

        def engine_run(c):
            snap_stats_at_return(self, c, UC_ARM_REG_R2, 'iso15693_tag_stats_t', 4 * len(self.STATS_NAMES))
            self.engine_t0 = c.cyc
            self.engine_calls += 1
            v = c.reg(UC_ARM_REG_R0)
            self.fw_card = struct.unpack('<I', bytes(c.uc.mem_read(v, 4)))[0]
            raw = bytes(c.uc.mem_read(self.fw_card, clen))
            mem = struct.unpack_from('<I', raw, co['mem'])[0]
            self.fw_card_raw = (raw, bytes(c.uc.mem_read(mem, raw[co['nblocks']] * raw[co['bsize']])))
            c.xip_flush()               # cold XIP cache per session
        core.add_hook(e.func['iso15693_tag_engine_run'], engine_run)

        def tx_at(c):
            fr = self._frame_at(c.cyc, 't_cpu')
            if fr is not None and fr['txat'] is None:
                fr['txat'] = c.cyc
                fr['txat_args'] = (c.reg(UC_ARM_REG_R0) & 0xFFFF, c.reg(UC_ARM_REG_R2))
        core.add_hook(e.func['rf_tag_tx_chip16_at'], tx_at)
        self.other_tx = []
        for nm in ('rf_tag_tx_chip_at', 'rf_tag_tx_felica_at', 'rf_tag_tx_at'):
            if nm in e.func:
                core.add_hook(e.func[nm], lambda c, nm=nm: self.other_tx.append((c.cyc, nm)))

        for nm in ('iso15693_vicc_prepare', 'iso15693_vicc_prepare_eof'):
            def proc(c):
                fr = self._frame_at(c.cyc, 't_cpu')
                if fr is not None and fr['proc'] is None:
                    fr['proc'] = c.cyc
            core.add_hook(e.func[nm], proc)

        def cal(c):
            self.cal_calls += 1
            c.stub_return(self.CAL_DUTY, 0)
        core.add_hook(e.func['rf_thresh_cal_tag_env'], cal)

        ea = e.func['rf_tag_env_rx_start']
        hooked = set()

        def env_start(c):
            lr = c.reg(UC_ARM_REG_LR) & ~1
            if lr not in hooked:
                hooked.add(lr)

                def ret(c2):
                    for s in reversed(self.env_starts):
                        if s['e16'] is None:
                            s['e16'] = c2.reg(UC_ARM_REG_R0) & 0xFFFF
                        break
                core.add_hook(lr, ret)
        core.add_hook(ea, env_start)
        for name in self.MEASURE:
            self._measure(name, self.calls_t[name])
        for name in self.TIMED:
            self._measure(name)

    def run(self, pcd, session_ms=2000, timeout_s=3600):
        e, core, uc = self.elf, self.core, self.core.uc
        self.pcd = pcd
        self.install_hooks()
        if getattr(self, 'app', None) is not None:
            app_session(self, session_ms, timeout_s)
            if not self.done:
                raise SimError('session ended before the VCD script finished (%d frames sent)' % len(self.frames))
            return self.stats()
        self.firmware_init()
        if self.fid is not None:
            uc.mem_write(self.SCRATCH, bytes(self.fid))
            core.call(e.func['demo_15693_set_id'], [self.SCRATCH, len(self.fid)], timeout_s=60)
        core.call(e.func['demo_15693_tag_run'], [session_ms], timeout_s=timeout_s)
        if not self.done:
            raise SimError('session ended before the VCD script finished (%d frames sent)' % len(self.frames))
        return self.stats()

    def env_rise_clk(self, rec):
        """clk of the env START the firmware takes as the EOF rise: the first
        START word whose event lies after the comparator's EOF fall (the run
        before it is open, so the next START is the rise, or a ripple high
        just before it), at the meter's event tick (rf_rx_env.pio accounting,
        = the word prefix sum the firmware's accumulator computes)."""
        best = None
        for vis, w, T, t0 in self.env.log:
            if not (w & ENV_KIND_START):
                continue
            c = t0 + T * self.env.div
            if c > rec['eof_fall_pin'] and (best is None or c < best):
                best = c
                break
        return best

    def stats(self):
        if self.st_ptr is None:
            return None
        layout = self.elf.struct('iso15693_tag_stats_t')
        if layout is None:
            layout = (4 * len(self.STATS_NAMES), {n: 4 * i for i, n in enumerate(self.STATS_NAMES)})
        size, mem = layout
        raw = stats_raw(self, size)
        return {n: struct.unpack_from('<I', raw, off)[0] for n, off in mem.items()}


# ---------------------------------------------------------------- M3 app bench entry (m3-design.md §12.3, S1c)
# The app ELF (RF2040_APP) has no demo entry: the benches above run it through the personality runtime
# instead (bench.app = AppSpec(...); then bench.run(script) as for a demo ELF). app_prepare() makes the
# app's own RF claim (main.c RF2040_APP order), rf_pers_lookup(Mode, RFConfig) + rf_pers_start(desc,
# image, 4096) on an image injected into model RAM (the staging window the dispatcher would lend), and
# app_session() calls rf_pers_run(chunk_us, &acc) until the script is done: one chunk of session_ms by
# default (the demo's single engine run, so every per-session assertion holds unchanged), or
# AppSpec.chunk_us chunks. It does not boot main(): one core, no SIO FIFO, USB, I2C or flash.
APP_VARIANTS = ('ntag', 'mf1', 'felica', 'iso14b', 'iso15693')
APP_KIND = dict(ntag=1, mf1=2, felica=3, iso14b=4, iso15693=5)          # rf_pers_kind_t
APP_SM2 = dict(ntag=0, mf1=0, felica=1, iso14b=2, iso15693=3)           # rf_tag_sm2_t owner after a start
# S10 Mode / RFConfig of each bench personality (rf_pers_lookup.c): NTAG215 slot, MF1 4B1K slot, TAG
# type NONE with tag config FeliCa 212, CHINA_II slot, iSLIX slot (N from the UID: 28 for the SLIX UID)
APP_MODE = dict(ntag=(0x0002, 0x0000), mf1=(0x0004, 0x0000), felica=(0x0200, 0x0009),
                iso14b=(0x0020, 0x0000), iso15693=(0x0009, 0x0000))
APP_ENGINE = dict(ntag='rf_tag_engine_run', mf1='rf_tag_engine_run', felica='felica_tag_engine_run',
                  iso14b='iso14b_tag_engine_run', iso15693='iso15693_tag_engine_run')
# main.c (RF2040_APP): the RF claim before the dispatcher, in its order (rf_status / mailbox / log /
# watchdog / core1 are not RF; rf_settings_load is a flash read)
APP_INIT_SEQ = (('rf_board_init', None), ('rf_carrier_init', bool), ('rf_dac_init', None),
                ('rf_rssi_init', 'opt'),   # c2-fix §2 T1: RF2040_TAG_RSSI images only (main.c order)
                ('rf_modulate_init', None), ('rf_load_off', None), ('rf_metronome_init', None),
                ('rf_engine_init', bool), ('rf_tag_init', bool), ('rf_tag_sm2_preload', bool))
APP_IMG = 0x200B0000       # model RAM outside the RP2040's 264 KB: the injected image (one 4 KB slot)
APP_DESC = 0x200B1000      # rf_pers_desc_t
APP_ACC = 0x200B1100       # rf_pers_stats_t accumulator
APP_SLOT_BYTES = 4096      # rf_dispatch.c SLOT_BYTES: rf_pers_start gets the whole staging window
APP_ACC_NAMES = ('chunks', 'frames', 'answered', 'late', 'rx_overrun', 'field_resets')
ISR_ENTRY_CLK = 15         # Cortex-M0+ exception entry (zero-wait memory), TRM
ISR_EXIT_CLK = 15          # exception return (conservative: = the entry)


def _s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v & 0x80000000 else v


def app_image_ntag(uid7):
    """NTAG215 slot image (§4.4: pages from page 0) = the pages ntag21x_init(NTAG215, uid7) builds
    (src/proto/ntag21x.c), i.e. demo14a.c's card."""
    pg = [[0] * 4 for _ in range(135)]
    u = list(uid7)
    pg[0] = [u[0], u[1], u[2], 0x88 ^ u[0] ^ u[1] ^ u[2]]
    pg[1] = u[3:7]
    pg[2][0] = u[3] ^ u[4] ^ u[5] ^ u[6]
    pg[2][1] = 0x48
    pg[3] = [0xE1, 0x10, 0x3E, 0x00]
    pg[4][0], pg[4][2] = 0x03, 0xFE
    c = 0x83                    # ntag21x_cfg_page(NTAG215)
    pg[c - 1][3] = 0xBD
    pg[c][0], pg[c][3] = 0x04, 0xFF
    pg[c + 1][1] = 0x05
    pg[c + 2] = [0xFF] * 4
    return bytes(b for p in pg for b in p)


def app_image_mf1(uid4):
    """MF1 1K slot image (raw blocks 0..63) = mf1_card_default(MF1_TYPE_1K, uid4, 4)'s blocks
    (src/mf1/mf1_card.c), i.e. demo14a.c's card; ATQA / SAK come from the Mode (4B1K 0004 / 08)."""
    blk = [[0] * 16 for _ in range(64)]
    u = list(uid4)
    blk[0][:8] = u + [u[0] ^ u[1] ^ u[2] ^ u[3], 0x08, 0x04, 0x00]
    trailer = [0xFF] * 6 + [0xFF, 0x07, 0x80, 0x69] + [0xFF] * 6
    for sct in range(16):
        blk[4 * sct + 3] = list(trailer)
    return bytes(b for x in blk for b in x)


def app_image_felica(card):
    """FeliCa Lite-S slot image (§4.4, 402 B) from a felica_card_t's fields (dict of byte lists: idm,
    pmm, system_code, service_code, id_tail, block, ckv, ck) such that rf_pers.c load_felica rebuilds
    that card: header IDm, PMm, the first system code; blocks 0x00..0x0E; 0x82 ID = IDm + id_tail,
    0x83 D_ID, 0x84 SER_C / 0x85 SYS_C = the code lists, 0x86 CKV, 0x87 CK (0x80 RC, 0x81 MAC, 0x88 MC
    are derived by the card and ignored by the load)."""
    def b16(x):
        x = list(x)[:16]
        return x + [0] * (16 - len(x))
    img = list(card['idm']) + list(card['pmm']) + list(card['system_code'][:2])
    for b in range(15):
        img += b16(card['block'][b])
    sysb = {0x82: list(card['idm']) + list(card['id_tail']), 0x83: list(card['idm']) + list(card['pmm']),
            0x84: card['service_code'], 0x85: card['system_code'], 0x86: card['ckv'], 0x87: card['ck']}
    for blk in range(0x80, 0x89):
        img += b16(sysb.get(blk, []))
    assert len(img) == 402
    return bytes(img)


def app_image_china2(uid8):
    """CHINA_II slot image: bytes 0..7 = the UID (demo_14b.c's card is iso14b_china2_card(uid))."""
    return bytes(uid8)


def app_generic15693(fid):
    """The card iso15693_generic_card(card, mem, fid) builds (src/iso15693/iso15693_generic.c, demo_15693.c)
    as plain fields; the app ELF does not link that function, so the bench's image and its oracle card
    both come from here and the firmware's card after rf_pers_start is compared with it."""
    uid = [fid[3], fid[4], fid[5], fid[6], (fid[7] & 0xE7) | 0x10, 0x01, 0x04, 0xE0]
    mem = [0] * (28 * 4)
    mem[:8] = [0xE1, 0x40, 0x0D, 0x01, 0x03, 0x00, 0xFE, 0x00]
    return dict(uid=uid, dsfid=0, afi=0, ic_ref=0x01, nblocks=28, bsize=4, mem=bytes(mem))


def app_image_15693(card):
    """ISO 15693 slot image (§4.4): UID (wire order), AFI [10], DSFID [11], blocks at 0x10."""
    hdr = list(card['uid']) + [0, 0, card['afi'], card['dsfid'], 0, 0, 0, 0]
    return bytes(hdr) + bytes(card['mem'])


class AppSpec:
    """One app personality for a bench: variant, its slot image; switch_from (another AppSpec started
    first: the §3.6 switch sequence then runs into this one); chunk_us (None: one chunk of the
    session); isr_us (0 off: one injected TIMER_IRQ_3 entry per isr_us while PRIMASK is clear inside
    rf_pers_run)."""

    def __init__(self, variant, image, switch_from=None, chunk_us=None, isr_us=0):
        if variant not in APP_VARIANTS:
            raise SimError('unknown app variant %r' % variant)
        self.variant, self.image = variant, bytes(image)
        self.switch_from, self.chunk_us, self.isr_us = switch_from, chunk_us, isr_us


def carrier_check(elf, warn=None):
    """The carrier the image was built for (Elf.detect_carrier: the rf_carrier_id flash byte) and its
    consistency with the rest of the image (docs/c2-fix-contract.md §3 C3 / C5): the LED program
    (legacy rf_ws2812.pio for B6 / C2, rf_ws2812_sk6812d.pio for C3 and 1.0.0), the `info` text's carrier=<name> (images
    with the USB console) and the LED frame buffer (src/hal/leds.c s_frame = pixels x 3 bytes, when the
    symbol is unique; not for a pre-carrier ELF, whose carrier is only inferred and whose C2 images sent the
    12-pixel frame). -> (facts dict, problems list); SimError if the carrier cannot be determined."""
    carrier = elf.detect_carrier(warn)
    loc = elf.obj.get('rf_carrier_id')
    facts = dict(carrier=carrier, id=(elf.read(loc[0][0], 1)[0] if loc else 'missing: inferred, pre-carrier ELF'),
                 leds=CARRIER_LEDS[carrier], led_program=elf.led_program(), info=elf.info_carrier(),
                 frame_bytes=None, tag_stepped=CARRIER_TAG_STEPPED[carrier])
    prob = []
    if facts['led_program'] is not None and facts['led_program'] != CARRIER_LED_PROGRAM[carrier]:
        prob.append('carrier %s but the LED program is %s (want %s)' % (
            carrier, facts['led_program'], CARRIER_LED_PROGRAM[carrier]))
    if facts['info'] is not None and facts['info'] != carrier:
        prob.append('rf_carrier_id says %s but the info text says carrier=%s' % (carrier, facts['info']))
    fr = elf.obj.get('s_frame', [])
    if loc and len(fr) == 1 and 'rf_leds_init' in elf.func:
        facts['frame_bytes'] = fr[0][1]
        if fr[0][1] != 3 * CARRIER_LEDS[carrier]:
            prob.append('LED frame s_frame %d bytes (want %d = %d pixels x GRB)' % (
                fr[0][1], 3 * CARRIER_LEDS[carrier], CARRIER_LEDS[carrier]))
    return facts, prob


def is_app_elf(elf):
    f = elf.func
    return all(n in f for n in ('rf_pers_lookup', 'rf_pers_start', 'rf_pers_run')) and elf.detect_variant() is None


_ISR_COST = {}


def timer_isr_cost(elf, R):
    """clk of one TIMER_IRQ_3 entry on core0 at ratio R, measured on the ELF's own SDK code: the default
    alarm pool initialised (runtime_init_default_alarm_pool), one sleep alarm (sleep_until_callback) due,
    the handler the init put into vector 19 (alarm_pool_irq_handler) run with IPSR 19 and a cold XIP
    cache (core1 shares the cache: worst case), + exception entry / return. -> (cost, handler clk)."""
    key = (elf.path, R, bus_model().key())       # the handler runs from flash: its cost follows the bus model
    if key in _ISR_COST:
        return _ISR_COST[key]
    from unicorn.arm_const import UC_ARM_REG_XPSR
    need = ('runtime_init_default_alarm_pool', 'alarm_pool_add_alarm_at_force_in_context', 'sleep_until_callback')
    miss = [n for n in need if n not in elf.func]
    if miss or 'pools' not in elf.obj:
        raise SimError('timer-ISR cost: ELF lacks %s' % ', '.join(miss or ['pools']))
    core = Core(4 if R == 25 else 2, bus=bus_model())
    core.load_elf(elf)
    uc = core.uc
    VT = 0x10000100                                  # the flash vector table (VTOR for the claim checks)
    uc.mem_write(0xE000ED08, struct.pack('<I', VT))
    per = TagPeriph(core, R, 15)
    core.periph = per
    install_sdk_stubs(core, elf)
    core.call(elf.func['runtime_init_default_alarm_pool'], [], timeout_s=60)
    vec = struct.unpack('<I', bytes(uc.mem_read(VT + 4 * (16 + 3), 4)))[0] & ~1
    pool = struct.unpack('<I', bytes(uc.mem_read(elf.obj['pools'][0][0] + 4 * 3, 4)))[0]
    if not pool or elf.fname(vec) != 'alarm_pool_irq_handler':
        raise SimError('timer-ISR cost: default pool not installed (vector 19 = %s)' % elf.fname(vec))
    t = per.now_us(core.cyc) + 50
    aid = _s32(core.call(elf.func['alarm_pool_add_alarm_at_force_in_context'],
                         [pool, 0, t & 0xFFFFFFFF, t >> 32, elf.func['sleep_until_callback'] | 1, 0], timeout_s=60))
    if aid <= 0:
        raise SimError('timer-ISR cost: alarm not added (%d)' % aid)
    per.timer_off_us += 100
    core.xip_flush()
    uc.reg_write(UC_ARM_REG_XPSR, (1 << 24) | (16 + 3))
    c0 = core.cyc
    core.call(vec, [], timeout_s=60)
    h = core.cyc - c0
    _ISR_COST[key] = (ISR_ENTRY_CLK + h + ISR_EXIT_CLK, h)
    return _ISR_COST[key]


class _Mute:
    def __getattr__(self, name):
        return lambda *a, **k: None


def app_start(bench, spec, timeout_s=600):
    """rf_pers_lookup + rf_pers_start of spec on the bench's core; checks the result, the loaded
    personality and the PIO1 SM2 owner. Appends a record to bench.app_log."""
    core, uc, e = bench.core, bench.core.uc, bench.elf
    mode, rfc = APP_MODE[spec.variant]
    uc.mem_write(APP_DESC, b'\0' * 64)
    if not core.call(e.func['rf_pers_lookup'], [mode, rfc, APP_DESC], timeout_s=60) & 0xFF:
        raise SimError('rf_pers_lookup(0x%04x, 0x%04x) refused (%s)' % (mode, rfc, spec.variant))
    img = spec.image + b'\xff' * (APP_SLOT_BYTES - len(spec.image))   # erased-flash tail of the slot
    uc.mem_write(APP_IMG, img)
    t0 = core.cyc
    rc = _s32(core.call(e.func['rf_pers_start'], [APP_DESC, APP_IMG, APP_SLOT_BYTES], timeout_s=timeout_s))
    clk = core.cyc - t0
    if rc != 0:
        raise SimError('rf_pers_start(%s) = %d (RF_OK expected)' % (spec.variant, rc))
    # rf_pers_loaded is garbage-collected from the app image (no caller yet): checked when linked
    kind = core.call(e.func['rf_pers_loaded'], [], timeout_s=60) & 0xFF if 'rf_pers_loaded' in e.func else None
    running = core.call(e.func['rf_pers_running'], [], timeout_s=60) & 0xFF
    owner = core.call(e.func['rf_tag_sm2_owner'], [], timeout_s=60) & 0xFF if 'rf_tag_sm2_owner' in e.func else None
    rec = dict(variant=spec.variant, rc=rc, kind=kind, sm2=owner, clk=clk)
    bench.app_log.append(rec)
    if not running:
        raise SimError('rf_pers_running() false after starting %s' % spec.variant)
    if kind is not None and kind != APP_KIND[spec.variant]:
        raise SimError('rf_pers_loaded() = %d after starting %s (want %d)' % (kind, spec.variant, APP_KIND[spec.variant]))
    if owner is not None and owner != APP_SM2[spec.variant]:
        raise SimError('PIO1 SM2 owner %d after starting %s (want %d)' % (owner, spec.variant, APP_SM2[spec.variant]))
    return rec


def app_prepare(bench, timeout_s=600):
    """Init (the app's RF claim) + the start(s) of bench.app; idempotent. Captures what the oracles need
    (bench.app_seed: the CHINA_II PICC seed iso14b_picc_init got; bench.app_card: the felica_card_t
    felica_init got) and resets the per-session counters the switch-from start touched."""
    if getattr(bench, '_app_ready', False):
        return
    spec, e, core = bench.app, bench.elf, bench.core
    need = ('rf_pers_lookup', 'rf_pers_start', 'rf_pers_run', 'rf_pers_running') + tuple(
        n for n, ck in APP_INIT_SEQ if ck != 'opt')
    miss = [n for n in need if n not in e.func]
    if miss:
        raise SimError('ELF lacks %s (not an RF2040_APP build?)' % ', '.join(miss))
    bench.install_hooks()
    bench.app_log = []
    bench.app_seed = bench.app_card = None
    if 'iso14b_picc_init' in e.func:
        def seed(c):
            bench.app_seed = c.reg(UC_ARM_REG_R2)
        core.add_hook(e.func['iso14b_picc_init'], seed)
    if 'felica_init' in e.func:
        def card(c):
            bench.app_card = c.reg(UC_ARM_REG_R0)
        core.add_hook(e.func['felica_init'], card)
    bench.INIT_SEQ = APP_INIT_SEQ
    bench.firmware_init(timeout_s)
    if spec.switch_from is not None:
        per = core.periph
        listener, per.listener = per.listener, _Mute()
        p0 = getattr(per, 'pio0', None)
        if p0 is not None:
            l0, p0.listener = p0.listener, _Mute()
        app_start(bench, spec.switch_from, timeout_s)
        per.listener = listener
        if p0 is not None:
            p0.listener = l0
        bench.app_seed = bench.app_card = None
    for k in ('cal_calls', 'engine_calls'):
        if hasattr(bench, k):
            setattr(bench, k, 0)
    if hasattr(bench, 'start_duty'):
        bench.start_duty = None
    app_start(bench, spec, timeout_s)
    bench._app_ready = True


def app_session(bench, session_ms, timeout_s):
    """The session of bench.app: rf_pers_run chunks until the script is done (or session_ms passed).
    Records bench.app_chunks [(entry clk, return clk, rc)], bench.app_acc (the rf_pers_stats_t sum),
    bench.isr (injection record) and bench.app_gaps (clk from an engine return to the next entry)."""
    app_prepare(bench, timeout_s)
    spec, e, core, uc = bench.app, bench.elf, bench.core, bench.core.uc
    chunk_us = spec.chunk_us or session_ms * 1000
    uc.mem_write(APP_ACC, b'\0' * 4 * len(APP_ACC_NAMES))
    eng = e.func[APP_ENGINE[spec.variant]]
    bench.app_eng = []                 # [entry clk, return clk]
    hooked = set()

    def eng_entry(c):
        lr = c.reg(UC_ARM_REG_LR) & ~1
        bench.app_eng.append([c.cyc, None])
        if lr not in hooked:
            hooked.add(lr)

            def ret(c2):
                if bench.app_eng and bench.app_eng[-1][1] is None:
                    bench.app_eng[-1][1] = c2.cyc
            core.add_hook(lr, ret)
    core.add_hook(eng, eng_entry)
    bench.isr = None
    if spec.isr_us:
        cost, h = timer_isr_cost(e, bench.R)
        period = isr_period_clk(spec.isr_us, bench.clk_per_us)
        bench.isr = dict(period=period, cost=cost, handler=h, log=core.isr_log)
        core.isr_start(period, cost)
    bench.app_chunks = []
    left = session_ms * 1000
    try:
        while left > 0 and not bench.done:
            t0 = core.cyc
            rc = _s32(core.call(e.func['rf_pers_run'], [min(chunk_us, left), APP_ACC], timeout_s=timeout_s))
            bench.app_chunks.append((t0, core.cyc, rc))
            left -= min(chunk_us, left)
    finally:
        core.isr_stop()
    bench.app_acc = dict(zip(APP_ACC_NAMES, struct.unpack('<%dI' % len(APP_ACC_NAMES),
                                                          bytes(uc.mem_read(APP_ACC, 4 * len(APP_ACC_NAMES))))))
    bench.app_gaps = [b[0] - a[1] for a, b in zip(bench.app_eng, bench.app_eng[1:]) if a[1] is not None]


APP_XIP_NOALLOC = 0x13000000      # XIP no-cache no-alloc alias: rf_app_hooks.c reads slots through it
APP_SLOTS_OFF = 0x1C0000          # RF_FLASH_SLOTS_OFF (src/store/rf_flash_log.h)
APP_RQ = 0x200B1200               # rf_req_t / rf_rsp_t scratch
APP_RSP = 0x200B1240
APP_RESET_FN = ('iso14a_picc_reset', 'felica_tag_engine_session_reset', 'iso14b_picc_reset', 'iso15693_vicc_reset')


def app_quiet_bench(elf, R, board, consts15693, isr=True):
    """A bench for the app suite's model-only parts (switch matrix, chunk gap): an Iso15693Bench (it
    models PIO1 SM0 / SM1 / SM2 and PIO0 SM2, so every engine can idle) with every listener muted, no
    PCD script, both tag-env calibrations stubbed, the app's RF claim done."""
    C = consts15693
    b = Iso15693Bench(elf, R, board=board, fid=[0] * 8, chip_cycles=C['chip_cycles'], chip_lead=C['chip_lead'],
                      env_prog=C['env_prog'])
    b.app = AppSpec('ntag', b'')                    # app mode for install_hooks (no demo symbols needed)
    b.install_hooks()
    if 'rf_thresh_cal_tag_env_14b' in elf.func:
        b.core.add_hook(elf.func['rf_thresh_cal_tag_env_14b'], lambda c: c.stub_return(b.CAL_DUTY, 0))
    b.per.listener = _Mute()
    b.pio0.listener = _Mute()
    b.core.on_event = lambda c: setattr(c, 'next_event', float('inf'))
    b.app_log = []
    b.INIT_SEQ = APP_INIT_SEQ
    b.firmware_init()
    b.eng_n = {}
    for v in APP_VARIANTS:
        fn = APP_ENGINE[v]
        if fn in elf.func and fn not in b.eng_n:
            b.eng_n[fn] = 0

            def cnt(c, fn=fn):
                b.eng_n[fn] += 1
            b.core.add_hook(elf.func[fn], cnt)
    return b


def app_switch_matrix(elf, R, board, consts15693, images, idle_us=1000):
    """Every ordered pair (A, B) of the app personalities, A != B, back to back on one model: start A,
    one idle rf_pers_run chunk of idle_us, start B, one idle chunk. Per start: rf_pers_start RF_OK,
    rf_pers_running, the PIO1 SM2 owner of the personality (app_start); per chunk: RF_OK and exactly one
    entry of the personality's engine; at the end no PIO0 env-SM arm error and no TX CLKDIV error.
    -> (rows [(A, B, problems)], global problems)."""
    b = app_quiet_bench(elf, R, board, consts15693)
    core, uc, e = b.core, b.core.uc, elf
    rows = []
    for a in APP_VARIANTS:
        for bb in APP_VARIANTS:
            if a == bb:
                continue
            prob = []
            for v in (a, bb):
                try:
                    app_start(b, AppSpec(v, images[v]))
                except SimError as ex:
                    prob.append('start %s: %s' % (v, ex))
                    continue
                fn = APP_ENGINE[v]
                n0 = b.eng_n[fn]
                uc.mem_write(APP_ACC, b'\0' * 4 * len(APP_ACC_NAMES))
                rc = _s32(core.call(e.func['rf_pers_run'], [idle_us, APP_ACC], timeout_s=600))
                if rc != 0:
                    prob.append('rf_pers_run(%s) = %d' % (v, rc))
                if b.eng_n[fn] - n0 != 1:
                    prob.append('%s entered %d times in one chunk' % (fn, b.eng_n[fn] - n0))
            rows.append((a, bb, prob))
    glob = ['PIO0 env: %s' % x for x in b.pio0.errors] + list(b.per.tx_clkdiv_errors)
    return rows, glob, b


APP_RSSI_FIELD = 400   # rf_tag_thr.h RF_TAG_RSSI_FIELD (default): a scenario reading >= this is a field


def gap_with_tick(start, end, isr_log, cost):
    """Charge a timer tick if this inter-engine gap escaped one by phase alone.
    The engine hooks run before the IRQ check. A tick taken at return belongs to
    this gap, one taken at the next entry belongs to the next listening window."""
    taken = any(start <= t < end for _, t in isr_log)
    return end - start + (0 if taken else cost)


def app_chunk_gap(elf, R, board, consts15693, variant, image, chunk_us, chunks=6, run_us=300, isr_us=1000.0,
                  rssi=0):
    """The chunk gap (m3-design.md §2.3: run -> return -> mailbox check -> run) through the REAL
    dispatcher: rf_status_init / rf_mb_init / rf_dispatch_init, the image in the flash slot (XIP no-alloc
    alias, TagAddr 0), a TAG_START request pushed into the request lane (rf_mb_req_push) and
    rf_dispatch_main calling rf_dispatch_iter chunks + 1 times (TAG_START, then one sess_step -> rf_pers_run chunk
    each). Each chunk idles run_us of model time, then jumps to the engine's actual deadline (the chunk's
    end without simulating 200 ms of idle air), so the §2.3 idle reset falls into the gap it belongs to
    (14A after 300 ms, the others after 1000 ms). The XIP cache is emptied at every engine return (the
    gap's flash code runs cold as core1 shares the cache). Inject the timer ISR throughout (isr_us).
    For C2 Zero NFC-A, observe DAC setter calls through startup and all silent chunks, including writes
    between engine calls.
    c2-fix §2 / §9: rssi is the RSSI ADC's RESULT throughout (default 0 = no field). On an image with
    rf_rssi_init (RF2040_TAG_RSSI) and no field (rssi < APP_RSSI_FIELD / 2) the silent-duty check covers V
    on both boards too: field absent => LOW in every silent chunk (v4 V alternated in silence). With a field
    the budget checker can require both DAC transitions in the gaps. Track the last duty applied in each
    completed gap separately from writes at startup, during an engine run or after the last chunk.
    -> dict(gaps [clk], guarded [clk including timer allowance], durations [us], resets [per chunk],
            rsp, problems, isr, duty_writes, adc_reads)."""
    b = app_quiet_bench(elf, R, board, consts15693)
    b.per.adc_result = rssi
    core, uc, e = b.core, b.core.uc, elf
    need = ('rf_status_init', 'rf_mb_init', 'rf_dispatch_init', 'rf_mb_next_seq', 'rf_mb_req_push', 'rf_dispatch_iter',
            'rf_dispatch_main', 'rf_mb_rsp_pop')
    miss = [n for n in need if n not in e.func]
    if miss:
        raise SimError('ELF lacks %s (dispatcher)' % ', '.join(miss))
    uc.mem_map(APP_XIP_NOALLOC, 0x200000, UC_PROT_ALL)
    uc.mem_write(APP_XIP_NOALLOC + APP_SLOTS_OFF, image + b'\xff' * (APP_SLOT_BYTES - len(image)))
    busy = 0
    lay, objs = e.struct('rf_board_t'), e.obj.get('rf_board')
    if lay and objs and 'busy' in lay[1]:
        busy = bytes(uc.mem_read(objs[0][0] + lay[1]['busy'], 1))[0]
    core.call(e.func['rf_status_init'], [busy], timeout_s=60)
    core.call(e.func['rf_mb_init'], [], timeout_s=60)
    core.call(e.func['rf_dispatch_init'], [], timeout_s=60)
    mode, rfc = APP_MODE[variant]
    RF_OP_TAG_START, RF_SRC_I2C, RF_LANE_REQ = 6, 0, 1          # rf_mailbox.h
    seq = core.call(e.func['rf_mb_next_seq'], [RF_SRC_I2C], timeout_s=60) & 0xFFFF
    uc.mem_write(APP_RQ, struct.pack('<BBHIIII', RF_OP_TAG_START, RF_SRC_I2C, seq, mode, rfc, 0, APP_IMG))
    if not core.call(e.func['rf_mb_req_push'], [RF_LANE_REQ, APP_RQ], timeout_s=60) & 0xFF:
        raise SimError('rf_mb_req_push refused the TAG_START')
    eng = e.func[APP_ENGINE[variant]]
    log = []                       # [engine entry clk, return clk]
    durations = []
    hooked = set()
    per = b.per
    iters = []
    duty_writes = []
    gap_duties = {}
    adc_at_return = []
    first_duty = None
    # the stepped C2 tag policy (RF_CARRIER_TAG_STEPPED: app on carrier C2): NFC-A on the Zero (runtime check),
    # and with the RSSI gate ISO 15693 on both boards
    rssi_img = 'rf_rssi_init' in e.func
    stepped = CARRIER_TAG_STEPPED[e.detect_carrier()] and (
        (board == 'zero' and variant in ('ntag', 'mf1')) or (rssi_img and variant == 'iso15693'))
    check_silent = stepped and rssi < APP_RSSI_FIELD // 2
    if stepped:
        setter = e.func.get('rf_threshold_set')
        if setter is None:
            raise SimError('ELF lacks rf_threshold_set (silent NFC-A DAC check)')

        def set_duty(c):
            duty = c.reg(UC_ARM_REG_R0)
            duty_writes.append((len(iters), duty))
            if log and log[-1][1] is not None and len(log) < chunks:
                gap_duties[len(log)] = duty
        core.add_hook(setter, set_duty)

    def jump(c):
        # A/V shorten some windows to avoid phase locking with a polling reader.
        # The simulated run_us have already elapsed on the peripheral clock.
        per.timer_off_us += durations[-1] - run_us
        c.next_event = float('inf')

    def entry(c):
        nonlocal first_duty
        if not iter_hooked or len(log) >= chunks:
            raise SimError('engine entry outside the expected dispatcher iterations')
        if not log and duty_writes:
            first_duty = duty_writes[-1][1]
        duration = c.reg(UC_ARM_REG_R0 if variant == 'felica' else UC_ARM_REG_R1)
        if not 0 < duration <= chunk_us:
            raise SimError('unexpected %s engine duration %d us (limit %d)' % (variant, duration, chunk_us))
        durations.append(duration)
        log.append([c.cyc, None])
        if duration > run_us:
            c.next_event = c.cyc + int(run_us * b.clk_per_us)
        lr = c.reg(UC_ARM_REG_LR) & ~1
        if lr not in hooked:
            hooked.add(lr)

            def ret(c2):
                if log and log[-1][1] is None:
                    log[-1][1] = c2.cyc
                    adc_at_return.append(per.adc_reads)
                    c2.xip_flush()   # the gap's flash code runs cold (core1 shares the XIP cache)
            core.add_hook(lr, ret)
    core.add_hook(eng, entry)
    core.on_event = jump
    resets = {}

    def reset(c):
        if log and log[-1][1] is not None:
            resets[len(log)] = resets.get(len(log), 0) + 1

    for fn in APP_RESET_FN:
        if fn in e.func:
            core.add_hook(e.func[fn], reset)

    # Execute the actual branch and BL between iterations. Calling each
    # iteration separately omits the flash fetch of the dispatch loop.
    prob = []
    iter_hooked = False
    iter_start = 0
    adc_start = per.adc_reads

    def iter_done(c):
        i = len(iters)
        iters.append((iter_start, c.cyc, c.reg(UC_ARM_REG_R0) & 0xFF))
        if rssi_img:
            if i == 0 and per.adc_reads == adc_start:
                prob.append('no ADC reading at TAG_START')
            if i and (len(adc_at_return) != i or per.adc_reads == adc_at_return[-1]):
                prob.append('no ADC reading after engine return in chunk %d' % i)
        if i == chunks:
            c.stop()

    def iter_entry(c):
        nonlocal iter_hooked, iter_start
        iter_start = c.cyc
        if not iter_hooked:
            c.add_hook(c.reg(UC_ARM_REG_LR) & ~1, iter_done)
            iter_hooked = True

    core.add_hook(e.func['rf_dispatch_iter'], iter_entry)
    isr = None
    if isr_us:
        cost, h = timer_isr_cost(e, R)
        isr = dict(period=isr_period_clk(isr_us, b.clk_per_us), cost=cost, handler=h)
        core.isr_start(isr['period'], cost)
    try:
        core.call(e.func['rf_dispatch_main'], [], timeout_s=1800)
    finally:
        core.isr_stop()
    if len(iters) != chunks + 1:
        raise SimError('dispatcher ended after %d iterations (expected %d)' % (len(iters), chunks + 1))
    if check_silent:
        low_duty = 960 if R == 25 else 480
        if first_duty != low_duty:
            prob.append('DAC duty at first silent engine entry %s (want %d)' % (first_duty, low_duty))
        for chunk, duty in duty_writes:
            if chunk > 0 and duty != low_duty:
                prob.append('silent chunk %d requested DAC duty %d (want %d)' % (chunk, duty, low_duty))
    uc.mem_write(APP_RSP, b'\0' * 12)
    if not core.call(e.func['rf_mb_rsp_pop'], [APP_RSP], timeout_s=60) & 0xFF:
        prob.append('no response to the TAG_START')
        rsp = None
    else:
        op, src, rseq, nfc, rxl, rc = struct.unpack('<BBHHHi', bytes(uc.mem_read(APP_RSP, 12)))
        rsp = dict(op=op, src=src, seq=rseq, nfc_status=nfc, rc=rc)
        if op != RF_OP_TAG_START or rsp['seq'] != seq or rc != 0 or nfc != 0:
            prob.append('TAG_START response %s (want op %d seq %d rc 0 NFCStatus 0)' % (rsp, RF_OP_TAG_START, seq))
    if len(log) != chunks:
        prob.append('%d engine runs for %d session iterations' % (len(log), chunks))
    if any(r != 1 for _, _, r in iters):
        prob.append('rf_dispatch_iter returned false (idle) during the session')
    if any(end is None for _, end in log):
        prob.append('missing engine return at a chunk boundary')
    intervals = [(a[1], b[0]) for a, b in zip(log, log[1:]) if a[1] is not None]
    gaps = [end - start for start, end in intervals]
    guarded = gaps
    if isr is not None:
        isr['taken'] = len(core.isr_log)
        guarded = [gap_with_tick(start, end, core.isr_log, isr['cost']) for start, end in intervals]
    return dict(gaps=gaps, guarded=guarded, durations=durations, resets=resets, rsp=rsp,
                problems=prob + ['PIO0 env: %s' % x for x in b.pio0.errors],
                isr=isr, log=log, iters=iters, clk_per_us=b.clk_per_us, bench=b,
                silent_duty=first_duty if check_silent else None, duty_writes=duty_writes if stepped else None,
                gap_duties=list(gap_duties.values()) if stepped else None,
                adc_reads=b.per.adc_reads if rssi_img else None)


# ---------------------------------------------------------------- self-test
# Hand-assembled Thumb (arm-none-eabi-as -mcpu=cortex-m0plus); sources in README.md.
def _selftest_cases():
    """(name, base, code, start, stop, expected) with code from the objdump
    listing in README.md (one source of truth: the words below)."""
    s1 = bytes.fromhex('0320' '0138' 'fdd1' 'c046')
    #  0 movs r0,#3 | 2 subs r0,#1 | 4 bne 2 | 6 nop          -> stop 8
    s2 = bytes.fromhex('0120' '00f001f8' '07e0'
                       '10b5' '0249' '0860' '0a68' '4243' '10bd'
                       '00100020' 'c046' 'c046')
    #  0 movs r0,#1 | 2 bl f(8) | 6 b done(0x18) | 8 push {r4,lr} | a ldr r1,[pc,#8]
    #  c str r0,[r1] | e ldr r2,[r1] | 10 muls r2,r0 | 12 pop {r4,pc}
    #  14 .word 0x20001000 | 18 nop | 1a nop (stop)
    s3 = bytes.fromhex('0849' '4a68' '0849' '0a68' '0a60' '0849' '0cc1' '0cc9'
                       'eff31080' '72b6' '80f31088' 'bff35f8f' '04a3' '0133' '9847'
                       '000000d0' '00000540' '00200020' '7047' 'c046')
    #  0 ldr r1,=SIO | 2 ldr r2,[r1,#4] (SIO 1) | 4 ldr r1,=APB | 6 ldr r2,[r1] (APB 4)
    #  8 str r2,[r1] (APB 4) | a ldr r1,=RAM | c stmia r1!,{r2,r3} | e ldmia r1!,{r2,r3}
    #  10 mrs | 14 cpsid i | 16 msr | 1a dmb | 1e adr r3,0x30 | 20 adds r3,#1 | 22 blx r3
    #  24..2f literals | 30 bx lr -> 0x24 (stop)
    exp1 = 1 + 3 + (2 + 2 + 1) + 1
    exp2 = 1 + 3 + 2 + 3 + 2 + 2 + 2 + 1 + 5 + 1
    exp3 = 2 + 1 + 2 + 4 + 4 + 2 + 3 + 3 + 3 + 1 + 3 + 3 + 1 + 1 + 2 + 2
    return [
        ('loop movs/subs/bne(t,t,nt)/nop', 0x20000000, s1, 0x0, 0x8, exp1, 4),
        ('bl/b/push/ldr lit/str/ldr/muls/pop{pc}', 0x20000000, s2, 0x0, 0x1a, exp2, 4),
        ('SIO/APB ld-st, stm/ldm, mrs/cpsid/msr/dmb, adr/blx/bx', 0x20000000, s3, 0x0, 0x24,
         exp3, 4),
        ('XIP cold: loop in one 8-byte flash line (div 4)', 0x10000000, s1, 0x0, 0x8,
         exp1 + XIP_SCK_PER_LINE * 4, 4),
        ('XIP cold: same at boot2 div 2', 0x10000000, s1, 0x0, 0x8,
         exp1 + XIP_SCK_PER_LINE * 2, 2),
    ]


def selftest(verbose=True):
    """Run the hand-assembled snippets through the cycle model; returns the
    number of failures."""
    fails = 0
    for name, base, code, start, stop, exp, fdiv in _selftest_cases():
        c = Core(flash_div=fdiv)
        c.load_raw(base, code)
        c.uc.reg_write(UC_ARM_REG_SP, 0x20041000)
        c.uc.reg_write(UC_ARM_REG_LR, (base + stop) | 1)
        c.run(base + start, base + stop, 5)
        ok = c.cyc == exp
        fails += 0 if ok else 1
        if verbose:
            print('%s  %-58s %3d cycles (expected %d)' % ('PASS' if ok else 'FAIL', name, c.cyc, exp))
    # the instruction table itself, mnemonic level
    table = [('movs', 'r0, #1', 1), ('muls', 'r2, r0, r2', 1), ('ldr', 'r1, [pc, #8]', 2),
             ('strb', 'r0, [r1, #3]', 2), ('push', '{r4, r5, r6, r7, lr}', 6),
             ('pop', '{r4, r5, r6, r7, pc}', 8), ('pop', '{r4-r7}', 5), ('ldm', 'r1!, {r2, r3}', 3),
             ('b', '#0x10', 2), ('bl', '#0x100', 3), ('bx', 'lr', 2), ('blx', 'r3', 2),
             ('bne.n', '#0x2', 1), ('mrs', 'r0, primask', 3), ('dmb', 'sy', 3),
             ('mov', 'pc, r3', 2), ('add', 'pc, r3', 2), ('cpsid', 'i', 1), ('nop', '', 1)]
    for m, ops, exp in table:
        n, _ = m0plus_cycles(m, ops)
        if n != exp:
            fails += 1
            if verbose:
                print('FAIL  table %s %s: %d, expected %d' % (m, ops, n, exp))
    if verbose:
        print('%s  instruction table (%d mnemonics)' % ('PASS' if not fails else 'FAIL', len(table)))
    fails += bus_selftest(verbose)
    fails += isr_selftest(verbose)
    return fails


def isr_selftest(verbose=True):
    """M3-S7a (m3-design.md §12.3, §15.15): the timer-ISR injection (Core.isr_start) on hand-assembled SRAM
    snippets: taken on time with PRIMASK clear (exact cost accounting), pended across a CPSID stretch and
    taken right after CPSIE with the due times inside the stretch coalesced (one NVIC pending bit), never
    taken while masked; isr_stop ends it; a Core without PRIMASK tracking refuses it (negative control).
    Returns the number of failures."""
    fails = 0
    base = 0x20000000
    # A: 0 movs r0,#200 | 2 subs r0,#1 | 4 bne 2 | 6 nop -> stop 8 (unmasked loop, 601 clk)
    a = bytes.fromhex('c820' '0138' 'fdd1' 'c046')
    # B: 0 cpsid i | 2 movs r0,#200 | 4 subs | 6 bne 4 | 8 cpsie i | a movs r0,#50 | c subs | e bne c | 10 nop
    #    -> stop 0x12 (a ~600 clk masked stretch, then ~150 clk unmasked)
    b = bytes.fromhex('72b6' 'c820' '0138' 'fdd1' '62b6' '3220' '0138' 'fdd1' 'c046' 'c046')

    def go(code, stop, period=None, cost=0, trace=True, stop_after=None):
        c = Core(4, trace_irq=trace)
        c.load_raw(base, code)
        c.uc.reg_write(UC_ARM_REG_SP, 0x20041000)
        if period is not None:
            c.isr_start(period, cost)
            if stop_after is not None:
                c.add_hook(base + stop_after, lambda cc: cc.isr_stop())
        c.run(base, base + stop, 5)
        return c

    plain_a = go(a, 8).cyc
    c = go(a, 8, 100, 10)
    k = len(c.isr_log)
    lat = [t - d for d, t in c.isr_log]
    ok = (k == (c.cyc - 1) // 100 and c.cyc == plain_a + k * 10 and c.isr_clk == k * 10 and max(lat) <= 3
          and all(c.isr_log[i + 1][0] - c.isr_log[i][0] == 100 for i in range(k - 1)))
    fails += 0 if ok else 1
    if verbose:
        print('%s  isr: unmasked loop: %d entries every 100 clk, latency <= %d clk, %d = %d + %d x 10 clk' % (
            'PASS' if ok else 'FAIL', k, max(lat) if lat else -1, c.cyc, plain_a, k))
    plain_b = go(b, 0x12).cyc
    c = go(b, 0x12, 100, 10)
    unmask = next((t for t, m in c.irq_log if not m), None)
    first = c.isr_log[0] if c.isr_log else (None, None)
    ok = (unmask is not None and first[0] == 100 and first[1] >= unmask and first[1] - unmask <= 3
          and all(t >= unmask for _, t in c.isr_log) and c.cyc == plain_b + len(c.isr_log) * 10
          and len(c.isr_log) <= 1 + (c.cyc - unmask) // 100 + 1)
    fails += 0 if ok else 1
    if verbose:
        print('%s  isr: masked stretch pends (due 100 taken at %s, CPSIE at %s), due times coalesced (%d '
              'entries in total)' % ('PASS' if ok else 'FAIL', first[1], unmask, len(c.isr_log)))
    c = go(a, 8, 100, 10, stop_after=6)    # stop at the loop exit: entries only from the loop
    c2 = go(a, 8, 100, 0)
    ok = len(c.isr_log) == len(c2.isr_log) and c2.cyc == plain_a and c.cyc == plain_a + 10 * len(c.isr_log)
    fails += 0 if ok else 1
    if verbose:
        print('%s  isr: zero-cost ISR leaves the count alone (%d == %d)' % ('PASS' if ok else 'FAIL', c2.cyc,
                                                                         plain_a))
    try:
        go(a, 8, 100, 10, trace=False)
        ok = False
    except SimError:
        ok = True
    fails += 0 if ok else 1
    if verbose:
        print('%s  isr: injection without PRIMASK tracking refused (negative control)' % ('PASS' if ok else 'FAIL'))
    return fails


def _run_snippet(base, code, start, stop, fdiv, bus=None):
    c = Core(flash_div=fdiv, bus=bus)
    c.load_raw(base, code)
    c.uc.reg_write(UC_ARM_REG_SP, 0x20041000)
    c.uc.reg_write(UC_ARM_REG_LR, (base + stop) | 1)
    c.run(base + start, base + stop, 5)
    return c


def bus_selftest(verbose=True):
    """M3-S7a: the core1 bus models (BusModel) on hand-assembled snippets, exact cycle counts where the
    model is deterministic, and the negative controls: every model must change the count of code it
    applies to and leave code it does not apply to (SRAM, SIO) alone; a plain BusModel is the pre-S7
    model. Returns the number of failures."""
    fails = 0
    s1 = bytes.fromhex('0320' '0138' 'fdd1' 'c046')               # loop in one 8-byte line (see above)
    exp1 = 1 + 3 + (2 + 2 + 1) + 1
    # two-line loop: 0 movs r0,#3 | 2 nop (L) | 4 nop | 6 nop || 8 subs r0,#1 | a bne L | c nop | e (stop)
    s4 = bytes.fromhex('0320' 'c046' 'c046' 'c046' '0138' 'fad1' 'c046' 'c046')
    exp4 = 1 + 3 * (3 + 1 + 1) + 2 + 1                             # 19: 3 passes, bne taken twice
    s3 = _selftest_cases()[2][2]
    exp3 = _selftest_cases()[2][5]
    L4, L2 = XIP_SCK_PER_LINE * 4, XIP_SCK_PER_LINE * 2
    F = 0x10000000
    cases = [
        # (name, base, code, stop, fdiv, bus, expected cycles or None, extra check(core) -> bool | None)
        ('bus plain == no model (2-line flash loop, cold)', F, s4, 0xe, 4, BusModel(), exp4 + 2 * L4, None),
        ('xip cold + contention 2: one line, 3 refills', F, s1, 0x8, 4, BusModel(xip_contention=2),
         exp1 + 3 * L4, lambda c: c.bus_stats['xip_miss'] == 1 and c.bus_stats['xip_contention_clk'] == 2 * L4),
        ('xip always-miss: loop in one line still hits (stream)', F, s1, 0x8, 4, BusModel(xip='always-miss'),
         exp1 + L4, None),
        ('xip always-miss: 2-line loop misses every line entry (6)', F, s4, 0xe, 4, BusModel(xip='always-miss'),
         exp4 + 6 * L4, lambda c: c.bus_stats['xip_miss'] == 6),
        ('xip always-miss + contention 2 (div 2)', F, s4, 0xe, 2, BusModel(xip='always-miss', xip_contention=2),
         exp4 + 6 * 3 * L2, None),
        ('xip models leave SRAM code alone', 0x20000000, s4, 0xe, 4,
         BusModel(xip='always-miss', xip_contention=2), exp4, lambda c: c.bus_stats['xip_miss'] == 0),
        ('xip core1: SRAM loop not stalled, core1 refills run', 0x20000000, s4, 0xe, 4,
         BusModel(xip='core1', core1_every=2), exp4, lambda c: c.bus_stats['c1_refills'] >= 1),
        ('APB +4 (all): 2 APB accesses', 0x20000000, s3, 0x24, 4, BusModel(apb_wait=4), exp3 + 8,
         lambda c: c.bus_stats['apb_access'] == 2 and c.bus_stats['apb_wait_clk'] == 8),
        ('APB +4 random: within [0, 8]', 0x20000000, s3, 0x24, 4, BusModel(apb_wait=4, apb_pattern='random'),
         None, lambda c: exp3 <= c.cyc <= exp3 + 8 and c.bus_stats['apb_access'] == 2),
        ('APB model leaves SIO / SRAM alone (s1 in SRAM)', 0x20000000, s1, 0x8, 4, BusModel(apb_wait=4), exp1,
         lambda c: c.bus_stats['apb_access'] == 0),
    ]
    for name, base, code, stop, fdiv, bm, exp, chk in cases:
        c = _run_snippet(base, code, 0, stop, fdiv, bm)
        ok = (exp is None or c.cyc == exp) and (chk is None or chk(c))
        fails += 0 if ok else 1
        if verbose:
            print('%s  bus: %-56s %5d cycles%s' % ('PASS' if ok else 'FAIL', name, c.cyc,
                                                   '' if exp is None else ' (expected %d)' % exp))
    # S7a review fix: the data-load half of every XIP model (literal pools, flash tables). D: flash code
    # with pc-relative literals: 0 ldr r0,[pc,#0] (-> 0x04, the code's own line 0) | 2 b 8 | 4 literal ||
    # 8 ldr r1,[pc,#4] (-> 0x10, line 2) | a ldr r2,[pc,#12] (-> 0x18, line 3) | c ldr r3,[pc,#0] (-> 0x10,
    # line 2 again) | e (stop) || 10 literal | pad || 18 literal | pad. Instruction lines 0, 1; data lines
    # 0 (= the instruction line), 2, 3, 2. E: SRAM code reading flash through a register: 0 ldr r4,[pc,#8]
    # (r4 = the address at 0xc) | 2 ldr r0,[r4] | 4 ldr r1,[r4,#4] | 6 ldr r2,[r4,#8] | 8 ldr r3,[r4] |
    # a (stop) | c .word 0x10000010: data lines 2, 2, 3, 2. Each count = the same code with no flash access
    # (D in SRAM; E with r4 -> SRAM) + the line fills the model owes: cold (plain and every core1 model with
    # core1 idle) D 4 / E 2 misses; always-miss D 5 (line 0 data hits the instruction line; 2 after 3 misses
    # again) / E 3.
    sd = bytes.fromhex('0048' '01e0' 'efbeadde' '0149' '034a' '004b' 'c046' '11111111' '00000000' '22222222'
                       '00000000')
    se = bytes.fromhex('024c' '2068' '6168' 'a268' '2368' 'c046')
    base_d = _run_snippet(0x20000000, sd, 0, 0xe, 4).cyc
    base_e = _run_snippet(0x20000000, se + struct.pack('<I', 0x20000100), 0, 0xa, 4).cyc
    se += struct.pack('<I', 0x10000010)
    dcases = [
        # (name, base, code, stop, bus, expected cycles, xip_miss or None (plain: no stats))
        ('data: plain (no model), flash code + literals', F, sd, 0xe, BusModel(), base_d + 4 * L4, None),
        ('data: plain (no model), SRAM code, flash table', 0x20000000, se, 0xa, BusModel(), base_e + 2 * L4, None),
        ('data: cold + contention 2, flash code + literals', F, sd, 0xe, BusModel(xip_contention=2),
         base_d + 4 * 3 * L4, 4),
        ('data: cold + contention 2, SRAM code, flash table', 0x20000000, se, 0xa, BusModel(xip_contention=2),
         base_e + 2 * 3 * L4, 2),
        ('data: always-miss, flash code + literals', F, sd, 0xe, BusModel(xip='always-miss'), base_d + 5 * L4, 5),
        ('data: always-miss, SRAM code, flash table', 0x20000000, se, 0xa, BusModel(xip='always-miss'),
         base_e + 3 * L4, 3),
        ('data: core1 (idle), flash code + literals', F, sd, 0xe, BusModel(xip='core1', core1_every=1000),
         base_d + 4 * L4, 4),
        ('data: core1 (idle), SRAM code, flash table', 0x20000000, se, 0xa,
         BusModel(xip='core1', core1_every=1000), base_e + 2 * L4, 2),
        ('data: core1-sa (idle), flash code + literals', F, sd, 0xe, BusModel(xip='core1-sa', core1_every=1000),
         base_d + 4 * L4, 4),
        ('data: core1-sa (idle), SRAM code, flash table', 0x20000000, se, 0xa,
         BusModel(xip='core1-sa', core1_every=1000), base_e + 2 * L4, 2),
    ]
    for name, base, code, stop, bm, exp, nmiss in dcases:
        c = _run_snippet(base, code, 0, stop, 4, bm)
        ok = c.cyc == exp and (nmiss is None or c.bus_stats['xip_miss'] == nmiss)
        fails += 0 if ok else 1
        if verbose:
            print('%s  bus: %-56s %5d cycles (expected %d)%s' % (
                'PASS' if ok else 'FAIL', name, c.cyc, exp,
                '' if nmiss is None else ', %d XIP misses (expected %d)' % (c.bus_stats['xip_miss'], nmiss)))
    # xip core1: a flash loop under a saturating core1 costs more than cold (evictions re-miss, QSPI waits),
    # and a larger core1_every (lighter core1 load) never costs more than a smaller one.
    cold = _run_snippet(F, s4, 0, 0xe, 4, BusModel(xip_contention=0, apb_wait=0, xip='cold')).cyc
    heavy = _run_snippet(F, s4, 0, 0xe, 4, BusModel(xip='core1', core1_every=1))
    light = _run_snippet(F, s4, 0, 0xe, 4, BusModel(xip='core1', core1_every=1000))
    ok = (heavy.cyc > cold and heavy.bus_stats['c1_evictions'] > 0 and heavy.bus_stats['xip_wait_clk'] > 0
          and light.cyc <= heavy.cyc and light.cyc == cold)
    fails += 0 if ok else 1
    if verbose:
        print('%s  bus: %-56s %5d / %d / %d cycles (heavy / light / cold)' % (
            'PASS' if ok else 'FAIL', 'xip core1: heavy core1 > light core1 == cold (2-line loop)', heavy.cyc,
            light.cyc, cold))
    # xip core1-sa: a 2-line loop lives in 2 sets; a saturating core1 evicts it only when its random refill
    # hits one of them twice before the loop comes back -> cost between cold and 'core1', evictions rare
    sa = _run_snippet(F, s4, 0, 0xe, 4, BusModel(xip='core1-sa', core1_every=1))
    ok = (cold <= sa.cyc < heavy.cyc and sa.bus_stats['c1_refills'] > 0)
    fails += 0 if ok else 1
    if verbose:
        print('%s  bus: %-56s %5d cycles (cold %d .. core1 %d), %d refills, %d core0 lines evicted' % (
            'PASS' if ok else 'FAIL', 'xip core1-sa: cold <= set-assoc < core1 (2-line loop)', sa.cyc, cold,
            heavy.cyc, sa.bus_stats['c1_refills'], sa.bus_stats['c1_evictions']))
    # bad configurations are refused
    bad = 0
    for kw in (dict(xip='warm'), dict(xip_contention=-1), dict(apb_wait=-1), dict(core1_every=0),
               dict(apb_pattern='some')):
        try:
            BusModel(**kw)
        except SimError:
            bad += 1
    fails += 0 if bad == 5 else 1
    if verbose:
        print('%s  bus: invalid models refused (%d/5)' % ('PASS' if bad == 5 else 'FAIL', bad))
    return fails


def _main(argv):
    if len(argv) >= 2 and argv[1] == '--selftest':
        f = selftest()
        print('m0sim selftest: %s' % ('PASS' if not f else 'FAIL (%d)' % f))
        return 1 if f else 0
    if len(argv) >= 3 and argv[1] == 'carrier':
        # m0sim.py carrier <elf> [<expected B6|C2|C3|1.0.0>]: the carrier check (carrier_check); exit 1 on a
        # problem or a mismatch with the expected carrier, 2 if undeterminable
        want = argv[3] if len(argv) >= 4 else None
        try:
            facts, prob = carrier_check(Elf(argv[2]))
        except SimError as ex:
            print('m0sim carrier: ERROR %s' % ex)
            return 2
        if want is not None and facts['carrier'] != want:
            prob.append('carrier %s, expected %s' % (facts['carrier'], want))
        print('m0sim carrier: %s %s: carrier %s (rf_carrier_id %s), %d LEDs, LED program %s, info carrier=%s, '
              'LED frame %s bytes, stepped C2 tag policy %s%s' % (
                  'FAIL' if prob else 'PASS', argv[2], facts['carrier'], facts['id'], facts['leds'],
                  facts['led_program'], facts['info'], facts['frame_bytes'], 'yes' if facts['tag_stepped'] else 'no',
                  ('; ' + '; '.join(prob)) if prob else ''))
        return 1 if prob else 0
    if len(argv) == 3 and argv[1] == 'info':
        e = Elf(argv[2])
        print('ratio   %s' % e.detect_ratio())
        print('variant %s' % e.detect_variant())
        try:
            print('carrier %s' % e.detect_carrier())
        except SimError as ex:
            print('carrier ? (%s)' % ex)
        for n in ('demo14a_tag_run', 'rf_tag_engine_run', 'rf_tag_tx_at', 'rf_tag_engine_init'):
            print('%-22s %s' % (n, hex(e.func[n]) if n in e.func else 'missing'))
        print('rf_tag_stats_t %s' % (e.struct('rf_tag_stats_t'),))
        return 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(_main(sys.argv))
