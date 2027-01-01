<!-- SPDX-License-Identifier: MIT -->
# m0sim: tag-side cycle-budget check

`m0sim` runs the real rf2040 tag firmware ELF on a cycle-approximate RP2040
(Cortex-M0+) model. A scripted ISO/IEC 14443-A reader drives it, and the tool
checks that every answer leaves the tag on time. It exists because the
tag's n = 9 window is CPU work that is constant in clk_sys cycles. At
clk_sys = 10·fc (135.6 MHz) that window shrinks from 22.5–24.5k to
9.0–9.8k cycles (docs/clk-ratio-design.md §3). Host tests cannot see this;
only the compiled binary on a cycle model can.

The scratch simulator from the clock-ratio audit became this maintained tool
(docs/clk-ratio-design.md §4).

| File | Role |
| --- | --- |
| `m0sim.py` | M0+ cycle model, tag peripheral models, `TagBench` session runner (14A), `FelicaBench` (FeliCa), `Iso14bBench` (ISO 14443B: `EnvMeter` + `Pio0Env` for the PIO0 SM2 env meter), `Iso15693Bench` (ISO 15693), FeliCa, 14B and 15693 air helpers and card oracles, `--selftest`, `info <elf>` |
| `check_budget.py` | ISO 14443-A framing, reader-side crypto1, the NTAG and MF1 reader scripts, the FeliCa script (`--variant felica`), the 14B script (`--variant iso14b`), the 15693 script (`--variant iso15693`), the assertions and the tables |
| (app) | `m0sim.py`: `AppSpec`, `app_prepare` / `app_start` / `app_session` (the M3 app bench entry), `timer_isr_cost` + `Core.isr_start` (timer-ISR injection), `app_switch_matrix`, `app_chunk_gap`; `check_budget.py`: `app_suite`, `--switch-from`, `--isr-us`, `--chunk-ms`, `--rssi`, `--first-only`, `--app-only` (see [M3 app ELF](#m3-app-elf-bench-entry)) |
| `run_all.sh` | runs the self-test, then `check_budget.py` over the given ELFs; builds nothing |
| `check_carrier.py` | reader side: per-NET carrier pad waveform of the real ASK path (`rf_carrier_init`, `rf_field_on`, `rf_engine_reader_xfer` with `tx_mod` ASK, `rf_field_off`) on Pico and Zero; `PwmOut` slice model with CC / TOP double buffering and per-channel CSR inversion; see [Reader-side carrier drive](#reader-side-carrier-drive-check_carrierpy) |
| `check_sniff.py` | M3-S6 tag-on 14A sniff decode budget on the app ELF: `rf_sniff_dec_poll` over a synthetic two-meter capture with every flash fetch missing; see [Tag-on sniff decode](#tag-on-sniff-decode-check_sniffpy) |
| `requirements.txt` | pinned unicorn, capstone and pyelftools |

## Setup and running

The dependencies are optional for the project: nothing else needs them.

```sh
python3 -m venv /path/to/venv
/path/to/venv/bin/pip install -r tools/m0sim/requirements.txt

# self-test: instruction timing on hand-assembled snippets, crypto1 KATs,
# CRC_A, Miller and Manchester helpers, FeliCa CRC / reader TX / answer decoder,
# CRC_B, 14B reader lows / BPSK answer decoder, 15693 CRC / VCD pause
# positions / VICC answer decoder, the env-meter model vs pio_sim
/path/to/venv/bin/python tools/m0sim/check_budget.py --selftest

# Build an MF1 demo for each clock without a codegen baseline.
RF2040_VARIANTS=mf1 RF2040_RATIOS="25 10" RF2040_CODEGEN_SKIP=1 ./build.sh all
# Detect the clock and variant from the ELF and test both boards.
/path/to/venv/bin/python tools/m0sim/check_budget.py build-mf125/rf2040.elf
/path/to/venv/bin/python tools/m0sim/check_budget.py build-mf110/rf2040.elf --ratio 10 --variant mf1
# Test one board only.
/path/to/venv/bin/python tools/m0sim/check_budget.py build-mf125/rf2040.elf --board zero
```

### Integration

Build the tag variants, then run `run_all.sh` over their ELFs. Reader-only
ELFs are skipped, so passing every build directory is fine. By default
`./build.sh all` builds only r25 (339 MHz). Set `RF2040_RATIOS=10` for
r10 (135.6 MHz) or `RF2040_RATIOS="25 10"` for both. The directory suffix
`<R>` is the selected ratio, 25 or 10.

A FeliCa tag
ELF (`./build.sh all` builds it as `build-tagfelica<R>`) is detected as the
`felica` variant (see [FeliCa tag variant](#felica-tag-variant)), a 14B tag
ELF (`build-tag14b<R>`) as the `iso14b` variant (see
[ISO 14443B tag variant](#iso-14443b-tag-variant)), a 15693 tag ELF
(`build-tag15693<R>`) as the `iso15693` variant (see
[ISO 15693 tag variant](#iso-15693-tag-variant)).

```sh
for v in ntag mf1; do for r in 25 10; do
  a="-DRF2040_DEMO_TAG=ON"
  [ $v = mf1 ] && a="$a -DRF2040_DEMO_TAG_MF1=ON"
  RF2040_RATIOS="$r" RF2040_BUILD_DIR=/abs/b-$v$r RF2040_CMAKE_ARGS="$a" ./build.sh
done; done
M0SIM_PYTHON=/path/to/venv/bin/python tools/m0sim/run_all.sh /abs/b-*/rf2040.elf
```

`run_all.sh` runs every ELF for both boards. `--board pico|zero|both`
(first argument) or `M0SIM_BOARD` picks one:
`tools/m0sim/run_all.sh --board zero /abs/b-*/rf2040.elf`.

`run_all.sh` exits with:

- 0 when everything passes or is skipped;
- 1 on a budget violation;
- 2 on a setup or simulation error;
- 3 when the Python modules are missing.

On exit 3 a caller such as `tests/host/run.sh` should print SKIP with the
reason and carry on. `CHECK_BUDGET_ARGS="--t1 28 --id 000000000000"` gives a
quick single-case pass.

Each case takes about 7 s. One ELF with the default 4 cases per board,
for both boards, takes about 1 min.

## What is checked

Every case is one combination of board `--board` (default `both`: `pico`
and `zero`, see [Boards](#boards)), reader pause width `--t1` (default 28
and 40 /fc) and demo tag id `--id` (default all-zero, plus `5a3cc39669a5`). The
tag id sets `s_id` and with it the UID that `demo14a.c` derives. For each
case, the tool runs `demo14a_tag_run` for one session and feeds it these
frames.

**NTAG215 (7-byte UID):**

1. REQA, ANTICOLL `93 20`, SELECT CL1 (SAK cascade bit set), ANTICOLL `95 20`, SELECT CL2.
2. READ `30 00` (page 0 must match the UID and BCC0) and GET_VERSION.
3. HLTA (no answer), then REQA in HALT (no answer).
4. WUPA, then ANTICOLL with NVB `41`, `57`, `67` and `20` plus SELECT at both cascade levels, then HLTA.

**MF1 1K (4-byte UID, transport key FFFFFFFFFFFF):**

1. REQA, ANTICOLL, SELECT.
2. AUTH A block 3 followed by `{nr}{ar}`. The reader-side crypto1 checks `{at}` = suc96(nt).
3. Encrypted READ 1 and READ 3.
4. WRITE 1 command and data (both ACK), then a READ 1 read-back that must equal the written data.
5. Nested AUTH A block 7, which decrypts `{nt}` and checks its encrypted parity, then `{nr}{ar}`.
6. Encrypted READ 4, then encrypted HALT (no answer).
7. REQA in HALT (no answer), WUPA, ANTICOLL with NVB `41`, `57`, `67` and `20`, SELECT, HLTA.

**Assertions.** Any failure exits 1.

- **Fixed-n answers** (ATQA, anticollision, SAK): the first modulation edge
  must fall within [FDT(9), FDT(9) + 0.4 us] after the end of the last reader
  pause. It must never be early. FDT(n) is 128·n + 84 when the last PCD bit is
  1 and 128·n + 20 when it is 0. `err/fc` is that difference in 1/fc, and the
  window is [0, +5.42].
- **Non-fixed answers** (NTAG commands, everything after MF1 SELECT): the
  first modulation must be on the bit grid, i.e. in the same [0, +0.4 us]
  window around FDT(n), with n ≥ 9 and FDT(n) ≤ FDT(9) + limit. The limit
  is read from the source tree given by `--src` (default: the tree that holds
  this tool):
  - MF1: `MF1_RX_WAIT_NFC` from `src/mf1/mf1_reader.h`. This applies to
    every MF1 frame, including the WRITE data phase, although our reader
    waits `MF1_RX_WAIT_WRITE_NFC` there.
  - NTAG: `NTAG_ANSWER_WAIT_NFC` from `src/app/demo14a_cfg.h`.
- **Silence:** frames that must not be answered get no answer.
- **Content:** answers decode with the right length, parity, BCC, CRC_A,
  UID, SAK cascade bit, MF1 encrypted parity, `{at}` and read-back data. The
  answer is decoded from the TX FIFO words, i.e. the Manchester halves the
  firmware actually queued.
- **Engine counters** (`rf_tag_stats_t` from the ELF's DWARF): `late`,
  `overruns` and `rx_errors` must be 0, `frames` must equal the frames sent,
  and `answered` must equal the answers seen on air.
- **FIFOs and TX:** no pause-FIFO overflow, no TX FIFO over- or underrun, and
  TX is not disabled before the last half-bit.
- **Carrier pads during init:** every write to the carrier pads'
  `GPIOx_CTRL` during the real `rf_carrier_init()` is traced. Once a pad is
  routed (FUNCSEL not NULL), OUTOVER must be LOW after every write, and the
  call must leave both pads PWM / OUTOVER LOW / OEOVER HIGH. A
  `gpio_set_function()` before the override (it writes OUTOVER = NORMAL)
  fails this: the pad follows the PWM, and inverted channel B on a stopped
  slice drives high (DC across the coil). Reported per case.
- **Board-ID faults** (once per ELF, not per case): the firmware's own
  `rf_board_init()` alone, run four times with GP2/GP7 both high (must give
  Pico, DETECTED), both low (Zero, DETECTED), GP2 high + GP7 low and GP2
  low + GP7 high (an open joint on a Zero: must give Zero, MAJORITY, i.e.
  the banner warning, never a clean Pico). The pad and IO_BANK0 CTRL
  registers start at their RP2040 reset values for this probe, and every
  board-aware ELF must leave GP3 Hi-Z with no pull (FUNCSEL NULL) when it
  picked the Zero (GP3 is on the UART_RX net, Rev B6) and untouched (reset
  pull-down) when it picked the Pico. The check is not gated on a symbol of
  the fix (`rf_board_hiz_inputs` is gc'd when its call is dropped), so an
  ELF from before Rev B6 fails it. Each case then also runs the firmware's
  `rf_leds_init()` after `rf_board_init()` (same reset values; single-float
  helpers modelled in Python): the selected row's RGB pad must end with
  CTRL = 0x107 (FUNCSEL PIO1, OUTOVER INVERT for the Rev B6 Q2 inverting
  shifter, no other override), and no other pad's CTRL
  may move (ID pins aside); an ELF without `rf_leds_init` fails. A forced
  `RF2040_BOARD` build reports src FORCED and is skipped with a note.
  Counted in the `cases pass` total.

**Table columns:**

| Column | Meaning |
| --- | --- |
| `n` | bit-grid slot the answer started in |
| `err/fc` | first modulation edge minus ideal FDT, in 1/fc |
| `slack` | enable deadline minus the clk_sys at which `rf_tag_tx_at` was entered: ideal FDT(9) − LEAD for fixed answers, FDT(9 + limit/128) − LEAD for non-fixed. Negative means late. |
| `cpu` | clk_sys from the end of the last pause to `rf_tag_tx_at`, including the 288/fc silence detection |

For a NO ANSWER row, the tool attributes the cause from the per-frame
engine-counter deltas (`engine late +1`) and from whether, and how late,
`rf_tag_tx_at` was called.

`--profile` adds, per frame, the top functions by cycles from frame start to
TX enable.

### What-if mode

`--ratio 10 --force-ratio` runs a 25x ELF with a 135.6 MHz clock, which is
the audit's "option A" experiment. The tag-tick dividers follow the new ratio:
the PWM time-base divider the ELF writes (5) becomes R/5. Everything else
stays as compiled. Use it to see what a change would need before a real 10x
build exists. A real 10x ELF is detected as such and needs no flag.

## Boards

One firmware image serves a Pico-layout board and a Waveshare RP2040-Zero on
the Rev B shield (docs/board-design.md). The board is chosen at boot from
GP2 + GP7, and the tag hot path caches its board-derived pin state in RAM at init.
The cycle counts therefore have to hold for both pin maps.

| `--board` | tag-RX GPIO | IO_BANK0 INTR | GP2 + GP7 (pull-up on) | `rf_board_init()` picks |
| --- | --- | --- | --- | --- |
| `pico` | 15 | INTR1, shift 28 | both high (unconnected) | `RF_BOARD_PICO` |
| `zero` | 0 | INTR0, shift 0 | both low (shield GND) | `RF_BOARD_ZERO` |

- The tag-RX pin comes from the ELF's `rf_board_table` (DWARF layout of
  `rf_board_t`). The table above holds the [board pin assignments](../../docs/board-design.md), which
  are used only when the ELF has no table.
- The model drives SIO `GPIO_IN` bit `tag_rx` from the air and bits 2 and
  7 from the board. The `INTR` register and shift follow the pin.
- The firmware's own `rf_board_init()` runs in the model and detects the
  board from GP2 + GP7, exactly as on hardware. The tool then reads
  `rf_board` back and fails with exit 2 if it holds another board, as
  happens with a forced `RF2040_BOARD=PICO|ZERO` build run for the other
  board, or if `rf_board_src` is MAJORITY (one ID pin not modelled or not
  read).
- An ELF with `rf_board` but no `rf_board_init` gets `rf_board_select(id,
  FORCED)` instead.
- A pre-board ELF (single compile-time map, no `rf_board`) runs as `pico`
  only. `--board both` notes this, and `--board zero` is a setup error.

**Init (real, not stubbed).** Before `demo14a_tag_run()`, the tool calls
what `main()` calls in main.c's order, as far as the tag session depends on
it: `rf_board_init`, `rf_carrier_init`, `rf_modulate_init`, `rf_load_off`,
`rf_metronome_init`, `rf_engine_init` and `rf_tag_engine_init`. The bool
results must be true. Every hot-path cache is filled by the firmware itself,
for example tag.c's `s_hw` (pin shift, INTR pointer, FELL bit, DIP mask, MOD
mask) and the carrier's slice pointer. The SDK claim locks need the SIO
spinlocks, which the model always reports free. Clocks, UART, LEDs, host
detection and the DAC are not run, because the tag session does not touch
them.

## What is modelled

**Clock.** R = clk_sys cycles per 1/fc: 25 or 10. The tool reads R from the
ELF, from the `RF_SYSCLK_KHZ_NOMINAL` literal (339000 or 135600) in
`rf_clock_init`, or takes it from `--ratio`. Tag tick = R/5 clk (67.8 MHz).
The TX SM runs at 1 SM cycle per 1/fc.

**CPU: Cortex-M0+ TRM r0p1 timing**, charged per executed instruction
(capstone decode):

| Instruction | Cycles |
| --- | --- |
| ALU, MULS (the RP2040 has the single-cycle multiplier), CPSID/CPSIE, NOP, ADR | 1 |
| LDR/STR, all forms including literal | 2 |
| LDM/STM/PUSH | 1 + N |
| POP | 1 + N |
| POP {..., pc} | 3 + N, where N includes pc |
| B, BX, BLX, MOV/ADD pc | 2 |
| BL | 3 |
| B<cond> | 1 not taken, 2 taken |
| MRS/MSR/DMB/DSB/ISB | 3 |

**Bus.** These wait states are assumed, not measured:

| Region | Effect on a load or store |
| --- | --- |
| APB (0x40…) | +2 cycles |
| SIO (0xd0…, IOPORT) | single cycle, i.e. −1 versus SRAM |
| AHB-Lite, e.g. PIO (0x50…) | +0 |
| SRAM | +0 |

**XIP.** An instruction fetch or data read from flash costs 30 SCK ×
boot2 CLKDIV (4 at 25x, 2 at 10x) clk per uncached 8-byte line. The cache is
infinite but cold at the start of each session.

**SDK helpers.** Runtime init is not run, so the ROM-backed `__wrap_*`
helpers (mem*, division, ctz/clz) and stdio are replaced by Python
equivalents with nominal cycle costs. A helper called before TX is listed with
`-v`. The tag path itself must not call any of them; `check_ramfunc` already
enforces that. The firmware init runs for real (see [Boards](#boards)).

**PIO1 SM0, `rf_rx_pause`:** an event model of the program's documented
cycle accounting.

- The tick grid starts at the SM enable (CLKDIV restart).
- `hi` samples on ticks A + 23 + 2j after the previous qualified edge A, so
  each interval is odd and equals 2w + 5.
- A pause qualifies when the pin is low at A + 2, 6, 10 and 14.
- The word is pushed at tick A + 18, from the start of the next tick.
- Edges inside the 22-tick start-up blind window are dropped.
- The input synchroniser adds 2 clk.
- The RX FIFO is joined and 8 deep; on overflow the word is dropped and
  RXSTALL is set (sticky, W1C).
- FIFO clears via a FJOIN toggle (`pio_sm_clear_fifos`) are modelled.

**PIO1 SM1, `rf_tx_manchester`:**

- The TX FIFO is joined and 8 deep, and the first word is pulled at enable.
- The pull of word k is due 2048 SM cycles after word k−1 (32 halves × 64);
  a late push means an underrun, with the stall shifting the rest.
- The first modulation edge comes LEAD = 3 SM cycles after enable.
- The model provides TXFULL, TXEMPTY, TXSTALL, TXOVER and FLEVEL, and
  handles FIFO clear while stopped.
- On disable, the queued words are decoded into the PICC frame.

**PWM.** All 8 slices: CSR enable, DIV (integer), CTR (read and write), TOP.

**SIO GPIO_IN** reflects the board's tag-RX comparator pin through the
2-clk synchroniser, plus the GP2 and GP7 board-ID levels.

**IO_BANK0 GPIOx_CTRL** of the carrier pads: plain memory, with a write
trace during `rf_carrier_init()` (atomic aliases folded) for the carrier
check.

**SIO SPINLOCK0..31** always read as free (claimed), for the SDK claim locks
of the real init.

**IO_BANK0 INTR** for the board's tag-RX pin (INTR0..3 register and 4-bit
shift from the pin number): LEVEL_LOW/HIGH, plus EDGE_LOW/HIGH latches that
are write-1-to-clear (the pause-end probe).

**TIMER.** TIMERAWL/TIMELR at 1 MHz; the run ends by warping it past the
session length.

**Atomic aliases.** XOR, SET and CLR are folded onto the base register for
APB and AHB-Lite.

**Air.**

- The reader frames are 106 kbit/s modified Miller, as pause start times on
  the 128/fc bit grid.
- Each pause holds the comparator low for t1.
- The next frame starts 100 us (`--gap-us`) after the end of the PICC answer.
- When no answer is expected, the reader waits FDT(9) (+ limit) + 300 us.

## FeliCa tag variant

`--variant felica` (detected from `demo_felica_tag_run` +
`felica_tag_engine_run`, i.e. an `RF2040_DEMO_TAG_FELICA=ON` build; slice S5
of docs/m2c-felica-design.md, §13 and §15.4) runs
`demo_felica_tag_run(2000)` -> `felica_tag_engine_run` of the real ELF in
`FelicaBench` after the main.c init calls (with `felica_tag_engine_init` in
place of `rf_tag_engine_init`) and `demo_felica_set_id(<--id>)`.

**Air, reader -> tag.** The reader's 10 % ASK Manchester at 212 kbit/s
(1 = H,L; 0 = L,H; 6 preamble bytes 00, B2 4D, LEN..data, CRC-16/XMODEM,
one terminating H half; `felica_pcd_levels`) as the tag ENV comparator sees
it: low during every L half, so every L run is one dip of 160 or 320 ticks.
The same `PauseMeter` (the `rf_rx_pause` program's documented qualification,
word = (interval - 5) / 2, 8-deep FIFO, RXSTALL) turns each dip's fall into a
word. `--edges fall/rise[/jitter]` (1/fc, comma list, default `0/0,3/8/2`)
delays every comparator fall and rise and adds a seeded uniform jitter; a
jitter larger than the fall delay is refused (it could make the tag's view
of the command end earlier than the air's, which the "never early" check
measures against). A dip running from one frame into the next (back-to-back,
gap 0) is one dip.

**Air, tag -> reader.** `TxSmFelica` models PIO1 SM2 (`rf_tx_felica.pio`):
one half = `RF_TX_FELICA_HALF_CYCLES` (32) SM cycles at clk_sys / R,
autopull 32 (no gap at word boundaries), half 0 `RF_TX_FELICA_LEAD_CYCLES`
(0) SM cycles after the enable (both read from the generated header next to
the ELF, `rf2040_pio/rf_tx_felica.pio.h`, else from the `.pio`), an empty
FIFO stalls the OUT and HOLDS the pin level. The pin is sampled in the
middle of every half from the first load-on and decoded by
`felica_picc_decode` (written from BEH-FELICA-4, independent of the
firmware's encoder).

**Script** (`felica_script`): Polling FFFF TSN 0, TSN 3 (the cached
halves), TSN 3 with request code 1; Polling ABCD (foreign system code:
silent); Read Without Encryption of 1 block (82) and of 4 blocks (00..03,
service 000B); Write Without Encryption of block 01 (service 0009) and a
4-block read-back; a Read with a corrupted CRC (silent); two back-to-back
pairs, each a Polling followed by a Read starting 0 and 0.2 ms after the
Polling's command end (inside its slot wait: the Polling answer must be
abandoned, the Read answered); a final Polling. Expected responses come
from `FelicaCardOracle`: `felica_process()` of the same ELF on a second
core, on a card built like the demo's (`felica_defaults` + `felica_init`),
fed the same commands; the script adds structural checks (codes, IDm =
the id with its upper nibble cleared, status flags, the written block read
back).

**Assertions per case** (command end T_end = the end of the last CRC bit
on air, contract §2.1, without the comparator delay):

- Polling: first load-on within [T_end + SLOT0 + s * SLOT + OFFSET, +64/fc]
  of a slot s in 0..TSN, never early;
- other answers: first load-on >= T_end + `FELICA_TAG_MIN_TURN_NFC` and <=
  T_end + the PMm limit of the command (`felica_pmm_timeout_nfc` of PMm[5]
  for reads with n blocks, PMm[6] for the write, PMm taken from the
  oracle's Polling answer);
- answer bytes = the oracle's, CRC good, `FELICA_PICC_PREAMBLE_BITS` zeros,
  load off after the last CRC half (tail halves and the level held at the
  disable), no SM2 underrun, SM2 not disabled before the last CRC half;
- silent frames stay silent;
- engine counters: `late`, `rx_overrun`, `frame_err`, `field_resets` 0,
  `frames` = frames sent, `crc_err` 1, `answered` = answers on air,
  `abandoned` 2 (the back-to-back Pollings), `polls` >= 1; no pause-FIFO
  overflow, no SM2 FIFO overflow, one RX session, one calibration, SM1 never
  enabled;
- IRQ-masked stretches (PRIMASK traced from CPSID/CPSIE/MSR) inside the
  engine session: each <= the air time of the reader frames it overlaps +
  0.3 ms (the contract's guard) + the SM2 enable..disable time of the
  answers it overlaps. The margin against `FELICA_IRQ_GUARD_TICKS`
  (0.295 ms) alone is printed: the Polling TX tail exceeds it by the TX
  epilogue (SM2 re-arm, drain, return, unmask: ~0.3 us at r25, ~0.9 us at
  r10);
- board-ID probe as for 14A.

Defaults: 2 edge models x 2 ids (`--id`, 8-byte IDm sources, default
`0123456789abcdef,a55a3cc3966900ff`) x 2 boards = 8 cases + 4 board-ID
cases = 12. One case takes about 14 s at r25 and 6 s at r10: one ELF on
both boards takes about 2 min at r25 and 1 min at r10.

Model limits specific to FeliCa: the threshold calibration
`rf_thresh_cal_tag_env` is stubbed (returns a fixed duty: DAC + 2-pole
filter + 75 ms of busy waits are not modelled); no field gap, no reader
clock drift, no ASK slope beyond the edge delays, no self-reception dips;
IRQs are traced, never raised (the engine's clock catch-up after an IRQ is
host-tested, fwtest_felica_tag_engine.c); slot policy 1
(`FELICA_TAG_SLOT_POLICY`) is accepted (any slot 0..TSN) but the default
build uses policy 0; `-D` overrides of the FeliCa constants given to a build
are not seen (the tool reads the source defaults).

## ISO 14443B tag variant

`--variant iso14b` (detected from `demo_14b_tag_run` + `iso14b_tag_engine_run`,
i.e. an `RF2040_DEMO_TAG_14B=ON` build; slice S5 of docs/m2c-iso14b-design.md,
§13 and §15 "S5 as built") runs `demo_14b_tag_run(2000)` ->
`iso14b_tag_engine_run` of the real ELF in `Iso14bBench` after the main.c
init calls (with `iso14b_tag_engine_init` in place of `rf_tag_engine_init`)
and `demo_14b_set_id(<--id>)` (the CHINA_II UID; the PICC seed is derived
from it by the demo).

**Air, reader -> tag.** The reader's 10 % ASK NRZ-L at 106 kbit/s
(`iso14b_pcd_lows`: SOF low / high, per byte start 0, 8 data bits LSB first,
stop 1, EGT high, EOF low; the field stays on) as the tag ENV comparator sees
it: low during every logic-0 stretch. `--pcd sof0/sof1/egt/eof[/fall/rise/jit]`
(etu, then 1/fc; comma list, default `10/2/0/10,11/3/1/11/3/8/2`: the ISO
minimum SOF / EOF on ideal air and the ISO maximum with a 1-etu PCD EGT on a
slow comparator) sets the frame shape and delays every comparator fall and
rise, with a seeded uniform jitter; a jitter larger than the rise delay is
refused (the EOF rise is the TR0 reference and must never be seen early).

**Env meter (PIO0 SM2).** `EnvMeter` is an event model of `rf_rx_env.pio`
at clk_sys / `RF_TAG_ENV_CLKDIV` (one SM cycle = one tag tick) on the board's
tag-RX pin: START / END words from the program's documented cycle accounting,
the 2-flop input synchroniser, 8-deep joined RX FIFO, `push noblock`
(a full FIFO drops the word and sets RXSTALL). `check_budget.py --selftest`
cross-checks it word for word and push tick for push tick against
`tests/host/pio_sim.py` executing the program's real instruction words
(assembled by `tools/pioasm_lite.py`) at the tag dividers 5 and 2 on random
traces. `Pio0Env` models the PIO0 registers `rf_tag_env_rx_*` touches (CTRL
enable / restart strobes, FSTAT / FLEVEL / FDEBUG, RXF, TXF, SHIFTCTRL FIFO
flushes, SMx_INSTR execs) and checks every enable: X = `RF_RX_ENV_X0`,
OSR = g, the PC on `idle` of a loaded copy of the program (words from the
generated header next to the ELF), integer CLKDIV = R / 5, JMP pin = the
tag-RX pin, CLKDIV_RESTART set. Every other bench leaves PIO0 plain memory.

**Air, tag -> reader.** `TxSmFelica` with 8-cycle chips models PIO1 SM2
(`rf_tx_chip.pio`: `RF_TX_CHIP_CYCLES` 8 at clk_sys / R, lead
`RF_TX_CHIP_LEAD_CYCLES` 0, autopull 32, a stall holds the level). The pin is
sampled in the middle of every chip from the first pull and decoded by
`iso14b_picc_decode` (written from ISO/IEC 14443-2 and contract §2.2 / §7.1,
independent of `iso14b_picc_chips`): subcarrier periods of 2 chips, (1,0) = the
TR1 phase = logic 1, (0,1) = logic 0, a reversal inside a period is invalid.

**Script** (`iso14b_script`, CHINA_II, contract §9.3): REQB N=1, WUPB N=1,
REQB N=16 until the card draws a slot > 1, a Slot-MARKER of another slot
(silent) and, back to back 1 etu after its EOF, the Slot-MARKER of the drawn
slot; ATTRIB; the raw UID command `00 36 00 00 08` (UID + `90 00`); an unknown
command (silent); the UID command with a bad CRC (silent) and, back to back,
the good one; HLTB TR2 min (1792/fc) after that answer; REQB in HALT
(silent); WUPB with a bad CRC (silent) and, back to back, WUPB (wakes); REQB
with the extended-ATQB bit (3-byte ProtInfo: still 12 bytes). Expected answers
come from `Iso14bCardOracle`: `iso14b_picc_prepare` / `_commit` of the same
ELF on a second core, on a card built like the demo's (`iso14b_china2_card` +
`iso14b_picc_init` with the demo's seed rule); the script checks them against
the CHINA_II facts (ATQB `50 00000000 D103860C 008080`, ATTRIB answer `00`,
HLTB answer `00`, UID + `90 00`) independently.

**Assertions per case** (T_end = the PCD EOF rise on ideal air, without the
comparator delay):

- ATQB: first chip within [T_end + 1024/fc, T_end + 4096/fc] (TR0min ..
  TR0max for an ATQB), never early, for 10- and 11-etu EOFs;
- other answers: first chip >= T_end + 1024/fc and <= T_end + FWT(card FWI);
- every answer on schedule: first chip = T_end + `ISO14B_PICC_TR0_NFC`
  (1152/fc) + the comparator rise delay, within -(jitter + 1) .. +(jitter +
  8)/fc (env START latency, synchroniser, e16 anchor, TX poll granularity).
  An answer that fell back to "now + `ISO14B_TAG_TX_AHEAD_TICKS`" (CPU late)
  fails it: this is the §2.4 proof that the cached ATQB chips are never late.
  The CPU time from the EOF rise to the `rf_tag_tx_chip_at` call and the slack
  to TR0 are printed;
- every answer: chip 0 load on; TR1, SOF0, SOF1, EGT and EOF chip counts =
  the `iso14b_codec.h` defaults; every bit constant for 1 etu and every
  character on the etu grid of the first start bit (phase reversals only
  there); >= TAIL load-off chips after the EOF and load off at the SM2
  disable; SM2 not disabled before the EOF ended; no SM2 underrun; bytes =
  the oracle's, CRC_B good;
- silent frames silent; one answer per frame;
- engine counters: `frames` = frames sent, `crc_err` 2, `frame_err`,
  `late`, `rx_overrun`, `field_resets` 0, `answered` = answers on air,
  `atqb` = ATQBs, `ignored` = good-CRC frames without an answer;
- no env-FIFO overrun (RXSTALL / dropped word), no SM2 FIFO overflow, PIO1
  SM0 (pause meter) and SM1 (14A TX) never enabled, one env start per answer
  + 1, every env arm right, one engine run, one calibration, the firmware PICC
  seeded as the oracle;
- e16 (`rf_tag_env_rx_start`'s time-base anchor, `RF_TAG_ENV_TB_OFFSET`):
  e16 minus the modelled counter at env tick 0 within the contract's +-4
  ticks for every tick-0 lag 1..R/5 clk (CLKDIV_RESTART puts tick 0 1..div clk
  after the enable store; the model cannot know which), printed per lag;
- IRQ-masked stretches (PRIMASK traced) inside the session: each <= the
  frames and answers it overlaps + 20 us (the TX epilogue: SM2 re-arm, env
  restart, unmask);
- at 10·fc: `iso14b_tag_dec_edge` and `iso14b_tag_dec_idle` <= 150 clk per
  call (entry -> return, contract §6.3); the maxima and means of both and of
  `iso14b_env_acc_step` are printed at both ratios, with the env FIFO
  high-water mark and the longest visible -> popped wait of a word;
- board-ID probe as for 14A.

Defaults: 2 PCD shapes x 2 UIDs (`--id`, 8-byte, default
`0123456789abcdef,a55a3cc3966900ff`) x 2 boards = 8 cases + 4 board-ID cases =
12. One case takes about 9 s at r25 and 4 s at r10 (one ELF on both boards:
about 1.5 min at r25, 40 s at r10).

Model limits specific to 14B: `rf_thresh_cal_tag_env_14b` is stubbed (returns
a fixed duty); no field gap (the field-reset path is host-tested,
fwtest_iso14b_tag_engine.c), no reader clock drift, no ASK slope beyond the
edge delays, no self-reception of the tag's own load modulation at its
comparator (the engine restarts the env meter after every answer anyway);
IRQs are traced, never raised (the clock catch-up after one is host-tested);
`-D` overrides of the 14B constants given to a build are not seen (the tool
reads the source defaults).

## ISO 15693 tag variant

`--variant iso15693` (detected from `demo_15693_tag_run` +
`iso15693_tag_engine_run`, i.e. an `RF2040_DEMO_TAG_15693=ON` build; slice
S5 of docs/m2c-iso15693-design.md, §13 and §15 "S5 as built") runs
`demo_15693_tag_run(2000)` -> `iso15693_tag_engine_run` of the real ELF in
`Iso15693Bench` (a subclass of `Iso14bBench`) after the main.c init calls
(with `iso15693_tag_engine_init` last) and `demo_15693_set_id(<--id>)` (the
flash-ID source of the generic card's UID: `fid[3..7] 01 04 E0`, the 16-slot
inventory slot is `fid[3] & 0x0F`; the defaults give slots 0 and 13).

**Air, VCD -> VICC.** `iso15693_vcd_falls` (ISO/IEC 15693-2, contract §2.2):
the SOF pauses at 0 and 640/fc (1-of-4) or 896/fc (1-of-256), data from
1024/fc, a pause at 256 v + 128 in each symbol, the EOF pause 256/fc after the
last symbol; a lone EOF is one pause. The tag ENV comparator is low for every
pause. `--vcd pause/fall/rise/jitter[/ripple]` (1/fc; default
`128/0/0/0,81/3/6/2,128/10/12/2/1`: ISO's longest 100 % pause on ideal air,
ISO's shortest on a slow comparator, and a 10 % ASK trace with slow crossings
and comparator chatter next to both crossings) sets the pause width, delays
every crossing with a seeded jitter (<= the rise delay: the EOF rise is the t1
reference) and, with `ripple` 1, adds one short high 2..20 ticks after the fall
crossing and one 2..20 ticks before the rise crossing. The env meter is the 14B
`EnvMeter` + `Pio0Env` (see below).

**Air, VICC -> VCD.** PIO1 SM2 runs `rf_tx_chip` at the SMx_CLKDIV the
firmware wrote (`TagPeriph` decodes it at every enable; 15693 wants
`RF_TX_CHIP16_CLKDIV` = 2R, so 8 SM cycles = 16/fc chips). The pin is sampled
mid-chip from the first pull and decoded by `iso15693_vicc_decode` (written
from ISO/IEC 15693-2 and contract §2.2 / §7.1, independent of
`iso15693_vicc_chips`): periods of 2 chips, (1,0) one fc/32 pulse, (0,0)
none; m = 1 (high rate) or 4 (low rate); SOF 24m none + 24m pulses + 8m none
+ 8m pulses, bit 0 = 8m pulses + 8m none, 1 = the reverse, LSB first, EOF 8m
pulses + 8m none + 24m pulses, then load off.

**Script** (`iso15693_script`, the generic SLIX-like card, contract §9.3):
1-slot inventory; 16-slot inventory + 15 lone EOFs (the answer only in the
card's slot); an inventory with the sub-carrier flag (silent); an inventory
with a bad CRC (silent); stay quiet (silent); an inventory in QUIET (silent);
select; system information; read multiple 28 blocks + security; write block 5
with the option flag (silent) and its lone EOF `ISO15693_VCD_OPT_EOF_DELAY_US`
later (the answer); read block 5 as a 1-of-256 request; a low-rate inventory
and a low-rate read multiple of 9; then the 162-byte answer (TX_MAX 160 +
CRC: read multiple of 53 blocks of 3 B on a patched card image: the bench
re-points the firmware's card and the oracle's at the same memory before that
frame). A request after an answer starts t2 (4192/fc) after its EOF, after a
silent frame t3 (6432/fc) after the EOF rise. Expected answers come from
`Iso15693CardOracle` (`iso15693_vicc` of the same ELF on a second core, card
built like the demo's: `iso15693_generic_card` + `iso15693_vicc_init`); the
script checks them against the generic-card facts independently.

**Assertions per case** (T_end = the VCD EOF pause end on the air):

- t1: first chip within [T_end + 4320/fc, T_end + 4384/fc], never early;
- on schedule: first chip = the env START the firmware took as the EOF rise +
  21760 ticks (t1) - `ISO15693_TAG_RISE_LAG_TICKS`, within -2 .. +2 ticks +
  24 clk (the e16 anchor and the HAL's enable poll: `rf_tag_tx_chip16_at`
  spins 13 clk per iteration, then ~6 clk to the CTRL store);
- first load-on chip 768/fc (3072/fc low rate) after the first chip; every pin
  segment on the 16/fc chip grid; SOF, 8m pulses per modulated half, EOF;
  >= `ISO15693_VICC_TAIL_CHIPS` load-off chips and load off at the SM2
  disable; SM2 not disabled before the EOF ended; no SM2 underrun;
- bytes = the oracle's, CRC good; silent frames silent (the 16 slots, stay
  quiet, QUIET, bad CRC, the option write until its EOF);
- the CPU time EOF rise -> `rf_tag_tx_chip16_at` entry <= the t1 budget
  (21760 - `RF_TAG_TX_MIN_AHEAD_TICKS`) x R/5 clk = 107440 (r25) / 42164
  (r10) clk, and the 162-byte encode (`iso15693_vicc_prepare` +
  `iso14b_crc_ok` + `iso14b_crc_append` + `iso15693_vicc_chips`) within it;
- engine counters (`frames`, `lone_eofs`, `crc_err` 1, `answered`,
  `low_rate`, `coding256`, `dual_sub`, `ignored`; `late`, `rx_overrun`,
  `frame_err`, `field_resets`, `too_long`, `clock_gaps` 0), taken when the
  script ends, before the bench's 100 s session-end timer jump; after it only
  one `clock_gaps` + one `clock_catchups` (the jump itself, read by the loop
  depending on its phase) may follow (15693 review fix [R-3]);
- one engine run. The demo probes ENV once. The app starts NFC-V without a
  probe and must write `RF_DAC_DEFAULT` (480 at r10, 960 at r25) before
  engine entry. Idle threshold recovery runs between chunks;
- no env-FIFO overrun, no SM2 FIFO overflow, PIO1 SM0 / SM1 never enabled,
  SM2 CLKDIV = 2R at every TX enable, one env start per answer + 1, every
  env arm right, e16 within +-4 ticks;
- IRQ-masked stretches (PRIMASK traced) <= 50 ms and <= the frames and
  answers they overlap + 20 us;
- at 10·fc: `iso15693_tag_dec_edge` and `iso15693_tag_dec_idle` <= 200 clk
  per call (entry -> return, contract §6.3);
- board-ID probe as for 14A.

Measured (r10, both boards, all 12 cases): t1 4353.3 .. 4363.3/fc, schedule
+4.5 .. +11.0 ticks, `_edge` <= 194 clk (81/fc pauses on the slow
comparator: the rise confirms the fall) and `_idle` <= 185 clk, EOF rise ->
TX entry <= 23027 clk of 42164 (the 162-byte answer; its encode 22140 clk),
env FIFO max 1 word, the longest masked stretch 49.51 ms (the 162-byte
answer: 41682 chips = 49.18 ms on air, + t1; contract §7.1 cap 49.55 ms) with
<= 8.1 us beyond the frames and answers.

Defaults: 3 VCD shapes x 2 ids (`--id`, 8-byte flash IDs, default
`5a3cc3a0123456ff,0123456d89abcdef`) x 2 boards = 12 cases + 4 board-ID
cases. One case takes about 100 s at r10 and 250 s at r25 (one ELF on one
board: about 10 / 25 min): use `--board`, `--vcd` and `--id` for a quick
pass. At r25: t1 4352.4 .. 4362.2/fc, schedule +1.0 .. +3.6 ticks, EOF rise
-> TX entry <= 50287 clk of 107440 (a lone EOF, decided at f0 + 10044 ticks).

Model limits specific to 15693: `rf_thresh_cal_tag_env` is stubbed; no field
gap and no reader clock drift (both host-tested: fwtest_iso15693_tag_engine.c,
test_air15693.c); the 10 % ASK model is the comparator's view only (delays,
jitter, chatter), not the envelope; the tag does not see its own load
modulation; IRQs are traced, never raised; `-D` overrides of the 15693
constants given to a build are not seen.

## M3 app ELF (bench entry)

The `app` variant of `./build.sh all` writes `build-app25/rf2040.elf`
by default. To build both `build-app25` and `build-app10` for the simulator
without a codegen baseline, run

```sh
RF2040_VARIANTS=app RF2040_RATIOS="25 10" RF2040_CODEGEN_SKIP=1 ./build.sh all
```

The M3 app (`RF2040_APP=ON`, [build notes](../../docs/m3-design.md#111-构建))
has no demo entry and boots two cores. m0sim models one core with no SIO FIFO,
USB, I²C or flash programming and skips `main`. An app ELF (`rf_pers_start` / `rf_pers_run`
linked, no demo symbol) is benched through the **personality runtime** instead:

- **Init** (`m0sim.APP_INIT_SEQ`): main.c's RF claim in its order:
  `rf_board_init`, `rf_carrier_init`, `rf_dac_init`, `rf_modulate_init`,
  `rf_load_off`, `rf_metronome_init`, `rf_engine_init`, `rf_tag_init`,
  `rf_tag_sm2_preload`. The status slot, mailboxes, log, watchdog and core1
  are not RF and are left out (the chunk-gap part runs them).
- **Start** (`app_start`): `rf_pers_lookup(Mode, RFConfig)` and
  `rf_pers_start(desc, image, 4096)` on a slot image injected into model RAM
  (the staging window the dispatcher lends), the image padded with 0xFF like
  an erased slot tail. Checked: RF_OK, `rf_pers_running()`, the PIO1 SM2
  owner of the personality (`rf_tag_sm2_owner`). `rf_pers_loaded` is
  checked when it is linked (garbage-collected from the S1 image).
- **Session** (`app_session`): `rf_pers_run(chunk_us, &acc)` until the
  script is done, by default **one chunk of the session**, the demo's single
  engine run, so every per-session assertion of the demo benches holds
  unchanged. Checked on top: one chunk, RF_OK, the `rf_pers_stats_t` sum
  equal to the engine's counters.

| `--variant` | Mode / RFConfig | Image (= the demo's card) |
| --- | --- | --- |
| `ntag` | 0x0002 / 0 (NTAG215) | `ntag21x_init(NTAG215, 04 id0..id5)`'s 135 pages, built in Python (`app_image_ntag`) |
| `mf1` | 0x0004 / 0 (4B1K) | `mf1_card_default(1K, id2..id5)`'s 64 blocks (`app_image_mf1`); ATQA / SAK from the Mode |
| `felica` | 0x0200 / 0x09 | the card oracle's `felica_defaults(idm) + felica_init` card written into the §4.4 layout (`app_image_felica`); the card `rf_pers_start` builds (seen at its `felica_init`) is compared byte for byte with the oracle's before the session |
| `iso14b` | 0x0020 / 0 (CHINA_II) | the UID; the card oracle takes the PICC seed the firmware's `iso14b_picc_init` got (`rf_pers.c` seeds from a UID hash xor the start time; the demo's seed is `b14_seed(uid)`) |
| `iso15693` | 0x0009 / 0 (iSLIX; N = 28 from the SLIX UID) | `iso15693_generic_card(fid)` (not linked in the app) rebuilt in Python (`app_generic15693`); the card oracle is written field by field from it, and the firmware's card at the engine entry is compared with the oracle's struct byte for byte (memory pointer aside) |

An app ELF needs `--variant`; without it `check_budget.py` runs the **app
suite** (`app_suite`, also what `run_all.sh` and `tests/host/run.sh` do):

1. **benches:** each of the five variants, every shape / id / board of its
   demo bench, the timer ISR injected (below);
2. **switch:** each variant's bench (first shape and id, both boards) after a
   start of another personality (`--switch-from`; ring
   `APP_SWITCH_RING`: ntag ← iso15693, mf1 ← felica, felica ← iso15693,
   iso14b ← iso15693, iso15693 ← felica), so the §3.6 switch sequence
   (stop, field and load off, the previous engine's `_deinit`, the new
   `_init`, threshold, image) runs right before the timed session;
3. **matrix:** every ordered pair (A, B), A ≠ B, back to back on one model
   (an `Iso15693Bench` with muted listeners models every engine's
   peripherals): start A, a 1 ms idle `rf_pers_run`, start B, a 1 ms idle
   chunk. Checked: every start (as above), RF_OK and exactly one engine entry
   per chunk, no PIO0 env-SM arm error, no TX CLKDIV error;
4. **gap:** the chunk gap of §2.3 (run → return → mailbox check → run)
   through the **real dispatcher**: `rf_status_init`, `rf_mb_init`,
   `rf_dispatch_init`, the image in flash slot 0 (the XIP no-alloc alias is
   mapped for `rf_hook_slot_read`), a TAG_START request pushed with
   `rf_mb_req_push`, then `rf_dispatch_main()` for the start and all
   listening windows. Running the full loop includes the branch and
   flash fetch between iterations. The model simulates 300 µs of silence, then
   advances the timer to the duration passed to the engine. This follows
   C2's variable window lengths. It runs 12 windows for NTAG, MF1 and
   ISO 15693 to include repeated threshold changes. Six windows for FeliCa
   and Type B cover their idle reset before the 2 s recalibration.
   Each session must acknowledge TAG_START with RF_RC_OK and record an
   idle reset in a measured gap. The model empties the shared XIP cache at every engine
   return and injects the timer interrupt during simulated execution.

   Each gap must fit in 200 µs (`APP_GAP_MAX_US`). The report shows the
   measured maximum and the maximum with a timer allowance. If no timer
   interrupt landed between the engine return and its next entry, the
   check reserves the measured cost of one interrupt in that gap. A gap
   that already includes an interrupt keeps its measured duration. Use
   `--isr-us 0` to disable both injection and the allowance.

   The default runs use ADC counts 0 (no field) and 2000 (field present)
   on images with `rf_rssi_init`. Images without RSSI get one run. Use
   `--rssi N` for a single reading from 0 to 4095. The model sets
   `RESETS.RESET_DONE`, `ADC.CS` READY and `ADC.RESULT` to support
   the firmware ADC driver. Each RSSI session must read the ADC at
   startup and after every engine return.

   On C2 Zero, NTAG and MF1 must start at low duty (480 at r10,
   960 at r25) and stay there without a field. The setter hook catches
   brief changes between engine calls. This also covers ISO 15693 on
   both C2 boards with RSSI. A reading of 400 or more indicates a field
   with the default settings. The firmware can then switch the DAC
   between chunks. The default field test requires a switch to high
   and a later return to low in distinct measured gaps on these C2
   paths. Explicit `--rssi N` reports the writes without requiring that
   sequence, for experiments with different dwell times. B6, C3 and
   1.0.0 images skip the C2 duty rules.
5. **Carrier** (`app_carrier`): the carrier
   revision the image was built for, read from the one-byte flash constant
   `rf_carrier_id` (B6 = 6, C2 = 2, C3 = 3, 1.0.0 = 4; `Elf.detect_carrier`), and its
   consistency with the image (`carrier_check`): the LED program
   (`rf_ws2812.pio` for B6 / C2, `rf_ws2812_sk6812d.pio` for C3 and 1.0.0, told apart by
   the first instruction's delay), the USB `info` text's `carrier=<name>`
   and the LED frame buffer `s_frame` (pixels × 3: 36 for B6, 12 for C2 /
   C3 and 1.0.0). `--carrier B6|C2|C3|1.0.0` pins the expected carrier. An image whose info
   text names a carrier but lacks the symbol is an error; an ELF from
   before the carrier option (no symbol, no `carrier=`) falls back with a
   warning to the LED program or an adjacent `CMakeCache.txt` (C3 LEDs ->
   C3, otherwise C2, the pre-carrier bench image; B6 cannot be told apart)
   and skips the frame check. The same check runs standalone as
   `m0sim.py carrier <elf> [B6|C2|C3|1.0.0]` and in `tests/host/run.sh`
   (`RF2040_CARRIER_REV_ELFS="[<carrier>:]<elf> ..."`, default the
   `build-app<R>` ELFs).

1.0.0 images require the Zero map. The carrier, decode and budget tools
select Zero for 1.0.0 with `--board both` and reject explicit `--board pico`.
The host runner defaults to `RF2040_BUDGET_BOARDS=both`, so a single
invocation can cover both C2 module maps and the 1.0.0 Zero map.
The [four app checks](../../README.md#测试和源码) need both clocks for
each carrier. Set `RF2040_RATIOS="25 10"` on both carrier builds.
`tests/check_apps.sh` passes the expected carrier and clock ratio.
Both `check_budget.py` (including `--app-only`) and `check_decode.py`
reject a mismatched `--ratio 10` or `--ratio 25` before running cases.

`--app-only benches|switch|matrix|gap|carrier` runs one part; `--first-only` keeps
the first shape and id; `--chunk-ms` splits a bench session into chunks
(diagnostic: the demo assertions assume one engine run).

For NTAG and MF1 app benches, the first case on each selected board checks
that the target personality requests the low DAC duty (480 at r10, 960 at
r25) before the first NFC-A engine entry and runs zero automatic field probes
in that interval. With `--switch-from`, the check starts at the target
personality's `rf_pers_start` call, after the previous personality's startup.

**Timer-ISR injection** (`--isr-us`, default 1000 for an app ELF, 0 = off;
demo ELFs: always off). `Core.isr_start(period, cost)` makes one TIMER_IRQ_3
entry due every period; it is taken at the first instruction with PRIMASK
clear at or after its due time (a masked stretch pends it; due times during
it coalesce, as one NVIC pending bit does) and adds its cost to the clock,
stealing that time from whatever runs: the engines' IRQ-enabled idle loops,
`rf_pers_run`, the dispatcher. The cost is **measured on the ELF's own SDK
code** (`timer_isr_cost`): the default alarm pool initialised, one sleep
alarm due, `alarm_pool_irq_handler` (the vector-19 entry the init installs)
run with IPSR 19 and a **cold XIP cache**, plus 15 + 15 clk exception entry
/ return: 8370 clk at r25 (24.7 µs), 4410 clk at r10 (32.5 µs). Per-call
CPU measures (the decoder budgets) subtract injected ISR time taken inside
the call; every other assertion sees the stolen time. The suite fails a case
in which no ISR was taken inside the engine. On the RP2040 no default-pool
alarm is pending while an engine runs (§1, the debug-build ARMED check), so
this is a pessimistic what-if, not the expected load.

Not in S1 (M3-S7): `--xip always-miss --xip-contention 2` and the continuous
core1 XIP case, APB +4 contention, the sniff decode budget; the demo-ELF runs
stay until S7 retires them. (M3-S7a: the bus models and the decode bench are
in [Core1 bus contention](#core1-bus-contention-decode-bench-m3-s7a).)

## Reader-side carrier drive (`check_carrier.py`)

Rev B6 swapped the Zero's carrier nets (GP29 = channel B = net CARR_A), and
the firmware equalises that at boot: per board, the channel on net CARR_A
is non-inverted and the one on net CARR_B inverted, and the ASK CC word's
halves are swapped on a Zero (docs/board-design.md "Rev B6 pin map").
`check_carrier.py` checks the result on the real reader ELFs (felica,
iso14b, iso15693, reader; and the M3 app ELF, which links the same reader
engine and boot path: m3-design.md §15.8), both boards, both ratios:

```sh
python tools/m0sim/check_carrier.py build-felica25/rf2040.elf --board both
python tools/m0sim/check_carrier.py --selftest   # PwmOut model only
```

Sequence per board: `rf_board_init` (GP2/GP7 modelled), `rf_carrier_init`,
`rf_metronome_init`, `rf_engine_init`, `rf_field_on`, one ASK transfer
(`rf_engine_reader_xfer`, `tx_mod` 1, no capture), `rf_field_off`; two
scripts: unit 32/fc (first action at the ASK level, single and double
halves) and unit 64/fc (the TOP-retarget path). The carrier slice is
replayed per clk_sys count with `PwmOut` (output high while CTR < CC, then
XOR the channel's CSR A_INV / B_INV; CC and TOP latch at the wrap while
running, immediately while stopped, as pico-sdk `pwm.h` states; the
metronome's INTR wrap flag from the same model), the two pads from their
IO_BANK0 CTRL (FUNCSEL / OUTOVER / OEOVER). The simulator uses a separate copy of the board pin assignments.

| check | what |
|---|---|
| C1 | no net high from `rf_carrier_init`'s first routing write to its end, both driven low after it and once `rf_field_off` has returned |
| C2 | with both pads released, every count: CARR_A high on 0..LEVEL-1 (ASK 0..A-1), CARR_B low on 0..LEVEL-1 (ASK 0..B-1); which periods are ASK comes from the transfer's action script and the store times, not from the CC word |
| C3 | Pico vs Zero per-net sequences (aligned at `rf_field_on`) identical outside the two pad-switch windows; CC store timing identical |
| C4 | ASK run lengths = ticks x unit carrier periods, +-1 (wrap-poll jitter, rf_engine.h) |
| C5 | per board, one `rf_metronome_wait_timeout`-return → CC store path for every ASK and nominal edge (no level branch; a skew both boards share passes C3 / C4) |

Build numbers: `RF_CARRIER_DIFFERENTIAL` from `config/rf2040_pins.h`
(`--diff 0|1` overrides), A / B the header defaults for that topology
(single-ended: B = A, CARR_B then expected in phase) or `--ask A,B`,
cross-checked against the ELF's `rf_carrier_hw.cc_ask` initialiser
(`RF_CARRIER_CC_ASK` of the build): an override the script was not told
about is a setup error (exit 2). `--skip-non-reader` exits 0 for tag
builds (`run_all.sh` uses it; `tests/host/run.sh` runs it on every
existing reader `build-<v><R>` ELF and `build-app<R>`).

Printed per board and script: the CC words written, nominal / ASK counts
checked, ASK run lengths, the CC store lag from the metronome wrap (poll
jitter included) and from the `rf_metronome_wait_timeout` return (the fixed
instruction path: 39 clk in the TX loop, 43 for the first action at both
ratios, was 41 / 45 before the per-board word), and the pad-switch windows.

Known residual (printed, allowed by C3; accepted, docs/board-design.md):
`rf_field_on` / `rf_field_off` switch the pads in GPIO order, i.e. net
CARR_A first on a Pico and net CARR_B first on a Zero: the 13 (on) and 14
(off) clk between the two pad writes differ between the boards. C1 starts
after `rf_field_off` returns, so it does not judge that window. Not modelled: pad / U5 propagation delay
and slew, any analogue tank behaviour (the depth model is the phasor model
in docs/board-design.md).

## Tag-on sniff decode (`check_sniff.py`)

Both app ratios decode the two DMA rings on core0. The
[135.6 MHz diagnostic session](../../docs/sniff-r10.md) records public
polling, selection and test reads. It supersedes the original M3-S6
deferral in D-S6.7. The budget uses **every flash fetch missing**
(`--xip always-miss`, 30 SCK times the boot2 divider per 8-byte line).
Allow at most 435 clocks per envelope word at ratio 25 and 174 at ratio 10.

```sh
# Build the optional r10 app and generate 40 synthetic exchanges at its ratio.
RF2040_VARIANTS=app RF2040_RATIOS=10 RF2040_CODEGEN_SKIP=1 ./build.sh all
export OUT="$HOME/.cache/rf2040/sniff-tests"
ONLY=test_sniff14a_dec.c RF2040_RATIOS=10 sh tests/host/run.sh
SNIFF_CAPTURE="$OUT/cap10.bin" "$OUT/r10/test_sniff14a_dec"
python tools/m0sim/check_sniff.py build-app10/rf2040.elf "$OUT/cap10.bin" --ratio 10
```

Without `ONLY`, `tests/host/run.sh` does both for every existing `build-app<R>` ELF (or
`RF2040_SNIFF_ELFS="<ratio>:<elf> ..."`). The bench calls the ELF's own
`rf_sniff_tagon_dec()` (the session's decoder over the arena), arms the
record ring, models the two DMA write rings in Python (a word is in its
ring once the CPU clock passed its push time) and runs the session loop's
`rf_sniff_dec_poll(d, env_wr, pw_wr, now, RF_SNIFF_POLL_WORDS)`; the CPU
clock advances by each poll's simulated cycles plus a glue estimate
(`--glue-clk`, default 64 misses + 200 clk: the flash glue of the session
loop, not simulated).

| gate | what |
|---|---|
| G1 | poll cycles / env words <= 435 (r25) / 174 (r10) |
| G2 | check the original read positions against DMA progress before and after each productive poll, preserving a 16-word guard on both rings |
| G3 | records = the capture's frames: count, order, dir, nbits, data, odd parity, CRC_OK exactly on the CRC frames, no other flag, t_nfc within 16/fc |
| G4 | no library stub inside a poll except the ROM-backed `memcpy` / `memset` (struct copies), each charged 4 XIP misses + 10 + n clk and counted |
| G5 | both meters start under interrupt masking, PIO0 before PIO1, at most eight clocks apart |

An app ELF missing the decoder is a setup error. Exit 0 means pass, 1 a
gate violation, 2 a setup error and 3 missing Python dependencies. The
ratio-10 poll can run entirely from SRAM. With `--xip-contention`, the
default estimate still charges contention on 64 flash misses per poll
outside the decoder. A custom `--glue-clk` replaces that estimate.

## Core1 bus contention, decode bench (M3-S7a)

docs/m3-design.md §2.4, §12.3, §15.15. In the app image core1 (TinyUSB, the
parsers) shares the XIP cache, the QSPI port and the APB bridge with core0.
These models are **opt-in**: without them a `Core` runs the pre-S7 code path
(cold XIP per session, no core1), so the default gate's numbers and run time
do not change. `check_budget.py`, `check_carrier.py`, `check_decode.py` take

| Option | Model |
| --- | --- |
| `--xip cold` | default: infinite cache, emptied where the bench says (per session, per chunk gap) |
| `--xip always-miss` | core1 thrashes the cache: every core0 flash **line entry** misses (instruction stream and data stream each keep only the line they touched last, so a loop inside one 8-byte line still hits; every loop over two lines misses on every pass) |
| `--xip core1` | continuous core1 XIP traffic (O-9, the §2.4 worst bound): one core1 line refill per `--xip-core1-every` (8) core0 instructions whenever the QSPI is free; each evicts core0's least recently used line; a core0 miss first waits for the refill in flight |
| `--xip core1-sa` | the same core1 traffic on the real geometry (1024 sets x 2 ways, LRU per set, core1 refills into pseudo-random sets): the realistic continuous case |
| `--xip-contention N` | each core0 miss also waits for N whole core1 refills (§2.4 gate: 2) |
| `--apb-wait N` | every core0 APB load / store +N clk (core1 on the APB bridge; §2.4: <= 4); `--apb-pattern random`: U{0..N} per access |

`run_all.sh --bus PROFILE` (or `M0SIM_BUS`) and `tests/host/run.sh`
(`RF2040_BUS`) name the combinations: `s7` = `--xip always-miss
--xip-contention 2 --apb-wait 4` (stress profile), `core1` = `--xip core1
--apb-wait 4` (the continuous worst bound), `core1-sa`, and the parts `apb4`,
`am2`. Every case under a model prints the model's counters and **fails if
the configured model never acted** (no XIP miss, no core1 eviction, no APB
wait charged): a model that is not active proves nothing. The timer-ISR cost
(`timer_isr_cost`) is measured under the same model (its handler is flash
code). The pause-end probe allows the counter read (one APB load) the model's
APB wait on top of the documented latency (D-S7a.8); the answer's FDT window
checks the effect end to end. `check_sniff.py` keeps its own per-access
always-miss and adds `--xip-contention` / `--apb-wait` (D-S7a.4).

**Binding decode bench** (`check_decode.py`, §2.2 as amended in §15.18).
The reader binding fwtests write, with
`RF_RD_CAPTURE_DIR` set (`tests/host/run.sh` sets `$OUT/rdcap`), the
engine words their synthesised cards produce for the longest answers the
bindings take (`tests/host/rd_capture.h`): 14A FAST_READ 64 and a full
10240-word chatter overflow, 14B longest answer and 8192-word overflow,
FeliCa 16-slot overflow, 15693 56-byte answer. A single replay can use a
subset of these cases. The four-image check in `tests/check_apps.sh`
requires all six captures at each clock. The capture writer checks the
final file close for deferred I/O errors. The loader rejects incomplete
records, out-of-range counts and overlapping replay buffers before starting
the simulated transfer. The tool calls
`rf_reader_xfer` on the ELF with the recorded job, stubs
`rf_engine_reader_xfer` (descriptor checked against the capture, words
copied in), empties the XIP cache at the stub return, injects the timer ISR
(first entry right at the decode start) and measures stub return ->
`rf_reader_xfer` return; the result must equal the host binding's.
`--negative` runs the tool's own negative controls (limit 1 us and corrupted
words must fail). `tests/host/run.sh` runs it with `RF2040_DECODE_ELFS`
(opt-in). Limit (M3-S8, m3-design.md §15.21): the lead's amended §2.2 bound
(S7a-3, §15.18), 20 ms at ratio 10 and 8 ms at ratio 25, plain model with
the timer ISR on. `--limit-us` overrides it. The tool applies the same
limits with a bus model enabled, including the `core1` profile used by
`tests/check_apps.sh`. The earlier §15.21 measurements covered the plain
model only for acceptance.

**Self-tests** (`check_budget.py --selftest`, run first by `run_all.sh` and
`run.sh`): `bus_selftest` (exact cycle counts per model on hand-assembled
flash / SRAM snippets, each model must change flash code and leave SRAM /
SIO alone, invalid models refused) and `isr_selftest` (taken on time with
exact cost accounting, pended across CPSID and coalesced, never taken while
masked, refused without PRIMASK tracking).

**Release checks** (m3-design.md §15.18, §15.22). Run `run_all.sh --board both`
with the default bus and again with `--bus core1` on the app and applock
ELFs at both ratios. Run the host carrier, sniff and decode stages with
`RF2040_CARRIER_ELFS`, `RF2040_SNIFF_ELFS` and `RF2040_DECODE_ELFS`.
The `s7` profile remains available for stress measurements.

## Limits: what this does NOT tell you

- **Wait states are assumed, not measured:** APB +2, SIO 1, PIO 0.
  There is no bus or SRAM bank contention (DMA or core 1) and no
  instruction-fetch stalls from SRAM. The model has no interrupts, which is
  safe because the tag path runs with IRQs masked from the first pause; an
  app ELF gets one injected TIMER_IRQ_3 entry per 1 ms in the IRQ-enabled
  stretches ([M3 app ELF](#m3-app-elf-bench-entry)).
- **No comparator delay:** the pin is the ideal pause envelope, so analogue
  rise and fall, the comparator threshold and the propagation delay are not
  modelled. A real tag sees the pause end later by that delay, and the answer
  is measured from it. This is the `RF_TAG_PAUSE_END_CAL_TICKS` /
  `RF_TAG_TB_OFFSET` calibration that T3 does on hardware.
- **Event-level timing:** there is ±1–2 clk of slop between "end of the
  instruction" and the real bus sample point. The enable-write to first
  SM-tick latency and the SET→pad latency (a few clk_sys, constant) are
  ignored.
- **TRM table only:** the self-test proves the table is applied as written,
  not that silicon matches it. The pop-with-pc count is the conservative
  reading.
- **XIP:** by default the cache is infinite and cold per session (the
  M3-S7a `--xip` models add core1's traffic), and the QSPI line cost is
  approximate. This matters only for flash paths (NTAG personality
  hooks), not for the SRAM fixed-n path.
- **Self-reception:** the tag's own load modulation is not fed back into its
  RX comparator.
- **Fixed rules:** the demo's fixed rules apply (default keys, transport
  access bits, demo UID derivation). The MF1 limit applies to every MF1
  frame.
- **PIO dividers from the ratio:** the PIO SM0 and SM1 dividers are taken
  from the ratio (R/5 and R). The model does not decode the CLKDIV registers
  that the real `*_program_init` writes. `tag.c` static-asserts them against
  `rf_ratio.h`. The PWM time-base divider is the one the firmware writes at
  `rf_tag_rx_start`.
- **Board ID is ideal:** GP2 and GP7 are clean levels, with no pull-up rise
  time or noise. The board-ID fault check uses static open-joint levels
  only; every other mixed-sample case of `rf_board_decide` is a host-test
  matter (tests/host/test_board.c).
- **Carrier pads:** only the CTRL register writes are checked, not the pad
  drive itself (PADS_BANK0, the PWM output level).

## Self-test snippets

`m0sim.py --selftest` (also run by `check_budget.py --selftest`) loads these
into SRAM or flash and checks the total cycle count against the table above.
The bytes come from `arm-none-eabi-as -mcpu=cortex-m0plus` and are embedded in
`m0sim.py`; the tool itself does not need the toolchain.

```text
s1 (10 cyc; at 0x10000000 also +30*div for one cold XIP line):
   0 movs r0,#3 | 2 subs r0,#1 | 4 bne 2 (taken, taken, not) | 6 nop
s2 (22 cyc):
   0 movs r0,#1 | 2 bl 8 | 6 b 0x18 | 8 push {r4,lr} | a ldr r1,[pc,#8]
   c str r0,[r1] | e ldr r2,[r1] | 10 muls r2,r0 | 12 pop {r4,pc}
   14 .word 0x20001000 | 18 nop | 1a (stop)
s3 (37 cyc):
   0 ldr r1,=0xd0000000 | 2 ldr r2,[r1,#4] (SIO: 1) | 4 ldr r1,=0x40050000
   6 ldr r2,[r1] (APB: 4) | 8 str r2,[r1] (APB: 4) | a ldr r1,=0x20002000
   c stmia r1!,{r2,r3} | e ldmia r1!,{r2,r3} | 10 mrs r0,primask | 14 cpsid i
   16 msr primask,r0 | 1a dmb | 1e adr r3,0x30 | 20 adds r3,#1 | 22 blx r3
   24..2f literals | 30 bx lr -> 0x24 (stop)
```

## Extending

- **New reader frames:** add them to `ntag_script`, `mf1_script`,
  `felica_script` (yields `FFrame(name, pkt, kind, wait_nfc, ...)`, receives
  the decoded answer packet LEN..data or `None`) or `iso14b_script` (yields
  `BFrame(name, payload, kind, wait_nfc, ...)`, receives the decoded answer
  bytes without CRC_B or `None`) or `iso15693_script` (yields
  `VFrame(name, payload, kind, ...)`, `payload` None = a lone EOF, receives
  the decoded answer bytes without CRC or `None`) in `check_budget.py`. A script is a generator: it yields a `Frame(name, bits,
  kind, limit_nfc)` and receives the decoded answer bits, or `None` when
  there was no answer.
- **New peripheral accesses in the tag path:** model them in
  `TagPeriph.read/write`. Accesses that are not modelled read back the last
  value written.
- **Renamed entry points:** the tool needs these symbols, and fails with a
  clear message if one is missing:
  - `demo14a_tag_run`, `rf_tag_engine_init` and `rf_tag_engine_run` (whose
    third argument is the stats pointer);
  - the init sequence of [Boards](#boards) (`rf_board_init` optional for
    pre-board ELFs);
  - `rf_board`, `rf_board_table` and the `rf_board_t` DWARF typedef
    (dual-board ELFs);
  - `s_id` and `s_id_set` (tag id);
  - `rf_tag_tx_at` (optional, used for slack/cpu);
  - `rf_clock_init` (ratio detection).
