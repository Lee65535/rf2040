# FeliCa transmission and reception

The timing tables and simulation results use 212 kbit/s. The PN532
[reader](pn532-reader.md) and [target](pn532-target.md#felica) modes
also support 424 kbit/s, where each Manchester half-bit lasts 16 carrier
cycles instead of 32. See the [USB console commands](reader-console.md)
to poll a card from the app firmware.

1.0.0 uses GP3 to set the receiver bias. The reader DAC sweep calculations
below apply to earlier receiver circuits.

## 0. Provenance (D9, D11)

D11: the protocol-layer donor is FeLeeCa (the project owner's code):

| Donor | rf2040 | Notes |
|---|---|---|
| `src/felica.[ch]` | `src/felica/felica_card.[ch]` | card command handler. Itself ported from SiliCa (commit 7f40ed7, `src/1_1/src/main.cpp`, **Unlicense**): keep an attribution line |
| `src/felica_reader.[ch]` | `src/felica/felica_cmd.[ch]` | command builders/parsers (renamed `felica_cmd_*`; `build_poll` gains `tsn`) |
| `src/felica_mac.[ch]`, `felica_des_tab.h` | `src/felica/felica_mac.[ch]`, `felica_des_tab.h` | Lite-S MAC / MAC_A (2-key 3DES); the table is **regenerated** by `tools/gen_felica_des.py` (port of the donor's `tools/felica_mac_ref.py`, with `--check`) |
| `tests/test_felica_mac.c`, `felica_mac_vectors.h`, the FeliCa parts of `tests/test_firmware.c` | `tests/host/test_felica_mac.c`, `test_felica_card.c`, `test_felica_cmd.c` | known-answer vectors and loopback tests (list in §13) |

Drop: everything RFAL/ST25R (`nfc_felica.c`, `lib/rfal/**` — ST SLA0051,
**never copy, not even the CRC**), DataFlash migration
(`felica_flags_upgrade`, `keys_own`, `FELICA_IMG_OWN/KEYS` semantics may stay
as plain flags), the protect machinery bound to the donor host
(`felica_set_protect`/`felica_take_protected` → a plain `bool` in the card
image is fine), `note()`/listener logging, `felica_default_idm` (CH592 MAC),
`felica_precompute` and the CH592 flash work-arounds in `felica_mac.c`
(`core_at`, RAM lending) — on the RP2040 the DES core runs from SRAM.
The CRC (`felica_crc`) and all radio code are written fresh. GPL projects
(Proxmark3, Flipper, libnfc) are behavioural reference only (D9). File
headers: `// SPDX-License-Identifier: MIT` plus "Ported from FeLeeCa (project
owner's code, D11)" where applicable (and the SiliCa/Unlicense line in
felica_card.c).

## 1. Module map and resources

| Path | Role | Kind | Slice |
|---|---|---|---|
| `src/felica/felica_frame.[ch]` | constants, CRC-16, wire-frame helpers | pure | S1 |
| `src/felica/felica_codec.[ch]` | reader TX encoder, tag TX halves, env-event decoder (reader RX), streaming tag RX decoder | pure; tag-path functions RF_RAMFUNC | S1 |
| `src/felica/felica_card.[ch]` | card image + command handler (donor felica.c) | pure | S2 |
| `src/felica/felica_mac.[ch]`, `felica_des_tab.h` | Lite-S MAC / MAC_A | pure; DES core RF_RAMFUNC | S2 |
| `src/felica/felica_cmd.[ch]` | reader command builders / parsers (donor felica_reader.c) | pure | S2 |
| `src/felica/felica_pcd.[ch]` | reader transaction layer over an injected transport (Polling with slots, read, write, PMm timeouts) | pure | S2 |
| `src/engine/rf_thresh_search.[ch]` | threshold search (binary search over an injected probe) | pure | S3 |
| `config/rf2040_pins.h` | + ASK CC constants | — | S3 |
| `src/engine/rf_ratio.h` | + `RF_TX_FELICA_CLKDIV`, `RF_RX_ENV_CLKDIV` | — | S3 |
| `src/hal/carrier.c`, `rf_carrier.h` | + CC pointer in `rf_carrier_hw_t` | SRAM | S3 |
| `src/engine/engine.c`, `rf_engine.h` | + ASK TX mode, + env RX meter selection | SRAM | S3 |
| `src/pio/rf_rx_env.pio` | reader-RX envelope-run meter | PIO0 SM1 | S3 |
| `src/pio/rf_tx_felica.pio` | tag TX, direct load modulation (1 instruction) | PIO1 SM2 | S3 |
| `src/hal/capture.c`, `rf_capture.h` | + env meter capture (second DMA channel) | SRAM | S3 |
| `src/hal/tag.c`, `rf_tag.h` | + FeliCa TX on SM2, 32-bit tick unwrap | SRAM | S3 |
| `src/hal/rf_thresh.[ch]` | threshold calibration probes (tag ENV, reader tap) | flash | S3 |
| `src/felica/felica_reader_rf.[ch]` | reader binding: `felica_pcd_xfer_fn` over the engine | flash (+engine SRAM) | S4 |
| `src/engine/felica_tag_engine.[ch]` | FeliCa tag loop (RX decode → card → slot-timed TX) | SRAM | S4 |
| `src/app/demo_felica.[ch]`, `main.c` | demos, build options | flash | S4 |
| `tests/host/synthfelica.[ch]` | air synthesiser (env-meter words, pause-meter words) | pure, test | S1 |
| `tests/host/airfelica.[ch]` | virtual air: felica_pcd ↔ felica_card through real codecs | pure, test | S4 |
| `tools/m0sim/*` | FeliCa tag variant | tool | S5 |

FeliCa uses the envelope meter on PIO0 SM1 for reader RX and PIO1 SM2 for tag TX. The App shares this TX state machine with Type B and ISO 15693. See [PIO allocation](m3-design.md).

## 2. Timing

### 2.1 Units (D = 2, 212 kbps)

| Quantity | 1/fc | ticks (×5) | clk @25 | clk @10 |
|---|---|---|---|---|
| half-bit `FELICA_HALF_NFC` | 32 | 160 | 800 | 320 |
| bit | 64 | 320 | 1600 | 640 |
| slot 0 start after command end `FELICA_SLOT0_NFC` | 32768 (2.417 ms) | 163840 | 819200 | 327680 |
| slot length `FELICA_SLOT_NFC` | 16384 (1.208 ms) | 81920 | | |
| PMm unit T `FELICA_PMM_T_NFC` | 4096 (0.302 ms) | | | |

"Command end" = the end of the last CRC bit (the lattice point after the
last half), not a pin edge. Constants live in `felica_frame.h` (pure);
ticks via `RF_TAG_TICKS_PER_FC_RATIO`, cycles via `RF_CYC_PER_NFC()`.

### 2.2 Response timing rules

- **Tag, Polling:** first load-on of the answer at
  `T_end + (FELICA_SLOT0_NFC + FELICA_SLOT_NFC·slot + FELICA_TAG_SLOT_OFFSET_NFC)·5`
  ticks; never early, at most +64/fc late (one bit; checked by m0sim).
  `slot` = 0 by default (`FELICA_TAG_SLOT_POLICY` fixed 0; option: pseudo-random
  in 0..TSN). `FELICA_TAG_SLOT_OFFSET_NFC` default 0.
- **Tag, other commands:** answer as soon as ready, but not before
  `T_end + FELICA_TAG_MIN_TURN_NFC·5` (default 1024/fc ≈ 75 µs) and
  always within the PMm budget of the command (the Lite-S PMm in
  felica_card: read (2+n)·T, write (4+n)·4T — host test asserts the
  worst-case processing path finishes well inside on m0sim, §13).
- **Reader:** RX window opens at `FELICA_SLOT0_NFC − FELICA_RD_EARLY_NFC`
  (default 512/fc early) for Polling and closes after
  `FELICA_SLOT_NFC·(TSN+1) + 512`; for other commands it opens at
  `FELICA_RD_MIN_TURN_NFC` (default 256/fc) and spans the PMm timeout
  (`felica_pmm_timeout_nfc()`, §9.4) + one maximum frame, capped at
  `RF_ENGINE_MAX_XFER_NFC`. Slot of a response = the slot whose interval
  contains its first detected preamble transition.

### 2.3 SRAM placement

Tag path (RF_RAMFUNC / `__time_critical_func`): `felica_tag_dec_*`,
`felica_picc_halves` (only if called inside the timed region; the engine may
call it before the wait), the FeliCa tag engine loop, `rf_tag_tx_felica_at`,
`rf_tag_now32`, DES core + its 2 KB SP table (`felica_des_sp`, `.data`).
`felica_process` may run from flash (it runs after the frame end, with
≥ 2.4 ms / PMm budget, the reader is silent); `tools/check_ramfunc.py` roots
are extended to the new SRAM entry points (S4).

## 3. `felica_frame.h` (pure)

```c
#define FELICA_D               2u      /* base rate 212 kbit/s. At 424, halve the bit period. */
#define FELICA_HALF_NFC        (64u / FELICA_D)          /* 32 */
#define FELICA_BIT_NFC         (2u * FELICA_HALF_NFC)    /* 64 */
#define FELICA_SLOT0_NFC       32768u
#define FELICA_SLOT_NFC        16384u
#define FELICA_PMM_T_NFC       4096u
#define FELICA_PREAMBLE_BYTES  6u      /* reader TX: 6 x 00 */
#define FELICA_SYNC0 0xB2u
#define FELICA_SYNC1 0x4Du
#define FELICA_PKT_MAX         255u    /* LEN max; packet = LEN..data, CRC excluded */
#define FELICA_WIRE_MAX        (FELICA_PREAMBLE_BYTES + 2u + FELICA_PKT_MAX + 2u)

/* CRC-16/XMODEM: poly 0x1021, init 0x0000, no reflection, xorout 0
 * (check "123456789" = 0x31C3). Over LEN..data; sent high byte first. */
uint16_t felica_crc(const uint8_t *p, size_t n);

/* Wire bytes after the preamble: B2 4D, pkt[0..pkt[0]-1], CRC hi, lo.
 * Returns the byte count, 0 if pkt[0] < 2, pkt[0] > FELICA_PKT_MAX or
 * max too small. */
size_t felica_frame_body(const uint8_t *pkt, uint8_t *out, size_t max);
```

The packet convention is the donor's: `pkt[0]` = LEN (counts itself),
`pkt[1]` = command code, CRC excluded. Every API in this document passes
packets this way.

## 4. Reader TX (10 % ASK)

### 4.1 Encoder (`felica_codec.h`, pure)

```c
/* Manchester (behaviors §9.1, MSB first): 1 = H,L; 0 = L,H.
 * H = full carrier (level 1), L = ASK-low (level 0). Emits the
 * preamble (preamble_bytes x 00), then felica_frame_body(), run-length
 * merged into rf_action_t on a 32/fc unit (ticks = number of halves),
 * terminated by one H half so the last level is 1 (engine rule). Returns
 * the action count, 0 on overflow / bad packet. */
size_t felica_pcd_encode(const uint8_t *pkt, uint32_t preamble_bytes,
                         rf_action_t *out, size_t max);
```

Polarity is one constant `FELICA_PCD_TX_INVERT` (default 0 = as above).

### 4.2 Engine and carrier

`rf_carrier_hw_t` gains `volatile uint32_t *cc;` at **+20** (after
`field_on`, padded) = `&pwm_hw->slice[carrier_slice].cc`; the assembly
offsets of `rf_field_on/off` are unchanged (static asserts extended; the
m0sim CTRL-trace check must still pass byte-identical).

`config/rf2040_pins.h`:

```c
/* Rev B6: A / B name the NETS; this is the Pico word, a Zero stores the
 * halves swapped (amendment below). */
/* FeliCa 10 % ASK (behaviors §9.1): during an L half the carrier CC is
 * (B << 16) | A instead of LEVEL|LEVEL. With B inverted, A is high for
 * counts 0..A-1, B for B..TOP, both low between. Ideal-square modulation
 * index m = (1-r)/(1+r): ratio 25: A=9, B=16 -> 9.9 %; ratio 10: A=3,
 * B=6 -> 12.1 % (bench gate §14; ISO/IEC 18092 range 8..30 %). Override
 * with -DRF_CARRIER_ASK_CC_A=.. -DRF_CARRIER_ASK_CC_B=.. */
#define RF_CARRIER_ASK_CC_A  /* 9 | 3 */
#define RF_CARRIER_ASK_CC_B  /* 16 | 6 */
#define RF_CARRIER_CC_NOMINAL ((RF_CARRIER_LEVEL << 16) | RF_CARRIER_LEVEL)
#define RF_CARRIER_CC_ASK     ((RF_CARRIER_ASK_CC_B << 16) | RF_CARRIER_ASK_CC_A)
/* static asserts: 0 < A < LEVEL, LEVEL <= B <= TOP, single-ended build:
 * A == B allowed (then the ASK level is the A duty on both pins). */
```

*Rev B6 amendment (2026-12-11, [pin map](board-design.md)):*
A and B now name the board NETS (CARR_A, CARR_B; = channels A, B on a
Pico). The Zero drives net CARR_A from channel B, so `rf_carrier_init()`
inverts its channel A instead of B and the engine stores the board's word
`rf_carrier_hw.cc_ask` (+24): `RF_CARRIER_CC_ASK` on a Pico,
`RF_CARRIER_CC_ASK_NET_A_ON_B` = (A << 16) | B on a Zero
(`rf_carrier_derive()`). The nominal word is symmetric and stays a
constant. The engine loads `cc_ask - NOMINAL` before the IRQ-masked region
and stores `NOMINAL + (delta & (level - 1))` (one branchless store; 2
cycles shorter than the constant select it replaces). Both boards then
give the same per-net waveform, hence the same ASK depth.

`rf_xfer_t` gains, **at the end** (designated initialisers elsewhere keep
working, zero = today's behaviour):

```c
    uint8_t tx_mod;    /* RF_TX_MOD_OOK (0): level 0 = field off (14A);
                          RF_TX_MOD_ASK (1): level 0 = *rf_carrier_hw.cc = the board's ASK word
                          (rf_carrier_hw.cc_ask; RF_CARRIER_CC_ASK on a Pico, Rev B6),
                          level 1 = RF_CARRIER_CC_NOMINAL; the field is never switched */
    uint8_t rx_meter;  /* RF_RX_METER_PERIOD (0): rf_rx_period words (14A);
                          RF_RX_METER_ENV (1): rf_rx_env words (FeliCa), gap = rx_env_gap_cyc */
    uint16_t rx_env_gap_cyc; /* env meter gap budget G in clk_sys (RF_RX_ENV mode only) */
```

ASK mode: RF_FIELD_OFF if the field is off; every exit path (OK, TIMEOUT,
PARAM after start) leaves CC = NOMINAL; the CC write replaces the
`rf_field_on/off` call in the per-action step (cheaper: one store), so
`RF_ENGINE_MIN_UNIT_NFC` is unchanged. OOK mode must stay cycle-identical
to today (m0sim/check_budget's reader trace and the 14A tests unchanged).

## 5. Reader RX (direct load modulation, no subcarrier)

### 5.1 `rf_rx_env.pio` (PIO0 SM1, ÷`RF_RX_ENV_CLKDIV` = 1)

The comparator on `rf_board.reader_rx` slices the raw tank tap
(DAC-based receivers): with the threshold just below the idle peak it
toggles at carrier rate while the amplitude is above threshold and stays
quiet otherwise (or the reverse — polarity is a bench unknown). The meter
turns that into run boundaries:

- A **run** is a maximal stretch in which successive rising edges are
  less than G clk apart. G (`gap`, 2..64/fc in clk_sys, default
  `FELICA_ENV_GAP_NFC` = 4/fc → 100 | 40 clk) is pushed into the TX FIFO
  once before enable and kept in the OSR (no autopull).
- Words alternate strictly START, END, START, END …; the first word after
  enable is a START. **START** = first rising edge after enable or after
  an END. **END** = G clk elapsed after the last rising edge of a run
  (so the run's last edge is at END − G).
- Word format: bit 31 = kind (1 START, 0 END), bits 30..0 = count since
  the previous word (or since enable), with `cycles = RF_RX_ENV_COUNT_CYCLES ·
  count + offset(kind)` (constants exported in the generated header's
  c-sdk block and the decoder config; exact derivation documented in the
  .pio like rf_rx_period). Absolute times = prefix sums from enable,
  exact to ±1 sample period.
- The pin is **sampled at least every 2 clk in every state** (catches
  ≥ 2-clk comparator pulses at 135.6 MHz; critic B4). ≤ 12 instructions.
  `push noblock`; DMA drains (≥ 6 clk per word guaranteed by design: at
  most 2 words per run, runs ≥ G apart).
- `rf_rx_env_program_init(PIO, sm, offset, pin, clkdiv)` like the period
  meter (input, pull-down, joined RX FIFO); clkdiv from rf_ratio.h.

### 5.2 Capture (`rf_capture.h`)

```c
void     __time_critical_func(rf_capture_env_start)(uint32_t *buf, uint32_t max, uint32_t gap_cyc);
uint32_t __time_critical_func(rf_capture_env_stop)(void);   /* words captured */
uint32_t rf_capture_env_count_cycles(void);
uint32_t rf_capture_env_offset_start(void);
uint32_t rf_capture_env_offset_end(void);
```

`rf_capture_init()` also loads `rf_rx_env` on PIO0 SM1 and claims a second
DMA channel (DREQ_PIO0_RX1). The engine calls env start/stop instead of
the period meter when `x->rx_meter == RF_RX_METER_ENV`; `rx_start_nfc`
semantics unchanged.

### 5.3 Decoder (`felica_codec.h`, pure)

```c
typedef struct { uint32_t t_cyc; uint8_t start; } felica_env_ev_t;   /* start: 1 START, 0 END */
typedef struct {
    uint32_t count_cycles, off_start, off_end;  /* meter formula */
    uint32_t gap_cyc;                           /* G used for the capture */
    uint32_t cycles_per_fc;                     /* RF_SYS_PER_FC */
    uint32_t min_preamble_bits;                 /* default FELICA_RX_MIN_PREAMBLE_BITS = 16 */
} felica_env_cfg_t;
typedef struct {
    uint32_t first_cyc;     /* first transition of the frame's preamble (slot assignment) */
    uint32_t sync_cyc;      /* start of B2 */
    uint32_t end_cyc;       /* end of the last CRC bit (lattice) */
    uint32_t preamble_bits; /* zero bits seen before sync */
    uint8_t  inverted;      /* 1: "present" = the second Manchester half convention */
} felica_rx_info_t;

/* words -> absolute events (prefix sums); returns the event count. */
uint32_t felica_env_events(const uint32_t *words, uint32_t n, const felica_env_cfg_t *c,
                           felica_env_ev_t *ev_out, uint32_t max);

/* Decode the next frame at or after ev[*pos]: half-bit lattice (32/fc)
 * phase from run boundaries (a run's level transitions are START and
 * END - G), half classified by run occupancy (> 1/2 of the half covered =
 * "present"), B2 4D searched in both polarities and both pair alignments
 * with >= min_preamble_bits zero bits before it (accept 46-47, and fewer),
 * then LEN, LEN-1 bytes, CRC (MSB first). Phase tracking over the frame
 * (the PICC clock is the reader's carrier, so drift is ~0; track anyway,
 * gain 1/4). *pos advances past the frame (or past what was examined).
 * pkt_out receives LEN..data (CRC stripped).
 * RF_OK; RF_NORESP (no sync in the remaining events); RF_FRAMEERR (a
 * Manchester pair with both halves equal after sync, or truncated);
 * RF_CRCERR; RF_PARAM (max < LEN). */
rf_status_t felica_env_decode(const felica_env_ev_t *ev, uint32_t n, uint32_t *pos,
                              const felica_env_cfg_t *c, uint8_t *pkt_out, uint32_t max,
                              felica_rx_info_t *info);
```

The decoder must work for both comparator behaviours the bench may show
(critic B3): edge-dense runs (a rising edge every 1/fc) and sparse runs
(one edge per run, i.e. START then END after G) — in the sparse case a
"present" half is recognised from its START alone; the synthesiser
(§13) covers both.

## 6. Tag RX (reader → tag, 10 % ASK)

Reuse `rf_rx_pause.pio` on `rf_board.tag_rx` unchanged: one word per
qualified falling edge of the ENV comparator (`interval = 2·w + 5`
ticks), dips of 160/320 ticks qualify (≥ 16). Never call
`rf_tag_rx_pause_end()` or the 14A pause-width tracker.

Decoding rule (reader Manchester 1 = H,L; 0 = L,H; L = dip = comparator
low): falling edges occur at mid-bit of every 1 and at the boundary of
every 0 preceded by a 0. **bit = 1 iff a falling edge lies on that bit's
mid-bit lattice point** (±`FELICA_TAG_RX_TOL_TICKS`, default 40 = 8/fc);
consistency check: a 0's boundary edge must be present iff the previous
bit was 0 (count violations; > 0 after sync → frame error). Intervals are
320/480/640 ticks. Preamble zeros lock the phase (edge every 320 ticks);
the first 480-tick gap marks the first 1 of B2; byte alignment from B2 4D.
Frame end from LEN: `t_end` = sync-anchored lattice point after the last
CRC bit — no silence timeout needed (a stall of > 2 bits without an edge
where the data require one → frame error / restart).

```c
typedef struct {
    uint32_t tol_ticks;            /* FELICA_TAG_RX_TOL_TICKS */
    uint32_t min_preamble_bits;    /* FELICA_RX_MIN_PREAMBLE_BITS */
} felica_tag_dec_cfg_t;
typedef struct { /* opaque-ish streaming state, <= 64 B + packet buffer */ ... } felica_tag_dec_t;
typedef enum { FELICA_DEC_MORE = 0, FELICA_DEC_DONE, FELICA_DEC_ERR } felica_dec_res_t;

void             RF_RAMFUNC(felica_tag_dec_start)(felica_tag_dec_t *d, const felica_tag_dec_cfg_t *c,
                                                  uint8_t *pkt, uint32_t max);
/* t = absolute tick of a qualified falling edge (engine prefix sums). */
felica_dec_res_t RF_RAMFUNC(felica_tag_dec_step)(felica_tag_dec_t *d, uint32_t t);
/* Called while no edge arrives (now = current tick, from the time base):
 * a 0 bit is only known once its mid-bit point + tol has passed without
 * an edge, so the frame's last bits may complete here rather than in
 * _step. Returns DONE once now > t_end + tol, ERR on a stall of more than
 * 2 bits without a required edge inside the frame. */
felica_dec_res_t RF_RAMFUNC(felica_tag_dec_idle)(felica_tag_dec_t *d, uint32_t now);
/* After DONE: packet length (LEN), status (RF_OK / RF_CRCERR /
 * RF_FRAMEERR), t_end tick. */
rf_status_t      felica_tag_dec_result(const felica_tag_dec_t *d, uint32_t *len, uint32_t *t_end);
```

Cost: ≤ 300 clk per step (one edge per ≥ 320 ticks = 1600 | 640 clk;
the 8-deep FIFO adds slack); m0sim checks no RX overrun at ratio 10.

Threshold: the default 387 mV is wrong for 10 % ASK; the FeliCa tag mode
calibrates it first (§8). In strong fields the D4 clamp erases the dip
(DAC-based receivers) — a bench
gate, not a firmware problem. The decoder takes falling-edge ticks from
any source, so a later raw-tap tag RX path (reader_rx comparator + env
meter, converted to ticks) can feed the same decoder.

## 7. Tag TX (direct load modulation)

### 7.1 Halves (`felica_codec.h`)

```c
/* Tag -> reader Manchester (BEH-FELICA-4, MSB first): 0 = "-_" (load on,
 * off), 1 = "_-" ("-" = load on unless FELICA_PICC_TX_INVERT). Emits
 * preamble_bits zero bits (FELICA_PICC_PREAMBLE_BITS default 47, range
 * 40..48: the reference's 46-47, BEH-FELICA-4), then felica_frame_body(),
 * then FELICA_PICC_TAIL_HALVES (2) load-off halves (the PIO holds its
 * last level on underrun). Halves packed like iso14a_manchester_halves:
 * 32-bit words, bit 0 = first half in time, 1 = load on. Returns nhalves,
 * 0 on overflow / bad packet. */
uint32_t RF_RAMFUNC(felica_picc_halves)(const uint8_t *pkt, uint32_t preamble_bits,
                                        uint32_t *words, uint32_t max_words);
#define FELICA_PICC_HALVES_MAX  (2u * 8u * FELICA_WIRE_MAX + 2u + 2u*48u)
```

### 7.2 PIO and HAL

`rf_tx_felica.pio`: `out pins, 1 [31]` (one half = 32 SM cycles at
÷`RF_TX_FELICA_CLKDIV` = `RF_SYS_PER_FC`, i.e. 32/fc), OUT shift right,
autopull 32, joined TX FIFO, SET pins = OUT pins = `rf_board.modulate`
(so the re-arm sequence `set pins|pindirs, 0` forces load off),
`RF_MODULATE_HIZ_OFF` variant patches OUT PINS → OUT PINDIRS. Lead from
enable to the first half: `RF_TX_FELICA_LEAD_CYCLES` (0 SM cycles; the
header exports it, pio_sim proves it).

`rf_tag.h` (14A `rf_tag_tx_at` stays byte-for-byte unchanged — its m0sim
budget proof must still pass):

```c
/* Load rf_tx_felica on PIO1 SM2 (after rf_tag_init()). Flash. */
bool rf_tag_felica_init(void);

/* As rf_tag_tx_at() but on SM2 with 160-tick halves and lead
 * RF_TAG_FELICA_LEAD_TICKS; same preload / late check / bounded feed /
 * end-by-time / re-arm / underrun semantics; start16 < 32768 ticks
 * ahead. MOD pin funcsel and SM1 untouched (SM1 is never enabled in
 * FeliCa mode). */
rf_status_t __time_critical_func(rf_tag_tx_felica_at)(uint16_t start16, const uint32_t *words,
                                                     uint32_t nhalves);

/* 32-bit tick clock: unwraps rf_tag_now16() against *last (must be called
 * at least every 32767 ticks = 0.48 ms). */
static inline uint32_t rf_tag_now32(uint32_t *last);
```

## 8. Threshold calibration

Pure search (`rf_thresh_search.h`):

```c
/* probe(ctx, duty) -> true when the comparator still reports "signal"
 * with the threshold at duty. Monotone assumption: true below the peak,
 * false above. Binary search over [lo, hi] (<= 14 probes); returns the
 * highest duty with probe() true, or lo-1 (UINT16_MAX if lo == 0) if none. */
uint16_t rf_thresh_search(bool (*probe)(void *ctx, uint16_t duty), void *ctx,
                          uint16_t lo, uint16_t hi);
/* peak duty -> working duty: peak * (100 - pct) / 100, rounded down,
 * at least `floor`. */
uint16_t rf_thresh_below(uint16_t peak, uint32_t pct, uint16_t floor);
```

HAL (`rf_thresh.h`, flash, bounded):

```c
/* Tag ENV path: probe = set threshold, wait rf_thresh_settle_us(step)
 * (the 2-pole 10k/100n DAC filter, step-scaled; §15.5 replaced the fixed
 * RF_THRESH_SETTLE_US 5000), sample rf_board.tag_rx via SIO for
 * RF_THRESH_SAMPLE_US (300), "signal" = high in >= 50 % of samples.
 * Result applied with pct FELICA_TAG_TH_PCT (default 6) and returned. */
uint16_t rf_thresh_cal_tag_env(void);
/* Reader tap (field must be on, no modulation): "signal" = >= 8 rising
 * edges of rf_board.reader_rx seen by SIO polling in RF_THRESH_SAMPLE_US
 * (phase-dithered samples, §15.5).
 * pct FELICA_RD_TH_PCT (default 3). */
uint16_t rf_thresh_cal_reader_tap(void);
```

The FeliCa demos calibrate at start and every `FELICA_RECAL_MS`
(default 2000) between transactions; the 14A modes keep `RF_DAC_DEFAULT`
and restore it when they start (`rf_thresh_default()` in main.c, §15.5).

## 9. Protocol layer (donor port, pure)

### 9.1 `felica_card.h`

Donor `felica.h` API and semantics (§0 drops), in particular
`felica_card_t` (keep the 328-byte layout), `felica_defaults`,
`felica_init`, `felica_process(cmd, resp, session)` (returns LEN or 0),
`felica_take_events`, the status flags, Lite-S block map, MAC/MAC_A,
NDEF (12FC) and AIC (88B4) system-code behaviour, Polling wildcard
rules, `FELICA_RESP_MAX`. Add: `uint8_t felica_poll_tsn(const uint8_t
*cmd)` (TSN of a Polling command, 0 otherwise) for the engine's slot
choice. Write protection becomes a field of the card image / a setter
with no host coupling.

### 9.2 `felica_mac.h`

Donor API (`felica_mac_session`, `felica_mac`, `felica_mac_feed`,
`felica_mac_out`, `felica_des_key`, `felica_des_block`), session struct
trimmed to what the RP2040 needs (`sk`, `iv`, `state`); DES core
RF_RAMFUNC, tables regenerated by `tools/gen_felica_des.py` (`--check`
verifies the checked-in header against a fresh generation and a
pure-Python DES model against FIPS 46-3 known answers; pycryptodome
optional).

### 9.3 `felica_cmd.h`

Donor `felica_reader.h` builders/parsers renamed `felica_cmd_*`;
`felica_cmd_build_poll(sc_hi, sc_lo, request_code, tsn, tx)` (TSN 0..15
= 1..16 slots); `felica_cmd_mac_check` keeps the donor's constant-time
compare and stack wipe.

### 9.4 `felica_pcd.h` (reader transactions over an injected transport)

```c
typedef struct {
    uint8_t     pkt[FELICA_PKT_MAX];  /* LEN..data */
    uint16_t    len;
    uint8_t     slot;                 /* Polling: slot index; else 0 */
    rf_status_t st;                   /* per-frame decode status */
} felica_pcd_resp_t;
typedef struct {
    const uint8_t *pkt;       /* command packet */
    uint32_t rx_open_nfc;     /* after TX end */
    uint32_t rx_window_nfc;
    uint8_t  polling;         /* 1: assign slots from timing */
} felica_pcd_req_t;
typedef rf_status_t (*felica_pcd_xfer_fn)(void *ctx, const felica_pcd_req_t *rq,
                                         felica_pcd_resp_t *resp, uint32_t max, uint32_t *n);
typedef struct { felica_pcd_xfer_fn xfer; void *ctx; } felica_pcd_t;

/* MRTI byte (PMm[2..7]) -> timeout in 1/fc: T * ((B+1)*n + (A+1)) * 4^E,
 * E = b>>6, B = (b>>3)&7, A = b&7, T = 4096/fc. */
uint32_t felica_pmm_timeout_nfc(uint8_t mrti, uint32_t n);

typedef struct { uint8_t idm[8], pmm[8]; uint8_t sc[2]; uint8_t has_sc; uint8_t slot; } felica_card_info_t;
/* Polling: up to max cards (one per slot, CRC-good frames only; a
 * slot with a frame error counts in *collisions). RF_NORESP if none. */
rf_status_t felica_pcd_poll(const felica_pcd_t *p, uint16_t sc, uint8_t rc, uint8_t tsn,
                            felica_card_info_t *out, uint32_t max, uint32_t *n, uint32_t *collisions);
rf_status_t felica_pcd_read(const felica_pcd_t *p, const felica_card_info_t *card, uint16_t service,
                            const uint8_t *blocks, uint32_t n, uint8_t *out, uint8_t *sf1, uint8_t *sf2);
rf_status_t felica_pcd_write(const felica_pcd_t *p, const felica_card_info_t *card, uint16_t service,
                             uint8_t block, const uint8_t data[16], uint8_t *sf1, uint8_t *sf2);
rf_status_t felica_pcd_rsc(const felica_pcd_t *p, const felica_card_info_t *card,
                           uint8_t *codes, uint32_t max, uint32_t *n);
```

Read uses MRTI PMm[5], write PMm[6], RSC/SSC PMm[2] (variable-response
class; bench-check), Polling the slot rule of §2.2.

## 10. Reader binding (`felica_reader_rf.h`, firmware, flash)

`rf_status_t felica_rf_xfer(void *ctx, const felica_pcd_req_t*, felica_pcd_resp_t*, uint32_t max, uint32_t *n)`:
encode (`felica_pcd_encode`, SRAM action buffer sized for a 255-byte
packet), engine xfer with `unit_nfc = 32`, `tx_mod = ASK`,
`rx_meter = ENV`, gap `RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC)`; events; then
decode frames in a loop until RF_NORESP; per frame slot from
`first_cyc` (Polling). Buffer: `FELICA_RD_RX_WORDS` (default 4096 words:
≥ 2 words per run, ≤ 2 runs per bit, 16 slots of a 20-byte answer fit).
Status precedence like iso14a_reader: engine status, then NORESP (no
frame at all), OVERFLOW, then per-frame statuses in `resp[i].st`.
`felica_reader_rf_pcd()` returns the `felica_pcd_t` for this binding.

## 11. Tag engine (`felica_tag_engine.h`, SRAM)

```c
typedef struct {
    uint32_t frames, crc_err, frame_err, answered, late, abandoned, rx_overrun;
} felica_tag_stats_t;
/* Run the FeliCa tag for duration_us (bounded): card image bound with
 * felica_init() by the caller. Field-session MAC state is reset when the
 * field (ENV) is absent for > FELICA_FIELD_GAP_US (default 5000). */
rf_status_t felica_tag_engine_run(uint32_t duration_us, felica_tag_stats_t *st);
```

Loop: pop pause words → absolute ticks (`T += interval`, skipped-word
accounting like the 14A engine) → `felica_tag_dec_step`; on DONE+RF_OK:
`felica_process` → if LEN > 0: halves (precomputed Polling answer reused
when the card image's identity has not changed), `T_tx` per §2.2, then
the slot wait. **IRQs:** masked from the first edge of a frame to its
end; enabled during the slot wait until `T_tx − FELICA_IRQ_GUARD_TICKS`
(default 20000 ticks ≈ 0.3 ms), masked again through the TX end. During
the wait the pause FIFO is drained; **any qualified pause during the wait
abandons the answer** (stats.abandoned; that edge starts a new frame).
`rf_tag_now32` keeps the 32-bit clock (poll ≤ every 0.48 ms). After TX:
ignore pauses until `t_tx_end + RF_TAG_TX_GUARD_TICKS` (own load
modulation). `late` if `T_tx` cannot be met (> 1 tick past).

## 12. Demo, build

CMake options `RF2040_DEMO_FELICA` (reader: field on, calibrate, Polling
FFFF with TSN 3 every 500 ms, print IDm/PMm/slot, then Read Without
Encryption of block 0x82 on the first card; field off between rounds) and
`RF2040_DEMO_TAG_FELICA` (tag: default Lite-S image from `felica_defaults`
with an IDm derived from the flash unique ID, calibrate, run the engine
in 10 s chunks, print stats). Mutually exclusive with the 14A demo
options (CMake error). `src/felica` added to the include path and to
run.sh `INC`. `build.sh` builds the two new variants at both ratios;
`check_ramfunc.py` roots += `felica_tag_engine_run`,
`rf_tag_tx_felica_at`, `felica_tag_dec_step` (S4).

## 13. Verification without hardware

- `test_felica_frame.c`: CRC check value 0x31C3, known frames (a Polling
  command `06 00 FF FF 00 00` → its CRC; a captured-style Polling
  response built by felica_card).
- `test_felica_codec.c`: encode/decode round trips at both ratios —
  reader TX actions vs a reference bit model; env decoder fed by
  synthfelica (edge-dense and sparse runs, both polarities, jitter ±2 clk
  on edges, ±1/fc on run boundaries, 46/47/48/16-bit preambles, missed
  carrier pulses, multi-slot responses, a truncated frame, CRC error);
  streaming tag decoder fed by synthfelica pause words (every byte value,
  LEN 2..255, tolerance edges at ±tol, preambles 16..48, garbage before
  the preamble).
- `test_felica_card.c`, `test_felica_cmd.c`, `test_felica_mac.c`: the
  donor tests listed by the scout (defaults & polling, NDEF polling,
  check.py/write.py interface, Lite-S reads, other commands, MAC off,
  MAC auth incl. mutual auth, fuzz, reader, discovery, reader MAC; DES /
  MAC known answers) — adapted to the renames.
- `test_felica_pcd.c` + `airfelica.[ch]`: felica_pcd over a transport that
  runs felica_pcd_encode → (synthesised reader-TX → tag pause words) →
  felica_tag_dec → felica_process → felica_picc_halves → synthfelica
  env-meter words → felica_env_decode, for 1..3 cards in distinct slots,
  a collision in one slot, both ratios.
- `test_rf_thresh_search.c`: monotone probes, edges, no-signal case.
- PIO: both programs in `run_pio_prog_check.sh`/`pio_prog_check.c`
  (encodings, init helpers for both boards' pins) and `test_pio_sim.py`
  (env meter: START/END words and formula for edge-dense and sparse
  inputs at both ratios, ≤ 2-clk sampling proved by a 2-clk pulse
  test; FeliCa TX: 32-cycle halves, lead, autopull boundary, stall level,
  re-arm; PIO1 total ≤ 32); `test_tx_rearm.py` covers SM2.
- `fwtest_felica_tag_engine.c`: the real engine against a mocked HAL (pause
  words in, TX words out), slot timing, abandon-on-pause, late, guard.
- m0sim (S5): `check_budget.py --variant felica` runs the real ELF
  (`RF2040_DEMO_TAG_FELICA`) at both ratios and both boards: Polling
  answer within [slot start, +64/fc], never early; Read answer within the
  PMm budget and ≥ min turn; decoded answer bytes correct; no RX/TX FIFO
  under/overrun; IRQ-masked stretch ≤ frame + 0.3 ms guard + answer; the
  existing 14A variants unchanged (64/64). *(Built in S5: §15.4.)*
- `tests/host/run.sh` (both ratios) all PASS, 0 warnings in every
  `build.sh` variant, `check_boot2`/`check_ramfunc` OK.

## 14. Bench gates (hardware; not closable on the host)

1. ASK modulation index at both ratios (scope or pickup coil): 8–30 %.
2. Reader-tap modulation depth and polarity under a FeliCa card; GSV331
   behaviour (edge-dense vs sparse runs) near the peak; env gap G.
3. ENV contrast vs field strength in tag mode (D4 clamp; reported to the
   hardware owner); FeliCa tag threshold pct.
4. T2 FeliCa reader against a Lite-S / transit card; T3.6 tag against a
   phone / FeliCa reader (slot 0 at 2.417 ms, 46–47-zero preamble
   accepted by the reader).

## 15. As built

(Filled in by the implementation: deviations (D) and decisions this
contract left open (O), mirrored in the headers.)

### S1 — pure codec (felica_frame, felica_codec, synthfelica)

Files: `src/felica/felica_frame.[ch]`, `src/felica/felica_codec.[ch]`,
`tests/host/synthfelica.[ch]`, `tests/host/test_felica_frame.c`,
`tests/host/test_felica_codec.c`; `run.sh` INC += `src/felica`, PURE +=
the two codec modules and synthfelica.c. Host suite at both ratios PASS.

- **O-S1.1 constants.** felica_frame.h also holds the §2.2 defaults
  (`FELICA_TAG_SLOT_OFFSET_NFC`, `FELICA_TAG_MIN_TURN_NFC`,
  `FELICA_RD_EARLY_NFC`, `FELICA_RD_MIN_TURN_NFC`, all `-D` overridable),
  `FELICA_HALF_TICKS`/`FELICA_BIT_TICKS` (160/320 via
  `RF_TAG_TICKS_PER_FC_RATIO`), `FELICA_BODY_MAX` (259) and
  `FELICA_RX_MIN_PREAMBLE_BITS`. felica_codec.h adds
  `FELICA_PCD_ACTIONS_MAX`, `FELICA_PICC_WORDS_MAX`, `FELICA_ENV_GAP_NFC`,
  `FELICA_ENV_TOL_NFC`, `FELICA_TAG_RX_TOL_MAX`,
  `FELICA_TAG_RX_STALL_MARGIN_TICKS`, `FELICA_ENV_WORD_START/COUNT_MASK`.
- **O-S1.2 SRAM.** `felica_crc` and `felica_frame_body` are RF_RAMFUNC too
  (felica_frame_body is reachable from tag code); `felica_crc_byte` is a
  loop-free `always_inline` step (at -Os a plain `static inline` stayed out
  of line in .text). Checked on `arm-none-eabi-gcc -mcpu=cortex-m0plus`
  objects at -O2/-O3/-Os, both ratios: no relocation at all in any
  `.time_critical.*` section of either file, no `__aeabi_*` anywhere. Header
  prototypes carry no RF_RAMFUNC (tag_rx_decode.h convention), the
  definitions do. S1 also adds both sources and `src/felica` to
  CMakeLists.txt (§12 assigned that to S4); unreferenced, they are
  gc'd from today's ELFs.
- **O-S1.3 reader TX.** `felica_pcd_encode` rejects `preamble_bytes >
  FELICA_PCD_PREAMBLE_MAX` (64). The terminating half is level 1 also when
  `FELICA_PCD_TX_INVERT` is set, and merges with a trailing level-1 half.
  So the actions last `16·(preamble_bytes + LEN + 4) + 1` halves and the
  command end (§2.1) is **one half (32/fc) before the end of the actions**.
  S4's `T_end` must subtract that half.
- **O-S1.4 reader-RX decoder model** (`felica_env_decode`):
  run = START .. END−G (a lone START, or END−G ≤ START: zero length);
  stray ENDs are ignored. The lattice phase comes from STARTs only: a START
  within `FELICA_ENV_TOL_NFC` (8/fc = H/4) of a lattice point is "on" it,
  and the lattice follows it with gain 1/4. Half present = on-lattice START
  at its start point, or run coverage > H/2. A START less than `G + H/8`
  (capped at H/2) after the previous run's last edge is a dropout
  continuation (missed carrier pulses split the run) and never counts as a
  lattice START. Without this, a split near a run's end landed within
  tolerance of the next lattice point and marked an absent half present
  (seen in the missed-pulse tests). Pre-sync search: both pair alignments
  are walked in parallel from an origin START (alignment 1 counts the
  origin's half as the second half of a virtual first bit, so the preamble
  count is exact in both polarities), and both polarities are checked
  for `0^m B2 4D`. When both alignments fail before sync, the walk restarts
  at the first START it did not put on its lattice, so restarts make
  strict progress.
- **D-S1.1 sparse runs (Manchester pair rule).** §5.3 says "both halves equal
  after sync → RF_FRAMEERR". A sparse comparator (one edge per run) cannot
  show the second half of a 2-half present stretch (bit "second half
  present" followed by "first half present"), so the pair reads (absent,
  absent). As built: (absent, absent) is accepted as "first half present"
  **iff the previous bit's second half was present** (run continuation),
  otherwise it is a frame error. (present, present) is always an error.
  This is what makes sparse runs decodable "from STARTs alone".
- **O-S1.5 `felica_rx_info_t`.** `inverted = 0` means the present
  (toggling) halves are the tag's load-ON halves, and the idle is quiet.
  `inverted = 1` means present = load-OFF halves (the second half of a 0
  bit), the expected case with the threshold just below the idle peak,
  where the unmodulated idle carrier is one long present run. `first_cyc` is
  the lattice time of the first A→P transition of the counted zero run, not
  the raw edge (≤ tol + 1/fc from the truth in the tests). `sync_cyc` and
  `end_cyc` are lattice times.
- **O-S1.6 `felica_env_decode` returns.** NULL arguments give RF_PARAM.
  `max < LEN` gives RF_PARAM with the frame skipped and the first `max`
  bytes stored; this takes precedence over CRCERR. LEN < 2 gives FRAMEERR.
  `info` is all zero on NORESP. `*pos` = the first event at/after `end_cyc`
  (or at/after the failing half's end on FRAMEERR, n on NORESP). Event
  times are uint32 prefix sums from enable, with no wrap inside a capture.
  Cfg zeros give the defaults: cycles_per_fc → RF_SYS_PER_FC, gap → 4/fc,
  min_preamble_bits → 16.
- **O-S1.7 env meter formula.** The decoder takes `count_cycles`,
  `off_start` and `off_end` as inputs. synthfelica's placeholder defaults
  are COUNT_CYCLES = 2 and offsets START 5 / END 3 (distinct on purpose).
  **S3 must export the real values** via `rf_capture_env_count_cycles()` /
  `_offset_start()` / `_offset_end()` and set them in synthfelica's cfg
  when it simulates the real PIO. The tests sweep count_cycles 1..3,
  offsets 0..7 and G 2..16/fc, so the decoder is formula-agnostic.
  *(Superseded at integration, I-1: the defaults are now S3's real
  RF_RX_ENV_COUNT_CYCLES 4 / OFFSET_START 0 / OFFSET_END 9, and the sweep
  is count_cycles 1..4.)*
  synthfelica's quantisation puts each word's event at the latest
  representable time ≤ its target, measured from the previous quantised
  word.
- **O-S1.8 tag RX lattice.** Each accepted edge re-anchors the lattice (gain
  1), so the ±`FELICA_TAG_RX_TOL_TICKS` tolerance is measured from the
  previous edge. This tracks reader clock drift (tested ±400 ppm on
  255-byte frames). An edge displaced by tol+1 gives ERR after B2 4D. Inside
  B2 4D it restarts the hunt (MORE): "after sync" = after B2 4D is
  complete. `tol` is clamped to 79 (< half/2). Cfg zeros give the defaults.
- **O-S1.9 tag RX completion.** `_step` returns DONE on the last bit's
  mid-bit edge when that bit is a 1. An edge at/after the frame-end lattice
  point (midpoint rule: `dt > (k_end − k_prev)·160 − 80`) completes the
  frame (DONE, or ERR if a required edge is missing) and is **not
  consumed**: the caller restarts the decoder and feeds that edge again
  (tested: back-to-back frames, both paths). `_idle` returns DONE once
  `now > t_end + tol`. Its stall rule is > `4·160 + tol +
  FELICA_TAG_RX_STALL_MARGIN_TICKS` (160) ticks since the last edge (the
  margin covers the pause meter's qualification latency), which gives ERR
  after sync and a hunt restart before. The caller must drain the pause
  FIFO before `_idle`. After DONE/ERR every call returns the same result
  until `_start`.
- **O-S1.10 `felica_tag_dec_result`.** Valid after DONE and after ERR.
  Statuses: RF_OK, RF_CRCERR, RF_PARAM (LEN > max; `max` bytes stored),
  RF_FRAMEERR (every ERR); RF_NORESP while still decoding. `len` = LEN (0
  if never reached), `t_end` (0 if LEN was never reached). The state
  struct is 56 B on the RP2040 (≤ 64). `zeros` (preamble zero bits) and
  `t_first` are readable.
- **O-S1.11 tag RX cost.** `_step` uses a 6-case lookup (parity of the
  previous edge's half × 2/3/4-half interval → 1–2 bits) instead of a
  per-half loop. The loop is kept only for the idle-time finish. A
  unicorn run of the -O3 M0+ object (rough cycle model: LDR/STR 2, taken
  branch 2, BL/BX 3, PUSH/POP 1+N), 12 frames, LEN 2..255, ±4-tick
  jitter: **step worst 206 clk, mean 128; idle worst 154 clk**
  (≤ 300 per §6). The code is ratio-independent, so 206 clk is 1.6 % of a
  bit at ratio 25 and 32 % at ratio 10. This is not a substitute for the
  S5 m0sim proof.
- **O-S1.12 tag TX.** `felica_picc_halves` accepts preamble_bits 0..48
  (`FELICA_PICC_PREAMBLE_MAX`; 40..48 recommended) and rejects more. The
  tail halves are load-off also when `FELICA_PICC_TX_INVERT`. It is a
  single byte loop with one inlined encoder: 1.5 KB of SRAM at -O3.
- **Untested here:** the real `rf_rx_env.pio` word stream (S3; the
  synthesiser models the §5.1 behaviour, not the PIO), real comparator
  behaviour (bench gate §14.2), and the reader-RX decoder's run time on a
  full 4096-word 16-slot capture on the M0+ (flash code, host-tested
  only).

### S2 (donor port, pure: felica_card / felica_mac / felica_cmd / felica_pcd, gen_felica_des.py)

- **O S2-1 (constants).** `felica_pcd.h` pulls the §2/§3 constants from `felica_frame.h` when that file exists
  (`__has_include`, S1) and otherwise defines `FELICA_SLOT0_NFC`, `FELICA_SLOT_NFC`, `FELICA_PMM_T_NFC`,
  `FELICA_PKT_MAX` itself under `#ifndef` with the §3 values. It also defines the §2.2 reader constants
  `FELICA_RD_EARLY_NFC` (512), `FELICA_RD_MIN_TURN_NFC` (256), `FELICA_RD_TAIL_NFC` (512, the contract's "+ 512"),
  `FELICA_PCD_MAX_FRAME_NFC` (one maximum frame: 48 preamble + 16 sync + 257 bytes, x 64/fc) and
  `FELICA_PCD_MAX_SLOTS` (16), all under `#ifndef` where S1/S3 might also define them. After the merge the
  duplicate defaults can be removed.
- **O S2-2 (Polling window).** `rx_open_nfc = SLOT0 - EARLY`; `rx_window_nfc = EARLY + SLOT*(tsn+1) + TAIL`, i.e. the
  window closes at `SLOT0 + SLOT*(tsn+1) + 512` after the command end (the contract's "closes after
  SLOT*(TSN+1)+512" read as counted from slot 0, so the last slot is received whole). Other commands: open
  `FELICA_RD_MIN_TURN_NFC`, window `felica_pmm_timeout_nfc(PMm[idx], n) + FELICA_PCD_MAX_FRAME_NFC`. The cap at
  `RF_ENGINE_MAX_XFER_NFC` is the S4 binding's job (not known to this pure layer).
- **O S2-3 (PMm index and n).** read: PMm[5], n = blocks; write: PMm[6], n = 1; RSC: PMm[2], n = 1 (SSC has no pcd
  API yet; felica_cmd_build/parse_ssc are ported and tested).
- **O S2-4 (results).** `felica_pcd_read/write/rsc` return `RF_OK` only for a well-formed answer of the polled card
  (same IDm, expected response code, LEN = received length) with status flag 1 = 0. A non-zero status flag gives
  `RF_NAK` with `sf1`/`sf2` set (the donor parsers return "well-formed" and leave the check to the caller; a pure
  status error code is safer for callers). Another card's IDm: `RF_COLLISION`; wrong code / short frame:
  `RF_FRAMEERR`; the transport's per-frame status (`RF_CRCERR`, ...) is passed through; `RF_NORESP` for silence.
  Argument errors (tsn > 15, request code > 2, n outside 1..12, NULL) return `RF_PARAM` without sending.
- **O S2-5 (Polling).** The responses go through a static scratch of 16 entries (~4.2 KB; the RP2040 stack is
  2 KB): `felica_pcd_poll` is **not reentrant**. A response with `st != RF_OK`, empty, or that is not a SENSF_RES
  counts in `*collisions`; results beyond `max` are dropped silently (not an error).
- **O S2-6 (tsn).** The Polling time slot byte carries TSN as the highest slot number (0..15, contract §9.3);
  `felica_cmd_build_poll` clamps larger values to 15; `felica_poll_tsn()` returns `cmd[5]` clamped to 15, 0 for
  anything that is not a Polling command of >= 6 bytes. (A real reader sends only 0, 1, 3, 7, 15.)
- **D S2-7 (write protection).** `felica_set_protect/take_protected`, `FELICA_PROT_*` and the restore-from-flash
  contract are gone. Write protection is the image flag `FELICA_IMG_PROTECT`: writes are applied to the RAM image and
  read back while the field lasts, but `felica_take_events()` omits `FELICA_EV_DATA_CHANGED` while it is set.
  Nothing restores the written parts afterwards (there is no flash copy on the RP2040 image; the tag demo
  rebuilds the image with `felica_defaults()` when it wants the original back). `felica_defaults()` still sets the
  flag (donor default), so tests that need DATA_CHANGED clear it.
- **D S2-8 (session).** `felica_session_t` is `{sk[2], iv[2], state}` (268 bytes); `ran`/`pre`/`ram`/`core`, the
  `FELICA_RAN_*`/`FELICA_NOTE_*` bits and `felica_precompute` are not ported. `felica_mac_feed` keeps its `go_on`
  parameter. `felica_flags_upgrade`, `felica_default_idm`, `keys_own` are dropped (contract §0); the image layout
  (328 bytes) and `felica_key_check/keys_seal/key_set` are kept, `FELICA_IMG_OWN/KEYS` stay as plain flags.
- **O S2-9 (SRAM placement).** `felica_des3_core` is `RF_RAMFUNC` (274 bytes at -Os for cortex-m0plus, no calls) and
  declared in `felica_mac.h`; on the firmware build (`RF_FIRMWARE`) `felica_des_sp` is non-const, i.e. `.data`
  (2 KB SRAM) through the `FELICA_DES_SP_QUAL` macro defined in `felica_mac.c`, const on the host. The
  key schedule, IP/FP and the chaining stay in flash. `tools/check_ramfunc.py` roots are S4/S5's job.
- **O S2-10 (tools).** `tools/gen_felica_des.py` (no argument: rewrite `src/felica/felica_des_tab.h`; `--vectors`:
  rewrite `tests/host/felica_mac_vectors.h`; `--check`: write nothing, exit 1 on mismatch) contains its own pure-Python
  FIPS 46-3 DES (the donor needed pycryptodome for the reference); it is checked against 10 FIPS 46-3 / SP 800-17
  known answers, the data-flow model against it on 2000 seeded random keys, both header files are compared byte for
  byte with a fresh generation; pycryptodome is used as an extra cross-check only when importable (not installed
  here, so that cross-check was NOT run). The regenerated tables and vectors equal the donor's numerically.
- **Not in S2:** CMake registration (`CMakeLists.txt` sources / include path) and the `tools/check_ramfunc.py` roots
  are left to the slice that links the new modules (S4); the S2 modules were compiled with the arm-none-eabi gcc
  (felica_mac.c only: the bare toolchain lacks newlib headers for the others) and the host gcc with
  `-DRF_FIRMWARE`, 0 warnings.


### 15.1 Slice S3 (HAL, PIO, engine)

Files: `config/rf2040_pins.h` (ASK CC), `src/engine/rf_ratio.h`
(`RF_TX_FELICA_CLKDIV` = `RF_SYS_PER_FC`, `RF_RX_ENV_CLKDIV` = 1),
`src/hal/rf_carrier.h`/`carrier.c` (`cc` at +20), `src/engine/rf_engine.h`/
`engine.c` (`tx_mod`, `rx_meter`, `rx_env_gap_cyc`), `src/pio/rf_rx_env.pio`,
`src/hal/rf_capture.h`/`capture.c` (env capture), `src/pio/rf_tx_felica.pio`,
`src/hal/rf_tag.h`/`tag.c` (`rf_tag_felica_init`, `rf_tag_tx_felica_at`,
`rf_tag_now32`), `src/engine/rf_thresh_search.[ch]` (pure),
`src/hal/rf_thresh.[ch]` (flash); tests `tests/host/test_rf_thresh_search.c`,
`pio_prog_check.c` + `run_pio_prog_check.sh`, `test_pio_sim.py`,
`test_tx_rearm.py`.

Deviations:

- **D-S3-1 env meter activity = a HIGH SAMPLE, not a rising edge** (§5.1).
  A run is a stretch in which high samples are less than G apart. START is
  the same (the first high sample after enable or an END, reported 0..3 clk
  after the rise); END is counted from the last high sample: END − G_eff
  lies within ±3 clk of the run's last high clk (the contract's "last edge
  at END − G" moves by at most one high phase, i.e. closer to the real end
  of the envelope). The effective gap is quantised: G_eff = 12 + 4·g clk
  (`RF_RX_ENV_GAP_BASE_CYCLES` + `_STEP_CYCLES`·g, g =
  `rf_rx_env_gap_counts(G)`, |G_eff − G| ≤ 2 over 2..64/fc). A silence
  shorter than G_eff − 9 never ends a run and one longer than G_eff always
  does (simulated: split from G_eff − 4 for 2..3-clk pulses). Consequence:
  a pin stuck HIGH is one endless run (cannot happen with the §3.2 front end
  idle-low + pull-down; see O-S3-2 for the reverse polarity).
- **D-S3-2 env meter is 17 instructions, not ≤ 12.** Two counters (time X,
  gap Y) and a sample at least every 2 clk need a 4-cycle loop holding two
  samples, one X step and one Y step in idle and in the run, plus the two
  word handlers. PIO0 = rf_rx_period 8 + rf_rx_env 17 = 25 of 32.
  Words: START = `~X` with X preset 0x7FFFFFFF (bit 31 = 1), END = `~X` with
  X from ~0 (bit 31 = 0); `RF_RX_ENV_COUNT_CYCLES` 4, `OFFSET_START` 0,
  `OFFSET_END` 9: the decoder's prefix sums equal the event ticks exactly
  (integer identity proved per word by test_pio_sim.py, 600-word captures).
  Blind windows: 5 ticks after an END (a pulse entirely inside is missed, a
  longer one is a START up to 5 ticks late; an END needs ≥ G_eff of silence
  first) and inside START/h2 where the run is already decided. A 2-clk pulse
  is caught at every phase in idle and as a run extension; a 1-clk pulse at
  4 of 8 phases. h2's `jmp x--` fall-through at X == 0 is unreachable
  (2^32 steps ≥ 50 s ≫ 50 ms capture).
- **D-S3-3 env meter load before enable.** The meter keeps g in the OSR and
  needs X = `RF_RX_ENV_X0`; with the RX FIFO joined the TX FIFO has no
  storage, so `rf_capture_env_start()` clears SHIFTCTRL.FJOIN_RX, puts X0
  and g, execs `pull` / `mov x, osr` / `pull`, restores SHIFTCTRL (which
  flushes both FIFOs) and execs `jmp idle`, then arms DMA and enables. Not
  simulated end-to-end (pio_sim loads X/OSR directly); bench/S5 m0sim.
- **D-S3-4 `rf_tag_tx_at()` identity is "instruction-identical, literal
  pool RAM addresses differ".** The 14A tag functions (`rf_tag_tx_at`,
  `rf_tag_rx_start/stop`, `rf_tag_rx_pause_end`, `rf_tag_engine_run`,
  `rf_tag_now16`, `rf_tag_rx_overrun`, `rf_tag_rx_take_skipped`,
  `iso14a_picc_prepare_fast`) disassemble to the same instructions and
  encodings at both ratios as the pre-S3 ELFs; only `.word` literals that
  hold addresses of statics moved (new statics in tag.c). The source of
  the 14A functions is untouched; FeliCa TX is a separate copy of the
  sequence (`rf_tag_tx_felica_at`, `fel_rearm`). m0sim check_budget on the
  default tag demo at both ratios and both boards: PASS 12/12.
- **D-S3-5 engine OOK/PERIOD path parity.** `xfer_body()` is an
  always_inline template instantiated with constant `ext/ask/env = false`
  (14A, directly in `rf_engine_reader_xfer`) and once in the noinline
  `xfer_ext()` (FeliCa). The 14A function differs from the pre-S3 build only
  in the prologue (a 2-byte load + compare of `tx_mod|rx_meter` and a branch
  to `xfer_ext`), one equivalent compare (`cmp r2,r6; bls` →
  `cmp r6,r2; bcs`, same target) and relocated error-return blocks; the
  per-action TX loop and the RX arm are instruction-identical. The clk-audit
  RSim reader trace (every edge, L_set / L_start) is byte-identical to the
  pre-S3 ELF at both ratios. `rf_field_on/off` are unchanged.
- **D-S3-6 rf_thresh_search probe count** is between ⌊log2(hi−lo+2)⌋ and
  ⌈log2(hi−lo+2)⌉ (not exactly the ceiling): ≤ 14 on 1..8192.

Decisions on points the contract left open:

- **O-S3-1 single-ended ASK.** `RF_CARRIER_ASK_CC_B` defaults to `_A` when
  `!RF_CARRIER_DIFFERENTIAL` (the ASK level is the A duty on both pins);
  differential defaults 9/16 (25 fc) and 3/6 (10 fc) as §4.2.
- **O-S3-2 env polarity.** The meter treats HIGH samples as activity
  (comparator quiet = low, §3.2 + pull-down). If the bench (§14.2) shows
  the reverse polarity, the fix is the GPIO input override (INOVER invert on
  `rf_board.reader_rx` while FeliCa reader mode runs), not a second program;
  not implemented in S3.
- **O-S3-3 rf_thresh parameters** (`RF_THRESH_SETTLE_US` 5000 — replaced by the
  step-scaled `rf_thresh_settle_us()`, §15.5 R5 —,
  `RF_THRESH_SAMPLE_US` 300, `FELICA_TAG_TH_PCT` 6, `FELICA_RD_TH_PCT` 3,
  `RF_THRESH_TAP_MIN_EDGES` 8) are `#ifndef` defaults in `rf_thresh.h`
  (overridable with -D). Search range 1..`RF_DAC_TOP`.
- **O-S3-4 calibration without signal.** If no duty reports a signal (peak
  0 / none, e.g. field off) the HAL applies `RF_DAC_DEFAULT` and returns
  `RF_THRESH_NONE`; otherwise it applies and returns
  `rf_thresh_below(peak, pct, 1)`.
- **O-S3-5 SM2 state outside FeliCa TX.** `rf_tag_rx_start/stop` are not
  changed: SM2 is re-armed (stopped, load off, OSR empty) by
  `rf_tag_felica_init()` and after every `rf_tag_tx_felica_at()`; the
  rf_tx_felica stall HOLDS the last level, so frames end with load-off tail
  halves and the unused bits of the last word are masked to 0.
- **O-S3-6 `rf_capture_init()`** now also fails (returns false) if the env
  meter cannot be loaded on PIO0 SM1 or no second DMA channel is free.
- **O-S3-7 ext-mode parameter checks.** `tx_mod` > 1, `rx_meter` > 1, or ENV
  with `rx_max != 0` and `rx_env_gap_cyc` outside
  [`RF_ENGINE_ENV_GAP_MIN_CYC`, `_MAX_CYC`] = [2, 64]/fc → `RF_PARAM`
  before anything is driven.

Verified on the host (S3): `tests/host/run.sh` at r25 and r10 all PASS
(incl. test_rf_thresh_search.c, pio_prog_check with 5 programs and both
boards' init traces, test_pio_sim.py env/felica sections, test_tx_rearm.py
SM2); reader and tag demo builds at both ratios, 0 warnings; m0sim
check_budget PASS on the tag demo at both ratios, `--board both`.
Not verified in S3: the ASK and ENV engine paths and `rf_capture_env_*` /
`rf_thresh_*` at run time (compile + disassembly only; first exercised by
the S4/S5 FeliCa callers and m0sim `--variant felica`); every §14 bench
gate.

### 15.2 Integration (branch `felica`: S1 + S2 + S3)

Merged `felica-s1`, `felica-s2`, `felica-s3` with `--no-ff`. Textual
conflicts (run.sh PURE list, CMakeLists.txt sources, this §15) were
resolved by keeping every slice's entries. Integration changes:

- **I-1 env-meter formula (S1 ↔ S3).** The pure tests now use the PIO
  program's own numbers: `tests/host/run.sh` extracts the `#define
  RF_RX_ENV_*` lines of `src/pio/rf_rx_env.pio`'s c-sdk block into
  `$OUT/gen/rf_rx_env_defs.h` (the generated `rf_rx_env.pio.h` needs
  `hardware/pio.h`, so pure code cannot include it) and adds `-I$OUT/gen`
  to every C test. `synthfelica_env_defaults()` takes `count_cycles` /
  `off_start` / `off_end` = `RF_RX_ENV_COUNT_CYCLES` 4 /
  `RF_RX_ENV_OFFSET_START` 0 / `RF_RX_ENV_OFFSET_END` 9 (S1's placeholders
  2 / 5 / 3 are gone). The meter model follows D-S3-1: a new
  `high_cyc` (default `RF_SYS_PER_FC / 2`) is the comparator HIGH time after
  each rising edge; the run silence and the END time (last high end + G)
  count from the end of the last HIGH stretch; START is quantised up (lands
  0..3 clk after the rise, as the PIO's first high sample), END down (within
  the PIO's ±3 clk). `test_felica_codec.c` static-asserts
  `FELICA_ENV_WORD_START == RF_RX_ENV_KIND_START`, `FELICA_ENV_COUNT_MASK ==
  RF_RX_ENV_COUNT_MASK` and that the 4/fc default G is an exact G_eff at
  the ratio; it checks the defaults equal the RF_RX_ENV values and the
  START/END quantisation against the PIO's claims, and the formula sweep is
  now count_cycles 1..4. The decoder itself was not changed (its model "END
  − G = last rising edge" is now up to high_cyc + 3 clk off and still
  passes every test). felica_codec.h keeps its own two word constants (pure
  header); the S4 binding must fill `felica_env_cfg_t` from
  `rf_capture_env_count_cycles()` / `_offset_start()` / `_offset_end()` and
  give `gap_cyc` = the meter's G_eff = 12 + 4·`rf_rx_env_gap_counts(G)`, not
  the requested G (identical for the 4/fc default).
- **I-2 constants (S1 ↔ S2).** `felica_pcd.h` includes `felica_frame.h`
  unconditionally; S2's `__has_include` fallback copies of
  `FELICA_SLOT0/SLOT/PMM_T_NFC`, `FELICA_PKT_MAX`, `FELICA_RD_EARLY_NFC`,
  `FELICA_RD_MIN_TURN_NFC` are removed, `FELICA_RD_TAIL_NFC` (512, `#ifndef`)
  moved into `felica_frame.h` next to the other §2.2 reader defaults, and
  `FELICA_PCD_MAX_FRAME_NFC` uses `FELICA_BIT_NFC`. No `FELICA_*` macro is
  defined in two headers.
- **I-3 CMake.** S2's four modules (`felica_mac/card/cmd/pcd.c`) are added to
  `RF2040_SOURCES` beside S1's, so every firmware variant compiles them with
  `-Wall -Wextra` (0 warnings). Nothing references them yet: they are gc'd
  from the ELFs, as S1's are, until S4. `tools/check_ramfunc.py` roots for
  the FeliCa tag path remain S4/S5's.

Verified at integration: `tests/host/run.sh` (r25 and r10) 60 result lines
PASS, 0 FAIL (29 per ratio, incl. all 6 FeliCa C tests, test_rf_thresh_search,
both fwtests, pio_prog_check, test_pio_sim.py, test_tx_rearm.py; plus
pio_check and gen_felica_des --check); the m0sim stage SKIPs inside run.sh
and was run directly instead. `build.sh` with `RF2040_FORCE_PIOASM_LITE=ON`:
reader, NTAG tag demo and MF1 tag demo, each at ratio 25 and 10, 0 compiler
warnings, check_boot2 OK (BAUDR 4 | 2), check_ramfunc OK (0 failures) in all
six. `tools/m0sim/check_budget.py --board both` on the NTAG tag-demo ELF:
r25 12/12 PASS, r10 12/12 PASS. Not verified: everything S1–S3 list as
untested (no FeliCa caller yet, all FeliCa code is gc'd from the ELFs; §14
bench gates).

### 15.3 Slice S4 (reader binding, tag engine, demos, tests)

Files: `src/felica/felica_reader_rf.[ch]` (§10), `src/engine/felica_tag_engine.[ch]`
(§11), `src/app/demo_felica.[ch]` + `src/app/main.c` hooks (§12),
`CMakeLists.txt` (`RF2040_DEMO_FELICA`, `RF2040_DEMO_TAG_FELICA`), `build.sh`
(`./build.sh all`: variants reader / tag / mf1 / felica / tagfelica × ratios 25 / 10
in `build-<variant><ratio>`; the FeliCa check_ramfunc roots), `tools/check_ramfunc.py`
(`--flash-ok`); small additions to S1–S3 modules: `felica_pcd.[ch]`
(`felica_pcd_slot_of`, `felica_pcd_frames`), `felica_codec.[ch]`
(`felica_tag_dec_result` → RF_RAMFUNC), `rf_capture.h`/`capture.c`
(`rf_capture_env_gap_eff_cycles`), `rf_tag.h`/`tag.c` (`rf_tag_rx_level`). Tests:
`tests/host/airfelica.[ch]` + `test_felica_air.c`, `fwtest_felica_tag_engine.c`,
`fwtest_felica_reader_rf.c`, `test_pio_sim.py` (`test_env_load`) with
`pio_sim.py` (`exec_untimed`: PULL / MOV), `run.sh` (airfelica in PURE, the two
fwtest lines). The 14A code paths are unchanged (no 14A function edited; the HAL
additions are new functions; the reader / tag / mf1 ELFs contain no `felica*` symbol —
the FeliCa modules are gc'd there — and their symbol sizes equal the integration
build's except the Rev B3 LED code merged from main).

Open items resolved (O) and deviations (D):

- **O-S4.1 reader RX delay.** The engine counts `rx_delay_nfc` from the end of the
  actions; the command end (the reference of `rq->rx_open_nfc`, §2.1) is one 32/fc
  half earlier (O-S1.3), so `rx_delay = rx_open − 32` (0 below 32). The engine
  rounds the delay down and the window up to 32/fc; the capture enable lies
  `rx_start_nfc + 32` after the command end, which is the `t0` given to the slot
  assignment. The window is capped so that TX + delay + window ≤
  `RF_ENGINE_MAX_XFER_NFC` (678000/fc = 50 ms of IRQ-masked time); TX + delay alone
  beyond it → RF_PARAM before anything is sent.
- **O-S4.2 reader buffers.** Static SRAM: `FELICA_PCD_ACTIONS_MAX` actions,
  `FELICA_RD_RX_WORDS` (4096) raw words (16 KB) and as many events (32 KB). Not
  reentrant (one reader). `felica_reader_rf_last()` exposes the last transfer
  (delay, window, rx_start, G_eff, words, events, frames, first transition, overflow).
- **D-S4.1 capture size.** One 18-byte Polling answer (47 preamble bits) is ~390 env
  words; 4096 words hold ~10 answers, NOT the "16 slots of a 20-byte answer" of §10
  (fwtest_felica_reader_rf: 16 cards → 6197 words, 10 frames decoded, then
  RF_OVERFLOW). A TSN-15 Polling with more than ~10 cards returns RF_OVERFLOW with
  the frames that fit (felica_pcd then reports the transport status).
  `-DFELICA_RD_RX_WORDS=` raises it (12 B of SRAM per word).
- **O-S4.3 slot assignment.** `felica_pcd_slot_of(t)`: slot s covers
  `[SLOT0 + s·SLOT − FELICA_RD_EARLY_NFC, +SLOT)` (the RX window's own early margin),
  clamped to 0..15, so a card a little early, or the capture-enable bias, keeps its
  slot. `felica_pcd_frames()` (pure, shared with airfelica) is the decode loop:
  `felica_env_decode` until RF_NORESP / max / no progress; failed frames take an
  entry with `st` set and `len` 0.
- **Reader status precedence** as §10 but in this order: engine status → no word
  captured → RF_NORESP → buffer full → RF_OVERFLOW (the frames decoded from what was
  captured stay in resp / *n) → no frame → RF_NORESP → RF_OK with per-frame
  statuses. The env decoder cfg comes from `rf_capture_env_count_cycles()` /
  `_offset_start()` / `_offset_end()` and `gap_cyc` = G_eff =
  `rf_capture_env_gap_eff_cycles(G)` (new, flash: 12 + 4·`rf_rx_env_gap_counts(G)`;
  I-1).
- **O-S4.5 idle reference.** In the frame loop `now` is read BEFORE the pop that
  finds the FIFO empty; `felica_tag_dec_idle(now − RF_TAG_PUSH_LATENCY_TICKS)` then
  never declares an edge missing that is merely still in flight.
- **O-S4.6** `felica_tag_dec_result()` is RF_RAMFUNC (it runs between the frame end
  and the TX; S1 had it in flash).
- **O-S4.7 Polling cache.** The Polling answer's halves are cached keyed by the
  response bytes (LEN ≤ 20) and dropped on `FELICA_EV_IDENTITY_CHANGED`; an equal
  response reuses them (stats.polls). Other answers are encoded after
  felica_process.
- **O-S4.8 stats.** `felica_tag_stats_t` gains `polls`, `field_resets`,
  `clock_catchups` after the §11 fields (order kept). `abandoned` also counts a
  frame whose decoder needed the edge after its end (the reader sent again right at
  the frame end, O-S1.9): the frame is not processed.
- **D-S4.2 32-bit clock.** §11's "`rf_tag_now32` keeps the 32-bit clock (poll ≤ every
  0.48 ms)" cannot hold while IRQs are enabled in the slot wait (an IRQ, a slow
  flash felica_process or the TX itself can exceed 0.48 ms). The engine reads the us
  timer and the 16-bit counter back to back with IRQs masked; if the previous read
  is ≤ `FELICA_TAG_CLOCK_STALE_US` (400 µs) old it unwraps with `rf_tag_now32`,
  otherwise it re-anchors: estimate = previous + elapsed_µs·17357/256 (67.8
  ticks/µs at both ratios, no division), corrected by the counter's signed 16-bit
  difference from the estimate (stats.clock_catchups). A gap > 200 ms is not
  trusted: session restart (an answer in its wait counts late).
- **Flash boundary.** The one flash call in the timed path is the noinline
  `felica_tag_engine_process()` (felica_process + felica_take_events +
  felica_poll_tsn), after the command end with ≥ 2.4 ms (Polling) or the
  MIN_TURN/PMm budget ahead (§2.3). `check_ramfunc.py --flash-ok SYM` lets the
  walk accept that callee (reported, not walked); every other callee of the roots
  `felica_tag_engine_run`, `rf_tag_tx_felica_at`, `felica_tag_dec_start/step/idle/
  result`, `felica_picc_halves`, `felica_des3_core`, `rf_tag_rx_level` must be SRAM
  without libc or division helpers. GCC turned the Polling-cache byte loop into a
  `memcpy` call (caught by check_ramfunc); the loop now carries an empty asm memory
  barrier.
- **HAL additions** (new functions, 14A untouched): `rf_tag_rx_level()` (SRAM: the
  tag-RX comparator level through SIO, for the field-gap reset — the pin is low with
  no field for > `FELICA_FIELD_GAP_US`, MAC session cleared, session restarted,
  stats.field_resets); `rf_capture_env_gap_eff_cycles()`. No frame for
  `FELICA_TAG_IDLE_RESET_MS` (1 s) restarts the time base only.
- **Slot policy.** `FELICA_TAG_SLOT_POLICY` 0 (default): slot 0. Policy 1
  (`felica_tag_slot_rand`: xorshift32, multiply-shift into 0..TSN, no division) is
  tested only as the pure helper (range and coverage for every TSN), not in an
  engine run.
- **Demos (§12).** Reader: field on, 20 ms guard, reader-tap calibration when
  ≥ `FELICA_RECAL_MS` (2 s) old, Polling FFFF rc 0 TSN 3 (up to 4 cards: IDm / PMm /
  slot), Read Without Encryption of block 0x82 of service 0x000B on the first card,
  field off, 500 ms. Tag: `felica_defaults` image (IDm from the flash unique ID,
  upper nibble = system 0), main calls `demo_felica_tag_run(10000)`, which runs the
  engine in chunks of ≤ 2 s with `rf_thresh_cal_tag_env()` before each (§12 said
  "calibrate, run 10 s chunks": the recalibration between chunks is an S4 choice; the
  tag is deaf for the ~75 ms calibration every 2 s) and prints summed stats when they
  changed. CMake: either FeliCa option with the other or with `RF2040_DEMO_TAG` /
  `RF2040_DEMO_TAG_MF1` → FATAL_ERROR; main.c repeats it with `#error`.
- **Tests (§13).** The §13 "`test_felica_pcd.c` + airfelica" is `test_felica_air.c`
  (S2's `test_felica_pcd.c` keeps its scripted transport). airfelica runs the real
  codecs, `felica_tag_poll_tick` / `felica_tag_turn_tick` and `felica_pcd_frames`
  with drift 0 (jitter configurable); 5 comparator models × single card (poll /
  read / write / RSC / absent), 2–3 cards in distinct slots, a collision, a CRC
  slot, slot modulo TSN, TSN 15. `fwtest_felica_tag_engine.c`: the real engine on a
  cycle-level HAL mock (PIO-quantised pause words, 18-tick push latency, 8-deep FIFO
  with sticky overrun, 16-bit counter with RF_TAG_TB_OFFSET, the us timer of the
  ratio, the TX late rule, self-reception dips, injected IRQs only while unmasked):
  Polling answer in [slot start, +64/fc] never early (TSN 0 and TSN 3 / rc 1),
  cache hit, Read ≥ T_end + MIN_TURN, abandon-on-pause, late (a 0.35 ms IRQ just
  before the guard), clock catch-up (a 1 ms IRQ in the wait, answer still on time),
  an IRQ inside the guard held off until after the TX, self-reception guard,
  CRC / LEN corruption, field-gap reset, overrun restart, noise.
  `fwtest_felica_reader_rf.c`: the real binding on a mock engine that validates the
  descriptor, Manchester-decodes the actions (preamble, sync, CRC, terminating H),
  runs felica_card images and synthesises env words: delay = rx_open − 32, the
  window cap, delay 0 below 32, slots of 2–4 cards with ±13/fc offsets, read / write,
  every status of the precedence, CRC slot, D-S4.1 overflow. `test_pio_sim.py
  test_env_load` (D-S3-3): parses `rf_capture_env_start()` from capture.c and
  interprets it statement by statement (join change flushes both FIFOs, joined RX
  = no TX storage, blocking exec'd PULL on an empty FIFO = error, unknown statement
  = failure) from random prior SM state; the meter then starts with X =
  RF_RX_ENV_X0, OSR = g, PC = idle, empty FIFOs and produces the reference start's
  words; seven mutations (no unjoin, no rejoin, puts swapped, no second pull, mov
  before the first pull, no jmp, rejoin before the pulls) are all caught.
  Limits: the self-reception guard and the field-gap MAC reset are exercised but not
  distinguishable by the fwtest's outcome (the decoder discards the short dip train
  anyway; Polling does not depend on the MAC state) — mutating either still passes;
  the G_eff-vs-G mix-up is not observable at the 4/fc default (G_eff = G at both
  ratios). (All three closed by §15.5 T1–T3.)
- **Not done in S4:** the m0sim FeliCa variant (`check_budget.py --variant felica`,
  §13, S5); §14 bench gates.

Verified in S4: `tests/host/run.sh` (r25 and r10): 64 result lines PASS (32 per
ratio, incl. test_felica_air.c and the two new fwtests; test_pio_sim.py with
test_env_load), 0 FAIL, plus pio_check and gen_felica_des --check; the m0sim stage
SKIPs inside run.sh and was run directly. `./build.sh all` with
`RF2040_FORCE_PIOASM_LITE=ON`: reader, tag, mf1, felica, tagfelica at ratio 25 and 10
(felica / tagfelica r25 rebuilt from clean), 0 compiler warnings, check_boot2 OK
(BAUDR 4 | 2), check_ramfunc OK in all ten (tagfelica: 1 allowed flash boundary,
`felica_tag_engine_process`). `tools/m0sim/check_budget.py --board both`: NTAG and
MF1 tag ELFs, r25 and r10, 12/12 PASS each. Sizes: felica reader text 44.6 KB, bss
70.2 KB (the capture and event buffers); tagfelica text 57.1 KB, bss 3.4 KB. Not
verified: anything on hardware (§14), the FeliCa ELFs under m0sim (S5).

### 15.4 Slice S5 (m0sim FeliCa tag variant)

Files: `tools/m0sim/m0sim.py` (`TxSmFelica`, FeliCa air helpers `felica_crc` /
`felica_body` / `felica_pcd_levels` / `felica_dips`, reference answer decoder
`felica_picc_decode`, `felica_pmm_timeout_nfc`, `FelicaCardOracle`, `FelicaBench`;
`TagPeriph` with several TX SMs; `Core(trace_irq=True)` PRIMASK trace),
`tools/m0sim/check_budget.py` (`--variant felica`, auto-detected; `felica_script`,
`felica_evaluate`, `--edges`, 8-byte `--id`; selftest += FeliCa CRC / reader TX /
answer decoder), `tools/m0sim/README.md` (section "FeliCa tag variant"),
comments in `tools/m0sim/run_all.sh`, `tests/host/run.sh` and
`src/engine/felica_tag_engine.h` (`FELICA_IRQ_GUARD_TICKS`). **No firmware code
changed:** the S4 engine passed every assertion as built.

Decisions (O) and deviations (D):

- **O-S5.1 entry.** `FelicaBench` runs main.c's init calls (`rf_board_init`,
  `rf_carrier_init`, `rf_modulate_init`, `rf_load_off`, `rf_metronome_init`,
  `rf_engine_init`, `felica_tag_engine_init`; the board is detected by the
  firmware from the modelled GP2/GP7, as for 14A), `demo_felica_set_id(<--id>, 8)`,
  then `demo_felica_tag_run(2000)`: one `FELICA_RECAL_MS` chunk, i.e. one
  calibration and one 2 s `felica_tag_engine_run`. After the script the
  model's us timer jumps 100 s, so the engine's duration check ends the run
  (as the 14A bench ends `demo14a_tag_run`).
- **D-S5.1 calibration stubbed.** `rf_thresh_cal_tag_env()` returns a fixed duty
  (300) without running: it is flash code before the engine run, and its DAC,
  2-pole filter and settle waits (14 × 5 ms then; step-scaled since §15.5) are not
  modelled. Asserted: one
  calibration, one engine run.
- **O-S5.2 reader → tag air.** `felica_pcd_levels` is written from §4.1's rules
  (preamble 6 × 00, B2 4D, LEN..data, CRC-16/XMODEM, terminating H half), not
  from `felica_pcd_encode`. Every L run is one comparator-low dip, and the
  existing `PauseMeter` (the `rf_rx_pause` qualification, word = (interval −
  5) / 2, 8-deep FIFO, RXSTALL) reports its fall. `--edges fall/rise[/jitter]`
  in 1/fc sets the comparator model: by default ideal (`0/0`) and slow (`3/8/2`:
  every fall 3/fc late, every rise 8/fc late, each ±2/fc seeded jitter). A
  jitter larger than the fall delay is refused, because it could put the
  tag's command end before the air's. In a back-to-back pair with gap 0, the
  last L half of frame A and the first L half of B are one dip.
- **O-S5.3 SM2 model.** `TxSmFelica` reads the half length
  `RF_TX_FELICA_HALF_CYCLES` (32) and `RF_TX_FELICA_LEAD_CYCLES` (0) from the
  generated `rf2040_pio/rf_tx_felica.pio.h` next to the ELF (else from the
  `.pio`). It runs at clk_sys / R, autopulls at 32 with no gap at word
  boundaries, and on an empty FIFO stalls and holds the pin level. The pin is
  sampled at every half's centre from the first load-on and decoded by
  `felica_picc_decode`, which is written from BEH-FELICA-4 and independent of
  `felica_picc_halves`.
- **O-S5.4 expected bytes.** `FelicaCardOracle` runs `felica_process()` of the
  same ELF on a second unicorn core. Its card is built like `tag_setup`
  (`felica_defaults(id)` + `felica_init`, session state 0) and gets the same
  commands in the same order; CRC-error frames are not fed to it. This checks
  the radio path (pause words → `felica_tag_dec` → card → halves → SM2), not
  the card logic, which the host tests cover. The script adds independent
  structural checks:
  - response codes 01 / 07 / 09;
  - IDm = the id with its upper nibble cleared;
  - status flags 00 00;
  - block 82 bytes 0..7 = IDm;
  - the written block reads back and the other blocks are unchanged;
  - request code 1 answers LEN 20 (its SC, 88B4, is printed).
- **O-S5.5 timing reference.** T_end is the ideal air end of the last CRC bit
  (§2.1), so the comparator delay counts against the tag. Assertions:
  - Polling: first load-on within [T_end + SLOT0 + s · SLOT + OFFSET, +64/fc]
    for a slot s in 0..TSN, never early.
  - Other commands: the delay d from T_end satisfies d ≥
    `FELICA_TAG_MIN_TURN_NFC` and d ≤ `felica_pmm_timeout_nfc` (PMm[5], n)
    for a read of n blocks, or (PMm[6], 1) for the write. PMm comes from the
    oracle's Polling answer: 00 F1 00 00 00 01 43 00, so read (n + 2)·T and
    write 20·T.
  - The constants are read from the source defaults (felica_frame.h,
    felica_codec.h, felica_tag_engine.h). `-D` overrides of a build are not
    seen.
- **O-S5.6 back-to-back.** Two pairs: a Polling, then a Read starting 0 and
  0.2 ms after the Polling's command end (inside its slot wait). Required:
  the Polling is silent, the Read is answered on time, and
  `stats.abandoned` = 2 in total. The Polling `06 00 FF FF 00 00` has CRC
  0921, which ends in a 1 bit. So with gap 0 its last dip merges into the
  Read's first one, the decoder completes on the last mid-bit edge (O-S1.9),
  and the engine processes the Polling and abandons the answer in the slot
  wait, as with the 0.2 ms gap. A frame ending in a 0 bit would instead be
  dropped at its end (O-S4.8). The assertion holds either way.
- **D-S5.2 IRQ bound.** The guard term of §13's "frame + 0.3 ms guard + answer"
  is the literal 0.3 ms (or `FELICA_IRQ_GUARD_TICKS` if that were larger).
  - What a stretch may contain: the air time of the reader frames it
    overlaps (first dip to command end), plus the guard, plus the SM2
    enable-to-disable time of the answers it overlaps.
  - Against `FELICA_IRQ_GUARD_TICKS` (0.295 ms) alone, a Polling's masked
    TX tail is 0.27–0.38 µs over at r25 and 0.80–0.89 µs over at r10. That
    is the TX epilogue: SM2 re-arm, drain, return, unmask. The tool prints
    this figure but does not fail on it.
  - Margin to the 0.3 ms bound: 4.6–4.7 µs at r25, 4.1–4.2 µs at r10.
  - The longest stretch (4.57 ms at r25, 4.63 ms at r10) is the gap-0 pair:
    Polling, Read and the Read's answer, within its bound.
  - PRIMASK is traced from every CPSID / CPSIE / MSR PRIMASK executed. IRQs
    are never raised.
- **O-S5.7 counters.** Asserted exactly:
  - frames = frames sent (14);
  - crc_err 1, frame_err 0;
  - answered = answers on air (10);
  - late 0, abandoned 2, rx_overrun 0, field_resets 0;
  - polls ≥ 1 (measured 3).

  `clock_catchups` is only reported. It is 10 per run, because every answer
  TX takes over 400 µs and the clock is then re-anchored (D-S4.2). Also
  asserted: no pause-FIFO overflow, no SM2 FIFO overflow or underrun, one RX
  session, and SM1 never enabled.
- **O-S5.8 CPU attribution.** The `felica_tag_engine_process` and
  `rf_tag_tx_felica_at` entries are attributed to the frame whose command
  end − 64/fc precedes them. The decoder completes a frame on its last 1
  bit's mid-bit edge, before T_end (O-S1.9), so the time from T_end can be
  slightly negative.
- **O-S5.9 14A paths of the tool.** Changes:
  - `TagPeriph` keeps SM1 as before; extra TX SMs come through `extra_tx`
    (FSTAT, FDEBUG, FLEVEL, TXF, SHIFTCTRL and CTRL loop over them).
  - The DWARF struct walk only looks for typedefs the build can contain.
  - The PRIMASK trace is off by default.
  - `TagBench.firmware_init` checks the last `INIT_SEQ` entry.

  `check_budget` output for the NTAG and MF1 ELFs at both ratios and both
  boards is **byte-identical** (diff) to the pre-S5 tool's on the same ELFs.
- **Integration.** `--skip-non-tag` accepts a FeliCa tag ELF and the variant is
  detected. So `tests/host/run.sh`'s `RF2040_BUDGET_ELFS` stage and
  `run_all.sh` take FeliCa ELFs as they are; only their comments changed.

Measured, both boards, 8 cases per ratio (r25 | r10):

| Quantity | r25 | r10 | Window |
|---|---|---|---|
| Polling first load-on after slot start | +1.0..+5.2/fc | +1.8..+7.4/fc | [0, 64] |
| Read / Write first load-on after T_end | 1024.9..1029.6/fc | 1026.1..1914.9/fc | ≥ 1024, ≤ PMm (4 blocks: 24576/fc) |
| `felica_tag_engine_process` entry from T_end | −1.2..+2.6 µs | 0.1..4.7 µs | — |
| `rf_tag_tx_felica_at` entry from T_end, non-Polling | ≤ 72.3 µs | ≤ 132.5 µs | — |
| `rf_tag_tx_felica_at` entry from T_end, Polling | 2.4127..2.4132 ms | 2.4070..2.4081 ms | slot 0 at 2.4165 ms |

The 1915/fc (141 µs) at r10 is the 4-block read: `felica_process` from flash
with a cold XIP cache at 135.6 MHz.

Fault injection: every mutation was caught.

| Injection | Result |
|---|---|
| `-DFELICA_TAG_SLOT_OFFSET_NFC=100u` (r25) | LATE 101/fc |
| `-DFELICA_TAG_MIN_TURN_NFC=0u` (r25) | turn 337..777/fc < 1024 |
| `-DFELICA_IRQ_GUARD_TICKS=30000u` (r10) | 1500.9 µs > bound 1357.4 µs |
| `-DFELICA_PICC_PREAMBLE_BITS=46u` (r10) | preamble 46 ≠ 47 |
| Source tree with OFFSET 10 (ELF 0) | EARLY 8.7/fc |
| Word 10 of every answer pushed 700 µs late | SM2 underrun + decode error |
| One half inverted | invalid Manchester pair |
| One Manchester pair inverted | CRC wrong + oracle mismatch + structure |
| Load-on held after the frame | tail check |
| 1-deep pause FIFO | overflow, rx_overrun 1, RX restarted |

Not verified (model limits; README "FeliCa tag variant"):
- IRQs (traced, never raised; the IRQ catch-up and late paths are
  fwtest_felica_tag_engine's);
- field gaps;
- reader clock drift;
- ASK envelope slope beyond fixed delays + jitter;
- self-reception dips at the ENV comparator;
- slot policy 1;
- wait states, assumed as for 14A;
- every §14 bench gate.

### 15.5 Review fixes

Fixes for the confirmed findings of the S4/S5 review, each with a regression test where
the host can see it. Every timing value below still comes from `rf_ratio.h` /
`felica_frame.h` / the engine header; nothing is ratio- or board-specific.

- **R1 Echo bound (felica_card.c).** The SiliCa Echo (F0, byte 2 = 00) copied LEN bytes
  into resp, and LEN comes straight from the air (up to `FELICA_PKT_MAX` = 255) while
  resp is `FELICA_RESP_MAX` (205) — `s_resp` in the engine, followed by tag.c's `s_rx_jmp`
  and the MAC session. The donor's front end capped the frame; this port's did not. An
  Echo longer than `FELICA_RESP_MAX` is now not answered. `test_felica_card`: echoes of
  204..255 bytes into a `FELICA_RESP_MAX` buffer with a 64-byte guard behind it (≤ 205
  echo, > 205 silent, the guard intact). The engine's
  `_Static_assert(FELICA_RESP_MAX <= FELICA_PKT_MAX)` stays (halves of any response
  fit); the other direction is felica_process's contract.
- **R2 Polling answer late by a counter wrap (engine).** The slot wait left its loop on
  any `ahead <= TX_AHEAD`, negative included, and narrowed T_tx to the HAL's 16-bit
  start, whose late check (`(int16_t)(e16 - now) < -1`) sees a start 32769..65535 ticks
  past as ahead: the answer went out 65536 ticks (0.97 ms) late and counted as answered.
  Now `ahead < -1` on the 32-bit clock is `late` before the HAL call. fwtest `t_late_alias`:
  an IRQ 21000 ticks before slot 0 lasting 700..1300 µs is always late, nothing sent
  (before: 800..1200 µs answered +966.6 µs).
- **R3 Field gap = continuous low (engine).** The gap was "now − last idle high sample >
  5 ms", so the IRQ-masked `fel_frame()` (frame + slot wait + TX, up to ~35 ms) counted as
  "no field" and one low sample right after a long exchange (the comparator's ring-down
  after our own load modulation) cleared the MAC session. Now the span is measured from
  the first low idle sample, every high sample or decoded frame/answer ends it, and the
  reset needs the pin low at every idle sample for > `FELICA_FIELD_GAP_US`. (An IRQ
  > 5 ms between two low samples still counts: both samples were low.)
- **R4 Session restart clock reads (engine).** `sess_restart()` read the counter then the
  timer with IRQs on; an IRQ ≥ ~967 µs between them left `clk_us` late, the next
  `now_tick()` unwrapped a counter that had moved ≥ 65536 ticks, and the 32-bit clock
  stayed one wrap behind until the next restart (every answer 0.97 ms late). Both reads
  (and `rf_tag_rx_start()`) now run in one IRQ-masked block, timer first as in
  `now_tick()`. fwtest `t_restart_irq`: a 1 ms IRQ at every point 0..140 clk into the run
  start, then a Polling answered in its slot.
- **R5 Threshold settle (rf_thresh).** The fixed `RF_THRESH_SETTLE_US` 5000 is 1.9 τ of the
  slow pole of two passive 10k/100n sections in cascade (poles 0.382/RC and 2.618/RC,
  residual ≤ 1.171·e^(−t/2.618 ms)): ~17 % of every step was left, and the binary search
  never revisits a decision. The topology is assumed worst-case (loaded, unbuffered;
  a buffered filter settles faster, so
  the bound holds for it too; §14 bench gate). New pure `rf_thresh_settle_us(step,
  full_scale)` (`rf_thresh_search.c`): wait until 1.171·step·e^(−t/τ) ≤ e = full_scale /
  2048 (1.6 mV), i.e. τ·ln2·⌈log2⌈1.171·step/e⌉⌉, minimum `RF_THRESH_SETTLE_MIN_US` 100;
  the first probe (previous level unknown) gets the full-scale wait (~21.8 ms).
  `RF_THRESH_TAU_US` 2618 is an `#ifndef` default. `test_rf_thresh_search` models the
  loaded filter (RK4) and runs the calibration as `rf_thresh.c` does: peak within 2e of
  the true boundary over 120 random boundaries (measured ≤ 6 | 3 counts at r25 | r10),
  the filter within 2e of the working threshold at return, whole calibration ≤ 138.4 ms;
  the same model with the old fixed 5 ms misses by 484 | 245 counts (the test asserts
  the model is that sensitive). Cost: the tag is deaf ~140 ms per `FELICA_RECAL_MS`
  chunk instead of ~75 ms (§15 Demos).
- **R6 Settled on return (rf_thresh).** `calibrate()` applied the working threshold (or
  `RF_DAC_DEFAULT` without a signal) and returned at once, so the next Polling ran on a
  threshold still moving down from the peak. Both paths now wait
  `rf_thresh_settle_us(|th − last probe|)` (~11 ms for a 3 % step at a
  4000-count peak). The review was split on the impact; the fix is cheap.
- **R7 Phase-dithered edge probe (rf_thresh).** `probe_edges()` polled SIO in a loop of
  fixed period P, from the same clk_sys as the carrier, so it only saw carrier phases that
  are multiples of gcd(P, `RF_SYS_PER_FC`) (at r10 with the as-built ~18 clk: every other
  phase; with P a multiple of 10 or 25: one constant level). Each sample is now preceded
  by `delay_3n(x & 31)` (inline asm `subs`/`bcs`: 3n + 2 clk, xorshift32 x): a 3-clk step
  is coprime to 25 and 10 (`_Static_assert(RF_SYS_PER_FC % 3 != 0)`), so the sampled
  phase is uniform over the carrier period whatever P the compiler produced. Not
  host-testable (SIO + PIO carrier); checked in the r25 / r10 disassembly (below).
- **R8 14A threshold restore (main.c).** §8 and `rf_thresh.h` said the 14A modes restore
  `RF_DAC_DEFAULT` when they start; nothing did (only `rf_dac_init()` at boot). New
  `rf_thresh_default()` (apply + full-scale settle) is called once before the 14A tag and
  reader loops. No runtime change today (the FeliCa and 14A demos are separate builds,
  main.c `#error`), but the contract now holds for an image that switches modes.
- **R9 `build.sh all` hermetic.** Each variant passed only its own `-DRF2040_DEMO_*=ON`, and
  CMake's cache keeps option values, so one run with a demo option in
  `RF2040_CMAKE_ARGS` (or a stale cache) silently changed the image of other build
  dirs. Every variant now passes all four demo options ON or OFF, and `all` refuses a
  `-DRF2040_DEMO_*` in `RF2040_CMAKE_ARGS`.

Tests made meaningful (each verified by a temporary mutation of a scratch copy, reverted:
the repo files were never mutated):

- **T1 self-reception guard** (`t_guard_matters`): the mock's two ring-down dips (TX end +
  20 and + 340 ticks, inside `RF_TAG_TX_GUARD_TICKS`) are followed on the same bit lattice
  by a reader POLL3 whose preamble run has only 14 edges (min_preamble_bits − 2). With the
  guard it is not accepted (answered 1, frames 1); without it the own dips complete a
  16-zero preamble and a second answer goes out. Control: the 14-edge frame alone is not
  answered, a 16-edge one is.
- **T2 MAC session / field gap** (`t_mac_session`, MAC on, the pin low for 128/fc after
  every TX end): RC write → 12-block read (~8 ms answer) → [ID, MAC_A] read (00 00,
  MAC_A ≠ 0) → (8 ms field gap) → [ID, MAC_A] again: refused (SF1 02, SF2 B2) after
  the gap, the same MAC_A without it; field_resets 1 | 0. `t_abandon` (a ~5.7 ms chain)
  now also runs with the post-TX low and asserts field_resets 0.
- **T3 G ≠ G_eff** (`fwtest_felica_reader_rf_gap5`, run.sh): the reader-binding test built
  again with `FELICA_ENV_GAP_NFC` 5: G 125 | 50 clk, G_eff 124 | 48 (asserted different).
- **T4 slot policy 1** (`fwtest_felica_tag_engine_policy1`, run.sh, every scenario plus
  `t_policy1`): 16 Pollings with TSN 3, each answer in [slot start, +64/fc] of a slot
  0..3, more than one slot used, field_resets 0 across ~7 ms slot-3 chains.
- **T5..T7**: `t_late_alias` (R2), `t_restart_irq` (R4), `t_refeed` (O-S4.8: a foreign
  Polling whose CRC ends in a 0 bit, then with no gap a POLL0 with exactly 16 preamble
  edges whose first edge is the re-fed one: frames 2, abandoned 1, answered 1 on time).

| Mutation (scratch copy) | Caught by (r25 and r10; policy 0 and 1) |
|---|---|
| idle loop never ignores (`if (0 && s.ignoring)`) | T1: answered 2 tx 2 frames 2 |
| field gap without `s_sess.state = 0` | T2: MAC_A after the gap 00 00 |
| old field-gap rule (last high sample, no refresh after a frame) | T2 + t_abandon: field_resets 1, MAC_A refused without a gap |
| no `ahead < -1` check | T5: 800..1200 µs answered, +65537 ticks |
| old `sess_restart` (counter, timer, IRQs on) | T6: answer +65537 ticks |
| `sess_restart` timer first but IRQs on | T6: answer +65537 ticks |
| re-feed dropped (`have = false`) | T7: frames 1, answered 0 |
| policy 1 slot forced to 0 | T4: slots used {0} (policy-1 build only) |
| G and G_eff swapped in felica_reader_rf.c | T3 (gap 5): descriptor gap 124 / 48; invisible at gap 4 |
| Echo bound removed | test_felica_card: guard overwritten, LEN > 205 answered |
| `rf_thresh_settle_us` → fixed 5000 | test_rf_thresh_search: 1326 failures (484-count misses) |

Verified (review fixes): `tests/host/run.sh` (r25 and r10): 72 result lines PASS, 0 FAIL
(incl. the new `fwtest_felica_tag_engine_policy1` and `fwtest_felica_reader_rf_gap5` per
ratio, pio_check, gen_felica_des --check; the m0sim stage SKIPs inside run.sh and was
run directly). `RF2040_CMAKE_ARGS=-DRF2040_FORCE_PIOASM_LITE=ON ./build.sh all` after a
`clean` of all ten build dirs (PIO headers from pioasm_lite in every one): reader, tag,
mf1, felica, tagfelica at ratio 25 and 10, 0 compiler warnings, check_boot2 OK (BAUDR
4 | 2), check_ramfunc OK in all ten (tagfelica: the one allowed flash boundary,
`felica_tag_engine_process`); every build dir's cache now holds exactly its variant's
demo options; `all` with `-DRF2040_DEMO_TAG=ON` in `RF2040_CMAKE_ARGS` exits 2 before
configuring. `probe_edges` in build-felica25: the dither is `subs r2, #1; bcs` before
each SIO read. `tools/m0sim/check_budget.py --board both`: NTAG, MF1 and FeliCa tag
ELFs at r25 and r10, 12/12 PASS each (8 scenarios + 4 board-ID checks). Not verified:
anything on hardware (§14), in particular the real DAC filter topology and settle
(R5/R6), the comparator ring-down the T1/T2 mocks assume, and R7's phase coverage.

**Final-review nit (lead).** The slot wait's last `now` was read before `irq_mask()`; an IRQ
(or two back to back) between that read and the mask could leave a stale `ahead` and let a
start more than 32768 ticks late reach the 16-bit HAL check. The engine now re-reads `now`
(and `clk_bad`) with IRQs masked after the loop, before the late check.
