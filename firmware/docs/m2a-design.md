# ISO 14443A card selection and NTAG21x emulation

See [NFC-A polling](m1-design.md) for the initial reader exchange.
During emulation, `rf_field_off()` holds both carrier outputs low.
Driving MOD high connects the load. The tag receives on GP15 on the Pico
and GP0 on the Zero. See the [board pinouts](board-design.md) for details.

## 1. Module map and resources

| Path | Role | Kind |
|---|---|---|
| `src/engine/rf_types.h` | + `RF_RAMFUNC()` (§2.3) | pure |
| `src/proto/iso14a.[ch]` | + split framing, Manchester half-bits, helpers | pure |
| `src/engine/tag_rx_decode.[ch]` | pause timestamps -> Miller framed bits | pure, RAMFUNC |
| `src/proto/iso14a_picc.[ch]` | PICC state machine (ISO part) | pure, RAMFUNC |
| `src/proto/ntag21x.[ch]` | NTAG213/215/216 personality | pure |
| `src/proto/iso14a_pcd.[ch]` | reader logic (anticollision, select, transceive) over an injected bit-level xfer | pure |
| `src/pio/rf_tx_manchester.pio` | tag TX: half-bit stream -> fc/16 subcarrier on MOD | PIO1 SM1 |
| `src/hal/tag.c`, `rf_tag.h` | tag front end: pause-meter session, timebase, timed TX | SRAM |
| `src/engine/tag_engine.c`, `rf_tag_engine.h` | listen -> decode -> PICC -> timed answer loop | SRAM |
| `src/proto/iso14a_reader.[ch]` | firmware binding of `iso14a_pcd` to `rf_engine_reader_xfer` | App transfer in SRAM |
| `src/app/demo14a.[ch]` | reader demo (activate, NTAG read) / tag demo (emulate NTAG215) | flash |

Reader RX uses PIO0 SM1. Tag RX uses PIO1 SM0 and tag TX uses PIO1 SM1. PWM slice 3 is the tag time base. See the [App PIO budget](m3-design.md).

## 2. Timing

### 2.1 Units

fc = 13.56 MHz, clk_sys = `RF_SYS_PER_FC` fc: 25 fc (339 MHz, default) or
10 fc (135.6 MHz), one build-time constant (`src/engine/rf_ratio.h`,
docs/clk-ratio-design.md). Tag RX pause meter: clk_sys/`RF_SYS_PER_TAG_TICK`
(÷5 | ÷2) = 5 ticks per 1/fc (`RF_TAG_TICKS_PER_FC`, 67.8 MHz at both
ratios); half-bit 64/fc = 320 ticks, bit 128/fc = 640 ticks. Tag TX PIO:
clk_sys/`RF_SYS_PER_FC` (÷25 | ÷10) = 1 cycle per 1/fc. Every tick
constant below is ratio-independent; CPU work is constant in clk_sys, so it
costs 2.5x more 1/fc at ratio 10 (figures below give both where it matters).

### 2.2 Tag time base and FDT

- `rf_tag_rx_start()` enables the pause SM (PIO1 SM0, PC = entry) and the
  timebase PWM slice (÷`RF_SYS_PER_TAG_TICK`, TOP 0xFFFF, counter 0) back to back with IRQs
  masked; the fixed offset between the two is `RF_TAG_TB_OFFSET` ticks
  (estimated from the code path, confirm at T3). Pause k's absolute tick
  T_k = sum of `rf_tag_interval_ticks(word)` since start (uint32, mod 2^32);
  the PWM counter reads `(T + RF_TAG_TB_OFFSET) mod 2^16` at tick T. Only
  16-bit **differences** are used, so the CPU must look at the counter at
  least every 0.96 ms while a frame is in flight (it does: IRQs masked from
  the first pause of a frame until its answer is sent).
- Frame end: no new pause for `RF_TAG14A_EOF_SILENCE_NFC` (288/fc) after the
  last one.
- PICC answer start (first subcarrier edge of SOF) per ISO/IEC 14443-3:
  `T_tx = T_last_pause + width + iso14a_fdt_nfc(n, last_bit_one)*5`
  (`rf_tag14a_answer_tick(last_pause_tick, width_ticks, ...)`) where the
  FDT reference is the END of the last pause. ISO/IEC 14443-2 allows PCD
  pause widths t1 = 28..40.5/fc while the PICC FDT tolerance is only
  0..+0.4 us (~0..+5.4/fc, never early), so no constant width fits every
  PCD (a fixed 32/fc answered up to 8.5/fc early, found by the pause-width
  host test). The tag therefore **measures every pause end**:
  - The pause meter reports only qualified falls; its word is pushed ~18
    ticks after the fall, i.e. while the pause (>= 140 ticks) is still in
    progress. With IRQs masked the engine pops it and calls
    `rf_tag_rx_pause_end()`, whose loop is `rf_tag_pe_probe()` in the
    SDK-free `src/hal/rf_tag_pe.h` (the host mock compiles the same loop
    with its own register accessors):
    - BUSY if a further word is already queued (CPU behind; the pin may
      show a later pause); LATE if the tag-RX pin (`rf_board.tag_rx`, via `sio_hw->gpio_in`)
      already reads high at the first sample (CPU late, possibly inside a
      spike: not trusted).
    - ARM: clear the tag-RX pin's raw EDGE_LOW status in IO_BANK0
      (Pico GP15 `INTR1`, Zero GP0 `INTR0`)
      (write-1-to-clear + read-back, so the clear is in effect before the
      next sample; the raw status latches whatever the FUNCSEL, like
      `host_detect.c`'s use of it), sample the pin, and re-arm while the
      pin is low but a fall is already latched (the probe started inside
      a spike).
    - Phase A: pin-only poll (7 clk_sys per poll) until a high sample, then
      read the time-base counter at once: candidate c0.
    - Phase B (**rise qualification**): accept c0 only if no read of the
      latch + level shows a fall or a low level until a counter read
      (every 4th poll, taken BEFORE that poll's latch read) is
      `RF_TAG_PAUSE_END_QUAL_TICKS` (150 ticks = 30/fc) past c0. The latch
      catches every transition of the synchronised input, so a spike or
      glitch of ANY width, even one narrower than a poll, rejects the
      candidate; the probe then re-arms and waits for the next rise. The
      accepted c0 follows the LAST rise of the pause: never early, at
      worst late (a dip that ended before it was noticed makes the next
      candidate later).
    - Phases A, B, every re-arm and every rejected round share one bound,
      `RF_TAG_PAUSE_END_SPIN_MAX` = `RF_SCALE_FROM_25(512)` = 512 at ratio
      25, 205 at ratio 10 (rf_tag_engine.h; a CPU-time bound scaled to keep
      its wall-clock meaning): stuck low SPIN_MAX × 7 clk_sys ≈ 10.6 us;
      rises followed by dips ≈ SPIN_MAX × 14 clk_sys ≈ 21 us (both ratios). Every rejected round also checks a wall-clock bound,
      `RF_TAG_PAUSE_END_TMAX_TICKS` = W_MAX + QUAL + 16/fc = 94/fc ≈ 7 us
      from the probe start (a round can break at its first phase-B poll, so
      chatter synchronised with the loop would otherwise never exhaust the
      poll bound — found by the M2a verifier). ARM re-tries and phase-A
      polls are bounded by SPIN_MAX only: hard worst case SPIN_MAX × ~29
      clk_sys ≈ 44 us at either ratio (host cost model; typical chatter
      7..12 us at ratio 25). No
      division, no calls, SRAM.
    - Why 30/fc: (a) >= 16 ticks, the counterpart of the meter's low-glitch
      rule (a resumed low the meter ignores or cannot see never ends a
      pause); (b) >= W_MAX - W_MIN_MEAS + latency + 1 ticks (W_MIN_MEAS =
      W_MIN + the measured end's latency `RF_TAG_PAUSE_END_LAT_MAX_TICKS`,
      so 141 ticks at both ratios; clock-ratio slice): an accepted rise R that is
      NOT the final one is followed by > QUAL - 1 ticks of carrier and then
      more low, so if the final rise is within W_MAX of the fall, E_R - start
      < W_MIN_MEAS and the width is rejected — a plateau of carrier inside a
      pause can never give a plausible early end. A legal pause end is
      followed by >= 87/fc of carrier (pauses >= 128/fc apart), so real
      ends are never rejected. `tag.c` static-asserts (a), (b) and the
      16-bit range.
    - Absolute end tick E = T + (uint16)(end16 - (T + RF_TAG_TB_OFFSET)).
  - Invalid (no measurement): BUSY, LATE, the bound hit; rejected: a width
    E - start outside `RF_TAG_PAUSE_W_MIN_MEAS_TICKS`..`RF_TAG_PAUSE_W_MAX_TICKS`
    (20/fc + the probe latency .. 48/fc — e.g. the CPU was so late that it
    saw the NEXT pause; the latency term makes W_MIN a bound on the PIN's
    pause at both ratios: with the bare 20/fc a 19/fc pin pause passed at
    135.6 MHz and answered ~12/fc early).
  - Split pauses (one pause reported twice: a high spike inside it with a
    resumed low >= 16 ticks, `rf_rx_pause.pio`): the shared tracker
    `rf_tag_pw_*` (rf_tag_engine.h) merges reports closer than
    `RF_TAG14A_MERGE_NFC` (48/fc) exactly like `rf_tag14a_decode`, and
    measures the merged pause from the FIRST report's start to an end
    measured AFTER the latest report: a merged re-report at tick t voids
    an end at or before t (`(int32_t)(end - t) <= 0`, the pin was low
    again at t, so that end was a rise inside the pause), an end after t
    (the first probe ran through to the final rise) is kept. With the
    qualified probe an end before a re-report cannot even be plausible;
    the rule is defense in depth for any end source (verifier repro: a
    spike 21/fc before the end with the re-report's probe late answered
    ~4/fc early and uncounted with the old "latest valid end" rule).
  - `width = rf_tag_pw_width()`: measured `E - start - CAL` if the last
    pause has a plausible measurement; else **borrowed**: the most recent
    plausible width of an earlier pause of the same frame (PCD widths are
    consistent within a frame) + `RF_TAG_PAUSE_BORROW_MARGIN_TICKS` (3: the
    two pauses' start-detection lags differ by up to 2 ticks, + 1 for
    rounding — never early, <= 0.6/fc late); else **nominal**
    `RF_TAG14A_PAUSE_NFC` (32/fc; early by t1 - 32/fc for t1 > 32 — last
    resort). Borrowed/nominal answers are counted in
    `rf_tag_stats_t.width_borrowed / width_nominal` for T3.
  - Since `T_last + width = E - CAL`, the PIO's start-detection lag (0..2
    ticks, 2-tick `jmp pin` sampling) cancels; only the end latency
    remains. Phase A + the counter read are fixed-order inline asm in
    `tag.c` (`RF_TAG_PE_POLL_A`; in C, GCC's schedule drifted to an
    8-cycle loop with 5 moves before the counter load, 14..21 clk_sys):
    a 6-cycle poll `subs`/`beq`/`ldr gpio_in`/`lsls`/`bpl`, exit = not-taken
    `bpl` + the APB counter `ldr` (sampled 2..4 cycles in). SIO input
    synchroniser 2 clk_sys + poll phase 0..5 + exit 4..6 = 6..13 clk_sys =
    `RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC` (`tools/m0sim/check_budget.py`
    measures 8..13 on the built ELFs, to the end of the load, and fails
    outside the constants); with the counter truncated to the tick,
    E - rise ∈ (0.2, 2.6] ticks (0.04..0.52/fc) at ratio 25 and (2, 6.5]
    ticks (0.4..1.3/fc) at ratio 10,
    never early, for a rise during steady phase-A polling; a rise just
    after a round's ARM sample (~23 clk_sys) or a round whose ARM finds the
    pin already high after a rejected spike (dip notice + base latency,
    host sweep up to 59 | 65 clk_sys ≈ 2.4/fc at ratio 25, ≈ 6.5/fc at ratio 10 —
    beyond the +5.42/fc ISO tolerance on its own) measure later, never
    early: the probe FLAGS those ends (`RF_TAG_PE_OK_LATE`) and the width
    tracker uses a borrowed width instead, the flagged end only as the last
    resort before the nominal width (`RF_TAG_PW_FLAGGED`, clk-ratio slice).
    `RF_TAG_PAUSE_END_CAL_TICKS` (subtracted from E) is the largest value
    that keeps a measured end at or after the rise, (LAT_MIN_CYC - D) / D
    with D = `RF_SYS_PER_TAG_TICK`: **0** at ratio 25 (subtracting a tick
    could make a fast exit early) and **2** at ratio 10. **T3 items:** confirm the latency on the scope, and
    measure the tag-RX comparator's rise delay vs the field's real pause
    end (envelope detector + threshold; rise and fall delays differ and are
    unknowable on the host) and put it into the calibration constant.
  - Time-base safety / FIFO: the pause SM keeps pushing during a probe.
    Legal pauses start >= 128/fc apart and a probe returns ~30/fc after
    its pause's rise (<= ~79/fc after the fall), so a normal probe overlaps
    at most a split re-report of its own pause; repeated spikes push one
    word each, and the 8-deep RX FIFO could fill only in an extreme case
    with the probe running to its bounds (≤ ~44 us). That is never silent: a
    push into the full FIFO sets RXSTALL, `rf_tag_rx_overrun()` reports
    it and the engine restarts the session (counted in `overruns`).
    Everything stays `__time_critical_func` / always-inline, no flash
    calls, no division.
  - Budget: the last probe returns <= ~T_last + 79/fc on a clean pause,
    before silence detection at T_last + 288/fc, so the n = 9 budget below
    is unchanged; under comparator chatter it may run to its bounds
    (<= ~44 us ≈ 600/fc worst at either ratio; typical 7..12 us), which
    then eats into the ~900/fc budget — a fixed-n answer may be missed (counted `late`), never
    sent early.
  Plus `RF_TAG_TX_LEAD_TICKS` (enable -> first symbol latency of the TX SM).
- Budget for n = 9: EOF detection at T_last + 288/fc (+ push latency),
  answer due at ~T_last + t1 + (1172 or 1236)/fc = ~T_last +
  1200..1276.5/fc with the measured t1 = 28..40.5/fc, TX enable 3/fc
  earlier → ~900..980/fc ≈ 66..72 us ≈ 22.5k..24.5k clk_sys at ratio 25
  (339 MHz) but only **≈ 9.0k..9.8k clk_sys at ratio 10** (135.6 MHz) for
  decode + PICC + encode + FIFO preload. The batch decode after silence
  (SELECT ~14.65k clk_sys, M0+ cycle model) fit only at ratio 25; since the
  clk-ratio slice the decoder streams per popped pause and the PICC answers
  fixed-n frames from precomputed Manchester halves, so silence -> late
  check is ~0.46k..0.64k clk_sys at both ratios (`tools/m0sim/check_budget.py`
  on the real ELFs, docs/clk-ratio-design.md "As built"). Anticollision/SELECT answers are `fixed_n`;
  missing them is counted (`late`) and the frame is dropped. Other answers
  may move to a later n on the 128/fc grid (ISO allows any n >= 9).
- IRQ masking: from the first pause of a frame to the end of its answer
  (bounded: max frame 66 bytes ≈ 5.7 ms RX + FDT + 5.7 ms TX, hard cap
  50 ms like the reader engine, NFR-4). Idle listening has IRQs enabled.
- Self-reception: pauses whose time falls inside [T_tx, T_tx_end + 128/fc]
  are ignored (still summed into the time base — **never drop a word**). A
  pause FIFO that was seen full means lost words → time base invalid →
  `rf_tag_rx_start()` again (counted as `overruns`).

### 2.3 SRAM placement

FR-ARCH-2: everything between "frame complete" and "TX enabled" runs from
SRAM: `tag.c`, `tag_engine.c` (`__time_critical_func`), and the pure
functions they call: `rf_tag14a_decode`, `iso14a_picc_rx` + its helpers,
`iso14a_manchester_halves`, `iso14a_crc`, `iso14a_odd_parity`,
`iso14a_frame_split`, `iso14a_last_bit`, `iso14a_fdt_nfc` (marked
`RF_RAMFUNC`, which is a no-op on the host build; firmware compiles with
`RF_FIRMWARE=1`). Rules for RF_RAMFUNC code: no libc calls (no memcpy/
memset — write loops), no `/` or `%` by non-powers of two (the M0+ has no
divide instruction; the helpers may be in flash), no calls to non-RAMFUNC
functions. Personality hooks: `on_select` / `on_deselect` run inside
`iso14a_picc_rx` on the fixed-n ATQA/SAK paths (and on reset), so they must
be SRAM-resident `RF_RAMFUNC` (the NTAG ones, incl. `clear_session`, are);
`on_frame` (NTAG commands) may run from flash (XIP) because its answers are
not `fixed_n`. The demo also copies the ops table to SRAM (no `.rodata`
read from flash in the PICC). `rf_engine_reader_xfer` (reader, SRAM) is
checked the same way: no 64-bit multiply (it would pull
`__aeabi_lmul` from flash), `objdump` shows no call into 0x10xxxxxx.

## 3. Codec additions (`iso14a.h`, see header for exact contracts)

`iso14a_frame_split`, `iso14a_unframe_split`, `iso14a_framed_to_data_bit`,
`iso14a_manchester_halves`, `iso14a_last_bit`; constants
`ISO14A_BIT_NFC`, `ISO14A_HALFBIT_NFC`, `ISO14A_MAX_FRAME_BYTES` (66),
`ISO14A_MAX_FRAME_BITS`.

## 4. Tag RX decode (`tag_rx_decode.h`)

### 4.1 Model

SOF = Z at half 0; slot s >= 1 = halves 2s/2s+1; pause on even half = Z
(0), odd = X (1), none = Y (0). Lattice index of each pause is taken
relative to the previous accepted pause (drift tracking):
k_i = k_{i-1} + round((t_i - t_{i-1}) / 320 ticks), |error| <= tol.
End: last pause odd → data = slots 1..S (last bit 1); even → it is the EOF
Z, data = slots 1..S-1 (last bit 0). Check: REQA 26 → bits 0110010 →
Z Z X X Y Z X Y | EOF Z Y → last pause = EOF Z at slot 8 → 7 bits, last
bit 0.

### 4.2 Frame end

The largest gap between pauses inside a frame is 256/fc (X, Y, X); after
the last pause the EOF adds at most 256/fc of no pause. 288/fc silence =
frame complete.

## 5. PICC (`iso14a_picc.h`)

See header. Notes: the anticollision answer for NVB = 0x20 + 16*b + r
(b whole bytes incl. SEL/NVB, r bits) starts at UID-CLn bit
`(b-2)*8 + r` and is framed with `iso14a_frame_split` over the 5-byte
CLn+BCC; the PCD's partial bits must equal ours, else silence. Cascade
tag CT = 0x88. SAK on non-final levels = 0x04 (only the cascade bit; ISO
says other bits are RFU there), final = cfg.sak & ~0x04. ATQA bits 7-6
(UID size) are taken from cfg as given (personality supplies a consistent
ATQA, e.g. NTAG 44 00).

## 6. NTAG21x personality (`ntag21x.h`, BEH-EMU-4)

Pure C, from the public NXP NTAG213/215/216 datasheet:

- Geometry: 213 = 45 pages (0x00-0x2C), 215 = 135 (0x00-0x86), 216 = 231
  (0x00-0xE6); 4 bytes/page. CFG0 at 0x29/0x83/0xE3, CFG1 +1, PWD +2,
  PACK +3; dynamic lock bytes at CFG0-1.
- `ntag21x_init(t, type, uid7)`: factory image: page0 = UID0..2 + BCC0
  (0x88^UID0^UID1^UID2), page1 = UID3..6, page2 = BCC1 (UID3^..^UID6),
  0x48, 0x00, 0x00; page3 CC = E1 10 12 00 / E1 10 3E 00 / E1 10 6D 00;
  page4 = 03 00 FE 00 (empty NDEF TLV), rest 0; CFG0 = 04 00 00 FF
  (AUTH0 0xFF = no protection), CFG1 = 00 05 00 00, PWD FF FF FF FF,
  PACK 00 00. ATQA 44 00, SAK 00. `ntag21x_picc_cfg()` fills an
  `iso14a_picc_cfg_t`.
- Commands (CRC checked; CRC error or parity error → NAK 0x1; bad
  argument → NAK 0x0; after any NAK → `ISO14A_PERS_IDLE`):
  GET_VERSION 60 → 00 04 04 02 01 00 {0F,11,13} 03;
  READ 30 a → 16 bytes = pages a..a+3, rolling over to page 0 past the
  last page; PWD/PACK read as 00; a > last → NAK 0x0;
  FAST_READ 3A s e → pages s..e (s <= e <= last, (e-s+1)*4 <= 64 else
  NAK 0x0);
  WRITE A2 a d0..d3 → ACK 0xA (pages 2..last; page 2 writes only bytes 2-3
  as lock bits OR'ed; page 3 CC is OTP: OR'ed; pages 0-1 → NAK 0x0);
  COMPAT_WRITE A0 a → ACK, then the next frame (16 bytes + CRC) writes
  its first 4 bytes, ACK;
  READ_CNT 39 02 → 3-byte NFC counter (00 00 00 unless enabled); READ_SIG
  3C 00 → 32 bytes of the configured signature (default zeros);
  PWD_AUTH 1B p0..p3 → PACK (2 bytes) if equal to PWD else NAK 0x0;
  password protection (AUTH0/PROT) enforced for READ/WRITE when AUTH0 <=
  last page: reads of protected pages need prior PWD_AUTH only if PROT=1;
  writes always need it.
  Anything else → silent, `ISO14A_PERS_IDLE`.
- Factory details: dynamic lock page (CFG0 - 1) = `00 00 00 BD`. UID0
  and UID3 must not be 0x88 (the cascade tag; UID3 is the first byte of
  cascade level 2, which `iso14a_picc_init` refuses): `ntag21x_init` and
  `ntag21x_load` reject UID0 = 0x88 and UID3 = 0x88; the demo maps UID3
  0x88 -> 0x89 before calling them.
- **Known incompatibility:** FAST_READ is limited to 16 pages (64 bytes =
  the PICC frame limit `ISO14A_MAX_FRAME_BYTES`); longer ranges get NAK 0
  although real tags answer them.
- Lock bits / OTP beyond the above are stored, not enforced (documented
  limitation). `on_select` / `on_deselect` are RF_RAMFUNC (§2.3).

## 7. Reader logic (`iso14a_pcd.h`)

Bit-level transport injected by the caller (firmware: engine; host: virtual
air):

```c
typedef struct {
    const uint8_t *bits; uint32_t nbits;   /* framed TX bits */
    uint32_t fdt_n;                        /* expected FDT n (9) */
    uint32_t rx_wait_nfc;                  /* extra time after FDT(n) for SOF (0 = exact) */
    uint32_t rx_max_bits;                  /* framed RX bound; 0 = expect no answer */
} iso14a_pcd_tx_t;
typedef struct {
    uint8_t *bits; uint32_t max_bits;      /* in */
    uint32_t nbits; int32_t coll_bit;      /* out: framed bits, first collided framed index or -1 */
} iso14a_pcd_rx_t;
typedef rf_status_t (*iso14a_pcd_xfer_fn)(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx);
typedef struct { iso14a_pcd_xfer_fn xfer; void *ctx; } iso14a_pcd_t;
typedef struct { uint8_t uid[10]; uint8_t uid_len; uint8_t atqa[2]; uint8_t sak; } iso14a_card_t;

rf_status_t iso14a_pcd_request(iso14a_pcd_t *p, bool wupa, uint8_t atqa[2]);
rf_status_t iso14a_pcd_select(iso14a_pcd_t *p, iso14a_card_t *card); /* after ATQA */
rf_status_t iso14a_pcd_activate(iso14a_pcd_t *p, bool wupa, iso14a_card_t *card);
rf_status_t iso14a_pcd_hlta(iso14a_pcd_t *p);   /* RF_OK when silent */
rf_status_t iso14a_pcd_transceive(iso14a_pcd_t *p, const uint8_t *tx, size_t tx_len, bool tx_crc,
                                  uint8_t *rx, size_t rx_max, size_t *rx_len, bool rx_crc,
                                  uint8_t *nibble, uint32_t wait_nfc);
```

xfer returns RF_OK / RF_COLLISION (rx filled, coll_bit >= 0) / RF_NORESP /
RF_FRAMEERR / RF_OVERFLOW / RF_TIMEOUT / RF_FIELD_OFF. Anticollision:
SEL 93/95/97, NVB 20, on collision keep the known bits up to the collided
data bit, set it to 1, resend with NVB covering them (split frame), repeat
(<= 32 rounds per level); BCC check; SELECT (NVB 70 + CRC); SAK cascade bit →
next level; CT 0x88 stripped. transceive: 4-bit answers → `*nibble`,
`*rx_len = 0`; whole bytes → parity check (RF_PARITYERR), CRC check and
strip when rx_crc (RF_CRCERR).

Firmware binding (`iso14a_reader.c`): Miller-encode the framed bits;
`rx_delay = FDT(n, last framed bit) - tail - 128`, window =
`128 + rx_wait_nfc + (rx_max_bits + 4) * 128`; decoder as in M1 with
`end_cycle`; RX buffer 4096 words. `iso14a_reqa()` stays (wrapper).

## 8. Tag TX PIO (`rf_tx_manchester.pio`)

PIO1 SM1, ÷`RF_SYS_PER_FC` (25 | 10; 1 cycle = 1/fc), OUT shift right, autopull 32, TX FIFO
joined (8 deep). Each half-bit symbol takes **exactly 64 cycles**; a 1
symbol drives load-on in cycles [0,8) [16,24) [32,40) [48,56) of the symbol
(4 subcarrier periods, fs = fc/16, 50 %), a 0 symbol keeps load-off; the
pattern is phase-continuous across adjacent 1 symbols. FIFO empty → the SM
stalls with load off (end of frame). Load on = pin high (`set pins`); for
`RF_MODULATE_HIZ_OFF=1` the init helper patches the program copy so the
same timing toggles `pindirs` with the pin value 0. ≤ 12 instructions.
`RF_TX_MANCHESTER_LEAD_CYCLES` = cycles from SM enable to the first symbol
start (exact, from the simulator). Verified cycle-exactly in
`tests/host/test_pio_sim.py`.

## 9. Tag HAL and engine

Authoritative contracts are the headers; summary of what was built.

```c
/* src/hal/rf_tag.h (SRAM = __time_critical_func) */
bool     rf_tag_init(void);              /* flash, after rf_capture_init() */
void     rf_tag_rx_start(void);          /* SRAM: MOD -> PIO, pause SM + timebase back to back */
void     rf_tag_rx_stop(void);           /* SRAM */
bool     rf_tag_rx_pop(uint32_t *word);  /* SRAM, non-blocking */
bool     rf_tag_rx_overrun(void);        /* pause FIFO seen full since start */
uint16_t rf_tag_now16(void);             /* SRAM: timebase counter */
uint32_t rf_tag_rx_take_skipped(void);   /* SRAM: ticks of pause words drained (and
                                            dropped) inside rf_tag_tx_at; add to T */
bool     rf_tag_rx_pause_end(uint16_t *end16); /* SRAM: wait for the popped pause's
                                            qualified rise (rf_tag_pe.h), counter value
                                            after its first high sample; false = no
                                            measurement */
rf_status_t rf_tag_tx_at(uint16_t start16, const uint32_t *words, uint32_t nhalves);

/* src/engine/rf_tag_engine.h */
typedef struct { uint32_t frames, answered, rx_errors, late, overruns,
                 width_borrowed, width_nominal; } rf_tag_stats_t;
bool        rf_tag_engine_init(void);
rf_status_t rf_tag_engine_run(iso14a_picc_t *picc, uint32_t duration_us, rf_tag_stats_t *st);
/* pure always-inline, host-tested: */
void     rf_tag_pw_reset(rf_tag_pw_t *p);              /* pause-width tracker, per frame */
void     rf_tag_pw_pause(rf_tag_pw_t *p, uint32_t t, uint32_t merge_ticks);
void     rf_tag_pw_end(rf_tag_pw_t *p, uint32_t end_tick);
uint32_t rf_tag_pw_width(const rf_tag_pw_t *p, uint32_t last_pause_tick, uint32_t *kind);
bool     rf_tag14a_answer_tick(uint32_t last_pause_tick, uint32_t width_ticks, bool last_bit_one,
                               uint32_t fdt_n, bool fixed_n, uint32_t now_tick,
                               uint32_t lead_ticks, uint32_t *t_tx, uint32_t *n_out);
```

- `rf_tag_rx_pause_end()` / `rf_tag_pw_*`: pause-end measurement, §2.2.

- `rf_tag_rx_take_skipped()` is an extension to the original plan:
  `rf_tag_tx_at` keeps draining the pause FIFO while it waits/feeds (the
  joined RX FIFO is 8 deep + IRQs masked) and sums the intervals; the engine
  adds them to its running T ("never drop a word").
- **Late rule is on the enable instant** `e = t_tx - RF_TAG_TX_LEAD_TICKS`,
  not on the first symbol: `rf_tag_tx_at` returns RF_TIMEOUT (nothing sent)
  if `e` is behind the counter by more than 1 tick; `rf_tag14a_answer_tick`
  rejects a fixed_n start whose `e` is already past `now`, or >= 30000
  ticks ahead; a non-fixed_n answer takes the smallest n >= fdt_n with
  `e >= now + RF_TAG_TX_MIN_AHEAD_TICKS` (4 us).
- **TX end by time, not TXSTALL:** after the TX FIFO is empty the SM is
  disabled when the counter passed the end of the last half (`e + LEAD +
  nhalves * 320 + 4` ticks); the tail symbols of the last 32-bit word are
  not clocked out (that would block up to 31 half-bits and delay the
  listening restart). TXSTALL before the last word was queued = underrun:
  the frame is completed up to the stall, RF_TIMEOUT.
- `RF_TAG_TB_OFFSET` (= 0 ticks, counter vs pause-tick count at start) is
  an **estimate** from the start code path (+-1 tick = 14.75 ns, far inside
  the PICC FDT tolerance); confirm at T3. Timing constants live in the
  headers: `RF_TAG14A_PAUSE_NFC`, `RF_TAG_IDLE_RESET_MS`,
  `RF_TAG_MAX_PAUSES`, `RF_TAG_MAX_FRAME_US`, `RF_TAG_TX_MIN_AHEAD_TICKS`,
  `RF_TAG_TX_MAX_AHEAD_TICKS`, `RF_TAG_TX_GUARD_TICKS`, and the hardware
  timing constants shared with the host tests (SDK-free)
  `RF_TAG_TX_LEAD_TICKS`, `RF_TAG_PUSH_LATENCY_TICKS`,
  `RF_TAG_NOW_VALID_US`, plus the pause-end ones
  `RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC`, `RF_TAG_PAUSE_END_QUAL_TICKS`,
  `RF_TAG_PAUSE_END_SPIN_MAX`, `RF_TAG_PAUSE_END_CAL_TICKS`,
  `RF_TAG_PAUSE_W_MIN/MAX_TICKS`, `RF_TAG_PAUSE_BORROW_MARGIN_TICKS` in
  `src/engine/rf_tag_engine.h`; the probe loop `rf_tag_pe_probe()` in
  the SDK-free `src/hal/rf_tag_pe.h`; `RF_TAG_TIMEBASE_SLICE`,
  `RF_TAG_TB_OFFSET`, `RF_TAG_HALF_TICKS` in `src/hal/rf_tag.h` (tag.c
  `_Static_assert`s `RF_TAG_TX_LEAD_TICKS` against the generated PIO
  header and the QUAL requirements of §2.2); `RF_TAG14A_MERGE_NFC` in
  `tag_rx_decode.h`.

`rf_tag_engine_run`: `rf_field_off()` first, listens for
duration_us (IRQs on while idle); per frame (IRQs masked): collect pause
ticks until 288/fc silence, measuring each pause's end
(`rf_tag_rx_pause_end`, `rf_tag_pw_*`), decode, PICC, if an answer:
Manchester-encode into a static SRAM buffer, `rf_tag_pw_width` (fallbacks
counted in `width_borrowed` / `width_nominal`), `rf_tag14a_answer_tick`,
`rf_tag_tx_at`; pauses
inside the answer and the guard window are ignored but summed. PICC reset
and session restart after `RF_TAG_IDLE_RESET_MS` (300 ms) without a frame
(no field detect yet; provisional). Stats are zeroed per call; `late`
counts missed fixed_n answers, unschedulable answers and `rf_tag_tx_at`
timeouts.

## 10. Demo, build

- `demo14a_reader_once()`: activate (WUPA), print ATQA/UID/SAK; NTAG (SAK
  00, ATQA 44 00) → GET_VERSION + READ 0; HLTA. These transceives pass
  `wait_nfc = 1280` (10 bit times) after FDT(9): ISO allows any n >= 9 and
  the NTAG answer comes from flash code (not fixed_n); anticollision/SELECT
  use 0. Replaces the M1 REQA call
  in the main loop (after the 500 ms carrier phase).
- `demo14a_tag_run(ms)`: NTAG215 with UID 04 + 6 bytes of the flash
  unique id (UID3 0x88 -> 0x89); one session per call (main uses 10 s),
  stats printed only after a session and only if they changed. Residual
  deafness: session stop/restart (us) + ~1.5 ms UART line on change. CMake option `RF2040_DEMO_TAG` (OFF = reader).
- CMake: `RF_FIRMWARE=1`, new sources, `rf_tx_manchester.pio`.
  `build.sh` honours `RF2040_BUILD_DIR` (parallel builds).

## 11. Verification without hardware

All in `tests/host/run.sh` (host gcc, `-Wall -Wextra -Werror`, all PASS):

- unit tests per pure module (`tests/host/test_*.c`): `iso14a` (codec),
  `tag_rx_decode` (Miller decode: exhaustive short frames, jitter/drift,
  off-lattice, fuzz vs reference, time-base wrap), `iso14a_picc` (state
  machine, anticollision, split frames), `ntag21x` (all commands, NAKs,
  password, lock/CC OR semantics), `iso14a_pcd` (logical air with its own
  framer/PICC model, scripted error paths), `rx_decode` (incl. the
  skewed-second-PICC collision rule), `host_select`;
- `test_answer_tick.c`: `rf_tag14a_answer_tick` against an int64
  reference (fixed_n/late rule on the enable instant, n search, 2^32 wrap)
  for several pause widths (the width shifts the answer 1:1), and the
  pause-width tracker `rf_tag_pw_*` (merge rule = decoder's, plausibility
  window edges and semantics (15/fc and next-pause ends rejected), split
  pauses at every re-report gap: an end at or before a re-report is void
  even when plausible, an end after it is kept, double re-reports, the
  2^32 wrap; borrowed / nominal fallbacks);
- PIO: cycle simulation of the capture and TX programs
  (`test_pio_sim.py`), encoding cross-checks (`pio_check`,
  `pio_prog_check`), and `test_tx_rearm.py` (`rf_tag_tx_at`'s cut-frame +
  re-arm protocol on the PIO simulator);
- **firmware-binding tests** (`fwtest_*.c`, explicit lines in run.sh): they
  compile REAL SDK-dependent firmware files against the SDK mocks in
  `tests/host/mock/` (`pico.h`, `pico/stdlib.h`, `hardware/sync.h` with an
  IRQ-nesting model, `hardware/structs/timer.h`):
  - `fwtest_tag_engine.c`: `src/engine/tag_engine.c` (with the real
    decoder / PICC / NTAG modules) against a cycle-level tag-HAL mock: pause
    FIFO with push latency and overrun, 5-ticks-per-1/fc 16-bit time base (cost model in clk_sys per ratio), timed TX with
    the late rule and pause draining, self-reception, **tag-RX pin model**
    (each pause's low interval plus high spikes, reported or not; the PIO
    start lag quantised up to its 2-tick grid; the firmware's own probe
    loop `rf_tag_pe_probe()` from `rf_tag_pe.h` run cycle by cycle against
    mock pin / counter / IO_BANK0 edge-latch accessors with per-access
    costs from the disassembly: busy / late / timeout / spike rejections).
    Every answer is checked against the true END of the PCD's last pause
    + FDT (measured: 6..13 clk_sys late, never early; a frame whose dip
    ended before the probe noticed it may be later, never earlier), or the
    borrowed / nominal fallback, and the engine's `width_borrowed` /
    `width_nominal` counts; scenarios: clean, jitter + splits + self-rx,
    idle reset, overrun, late injection, noise, duration bound, long
    traffic, 30 random runs, pause widths 28..41/fc (clean, jitter +
    splits, every pause split), CPU late on the last pause (also split),
    probe timeout, CPU late into the next pause, no measurement at all,
    and the spike set: 14 the verifier's late-spike repro (a spike 21/fc
    before the end, re-report's probe late) and variants, 15 narrow 7..10
    clk_sys unreported spikes in every pause, 15b spikes narrower than a
    poll (2..6 clk_sys), 16 repeated spikes (narrow and re-reported), 17 a
    sweep of one spike in every pause at every position (t1 28/32/40.5/fc
    × spike 20/200/725 clk_sys × start every 22 clk_sys; 183 runs), 18
    last pause too short (5/12/18/19/fc: W_MIN(_MEAS) decisive), 19 second-to-last
    probe into the last pause (W_MAX decisive), 20/20b borrowed widths on
    sub-tick phases, including ends on a different sub-tick phase than
    starts (borrow margin decisive: the worst case needs >= 2 ticks).
    Mutation check (each run in a scratch copy, failures of fwtest /
    test_answer_tick / test_air14a): BORROW_MARGIN 3→0: 75 / 0 / 8; 3→1:
    2 / 0 / 0; 3→2: 0 / 0 / 0 (sufficient by the derivation); W_MAX→4800/fc:
    16 / 2 / 185; W_MIN→1 tick: 32 / 1 / 0; probe without qualification:
    761 / 0 / 0; tracker without the re-report rule: 0 / 134 / 39 (with the
    qualified probe a stale end cannot be plausible, so only the unit and
    air tests, which feed the tracker directly, can see it); both reverted
    (the old code): 785 / 134 / 39;
    every `rf_tag_engine_run` rc is checked;
  - `fwtest_reader_binding.c`: `src/proto/iso14a_reader.c` against a mock
    `rf_engine_reader_xfer` (capture delay/length grid, status mapping);
- **virtual air** (`tests/host/test_air14a.c`): `iso14a_pcd` over an xfer
  that Miller-encodes -> pause timestamps (jitter/glitches/splits) and
  pause ends (measured like the firmware: latency window, the qualified
  probe's split behaviour, a stale spike end as a robustness outcome,
  failing probes) -> `rf_tag14a_decode` + the shared
  `rf_tag_pw_*` + `rf_tag14a_answer_tick` -> one to eight `iso14a_picc`
  (+ NTAG) -> Manchester -> subcarrier edges (OR of all tags: collisions)
  -> `rf_rx14a_decode` -> PCD. Covers 4/7/10-byte UID activation,
  multi-tag collision resolution, NTAG read/write/fast-read, multi-PICC
  skew (`test_timing`), pause-jitter stress, and the **pause-width test**
  (`test_pause_width`): for every t1 = 28..41/fc and 40.5 it asserts the
  FDT error of every answer within the derived quantisation bound
  (0.08, 0.6]/fc (so |error| <= 1/fc and never early; + drift with
  +-300 ppm), then with 40 % failing probes that borrowed widths stay in
  [0, 1.8]/fc, with late splits (spike near the pause end, plausible
  stale ends offered to the tracker, `split_late`) that every answer stays
  measured-exact or borrowed-late, and with all probes failing that the
  nominal fallback is used and counted (error 32 - t1);
- firmware builds (both variants, `-Wall -Wextra`, 0 warnings,
  `check_boot2` OK); ELF check: tag path symbols in SRAM, no `bl`/`blx`
  into flash and no `__aeabi_*div` from the SRAM functions between frame
  end and TX enable (and none in `rf_engine_reader_xfer`).
- **Not covered (needs hardware):** actual pause widths/rise times and the
  tag-RX comparator's rise vs fall delay (`RF_TAG_PAUSE_END_CAL_TICKS`),
  the pause-end probe latency (`RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC`), TX
  subcarrier on the antenna, `RF_TAG_TB_OFFSET`, `RF_TAG_TX_LEAD_TICKS`,
  real readers and phones (T2.1/T2.2/T3.1), field-on detect.
