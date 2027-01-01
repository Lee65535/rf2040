# rf2040 M2c design — ISO/IEC 14443 Type B, 106 kbps (reader + tag)

Scope: ISO 14443-2/-3 Type B at
106 kbps (FR-14B-1, BEH-14B §7):

- **Reader:** REQB/WUPB with 1..16 slots plus Slot-MARKERs, ATQB parse,
  ATTRIB, HLTB, and raw CRC_B frame exchange after ATTRIB.
- **Tag:** emulation of a 14B PICC (state machine IDLE / READY-REQUESTED /
  READY-DECLARED / ACTIVE / HALT) with a card image, plus the CHINA_II
  personality (tag type 0x0020, published behaviour only).

**Not in this slice:**
- ISO 14443-4 / ISO-DEP (I/R/S blocks, chaining, WTX). After ATTRIB both sides exchange **raw** frames
  through a personality hook.
- 212–848 kbps (D5 / TBD-B4). The reader parses Bit_Rate, but always sends
  Param2 rate bits 00.
- The demos select a personality at build time. See [App file loading](m3-design.md) for runtime selection.
- SOF/EOF suppression (ATTRIB Param1 b3/b4). The PICC always sends SOF and
  EOF and keeps default TR0/TR1, which conforms.

**Gates.** Bench gates are listed in §14. Everything else is verified on the
host, at both clock ratios:
- a virtual-air test (`tests/host/air14b.[ch]`) that runs the reader stack
  against the PICC stack through the real encoders and decoders;
- PIO cycle simulation of the new program;
- an m0sim run of the real tag ELF at both ratios and on both boards (S5).

**Both clock ratios (clk-ratio-design.md).** Every time constant is in 1/fc
("nfc") or tag ticks (5 per 1/fc), and is converted with `rf_ratio.h`
macros. Nothing assumes 25. **Both boards.** Pins come only from `rf_board`.

## 0. Provenance (D9)

There is no donor: FeLeeCa has no Type B code. Everything is written fresh
from ISO/IEC 14443-2/-3 (as recalled; the open points are marked
**[std-check]** in §2).

- Do not copy from Proxmark3, Flipper, libnfc or MFOC (GPL), or from any
  `lib/rfal` (ST SLA0051).
- CHINA_II frames are the commonly published behaviour of the Chinese
  2nd-generation ID card: ATQB, the ATTRIB answer, and the `00 36 00 00 08`
  UID command. They are facts, not code, and are **unverified** (§14).

**Wire format and timing**
- **CRC_B byte order.** On the air the CRC_B goes **low byte first**: WUPB
  `05 00 08` is followed by `39 73`. The "high byte first" note in §7.1
  describes the reference API's return value, not the wire order.
- **FWI 9.** It is FWT = 4096·2⁹/fc = 154.7 ms. "≈ 4.8 ms" is FWI 4. The
  §7.2 "else (256/fs)·2^FWI" is FWT, not TR0.
- **EGT.** The PCD EGT is 0–57 µs (≤ 6 etu). The PICC EGT is 0–2 etu
  (≤ 19 µs). The reference API's "egt ≤ 20 etu" lies outside ISO, so the
  rf2040 reader clamps to 6 etu.

## 1. Module map and resources

| Path | Role | Kind | Slice |
|---|---|---|---|
| `src/iso14b/iso14b_codec.[ch]` | PHY constants; reader TX encoder (actions); env-word accumulator; reader RX BPSK decoder; streaming tag RX NRZ decoder; tag TX chip encoder | pure; tag-path functions RF_RAMFUNC | S1 |
| `tests/host/synth14b.[ch]` | air synthesiser: reader NRZ ASK → tag env words (ticks), PICC BPSK → reader env words (clk) | pure, test | S1 |
| `src/iso14b/iso14b_frame.[ch]` | protocol constants, CRC_B, FWT/FSCI helpers | pure, RF_RAMFUNC-safe | S2 |
| `src/iso14b/iso14b_cmd.[ch]` | builders/parsers: REQB/WUPB, Slot-MARKER, ATQB, ATTRIB (+answer), HLTB, AFI match | pure | S2 |
| `src/iso14b/iso14b_picc.[ch]` | PICC state machine, card image, prepare/commit | pure; prepare/commit RF_RAMFUNC | S2 |
| `src/iso14b/iso14b_china2.[ch]` | CHINA_II personality (card image + raw handler) | pure | S2 |
| `src/iso14b/iso14b_pcd.[ch]` | reader transactions over an injected transport | pure | S2 |
| `src/pio/rf_tx_chip.pio` | tag TX chip serializer `out pins, 1 [7]` (1 instruction) | PIO1 SM2 (shared, §7) | S3 |
| `src/hal/tag.c`, `rf_tag.h` | + chip TX on SM2, + tag env RX on PIO0 SM2 | SRAM | S3 |
| `src/hal/capture.c`, `rf_capture.h` | + `rf_capture_env_offset()` accessor | flash | S3 |
| `src/hal/rf_thresh.[ch]` | + 14B tag probe | flash | S3 |
| `src/engine/rf_ratio.h` | + `RF_TX_CHIP_CLKDIV`, `RF_TAG_ENV_CLKDIV` | — | S3 |
| `src/iso14b/iso14b_reader_rf.[ch]` | reader binding: `iso14b_pcd_xfer_fn` over the engine | flash (+engine SRAM) | S4 |
| `src/engine/iso14b_tag_engine.[ch]` | tag loop: env RX → decoder → PICC → TR0-timed chip TX | SRAM | S4 |
| `src/app/demo_14b.[ch]`, `main.c`, CMake, `build.sh` | demos and build variants | flash | S4 |
| `tests/host/air14b.[ch]` | virtual air: iso14b_pcd ↔ iso14b_picc through the real codecs | pure, test | S4 |
| `tools/m0sim/*` | 14B tag variant | tool | S5 |

Type B uses the PIO0 SM2 envelope meter for tag RX and the shared PIO1 SM2 transmitter for BPSK chips. The 1.0.0 App always selects low bias for Type B reader RX. See [PIO allocation](m3-design.md).

## 2. Timing

### 2.1 Units

| Quantity | 1/fc | tag ticks | clk @25 | clk @10 | µs |
|---|---|---|---|---|---|
| etu | 128 | 640 | 3200 | 1280 | 9.44 |
| reader TX unit (¼ etu) | 32 | 160 | 800 | 320 | 2.36 |
| 1/fs (subcarrier period) | 16 | 80 | 400 | 160 | 1.18 |
| chip (½ subcarrier period) | 8 | 40 | 200 | 80 | 0.59 |
| TR0 min (64/fs) | 1024 | 5120 | 25600 | 10240 | 75.5 |
| TR0 max for ATQB (256/fs) | 4096 | 20480 | 102400 | 40960 | 302 |
| TR1 (80..200/fs) | 1280..3200 | | | | 94..236 |
| FWT_ATQB **[std-check]** | 7680 | | | | 566 |
| TR2 min, PICC EOF → PCD SOF **[std-check]** | 1792 | 8960 | | | 132 |
| FWT(FWI) | 4096·2^FWI | | | | FWI 4: 4.83 ms; 7: 38.7; 8: 77.3; 9: 154.7 |

### 2.2 Frame shapes

| Frame | SOF | Character | EGT | EOF |
|---|---|---|---|---|
| PCD → PICC: NRZ-L, 10 % ASK, logic 0 = modulated | 10–11 etu of 0, then 2–3 etu of 1 | start bit 0, 8 data bits LSB first, stop bit 1 | 0–6 etu | 10–11 etu of 0 |
| PICC → PCD: BPSK on fs | 10–11 etu of 0, then 2–3 etu of 1 | same | 0–2 etu | 10–11 etu of 0, then subcarrier off |

- PICC answers are preceded by TR0 (no subcarrier), then TR1 (unmodulated
  subcarrier = logic-1 phase reference).
- A phase reversal marks every change of logic level.

### 2.3 rf2040 defaults (all `#ifndef`, one header each)

| Constant | Value | Header |
|---|---|---|
| `ISO14B_PCD_SOF_LOW_Q` | 42 (10.5 etu; Q = ¼ etu) | `iso14b_codec.h` |
| `ISO14B_PCD_SOF_HIGH_Q` | 10 (2.5 etu) | `iso14b_codec.h` |
| `ISO14B_PCD_EOF_Q` | 42 (10.5 etu) | `iso14b_codec.h` |
| `ISO14B_PCD_EGT_Q` | 0 (range 0..24) | `iso14b_codec.h` |
| `ISO14B_PICC_TR0_NFC` | 1152 (72/fs), from the PCD EOF rise to the first chip | `iso14b_codec.h` |
| `ISO14B_PICC_TR1_CHIPS` | 192 (96/fs) | `iso14b_codec.h` |
| `ISO14B_PICC_SOF0_CHIPS` | 168 (10.5 etu) | `iso14b_codec.h` |
| `ISO14B_PICC_SOF1_CHIPS` | 40 (2.5 etu) | `iso14b_codec.h` |
| `ISO14B_PICC_EGT_CHIPS` | 0 | `iso14b_codec.h` |
| `ISO14B_PICC_EOF_CHIPS` | 168 | `iso14b_codec.h` |
| `ISO14B_PICC_TAIL_CHIPS` | 2 (load off) | `iso14b_codec.h` |

Every chip count must be even, i.e. whole fs periods (static asserts).

- Reader receive buffer: `ISO14B_RD_RX_WORDS` 8192 (32 KB). Declared FSD
  32 (FSDI 2) in ATTRIB.
- PICC (tag) frame limits: `ISO14B_PICC_RX_MAX` 64 bytes (it advertises
  FSCI 5) and `ISO14B_PICC_TX_MAX` 64 bytes.
- Reader wait cap: `ISO14B_RD_WAIT_CAP_NFC` 135600 (10 ms). The engine's 50 ms
  IRQ-masked bound (`RF_ENGINE_MAX_XFER_NFC`) is a hard limit.

### 2.4 Response timing rules

**PICC.**
- `t_tx` (first TR1 chip) = `t_eof_rise + ISO14B_PICC_TR0_NFC·5` ticks.
  `t_eof_rise` is the env START of the PCD EOF end, accurate to a few ticks.
  Detection is never early (the threshold sits near the top), so TR0 ≥
  1024/fc holds with a 128/fc margin.
- If the answer cannot be ready by then, `t_tx = now + RF_TAG_TX_MIN_AHEAD`,
  subject to a deadline:
  - ATQB: `t_tx ≤ t_eof_rise + (4096 − 64)/fc·5`, else drop (`late`). The
    ATQB chips are precomputed (§11), so this should not happen; m0sim
    proves it.
  - Other answers: `t_tx ≤ t_eof_rise + FWT(card FWI)`, else drop.

**PCD.**
- `rx_delay = TR0min − 32 − 128 = 864/fc`, relative to the end of the 32/fc
  terminator, as in FeliCa.
- `rx_window`:
  - after REQB/WUPB/Slot-MARKER: `FWT_ATQB + frame_nfc(ATQB 15 B)`;
  - otherwise: `min(FWT(fwi), ISO14B_RD_WAIT_CAP_NFC) + frame_nfc(rx_max)`.
  - Here `frame_nfc(n) = (14 + 12·n + 11)·128` (SOF max, EGT 2, EOF max).
  - The window is clamped so that TX + delay + window ≤ `RF_ENGINE_MAX_XFER_NFC`.
- A card that answers later than the cap reads as `RF_NORESP` (§14).

## 3. `iso14b_frame.h` (S2, pure)

```c
#define ISO14B_ETU_NFC        128u
#define ISO14B_FS_NFC          16u
#define ISO14B_TR0_MIN_NFC   1024u
#define ISO14B_TR0_ATQB_MAX_NFC 4096u
#define ISO14B_TR1_MIN_NFC   1280u
#define ISO14B_TR1_MAX_NFC   3200u
#define ISO14B_FWT_ATQB_NFC  7680u
#define ISO14B_FRAME_MAX      256u   /* bytes incl. CRC (FSC/FSD 256) */
#define ISO14B_PICC_RX_MAX     64u   /* tag: advertised FSCI 5, incl. CRC */
#define ISO14B_PICC_TX_MAX     64u   /* tag: longest answer, no CRC */
uint16_t iso14b_crc(const uint8_t *d, size_t n);          /* CRC-16/X-25: refl. 0x8408, init 0xFFFF, xorout 0xFFFF */
void     iso14b_crc_append(uint8_t *d, size_t n);         /* d[n] = low, d[n+1] = high */
bool     iso14b_crc_ok(const uint8_t *d, size_t n);       /* n >= 3; trailing 2 bytes are the CRC */
uint32_t iso14b_fwt_nfc(uint8_t fwi);                     /* 4096 << fwi, fwi 0..14; 15 -> FWI 4 (ISO default) */
uint16_t iso14b_fsc_bytes(uint8_t fsci);                  /* 16,24,32,40,48,64,96,128,256; > 8 -> 256 */
```

**Known-answer vectors** (low byte first on the wire): `123456789` → 0x906E;

| Data | CRC on the wire |
|---|---|
| `05 00 00` (REQB) | `71 FF` |
| `05 00 08` (WUPB) | `39 73` |
| `05 00 04` | `55 B9` |
| `05 00 0C` | `1D 35` |
| `15` (Slot-MARKER, slot 2) | `54 B7` |
| `F5` (Slot-MARKER, slot 16) | `5A 50` |
| `50 12 34 56 78` (HLTB) | `E5 DD` |
| `00` | `78 F0` |
| `08` | `30 7C` |
| `00 36 00 00 08` | `57 44` |
| `50 12345678 00000000 00 81 81` (ATQB) | `C2 2E` |
| `1D 12345678 00 08 01 00` (ATTRIB) | `D8 62` |

S2 recomputes each vector with an independent bitwise model in the test and
asserts it. Where the table disagrees with that model, the model wins, and
the disagreement is reported in §15.

## 4. Reader TX (10 % ASK NRZ-L)

`iso14b_codec.h`:
```c
typedef struct { uint8_t sof_low_q, sof_high_q, egt_q, eof_q; } iso14b_pcd_tx_t;  /* 0 fields -> defaults */
#define ISO14B_WIRE_MAX 256u   /* codec-local frame bound (S1; == ISO14B_FRAME_MAX, asserted in S4) */
#define ISO14B_PCD_ACTIONS_MAX (10u * ISO14B_WIRE_MAX + 4u)
size_t iso14b_pcd_encode(const uint8_t *wire, size_t n, const iso14b_pcd_tx_t *cfg,
                         rf_action_t *out, size_t max);
```
- `wire` is the frame including CRC_B, n ≥ 1.
- Output: run-length merged actions in units of `unit_nfc = 32`, so
  `ISO14B_PCD_TX_UNIT_NFC == RF_ENGINE_RX_UNIT_NFC` (static assert).
  - level 1 = full carrier; level 0 = ASK-low (`RF_TX_MOD_ASK`).
  - Sequence: SOF low, SOF high, per character [start 0, 8 bits LSB first,
    stop 1, EGT 1s], EOF low, then a **1-unit level-1 terminator** (the
    engine requires the last level to be 1).
- Ranges: SOF low 40..44 Q, SOF high 8..12 Q, EGT 0..24 Q, EOF 40..44 Q.
  Out of range, too small `max`, n = 0 or n > `ISO14B_WIRE_MAX` → 0.
- The engine and carrier are unchanged. The ASK depth is the FeliCa CC pair
  (25·fc A=9/B=16 ≈ 9.9 %; 10·fc A=3/B=6 ≈ 12.1 %), inside the Type B 8–14 %
  range in the ideal model; bench gate §14.1. No per-mode depth in this
  slice.

## 5. Reader RX (BPSK, env meter)

### 5.1 Capture

- Existing `rf_capture_env_start` path: PIO0 SM1, ÷1, second DMA channel,
  gap `RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC)`.
- `ISO14B_ENV_GAP_NFC` = 4 (`#ifndef`): G_eff 100 clk at 25·fc (g 22), 40
  clk at 10·fc (g 7).
- Words: about 2 per subcarrier period, so about 16 per etu. An ATQB is
  ≤ 3.5 k words; 8192 words guarantees a 38-byte answer.

### 5.2 Env-word accumulator (shared by reader and tag; `iso14b_codec.h`)

```c
typedef struct { uint32_t t; uint32_t sum; uint8_t start; } iso14b_env_ev_t;  /* t in SM cycles */
typedef struct {
    uint32_t sum;            /* prefix sum (SM cycles), modulo 2^32 */
    uint32_t count_cycles, off_start, off_end;  /* RF_RX_ENV_* (4, 0, 9) */
} iso14b_env_acc_t;
void iso14b_env_acc_init(iso14b_env_acc_t *a, uint32_t count_cycles, uint32_t off_start, uint32_t off_end);
void iso14b_env_acc_step(iso14b_env_acc_t *a, uint32_t word, iso14b_env_ev_t *ev);  /* RF_RAMFUNC */
```

- Event times follow `rf_rx_env.pio`'s prefix-sum identities:
  - START at `T_S = sum_after − 3`;
  - END at `T_E = sum_after − 1`, with the run's last high sample at
    `T_E − G_eff`, within ±3;
  - the enable is `R = −1`.
- The kind comes from bit 31.
- A host test cross-checks it against `felica_env_events` on the same
  words. FeliCa code is not changed.

### 5.3 Decoder

```c
typedef struct {
    uint32_t cycles_per_fc;  /* RF_SYS_PER_FC; 0 -> default */
    uint32_t gap_cyc;        /* G_eff used for the capture */
    uint32_t lock_periods;   /* ISO14B_RX_LOCK_PERIODS (32); 0 -> default */
    uint32_t egt_max_etu;    /* PICC EGT accepted, default 3 */
} iso14b_rx_cfg_t;
typedef struct {
    uint32_t lock_cyc;   /* first START of the locked TR1 run */
    uint32_t sof_cyc;    /* TR1 -> SOF phase flip (estimated boundary) */
    uint32_t eof_cyc;    /* end of the EOF (last START of the 0 phase + 12/fc) */
    uint32_t sep_cyc;    /* learned A/B class separation (nominal 8/fc) */
    uint8_t  inverted;   /* informative: SOF class relative to the START parity */
} iso14b_rx_info_t;
rf_status_t iso14b_rx_decode(const iso14b_env_ev_t *ev, uint32_t n, const iso14b_rx_cfg_t *c,
                             uint8_t *wire, uint32_t max, uint32_t *len, iso14b_rx_info_t *info);
```

The algorithm (P = 16/fc, all in clk):

1. **Merge dropouts.** Drop a START less than 2/fc after the previous END,
   together with that END.
2. **Lock.** Find `lock_periods` consecutive START→START intervals in
   P ± 4/fc. φ_A = the circular mean of their residues mod P. TR1 is logic 1.
   No lock → `RF_NORESP`.
3. **Classify.** Each START gets d = wrap_P(t − φ_A): |d| < P/4 → class A
   (1), else B (0).
   - φ_B is learned from the SOF zeros and the boundary moved to the A/B
     midpoint, which absorbs tag duty skew.
   - Both centres are tracked with gain ¼ per etu.
4. **Flips.** A flip is a class change between consecutive kept STARTs. Its
   boundary time is `t_last_old + 12/fc`.
5. **SOF.** The first flip after lock starts it. The 0 part must last
   9.5..11.5 etu, then the 1 part 1.5..3.5 etu. The flip that ends the 1
   part is start bit 0. Otherwise `RF_FRAMEERR`.
6. **Characters.** Re-sync on each start-bit flip t_s.
   - Bit i is the majority class of STARTs in [t_s + 128i + 16,
     t_s + 128(i+1) − 16)/fc. A tie or empty set → `RF_FRAMEERR`.
   - The start bit must be 0. Stop = 1 → byte.
   - The next start-bit flip must come within `egt_max_etu` + ½ etu,
     else `RF_FRAMEERR`.
7. **EOF.** Stop bit = 0 with ≥ 9.5 etu of 0, followed by the subcarrier
   stopping (no periodic STARTs) or the window end → done. Zero bytes →
   `RF_FRAMEERR`.
8. **Overflow.** More than `max` bytes → `RF_OVERFLOW`.

- CRC is **not** checked here (the protocol layer does it).
- Status precedence (binding): engine status, then `RF_NORESP`, then
  `RF_OVERFLOW` (capture), then the decode status.

## 6. Tag RX (reader 10 % ASK, NRZ)

### 6.1 Meter: `rf_rx_env` on PIO0 SM2 (S3)

- JMP pin = `rf_board.tag_rx`. ÷`RF_TAG_ENV_CLKDIV` = `RF_SYS_PER_TAG_TICK`
  (5 | 2), so **counts are tag ticks at both ratios**.
- `ISO14B_TAG_ENV_GAP_TICKS` = 80 (16/fc): g = 17, G_eff = 80. Lows under
  71 ticks never end a run.
- **START** = reader rise (end of a low), 0..3 ticks late. **END** = the
  fall + G_eff.

### 6.2 HAL (`rf_tag.h`, S3)

```c
bool rf_tag_env_rx_init(void);                 /* flash: claim PIO0 SM2, configure (no pad change), not started */
uint16_t __time_critical_func(rf_tag_env_rx_start)(uint32_t gap_ticks);
    /* IRQ-masked inside: re-arm (X0, OSR=g, FIFO flush), enable with CLKDIV_RESTART;
       returns e16 = rf_tag_now16() value of SM tick 0 (+RF_TAG_ENV_TB_OFFSET, |err| <= 4 ticks) */
void     __time_critical_func(rf_tag_env_rx_stop)(void);
bool     __time_critical_func(rf_tag_env_rx_pop)(uint32_t *word);
bool     __time_critical_func(rf_tag_env_rx_overrun)(void);   /* PIO0 FDEBUG RXSTALL(SM2); cleared by start */
```

- The pause meter (PIO1 SM0) is **not** started in 14B mode.
- `rf_tag_init` is still called, for pins, the time base and the TX SM
  re-arm.
- `RF_TAG_ENV_TB_OFFSET` is derived per ratio as `RF_TAG_TB_OFFSET` was. It
  is a documented constant; m0sim measures it.

### 6.3 Streaming decoder (`iso14b_codec.h`, RF_RAMFUNC, S1)

```c
typedef struct {
    uint32_t gap_ticks;      /* G_eff (80) */
    uint32_t egt_max_etu;    /* PCD EGT accepted, default 7 */
    uint32_t spike_ticks;    /* default 160 (1/4 etu): highs/lows shorter are merged */
} iso14b_tag_dec_cfg_t;
typedef enum { ISO14B_DEC_MORE = 0, ISO14B_DEC_EOF, ISO14B_DEC_DONE, ISO14B_DEC_ERR } iso14b_dec_res_t;
/* iso14b_tag_dec_t: plain struct defined by S1 in iso14b_codec.h (no heap) */
void iso14b_tag_dec_start(iso14b_tag_dec_t *d, const iso14b_tag_dec_cfg_t *c, uint8_t *buf, uint32_t max);
iso14b_dec_res_t iso14b_tag_dec_edge(iso14b_tag_dec_t *d, uint32_t t, bool rise);  /* t in ticks; a fall: t = T_END - G_eff */
iso14b_dec_res_t iso14b_tag_dec_idle(iso14b_tag_dec_t *d, uint32_t now);         /* no edge up to `now` */
rf_status_t iso14b_tag_dec_result(const iso14b_tag_dec_t *d, uint32_t *len, uint32_t *t_eof_rise);
```

**States:**
- **HUNT.** A fall at t0 followed by a rise at t1 with t1 − t0 in
  [9.5, 11.5] etu → SOF_HI. A rise with no prior fall is ignored.
- **SOF_HI.** The next fall at t2 with t2 − t1 in [1.5, 3.5] etu = start
  bit of char 0. Otherwise → HUNT.
- **CHAR.** Anchor t_s = start-bit fall. Bit i is the level at
  t_s + (i + ½)·640 ticks, i = 0..9. Bit 0 = 0 and bit 9 = 1, else ERR.
- **GAP.** The next fall comes within `egt_max_etu` (+½) of the stop bit's
  end, else ERR. That fall is either a start bit or the EOF.
- **EOF.**
  - Recognised when a fall at a character-start position (≥ 1 complete
    char) stays low ≥ 9.5 etu: `_idle`/`_edge` return `ISO14B_DEC_EOF`, and
    the bytes are final.
  - The following rise returns `ISO14B_DEC_DONE` with `t_eof_rise`.
  - No rise by 12 etu → ERR.
  - EOF recognised but the low is < 10 etu by the time of the rise: still
    DONE (tolerance).
- **Spikes.** A high shorter than `spike_ticks` inside a low (a START/END
  pair) is merged, keeping the earlier fall. A low shorter than
  `spike_ticks` is ignored.
- `max` exceeded → ERR, `RF_OVERFLOW`.
- Every step is O(1). Budget: ≤ 150 clk at 10·fc per call (m0sim S5).

## 7. Tag TX (BPSK chips)

### 7.1 Encoder (`iso14b_codec.h`, RF_RAMFUNC, S1)

```c
typedef struct { uint16_t tr1, sof0, sof1, egt, eof, tail; } iso14b_picc_tx_t;  /* chips; 0 -> defaults (§2.3), tail >= 2 */
uint32_t iso14b_picc_chips(const uint8_t *wire, size_t n, const iso14b_picc_tx_t *cfg,
                           uint32_t *words, uint32_t max_words);   /* returns nchips, 0 on error */
#define ISO14B_PICC_WORDS_MAX(n) (...)                               /* worst case for n bytes */
```

- Chip k (global index from the first TR1 chip) is level `((k & 1) == 0) ^
  (bit == 0)`: 1 = load on. Logic 1 starts each fs period with load on;
  logic 0 is the inverse. Segment lengths are even, so the phase is
  continuous within a logic level, and a reversal happens exactly at every
  level change.
- The chips are packed LSB first (bit 0 of word 0 = first chip). The tail
  chips and unused bits of the last word are 0.
- `nchips` = tr1 + sof0 + sof1 + n·(160 + egt) + eof + tail.

### 7.2 PIO and HAL (S3)

`src/pio/rf_tx_chip.pio`:
```
.program rf_tx_chip
.wrap_target
    out pins, 1 [7]        ; one chip = 8 SM cycles = 8/fc
.wrap
```
- ÷`RF_TX_CHIP_CLKDIV` = `RF_SYS_PER_FC` (integer at both ratios).
- `RF_TX_CHIP_CYCLES 8`, `RF_TX_CHIP_LEAD_CYCLES 0`.
- HIZ patch as in `rf_tx_felica_add` (OUT PINS → PINDIRS).

```c
#define RF_TAG_CHIP_TICKS (8u * RF_TAG_TICKS_PER_FC)   /* 40 */
bool rf_tag_chip_init(void);    /* flash: load rf_tx_chip into PIO1, claim SM2 (false if claimed), configure like FeliCa */
rf_status_t __time_critical_func(rf_tag_tx_chip_at)(uint16_t start16, const uint32_t *words, uint32_t nchips);
```
- `rf_tag_tx_chip_at` is a copy of `rf_tag_tx_felica_at` with 40-tick
  chips: preload, late check (> 1 tick late → `RF_TIMEOUT`), far wait, tight
  poll, enable, CPU feed, time-based completion
  (`end_el = nchips·40 + 4`), re-arm (`set pins, 0`, empty OSR).
  - `limit_us = ahead/64 + nchips + 100`.
  - It drains nothing (the pause SM is not running in 14B mode). The env RX
    is **restarted by the engine after every TX** (§11).
  - `rf_tag_tx_felica_at` and `rf_tag_tx_at` stay byte-identical: the
    existing m0sim proofs must not change.
- `RF_TX_CHIP_CLKDIV` and `RF_TAG_ENV_CLKDIV` go in `rf_ratio.h`, with
  static asserts (chip = 40 ticks; env tick = tag tick).

## 8. Threshold calibration

- **Reader:** `rf_thresh_cal_reader_tap()` as in FeliCa (carrier on, no
  modulation, `FELICA_RD_TH_PCT` 3).
- **Tag:** a new `rf_thresh_cal_tag_env_14b()`.
  - "Signal" = high in ≥ 1/32 of the samples: a 14B reader frame can leave
    the pin low most of a 300 µs window.
  - Same search, `ISO14B_TAG_TH_PCT` 6, same no-field fallback.
  - `rf_thresh_cal_tag_env()` is unchanged.

## 9. Protocol layer (S2, pure)

### 9.1 `iso14b_cmd.h`

```c
typedef struct {
    uint8_t pupi[4], app[4], proto[4]; uint8_t proto_len;  /* 3 or 4 (extended) */
    /* parsed */
    uint8_t bitrate, fsci, proto_type, fwi, adc, fo, sfgi;
} iso14b_atqb_t;
size_t iso14b_build_reqb(uint8_t *out, uint8_t afi, uint8_t n_exp /*0..4*/, bool wupb, bool ext);  /* 3 bytes, no CRC */
size_t iso14b_build_slot_marker(uint8_t *out, uint8_t slot /*2..16*/);                           /* 1 byte */
size_t iso14b_build_attrib(uint8_t *out, size_t max, const uint8_t pupi[4], uint8_t p1, uint8_t p2,
                           uint8_t p3, uint8_t p4, const uint8_t *inf, size_t inf_len);
size_t iso14b_build_hltb(uint8_t *out, const uint8_t pupi[4]);
bool   iso14b_parse_atqb(const uint8_t *d, size_t n, iso14b_atqb_t *a);       /* n = 12 or 13 (no CRC) */
bool   iso14b_parse_reqb(const uint8_t *d, size_t n, uint8_t *afi, uint8_t *n_exp, bool *wupb, bool *ext);
int    iso14b_parse_slot_marker(const uint8_t *d, size_t n);                   /* slot 2..16 or -1 */
bool   iso14b_afi_match(uint8_t req_afi, uint8_t card_afi);
```

- **AFI rule** (request → card): 00 → all; X0 → card family X;
  otherwise exact match (this covers 0Y).
- **REQB PARAM:** b3..b1 = n (N = 2^n; 5..7 RFU → parse fails); b4 = WUPB;
  b5 = extended ATQB supported.
- **ProtInfo:** byte 1 = Bit_Rate; byte 2 = FSCI<<4 | Protocol_Type;
  byte 3 = FWI<<4 | ADC<<2 | FO; byte 4 (extended) = SFGI<<4.

### 9.2 `iso14b_picc.h`

```c
typedef uint32_t (*iso14b_raw_fn)(void *ctx, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t max);
typedef struct {
    uint8_t pupi[4], app[4], proto[4]; uint8_t proto_len;
    uint8_t afi;                 /* the card's AFI for matching */
    uint8_t attrib_cid_echo;     /* 1: ATTRIB answer = MBLI 0 | CID from Param4 (CHINA_II); 0: CID 0 */
    iso14b_raw_fn on_frame; void *ctx;   /* ACTIVE-state frames (no ISO-DEP in this slice) */
} iso14b_card_t;
typedef enum { ISO14B_ST_IDLE, ISO14B_ST_READY_REQ, ISO14B_ST_READY_DECL, ISO14B_ST_ACTIVE, ISO14B_ST_HALT } iso14b_state_t;
typedef struct { const iso14b_card_t *card; uint8_t state, slot; uint32_t rng; } iso14b_picc_t;
typedef enum { ISO14B_ANS_NONE, ISO14B_ANS_ATQB, ISO14B_ANS_OTHER } iso14b_ans_kind_t;
typedef struct { uint8_t kind, next_state, len; uint8_t buf[ISO14B_PICC_TX_MAX]; } iso14b_ans_t;   /* no CRC */
void iso14b_picc_init(iso14b_picc_t *p, const iso14b_card_t *card, uint32_t seed);
void iso14b_picc_reset(iso14b_picc_t *p);                     /* field off -> IDLE */
size_t iso14b_picc_atqb(const iso14b_picc_t *p, uint8_t *out);/* 12/13 bytes */
void iso14b_picc_prepare(iso14b_picc_t *p, const uint8_t *in, uint32_t n, iso14b_ans_t *a); /* in: CRC stripped */
void iso14b_picc_commit(iso14b_picc_t *p, const iso14b_ans_t *a, bool sent);
```

| State | Frame | Answer | Next state |
|---|---|---|---|
| IDLE | REQB/WUPB with matching AFI | draw R = 1 + (rng & (N − 1)) (xorshift32, no division). R = 1 → ATQB | READY_DECL |
| IDLE | REQB/WUPB, R > 1 | none | READY_REQ |
| READY_REQ | Slot-MARKER = R | ATQB | READY_DECL |
| READY_REQ | REQB/WUPB | redraw | |
| READY_DECL | ATTRIB with our PUPI | MBLI\|CID | ACTIVE |
| READY_DECL | HLTB with our PUPI | `00` | HALT |
| READY_DECL | REQB/WUPB | redraw | |
| READY_DECL | other | ignored | |
| ACTIVE | HLTB with our PUPI | `00` | HALT |
| ACTIVE | other | `on_frame` (len 0 = silence) | |
| HALT | WUPB with matching AFI | as IDLE | |
| HALT | REQB, other | ignored | |

- `ATTRIB` with a wrong PUPI → ignored.
- REQB/WUPB in ACTIVE → ignored (ISO-DEP state; ISO says a PICC in ACTIVE
  only reacts to its own protocol).
- `commit(sent = false)` keeps the old state.
- PCD frames with a bad CRC are dropped by the engine **before** prepare
  (ISO: no answer).

### 9.3 `iso14b_china2.h`

- `void iso14b_china2_card(iso14b_card_t *c, const uint8_t uid[8])`:
  - PUPI 00000000;
  - AppData `D1 03 86 0C`;
  - ProtInfo `00 80 80` (FSCI 8, Protocol_Type 0, FWI 8, no CID);
  - AFI 00;
  - `attrib_cid_echo` = 1;
  - `on_frame`: `00 36 00 00 08` → UID[8] `90 00`; everything else →
    silence.
- **All unverified** (§14.5).
- `iso14b_generic_card(c, pupi)`: AppData 0; ProtInfo `00 50 40` (FSCI 5 =
  64 B, Protocol_Type 0, FWI 4); `on_frame` = NULL (silence).

### 9.4 `iso14b_pcd.h`

```c
typedef rf_status_t (*iso14b_pcd_xfer_fn)(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc,
                                           uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);  /* wire incl. CRC both ways */
typedef struct { iso14b_pcd_xfer_fn xfer; void *ctx; } iso14b_pcd_t;
#define ISO14B_WAIT_ATQB 0u   /* wait_nfc sentinel: the ATQB window */
typedef struct { iso14b_atqb_t atqb; uint8_t slot; } iso14b_found_t;
rf_status_t iso14b_pcd_detect(const iso14b_pcd_t *p, uint8_t afi, uint8_t n_exp, bool wupb,
                              iso14b_found_t *out, uint32_t max, uint32_t *n, uint32_t *collisions);
rf_status_t iso14b_pcd_attrib(const iso14b_pcd_t *p, const iso14b_atqb_t *a, uint8_t cid, uint8_t *mbli_cid);
rf_status_t iso14b_pcd_hltb(const iso14b_pcd_t *p, const iso14b_atqb_t *a);
rf_status_t iso14b_pcd_raw(const iso14b_pcd_t *p, const iso14b_atqb_t *a, const uint8_t *tx, uint32_t n,
                           uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);   /* CRC appended / checked + stripped */
```

**`iso14b_pcd_detect`.**
- Sends REQB/WUPB for slot 1, then Slot-MARKERs 2..N.
- In each slot:
  - a valid ATQB is recorded;
  - `RF_CRCERR` / `RF_FRAMEERR` counts as a collision;
  - `RF_NORESP` means an empty slot.
- Returns `RF_OK` if n > 0, else `RF_NORESP` (or `RF_CRCERR` when there
  were only collisions).

**`iso14b_pcd_attrib`.**
- Frame: `p1 = 00` (default TR0/TR1, SOF/EOF on), `p2 = 0x02` (FSDI 2,
  106 k), `p3 = proto_type & 0x0F`, `p4 = cid` (0 unless FO b1).
- Wait: `iso14b_fwt_nfc(fwi)`, capped by the binding.

**`iso14b_pcd_raw`.**
- Uses the same wait, with `rx_max` ≤ 32 (FSD).

## 10. Reader binding (`iso14b_reader_rf.h`, S4, flash)

`rf_status_t iso14b_rf_xfer(...)` (the `iso14b_pcd_xfer_fn`):
1. **Encode.** `iso14b_pcd_encode`, into a static SRAM action buffer sized
   for a 256-byte frame.
2. **Transfer.** `rf_engine_reader_xfer` with:
   - `unit_nfc = 32`, `tx_mod = RF_TX_MOD_ASK`, `rx_meter = RF_RX_METER_ENV`;
   - gap = `RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC)`;
   - delay and window per §2.4, clamped to the engine cap.
3. **Decode.** Env words → `iso14b_env_acc` events, converted in place
   into a parallel event array (`ISO14B_RD_RX_WORDS` entries; 8 B each,
   static) → `iso14b_rx_decode`.
   - Status precedence per §5.3.
   - A diag struct (word count, lock/SOF/EOF times, info) is kept for
     the demo.

`iso14b_reader_rf_pcd()` returns the `iso14b_pcd_t`.

## 11. Tag engine (`iso14b_tag_engine.h`, S4, SRAM)

```c
typedef struct {
    uint32_t frames, crc_err, frame_err, answered, late, rx_overrun, field_resets,
             atqb, ignored;   /* frames that drew no answer */
} iso14b_tag_stats_t;
bool iso14b_tag_engine_init(void);   /* rf_engine_init + rf_tag_init + rf_tag_chip_init + rf_tag_env_rx_init */
rf_status_t iso14b_tag_engine_run(iso14b_picc_t *picc, uint32_t duration_us, iso14b_tag_stats_t *st);
```

**Loop.**
1. Start the env RX (anchor its tick 0 to the 32-bit tag clock).
2. Pop words → `iso14b_env_acc` → edges (fall = T_E − G_eff) →
   `iso14b_tag_dec_*`. Call `_idle` with "now" when the FIFO is empty.
3. On `ISO14B_DEC_EOF`: check CRC_B.
   - Bad CRC → `crc_err`, no answer.
   - Good CRC → `iso14b_picc_prepare` (CRC stripped).
   - If an answer is due: ATQB → the cached chips (`kind` ATQB); other →
     append CRC_B and `iso14b_picc_chips` into a static word buffer.
4. On `ISO14B_DEC_DONE`: compute `t_tx` per §2.4, then
   `rf_tag_tx_chip_at` (a 16-bit start; TR0 is well inside 32767 ticks).
   - `commit(sent = (status == RF_OK))`.
   - Restart the env RX: re-anchor, new decoder.

**Cached ATQB chips.** Computed at run start from `iso14b_picc_atqb` + CRC
(the card image is fixed during a run).

**IRQs.** Masked from the SOF fall through the TX end. The maximum masked
stretch is a 64-byte RX frame plus TR0 plus a 64-byte answer (≈ 13 ms).
IRQs are enabled while hunting.

**Field and housekeeping.**
- Field gap (`rf_tag_rx_level` low > `ISO14B_FIELD_GAP_US` 5000) →
  `iso14b_picc_reset`, `field_resets++`.
- Env overrun → restart (`rx_overrun++`).
- Idle restart every 1 s, to keep the 32-bit sums and the 16-bit TX start
  sane (as FeliCa does).

## 12. Demo, build (S4)

- **`RF2040_DEMO_14B`** (reader). Field on, 20 ms guard, reader-tap
  calibration, then every 500 ms:
  1. WUPB N = 4 (AFI 00);
  2. print each ATQB (PUPI, AppData, ProtInfo decoded) and the collisions;
  3. ATTRIB the first card;
  4. if Protocol_Type = 0, send `00 36 00 00 08` raw and print the answer;
  5. HLTB;
  6. field off between rounds.
- **`RF2040_DEMO_TAG_14B`** (tag). CHINA_II with UID = the flash unique ID
  (8 bytes); calibrate (§8); run the engine in 2 s chunks; print the stats.
- **Mutual exclusion.** At most one of TAG, FELICA, TAG_FELICA, 14B and
  TAG_14B (CMake error).
- **`build.sh`.** Variants `iso14b` and `tag14b` at both ratios. Every
  variant line passes all six demo options (R9 hermetic rule).
- **check_ramfunc.** Roots for the tag variant:
  - `iso14b_tag_engine_run`, `rf_tag_tx_chip_at`, `iso14b_tag_dec_edge`,
    `iso14b_tag_dec_idle`, `iso14b_env_acc_step`, `iso14b_picc_chips`,
    `iso14b_picc_prepare`;
  - with `--flash-ok` for the `on_frame` personality hook, which may
    live in flash.
- **README.** Milestone list and build options (including the missing
  FeliCa options).

## 13. Verification without hardware

- **`test_iso14b_frame.c`.** CRC vectors (§3) against an independent bitwise
  model; FWT/FSC tables.
- **`test_iso14b_codec.c`** (both ratios):
  - **Reader TX:** encoder actions versus a bit model (SOF/EOF/EGT ranges,
    terminator, merge, limits).
  - **Accumulator:** cross-checked against `felica_env_events`.
  - **Reader RX decode** with `synth14b` reader words:
    - edge-dense and sparse comparator, both polarities, both subcarrier
      start phases;
    - duty skew ±2/fc, START jitter ±1/fc, dropped and split runs;
    - TR1 80/200/fs; SOF 10/11 + 2/3; EGT 0/1.5/2;
    - EOF 10/11; a window opened mid-TR1; noise before lock; overflow;
      truncated frames.
  - **Tag RX decoder** with `synth14b` tag words:
    - every byte value; SOF/EOF bounds ±tolerance; EGT 0..6 etu;
    - spikes; field drop; frames of 1..64 bytes;
    - EOF-before-rise timing (`EOF` at ≤ t_f + 9.5 etu + 4 ticks).
  - **Chip encoder:** a reference BPSK model, the phase-continuity rule,
    tail = 0.
- **`test_iso14b_cmd.c`, `test_iso14b_picc.c`, `test_iso14b_china2.c`.**
  - Build/parse round trips and the AFI matrix.
  - The state-machine corpus: slot draws over many seeds (all of 1..N hit,
    no division), HALT/WUPB, wrong PUPI, ACTIVE frames, `commit(false)`.
  - CHINA_II frames.
- **`test_iso14b_pcd.c` + `air14b.[ch]`** (S4). `iso14b_pcd` over a transport
  that runs:
  `iso14b_pcd_encode` → synth reader-TX → tag env words → tag decoder →
  `prepare/commit` → chips → synth reader env words → `iso14b_rx_decode`.
  - Cases: 1..3 cards in distinct slots, a collision slot,
    ATTRIB + CHINA_II UID, HLTB, both ratios.
- **PIO.**
  - `run_pio_prog_check.sh` / `pio_prog_check.c`: the `rf_tx_chip` encoding,
    the HIZ patch, the init trace for both boards.
  - `test_pio_sim.py`: chip TX (8-cycle chips, lead 0, autopull boundary,
    stall level, re-arm); `rf_rx_env` at ÷5 and ÷2 on a tag NRZ pin trace
    (START = rise, END = fall + G_eff); PIO1 total = 31 ≤ 32.
  - `test_tx_rearm.py`: the chip SM2 re-arm.
- **`fwtest_iso14b_tag_engine.c`.** The real engine against a mocked HAL
  (env words in, chips out): TR0 timing, ATQB cache, bad CRC silence,
  `late`, env restart after TX, field reset.
- **`fwtest_iso14b_reader_rf.c`.** Window and delay clamping, status
  precedence, decode from mocked env words.
- **m0sim (S5).** `check_budget.py --variant iso14b` on the real ELF, at both
  ratios and on both boards, with a REQB/WUPB/Slot-MARKER/ATTRIB/`0036`/HLTB
  script through a PIO0-SM2 env-word model:
  - the ATQB's first chip in [EOF_end + 1024/fc, EOF_end + 4096/fc], never
    early, for both 10- and 11-etu EOFs;
  - other answers ≥ EOF_end + 1024/fc and ≤ FWT;
  - TR1, SOF, EOF and EGT chip counts exact; phase flips only on the etu
    grid; load off at the end;
  - the decoded answer bytes and CRC match an oracle core;
  - no env-FIFO overrun and no SM2 underrun;
  - the IRQ-masked stretch is bounded;
  - the existing ntag/mf1/felica variants are unchanged.
- **Builds and tests.** `tests/host/run.sh` all PASS at both ratios; 0
  warnings in every `build.sh` variant; `check_boot2` and `check_ramfunc`
  OK.

## 14. Bench gates (hardware; not closable on the host)

1. **ASK index for Type B (8–14 %)** at both ratios, plus overshoot and rise
   time. The 10·fc setting (12.1 %) has no finer step.
2. **Reader-tap BPSK visibility.** Depth and direction under a 14B card in
   TR1; edge-dense vs sparse; the residue histogram (class separation of
   8/fc ± skew); about 16 words per etu; choose G (3/4/5/fc). If load-on
   *raises* the tap amplitude, a threshold above the peak is needed (no
   such probe exists yet).
3. **Tag ENV contrast under the D4 clamp** for a 10 % dip; the 14B probe
   criterion; the self-reception of our own BPSK on `tag_rx`.
4. **Crystal vs field fc.** The subcarrier comes from the crystal. At ±7 kHz
   the drift is about 0.85 µs over an ATQB. Check phase tracking in real
   readers.
5. **CHINA_II.** Real-card ATQB/ATTRIB/`0036` behaviour, TR0/TR1, HLTB, and
   the answer to unknown commands. **The demo personality is unverified.**
6. **Reader wait cap** (10 ms) against real cards' FWI (CHINA_II announces
   FWI 8 = 77 ms). If cards answer later, an IRQ-enabled long wait (engine
   option) is a follow-up.
7. **T2 / T3.5.** Reader against a real 14B card; tag against a real reader
   or phone. Both ratios, both boards.

## 15. As built

(Filled in per slice. Deviations (D) and decisions this contract left open
(O) are mirrored as `[D-S1.n]` / `[O-S1.n]` in the headers and sources.)

### S1 as built (pure PHY codec)

Files: `src/iso14b/iso14b_codec.[ch]`, `tests/host/synth14b.[ch]`,
`tests/host/test_iso14b_codec.c`; `run.sh`: INC += `src/iso14b`, PURE +=
`iso14b_codec.c` and `synth14b.c`. S1 does not include `iso14b_frame.h`
(S2): the PHY units live in `iso14b_codec.h` under non-colliding names
(`ISO14B_PHY_ETU_NFC`, `ISO14B_PHY_FS_NFC`, `ISO14B_WIRE_MAX`, ...).
CMakeLists.txt is untouched (S4).

**Decisions (O).**
- **O-S1.1 reader TX.** The EGT follows every character, including the
  last one before the EOF (as the §7.1 chip count does). The actions last
  `sof_low + sof_high + n·(40 + egt) + eof + 1` units; the EOF ends (carrier
  rise) **one unit (32/fc) before the end of the actions**: S4's `T_end`
  must subtract it. A NULL cfg or a zero field is the §2.3 build default,
  always (for both `iso14b_pcd_tx_t` and `iso14b_picc_tx_t`): `egt` 0 gives
  EGT 0 only while `ISO14B_PCD_EGT_Q` / `ISO14B_PICC_EGT_CHIPS` is 0, as
  shipped. Every §2.3 default is static-asserted inside its accepted range
  (an out-of-range `-D` override fails the build instead of making every
  default call return 0).
- **O-S1.2..O-S1.4 reader RX.** Only "sure" STARTs vote, flip or track
  (D-S1.2, D-S1.4). A flip needs the next sure STARTs to agree: **4 in a
  row for the first TR1 → SOF flip, 2 elsewhere** (the contract's step 4
  flips on any single class change; a lone misclassified START, a split
  run's mid-chip START or TR1 noise would then fake an SOF or a bit).
  Class = the nearer of two centres; the B centre starts at A + P/2, is
  set to the mean of the SOF-0 STARTs, then both move in common mode by
  1/32 of each used START's error (≈ ¼ per etu at ~8 STARTs/etu). EOF: a
  character of ten 0 windows at a character position (≥ 1 byte), then
  the 0 phase ends at the window end or a pause > 2.25 P; a confirmed flip
  back to 1 is `RF_FRAMEERR`. `RF_OVERFLOW` leaves `*len = max`.
- **O-S1.10 reader EOF ≥ 9.5 etu** (§5.3 step 7), enforced to one
  subcarrier period: `eof_cyc − t_s ≥ 9.5 etu − 1/fs` (t_s = the EOF
  character's start-bit boundary). The ten majority windows alone accepted
  a 0 phase ending just after 9.125 etu (9.25 etu decoded). Both ends are
  ±P/2 estimates (`t_last + 12/fc`: which chip parity the STARTs mark, and
  whether a carrier START follows the EOF), so a D-etu 0 phase measures
  D ± 8/fc (± skew, jitter): 9.5 etu always passes, ≤ 9.25 etu always
  fails (≥ 4/fc margin each), 9.375 etu passes or fails with the geometry.
  (A bound on the last START alone, e.g. `t_s + 9.5 etu − 16/fc`, rejects
  real 9.5-etu EOFs in the parity where the last 0-phase START is one
  period before the end.) ISO PICC EOFs are 10..11 etu.
- **O-S1.5 `inverted`** = 1 when the STARTs mark load-OFF chips (dense
  comparator "present" on the unmodulated carrier); 0 for load-ON or
  unknown (sparse). Informative only.
- **O-S1.6 `iso14b_tag_dec_t`**: plain struct, 44 B on the RP2040 + the
  caller's buffer. The tag-decoder states are **one-hot bits tested with
  `&`** (a `switch` or a `==` chain on a dense state number became a flash
  jump table at -O2/-O3 or a `__gnu_thumb1_case_*` call at -Os).
- **O-S1.7 `_idle` lag.** `ISO14B_TAG_DEC_LAG_TICKS` 4: a level is taken
  as known up to `now − 4` (low) or `now − G_eff − 4` (high), covering the
  END's ±3 quantisation and push latency.
- **O-S1.8 spike filter.** An edge stays pending until the opposite edge
  has not come for `spike_ticks`; a sooner opposite edge cancels both (a
  short high inside a low keeps the earlier fall; a short low is ignored).
  The decoder starts with the level assumed high (a START right after the
  enable is no change). If one call both recognises the EOF and completes,
  it returns EOF and the next call DONE. When `_edge` returns DONE, the
  edge passed in was not consumed (the engine restarts RX after the TX
  anyway, §11). After DONE/ERR every call returns the same until `_start`.
  (The "sooner" window was 0 .. spike − 1 ticks; since the 15693 S4 probe
  it is −16 .. spike − 1, see "O-S1.8 spike window" at the end of §15.)
- **O-S1.9 PICC TX ranges** (chips, all even): TR1 160..400, SOF0
  160..176, SOF1 32..48, EGT 0..32, EOF 160..176, tail 2..64; odd or out of
  range → 0. `ISO14B_PICC_CHIPS_MAX(n)` / `ISO14B_PICC_WORDS_MAX(n)` are the
  every-field-at-max bound; exactly ceil(nchips/32) words are written.

**Deviations (D).**
- **D-S1.1 env event time = the prefix sum** for both kinds (no −3 / −1).
  `rf_rx_env.pio` documents "the sum after an END is R_E + 1 and after a
  START R_S − 3" with T_S = R_S − 3 and T_E = R_E + 1, so T == sum; §5.2's
  "T_S = sum − 3, T_E = sum − 1" mixed the R and sum frames.
  `felica_env_events` agrees (cross-checked word for word in the test).
- **D-S1.2 dropout merge.** A START < 2/fc after an END is merged only if
  it is also < P − 4/fc after the previous run's START (or after the START
  before it, when that one was itself an unmerged split < P/2 earlier):
  with duty skew +2/fc and G = 4/fc a real START can come only ~2/fc after
  the previous END. (An unfinished edit to widen the merge window with a
  quantisation term was reverted: plain 2/fc passes everything.)
- **D-S1.3 lock.** A chain START→START of P ± 4/fc, where 2P ± 4/fc (one
  START lost) counts two periods and an off-grid START < 2P − 4/fc after
  the chain end is skipped; only a pause > 2P + 4/fc restarts the chain.
  φ_A = mean residue against the grid of the chain's first START.
- **D-S1.4 weak STARTs.** A START farther than 5/32 P (2.5/fc) from its
  class centre makes no flip, casts no vote and is not tracked; during
  SOF-0 learning no class-B START is weak. Pinned by `test_rd_weak` (two
  STARTs 3/fc from the B centre inside a PICC EGT must not flip; 7/32 P
  fails it).
- **D-S1.5 first-flip outlier.** In the 4-confirm TR1 → SOF flip, one
  isolated class-A START after ≥ 2 class-B ones, followed by another
  class B, is skipped. Before the B centre is learned, SOF-0 STARTs skewed
  by ±2/fc are mostly weak, and one late START (lost carrier edges plus
  jitter) nearer A restarted the count and moved the SOF boundary up to
  ~1.5 etu late (`RF_FRAMEERR` on the SOF-0 length). Pinned by
  `test_rd_outlier` (deterministic env events: the 3rd SOF-0 START moved
  to 1/fc after an A grid point; `sof_cyc` must equal the outlier-free
  decode and lie within 7/fc of the true boundary; removing the skip moves
  it 4 P late at both ratios).

**Residual (combined impairments, documented).** `test_rd_harsh` runs two
profiles, dense and sparse, both polarities and phases, random 1..38-byte
frames:
- profile 0 = every §13 reader-RX impairment at its limit **at once**
  (skew exactly ±2/fc, boundary jitter ±1/fc, edge jitter, 1.5 % dropped
  edges, 6 % split runs, ±300 ppm);
- profile 1 = beyond the contract (edge jitter 3 clk, 3 % drops, 15 %
  splits, sparse stretch drops, ±1.5/fc boundary jitter, ±500 ppm).

Long run (`ISO14B_HARSH_N=10000`, 40000 frames per profile and ratio;
re-measured after O-S1.10, unchanged, no failure is an EOF rejection):

| | 25·fc | 10·fc |
|---|---|---|
| profile 0 | 0 / 40000 | 2 / 40000 (5·10⁻⁵) |
| profile 1 | 18 / 40000 (0.045 %) | 75 / 40000 (0.19 %) |

Before D-S1.5 (10000 frames per profile) these were 1/10000 (profile 0)
at both ratios and 4/10000 and 29/10000 (profile 1). The remaining failures are tied bit windows
(`RF_FRAMEERR`): a stray or late START right after a stop bit sets the
start-bit boundary 2..4 periods late, so the 16/fc guard no longer
separates the stop bit from the next start bit; and rarely a misplaced
SOF-0 → SOF-1 flip (SOF-0 length out of range). All are dense-comparator, skew-±2/fc cases; 10·fc is worse
because the edge jitter is in clk. The default run (1000 frames per
profile) asserts ≤ 0.05 % (profile 0) and ≤ 0.5 % + 1 (profile 1). Every
single-family §13 case decodes 100 %. A protocol retry absorbs this; the
bench gate §14.2 decides whether real skew gets near ±2/fc.

**Verification.**
- `test_iso14b_codec`: **10893 checks, 0 failures at both ratios**, every
  §13 S1 item: reader-TX actions vs a bit model (all lengths 1..256,
  ranges, terminator, merge, `max`, worst case = `ISO14B_PCD_ACTIONS_MAX`,
  hand-checked WUPB); accumulator vs `felica_env_events` (formula sweep,
  reader and tag words, 2³² wrap); reader RX (dense/sparse, both
  polarities, both subcarrier phases, skew ±2/fc, jitter, dropped/split
  runs, drift, TR1 80/200/fs, SOF 10/11 + 2/3, EGT 0/1.5/2, EOF 10/11, G
  3/4/5, mid-TR1 window, noise before lock, overflow, truncated frames,
  bad SOF/EGT, EOF not followed by silence, stop bit 0, 254-byte frames;
  EOF 9.125/9.25 etu → `RF_FRAMEERR`, 9.5/9.625/10 etu → `RF_OK`, capture
  cut 9.25 etu into the EOF → `RF_FRAMEERR`, 9.75 → `RF_OK`, and zero
  bytes → `RF_FRAMEERR` with `len` 0, all 16 modes × polarities × phases ×
  skew ±2/fc; deterministic D-S1.4 / D-S1.5 cases);
  tag RX (every byte value, SOF/EOF bounds ±tolerance with glitches, EGT
  0..6 etu and the limit, zero bytes → `RF_FRAMEERR` with no EOF event,
  spikes incl. on sample points, field drop, 1..64
  and 256 bytes, real encoder output, back-to-back frames, 2³² wrap,
  EOF exactly at t_f + 9.5 etu + 4 ticks and ≤ true fall + 9.5 etu + 4 +
  3 + jitter); chip encoder vs a reference BPSK model (phase continuity,
  reversals only at level changes on even chips, tail = 0, no write past
  ceil(nchips/32), ranges).
- SRAM: `iso14b_codec.c` cross-compiled with `arm-none-eabi-gcc
  -mcpu=cortex-m0plus -DRF_FIRMWARE` at -O2/-Os/-O3, both ratios, linked
  with `.time_critical*` in SRAM; `tools/check_ramfunc.py` from
  `iso14b_tag_dec_{start,edge,idle,result}`, `iso14b_env_acc_{init,step}`
  and `iso14b_picc_chips`: OK, 0 failures, 0 warnings (no flash calls, no
  `__aeabi_*div/mod`, no flash literal). No `-Wall -Wextra` warnings.
- Mutation checks (each fails the default run at both ratios): D-S1.5
  skip removed; weak bound 5/32 → 7/32 P; reader zero-byte guard removed;
  tag zero-byte guard removed; O-S1.10 removed (= the code before it).
  Out-of-range `-D` overrides of every §2.3 default fail to compile.
- Full host suite (`tests/host/run.sh`) at both ratios: all PASS (35 r25 +
  35 r10 + pio_check, gen_felica_des, PIO encodings at both ratios; 0
  FAIL; m0sim budget SKIP without ELFs).

**Open (for later slices).**
- S4: static-assert `ISO14B_PCD_TX_UNIT_NFC == RF_ENGINE_RX_UNIT_NFC` and
  `ISO14B_WIRE_MAX == ISO14B_FRAME_MAX` (rf_engine.h is not pure); subtract
  the 1-unit terminator from the reader `T_end`.
- S5: the ≤ 150 clk per decoder call budget at 10·fc (m0sim).
- §14.2: real duty skew / class separation; the harsh residual above.

### S2 as built (pure protocol layer: iso14b_frame, _cmd, _picc, _china2, _pcd)

Files: `src/iso14b/iso14b_{frame,cmd,picc,china2,pcd}.[ch]`,
`tests/host/test_iso14b_{frame,cmd,picc,china2,pcd}.c`; `run.sh` INC +=
`src/iso14b`, PURE += the five sources. Not added to CMakeLists.txt (S4 owns
the firmware build). `iso14b_codec.*` is S1's and untouched.

- **V-S2.1 CRC vectors.** All 12 vectors of §3 and `123456789 -> 0x906E`
  agree with the independent bit-serial model (no disagreement). The firmware
  CRC is the loop-free nibble-fold step; it is also compared with the model
  over every single byte value and 2000 random frames (1..254 bytes, plus a
  single-bit-error check).
- **D-S2.1 ATTRIB Param2 (withdrawn).** An earlier S2 draft sent `0x20`
  (FSDI in b8..b5). Review: in ISO 14443-3 ATTRIB Param2, b4..b1 is FSDI and
  b8..b5 carry the bit rates, so `0x20` meant FSD 16 and 424 kbps PCD->PICC.
  The contract value is kept: `p2 = 0x02` (`ISO14B_PCD_FSDI`, FSD 32, 106 k).
- **O-S2.1 prepare/commit.** `iso14b_picc_prepare` changes only `p->rng`;
  every state change is applied by `commit`. `iso14b_ans_t` gains `slot` (the
  drawn R, applied with the state). `commit` MUST be called for every prepared
  frame: for `kind == NONE` the transition (IDLE -> READY_REQ, redraw with
  R > 1, HALT stays) is applied whatever `sent` says; for an answer, only when
  `sent` is true (`commit(false)` keeps state and slot). S4's engine must call
  commit also when no answer is due.
- **O-S2.2 AFI mismatch.** A REQB/WUPB whose AFI does not match is ignored in
  every state (also READY_*: no redraw, no state change, no rng step).
- **O-S2.3 REQB parse.** `iso14b_parse_reqb` also rejects PARAM RFU bits
  b8..b6 (the contract names only n 5..7). `iso14b_build_atqb` is added to
  `iso14b_cmd.h` (shared by the PICC and tests). The slot marker is
  `((slot-1)<<4)|5`; a high nibble of 0 is a REQB, not a marker.
- **O-S2.4 SRAM.** RF_RAMFUNC: `iso14b_crc*`, `iso14b_parse_reqb`,
  `iso14b_parse_slot_marker`, `iso14b_afi_match`, `iso14b_picc_prepare`,
  `iso14b_picc_commit`. No division (slot draw = mask of xorshift32), copies via
  volatile stores. Checked on `arm-none-eabi-gcc -mcpu=cortex-m0plus
  -DRF_FIRMWARE` objects at -O2/-Os/-O3, ratio 10: no `__aeabi_*`, no
  memcpy/memset, no literal-pool relocation in any `.time_critical.*` section;
  only calls to the other RAMFUNC parsers.
- **O-S2.5 CHINA_II.** `iso14b_china2_card` keeps the POINTER to `uid[8]` in
  `card->ctx` (the caller's array must outlive the card); `iso14b_china2_frame`
  is public. Everything stays unverified (§14.5).
- **O-S2.6 PCD.** CID sent is 0 unless ProtInfo FO mask 0x01 is set; the
  ATTRIB answer must be 1 byte with that CID in its low nibble
  (`RF_FRAMEERR` otherwise). HLTB answer other than `00` -> `RF_NAK`. Raw frame
  incl. CRC is capped at `ISO14B_PCD_FSD` 32 bytes (payload <= 30); a payload
  longer than the caller's `rx_max` -> `RF_OVERFLOW`; tx+CRC > 256 ->
  `RF_PARAM`. `detect`: `found.slot` is 1-based, all slots always run,
  `RF_OVERFLOW`/`RF_COLLISION` from the transport count as collisions, other
  transport errors abort.
- **R-S2.1 Review fixes.** (1) ATTRIB Param2 back to 0x02 (above), test
  expects 0x02. (2) `xchg`/`iso14b_pcd_raw` length checks no longer wrap
  (`n > max - 2u`); tests with n = UINT32_MAX and UINT32_MAX-1 expect
  `RF_PARAM` and no transport call. (3) New fake-transport modes: RF_OK with
  length rx_max+1 (-> `RF_OVERFLOW`, collision in detect), `RF_OVERFLOW` status
  (collision in detect), RF_OK with 0 bytes (empty slot / `RF_NORESP`).
  (4) The PICC honours REQB/WUPB PARAM b5: a 4-byte ProtInfo card sends the
  13-byte ATQB only when b5 = 1, else the 12-byte form; `iso14b_picc_t` and
  `iso14b_ans_t` gain `ext` (remembered from the last accepted REQB/WUPB for
  the slot-marker answer, applied by `commit`). `iso14b_picc_atqb()` stays the
  card's full form (13 for proto_len 4); S4 may cache either. The PCD
  detect always sends b5 = 0. (5) `answer_atqb` clamps: any proto_len other
  than 4 gives 3 ProtInfo bytes, so a bad card image cannot overrun. Tests
  added in test_iso14b_pcd.c (`test_guards`) and test_iso14b_picc.c.
- **Open.** `commit`-always rule for S4; the 10 ms wait cap vs CHINA_II FWI 8
  (§14.6) is S4/bench.
- **Tests (host, both ratios, all PASS):** frame 6363 checks, cmd 62666, picc
  10509, china2 24, pcd 4728 (same at 25 and 10). Full `run.sh` suite: 39 PASS /
  0 FAIL at r25 and at r10 (+ pio_check, gen_felica_des; m0sim SKIP: no ELFs).

### S3 as built (HAL and PIO)

Files: `src/pio/rf_tx_chip.pio` (new; CMake PIO list), `src/pio/rf_rx_env.pio`
(+ `rf_rx_env_program_init_nopad()`, header note on the tag instance),
`src/engine/rf_ratio.h` (`RF_TX_CHIP_CLKDIV` = `RF_SYS_PER_FC`,
`RF_TAG_ENV_CLKDIV` = `RF_SYS_PER_TAG_TICK`, two static asserts),
`src/hal/rf_capture.h`/`capture.c` (`rf_capture_env_offset()`),
`src/hal/rf_tag.h`/`tag.c` (chip TX on PIO1 SM2, env RX on PIO0 SM2,
`rf_tag_chip_session_start()`), `src/hal/rf_thresh.[ch]`
(`rf_thresh_cal_tag_env_14b()`); tests `tests/host/pio_prog_check.c` +
`run_pio_prog_check.sh`, `test_pio_sim.py`, `test_tx_rearm.py`. Nothing in S3
is called yet: every new function is gc'd from today's ELFs (S4 wires it).

Deviations (D) and decisions (O):

- **D-S3-1 `rf_tag_chip_session_start()` (new SRAM function).** §6.2 says
  `rf_tag_init()` provides "the time base", but it only configures the PWM
  slice (stopped). The time base, the counter reset and MOD → PIO1 are started
  by `rf_tag_rx_start()`, which also starts the pause meter that 14B mode must
  not run. The new function does what `rf_tag_rx_start()` does minus the pause
  SM: IRQ-masked, SM0/SM1/SM2 of PIO1 stopped, SM1 and the chip SM2 re-armed
  (load off), MOD → PIO1, time base ÷`RF_TAG_TIMEBASE_DIV`, counter 0,
  enabled. The session ends with `rf_tag_env_rx_stop()` + the existing
  `rf_tag_rx_stop()` (MOD → SIO, time base off). The S4 engine calls it once
  per session, before the first `rf_tag_env_rx_start()`; the existing
  `rf_tag_rx_start()` is unchanged.
- **D-S3-2 tag env SM configuration as a c-sdk helper.**
  `rf_rx_env_program_init_nopad(pio, sm, offset, pin, clkdiv)` in
  `rf_rx_env.pio` (same JMP/IN pin, shifts, RX join as
  `rf_rx_env_program_init()`, but no `pio_gpio_init`, pull or pindir call),
  so the "no pad change" rule is checked by `pio_prog_check` on both boards
  (the mock trace has no gpio/pull/pindirs line). `rf_tag_env_rx_init()`
  calls it with PIO0, SM2, `rf_capture_env_offset()`, the tag-RX pin and
  `RF_TAG_ENV_CLKDIV`. The pin comes from the state `rf_tag_init()` cached
  (`31 − pe_sh`), so the init requires `rf_tag_init()` (false otherwise),
  like `rf_tag_chip_init()`.
- **O-S3-1 `RF_TAG_ENV_TB_OFFSET`** = **+1 at ÷5 (25 fc), +2 at ÷2 (10 fc)**,
  in `rf_tag.h` with the derivation. `rf_tag_env_rx_start()` reads the counter
  and enables SM2 (+ CLKDIV_RESTART) in two back-to-back instructions (inline
  asm `ldr` APB / `str` PIO SET alias). With the store landing 1..4 clk after
  the load's sample, tick 0 another 1..D clk later and the counter phase
  unknown, the counter at tick 0 is read + 0..2 (÷5) / + 1..3 (÷2): the
  midpoint gives |err| ≤ 1 tick (contract: ≤ 4). Not included and constant
  for every event: the pin's 2-clk input synchroniser (0.4 tick at ÷5,
  1 tick at ÷2, events late) and the comparator delay. Provisional until
  m0sim (S5, which needs a PIO0-SM2 model) or the bench measures it.
- **O-S3-2 env meter at ÷5/÷2 (simulated, test_pio_sim.py).** On NRZ 14B PCD
  frames (random divider phase, ±2 clk edge jitter, short dips): the prefix
  sums equal the push ticks exactly; START − first high sample after a rise =
  0..3 ticks (never early: a START is never before the rise); END − G_eff −
  last high sample = −3..0 observed (−3..+3 claimed), i.e. **END − G_eff =
  the fall (first low sample) −4..−1 ticks observed, −4..+2 asserted**; in
  clk_sys the sampling grid adds 0..D−1. G = 80 ticks → g 17, G_eff 80
  exactly. Dips up to 73 ticks merge, from 71 ticks they split (phase
  dependent between; a PCD low is ≥ 640 ticks). `rf_tag_env_rx_start()`'s
  load sequence is parsed from tag.c and interpreted like
  `rf_capture_env_start()`'s (X = X0, OSR = g, PC = idle, FIFOs empty, words
  equal to a reference start; five mutations caught).
- **O-S3-3 `rf_tag_tx_chip_at()`** is a copy of `rf_tag_tx_felica_at()` with
  `chip_rearm()` (the `fel_rearm()` sequence with the chip program's jmp),
  40-tick chips, `end_el = nchips·40 + 4`, `limit_us = ahead/64 + nchips +
  100`; it never calls `drain_pauses()` (its far wait is the counter compare
  and the timer check only) and re-arms SM2 on all three exits (late, dead
  time base, end). `RF_PARAM` for NULL words, nchips 0 or > 65535
  (`MAX_CHIPS`), or `rf_tag_chip_init()` not done. No flash call or division
  helper in any new `.time_critical` section (object disassembly).
- **O-S3-4 SM2 claim.** `rf_tag_chip_init()` checks `pio_sm_is_claimed(pio1,
  2)` before loading anything (as `rf_tag_felica_init()` does), so an image
  loads at most one of rf_tx_felica / rf_tx_chip. The PIO1 total asserted by
  test_pio_sim.py is the static sum of all five programs, 15 + 10 + 4 + 1 + 1
  = **31 ≤ 32** (checked in the manchester, felica and chip sections); at run
  time a 14B image holds 30.
- **O-S3-5 threshold probe.** `rf_thresh_cal_tag_env_14b()`: "signal" = high
  in ≥ 1/`RF_THRESH_14B_MIN_HIGH_DIV` (32, `#ifndef`) of the samples;
  `ISO14B_TAG_TH_PCT` 6 (`#ifndef`) lives in `rf_thresh.h` beside the FeliCa
  percentages (the HAL does not include S1/S2 headers). Same search, settle,
  window and no-field fallback; `rf_thresh_cal_tag_env()` unchanged. Flash,
  compile-checked only (needs the bench, §14.3).
- **O-S3-6 exec on a divided, disabled SM.** The env re-arm (`pull`, `mov x,
  osr`, `pull`, `jmp`) is exec'd on PIO0 SM2 at ÷5/÷2 while it is disabled,
  as `tx_rearm()` / `fel_rearm()` already do on PIO1 SM1/SM2 at ÷25/÷10. That
  INSTR writes execute independently of the divider is the same assumption
  those rely on; pio_sim models exec as untimed.

Codegen identity: `./build.sh`-equivalent builds (all five variants × both
ratios, `RF2040_FORCE_PIOASM_LITE=ON`, build dirs under the scratchpad) before
and after S3. In all ten ELFs every non-veneer symbol has the same address and
size, and `rf_tag_tx_at`, `rf_tag_tx_felica_at`, `rf_tag_rx_start/stop/pop`,
`rf_tag_rx_pause_end`, `rf_tag_rx_overrun`, `rf_tag_now16`,
`rf_tag_rx_take_skipped`, `rf_tag_rx_level`, `rf_tag_engine_run`,
`felica_tag_engine_run`, `rf_engine_reader_xfer`, `rf_capture_env_start/stop`
(where present) disassemble byte-identically including addresses and literal
pools. The only image differences are the order of the linker's flash↔SRAM
veneers (same veneer set, different placement), from building the "before"
tree out of a different directory.

Verified: `tests/host/run.sh` r25 34 PASS / 0 FAIL, r10 34 PASS / 0 FAIL,
plus `pio_check` and `gen_felica_des --check` PASS (m0sim stage SKIP inside
run.sh, run directly below). `pio_prog_check`: 52 instructions, 6 programs,
the chip and tag-env c-sdk traces on both boards. `test_pio_sim.py`: 16986
checks (r25) / 16650 (r10), 0 failures. `test_tx_rearm.py`: 13923 checks per
ratio, 0 failures (SM1, FeliCa SM2, chip SM2). Builds: reader, tag, mf1,
felica, tagfelica × 25/10: 0 compiler warnings, check_boot2 OK (BAUDR 4 | 2),
check_ramfunc OK. m0sim `check_budget.py --ratio R --board both` on the
S3 tag (ntag), mf1 and tagfelica (felica) ELFs: r25 and r10 each **12/12
PASS** (six runs), i.e. the existing tag variants are unchanged.

Not verified in S3: anything at run time on hardware (§14); the env RX, chip
TX and session start on the M0+ model (S5 adds the PIO0-SM2 env and SM2 chip
models); `RF_TAG_ENV_TB_OFFSET` by measurement.

### Integration (S1 + S2 + S3, what S4 must know)

**D-I.1 `iso14b_env_ev_t` is `{ uint32_t t; uint8_t start; }` (8 B).**
§5.2 listed a `sum` member; after D-S1.1 it always equalled `t`, and with
it the struct was 12 B, so the §10 parallel event array would have been
8192 × 12 = 96 KB instead of the 64 KB §10 budgets. Removed (codec, header,
`test_iso14b_codec.c`); `sizeof == 8` is static-asserted in
`test_iso14b_integ.c`. Reader static RAM for §10: 32 KB words + 64 KB events.

**Cross-slice checks added: `tests/host/test_iso14b_integ.c`** (both ratios).
- Static asserts with both slices' headers visible: `ISO14B_WIRE_MAX ==
  ISO14B_FRAME_MAX`; `ISO14B_PHY_ETU_NFC == ISO14B_ETU_NFC`,
  `ISO14B_PHY_FS_NFC == ISO14B_FS_NFC`; `ISO14B_PICC_RX_MAX`,
  `ISO14B_PICC_TX_MAX + 2`, `ISO14B_PCD_FSD` ≤ `ISO14B_WIRE_MAX`;
  `ISO14B_ATQB_MAX ≤ ISO14B_PICC_TX_MAX == sizeof iso14b_ans_t.buf ≤ 255`;
  `ISO14B_PICC_CHIPS_MAX(ISO14B_PICC_TX_MAX + 2) ≤ 65535` (S3's
  `rf_tag_tx_chip_at` limit); TR0 default ≥ `ISO14B_TR0_MIN_NFC` + 128/fc
  and ≤ `ISO14B_TR0_ATQB_MAX_NFC`; TR1 default and the S1 TR1 range inside
  S2's `ISO14B_TR1_*_NFC`; `ISO14B_CHIP_TICKS == 8·RF_TAG_TICKS_PER_FC_RATIO`,
  `8·RF_TX_CHIP_CLKDIV == ISO14B_CHIP_TICKS·RF_SYS_PER_TAG_TICK`,
  `RF_TAG_ENV_CLKDIV` = one tag tick (S3 `rf_ratio.h`).
- Runtime: the real S2 `iso14b_pcd_detect` (N = 1, 2, 4), `_attrib`, `_raw`
  (CHINA_II UID command → UID + `90 00`; unknown command → `RF_NORESP`),
  `_hltb`, REQB-after-HALT (silent) and WUPB (wakes) against the real S2
  `iso14b_picc` (CHINA_II and a 4-byte-ProtInfo generic card) through the
  real S1 codecs on ideal synth14b air, both comparator polarities: PCD
  frame → `iso14b_pcd_encode` → tag env words → `iso14b_env_acc_step` →
  `iso14b_tag_dec_*` (fed as §11 feeds it) → CRC check → `prepare` →
  CRC_B → `iso14b_picc_chips` → reader env words → `iso14b_rx_decode`;
  `commit` for every prepared frame. Also checks that the §11 cached-ATQB
  source `iso14b_picc_atqb()` equals the prepared ATQB (or is its 13-byte
  form, see below). 608 checks per ratio; three mutations (answer bit flip,
  dropped OTHER answers, `commit(false)` after a sent answer) each fail it.
  Timing (TR0/FWT/windows) and impairments stay with S4's `air14b` and
  `test_iso14b_codec`.

**S4 API (exact names; all exist with the §10/§11 signatures unless noted).**
- Reader binding (§10): `iso14b_pcd_xfer_fn` (S2 `iso14b_pcd.h`),
  `ISO14B_WAIT_ATQB` (0 = the ATQB window sentinel), `ISO14B_PCD_FSD` 32;
  `iso14b_pcd_encode(wire, n, NULL, rf_action_t *out, ISO14B_PCD_ACTIONS_MAX)`
  (returns `size_t`, 0 on error); `iso14b_env_acc_init(&a,
  rf_capture_env_count_cycles(), rf_capture_env_offset_start(),
  rf_capture_env_offset_end())` + `iso14b_env_acc_step`; `iso14b_rx_decode(ev,
  n, &(iso14b_rx_cfg_t){ RF_SYS_PER_FC, G_eff, 0, 0 }, rx, rx_max, &len, &info)`
  (flash, uses division). The gap passed to the engine is
  `RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC)` and `gap_cyc` must be the resulting
  G_eff. **Not defined by any slice (S4 adds them in `iso14b_reader_rf.h`):**
  `ISO14B_RD_RX_WORDS`, `ISO14B_RD_WAIT_CAP_NFC`.
  The reader TX actions end with one 32/fc level-1 terminator: the PCD EOF
  rise (`T_end` for any TR0 reasoning) is one unit before the action end
  (O-S1.1); `rx_delay` 864/fc (§2.4) counts from the terminator end, as in
  FeliCa. The action buffer is `rf_action_t[ISO14B_PCD_ACTIONS_MAX]` (2564 × 4 B = 10 KB,
  SRAM: the engine refuses XIP; `tx_len` is `uint32_t`, no other limit).
  Static assert S4 must add where `rf_engine.h` is visible:
  `ISO14B_PCD_TX_UNIT_NFC == RF_ENGINE_RX_UNIT_NFC`.
- Tag engine (§11), HAL order (D-S3-1): `rf_tag_init()`,
  `rf_tag_chip_init()` (claims PIO1 SM2; false if claimed),
  `rf_tag_env_rx_init()` (needs `rf_tag_init` first) once; per session
  **`rf_tag_chip_session_start()`** (new, not in §6.2: time base + MOD →
  PIO1 without the pause meter), then `e16 = rf_tag_env_rx_start(
  ISO14B_TAG_ENV_GAP_TICKS)` per frame (returns the `rf_tag_now16()` value of
  env tick 0, ±1 tick provisional), `rf_tag_env_rx_pop(&w)`,
  `rf_tag_env_rx_overrun()`, `rf_tag_tx_chip_at(start16, words, nchips)`;
  end with `rf_tag_env_rx_stop()` + `rf_tag_rx_stop()`. Static-assert
  `ISO14B_CHIP_TICKS == RF_TAG_CHIP_TICKS` and `RF_TAG_CHIP_LEAD_TICKS == 0`
  (rf_tag.h needs pico.h, so not in the host test).
- Tag decode: event times are env-SM ticks from the enable (= the time base
  offset by `e16`); a fall is `t − ISO14B_TAG_ENV_GAP_TICKS` (G_eff 80 exact,
  g 17); `iso14b_tag_dec_start(&d, NULL or &cfg, buf, ISO14B_PICC_RX_MAX)`,
  `_edge`, `_idle(now)` with `now` in the same tick frame,
  `_result(&d, &len, &t_eof_rise)`. When `_edge` returns DONE the edge was
  not consumed (fine: the engine restarts RX after TX). EOF then DONE may
  come from consecutive calls (O-S1.8). `t_tx = e32 + t_eof_rise +
  ISO14B_PICC_TR0_NFC·RF_TAG_TICKS_PER_FC_RATIO`, `start16 = (uint16_t)t_tx`.
- PICC (S2): `iso14b_picc_prepare(p, in, n_without_crc, &ans)` then
  **`iso14b_picc_commit(p, &ans, sent)` for every prepared frame, also
  `kind == ISO14B_ANS_NONE`** (O-S2.1: READY_REQ redraws are applied by
  commit). `iso14b_ans_t` has `kind, next_state, len, slot, ext, buf[64]`
  (no CRC; the engine appends CRC_B before `iso14b_picc_chips`).
- **Cached ATQB (§11) and R-S2.1(4):** for a 4-byte-ProtInfo card the
  answer is 12 bytes when the REQB/WUPB had b5 = 0 and 13 when b5 = 1,
  while `iso14b_picc_atqb()` always returns the 13-byte form. Cache chips
  for both lengths (12-byte = the first 12 bytes + its own CRC) and pick by
  `ans.len`, or always use `ans.buf`/`ans.len` (CHINA_II and the generic
  card are 3-byte ProtInfo: one form). Buffers:
  `ISO14B_PICC_WORDS_MAX(ISO14B_ATQB_MAX + 2)` (117 words) per cached form,
  `ISO14B_PICC_WORDS_MAX(ISO14B_PICC_TX_MAX + 2)` (423 words) for others.
- `iso14b_china2_card(c, uid)` keeps the pointer to `uid[8]` (O-S2.5): the
  demo's UID array must be static. `on_frame` (`iso14b_china2_frame`) is
  flash, called from the SRAM `iso14b_picc_prepare`: `--flash-ok` for it.
- check_ramfunc roots (§12) exist as `RF_RAMFUNC` in the sources:
  `iso14b_env_acc_init/_step`, `iso14b_tag_dec_start/_edge/_idle/_result`,
  `iso14b_picc_chips`, `iso14b_picc_prepare/_commit`, `iso14b_crc`,
  `_crc_append`, `_crc_ok`, `iso14b_parse_reqb`, `_parse_slot_marker`,
  `iso14b_afi_match`. `iso14b_rx_decode`, `iso14b_pcd_encode` and all of
  `iso14b_pcd`/`_cmd` builders are flash.
- Threshold (S3): `rf_thresh_cal_tag_env_14b()`; `ISO14B_TAG_TH_PCT` 6 is
  in `rf_thresh.h` (not in an iso14b header). CMake: S3 already added
  `rf_tx_chip.pio`; no `src/iso14b/*.c` is in CMakeLists.txt yet (S4).
- Not yet defined anywhere (S4): `ISO14B_FIELD_GAP_US`,
  `iso14b_tag_stats_t`, the demos, `air14b`.

**Open for S4/S5/bench.** Harsh-combination reader-RX residual (S1),
`RF_TAG_ENV_TB_OFFSET` measurement and the ≤ 150 clk decoder budget (S5
m0sim), CHINA_II FWI 8 vs the 10 ms wait cap (§14.6).

**Verified at integration.**
- `tests/host/run.sh` (full): **42 PASS / 0 FAIL at r25 and 42 / 0 at r10**
  (+ `pio_check`, `gen_felica_des --check`; m0sim stage SKIP inside run.sh).
  Before the integration commit (merges only): 41 / 41. iso14b checks per
  ratio: codec 10893, integ 608, frame 6363, cmd 62666, picc 10514, china2
  24, pcd 4740; `fwtest_tag_14b_hal` 16503 (r25) / 16483 (r10), 13/13
  mutations caught.
- `./build.sh all` with `RF2040_FORCE_PIOASM_LITE=ON`: 10 ELFs (reader,
  tag, mf1, felica, tagfelica × 25/10), 0 compiler warnings (only the SDK's
  TinyUSB CMake notice), check_boot2 OK (BAUDR 4 at ÷25, 2 at ÷10),
  check_ramfunc OK (0 failures, 0 warnings) in all. No iso14b source is in
  the firmware build yet, so D-I.1 does not change any ELF.
- m0sim `check_budget.py --board both`: tag (ntag), mf1, tagfelica at r25
  and r10: **12/12 PASS each** (six runs).

### S4 as built (reader binding, tag engine, demos, build, air tests)

Files: `src/iso14b/iso14b_reader_rf.[ch]` (§10), `src/engine/iso14b_tag_engine.[ch]`
(§11), `src/app/demo_14b.[ch]` + `src/app/main.c` hooks (§12), `CMakeLists.txt`
(the nine 14B sources, `src/iso14b` on the include path, `RF2040_DEMO_14B` /
`RF2040_DEMO_TAG_14B`), `build.sh` (variants `iso14b`, `tag14b`), `README.md`;
tests `tests/host/air14b.[ch]`, `test_iso14b_pcd.c` (air cases),
`fwtest_iso14b_tag_engine.c`, `fwtest_iso14b_reader_rf.c` (+ a `gap5` build),
all registered in `tests/host/run.sh`. Small changes to earlier slices:
`iso14b_codec.[ch]` (D-S4.1), `iso14b_picc.[ch]` (D-S4.2).

**Deviations.**
- **[D-S4.1] `iso14b_tag_dec_hunting()` + `ISO14B_TAG_DEC_ST_HUNT` added to
  `iso14b_codec.h`** (always-inline; `iso14b_codec.c` static-asserts the
  value against its private `TD_HUNT`). The §11 rule "IRQs enabled while
  hunting" needs to know when the decoder is back in HUNT with no edge
  pending; the S1 decoder state was private.
- **[D-S4.2] `iso14b_picc_reset` is `RF_RAMFUNC`.** The engine calls it from
  the SRAM loop on a field gap (§11); S2 had it in flash, which
  check_ramfunc refuses.
- **CMake mutual exclusion** is the §12 rule plus `TAG_MF1`: `RF2040_DEMO_14B`
  or `RF2040_DEMO_TAG_14B` together with any other of TAG, FELICA,
  TAG_FELICA, 14B, TAG_14B or with TAG_MF1 is a `FATAL_ERROR`; the old
  TAG/FELICA rules are unchanged. `main.c` repeats it as an `#error`.

**Decisions the contract left open.**
- **[O-S4.1] ATQB window.** `wait_nfc == ISO14B_WAIT_ATQB` gives
  `FWT_ATQB (7680/fc) + frame(15 bytes)` whatever `rx_max` is (iso14b_pcd
  passes a 16-byte buffer); other waits `min(wait, ISO14B_RD_WAIT_CAP_NFC
  = 135600/fc = 10 ms) + frame(min(rx_max, 256))`, `frame(n) = (14 + 12 n +
  11) etu`; then clamped so that TX + delay + window ≤
  `RF_ENGINE_MAX_XFER_NFC` (RF_PARAM if TX + delay alone exceed it, which a
  ≤ 256-byte frame cannot: static assert). Pure inlines
  `iso14b_rd_frame_nfc / _window_nfc / _clamp_window` in the header, shared
  with air14b and the fwtest.
- **[O-S4.2] capture overflow** (the engine filled `ISO14B_RD_RX_WORDS`):
  the captured words are still decoded into the diag, the call returns
  `RF_OVERFLOW` with `*rx_len` 0 (precedence: engine status → no word /
  zero window → `RF_NORESP` → capture overflow → decode status; `*rx_len`
  is set for decode `RF_OK` and `RF_OVERFLOW` (= rx_max) only).
- **[O-S4.3] diag times** (`lock_nfc`, `sof_nfc`, `eof_nfc`) are 1/fc after
  T_end (the PCD EOF rise = end of the actions − 32/fc), 0 = not reached.
  `rx_delay` is `ISO14B_RD_DELAY_NFC` = TR0min − 32 − 128 = 864/fc from the
  end of the actions (static-asserted), so the capture opens 128/fc before
  T_end + TR0min.
- **[O-S4.4] ATQB cache.** Built at run start from `iso14b_picc_atqb()` +
  CRC_B: form 0 = the 12-byte ATQB (first 12 bytes + its own CRC), form 1 =
  the 13-byte one for a 4-byte-ProtInfo card. Picked by `ans.len` and used
  only if the bytes equal `ans.buf` (else encoded like any other answer),
  so a stale cache can never send wrong bytes.
- **[O-S4.5] `iso14b_tag_stats_t` gains `clock_catchups`** (the 32-bit
  clock re-anchored on the µs timer after an IRQ gap, as the FeliCa
  engine's D-S4.2).
- **[O-S4.6] time frames.** Env ticks since the meter's enable (decoder
  frame); the 16-bit time base unwrapped to 32 bits (`now_tick`, a copy of
  the FeliCa engine's); `e32` = counter value at env tick 0, from
  `rf_tag_env_rx_start()`'s e16 sign-extended against a fresh read;
  `start16 = (uint16_t)(e32 + t_tx)`. The env restart after every answer
  (and after an overrun, and every `ISO14B_TAG_IDLE_RESET_MS` = 1 s
  without a frame) is also the re-anchor; there is no separate time-base
  restart. `t_tx = t_eof_rise + TR0 (1152/fc)`, or now +
  `RF_TAG_TX_MIN_AHEAD_TICKS` if that has passed; dropped (`late`,
  `commit(false)`) past the deadline: ATQB (4096 − 64)/fc, other answers
  FWT(card FWI). Pure inlines `iso14b_tag_tx_tick / _deadline_ticks /
  _schedule` in the header, shared with air14b.
- **[O-S4.7] masked-frame bound.** A frame still being collected with
  IRQs masked after `ISO14B_TAG_MAX_FRAME_US` (12 ms: a 64-byte frame with
  the PCD's maximum 6-etu EGT is 9.9 ms) is dropped as `frame_err`.
- **[O-S4.8] demos.** Reader: field on, 20 ms guard, reader-tap
  calibration when `ISO14B_RECAL_MS` (2 s) has passed, WUPB N = 4 (AFI 00),
  ATTRIB of the first card, the raw `00 36 00 00 08` if Protocol_Type = 0,
  HLTB, then the prints (no UART between the frames of a round), field off
  for 500 ms. Tag: CHINA_II with the flash unique ID (static UID array,
  O-S2.5), PICC seed derived from the UID, engine in 2 s chunks with
  `rf_thresh_cal_tag_env_14b()` before each, stats summed and printed when
  they change.
- **check_ramfunc roots (tag14b):** `iso14b_tag_engine_run`,
  `rf_tag_tx_chip_at`, `iso14b_tag_dec_start/_edge/_idle/_result`,
  `iso14b_env_acc_init/_step`, `iso14b_picc_chips/_prepare/_commit/_reset`,
  `iso14b_crc_append`, `iso14b_crc_ok`, `rf_tag_env_rx_start/_pop/_overrun`,
  `rf_tag_chip_session_start`, `rf_tag_rx_level`, with `--flash-ok
  iso14b_china2_frame` (the `on_frame` hook is called through a pointer, so
  check_ramfunc only notes it; the flag documents the exception). iso14b:
  `rf_engine_reader_xfer` (the binding itself is flash).

**Tests.**
- `air14b.[ch]`: the §13 virtual air. Per transfer: `iso14b_pcd_encode` →
  `synth14b_actions_q` → tag env words (synth14b; jitter/drift from the
  config) → per card the engine-style feed of `iso14b_tag_dec_*` → CRC →
  `prepare`/`commit` → `iso14b_tag_schedule` → CRC_B → `iso14b_picc_chips`
  → the answers on the reader capture axis with the binding's own rules
  (delay, window, clamp), same-instant answers ORed (collision), cut at the
  window → synth14b reader env words → `iso14b_rx_decode` with the
  binding's precedence. `corrupt_answer` inverts one etu of chips (one
  bit's phase; a single flipped chip is tolerated by the decoder and is not
  a useful corruption).
- `test_iso14b_pcd.c` air cases, five comparator models (dense / sparse ×
  present = load on / off, and dense with ±1/fc duty skew, reader boundary
  jitter, tag jitter ±8 ticks and 300 ppm drift): 1..3 cards in distinct
  slots of N = 4; two cards in one slot + one alone (1 found, 1 collision);
  only colliding cards (RF_CRCERR); a damaged ATQB; CHINA_II + a generic
  card: ATTRIB (the wrong-PUPI card stays READY_DECL), the UID command
  (UID + 90 00), an unknown command (RF_NORESP), HLTB, REQB after HALT
  (only the other card), WUPB (both: collision). Every transfer: no early
  or cut answer, the tag decoder's EOF-rise error within 0..+3 ticks (±
  the jitter), first chip exactly TR0 after the decoded rise and ≥ (TR0min
  + 128/fc) after the true rise (less the tag-side jitter), the ATQB before
  (4096 − 64)/fc, inside the capture window. 6335 checks per ratio.
- `fwtest_iso14b_tag_engine.c`: the real engine against a mocked tag HAL
  (lazy env-meter model with an 8-deep FIFO and sticky overrun, comparator
  lows, time base / timer / IRQ mocks, chip TX mock that decodes TR1 / SOF /
  bytes / EOF / tail and checks CRC_B). TR0 exact within quantisation and
  never early; ATQB cache (both forms from their own buffers, other
  answers from the encoder buffer); slots N = 16; CRC errors / noise
  silent; slow `on_frame` hook (as soon as possible; past FWT(0) dropped;
  FWI 4 sent); env restart after TX with self-reception; field-gap reset;
  overrun restart; e16 anchor error ±1 tick; a 1 ms interrupt while
  hunting (clock catch-up); an interrupt held off through a frame and
  taken in the gap after an unanswered frame.
- `fwtest_iso14b_reader_rf.c`: the real binding against a mock
  `rf_engine_reader_xfer` that validates the descriptor, decodes the
  action list independently (SOF/char/EGT/EOF/one terminator unit, CRC_B
  by the bit-serial reference), runs `iso14b_picc` cards (or a forced
  answer), encodes with the reference chip encoder at TR0 (+ lateness)
  after T_end and synthesises the env words. Checks delay 864, the window
  rule over a wait × rx_max grid, the clamp with a 256-byte frame and
  FWT(14), the pure clamp edge cases, the status precedence (engine
  statuses, zero words, capture overflow with `*rx_len` 0, decode
  OVERFLOW with rx_max bytes, carrier-only → NORESP, CRC passed through),
  argument errors (nothing sent), the diag times against the placement,
  and the pcd flow (1..3 cards, collision slot, CHINA_II ATTRIB / UID /
  HLTB, REQB after HLTB → no word). Built also with
  `-DISO14B_ENV_GAP_NFC=5` (G ≠ G_eff).

**Mutation checks** (each must fail a test; run by hand on scratch copies,
ratio 25). Tag engine: no env restart after TX, no CRC check, no commit for
a NONE answer, TX start +1 tick, `commit(false)` after a sent answer, the
ATQB/other deadlines swapped, the 13-byte ATQB cache never used — all
caught (the last two only after `t_late` gained an FWI 4 pass and
`t_ext_atqb` an ATTRIB comparison). The explicit unmask after a dropped
frame is redundant with the "hunting → unmask" rule (equivalent mutant).
Reader binding: rx_delay + 32, capture overflow ignored, `*rx_len` not set
for a decode OVERFLOW, the requested gap replaced by G_eff (gap5 build) —
caught. Not caught: the decoder given G instead of G_eff in the gap5 build
(125 vs 124 clk: no decode difference), and "no word" not short-cut
(equivalent: an empty capture decodes to RF_NORESP anyway).

**Verified.**
- `tests/host/run.sh` (full): **45 PASS / 0 FAIL at r25 and 45 / 0 at r10**
  (+ `pio_check`, `gen_felica_des --check`; m0sim stage SKIP inside
  run.sh). New per ratio: `test_iso14b_pcd` 6335 checks (4740 before the air
  cases), `fwtest_iso14b_tag_engine` 427, `fwtest_iso14b_reader_rf` 561 (and
  561 in the gap5 build).
- `./build.sh all` with `RF2040_FORCE_PIOASM_LITE=ON`: 14 ELFs (reader, tag,
  mf1, felica, tagfelica, iso14b, tag14b × 25/10), 0 compiler warnings,
  check_boot2 OK in all 14, check_ramfunc OK (0 failures, 0 warnings) in
  all; tag14b walks 26 SRAM functions from the 19 roots.
- CMake: 14B + FELICA, TAG_14B + TAG, 14B + TAG_14B, 14B + TAG_MF1, TAG_14B +
  TAG_FELICA each stop at configure with the 14B exclusion error (fresh
  build dirs).
- m0sim `check_budget.py --board both` on the rebuilt tag (ntag), mf1 and
  tagfelica ELFs at r25 and r10: **12/12 PASS each** (six runs; the 14B
  sources are gc'd from those images).

**Open (S5 / bench).**
- m0sim for the 14B tag ELF (`--variant iso14b`, §13): TR0 on the real
  ELF, the decoder budget, `RF_TAG_ENV_TB_OFFSET` measurement, the
  IRQ-masked stretch. Not done in S4.
- IRQ-masked stretch: up to `ISO14B_TAG_MAX_FRAME_US` (12 ms) of frame
  collection + TR0 + a 64-byte answer (~6.6 ms) ≈ 19 ms worst case, above
  §11's ≈ 13 ms estimate (which assumed EGT 0). CHINA_II answers are ≤ 10
  bytes; a generic 64-byte answer to a max-EGT 64-byte frame is the corner.
- CHINA_II FWI 8 (77 ms) vs `ISO14B_RD_WAIT_CAP_NFC` 10 ms (§14.6): a card
  that really uses its FWT reads as RF_NORESP; an IRQ-enabled long wait is
  a follow-up.
- `on_frame` (`iso14b_china2_frame`) runs from flash inside the masked
  stretch (XIP latency on the TX path; m0sim S5 / bench).
- §14 bench gates (ASK index, reader-tap BPSK contrast, tag env threshold,
  TR0/TR1 against real readers, CHINA_II against real cards).

### S5 as built (m0sim 14B tag variant)

Files: `tools/m0sim/m0sim.py`, `tools/m0sim/check_budget.py`,
`tools/m0sim/README.md` ("ISO 14443B tag variant"), `tools/m0sim/run_all.sh`
and `tests/host/run.sh` (comments only: the m0sim stage takes ELFs and
detects the variant, so a `build-tag14b<R>` ELF in `RF2040_BUDGET_ELFS` runs
the 14B cases with no stage change), `src/iso14b/iso14b_codec.[ch]` (D-S5.1).
The earlier m0sim benches are unchanged: `TagPeriph` gains a PIO0 delegate
that is `None` (PIO0 = plain memory, as before) for every bench but the 14B
one.

**What runs.** `check_budget.py --variant iso14b` (detected from
`demo_14b_tag_run` + `iso14b_tag_engine_run`) runs the main.c init calls
(`iso14b_tag_engine_init` last), `demo_14b_set_id(uid)`, then
`demo_14b_tag_run(2000)` of the real ELF (`Iso14bBench`):
- **Air in.** `iso14b_pcd_lows`: the PCD frame as the tag ENV comparator's
  lows (logic 0 = low; SOF / EGT / EOF from `--pcd`), with optional
  comparator fall / rise delays and a seeded jitter ≤ the rise delay.
- **PIO0 SM2 env meter.** `EnvMeter`, an event model of `rf_rx_env.pio` at
  ÷`RF_TAG_ENV_CLKDIV`: START / END words with the real word formula, the
  2-clk synchroniser, an 8-deep joined RX FIFO, `push noblock` + RXSTALL.
  `Pio0Env` models the registers `rf_tag_env_rx_*` uses and checks every
  enable (X0, OSR = g, PC on `idle` of a loaded copy of the program, integer
  CLKDIV R/5, JMP pin = the board's tag-RX pin, CLKDIV_RESTART).
- **PIO1 SM2 chip TX.** `TxSmFelica` with 8-cycle chips (`RF_TX_CHIP_CYCLES`
  / `_LEAD_CYCLES` from the generated header: 8 / 0), autopull 32, a stall
  holds the level.
- **Air out.** The pin sampled mid-chip from the first pull, decoded by
  `iso14b_picc_decode` (Python, from §2.2 / §7.1; independent of
  `iso14b_picc_chips`).
- **Script** (§13 list): REQB, WUPB, REQB N=16 until a slot > 1 is drawn, a
  Slot-MARKER of another slot (silent) + back to back the drawn one, ATTRIB,
  raw `00 36 00 00 08`, an unknown command (silent), the UID command with a
  bad CRC (silent) + back to back the good one, HLTB TR2 after that answer,
  REQB in HALT (silent), WUPB with a bad CRC (silent) + back to back WUPB,
  REQB with b5 (extended ATQB; CHINA_II stays 12 bytes). 15 frames, 9
  answers (5 ATQB) per case.
- Cases: 2 PCD shapes (`10/2/0/10`: ISO minimum SOF/EOF on ideal air;
  `11/3/1/11/3/8/2`: ISO maximum SOF/EOF, PCD EGT 1 etu, comparator fall
  3/fc, rise 8/fc, ±2/fc jitter) × 2 UIDs × 2 boards + 4 board-ID cases = 12
  per ELF.

**Assertions** (T_end = the PCD EOF rise on ideal air): ATQB first chip in
[T_end + 1024/fc, T_end + 4096/fc], other answers in [T_end + 1024/fc,
T_end + FWT(FWI 8)], never early, for 10- and 11-etu EOFs; every first chip
on schedule (O-S5.4); TR1 / SOF0 / SOF1 / EGT / EOF chip counts = the §2.3
defaults, every bit constant for 1 etu on the grid of the first start bit
(reversals only there), chip 0 load on, ≥ TAIL load-off chips and load off
at the SM2 disable, no SM2 underrun / overflow; bytes = the oracle's and
CRC_B good; silent frames silent; engine counters exact; no env-FIFO overrun
(RXSTALL or a dropped word); pause meter (PIO1 SM0) and 14A TX (SM1) never
enabled; one env start per answer + 1, every env arm right; e16 within ±4
ticks; every IRQ-masked stretch ≤ the frames + answers it overlaps + 20 µs;
at 10·fc `iso14b_tag_dec_edge` / `_idle` ≤ 150 clk per call (§6.3).

**Deviation.**
- **[D-S5.1] `iso14b_tag_dec_idle` returns right after confirming a pending
  edge** (S1 code, `iso14b_codec.c`; header note). Measured on the real ELF
  before the change: `_idle` up to **187 clk** per call (confirm + one
  character sample in the same call: 177..187; the 10th sample storing the
  byte: 163), above the §6.3 budget of 150 at 10·fc; `_edge` 123,
  `iso14b_env_acc_step` 35 (clk are ratio-independent: SRAM code, no wait
  states). The samples and timeouts after the confirmed edge are now
  resolved by the next call (`_idle` or `_edge`; both advance with the new
  level from `t_pend` on, so the decode is identical one call later; the
  engine calls `_idle` continuously while the FIFO is empty). With the work
  split, GCC also keeps fewer callee-saved registers live: `_idle` ≤ **146
  clk**, `_edge` ≤ 123, `acc_step` ≤ 35, at both ratios. The margin (4 clk)
  is codegen-sensitive; m0sim gates it. Host tests unchanged (codec 10893,
  integ 608, pcd 6335, fwtest_iso14b_tag_engine 427 checks per ratio, all
  pass); `tag14b` is the only image that contains the decoder.

**Decisions.**
- **[O-S5.1] env-meter model.** An event model (not an instruction-level
  PIO run, for speed), cross-checked in `check_budget.py --selftest`
  word for word and push tick for push tick against `tests/host/pio_sim.py`
  executing the real `rf_rx_env` words (assembled by `pioasm_lite.py`) at
  ÷5 and ÷2: 24 random traces per divider (lows of 1..11 etu, dips and highs
  around G_eff, any clk phase), 400 words identical. CLKDIV_RESTART puts env
  tick 0 1..div clk after the enable store; the model runs the latest
  (a = div), and the e16 check is evaluated for every a in 1..div.
- **[O-S5.2] oracle.** `Iso14bCardOracle` = `iso14b_picc_prepare/_commit` of
  the same ELF on a second unicorn core (card built as `tag_setup` builds
  it: `iso14b_china2_card` + `iso14b_picc_init` with the demo's UID seed
  rule), plus the CHINA_II facts of §9.3 checked independently (ATQB `50
  00000000 D103860C 008080`, ATTRIB answer `00`, HLTB `00`, UID + `90 00`),
  a Python CRC_B (§3 vectors in the self-test) and the Python BPSK decoder.
  The PICC state machine itself is host-tested (S2).
- **[O-S5.3] back to back.** After a silent frame the next SOF falls 1 etu
  (128/fc) after its EOF rise; after an answer, TR2 min (1792/fc,
  [std-check]) after the answer's EOF end.
- **[O-S5.4] on schedule.** First chip − T_end − TR0 (1152/fc) − the
  comparator rise delay within −(jitter + 1) .. +(jitter + 8)/fc. An answer
  that took the `now + ISO14B_TAG_TX_AHEAD_TICKS` fallback (CPU late, §2.4)
  fails it: this is the "m0sim proves it" for the cached ATQB.
- **[O-S5.5] IRQ-masked bound** is relative (frames + answers overlapped +
  20 µs: the TX epilogue). The CHINA_II script's frames are ≤ 11 bytes and
  answers ≤ 12, so the S4 worst case (≈ 19 ms: a 64-byte answer to a
  max-EGT 64-byte frame) is not exercised.
- **[O-S5.6] decoder budget gate** at 10·fc only (§6.3), for `_edge` and
  `_idle`; `iso14b_env_acc_step` and the 25·fc figures are reported. Also
  reported: the env FIFO high-water mark and the longest visible → popped
  wait of a word.

**Measured** (all 16 14B cases, r25 / r10, both boards, identical per board):

| | 25·fc | 10·fc |
|---|---|---|
| TR0, ideal air (first chip − EOF rise) | 1152.4 .. 1153.3/fc | 1153.2 .. 1154.8/fc |
| TR0, slow comparator (rise 8 ± 2/fc) | 1159.5 .. 1163.2/fc | 1160.4 .. 1164.4/fc |
| EOF rise → `rf_tag_tx_chip_at`: ATQB / other | ≤ 5.7 / ≤ 15.7 µs | ≤ 8.1 / ≤ 36.3 µs |
| slack to TR0 (85 µs) | ≥ 69.3 µs | ≥ 48.6 µs |
| e16 − counter at env tick 0 (all lags) | −1 .. +1 tick | 0 .. +1 tick |
| `_idle` / `_edge` / `acc_step` max (clk) | 146 / 123 / 35 | 146 / 123 / 35 |
| env FIFO high-water; longest word wait | 1 of 8; 13.9 µs | 1 of 8; 32.1 µs |
| longest IRQ-masked stretch; excess | 2.52 ms; 1.27 µs | 2.52 ms; 3.18 µs |

- The "other" CPU maximum is the CHINA_II UID answer: `on_frame`
  (`iso14b_china2_frame`) runs from flash (cold XIP per session in the
  model) and its 12-byte answer is encoded after the EOF; this closes the
  S4 open item on its XIP latency for this personality (48.6 µs of TR0
  left at 10·fc). A longer flash hook still cannot send early: past TR0 the
  answer takes the fallback, legal up to FWT.
- The word wait is the EOF-rise START waiting while CRC / prepare / encode
  run; harmless (event times are in the words, TR0 is exact).
- **`RF_TAG_ENV_TB_OFFSET`** (O-S3-1, provisional until measured): the
  firmware's e16 is within ±1 tick of the modelled counter at env tick 0 at
  both ratios for every tick-0 lag, as S3 derived. Not included (constant
  for every event, and not modelled): the comparator delay.
- Engine stats per case: frames 15, crc_err 2, frame_err 0, answered 9,
  atqb 5, ignored 4, late 0, rx_overrun 0, field_resets 0, clock_catchups 9
  (one per answer: the masked TX outlasts `ISO14B_TAG_CLOCK_STALE_US`, so
  the next clock read re-anchors on the µs timer, as in FeliCa).

**Mutation checks** (scratch copies of the firmware, `tag14b` at 10·fc,
one case each; every mutant fails m0sim): TX 256/fc early (EARLY + off
schedule); TX 16/fc late (off schedule); TR1 194 chips (chip count); no env
restart after TX (env start count); D-S5.1 reverted (`_idle` 187 clk > 150);
one answer bit flipped after the CRC (CRC_B + oracle); the CRC check
bypassed (silent frames answered, the following frames unanswered); the env
enable without CLKDIV_RESTART (env arm, every start). The last one first
exposed a model gap in the WIP `Pio0Env`: the SET-alias writes left the
self-clearing SM_RESTART / CLKDIV_RESTART strobes in the modelled CTRL, so
every enable after the first inherited a stale CLKDIV_RESTART; the model
now keeps only the enable bits in CTRL after each write.

**Verified.**
- `check_budget.py --selftest`: PASS (incl. CRC_B vectors, 14B PCD lows,
  the reference BPSK decoder, the env-meter cross-check).
- m0sim `--board both`, `build.sh all` ELFs: tag (ntag), mf1, tagfelica
  (felica) and tag14b (iso14b) at r25 and r10: **12/12 PASS each** (eight
  runs).
- `./build.sh all` (`RF2040_FORCE_PIOASM_LITE=ON`): 14 ELFs, 0 compiler
  warnings, check_boot2 OK in all, check_ramfunc OK (0 failures, 0
  warnings) in all.
- `tests/host/run.sh`: **45 PASS / 0 FAIL at r25 and 45 / 0 at r10** (+
  `pio_check`, `gen_felica_des --check`), unchanged counts per test; with
  `RF2040_BUDGET_ELFS` = the two tag14b ELFs (and `M0SIM_PYTHON` = the
  m0sim venv) the m0sim stage runs the 14B variant per board: 4 × `PASS
  r<R> <board> m0sim budget` (8 cases + the board-ID probe each).

**Open (bench / later).**
- Not modelled for 14B: field gaps (host-tested), raised IRQs (traced only;
  catch-up host-tested), reader clock drift, the comparator's analogue
  behaviour beyond fixed delays + jitter, self-reception of the tag's own
  load modulation at its env comparator (the engine restarts the env meter
  after every answer), the 14B threshold calibration (stubbed), `-D`
  overrides of the 14B constants (the tool reads the source defaults).
- An env word storm beyond the loop's service rate (noise) is not
  exercised; the overrun → restart path is host-tested
  (fwtest_iso14b_tag_engine.c).
- The S4 IRQ-masked worst case (≈ 19 ms) needs a personality with 64-byte
  answers; none ships.
- §14 bench gates unchanged.

### Review fixes (S4/S5 review, five findings)

Files: `src/engine/iso14b_tag_engine.h` (D-RF.1), `src/iso14b/iso14b_codec.c`
(D-RF.2), `tests/host/fwtest_iso14b_tag_engine.c`, `tests/host/test_iso14b_codec.c`,
`tests/host/run.sh` (D-RF.3), `README.md`. Every finding was reproduced first;
the new tests were written before the fixes and failed on the old code where a
fix was made.

**Deviations.**
- **[D-RF.1] `ISO14B_FIELD_GAP_US` 2000 (was 5000, copied from
  `FELICA_FIELD_GAP_US`; §11 said 5000).** Finding: a minimum-length ISO 14443-3
  reset (field off for 5 ms) was missed. The comparator is low for less than the
  field-off time (it falls after the tank decays and rises with the field), and the
  low's first fall masks the IRQs while the decoder hunts an SOF (up to 11.5 etu,
  not sampled). So the engine's "low at every idle sample for > 5000 µs" test never
  fired, and the PICC stayed ACTIVE or HALT. The 14B PICC answers REQB only in
  IDLE/READY_* (and WUPB in HALT), so after a standard reset + REQB the emulated
  card stayed mute. FeliCa has no HALT/ACTIVE gating, and its value is unchanged.
  Reproduced: the new `t_field_gap` (a 5.0 ms low in ACTIVE and in HALT, then REQB)
  failed with 0 field resets and no ATQB at both ratios. Fixed: 2000 µs is twice
  the masked SOF window plus margin below the visible low of a 5 ms reset, and far
  above any in-frame low (≤ 11 etu ≈ 104 µs, masked anyway). A static assert keeps
  any `-D` override within 1000..4500 µs. `t_field_gap` also checks that a low of
  half the limit does not reset (ACTIVE kept, UID answered).
- **[D-RF.2] Tag decoder GAP timeout `>=` (S1 code, `td_advance`).** Found while
  writing the finding-3 EGT sweep. `td_advance` raised the GAP ERR for
  `x − t_ref > egt_lim`, but `td_transition` accepts a fall only for
  `dt ≤ egt_lim`. A fall at exactly `t_ref + egt_lim + 1` therefore passed its own
  `_edge` call (`td_advance(t − 1)`: `egt_lim` is not `> egt_lim`) and raised the
  ERR only when it was confirmed, in a later `_idle` call. The engine re-feeds only
  an ERR returned for a fall, so the frame that fall starts was lost (one tick in
  every 4 for a 1-character frame; reproduced: the WUPB after an EGT of
  `egt_lim + 1` tick went unanswered at both ratios). With `>=`, a known high
  through `t_ref + egt_lim` is ERR (any later fall is ≥ `egt_lim + 1`, which the
  transition refuses), so the three places use one limit. The PCD's accepted EGT is
  unchanged (`dt ≤ egt_lim`). New unit test `test_iso14b_codec.c`
  `test_tag_egt_edge`: a fall at the limit starts a character; at the limit + 1 it
  is ERR on its own `_edge` call; `_idle` gives ERR once the high is known through
  the limit (both fail with `>`).
- **[D-RF.3] `run.sh` m0sim stage runs `check_budget.py --selftest` once before
  the ELF loop** (FAIL on a non-zero exit, SKIP on 3), as `tools/m0sim/run_all.sh`
  already did. Finding 5: the 14B `EnvMeter` is a hand-written model whose only
  check against the real `rf_rx_env.pio` words (`env_meter_crosscheck`) ran only in
  the selftest, so run.sh's budget stage could pass on a stale model. Shown: a
  scratch copy with `nop [1]` on the START-from-sample-B path (the `RF_RX_ENV_*`
  constants unchanged) fails the selftest ("word 0 differs"). The stage only runs
  when `RF2040_BUDGET_ELFS` is set, like the ELF runs.

**Findings fixed by tests only (no firmware change).**
- **Finding 3 (major): malformed frames untested.** Confirmed: the engine's
  `ISO14B_DEC_ERR` branch and the `len < 3` drop were never reached (the old
  "SOF without characters" case only goes SOF_HI → HUNT; m0sim requires
  `frame_err` 0, and air14b handles ERR itself). New `t_frame_errors`:
  (a) a bad stop bit; (c) a well-formed 2-byte frame; (d) an ATTRIB whose EOF low
  lasts 13 etu with its answer pending (`commit(false)`: no TX, `late` unchanged,
  the PICC stays READY_DECL so the UID command after it is ignored, then a good
  ATTRIB is answered → ACTIVE); (b, c, e) an EGT sweep of 37 one-tick steps around
  the decoder's GAP limit after a 1-character frame, followed by a WUPB and a second
  WUPB. For each step the test replays the pushed env words through the firmware's
  own `iso14b_env_acc` to get the decoder's gap g2 exactly. g2 ≤ `egt_lim`: the
  WUPB's SOF is a character → EOF with 1 byte → `frame_err`, that WUPB lost.
  g2 > `egt_lim`: ERR, the WUPB answered on TR0. The sweep must contain steps with
  g2 in `egt_lim + 1..3` (the ERR can only come from the fall itself: the re-feed
  path). An interrupt due inside the re-fed SOF must be held off until the ATQB
  is sent. Every case checks the exact frames / `frame_err` / answered / late
  counts, no TX for the bad frame, and the next frame on TR0 (`check_tx`). The old
  "SOF without characters" comment now says what it is (a bare SOF, no frame);
  that case now asserts frames == 2, `frame_err` 0, field_resets 0.
- **Finding 4: idle re-anchor and clock loss untested.** New
  `t_long_idle_and_clock_loss`: 2.5 s with no frame → exactly 2 idle env restarts
  (`2500 / ISO14B_TAG_IDLE_RESET_MS`), no session restart, then a WUPB on TR0;
  a 250 ms interrupt while hunting (> `ISO14B_TAG_CLOCK_MAX_US`) → one session
  restart (`g_sess_starts` 2, env starts 3), the next WUPB on TR0, nothing late.
- **Finding 2: README.** The host-test paragraph names `fwtest_iso14b_tag_engine`,
  `fwtest_iso14b_reader_rf` (+ gap5) and `test_tag_14b_hal.py`. The "no host test
  executes the SDK-dependent HAL" sentence now excludes the four tag.c functions
  that test_tag_14b_hal runs; `rf_tag_env_rx_start` and the session start are
  still m0sim-only. The m0sim paragraph mentions the selftest that run.sh now runs.

**Mutation checks** (scratch copies, `fwtest_iso14b_tag_engine` at r25 and r10;
each must fail):

| mutant | result |
|---|---|
| TE2: no idle env restart (`if (0 && ...)`) | caught (long idle: env starts) |
| TE4: no re-feed of the ERR fall | caught (sweep: WUPB after g2 = egt_lim + 1, + 9 unanswered) |
| TE19: `clk_bad` never set | caught (clock loss: restart count, answer) |
| TE21: no `dec_restart()` after ERR | caught (every later frame unanswered) |
| TE22: trap in the ERR branch | caught (trap) |
| TE23: trap on the `len < 3` drop | caught (trap) |
| ERR branch `commit(true)` | caught (long EOF: state ACTIVE, UID answered) |
| ERR branch without `frame_err++` | caught |
| `len < 3` without `frame_err++` | caught |
| ERR branch unmasks also after a fall ERR | caught (interrupt not held off) |
| D-RF.2 reverted (`>`) | caught (fwtest sweep g2 = 4801; codec `test_tag_egt_edge`) |
| `ISO14B_FIELD_GAP_US` 5000 (the old value) | caught (`t_field_gap`) |

**Verified.**
- `fwtest_iso14b_tag_engine`: **1624 checks at r25, 1615 at r10** (427 before;
  the sweep's check count depends on the ratio's quantisation), 0 failures.
  `test_iso14b_codec`: 10913 checks per ratio (10893 before), 0 failures.
- `tests/host/run.sh` (full): **45 PASS / 0 FAIL at r25 and 45 / 0 at r10** (+
  `pio_check`, `gen_felica_des --check`). With `RF2040_BUDGET_ELFS` = the two tag14b
  ELFs, the m0sim stage prints `PASS m0sim selftest` before the ELF runs.
- `./build.sh all` (`RF2040_FORCE_PIOASM_LITE=ON`): 14 ELFs, 0 compiler warnings,
  check_boot2 OK and check_ramfunc OK (0 failures, 0 warnings) in all 14.
- m0sim `check_budget.py --board both`: tag (ntag), mf1, tagfelica and tag14b at
  r25 and r10, **12/12 PASS each** (eight runs). The tag14b decoder after D-RF.2:
  `_idle` ≤ 146, `_edge` ≤ 123, `acc_step` ≤ 35 clk (unchanged; budget 150 at
  10·fc).

**Open.**
- The 2000 µs field-gap limit is a host-side choice. The comparator's real low
  time for a 5 ms field-off (tank decay, envelope filter, threshold) is a bench
  item (§14). If the bench shows a short field-off of < 2 ms that does not reset
  real cards, the limit may need retuning.
- FeliCa keeps `FELICA_FIELD_GAP_US` 5000. FeliCa has no HALT/ACTIVE gating, so
  a missed reset costs little there. It is not changed on this branch.
- m0sim still requires `frame_err` 0 (its script has no malformed frames). The
  malformed-frame paths are host-tested only.

### O-S1.8 spike window (fixed from the 15693 S4 probe)

Branch `iso15693`, slice S4 (docs/m2c-iso15693-design.md §15 S4), commit
1837941. The 15693 contract's S1 found that its tag decoder's spike filter
(O-S1.8 there, same design as here) missed short highs because the env
meter can report a one-sample high's fall **before** its rise: START (the
rise) is quantised 0..3 ticks late and END − G_eff (the fall) 0..3 ticks
early, so `t − t_pend` is negative and the unsigned compare
`(uint32_t)(t − t_pend) < spike` was false. The S4 task asked to probe
the 14B decoder for the same hole and, only if it mis-decodes, to fix it
here (an exception to the 15693 work's C2 rule "no 14B source change
unless unavoidable").

**Probe** (scratch program, the real `iso14b_codec.c` and the
`synth14b` tag env words through `iso14b_env_acc`, 400 runs per cell,
r25): a single high of 1..6 ticks injected into a long low.
- SOF low: 160 / 142 / 104 / 60 / 99 / 92 failures of 400 for high
  lengths 1..6 (the SOF is lost or mis-timed).
- EOF low: 11 / 7 / 6 / 11 / 5 / 6 of 400.
- Injected (rise r, fall r − k) pairs: ≈ 380/400 failures in the SOF low,
  ≈ 25/400 in the EOF low, and 150 early DONEs (the EOF rise reported
  before the true rise; the PICC answer is timed TR0 from it, so it would
  start early).
That is a real mis-decode on noise the bench can produce (a ringing
comparator inside a 10 % ASK low), so the fix is unavoidable.

**Fix** (`iso14b_tag_dec_edge`, the only change to 14B code): an edge
cancels the pending one when `t − t_pend` is in −16 .. spike − 1
(`(uint32_t)(t − t_pend + 16u) < spike + 16u`), as 15693's O-S1.8; the
cancel path then calls `td_advance(d, t − 1u)`, which is monotone (a
no-op when `t` is before the pending edge). A genuine opposite edge more
than 16 ticks before a pending one cannot happen (the decoder sees edges
in push order; the meter's reorder is at most 6 ticks). The header
comment of `iso14b_tag_dec_edge` says so.

**Regression test** `test_tag_spikes_backward` in `test_iso14b_codec.c`
(`bk_feed` helper): 1440 runs, synth highs of 1..6 ticks plus injected
backward (rise r, fall r − k) pairs over the SOF low, a `00` byte and the
EOF low; each run must decode the frame exactly with the true EOF rise.
The old compare fails 305/1440 runs (22 early DONEs), the fix 0.
`test_iso14b_codec`: 13794 checks per ratio (10913 before), 0 failures.

**Re-verified after the fix.** `fwtest_iso14b_tag_engine`,
`fwtest_iso14b_reader_rf` (+ gap5), `test_iso14b_integ` (`air14b`) and the rest of the
host suite PASS at r25 and r10. `./build.sh all` (18 ELFs on that branch):
0 warnings, check_boot2 / check_ramfunc OK. m0sim `--board both`: tag14b
PASS at r25 and r10 (r10: decoder `_edge` ≤ 122, `_idle` ≤ 146,
`acc_step` ≤ 35 clk, budget 150), and tag / mf1 / tagfelica PASS.
