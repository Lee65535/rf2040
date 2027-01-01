# rf2040 M2c design — ISO/IEC 15693 (reader + tag)

Scope: ISO/IEC 15693-2/-3, VCD → VICC
1-of-4 (reader and tag) and 1-of-256 (tag RX only), VICC → VCD single
subcarrier fc/32 at the high data rate (reader and tag) and the low data
rate (tag TX only) (FR-15693-1, BEH-15693 §8):

- **Reader:** 1- and 16-slot Inventory with mask recursion on collisions,
  Stay quiet, Select, Reset to ready, Get system information, Read single /
  multiple (chunked), Write single (option flag 0 and 1), Lock block, raw
  CRC-checked exchange. Always 100 % ASK, 1-of-4, request flags base 0x02.
- **Tag:** a VICC state machine (READY / QUIET / SELECTED) with a card image
  and one personality: a generic "ICODE SLIX-like" card, 28 blocks × 4 B,
  UID `E0 04 01 …` from the flash unique ID, DSFID/AFI with lock bits,
  per-block lock bits, and the commands 01, 02, 20–2C.

**Not in this slice:**
- Dual subcarrier (fc/32 + fc/28, D6 / TBD-B6). The tag stays silent on a
  request with Sub-carrier_flag = 1 and counts it; the reader never sets it.
- Reader 1-of-256 TX and reader low-data-rate RX (64 words per bit).
  1-of-256 TX is 1536 + 65536·n /fc: a request of n ≤ 9 wire bytes plus a
  12-byte answer window fits the 678000/fc engine cap (1-slot inventory,
  n = 5: 386848/fc, 28.5 ms), every addressed request (n ≥ 12) does not
  (§2.4). The 1-of-256 **encoder** exists for the synthesiser (and an
  optional bench loopback, O-C.7).
- Reader 10 % ASK as a conformant mode: the existing CC pair is 9.9 % at
  25·fc (§4.3). It is a build option, bench-gated.
- Custom/proprietary commands (0xA0–0xDF: NXP EAS, passwords, privacy,
  signature), extended commands (0x30+) and protocol extension (> 256 blocks).

App file records use `ISO15/ISO15.BIN` with 512 bytes per record. See the [file table](m3-design.md#64-usb-cdc-usb_cdcc).

**Gates.** Bench gates are §14. Everything else is verified on the host at
both clock ratios: a virtual-air test (`tests/host/air15693.[ch]`), PIO
cycle simulation of the reused programs at their new dividers, fwtests of
the engine and binding against mocked HAL, and an m0sim run of the real tag
ELF at both ratios and on both boards (S5).

**Both clock ratios (clk-ratio-design.md).** Every time constant is in 1/fc
("nfc") or tag ticks (5 per 1/fc), converted with `rf_ratio.h` macros. Pins
come only from `rf_board`. Sections 2, 4–7 and 11 use the same time base.

## 0. Provenance (D9, D11) and lead decisions

There is no usable donor. FeLeeCa (owner code, D11) has 15693 only as a
reader wrapper over ST RFAL (`lib/rfal/…/rfal_iso15693_2.c`, `rfal_nfcv.c`,
SLA0051): **nothing from RFAL**, not even the CRC. Owner code usable as
facts only (no RFAL types or macro names): the Get System Information
parse (`firmware/src/host.c` `v_sysinfo`), UID byte order helpers, and the
fake-VICC test sketch (`tests/test_nfc_poller.c`) as a behavioural model for
host tests. No Proxmark3, Flipper, libnfc or MFOC (GPL). Everything else is
written from ISO/IEC 15693-2/-3 as recalled; every recalled detail that is
unverified is marked **[std-check]** and the most defensible value
is chosen.

**Lead decisions (binding).**
- **L1 clock ratios.** `RF_SYS_PER_FC` 25 and 10; all constants via
  `rf_ratio.h`; tag time in ticks (`RF_SYS_PER_TAG_TICK` clk each).
- **L2 slices.** S1 pure PHY codec + `synth15693` + tests; S2 pure protocol
  (frame + CRC reuse, `_cmd`, `_vicc`, personality, `_vcd`); S3 HAL (chip length);
  S4 reader binding, tag engine, demos, build, `air15693`, fwtests, README;
  S5 m0sim `--variant iso15693`.
- **L3 ordering.** The 15693 branch starts from `main` **after** `iso14b`
  (S4 + S5) merges: it reuses the 14B tag env RX (PIO0 SM2), chip TX
  (PIO1 SM2), `rf_tag_chip_session_start()`, and S5's m0sim PIO0-SM2 env
  and SM2 chip models.
- **L4 reader TX.** 100 % ASK OOK actions, `unit_nfc` 32, 1-of-4 only
  (1-of-256 fits the engine cap only for requests ≤ 9 wire bytes, §2.4).
- **L5 reader RX.** `rf_rx_env` on PIO0 SM1, START-count decoder on the
  32/fc subcarrier grid, polarity-agnostic, single subcarrier high rate;
  long answers are split by the VCD.
- **L6 tag RX.** The 14B env instance on PIO0 SM2; t1 is referenced to the
  EOF pause **rise** (a START word); 10 % and 100 % ASK on one path.
- **L7 tag TX.** `rf_tx_chip` on PIO1 SM2 with 16/fc chips (SM2 divider
  doubled), one subcarrier period = 2 chips; a chip-length HAL parameter
  that leaves 14B behaviour and codegen unchanged.
- **L8 PIO budget.** Zero new PIO instructions: PIO0 25/32, PIO1 31/32.

**Decisions taken in this contract (D6-bis and others).**
- **C1 VICC rate/coding support (D6-bis).** The tag decodes 1-of-4 **and**
  1-of-256, answers at the high **and** low data rate, single subcarrier
  only. Sub-carrier_flag = 1 → the **answer** is suppressed
  (`stats.dual_sub++`); effects that need no answer still apply (§9.2).
  (ISO requires a VICC to support all four **[std-check]**; dual subcarrier
  stays behind D6.)
- **C2 CRC.** **Reuse** `iso14b_crc` / `_crc_append` / `_crc_ok`
  (`iso14b_frame.c`, already RF_RAMFUNC and built into every image); no new
  file, no 14B source or codegen change (§3.1).
- **Env accumulator.** Header-only `src/proto/rf_env_acc.h`
  (`static inline __attribute__((always_inline))`, §5.2); the 14B
  accumulator is not touched.
- **C4 tag threshold.** The pause-style probe `rf_thresh_cal_tag_env()`
  (≥ 50 % high), unchanged (§8).
- **C5 tag IRQ policy.** IRQs enabled during RX with RXSTALL overrun
  detection; "now" read before every pop; masked from EOF detection to TX
  end only (§11). Clock: STALE 400 µs catch-up / MAX 200 ms restart pair
  (as FeliCa and 14B S4).
- **C5b tag env gap.** `ISO15693_TAG_ENV_GAP_TICKS` 200 (g 47): another
  VICC's fc/32 load modulation (80-tick dips) produces no words (§6.1).
- **C6 tag answer caps.** `ISO15693_VICC_TX_MAX` 160 B (high rate) and
  `ISO15693_VICC_TX_MAX_LOW` 38 B (low rate), payload without CRC; longer
  answers become error 0x0F (§9.2). Answer buffer and S1 wire caps are
  `TX_MAX + 2` (CRC) = 162 / 40 B.
- **C7 HAL chip length.** `rf_tag_chip_init_ex(chip_nfc)` +
  `rf_tag_tx_chip16_at()`; `rf_tag_chip_init()` and `rf_tag_tx_chip_at()`
  byte-identical (§7.2).
- **C8 1-of-256 tolerance.** Position-dependent: `tol256` 280 ticks where
  EOF can be confused (round(pos/640) ≤ 3), nearest-odd slot with
  `tol256_far` 560 beyond; both hold to ≈ 840 ppm, ISO allows ±516 ppm
  (§6.3). No rate tracker.

**Wire format and timing**
1. **§8.1 SOF row.** "pause + 384/fc + 128/fc + pause + 256/fc" is the right
   total but splits the carrier oddly. Write it as: pause 0–128, carrier
   128–640 (512/fc), pause 640–768, carrier 768–1024 (256/fc); data symbols
   start at SOF start + 1024/fc. Pauses are given at 128/fc nominal.
2. **§8.1 1-of-256 is missing** (a VICC must decode it **[std-check]**):
   one byte = 256 positions of 256/fc (65536/fc, 4.833 ms); value k → pause
   starting at 256·k + 128/fc. SOF: pause, 768/fc carrier, pause at
   896/fc, data at SOF start + 1024/fc **[std-check]**. EOF as 1-of-4.
3. **§8.1 10 % ASK.** Same coding; modulation index 10–30 % **[std-check]**;
   the table title "100 % ASK" applies to the pause shape only.
4. **§8.2 is high rate, single subcarrier only.** Low data rate = every
   duration × 4 (bit 2048/fc, SOF = EOF 8192/fc, 6.62 kbps). Request flag
   b1 = Sub-carrier_flag, b2 = Data_rate_flag (1 = high).
5. **BEH-15693-2 units.** "512/Fs & 508/Fs" should read: dual subcarrier
   fs1 = fc/32, fs2 = fc/28; logic 0 = 8 pulses fs1 + 9 pulses fs2 =
   256 + 252 = **508/fc** vs 512/fc single-subcarrier bit **[std-check]**.
   (RFConfig 0x000C also equals Mode tag-type TagIt 0x000C; different
   registers, noted only.)
6. **§8.3 t1 reference.** From the **rising edge** of the VCD EOF pause to
   the start of the VICC SOF (whose first 768/fc are unmodulated)
   **[std-check]**.
7. **§8.3 t2.** "4192/fc after previous EOF" is measured from the end of
   the **VICC response** EOF to the next VCD SOF or EOF **[std-check]**.
   Add **t3** (no answer in the slot): the VCD waits ≥ t1max + t_SOF =
   4384 + 2048 = 6432/fc (high rate), 12576/fc (low rate) before the next
   EOF **[std-check]**.
8. **§8.3 writes.** Option flag 0: the answer comes ≤ 20 ms after the EOF
   (t1 + k·4096/fc **[std-check]**). Option flag 1: the VICC answers only
   to the next lone VCD EOF, t1 after it **[std-check]**.
9. **CRC.** ISO/IEC 13239 = CRC-16/X-25 (refl. 0x8408, init FFFF, xorout
   FFFF), **low byte first** on the air, identical to CRC_B (§7.3).
10. **UID order.** On the air LSB first: uid[0] … uid[5], uid[6] = IC
    manufacturer code, uid[7] = 0xE0; printed MSB first.
11. **Geometries.** "(28+4)×4" etc. in FR-15693-1/behaviors hide system
    blocks; the `ISO15693/*.BIN` layout is unspecified (M3 open point).
12. **BEH-15693-1 (188.8 µs = 2560/fc callback budget)** is the reference's
    constraint; rf2040's tag budget is t1 − TX lead (§2.5).

**Revision notes (rev 1, after the standard and feasibility critics).**
- Std 1 / Feas 9: 1-of-256 position-dependent tolerance (C8, §6.3):
  `tol256` 280 for round(pos/640) ≤ 3, nearest-odd slot with
  `tol256_far` 560 beyond; holds to ≈ 840 ppm (ISO ±516 ppm); O-C.2
  closed, §13 test is "±516 ppm passes". Feas 9's tol256 = 300 is not
  taken (superseded).
- Std 2: `inv_low` in `iso15693_vicc_t`; `prepare_eof` uses it; S2 test.
- Std 3: option flag 1 → every answer ON_EOF, errors included; VCD sends
  the option-1 request with a T1 window (`rx_max` 4), `01 xx` → `RF_NAK`.
- Std 4: b5/b6 parsed by Inventory_flag b3; b3 = 1 with cmd ≠ 01 →
  silent (no `on_custom`), cmd 01 with b3 = 0 → silent.
- Std 5 / 5b: block counts are count − 1 on the air, 16-bit range check;
  `vcd_simple` wait kinds (02 `WAIT_NONE`, 25/26 `WAIT_T1`).
- Std 6: dual subcarrier suppresses only the answer; answer-free effects
  (new-frame rule, 02, 25 other UID) apply; answer-tied effects do not.
- Std 7: pause shape (≥ 2.1 µs below 5 %, ≤ 4.5 µs rise) and 10 % ASK
  edge items added to §14.1 / §14.7 **[std-check]**.
- Std 8: uid[4] bits 4..3 forced to the SLIX type value **[dsheet-check]**.
- Std 9: CC MLEN 0x0D (T5T_Area excludes the CC); phone write-to-full
  bench test.
- Std "checked": Annex vector `01 02 03 04` → `91 39` added to §3.2.
- Feas 1: "now" read before the pop (§11 step 2), fwtest for the ISR race.
- Feas 2: clock STALE 400 µs catch-up / MAX 200 ms restart pair.
- Feas 3: tag env G = 200 ticks (g 47): other-VICC chatter makes no words;
  an overrun outside DATA is a plain env restart (no `frame_error`).
- Feas 4: `ans.buf[TX_MAX + 2]`; S1 `ISO15693_VICC_WIRE_MAX` 162 / `_LOW`
  40 with S4 asserts.
- Feas 5: `vicc_reset`, `vicc_frame_error`, `inv_slot`, `mask_match`
  RF_RAMFUNC; byte/bit indexing, no 64-bit shift.
- Feas 6: `rf_env_acc.h` functions `always_inline`.
- Feas 7: threshold recalibration only in the demo between chunks.
- Feas 8: CRC hoist dropped (C2): reuse `iso14b_crc*`, no 14B change;
  hoist is O-C.8 behind the ELF symbol diff.
- Feas 10: `ISO15693_VCD_DEPTH_MAX` 4, 61-entry stack inside
  `iso15693_vcd_t` (244 B).
- Feas 11: `WAIT_NONE` → delay = window = `rx_max` = 0.
- Feas 12: CLKDIV check moved to `fwtest_tag_14b_hal` /
  `test_tag_14b_hal.py`; `pio_prog_check` unchanged.
- Feas 13: an ERR fall is re-fed to the new decoder.
- Feas 14: chip16 `limit_us` = ahead/64 + nchips + nchips/4 + 100
  (≤ 52.85 ms on a dead time base).
- Feas 15: script aligned to the §2.4 rule (362880 nfc).
- Feas 16: the 1-of-256 cap claim corrected (n ≤ 9 fits); optional bench
  loopback O-C.7, not in scope.
- Feas 17: lone-EOF instant f0 + 4964 ticks with G_eff (§2.5).
- Feas nit: negative / > L + tol `pos` → ERR before the multiply.
- Rejected: none outright. Partly taken: Feas 9 (superseded by Std 1),
  Feas 16 option (left as O-C.7), Std 6 (Select-ours and Reset-to-ready
  are not applied without an answer, like a late NOW answer).

**Lead rulings on the rev 1 open questions (2026-12-10).**
1. Option flag 1: every answer, errors included, goes on the next EOF (ISO
   text as recalled); real-tag behaviour is bench gate §14.8.
2. UID type bits: force the SLIX value `10b` in uid[4] bits 4..3
   [dsheet-check], so phones identify the tag as an ICODE SLIX.
3. CC memory length: keep 0x0D (T5T: 108 data bytes / 8). Phones read
   both 0x0D and 0x0E.
4. CRC hoist: deferred (O-C.8); 15693 calls `iso14b_crc*` directly.
5. 1-of-256 bench loopback: left open (O-C.7).
6. Env gap G = 200 ticks: accepted; §14.3 decides, fallback G ≈ 120.
7. Branching: 15693 S1/S2/S3 branch from `iso14b` at the S1+S2+S3
   integration commit (8eeeea8). S4/S5 start after `iso14b` (with its
   S4/S5) is merged to main, and `main` is merged into `iso15693`.

## 1. Module map and resources

| Path | Role | Kind | Slice |
|---|---|---|---|
| `src/iso15693/iso15693_codec.[ch]` | PHY units; reader TX encoder 1-of-4 (+ 1-of-256 for the synth); reader RX START extractor + decoder; streaming tag RX decoder (1-of-4 and 1-of-256); tag TX chip encoder (high and low rate) | pure; tag-path functions RF_RAMFUNC | S1 |
| `src/proto/rf_env_acc.h` | env-word accumulator (static inline, D-S1.1 identity) | pure | S1 |
| `tests/host/synth15693.[ch]` | air synthesiser: VCD pauses → tag env words (ticks, 100 % / 10 % shapes); VICC chips → reader env words (clk, both polarities) | pure, test | S1 |
| `src/iso15693/iso15693_frame.[ch]` | flags, commands, error codes, timing constants, frame caps, UID helpers, AFI match; includes `iso14b_frame.h` for the CRC (C2) | pure | S2 |
| `src/iso15693/iso15693_cmd.[ch]` | request parser, `inv_slot`, `mask_match` (RF_RAMFUNC), request builders, response parsers | pure | S2 |
| `src/iso15693/iso15693_vicc.[ch]` | VICC state machine, card image, prepare/commit, slot counter, pending option answer | pure; prepare/commit/_eof, `reset`, `frame_error` RF_RAMFUNC | S2 |
| `src/iso15693/iso15693_generic.[ch]` | personality: generic SLIX-like card image | pure | S2 |
| `src/iso15693/iso15693_vcd.[ch]` | reader transactions over an injected transport | pure | S2 |
| `src/engine/rf_ratio.h` | + `RF_TX_CHIP16_CLKDIV` | — | S3 |
| `src/hal/tag.c`, `rf_tag.h` | + `rf_tag_chip_init_ex()`, `rf_tag_tx_chip16_at()` | SRAM / flash | S3 |
| `src/iso15693/iso15693_reader_rf.[ch]` | reader binding: `iso15693_vcd_xfer_fn` over the engine | flash (+ engine SRAM) | S4 |
| `src/engine/iso15693_tag_engine.[ch]` | tag loop: env RX → decoder → VICC → t1-timed chip TX | SRAM | S4 |
| `src/app/demo_15693.[ch]`, `main.c`, CMake, `build.sh` | demos and variants `iso15693`, `tag15693` | flash | S4 |
| `tests/host/air15693.[ch]` | virtual air: `iso15693_vcd` ↔ `iso15693_vicc` through the real codecs | pure, test | S4 |
| `tools/m0sim/*` | 15693 tag variant | tool | S5 |

Reader RX uses PIO0 SM1 and tag RX uses PIO0 SM2. The 16/fc chips use PIO1 SM2 with `RF_TX_CHIP16_CLKDIV`. See [App resources](m3-design.md) and [carrier differences](reader-console.md#carrier-differences).

## 2. Timing

### 2.1 Units

| Quantity | 1/fc | ticks | clk @25 | clk @10 | µs |
|---|---|---|---|---|---|
| VCD pause grid / pause (100 %) | 128 | 640 | 3200 | 1280 | 9.44 |
| VCD position (1-of-4 / 1-of-256 slot) | 256 | 1280 | 6400 | 2560 | 18.88 |
| 1-of-4 symbol (2 bits) | 1024 | 5120 | 25600 | 10240 | 75.52 |
| 1-of-4 byte | 4096 | 20480 | 102400 | 40960 | 302.06 |
| 1-of-256 symbol (1 byte) | 65536 | 327680 | 1638400 | 655360 | 4833.04 |
| VCD SOF (both codings) | 1024 | 5120 | 25600 | 10240 | 75.52 |
| VCD EOF + 128/fc terminator (TX actions) | 512 | 2560 | 12800 | 5120 | 37.76 |
| fs period fc/32 | 32 | 160 | 800 | 320 | 2.36 |
| VICC chip (½ fs period) | 16 | 80 | 400 | 160 | 1.18 |
| VICC bit, high / low rate | 512 / 2048 | 2560 / 10240 | 12800 / 51200 | 5120 / 20480 | 37.76 / 151.03 |
| VICC SOF = EOF, high / low | 2048 / 8192 | 10240 / 40960 | 51200 / 204800 | 20480 / 81920 | 151.03 / 604.13 |
| VICC SOF unmodulated prefix, high | 768 | 3840 | 19200 | 7680 | 56.64 |
| t1 nom / min / max | 4352 / 4320 / 4384 | 21760 / 21600 / 21920 | 108800 / 108000 / 109600 | 43520 / 43200 / 43840 | 320.94 / 318.58 / 323.30 |
| t2 min **[std-check]** | 4192 | 20960 | 104800 | 41920 | 309.14 |
| t3 min, high / low **[std-check]** | 6432 / 12576 | 32160 / 62880 | | | 474.3 / 927.4 |
| write answer limit (option 0) **[std-check]** | 271200 | | | | 20000 |
| ISO 100 % pause width **[std-check]** | 81..128 | 405..640 | | | 6.0..9.44 |

### 2.2 Frame shapes

| Frame | SOF | Data | EOF |
|---|---|---|---|
| VCD 1-of-4 | pauses at 0 and 640/fc, 1024/fc total | per byte 4 symbols, **least significant pair first** **[std-check]**; value v: pause at 256·v + 128 | 256/fc carrier, pause, carrier |
| VCD 1-of-256 **[std-check]** | pauses at 0 and 896/fc, 1024/fc total | one symbol per byte, pause at 256·k + 128 | same |
| VICC high rate, 1 subcarrier | 24 nc + 24 fs + 8 nc + 8 fs (periods) | LSB first; 0 = 8 fs + 8 nc, 1 = 8 nc + 8 fs | 8 fs + 8 nc + 24 fs + 24 nc |
| VICC low rate | ×4 every count | ×4 | ×4 |

Example (S1 known answer): byte E1 → symbols 1, 0, 2, 3 → pauses at
384, 128, 640, 896/fc in consecutive symbols.

On the tag-tick grid (both ratios): data pause falls sit at
640·(2k + 1) ticks from the symbol origin (odd 128/fc slots), the EOF pause
fall at 1280 ticks (slot 2, even), the second SOF fall at +3200 (1-of-4) or
+4480 (1-of-256) ticks after the first, and the first symbol origin at
first fall + 5120 ticks.

### 2.3 rf2040 defaults (all `#ifndef`, static-asserted in range)

| Constant | Value | Header |
|---|---|---|
| `ISO15693_PCD_TX_UNIT_NFC` | 32 (== `RF_ENGINE_RX_UNIT_NFC`, asserted in S4) | `iso15693_codec.h` |
| `ISO15693_PCD_PAUSE_Q` | 4 (128/fc; range 3..4) | `iso15693_codec.h` |
| `ISO15693_PCD_TERM_Q` | 4 (carrier after the EOF pause; fixed) | `iso15693_codec.h` |
| `ISO15693_PCD_EOF_LEAD_Q` | 131 (≥ 4192/fc carrier before a lone EOF pause; range 8..1024) | `iso15693_codec.h` |
| `ISO15693_WIRE_MAX` | 64 (VCD frame incl. CRC; codec-local, == `ISO15693_VCD_TX_MAX` asserted S4) | `iso15693_codec.h` |
| `ISO15693_ENV_GAP_NFC` | 4 (reader env gap: G_eff 100 clk / g 22 @25, 40 clk / g 7 @10) | `iso15693_codec.h` |
| `ISO15693_RX_LOCK_PULSES` | 16 | `iso15693_codec.h` |
| `ISO15693_RX_HALF_MIN` | 4 (occupied slots of 8 for "modulated") | `iso15693_codec.h` |
| `ISO15693_TAG_ENV_GAP_TICKS` | 200 (g 47, G_eff 200; lows < 191 ticks never end a run) | `iso15693_codec.h` |
| `ISO15693_TAG_TOL4_TICKS` | 240 (48/fc) | `iso15693_codec.h` |
| `ISO15693_TAG_TOL256_TICKS` | 280 (56/fc; round(pos/640) ≤ 3) | `iso15693_codec.h` |
| `ISO15693_TAG_TOL256_FAR_TICKS` | 560 (112/fc; nearest odd slot, s ≥ 4; < 640) | `iso15693_codec.h` |
| `ISO15693_TAG_SPIKE_TICKS` | 160 (32/fc; highs only: lows < 191 make no words) | `iso15693_codec.h` |
| `ISO15693_TAG_PAUSE_MAX_TICKS` | 1280 (256/fc; a longer low is a field gap) | `iso15693_codec.h` |
| `ISO15693_TAG_DEC_LAG_TICKS` | 4 | `iso15693_codec.h` |
| `ISO15693_VICC_CHIP_NFC` | 16 | `iso15693_codec.h` |
| `ISO15693_VICC_TAIL_CHIPS` | 2 (load off; replaces the EOF's trailing 24 nc) | `iso15693_codec.h` |
| `ISO15693_VICC_WIRE_MAX` / `_WIRE_MAX_LOW` | 162 / 40 (answer incl. CRC; codec-local; S4 asserts == `ISO15693_VICC_TX_MAX` + 2 / `_TX_MAX_LOW` + 2) | `iso15693_codec.h` |
| `ISO15693_VICC_T1_NFC` | 4352 | `iso15693_frame.h` |
| `ISO15693_TAG_RISE_LAG_TICKS` | 0 (comparator rise lag compensation; bench §14.3) | `iso15693_tag_engine.h` |
| `ISO15693_RD_RX_DELAY_NFC` | 4064 (= 4320 − 128 terminator − 128 margin; 127 units) | `iso15693_reader_rf.h` |
| `ISO15693_RD_RX_WORDS` | 8192 | `iso15693_reader_rf.h` |
| `ISO15693_RD_RX_MAX` | 56 (answer bytes incl. flags and CRC per xfer) | `iso15693_reader_rf.h` |
| `ISO15693_RD_FIELD_GUARD_US` | 2000 (≥ 1 ms carrier before the first SOF) | `iso15693_reader_rf.h` |
| `ISO15693_VCD_OPT_EOF_DELAY_US` | 20000 **[std-check]** | `iso15693_vcd.h` |
| `ISO15693_VCD_READ_CHUNK` | 8 blocks | `iso15693_vcd.h` |
| `ISO15693_VCD_DEPTH_MAX` | 4 (mask recursion depth; mask ≤ 16 bits, stack 61 entries) | `iso15693_vcd.h` |
| `ISO15693_FIELD_GAP_US` / `_TAG_IDLE_RESET_MS` | 5000 / 1000 | `iso15693_tag_engine.h` |
| `ISO15693_TAG_CLOCK_STALE_US` / `_CLOCK_MAX_US` | 400 (catch up on the µs timer, `clock_catchups++`) / 200000 (session restart) | `iso15693_tag_engine.h` |

### 2.4 Reader timing rules

All `rx_delay` / `rx_window` values count from `W_end`, the end of the
4-unit terminator, i.e. EOF pause rise + 128/fc.
- `rx_delay` = 4064/fc for every xfer. Earliest VICC subcarrier = rise +
  t1min + 768 = 5088/fc, so ≥ 896/fc of carrier precede it (minus
  `L_start` ≤ 14.5/fc).
- Answer start bound `T_last` (from the EOF rise): T1 wait → t1max 4384;
  WRITE wait → 271200 + 32 **[std-check]**.
- `frame_nfc(n)` = 4096·(n + 1) (VICC SOF + n bytes + EOF, high rate).
- `rx_window(n)` = (T_last − 4192) + frame_nfc(n) + 128. T1 wait: frame(n)
  + 320; the window ends ≥ 896/fc after the latest last pulse, covering the
  EOF's 24-nc tail the decoder needs.
- Clamp: TX + delay + window ≤ `RF_ENGINE_MAX_XFER_NFC` 678000, else
  `RF_PARAM` (the VCD never asks for more, §9.5). **Review fix [R-2]:** the
  WRITE wait's window is clamped down to the largest answer that fits (never
  below 4 bytes, a write-alike answer) instead: `iso15693_vcd_raw` can ask
  for more (n_tx + n_rx > 97); §15 "Review fixes".

| Xfer | TX nfc | total nfc | ms |
|---|---|---|---|
| Inventory (5 B incl. CRC), answer 12 B | 22016 | 79648 | 5.87 |
| EOF-only slot xfer (lead 131 Q), answer 12 B | 4448 | 62080 | 4.58 |
| 16-slot round (1 + 15 EOF xfers) | | 1010848 | 74.5 + CPU |
| Addressed Read Multiple (14 B), answer 56 B | 58880 | 296736 | 21.88 |
| Write single opt 0 (17 B), WRITE window, answer 4 B | 71168 | 362880 | 26.8 |
| Write single opt 1: request with T1 window (`rx_max` 4), then EOF xfer | 71168 / 4448 | 96032 / 29312 | 7.08 / 2.16 |
| Stay quiet (12 B), `WAIT_NONE` (delay = window = 0) | 50688 | 50688 | 3.74 |
| (bench only) 1-of-256 1-slot inventory (5 B), answer 12 B | 329216 | 386848 | 28.5 |

1-of-256 TX = 1536 + 65536·n: n ≤ 9 fits with a 12-byte answer window
(648992), n = 10 does not (714528). Cap-limited answer for a 14-byte
request: 149 B; RX-buffer-limited:
words(n) = 128·(n + 1) + 2 ≤ 8192 → n ≤ 62; contract cap
`ISO15693_RD_RX_MAX` 56 (7298 words, 11 % margin). Read Multiple chunk:
k ≤ 13 blocks of 4 B (no security status), k ≤ 10 (with); default 8.

**t2 / t3.** The next xfer's first pause comes ≥ window end + CPU +
`ISO15693_PCD_EOF_LEAD_Q`·32 = 4192/fc, so t2 ≥ 4192 after any VICC EOF and
t3 ≥ 6432 after an empty slot's EOF rise hold by construction.

### 2.5 Tag timing rules

- `t_tx` (first chip = start of the unmodulated SOF prefix) =
  `e32 + t_eof_rise + ISO15693_VICC_T1_NFC·5 − ISO15693_TAG_RISE_LAG_TICKS`.
  `t_eof_rise` is the env START of the EOF pause end (0..3 ticks late, plus
  the 2-clk synchroniser and the comparator rise lag). The first load-on chip
  is at `t_tx` + 3840 ticks (768/fc). t1 = 21760 ticks < 32767: the 16-bit
  HAL start holds.
- Budget from the EOF rise to the SM2 enable: (21760 −
  `RF_TAG_TX_MIN_AHEAD_TICKS`) ticks = **107440 clk @25 (272-tick ahead),
  42164 clk @10 (678)**. BEH-15693-1's 188.8 µs = 64003 / 25601 clk is not
  binding (C-note 12). Late (> 1 tick past) → drop, `stats.late`.
- **Lone EOF** (inventory slot / pending option answer): "no fall by
  f0 + 4480 + tol256" is known only once that fall's END word could have
  arrived, so the decision is at f0 + 4480 + 280 + G_eff 200 + lag 4 =
  **f0 + 4964 ticks (992.8/fc)**. Slack to `t_tx` (r0 = f0 + 405..640
  ticks): 17201..17436 ticks = 3440..3487/fc = **86005 clk @25, 34402 clk
  @10** (minus the TX ahead: 84645 / 33046 clk).
  **As built [D-S1.3]:** a pause is a lone EOF only after ≥ 10240 ticks
  (2048/fc) of carrier seen by the decoder and with no fall for 9840 ticks
  (1968/fc) after it, so the decision is at f0 + 9840 + 200 + 4 =
  **f0 + 10044 ticks**; slack 12121..12356 ticks = **60605 clk @25, 24242
  clk @10** (minus the TX ahead: 59245 / 22886 clk).
- **Masked stretch** ≤ t1 + longest TX ≈ 673684/fc = **49.7 ms** (§7.1).

## 3. CRC and `iso15693_frame.h` (S2, pure)

### 3.1 CRC reuse (C2)

ISO/IEC 13239 = CRC-16/X-25 = CRC_B (refl. 0x8408, init 0xFFFF, xorout
0xFFFF, on the air **low byte first**). 15693 code calls the existing
14B functions directly; `iso15693_frame.h` includes `iso14b_frame.h`
(pure: `rf_ratio.h`, `rf_types.h` only):
```c
uint16_t iso14b_crc(const uint8_t *d, size_t n);          /* RF_RAMFUNC (iso14b_frame.c) */
void     iso14b_crc_append(uint8_t *d, size_t n);         /* d[n] = low, d[n+1] = high */
bool     iso14b_crc_ok(const uint8_t *d, size_t n);       /* trailing 2 bytes are the CRC */
```
- `iso14b_frame.c` is already in every image and every host test link, so
  no 14B file, symbol or `.time_critical` layout changes. A later hoist to
  a protocol-neutral `crc16_x25.[ch]` is a cleanup (O-C.8) gated by the
  ELF symbol diff (every non-veneer symbol same address and size) and a
  14B m0sim rerun, not by host tests alone.

### 3.2 Constants and helpers

```c
/* request flags (b1 = LSB) */
#define ISO15693_REQ_SUBCARRIER 0x01u   /* 1 = two subcarriers (unsupported: silence) */
#define ISO15693_REQ_DATA_RATE  0x02u   /* 1 = high */
#define ISO15693_REQ_INVENTORY  0x04u
#define ISO15693_REQ_PROTO_EXT  0x08u
#define ISO15693_REQ_SELECT     0x10u   /* inventory: AFI present */
#define ISO15693_REQ_AFI        0x10u
#define ISO15693_REQ_ADDRESS    0x20u   /* inventory: Nb_slots (1 = one slot) */
#define ISO15693_REQ_NB_SLOTS_1 0x20u
#define ISO15693_REQ_OPTION     0x40u
#define ISO15693_REQ_RFU        0x80u
#define ISO15693_VCD_FLAGS_BASE 0x02u   /* reader: high rate, one subcarrier */
#define ISO15693_RSP_ERROR      0x01u
/* commands */
#define ISO15693_CMD_INVENTORY 0x01u
#define ISO15693_CMD_STAY_QUIET 0x02u
#define ISO15693_CMD_READ1     0x20u
#define ISO15693_CMD_WRITE1    0x21u
#define ISO15693_CMD_LOCK      0x22u
#define ISO15693_CMD_READN     0x23u
#define ISO15693_CMD_WRITEN    0x24u
#define ISO15693_CMD_SELECT    0x25u
#define ISO15693_CMD_RESET_RDY 0x26u
#define ISO15693_CMD_WRITE_AFI 0x27u
#define ISO15693_CMD_LOCK_AFI  0x28u
#define ISO15693_CMD_WRITE_DSFID 0x29u
#define ISO15693_CMD_LOCK_DSFID  0x2Au
#define ISO15693_CMD_SYSINFO   0x2Bu
#define ISO15693_CMD_SECSTAT   0x2Cu
/* error codes [std-check: 15693-3 table] */
#define ISO15693_ERR_NOT_SUPP   0x01u
#define ISO15693_ERR_FORMAT     0x02u
#define ISO15693_ERR_OPTION     0x03u
#define ISO15693_ERR_UNKNOWN    0x0Fu
#define ISO15693_ERR_BLK_NA     0x10u
#define ISO15693_ERR_LOCKED_ALR 0x11u
#define ISO15693_ERR_LOCKED     0x12u
#define ISO15693_ERR_PROG       0x13u
#define ISO15693_ERR_LOCK_FAIL  0x14u
/* timing (1/fc) */
#define ISO15693_T1_NOM_NFC 4352u
#define ISO15693_T1_MIN_NFC 4320u
#define ISO15693_T1_MAX_NFC 4384u
#define ISO15693_T2_MIN_NFC 4192u
#define ISO15693_WRITE_MAX_NFC 271200u
/* frame caps (bytes) */
#define ISO15693_VICC_RX_MAX     64u    /* tag: request incl. CRC */
#define ISO15693_VICC_TX_MAX    160u    /* tag answer at high rate, flags incl., CRC excl. */
#define ISO15693_VICC_TX_MAX_LOW 38u    /* same at low rate */
#define ISO15693_VCD_TX_MAX      64u    /* reader request incl. CRC */
bool iso15693_afi_match(uint8_t req_afi, uint8_t card_afi);   /* RF_RAMFUNC */
void iso15693_uid_to_msb(const uint8_t air[8], uint8_t msb[8]);  /* print order */
```
- **AFI rule** (request → card), as ISO 14443-3 **[std-check]**: 00 → all;
  X0 → family X, any sub-family; 0Y → exactly 0Y (proprietary sub-family);
  XY → exact. Test: equals `iso14b_afi_match` over all 65536 pairs.

**Known-answer vectors** (UID `E004015012345678`, air
`78 56 34 12 50 01 04 E0`); `123456789` → 0x906E:

| Frame (no CRC) | CRC on the wire |
|---|---|
| `26 01 00` (inventory, 1 slot) | `F6 0A` |
| `06 01 00` (16 slots) | `CD 09` |
| `16 01 00 00` (16 slots, AFI 00) | `39 2E` |
| `02 2B` | `26 A3` |
| `22 2B <uid>` | `A0 3C` |
| `02 20 00` | `47 50` |
| `02 23 00 03` | `6C 1B` |
| `22 02 <uid>` (stay quiet) | `AE F9` |
| `22 25 <uid>` (select) | `75 E7` |
| `00 00 <uid>` (inventory answer) | `AF 96` |
| `00` | `78 F0` |
| `01 0F` / `01 10` | `68 EE` / `1E 06` |
| `00 0F <uid> 00 00 1B 03 01` (sysinfo) | `2C E2` |
| `42 21 05 11 22 33 44` (write, option) | `A1 2A` |
| `01 02 03 04` (ISO 15693-3 Annex example **[std-check]**) | `91 39` |

S2 recomputes each vector with an independent bit-serial model; on a
disagreement the model wins and §15 reports it. (All 15 vectors, 0x906E
and the residue 0xF0B8 were cross-checked by `critic_std/crcchk.py`.)

## 4. Reader TX (100 % ASK OOK, 1-of-4)

### 4.1 Encoder (`iso15693_codec.h`, S1)

```c
typedef struct { uint8_t pause_q; uint16_t lead_q; } iso15693_pcd_tx_t;   /* 0 fields -> defaults */
#define ISO15693_PCD_ACTIONS_MAX (8u * ISO15693_WIRE_MAX + 8u)                /* 520 */
size_t   iso15693_pcd_encode(const uint8_t *wire, size_t n, const iso15693_pcd_tx_t *cfg,
                             rf_action_t *out, size_t max);                   /* 1-of-4 frame */
size_t   iso15693_pcd_encode_eof(const iso15693_pcd_tx_t *cfg, rf_action_t *out, size_t max);
size_t   iso15693_pcd_encode256(const uint8_t *wire, size_t n, rf_action_t *out, size_t max); /* synth only */
uint32_t iso15693_pcd_tx_nfc(size_t n);   /* 1024 + 4096 n + 512; n = 0 -> EOF-only with default lead */
```
- `wire` includes the CRC; n ≥ 1, ≤ `ISO15693_WIRE_MAX`.
- Actions in units of 32/fc (`unit_nfc` 32, no TOP retarget): level 1 =
  carrier, level 0 = pause. Pause p = `pause_q` units placed so its **fall**
  is on the 128/fc grid (a 3-Q pause rises 32/fc earlier). Run-length merged.
- Sequence: SOF (pause at 0 and 20 Q, 32 Q total), per byte 4 symbols of
  32 Q (pause at 8·v + 4 Q), EOF (8 Q carrier, pause, then the
  `ISO15693_PCD_TERM_Q` 4-unit level-1 terminator). The EOF rise is 4 units
  before the action end. Count: 8n + 6 actions (inventory 46, 14-byte
  request 118, max 520).
- `encode_eof`: lead `lead_q` (default 131) level 1, pause, terminator: 3
  actions.
- `encode256`: 1-of-256 with the [std-check] SOF; not bounded by the
  engine cap (the synth feeds it to the tag decoder). Returns 2n + 6.
- Errors (bad cfg, n = 0 or > max, `max` too small, NULL) → 0.

### 4.2 Engine use

`tx_mod = RF_TX_MOD_OOK`, `rx_meter = RF_RX_METER_ENV`: the engine's
`xfer_ext` with `ask = false`. **This pairing exists in code but nothing
exercises it today**: S4 adds fwtest coverage and S5/m0sim a reader trace.
Field edges lag their wraps by L_set (1..3.2/fc @25, 2.5..8/fc @10),
identical for all edges, so pause widths/spacings are exact to the poll
jitter (0.4/fc @25, 1/fc @10).

### 4.3 10 % ASK (option, not a gate)

`ISO15693_RD_TX_MOD` (`#ifndef`, default `RF_TX_MOD_OOK`). `RF_TX_MOD_ASK`
uses the shared CC pair: m = 9.9 % @25 (below the ISO 10 % minimum
**[std-check]**), 12.1 % @10. A per-xfer `tx_ask_cc` engine field (A=9,
B=17 → 13.1 % @25) is a follow-up (O-list §15), not this slice.

## 5. Reader RX (fc/32 single subcarrier, env meter)

### 5.1 Capture

Existing `rf_capture_env_start` path: PIO0 SM1 ÷1, gap
`RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC)` (100 | 40 clk → G_eff 100 | 40,
g 22 | 7). Both polarities give one START per fs period inside a modulated
half and none in an unmodulated half (toggle polarity: one long carrier run;
quiet polarity: silence). Words ≈ 2 per pulse: words(n) = 128·(n + 1) + 2.

### 5.2 Accumulator (`src/proto/rf_env_acc.h`, S1)

```c
typedef struct { uint32_t sum, count_cycles, off_start, off_end; } rf_env_acc_t;
#define RF_ENV_ACC_INLINE static inline __attribute__((always_inline))  /* never an out-of-line .text copy */
RF_ENV_ACC_INLINE void     rf_env_acc_init(rf_env_acc_t *a, uint32_t count_cycles, uint32_t off_start, uint32_t off_end);
RF_ENV_ACC_INLINE uint32_t rf_env_acc_step(rf_env_acc_t *a, uint32_t word, bool *start);  /* returns t = new sum */
```
- Plain `static inline` may get an out-of-line flash copy at -Os, called
  from `.time_critical` (check_ramfunc failure); `always_inline` as
  `rf_tag_now32`.
- `t` = prefix sum for both kinds (14B D-S1.1); origin = enable = 0;
  modulo 2³². Cross-checked word for word against `iso14b_env_acc_step`
  and `felica_env_events`.

### 5.3 START extraction and decoder (`iso15693_codec.h`, flash)

```c
uint32_t iso15693_rx_starts(uint32_t *buf, uint32_t nwords, uint32_t count_cycles,
                            uint32_t off_start, uint32_t off_end, uint32_t merge_cyc);
    /* in place: raw env words -> START times (clk); a START < merge_cyc after the previous
       END is a split run and is dropped; returns the START count (<= nwords) */
typedef struct {
    uint32_t cycles_per_fc;  /* RF_SYS_PER_FC; 0 -> default */
    uint32_t half_min;       /* occupied slots of 8 for M; 0 -> ISO15693_RX_HALF_MIN */
    uint32_t lock_pulses;    /* 0 -> ISO15693_RX_LOCK_PULSES */
} iso15693_rx_cfg_t;
typedef struct {
    uint32_t sof_cyc;    /* grid anchor: first fs period of the SOF burst */
    uint32_t eof_cyc;    /* end of the EOF's last fs period */
    uint32_t viol_bit;   /* first Manchester violation (bit index), UINT32_MAX if none */
    uint32_t starts;     /* STARTs considered */
} iso15693_rx_info_t;
rf_status_t iso15693_rx_decode(const uint32_t *t, uint32_t n, const iso15693_rx_cfg_t *c,
                               uint8_t *wire, uint32_t max, uint32_t *len, iso15693_rx_info_t *info);
```
Algorithm (P = 32/fc, slot j of half h centred at O + φ + P·(8h + j)):
1. **Merge** (in `_starts`): `merge_cyc` = 2/fc.
2. **Lock.** A chain of ≥ `lock_pulses` STARTs with intervals P ± 6/fc,
   one missed period (2P ± 6/fc) counted as two. No chain → `RF_NORESP`.
   φ = circular mean of the chain's residues mod P.
3. **SOF anchor.** Template 3 M halves, 1 U, 1 M (40 slots). Among anchors
   O = chain start − k·P, k ∈ −2..+2, take the one maximising matched
   occupied slots; it must give M M M U M (else `RF_FRAMEERR`). Data half 0
   starts at O + 40·P.
4. **Halves.** Count **occupied slots** (≥ 1 START within ±P/2 of the slot
   centre), not STARTs (a split run counts once). M if ≥ `half_min` (4),
   U if ≤ 1, weak otherwise (2..3). Weak-half rule (as 14A): (M, weak) and
   (weak, M) decode as if the weak half were U; (weak, weak) is a
   violation, handled as (M,M) in step 6.
5. **Bits.** (M,U) = 0, (U,M) = 1, LSB first. Tracking: φ += ¼ of the mean
   residue error of the bit's M-half STARTs, per bit.
6. **EOF.** At a byte boundary with ≥ 1 byte: halves M U M M M, then U (or
   the window end) → done. (M,M) at a byte boundary followed by anything
   else, or anywhere else, and (U,U) followed by later activity →
   `RF_COLLISION` (`viol_bit` set). (U,U) with no later activity →
   `RF_FRAMEERR` (truncated). Zero bytes → `RF_FRAMEERR`.
7. **Overflow.** > `max` bytes → `RF_OVERFLOW`, `*len = max`.
- CRC is **not** checked here. Status precedence (binding, as 14B): engine
  status, then `RF_NORESP`, then `RF_OVERFLOW` (capture), then decode.
- **Collision physics.** Two VICCs offset by ≈ 16/fc make a constant load in
  halves where both modulate; such halves vanish (SOF included). The VCD
  therefore counts `RF_COLLISION`, `RF_FRAMEERR` and `RF_CRCERR` alike as a
  collided slot (§9.5).

## 6. Tag RX (VCD pauses, 100 % and 10 % ASK)

### 6.1 Meter

The 14B instance: `rf_rx_env` on PIO0 SM2, JMP pin = `rf_board.tag_rx`,
÷`RF_TAG_ENV_CLKDIV`, gap `ISO15693_TAG_ENV_GAP_TICKS` 200 (g 47,
G_eff 200; lows < 191 ticks never end a run). START = pause **rise** (0..3
ticks late); END − G_eff = pause **fall** (−4..+2 ticks, 14B O-S3-2,
independent of G). A 100 % pause (≥ 81/fc = 405 ticks) ends a run; a 10 %
dip (128/fc nominal, edges ≤ ~3 µs **[std-check]**) is below the threshold
for ≈ 6–9 µs ≫ 191 ticks (2.8 µs) — bench §14.3 confirms. Another VICC's
fc/32 load modulation dips for 16/fc = 80 ticks and produces **no words**
(with G 80 it could give a word pair per 160 ticks and overrun the FIFO in
≈ 9 µs). Word rate ≤ 2 per 1280 ticks (densest: 256/fc between falls): the
8-deep FIFO holds ≥ 5120 ticks (75 µs) of pop latency.

### 6.2 HAL — unchanged

`rf_tag_env_rx_init/_start/_stop/_pop/_overrun` (14B §6.2, S3 as built),
`rf_tag_chip_session_start()`, `rf_tag_rx_level()`. No HAL change on the RX
side.

### 6.3 Streaming decoder (`iso15693_codec.h`, RF_RAMFUNC, S1)

```c
typedef struct {
    uint32_t gap_ticks;        /* G_eff (200) */
    uint32_t tol4_ticks;       /* 240 */
    uint32_t tol256_ticks;     /* 280: 1-of-256, round(pos/640) <= 3 */
    uint32_t tol256_far_ticks; /* 560: 1-of-256, nearest odd slot, s >= 4 (< 640) */
    uint32_t spike_ticks;      /* 160 */
    uint32_t pause_max_ticks;  /* 1280 */
} iso15693_tag_dec_cfg_t;      /* NULL or 0 fields -> §2.3 defaults */
typedef enum { ISO15693_DEC_MORE = 0, ISO15693_DEC_EOF, ISO15693_DEC_DONE,
               ISO15693_DEC_LONE_EOF, ISO15693_DEC_ERR } iso15693_dec_res_t;
/* iso15693_tag_dec_t: plain struct defined by S1 (no heap; one-hot state bits, 14B O-S1.6) */
void iso15693_tag_dec_start(iso15693_tag_dec_t *d, const iso15693_tag_dec_cfg_t *c, uint8_t *buf, uint32_t max);
iso15693_dec_res_t iso15693_tag_dec_edge(iso15693_tag_dec_t *d, uint32_t t, bool rise); /* fall: t = T_END - G_eff */
iso15693_dec_res_t iso15693_tag_dec_idle(iso15693_tag_dec_t *d, uint32_t now);
    /* now: every env word with prefix-sum time <= now has been delivered; a fall is
       therefore known up to now - gap_ticks - ISO15693_TAG_DEC_LAG_TICKS */
rf_status_t iso15693_tag_dec_result(const iso15693_tag_dec_t *d, uint32_t *len, uint32_t *t_eof_rise,
                                    uint8_t *coding /* 4 or 0 (=256) */);
```
**Pauses.** A pause is a fall f followed by a rise r with spike filtering as
14B O-S1.8 (a high < `spike_ticks` inside a low is merged, keeping the
earlier fall; a low < `spike_ticks` is ignored). r − f > `pause_max_ticks`
→ ERR (field gap). Positions use **falls** only; the rise is kept for t1.

**States.**
- **HUNT.** First pause → P0 (f0, r0) → SOF2.
- **SOF2.** Next fall f1, d = f1 − f0: |d − 3200| ≤ tol4 → 1-of-4;
  |d − 4480| ≤ tol256 → 1-of-256; d < 4480 + tol256 otherwise → P0 :=
  this pause (restart). No fall by f0 + 4480 + tol256 (known at `now` ≥
  f0 + 4480 + tol256 + G_eff + lag = f0 + 4964) and the level is high (the
  last event is P0's rise) → **LONE_EOF** with `t_eof_rise = r0`.
  **As built [D-S1.3]:** no fall by f0 + `ISO15693_TAG_LONE_QUIET_TICKS`
  (9840; any earlier fall that is no SOF restarts P0), and P0's fall came
  after ≥ `ISO15693_TAG_LONE_LEAD_TICKS` (10240) of carrier seen by this
  decoder; otherwise back to HUNT. Decision at `now` ≥ f0 + 10044.
- **DATA.** Origin g = f0 + 5120; L = 5120 (1-of-4) or 327680 (1-of-256).
  For each fall f: pos = f − g; `(int32_t)pos < 0` or pos > L + tol_max
  (tol4 | tol256_far) →
  ERR **before** the multiply (a wrapped pos overflows `q·52429`); s =
  round(pos / 640) by multiply-shift (`q = (pos + 320) >> 7; s = (q · 52429)
  >> 18`, then ±1 correction so |pos − 640 s| is minimal; no division;
  exact for 0 ≤ pos ≤ L + tol_max, q ≤ 2566).
  **As built [D-S5.2]:** no ±1 correction: `(q·52429) >> 18` = ⌊q/5⌋ and
  ⌊⌊x/128⌋/5⌋ = ⌊x/640⌋, so s = ⌊(pos + 320)/640⌋ is already the rounded
  slot (|pos − 640 s| ≤ 320); the correction could never fire. The 1-of-4
  and 1-of-256 steps are separate paths with the same decisions.
  Tolerance: 1-of-4 → |pos − 640 s| ≤ tol4. 1-of-256 → if s ≤ 3:
  |pos − 640 s| ≤ tol256 (this is where EOF s = 2 meets data s = 1, 3);
  else s := the nearest **odd** slot and |pos − 640 s| ≤ tol256_far
  (s ≥ 4 has only odd valid slots, 1280 ticks apart, so an even landing is
  an error, never a wrong byte). Residual over the tolerance → ERR.
  **As built [O-S1.10]:** the slot after the odd fold decides the
  tolerance (s = 3 from s = 4 keeps tol256), so every slot accepts one
  interval.
  - s odd, s ≤ 7 (1-of-4) / ≤ 511 (1-of-256) → value (s − 1)/2: shift 2 bits
    into the byte, least significant pair first **[std-check]** (1-of-4), or
    store the byte (1-of-256). Re-anchor g := f − 640·s + L (gain 1).
  - s = 2 at a byte boundary with ≥ 1 byte → **EOF** (bytes final), then the
    next rise → **DONE** with `t_eof_rise`.
  - Anything else (s even ≠ 2, EOF mid-byte, two falls in one symbol) → ERR.
  - `_idle(now)`: no fall by g + L + tol (known at `now` ≥ g + L + tol +
    G_eff + lag) → ERR (missing symbol).
- `max` exceeded → ERR, `RF_OVERFLOW`. EOF then DONE may come from
  consecutive calls; after DONE/ERR/LONE_EOF every call returns the same
  until `_start` (14B O-S1.8). `_idle` lag as 14B O-S1.7.
- Tolerances (fall quantisation −4..+2 ticks):
  1-of-4 drift is < 1/fc per symbol. 1-of-256 is re-anchored on every
  pause, so drift accrues over the distance from the previous fall: worst
  654080 ticks (k = 0 then k = 255) = 337.5 ticks at ISO's ±516 ppm
  (fc ± 7 kHz) — a single tol256 of 280 would fail above 422 ppm. The
  near rule covers s ≤ 3 (≤ 328960 ticks from the previous fall: 169.7
  ticks at 516 ppm; tol 280 holds to 839 ppm); the far rule holds to
  850 ppm. EOF sits 640 ticks from data slots s = 1, 3: tol256 < 320.
- Every step O(1). Budget: ≤ 200 clk per call at 10·fc (m0sim S5); the
  densest input is one pause per 1280 ticks (2560 clk @10).
  **As built [D-S5.1]:** a confirmed data fall (DATA, the pending edge a
  fall) takes a fast path in both `_idle` and `_edge`: the DATA fall step
  without `td_transition`'s state dispatch; `_idle` then returns without
  `td_advance` (the only timeout it could see is the pause length, which
  the next call checks from the same `t_fall`), `_edge` keeps its pause-length
  check and makes its rise the pending edge, as the general path does.

## 7. Tag TX (fc/32 load modulation, 16/fc chips)

### 7.1 Encoder (`iso15693_codec.h`, RF_RAMFUNC, S1)

```c
#define ISO15693_VICC_CHIPS(n, low)  ((low) ? (512u + 1024u*(n) + 320u + ISO15693_VICC_TAIL_CHIPS) \
                                            : (128u + 256u*(n) + 80u + ISO15693_VICC_TAIL_CHIPS))
#define ISO15693_VICC_WORDS(n, low)  ((ISO15693_VICC_CHIPS(n, low) + 31u) >> 5)
#define ISO15693_VICC_WORDS_MAX      1307u   /* max(WORDS(162,0)=1303, WORDS(40,1)=1307) */
#define ISO15693_VICC_WIRE_MAX      162u    /* answer incl. CRC, high rate (codec-local) */
#define ISO15693_VICC_WIRE_MAX_LOW   40u    /* same, low rate */
uint32_t iso15693_vicc_chips(const uint8_t *wire, size_t n, bool low_rate,
                             uint32_t *words, uint32_t max_words);
    /* returns nchips; 0 on error: NULL, n == 0, n > (low_rate ? WIRE_MAX_LOW : WIRE_MAX),
       max_words < ISO15693_VICC_WORDS(n, low_rate) */
```
- S1 cannot see `iso15693_frame.h` (14B S1 rule: no frame header in the
  codec); S4 static-asserts `ISO15693_VICC_WIRE_MAX == ISO15693_VICC_TX_MAX
  + 2` and `_WIRE_MAX_LOW == ISO15693_VICC_TX_MAX_LOW + 2`. Read Multiple
  28 blocks + security (143 wire bytes) is inside the cap.
- Chip = 16/fc; 1 = load on. One fs period = chips (1, 0). Packed LSB
  first; unused bits of the last word 0; exactly ceil(nchips/32) words.
- High rate word patterns: bit 0 = `0x00005555`, bit 1 =
  `0x55550000`; SOF = `00000000 55550000 55555555 55550000` (the 48-chip
  unmodulated prefix included, so chip 0 = t1); EOF without its trailing
  24 nc + 2 tail chips = `00005555 55555555 00005555` (82 chips).
- Low rate: each pattern × 4 (bit 0 = `55555555 55555555 0 0`, SOF 16
  words, EOF 320 + 2 chips).
- Chips by answer size (wire bytes incl. CRC):

| Answer | wire n | nchips | words | TX ms |
|---|---|---|---|---|
| error / write OK (high) | 3–4 | 978–1234 | 31–39 | 1.15–1.46 |
| inventory (high / low) | 12 | 3282 / 13122 | 103 / 411 | 3.87 / 15.48 |
| Read Multiple 28 blk + sec (high) | 143 | 36818 | 1151 | 43.4 |
| cap high (`TX_MAX` 160 + CRC) | 162 | 41682 | 1303 | 49.18 |
| cap low (`TX_MAX_LOW` 38 + CRC) | 40 | 41794 | 1307 | 49.31 |

- Masked stretch at the caps (TX + t1 + 128 + 500/fc slack): 49.55 /
  49.68 ms ≤ 50 ms; nchips ≤ 65535 (`MAX_CHIPS` unchanged, static assert
  `ISO15693_VICC_CHIPS(162,0)`, `(40,1)` ≤ 65535).
- Cost: one table-free select per bit (high) / 4 words per bit (low) +
  CRC: ≈ 12k clk for the 162-byte answer, inside 42164 clk @10 (gate S5).

### 7.2 PIO and HAL (S3, C7)

`rf_ratio.h`:
```c
#define RF_TX_CHIP16_CLKDIV (2u * (uint32_t)RF_SYS_PER_FC)   /* 50 | 20: 8 SM cycles = 16/fc */
_Static_assert(8u * RF_TX_CHIP16_CLKDIV == 80u * RF_SYS_PER_TAG_TICK && RF_TX_CHIP16_CLKDIV <= 0xFFFFu, "...");
```
`rf_tag.h`:
```c
#define RF_TAG_CHIP16_TICKS (16u * RF_TAG_TICKS_PER_FC)   /* 80 */
bool rf_tag_chip_init_ex(uint32_t chip_nfc);   /* flash: 8 -> rf_tag_chip_init(); 16 -> rf_tag_chip_init(),
                                                  then SM2 CLKDIV = RF_TX_CHIP16_CLKDIV (disabled, re-armed);
                                                  other values, or a second call with a different value -> false */
rf_status_t __time_critical_func(rf_tag_tx_chip16_at)(uint16_t start16, const uint32_t *words, uint32_t nchips);
```
> **M3 note (docs/m3-design.md §3.6, §15.7 S1a, O-7):** "a second call with a different value -> false"
> holds while SM2 is claimed; after `rf_tag_sm2_release()` the next `rf_tag_chip_init_ex()` is a fresh
> claim with either chip length (the personality switch). Timed code unchanged.

- `rf_tag_tx_chip16_at` = the `rf_tag_tx_chip_at` sequence with 80-tick
  chips: `end_el = nchips·80 + 4`, `limit_us = ahead/64 + nchips +
  nchips/4 + TX_MARGIN_US` (1.25 µs per 1.18 µs chip; static assert
  `4·80·1000 ≤ 5·67800`, 320000 ≤ 339000; a dead time base masks IRQs for
  at most 52.85 ms at nchips 41794, not 84 ms), `RF_PARAM`
  if `s_chip_nfc != 16`, words NULL, nchips 0 or > 65535. No pause drain;
  re-arm on all exits.
- **Codegen identity (binding).** Both TX functions are instantiations of
  one `always_inline` template with constant chip ticks / µs-per-chip;
  `rf_tag_chip_init()` is not edited. Gate: in every 14B/ntag/mf1/felica
  ELF, `rf_tag_tx_chip_at`, `rf_tag_chip_init`, `rf_tag_tx_felica_at`,
  `rf_tag_tx_at`, `rf_tag_chip_session_start` disassemble byte-identically
  (S3 method). If the template changes `rf_tag_tx_chip_at`, S3 uses a
  source copy instead.
- `rf_tag_tx_chip_at` does **not** check the divider (no codegen change):
  calling it after `_ex(16)` is a documented precondition violation; one
  tag personality per image.
- m0sim: decode SM2 CLKDIV (today "TX SM dividers always follow R") — S5.

## 8. Threshold calibration for DAC receivers

- **Reader:** `rf_thresh_cal_reader_tap()` (carrier on, no modulation,
  `FELICA_RD_TH_PCT` 3), as FeliCa/14B. Bench §14.2 sweeps 1..6 %.
- **Tag:** `rf_thresh_cal_tag_env()` **unchanged** (≥ 50 % high,
  `FELICA_TAG_TH_PCT` 6); `ISO15693_TAG_TH_PCT` is an alias
  static-asserted equal. Justification: VCD traffic keeps the pin high
  ≥ 75 % of any window (SOF: 2 × 128/1024; 1-of-4 data 87.5 %; 1-of-256
  ≥ 99.8 %; idle 100 %), so the median criterion always finds the carrier
  level; the 14B 1/32 criterion exists only because NRZ 14B frames can be
  low most of a window, and it would track ripple/overshoot peaks, pushing
  the working threshold toward the carrier top. A 10 % index dips 18–46 %
  below the carrier, well under the 6 % offset. Recalibrate in the
  **demo** between the 2 s engine chunks (session stopped, pin free),
  exactly as `demo_felica.c`; never inside `iso15693_tag_engine_run`
  (`rf_thresh_cal_tag_env` is flash and busy-waits ~140 ms).

## 9. Protocol layer (S2, pure)

### 9.1 `iso15693_cmd.h`

```c
typedef struct {
    uint8_t flags, cmd, mfg;           /* mfg: only for 0xA0..0xDF */
    uint8_t inventory;                 /* Inventory_flag b3: selects the meaning of b5..b8 */
    uint8_t addressed;                 /* b3 = 0: Address flag (b6) */
    uint8_t selected;                  /* b3 = 0: Select flag (b5) */
    uint8_t uid[8];                    /* air order, valid if addressed */
    uint8_t afi_present, afi, nslots;  /* b3 = 1: AFI flag (b5), Nb_slots (b6): nslots 1 or 16 */
    uint8_t mask_len, mask[8];         /* inventory: bits, LSB first */
    const uint8_t *par; uint8_t par_len;
} iso15693_req_t;
bool   iso15693_parse_req(const uint8_t *d, uint32_t n, iso15693_req_t *r);  /* RF_RAMFUNC; n w/o CRC, >= 2 */
size_t iso15693_build_inventory(uint8_t *out, uint8_t flags_base, bool one_slot, bool afi_en, uint8_t afi,
                                uint8_t mask_len, const uint8_t *mask);
size_t iso15693_build_req(uint8_t *out, size_t max, uint8_t flags, uint8_t cmd, const uint8_t *uid /*NULL*/,
                          const uint8_t *par, size_t par_len);   /* Address flag set iff uid != NULL */
typedef struct { uint8_t info, uid[8], dsfid, afi, nblocks, bsize, ic_ref; uint8_t has; } iso15693_sysinfo_t;
bool   iso15693_parse_inventory_rsp(const uint8_t *d, size_t n, uint8_t *dsfid, uint8_t uid[8]);  /* n = 10 */
bool   iso15693_parse_sysinfo(const uint8_t *d, size_t n, iso15693_sysinfo_t *s);
int    iso15693_rsp_error(const uint8_t *d, size_t n);   /* error code, 0 = OK answer, -1 malformed */
uint8_t iso15693_inv_slot(const uint8_t uid[8], uint8_t mask_len);   /* RF_RAMFUNC; bits mask_len..+3 */
bool   iso15693_mask_match(const uint8_t uid[8], const uint8_t *mask, uint8_t mask_len);  /* RF_RAMFUNC */
```
- **Flag meaning by b3** **[std-check]**: b3 = 0 → b5 Select, b6 Address,
  b7 Option; b3 = 1 → b5 AFI, b6 Nb_slots (1 = one slot), b7 Option.
  The parser keys on b3, never on the command code. Parsing with b3 = 1:
  cmd, [mfg if 0xA0..0xDF], [AFI if b5], mask_len, mask, `par` = rest.
- `inv_slot` / `mask_match` use byte/bit indexing (`uid[i >> 3] >> (i & 7)`;
  a slot straddling a byte reads two bytes), never a 64-bit shift (that
  would call `__aeabi_llsr` in flash).
- **Block counts** (23, 24, 2C) **[std-check]**: the air byte is
  count − 1: `count = par[1] + 1` (1..256); the range check is
  `first + count ≤ nblocks` in 16-bit arithmetic (no 8-bit wrap at first =
  0xFF). Builders write count − 1; `iso15693_vcd_read` passes count.
- Parse rejects: n < 2; inventory without mask_len byte; mask_len > 60 (16
  slots) or > 64 (1 slot); mask bytes missing; Address set with < 10 bytes;
  custom command without mfg byte. Pad bits of the last mask byte above
  mask_len are ignored.
- Vectors: UID `E004015012345678` → slot 8 (len 0), 7 (len 4, mask 0x08),
  6 (len 8, mask 0x78). Builder: `02 23 00 03` = read 4 blocks from 0.

### 9.2 `iso15693_vicc.h`

```c
typedef uint32_t (*iso15693_custom_fn)(void *ctx, const iso15693_req_t *r, uint8_t *out, uint32_t max);
#define ISO15693_VICC_BLOCKS_MAX 80u   /* S4 [O-S4.8]: was 64 */
typedef struct {
    uint8_t  uid[8];            /* air order */
    uint8_t  dsfid, afi, ic_ref;
    uint8_t  nblocks, bsize;    /* 1..80, 1..32 */
    uint8_t  afi_locked, dsfid_locked;
    uint8_t  lock[ISO15693_VICC_BLOCKS_MAX / 8];   /* 10 bytes */
    uint8_t *mem;               /* nblocks * bsize bytes, RAM */
    iso15693_custom_fn on_custom; void *ctx;   /* own-mfg 0xA0..0xDF; NULL -> err 01 (flash ok) */
} iso15693_card_t;
typedef enum { ISO15693_ST_READY, ISO15693_ST_QUIET, ISO15693_ST_SELECTED } iso15693_state_t;
typedef struct {
    iso15693_card_t *card; uint8_t state;
    uint8_t inv_slot, inv_cur;          /* 16-slot round: our slot, EOFs seen; 0xFF = none */
    uint8_t inv_low;                    /* 16-slot round: Data_rate_flag 0 of its request */
    uint8_t pend_len, pend_low;         /* pending option answer (0 = none): 00 or 01 <err> */
    uint8_t pend[4];
} iso15693_vicc_t;
typedef enum { ISO15693_ANS_NONE, ISO15693_ANS_NOW, ISO15693_ANS_ON_EOF } iso15693_ans_kind_t;
typedef enum { ISO15693_IGN_NONE, ISO15693_IGN_NOT_US, ISO15693_IGN_DUAL_SUB, ISO15693_IGN_FORMAT } iso15693_ign_t;
typedef struct {
    uint8_t  kind, low_rate, next_state, ign;
    uint8_t  inv_slot;                  /* set by a 16-slot inventory (0xFF none) */
    uint16_t len;                       /* answer bytes, no CRC (<= TX_MAX / TX_MAX_LOW) */
    uint8_t  buf[ISO15693_VICC_TX_MAX + 2u];   /* + CRC appended in place by the engine */
} iso15693_ans_t;
void iso15693_vicc_init(iso15693_vicc_t *v, iso15693_card_t *card);
void iso15693_vicc_reset(iso15693_vicc_t *v);                 /* RF_RAMFUNC; field off -> READY, round/pending cleared */
void iso15693_vicc_prepare(const iso15693_vicc_t *v, const uint8_t *in, uint32_t n, iso15693_ans_t *a);
void iso15693_vicc_commit(iso15693_vicc_t *v, const uint8_t *in, uint32_t n, const iso15693_ans_t *a, bool sent);
void iso15693_vicc_prepare_eof(const iso15693_vicc_t *v, iso15693_ans_t *a);   /* lone EOF; a->low_rate =
                                                         inv_low (slot answer) or pend_low */
void iso15693_vicc_commit_eof(iso15693_vicc_t *v, const iso15693_ans_t *a, bool sent);
void iso15693_vicc_frame_error(iso15693_vicc_t *v);           /* RF_RAMFUNC; bad CRC / decode ERR in DATA:
                                                                 ends round, drops pending */
```
**Contract.** `prepare` is `const` (no state, no memory change);
`commit` MUST be called for every prepared frame. Effects (state, inventory
round, memory writes, locks, pending answer) apply when `sent` is true, or
when `kind` is NONE or ON_EOF; a NOW answer with `sent == false` (late)
applies nothing. Every new frame (good CRC) ends a 16-slot round and drops a
pending answer **before** its own effects. `commit_eof` clears the pending
answer whatever `sent` says. A 16-slot inventory commit sets `inv_slot`,
`inv_cur` = 0 and `inv_low` = !Data_rate_flag; the round end clears them.

**Mode filter** (non-inventory) **[std-check]**:

| Request | READY | QUIET | SELECTED |
|---|---|---|---|
| non-addressed (Select 0, Address 0) | process | silent | process |
| addressed, our UID | process | process | process |
| addressed, other UID | silent | silent | silent (Select: → READY) |
| Select flag (Address 0) | silent | silent | process |
| Select and Address both 1 | silent | silent | silent |

Inventory: READY and SELECTED process, QUIET silent **[std-check]**.
Inventory_flag (b3) = 1 with cmd ≠ 01 (e.g. NXP Inventory Read A0/A1) →
silent, `IGN_FORMAT`, `on_custom` not called (slotted custom commands are
M3); cmd 01 with b3 = 0 → silent, `IGN_FORMAT`. An inventory-flag request
never gets an error answer **[std-check]**.
**Sub-carrier_flag 1** → `kind` NONE, `ign = DUAL_SUB` (the answer is
suppressed). Effects that need no answer still apply: the new-frame rule
(round end, pending dropped), 02 ours → QUIET, 25 other UID while
SELECTED → READY. Effects tied to an answer (memory writes, locks,
Select ours, Reset to ready, a new inventory round) are **not** applied,
as for a NOW answer with `sent == false`. Data_rate_flag 0 → answer at low
rate. Protocol-extension flag → `ERR_FORMAT` if the request
is for us (silence for inventory) **[std-check]**. RFU b8 ignored. Option
flag ignored where the command does not define it (01, 02, 25, 26, 2B, 2C)
**[std-check]**. **Option flag 1** on 21, 22, 24, 27–2A: **every** answer is
ON_EOF, error answers included (`01 02`, `01 10`, `01 11`, `01 12`, all
fit `pend[4]`); ISO: the VICC "shall wait for the reception of an EOF …
and upon such reception shall return its response" **[std-check]**.

**Commands** (answer = `00 …` or `01 <err>`; errors only when the request is
for us, never for 01/02):

| Cmd | Answer / effect |
|---|---|
| 01 Inventory (b3 = 1) | AFI (if present) must match, mask must match; 1 slot → NOW `00 DSFID UID`; 16 slots: slot s = `iso15693_inv_slot`, s = 0 → NOW, else NONE with `inv_slot = s` (commit stores `inv_low`) |
| lone EOF | round active: `inv_cur++`, = slot → NOW inventory answer at `inv_low` (round ends); pending option answer → NOW pending at `pend_low`; else NONE |
| 02 Stay quiet | addressed + ours → QUIET, never answers |
| 20 Read single | blk < nblocks: `00 [sec] data`; else `10` |
| 21 Write single | par = blk + bsize bytes (else `02`); blk ≥ n → `10`; locked → `12`; write. Option 0 → every answer NOW (`00` or the error); option 1 → every answer ON_EOF (`00` or the error) |
| 22 Lock block | `10` / already `11` / lock; option as 21 |
| 23 Read multiple | count = par[1] + 1; first + count ≤ nblocks (16-bit) else `10`; answer > cap for the rate → `0F` **[std-check]** |
| 24 Write multiple | count = par[1] + 1, par = 2 + count·bsize bytes (else `02`); range check `10`; any block locked → `12`, nothing written (atomic); option as 21 |
| 25 Select | addressed only: ours → SELECTED, `00`; other UID while SELECTED → READY, silent |
| 26 Reset to ready | → READY, `00` |
| 27/28 Write/Lock AFI | locked → `12` / `11`; option as 21 |
| 29/2A Write/Lock DSFID | as 27/28 |
| 2B Get system info | `00 0F UID DSFID AFI (nblocks−1) (bsize−1) IC_ref` |
| 2C Get multiple block security status | count = par[1] + 1, range `10`; `00` + 1 byte per block (b0 = locked) |
| A0–DF, own mfg, b3 = 0 | `on_custom` (len 0 = silence) or `01`; foreign mfg → silent |
| other | `01` |

### 9.3 Personality `iso15693_generic.h`

```c
void iso15693_generic_card(iso15693_card_t *c, uint8_t mem[28 * 4], const uint8_t fid[8]);
```
- UID (air) = `fid[3..7]`, then `01` (uid[5], ICODE family code
  **[std-check]**), `04` (NXP), `E0`. uid[4] bits 4..3 (UID bits 37..36,
  1-indexed) are the NXP ICODE type indicator: forced to the SLIX value
  `10b`, `uid[4] = (fid[7] & 0xE7) | 0x10` **[dsheet-check]** (§14.8:
  NXP TagInfo / a phone must identify the card as SLIX). The caller's `mem` and `fid` must
  outlive the card (pointer kept, as 14B O-S2.5).
- 28 blocks × 4 B, IC ref `01` **[std-check]**, DSFID 00, AFI 00, no locks.
- Block 0 = T5T CC `E1 40 0D 01`: MLEN × 8 = T5T_Area size, which
  excludes the 4-byte CC → (112 − 4)/8 = 13 = 0x0D (104 bytes)
  **[std-check: NFC Forum T5T]**; NXP factory parts use 0x0E (over-claims
  the CC). Block 1 = `03 00 FE 00` (empty NDEF TLV + terminator), rest 0.
  §14.8 adds a phone NDEF write-to-full test.
- `on_custom` NULL (err 01 for own-mfg custom commands; SLIX would answer
  several — §14.8). The card image is "SLIX-like"; it is **not** a byte
  copy of any datasheet.

### 9.4 Geometry note

`nblocks`/`bsize`/`ic_ref` are image data, so iSLI / iSLIX / iSLIX2 /
iSLI_L / Tag-it come with M3 as table rows; `ISO15693_VICC_BLOCKS_MAX` and
`bsize` ≤ 32 bound them. The bound was 64 (Tag-it HF-I Plus); S4 raised it
to 80 for the 80-block SLIX2 (lead ruling O-17, §15 S4 O-S4.8).

### 9.5 `iso15693_vcd.h`

```c
#define ISO15693_WAIT_T1    0u   /* answer t1 after the EOF */
#define ISO15693_WAIT_WRITE 1u   /* answer up to 20 ms after the EOF */
#define ISO15693_WAIT_NONE  2u   /* TX only: delay = window = rx_max = 0 */
typedef rf_status_t (*iso15693_vcd_xfer_fn)(void *ctx, const uint8_t *wire, uint32_t n /* 0 = lone EOF */,
                                            uint32_t wait, uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);
                                            /* wire / rx incl. CRC; rx_max sizes the window */
typedef void (*iso15693_vcd_delay_fn)(void *ctx, uint32_t us);   /* IRQs on */
#ifndef ISO15693_VCD_DEPTH_MAX
#define ISO15693_VCD_DEPTH_MAX 4u
#endif
_Static_assert(ISO15693_VCD_DEPTH_MAX >= 1u && 4u * ISO15693_VCD_DEPTH_MAX <= 16u, "mask fits uint16_t");
#define ISO15693_VCD_STACK (15u * ISO15693_VCD_DEPTH_MAX + 1u)   /* 61 */
typedef struct { uint16_t mask; uint8_t len, rsvd; } iso15693_vcd_mask_t;
typedef struct {
    iso15693_vcd_xfer_fn xfer; iso15693_vcd_delay_fn delay; void *ctx; uint8_t last_err;
    iso15693_vcd_mask_t stack[ISO15693_VCD_STACK];   /* inventory DFS, 244 B, never on the C stack */
} iso15693_vcd_t;
typedef struct { uint8_t uid[8], dsfid; } iso15693_inv_t;
rf_status_t iso15693_vcd_inventory(iso15693_vcd_t *v, bool afi_en, uint8_t afi, uint8_t depth_max,
                                   iso15693_inv_t *out, uint32_t max, uint32_t *n, uint32_t *collisions);
rf_status_t iso15693_vcd_sysinfo(iso15693_vcd_t *v, const uint8_t *uid, iso15693_sysinfo_t *s);
rf_status_t iso15693_vcd_read(iso15693_vcd_t *v, const uint8_t *uid, uint8_t first, uint16_t count,
                              uint8_t bsize, bool sec, uint8_t *out, uint32_t out_max, uint8_t *sec_out);
rf_status_t iso15693_vcd_write(iso15693_vcd_t *v, const uint8_t *uid, uint8_t blk, const uint8_t *data,
                               uint8_t bsize, bool option);
rf_status_t iso15693_vcd_lock(iso15693_vcd_t *v, const uint8_t *uid, uint8_t blk, bool option);
rf_status_t iso15693_vcd_simple(iso15693_vcd_t *v, uint8_t cmd /*02,25,26*/, const uint8_t *uid);
rf_status_t iso15693_vcd_raw(iso15693_vcd_t *v, const uint8_t *tx, uint32_t n, uint32_t wait,
                             uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);   /* CRC appended / checked + stripped */
```
- Flags: `ISO15693_VCD_FLAGS_BASE` | Address (uid != NULL) | Option. An
  error answer → `RF_NAK`, `last_err` = code; transport RF_OK with a bad
  CRC → `RF_CRCERR`.
- **Inventory.** 16 slots: the request (slot 0), then 15 lone-EOF xfers
  (`n = 0`), `rx_max` 12. Per slot: valid answer → record (dedupe by UID);
  `RF_COLLISION` / `RF_FRAMEERR` / `RF_CRCERR` / `RF_OVERFLOW` → collided
  slot (push (mask | s << len, len + 4) if depth < `depth_max`, else
  `collisions++`); `RF_NORESP` → empty; other transport errors abort.
  `depth_max` > `ISO15693_VCD_DEPTH_MAX` → `RF_PARAM`. DFS on
  `v->stack` (≤ 15·(depth − 1) + 16 = 61 entries), no recursion. Returns `RF_OK` if n > 0, else `RF_NORESP` (or `RF_COLLISION`
  with only collisions).
- **Read.** Chunks of min(`ISO15693_VCD_READ_CHUNK`, (RD_RX_MAX − 3) /
  (bsize + sec)) blocks; Read Multiple, falling back to Read Single per
  block on error 01/02; `RF_OVERFLOW` if `out_max` is short.
- **Write / lock.** Option 0: `WAIT_WRITE`, `rx_max` 4. Option 1: the
  request with `WAIT_T1`, `rx_max` 4 (robustness against a VICC that
  answers an error at once: `01 xx` there → `RF_NAK`, `last_err`, no EOF;
  `RF_NORESP` is the normal case), then `delay(ISO15693_VCD_OPT_EOF_DELAY_US)`,
  then a lone EOF with `WAIT_T1`, `rx_max` 4 (`00` → OK, `01 xx` → `RF_NAK`).
- **`iso15693_vcd_simple`.** 02 Stay quiet → `WAIT_NONE`, success = the
  transport's RF_OK (Stay quiet never answers); 25 / 26 → `WAIT_T1`,
  `rx_max` 4, success = answer `00`.
- Length checks never wrap (14B R-S2.1); tx + CRC > 64 → `RF_PARAM`, no
  transport call.

## 10. Reader binding (`iso15693_reader_rf.h`, S4, flash)

```c
rf_status_t iso15693_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait,
                             uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);
void        iso15693_rf_delay(void *ctx, uint32_t us);
iso15693_vcd_t *iso15693_reader_rf_vcd(void);
bool        iso15693_rf_field_on(void);   /* rf_field_on + ISO15693_RD_FIELD_GUARD_US busy wait, IRQs on */
```
1. **Encode** (`n == 0` → `encode_eof`) into a static SRAM
   `rf_action_t[ISO15693_PCD_ACTIONS_MAX]`.
2. **Transfer**: `unit_nfc` 32, `tx_mod` `ISO15693_RD_TX_MOD` (OOK),
   `rx_meter` ENV, gap `RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC)`, delay 4064,
   window per §2.4 with `rx_max` clamped to `ISO15693_RD_RX_MAX`; WAIT_NONE
   → `rx_delay_nfc` = `rx_window_nfc` = `rx_max` = 0 (`xfer_body` waits
   `d_ticks` and `w_ticks` even with `rx_max` 0, IRQs masked; fwtest
   checks the zeros).
3. **Decode**: `iso15693_rx_starts` in place on the word buffer, then
   `iso15693_rx_decode`; precedence §5.3; a diag struct (words, STARTs,
   sof/eof, viol_bit) for the demo.
- Static asserts (S4, `rf_engine.h` visible): `ISO15693_PCD_TX_UNIT_NFC ==
  RF_ENGINE_RX_UNIT_NFC`, `ISO15693_WIRE_MAX == ISO15693_VCD_TX_MAX`,
  `ISO15693_RD_RX_DELAY_NFC % 32 == 0`, the worst xfer (64-byte request +
  56-byte answer, T1; 17-byte write, WRITE) ≤ `RF_ENGINE_MAX_XFER_NFC`.

## 11. Tag engine (`iso15693_tag_engine.h`, S4, SRAM)

```c
typedef struct {
    uint32_t frames, lone_eofs, crc_err, frame_err, answered, late, rx_overrun, field_resets,
             dual_sub, low_rate, coding256, ignored, too_long, clock_catchups, clock_gaps;
} iso15693_tag_stats_t;
bool iso15693_tag_engine_init(void);   /* rf_engine_init + rf_tag_init + rf_tag_chip_init_ex(16) + rf_tag_env_rx_init */
rf_status_t iso15693_tag_engine_run(iso15693_vicc_t *v, uint32_t duration_us, iso15693_tag_stats_t *st);
```
**Loop.**
1. `rf_tag_chip_session_start()`; start the env RX (`e16` → `e32`), decoder
   `_start`. **IRQs enabled.**
2. Each iteration reads **"now" BEFORE the pop** (`now_tick` with IRQs
   masked around the clock read only, as 14B S4 loop step 2): every word
   with a time ≤ now − lag is then already queued, so an ISR between the
   two cannot make `_idle` assert a quiet stretch that holds a queued
   edge. Pop → `rf_env_acc_step` → edges (fall = t − G_eff, rise = t) →
   `_edge`; pop empty → `_idle(now)` (env frame). Clock: a read gap >
   `ISO15693_TAG_CLOCK_STALE_US` 400 → catch up on the µs timer (67.8 ticks
   per µs, Q8 17357; `clock_catchups++`); > `_CLOCK_MAX_US` 200000 →
   session restart (`clock_gaps++`). The env restart after every TX is the
   re-anchor (14B O-S4.6). `rf_tag_env_rx_overrun()` → env restart,
   `rx_overrun++`; `iso15693_vicc_frame_error` only if the decoder was in
   DATA (a frame was lost); in HUNT / SOF2 a plain restart (another tag's
   answer must not end our 16-slot round).
3. **EOF** (frame): **mask IRQs**. CRC (`iso14b_crc_ok`, n ≥ 3): bad →
   `crc_err`, `frame_error`, restart RX, unmask. Good → `prepare(in, n − 2)`;
   NOW → append CRC, `iso15693_vicc_chips(…, low_rate)`. Keep popping to
   **DONE** (rise), bounded by `pause_max_ticks`.
4. **LONE_EOF**: mask IRQs; `prepare_eof`; NOW → chips.
5. **DONE / LONE_EOF with an answer**: `t_tx` per §2.5 (32-bit check: > 1
   tick past → `late`), `rf_tag_tx_chip16_at((uint16_t)t_tx, words,
   nchips)`; `commit(sent = (st == RF_OK))` / `commit_eof`; for no answer,
   commit immediately. Restart env RX, new decoder, **unmask IRQs**.
6. **ERR** → `frame_err`, `frame_error`, restart decoder (IRQs stay on);
   an ERR returned by `_edge` on a **fall re-feeds that fall** to the new
   decoder (it may be the next request's first SOF pause: a 1-of-256
   symbol is 65536/fc ≫ t2, so after a missed EOF the decoder is still in
   DATA when the next SOF arrives). **As built [O-S1.11]:** a fall is
   confirmed one call late (next edge or `_idle`), so S4 asks
   `iso15693_tag_dec_err_fall()` for the fall behind an ERR and feeds it
   first, then the edge of the `_edge` call that returned the final result
   (any final result: that edge is never used).

**IRQ policy (C5).** Enabled during HUNT and DATA (1-of-256 frames last up
to 64 × 4.83 ms = 309 ms; event times are PIO prefix sums, so ISR latency
does not skew them; the FIFO covers ≥ 75 µs). Masked from EOF / LONE_EOF
detection through the TX end: ≤ 49.7 ms (§7.1).

**Run boundary (review fix [R-1]).** Each run starts with
`iso15693_vicc_frame_error(v)` (a 16-slot round or a pending option-1 answer
never spans the time between runs, when the tag does not listen), and a run
ends only when no round / pending answer is open (bounded by the run grace);
§15 "Review fixes".

**Field and housekeeping.** `rf_tag_rx_level()` low at every idle sample
for > `ISO15693_FIELD_GAP_US` → `iso15693_vicc_reset`, `field_resets++`.
No frame for `ISO15693_TAG_IDLE_RESET_MS` → env restart (re-anchor; 32-bit
sums, 16-bit TX start). No threshold recalibration inside the engine
(§8: demo only).

## 12. Demo, build (S4)

- **`RF2040_DEMO_15693`** (reader). `iso15693_rf_field_on()`, 20 ms guard,
  reader-tap calibration, then every 500 ms: 16-slot inventory (flags 0x06,
  depth 2); print UIDs (MSB first), DSFID, collisions; on the first UID:
  addressed Get system info, then read all blocks in chunks and print hex;
  **no writes** unless `ISO15693_DEMO_WRITE` (default 0; owner's bench
  rule); field off between rounds.
- **`RF2040_DEMO_TAG_15693`** (tag). Generic card from the flash unique
  ID; calibrate (§8); run the engine in 2 s chunks, recalibrating between
  chunks; print stats and card memory changes.
- **Mutual exclusion.** At most one of TAG (± TAG_MF1), FELICA,
  TAG_FELICA, 14B, TAG_14B, 15693, TAG_15693: a counted CMake `foreach`
  replacing the pairwise checks.
- **`build.sh`.** Variants `iso15693` and `tag15693` at both ratios; every
  variant line passes all eight `-D` options (R9 hermetic rule).
- **check_ramfunc** (tag): roots `iso15693_tag_engine_run`,
  `rf_tag_tx_chip16_at`, `iso15693_tag_dec_edge/_idle`,
  `iso15693_vicc_chips`, `iso15693_vicc_prepare/_commit/_prepare_eof/
  _commit_eof/_reset/_frame_error`, `iso15693_parse_req`,
  `iso15693_inv_slot`, `iso15693_mask_match`, `iso14b_crc*`,
  `rf_tag_rx_level`; `--flash-ok` for `on_custom`.
- **README.** Milestones (M2c 15693), build options, variants.

## 13. Verification without hardware

All host tests run at both ratios (`tests/host/run.sh`).

**S1 — `test_iso15693_codec.c`** (+ `synth15693`):
- Reader TX: actions vs a bit model for every byte value and lengths
  1..64; E1 → pauses 384/128/640/896; SOF/EOF positions; pause_q 3/4 (falls
  on grid, 3 rises 32/fc earlier); terminator = 4 units; merge; 8n + 6
  count; `max`, n = 0, n = 65 → 0; `encode_eof` lead 8/131/1024 and range;
  `encode256` positions for every byte and its SOF.
- Accumulator: `rf_env_acc_step` == `iso14b_env_acc_step` ==
  `felica_env_events` on reader and tag word streams, 2³² wrap.
- Reader RX (synth VICC → reader env words): dense/sparse comparator, both
  polarities, subcarrier start phases 0..31/fc, duty 30..70 %, START
  jitter ±1/fc, drops 1.5 %, splits 6 %, ±500 ppm; t1 min/max; frames
  1..56 B and random data; window opened 896/fc before the SOF and cut
  mid-EOF (`RF_FRAMEERR`); noise before the SOF; no answer (`RF_NORESP`);
  overflow (`*len = max`); two VICCs with offsets 0, 8, 16, 24/fc and
  different UIDs → never `RF_OK` with wrong bytes (CRC-checked at the test
  level), `RF_COLLISION`/`RF_FRAMEERR` reported; a combined-impairment sweep
  with a documented residual (14B `test_rd_harsh` style).
- Tag RX (synth VCD → tag env words): 1-of-4 and 1-of-256, 100 % (pause
  81..128/fc) and 10 % (slow edges, shallow dips with ripple) shapes; every
  byte value; positions at ±tol (pass) and ±(tol + 16 ticks) (fail), both
  1-of-256 tolerances (near s ≤ 3, far nearest-odd); 1-of-256 rate offset
  **±516 ppm passes** (00/FF worst pattern), ±800 ppm passes, ±1000 ppm
  documented; negative and > L + tol `pos` → ERR without overflow; spikes (also on
  sample points); lone EOF (LONE_EOF with r0) vs SOF first pause; lone EOF
  followed by a frame ≥ t2 later; field drop (pause > max → ERR); two
  pauses in one symbol; missing symbol (`_idle` ERR); EOF mid-byte; 1..64
  B, overflow; back-to-back frames; 2³² wrap; EOF and DONE timing
  (`t_eof_rise` = START exactly); LONE_EOF not before f0 + 4964 ticks
  (as built f0 + 10044, D-S1.3) with `_idle(now)` semantics (§6.3); G = 200 streams with other-VICC
  fc/32 chatter between frames (no words, no state change).
- Chip encoder: vs a reference model at both rates; the §7.1 word
  patterns; nchips = `ISO15693_VICC_CHIPS`; tail 0; no write past
  ceil(nchips/32); `max_words` too small → 0; n = 162 high / 40 low OK,
  163 / 41 → 0.
- SRAM scan (as 14B S1): RAMFUNC objects at -O2/-Os/-O3, both ratios: no
  flash calls, no `__aeabi_*div`, no flash literal.

**S2 — `test_iso15693_{frame,cmd,vicc,generic,vcd}.c`**:
- CRC: §3.2 vectors (incl. the Annex `01 02 03 04` → `91 39`) through
  `iso14b_crc*` vs a bit-serial model, all single bytes, 2000 random
  frames.
- AFI matrix == `iso14b_afi_match`; UID print order.
- cmd: builder byte equality per command (block counts written as
  count − 1); parse rejects (§9.1); b5/b6 parsed by b3 (inventory vs
  select/address); slot/mask vectors 8/7/6 and slots straddling a byte;
  sysinfo parse of `00 0F … 1B 03 01`.
- vicc: the full mode-filter table × all commands × states; b3 = 1 with
  cmd ≠ 01 (A0 + mfg 04) → silent, cmd 01 with b3 = 0 → silent; inventory
  1/16 slots, AFI, mask; slot counting over lone EOFs and round end on a
  new frame; **low-rate 16-slot inventory: the slot-5 answer is low rate**;
  dual subcarrier: no answer, but the round ends, the pending answer is
  dropped, 02 → QUIET, 25 other UID → READY, writes not applied; low-rate
  flag; option-flag write → ON_EOF, memory written at commit, answer only
  on the next lone EOF, cancelled by any frame; **option 1 with an error
  (10/11/12/02) → ON_EOF error**; lock semantics 10/11/12; atomic write
  multiple; 23/2C with nb = 0x00 (one block) and with first + nb + 1 =
  nblocks + 1 → `10`, first = 0xFF no wrap; read-multiple cap → `0F` at
  low rate (28 blocks + sec) and OK at high rate; `commit(false)` for NOW
  applies nothing; prepare is `const` (memcmp of state before/after).
- vcd over a fake transport with 1..4 VICC models (the real `vicc`):
  collisions in slot 8 (`E0070000A1B2C3D8` vs `…78`) resolved by a 4-bit
  mask; depth limit counts collisions; `depth_max` 5 → `RF_PARAM`; read
  chunking 28 blocks → 4 chunks, fallback to Read Single on `01`; write
  opt 0 and opt 1 sequences (T1-window request, delay call, lone EOF);
  opt 1 with an immediate `01 12` → `RF_NAK`, no EOF; opt 1 with the error
  on the EOF → `RF_NAK`, `last_err` 12; stay quiet = `WAIT_NONE`, success
  without an answer; R-S2.1 fault modes (overlong RF_OK, zero bytes,
  RF_OVERFLOW status, n = UINT32_MAX → `RF_PARAM` without a call).
- RAMFUNC object scan (14B O-S2.4 rules) for `iso15693_parse_req`,
  `_inv_slot`, `_mask_match`, `_afi_match`, `vicc_prepare/_commit/_eof/
  _reset/_frame_error` (no `__aeabi_llsr`, no flash calls).

**S3 — PIO / HAL**:
- `pio_prog_check`: **unchanged** (it traces the c-sdk helper calls;
  `_ex(16)` calls the unchanged `rf_tag_chip_init()` with
  `RF_TX_CHIP_CLKDIV` and then rewrites SM2 CLKDIV in `tag.c`); PIO totals
  unchanged (PIO0 25, PIO1 31).
- `test_pio_sim.py`: chip SM at ÷50/÷20 (80-tick chips, lead 0, autopull
  boundary, stall level, re-arm); `rf_rx_env` at ÷5/÷2 on 15693 pause
  traces at G = 200 (100 % 81..128/fc pauses, 10 % dips with ripple,
  1-of-256 gaps up to 65536/fc, fc/32 80-tick chatter → no words):
  START = rise 0..3 ticks, END − 200 = fall −4..+2.
- `test_tx_rearm.py`: chip SM2 re-arm at the doubled divider.
- `fwtest_tag_14b_hal.c` / `test_tag_14b_hal.py` (+ a 15693 section):
  the `_ex(16)` SM2 CLKDIV register write (50 | 20) is checked **here**;
  `_ex(8)` == `rf_tag_chip_init`, second call with another value false,
  chip16 `limit_us` (nchips + nchips/4) and `RF_PARAM` cases.
- Codegen identity (§7.2) in all existing variants × both ratios.

**S4**:
- `test_air15693.c` + `air15693.[ch]`: `iso15693_vcd` ↔ `iso15693_vicc`
  through `pcd_encode` → synth → tag env words → `rf_env_acc` →
  `tag_dec` (fed as §11) → CRC → prepare/commit → `vicc_chips` → synth →
  reader words → `rx_starts` → `rx_decode`, with t1/window timing: 1..3
  cards, collision + mask split, sysinfo, full read, write opt 0/1, lock,
  stay quiet, select / reset to ready, low-rate request (tag side via raw).
- `fwtest_iso15693_tag_engine.c` (mocked HAL): t_tx = rise + 21760 −
  lag ticks exactly; lone-EOF slot answers; pending answer; bad CRC silence
  and round end; dual-sub silence; low-rate chips; `late`; overrun in
  HUNT → plain restart (round kept), in DATA → `frame_error`; a 100 µs
  "ISR" between the now read and the pop never yields a false LONE_EOF;
  clock catch-up at 400 µs and restart at 200 ms (no restart after a
  49.7 ms masked TX); ERR fall re-fed as the next SOF; field reset; IRQ
  mask/unmask points; commit for every frame; no recalibration call.
- `fwtest_iso15693_reader_rf.c`: OOK + ENV descriptor, delay 4064, windows
  per wait kind and `rx_max` clamp, EOF-only xfers, TX-only xfers with
  `rx_delay_nfc` = `rx_window_nfc` = `rx_max` = 0, cap → `RF_PARAM`,
  status precedence.
- Builds: all variants × both ratios, 0 warnings, `check_boot2`,
  `check_ramfunc` OK; `run.sh` all PASS.

**S5 — m0sim `check_budget.py --variant iso15693`** (both ratios, both
boards), script: 1-slot and 16-slot inventory (lone EOFs), stay quiet,
select, sysinfo, read multiple 28 + sec, option-1 write + EOF, a 1-of-256
request, a 10 % ASK trace:
- first chip at t_eof_rise + 21760 − lag ticks; first load-on chip at
  +768/fc; t1 inside 4320..4384/fc, never early;
- chips exactly 80 ticks, 8 pulses per half-bit, SOF/EOF shapes, load off
  at the end; decoded bytes and CRC = an oracle VICC;
- answers only in the right slot; silence for stay quiet / bad CRC;
  option write answers only after the EOF;
- the 162-byte encode within the t1 budget at 10·fc (42164 clk); decoder
  ≤ 200 clk per call; IRQ-masked stretch ≤ 50 ms; no env overrun during
  RX, no SM2 underrun;
- ntag, mf1, felica, iso14b variants unchanged (no 14B source change: C2).

## 14. Bench gates (hardware; not closable on the host)

1. **Reader pause** at the antenna, both ratios, with 3-Q and 4-Q pauses
   (`ISO15693_PCD_PAUSE_Q`), pass/fail: width 6.0..9.44 µs; time below 5 %
   of the carrier ≥ 2.1 µs; rise/ringing time ≤ 4.5 µs **[std-check:
   15693-2 100 % ASK pause shape]**; Q ≈ 2 tank; 1-of-4 positions
   (test-plan §6 table: 9.44 µs, symbols, t1 320.9 µs).
2. **Reader-tap fc/32 visibility** (ICODE SLIX, ST25TV, 0–3 cm): polarity;
   START→START 800 ± 6 | 320 ± 3 clk; words per byte ≈ 128; TH_PCT sweep
   1..6 % (pass: ≥ 7/8 occupied slots per M half, ≤ 1 per U half over 100
   answers); two-card 16-slot inventory with mask split.
3. **Tag ENV** under the D4 clamp: 100 % pauses and 10 % dips detected;
   10 % dips stay below the threshold ≥ 191 ticks (2.8 µs, G = 200);
   comparator **rise lag** → `ISO15693_TAG_RISE_LAG_TICKS`; our t1 at the
   antenna 4352 ± 32/fc against a real reader (Android NfcV, a 15693 desktop
   reader).
4. **Tag load modulation** at fc/32 with 16/fc chips seen by real readers at
   both ratios and both boards (T3.3).
5. **1-of-256 and low data rate** interop with a reader that sends them;
   measured reader fc offset (expected ≤ 516 ppm; decoder holds ≈ 840 ppm).
6. **Option-flag writes** against a real Tag-it/SLIX (owner OK required).
7. **Reader 10 % ASK** depth (9.9 % @25) — decides the per-xfer CC field;
   rise/fall times and modulation index at the antenna, both ratios,
   pass/fail per 15693-2 **[std-check]**.
8. **SLIX behaviour** for unknown/custom commands, the [std-check]
   mode-filter cells, option-flag-1 error answers (ON_EOF vs immediate),
   against a real tag; NXP TagInfo / a phone identifies our UID as ICODE
   SLIX (type bits, §9.3); phone NDEF write-to-full with CC MLEN 0x0D
   (no write past block 27, no error 10).
9. **IRQ-masked ≤ 50 ms** stretches vs the M3 host links.

## 15. As built

(Filled in per slice. Deviations (D) and decisions this contract left open
(O) are mirrored as `[D-S1.n]` / `[O-S1.n]` in headers and sources.)

### S1 as built (pure PHY codec)

Files: `src/iso15693/iso15693_codec.[ch]`, `src/proto/rf_env_acc.h`,
`tests/host/synth15693.[ch]`, `tests/host/test_iso15693_codec.c`;
`run.sh`: INC += `src/iso15693`, PURE += `iso15693_codec.c` and
`synth15693.c`. S1 does not include `iso15693_frame.h` (S2): the PHY units
and every §2.3 default live in `iso15693_codec.h` (`ISO15693_PHY_*`,
`ISO15693_TAG_*_TICKS`, `ISO15693_WIRE_MAX` 64, `ISO15693_VICC_WIRE_MAX`
162 / `_LOW` 40); each default is `#ifndef` and static-asserted inside its
accepted range. CMakeLists.txt is untouched (S4). `rf_env_acc.h` is
header-only (`static inline`, always_inline) and is cross-checked word for
word against `iso14b_env_acc_step` and `felica_env_events` on reader and
tag streams, including the 2³² wrap (`test_env_acc`).

**Decisions (O).**
- **O-S1.1 reader TX pause slots.** Every pause sits in a 4-Q slot on the
  128/fc grid and takes the slot's first `pause_q` units; a 3-Q pause
  rises 32/fc earlier and the rest of its slot is carrier. The action
  length is `32 + 128 n + 16` units = `iso15693_pcd_tx_nfc(n)` / 32
  whatever `pause_q` is; the EOF pause rises `4 + (4 − pause_q)` units
  before the action end (4 with the default): S4's `T_end` must subtract
  it. Run-length merged, `8 n + 6` actions (1-of-256: `2 n + 6`). `tx_nfc(0)`
  = the lone EOF with the default lead (`131·32 + 256` = 4448); n > 64 → 0.
- **O-S1.2 lock.** A chain of `lock_pulses` (16) STARTs at P ± 6/fc; a
  2P ± 6/fc step counts as two periods; a START < P − 6/fc after the chain
  end, or between 1P + 6/fc and 2P − 6/fc, is skipped (noise, unmerged
  split); a longer pause restarts the chain. Phase = the chain's first
  START + the mean residue (wrapped to ±P/2) of the chain. The SOF anchor
  is tried at k = 0, 1, −1, 2, −2 periods back from the phase, maximising
  matched slots of M M M U M, and must then classify exactly as M M M U M.
- **O-S1.3 half classes.** M = ≥ `half_min` (4) of 8 slots occupied, U =
  ≤ 1, else weak (W). (M, W) / (W, M) decode with the weak half as U;
  (W, W) is (M, M); (U, W) / (W, U) are (U, U). Tracking: per bit the grid
  moves by ¼ of the mean error of the M half's STARTs within ±P/4 of their
  slot centres (integer division in flash code; the reader decoder is not
  RF_RAMFUNC).
- **O-S1.4 EOF.** At a byte boundary, M U M M M followed by **three U
  halves** (the EOF's trailing 24 nc; a window cut there reads the same):
  RF_OK with ≥ 1 byte, RF_FRAMEERR with no byte. `sof_cyc` = slot-0 centre
  of the SOF burst's first half; `eof_cyc` = the EOF's last slot centre +
  P/2 (= `sof_cyc + (40 + 16·8n + 39)·P + P/2`).
- **O-S1.5 violation bookkeeping.** "Later activity" (§5.3 step 6) = a
  START at or after the end of the violating bit's second half. `viol_bit`
  = the violating bit's index from the first data bit; > max bytes →
  RF_OVERFLOW, `*len = max`; `*len` = bytes stored on every error.
- **O-S1.6 `iso15693_tag_dec_t`**: plain struct, 64 B on the RP2040 + the
  caller's buffer (60 B before the review: + `t_hi` for D-S1.3; the EOF
  event, the D-S1.3 carrier flags and the O-S1.11 ERR-fall flag share one
  flag byte); tag-decoder states are one-hot bits tested with `&` (14B
  O-S1.6).
- **O-S1.7 tag RX timeouts.** A low longer than `pause_max_ticks` (1280)
  in P0 returns to HUNT silently (no frame has started: field ramp, another
  reader; the carrier count restarts at its end); from SOF2 on it is ERR.
  The timeout (the level held through `t − 1` / `now − lag`) catches a low
  of ≥ pmax + 2 ticks, the rise-side check exactly pmax + 1 (both pinned by
  exact-edge tests: pmax passes, pmax + 1 fails in P0, DATA and the EOF).
  LONE_EOF timing: D-S1.3 (f0 + 10044 ticks through `_idle(now)` with the
  lag `ISO15693_TAG_DEC_LAG_TICKS` 4). Edge use after a final result:
  O-S1.11. If one call both recognises the EOF and completes, it returns
  EOF and the next call DONE. Data position: `pos = f − g` is unsigned, so
  a negative position wraps above L + tol_max and the one compare `pos >
  L + tol_max` is §6.3's "negative or > L + tol → ERR before the
  multiply". 1-of-256 slot: s = round(pos/640) as `q = (pos + 320) >> 7;
  s = (q·52429) >> 18` with a ±1 correction (no division); tolerance per
  O-S1.10.
- **O-S1.8 spike window.** A pending edge is cancelled by an opposite edge
  at `t − t_pend` in **−16 .. spike − 1** ticks (unsigned compare with a
  +16 bias), not 0 .. spike − 1: a one-edge high reports its fall (END −
  G, quantised 0..3 ticks early) up to 3 ticks before its rise (START,
  0..3 late), so a short high inside a pause arrived "backwards" and
  escaped the filter. (The 14B tag decoder had the same unsigned compare;
  S4 probed it and fixed it the same way: §15 S4 "O-S1.8 in the 14B
  decoder".)
- **O-S1.9 chip encoder fills.** `iso15693_vicc_chips` fills constant runs
  through a helper whose value is hidden behind an empty `asm`: GCC turned
  the loops storing 0 / 0x55555555 into `memset` calls (flash libc) at
  -O2/-Os/-O3.

- **O-S1.10 1-of-256 slot tolerance (review).** §6.3 picks tol256 by the
  rounded slot (s ≤ 3) and folds even s ≥ 4 to the nearest odd slot with
  tol256_far; taken literally, byte 0x01 (s = 3) failed at +281..+319
  ticks but passed again at +320..+560 (rounded to s = 4, folded down to
  3, far tolerance). As built the slot **after** the fold decides: s ≤ 3
  tol256 on both sides, odd s ≥ 5 tol256_far, so every slot accepts one
  interval (0x01: 1640..2200; 0x02: 2640..3760 ticks; EOF s = 2: ±280).
  The far side of s = 3 needs no more: s = 3 is ≤ 328960 ticks from the
  previous fall (169.7 ticks of drift at 516 ppm). `test_tag_slots`
  sweeps every delta −700..+700 ticks for 12 slot cases.
- **O-S1.11 re-feed rule (review; §11 step 6).** A fall is pending until
  the next edge or `_idle` confirms it, so the ERR that a bad data fall
  causes surfaces one call late, never from the `_edge` call of that fall.
  `bool iso15693_tag_dec_err_fall(d, &t)` (RF_RAMFUNC) reports the fall
  behind an ERR: a bad position, an even slot other than the EOF, an EOF
  mid-byte or with no byte; not timeouts (missing symbol, field gap) and
  not overflow. S4 on a final result: restart the decoder, feed the ERR
  fall first (if any), then the edge of the `_edge` call that returned the
  final result (DONE / LONE_EOF / ERR from `_edge` never use their edge;
  in the spike path the edge only cancelled a pending one, so feeding it
  again is harmless). Codec-level test (`test_tag_engine`, an S4-loop
  model): a 1-of-256 frame loses its EOF, the next request comes t2 +
  0..4000 ticks later (1-of-4 and 1-of-256): ERR (2 bytes) then DONE with
  the request; without the re-feed the request is lost. Limit (inherent in
  1-of-256): when the open symbol's last byte is ≥ 0xEE, the next SOF's
  first pause falls inside that symbol and can pass for a data byte; the
  request is then lost safely (ERR, no lone EOF; tested with 0xF8).

**Deviations (D).**
- **D-S1.1 activity without a lock → RF_FRAMEERR.** §5.3 returns
  RF_NORESP when no 16-chain locks. Two VICCs 16/fc apart cancel the SOF
  and every agreeing bit (the summed load hides the subcarrier), and their
  disagreeing bits shift the START phase by P/2 per half, so no 16-chain
  exists although the slot is not empty; the §13 collision item (offset 16
  must report COLLISION/FRAMEERR, never NORESP) fails. As built: no lock
  but a chain of ≥ 8 STARTs (`ISO15693_PHY_HALF_PERIODS`) → RF_FRAMEERR;
  otherwise RF_NORESP. §9.5 already counts RF_FRAMEERR as a collided
  slot, so inventory sees the collision.
- **D-S1.2 (M, M) with nothing after it → RF_FRAMEERR.** §5.3 step 6 makes
  (M, M) a collision wherever it falls, and (U, U) a truncation only with no
  later activity. As built, both kinds follow the (U, U) rule: with no
  later START the result is RF_FRAMEERR. A window cut inside the EOF
  (§13: "cut mid-EOF → RF_FRAMEERR") reads M U | M M at a byte boundary,
  i.e. (M, M) with nothing after it, which the contract rule would call
  RF_COLLISION. Real collisions keep modulating after the first violation,
  so the collision tests still see RF_COLLISION (offsets 0, 8, 24/fc).

- **D-S1.3 lone EOF qualification (review).** §6.3 reports LONE_EOF for
  any pause with no fall up to f0 + 4480 + tol256. Inside a 1-of-4 frame a
  pause followed by a symbol of equal or higher value is followed by ≥
  1024/fc of carrier, so a decoder that (re)starts mid-frame (an ERR, an
  env overrun restart, which §11 keeps for the 16-slot round) or misses an
  SOF pause (a weak 10 % dip) reported a lone EOF while the VCD was still
  transmitting (reviewer probes: false LONE_EOF ~0.85 ms before the real
  EOF). The carrier-before rule alone does not cover a missed **first** SOF
  pause (the second one then has the long idle carrier before it), so both
  rules are built:
  - **LEAD:** P0's fall must come after ≥ `ISO15693_TAG_LONE_LEAD_TICKS`
    10240 (2048/fc) of carrier seen by **this** decoder: since its last
    rise (in HUNT; a field gap or a pause ending after the decoder start
    restarts it), or since its first call (an `_edge`: its time; `_idle(now)`:
    now − G − lag; a fresh decoder knows nothing before that, so a re-fed
    fall is never a lone EOF). The longest carrier inside a 1-of-4 frame is
    1664/fc = 8320 ticks (+ a pause 640 + the first-call offset 204 = 9164);
    ISO puts ≥ t2 4192/fc before a lone EOF, the rf2040 VCD 131 Q =
    4192/fc, and the engine's env restart after a TX sees ≥ t2 − CPU.
    Static-asserted 9164..16384. Sticky once reached in HUNT (no int32 wrap
    on a long idle).
  - **QUIET:** no fall for `ISO15693_TAG_LONE_QUIET_TICKS` 9840 (1920/fc,
    the latest first data fall after SOF pause 1, + tol4) after P0; any
    earlier fall that is no SOF spacing is the new P0 (whose carrier is <
    QUIET < LEAD: never a lone EOF). This covers a missed second SOF pause
    (next fall ≤ 9600 ticks) and both missed (data→data ≤ 8960).
  - **Cost:** the decision moves from f0 + 4964 to **f0 + 10044 ticks**
    (§2.5): slack to `t_tx` 12121..12356 ticks = 60605 clk @25, 24242 clk
    @10 (minus the TX ahead: 59245 / 22886 clk) for `prepare_eof` + the
    chips of a ≤ 12-byte inventory or pending answer (≈ 1–2k clk). S4/S5
    tests use f0 + 10044.
  - **Residuals (documented, tested where deterministic).** (a) 1-of-256:
    data pauses are up to 65536/fc apart, so a decoder that is out of sync
    in a 1-of-256 frame (missed SOF pause, restart, lost EOF without the
    O-S1.11 re-feed) still reports its data pauses as lone EOFs; locally a
    1-of-256 data pause is a lone EOF. It needs an active inventory round
    or a pending option answer **and** a desync inside a 1-of-256 request.
    (b) Frame tail: a desynchronised decoder reads the last data pause and
    the EOF as an SOF when the last symbol is 2 (640/fc: 1-of-4, missing-
    symbol ERR long before the next lone EOF) or 1 (896/fc: 1-of-256, which
    takes the next lone EOF as a data byte and ERRs later). Both fail safe
    (ERR, no transmission). (c) A damaged frame (one data fall a slot
    late), then a lone EOF t3 later: 203/256 lone EOFs recognised, 0 false
    (the rest end as ERR via (b) or a fake EOF).
  - Tests: `test_tag_lone_eof` (exact LEAD / QUIET boundaries, idle-first
    and edge-first starts, start inside a pause, > 2³¹-tick idle, spike
    after the deadline, synth lone EOFs with ≥ 12000 ticks of carrier and
    with only ~3167 (never LONE_EOF)), `test_tag_engine` (S4-loop model with
    the O-S1.11 re-feed: SOF pause 1, 2 or both missed × every first
    symbol; restarts after and inside every pause of 16 random frames;
    one data fall a slot late at every position; lost EOFs; 16-slot rounds
    at t3 and t2 spacing; a lone EOF t2 after a decoder start; field gaps).

**Collision and residual (documented).** `test_rd_collision`, two VICCs,
24 frames per offset, both polarities, dense/sparse/steady: offsets 0, 8,
24/fc → 24/24 RF_COLLISION, 16/fc → 24/24 RF_FRAMEERR (D-S1.1), at both
ratios; never RF_OK with wrong bytes. `test_rd_harsh` (random 1..54-byte
frames, dense and sparse, both polarities, duty 30..70 %, ±500 ppm):
profile 0 = every §13 reader-RX impairment at its limit at once (boundary
jitter ±1/fc, edge jitter, 1.5 % drops, 6 % splits, noise before the SOF);
profile 1 = beyond the contract (±1.5/fc, 3 % drops, 15 % splits,
±1000 ppm). Long run (`ISO15693_HARSH_N=10000`):

| | 25·fc | 10·fc |
|---|---|---|
| profile 0 | 7 / 10000 (0.07 %) | 3 / 10000 (0.03 %) |
| profile 1 | 30 / 10000 (0.30 %) | 31 / 10000 (0.31 %) |

No failure is RF_OK with a valid CRC and wrong bytes. The default run (250
frames) asserts ≤ 0.2 % (profile 0) and ≤ 3 % (profile 1). Every
single-family §13 case decodes 100 %. Tag side: 1-of-256 passes at ±516 and
±800 ppm (00/FF worst pattern); ±1000 ppm is ERR (documented, beyond the
≈ 840 ppm design); 1-of-4 passes at all of them.

**SRAM scan.** `iso15693_tag_dec_start/_edge/_idle/_result/_err_fall`,
`iso15693_vicc_chips` and an `rf_env_acc_step` wrapper, cross-built
(`arm-none-eabi-gcc -mcpu=cortex-m0plus`, -O2/-Os/-O3 × RF_SYS_PER_FC
25/10) and checked with `tools/check_ramfunc.py`: no flash calls, no
`__aeabi_*div`, no flash literal (0 failures, 0 warnings in all six).
SRAM code: 3028 B (-Os), 3778 B (-O2), 4322 B (-O3), equal at both
ratios (2472 / 3002 / 3502 B before the review fixes: `_edge` and
`_idle` inline `td_advance` / `td_transition` at several sites).

**Review fixes (independent S1 review, 5 findings).** Each was
reproduced first (reviewer probes `lone.c`, `lone2.c`, `refeed.c`,
`hole.c`, mutation log), then fixed with a test that fails on the old
behaviour:
1. (major) False LONE_EOF inside a 1-of-4 frame after a mid-frame restart
   or a missed SOF pause → **D-S1.3** (LEAD + QUIET). The probes now report
   no LONE_EOF (before: t_eof_rise 31760 / 13840, inside the frame).
2. (major) §11 step 6 could never re-feed the ERR fall (a fall's ERR
   surfaces one call late) → **O-S1.11**, `iso15693_tag_dec_err_fall()`,
   header rule rewritten. `refeed.c` case 2 (no ERR-fall re-feed) now ends
   without a false LONE_EOF (request lost), case 2b decodes the request;
   codec-level test in `test_tag_engine`.
3. (minor) 1-of-256 slot-3 tolerance hole (+281..+319 ERR, +320..+560
   accepted) → **O-S1.10**; `hole.c` +320..+560 now ERR; full delta sweep.
4. (minor) Untested reader-RX rules → `test_rd_lock` (anchor k = ±1, ±2;
   a 2P step; first START ±6/fc vs the mean residue; a P + 8/fc stream →
   RF_NORESP, P + 6/fc → RF_FRAMEERR; D-S1.1 bursts of 4..12 STARTs; one /
   two stray STARTs in the SOF's U half and each EOF trailing half; a
   modulated 6th / 7th / 8th EOF half) and `test_rd_track` (±1/fc-per-bit
   drift and 7/fc / 12/fc phase steps, `eof_cyc` exact against a model of
   the ¼-gain, ±P/4 tracker). No code change.
5. (minor) Rise-side pause_max checks "dead": they are the exact w =
   pmax + 1 boundary (the timeout covers ≥ pmax + 2), kept and pinned by
   exact-edge tests in P0, DATA and the EOF; the redundant `(int32_t)pos <
   0` guard is removed (O-S1.7: the unsigned compare covers it).
Mutation survey (the reviewer's 16 survivors + 18 mutants of the new
rules; both ratios): all killed except `sof2_restart_since0` (the carrier
of an SOF2-restart P0 counted from f0 instead of r0), which is equivalent:
such a fall comes < QUIET < LEAD after f0.

**Tests.** `test_iso15693_codec`: 13709 checks, 0 failures at 25·fc and
at 10·fc (12361 before the review fixes; 51361 per ratio with
`ISO15693_HARSH_N=10000` before them: the long harsh run was not repeated,
because the reader-RX code did not change). Full suite (`run.sh`): 43 PASS / 0 FAIL at
25·fc, 43 PASS / 0 FAIL at 10·fc, ratio-free `pio_check` and
`gen_felica_des --check` PASS, 1 SKIP (m0sim budget, no ELFs).

**Open items (S1).**
- S4: pass `merge_cyc` = 2/fc to `iso15693_rx_starts`; on every final
  result re-feed per O-S1.11 (the ERR fall from
  `iso15693_tag_dec_err_fall()` first, then the final `_edge` call's own
  edge); call `_idle` right after every decoder start (the first call
  starts the D-S1.3 carrier count; an env restart after a TX is then
  ≥ t2 − CPU before the next lone EOF); lone-EOF timing tests at f0 +
  10044 (D-S1.3, §2.5); add `iso15693_tag_dec_err_fall` to the
  check_ramfunc roots; subtract the EOF tail (O-S1.1) from `T_end`;
  static-assert the arena sizes against `ISO15693_PCD_ACTIONS_MAX` and
  `ISO15693_VICC_WORDS_MAX` (1307).
- S5: measure `_edge` / `_idle` against the ≤ 200 clk budget in m0sim
  (the D-S1.3 checks add a flag test per call and a compare in HUNT).
- Bench / §14.5: the D-S1.3 residual (a) with a reader that sends
  1-of-256 inventories.
- Bench: the harsh residual above and the 16/fc collision class (D-S1.1)
  on real VICCs.
- 14B note: `iso14b_tag_dec_edge` uses the same 0 .. spike − 1 window that
  O-S1.8 widened here; whether its quantisation can report a fall before
  its rise was not checked (not touched in this slice).

### S2 as built (pure protocol layer)

Files: `src/iso15693/iso15693_{frame,cmd,vicc,generic,vcd}.[ch]`,
`tests/host/test_iso15693_{frame,cmd,vicc,generic,vcd}.c`; `run.sh` INC +=
`src/iso15693`, PURE += the five sources (run.sh stays mode 644). Not added to
CMakeLists.txt (S4 owns the firmware build). `iso15693_codec.*` is S1's and
untouched; no 14B file changed (C2).

- **V-S2.1 CRC vectors.** All 15 vectors of §3.2 plus the Annex `01 02 03 04`
  -> `91 39`, `123456789` -> 0x906E and the residue 0xF0B8 agree between
  `iso14b_crc*` and the independent bit-serial ISO/IEC 13239 model (no
  disagreement); also every single byte, 2000 random frames 1..160 B with a
  single-bit-error check. AFI rule == `iso14b_afi_match` over all 65536 pairs.
- **D-S2.1 `iso15693_sysinfo_t.nblocks` is `uint16_t`** (1..256: the air byte is
  nblocks - 1, so 256 does not fit a `uint8_t`). `has` = info & 0x0F.
- **D-S2.2 `iso15693_ans_t` gains an effect record** (`eff` one-hot, `eff_blk`,
  `eff_val`, `eff_off` = offset of the write data in the frame, `eff_cnt`).
  `prepare` stays const; `commit` applies the record (memory write / block
  lock / AFI / DSFID) without re-parsing the frame. `iso15693_eff_t` values are
  one-hot.
- **D-S2.3 card geometry is validated** (review finding: an image with
  nblocks > 64 indexed `lock[8]` out of bounds in the tag path, and bsize > 160
  would overrun `ans.buf`). New flash function `bool iso15693_card_ok(const
  iso15693_card_t *)`: card != NULL, nblocks 1..`ISO15693_VICC_BLOCKS_MAX`,
  bsize 1..`ISO15693_VICC_BSIZE_MAX` (32), mem != NULL; the M3 image loader
  (`ISO15693/*.BIN`) and S4 must reject a card for which it is false.
  `iso15693_vicc_init` returns it (**bool**; §9.2 has `void`) and always
  initialises `v`. The tag path re-checks the same condition (inlined, no
  flash call) on every frame: `prepare` of an invalid card is silent
  (`IGN_FORMAT`, nothing prepared) and `commit` applies no effect to it, so a
  card changed after init can never be indexed out of bounds. Cost: prepare
  1616 -> 1640 B, commit 222 -> 248 B at -Os.
- **O-S2.1 new-frame rule.** Every `commit` first ends the 16-slot round and
  drops the pending answer, also for a late NOW answer (`sent == false`) and for
  a frame that did not parse (`IGN_FORMAT`): the frame was received, only its
  own effects are skipped. S4 must call `commit` for every good-CRC frame.
- **O-S2.2 `ign`.** `IGN_DUAL_SUB` whenever a parsed request has
  Sub-carrier_flag 1, also when it was not for us (the engine counts every such
  request); `IGN_FORMAT` for an unparseable request, b3 = 1 with cmd != 01,
  cmd 01 with b3 = 0, protocol-extension inventory, Select / Stay quiet without
  the Address flag; `IGN_NOT_US` for the mode filter, AFI / mask mismatch and a
  foreign custom mfg code.
- **O-S2.3 16-slot round.** `commit` keeps our slot s (0..15) with `inv_cur` 0
  and `inv_low`; `commit_eof` counts the EOF and ends the round once `inv_cur`
  >= s, whether the slot answer was sent or late; slot 0 (answered at the
  request) ends at the first EOF. A dual-subcarrier inventory starts no round.
- **O-S2.4 parameters.** Every command checks its exact parameter length
  (error 02 when for us); Stay quiet with extra bytes is ignored. Select and
  Stay quiet without the Address flag are silent. Dual subcarrier: only Stay
  quiet ours (-> QUIET) and Select other UID while SELECTED (-> READY) apply.
- **O-S2.5 answers.** Read single / multiple with Option 1 put the block
  security byte (b0 = locked) before each block. The rate cap (0F) is checked
  for 23, 2C and `on_custom` (which gets `max` = `ISO15693_VICC_TX_MAX`, the
  buffer, and must look at Data_rate_flag in `r->flags` itself; a longer return
  is 0F, never a buffer overrun). The protocol-extension error 02 of an
  option-1 write is ON_EOF like every other option-1 answer.
- **O-S2.6 VCD answer cap.** `ISO15693_VCD_RX_MAX` 56 in `iso15693_vcd.h`
  (`#ifndef`): chunk size = min(`ISO15693_VCD_READ_CHUNK`, (56 - 3) /
  (bsize + sec)); S4 static-asserts it equal to `ISO15693_RD_RX_MAX`.
- **O-S2.7 inventory.** A round with mask length L has depth L/4; a collided
  slot is pushed as (mask | s << L, L + 4) while L/4 < `depth_max`, else
  counted. So `depth_max` 4 allows masks up to 16 bits (5 round levels, stack
  <= 61, checked: a pair equal in the low 16 bits needs exactly depth 4, 80
  xfers). `depth_max` 0 = one round. Children are pushed 15..0 (slots run in
  order; tested: collided slots 3 and 9 run their child rounds 3 first). UIDs deduplicated; a valid-CRC answer that is not a 10-byte
  inventory answer counts as a collided slot; `out` beyond `max` is dropped
  (`*n` stops at max). `RF_COLLISION` only when nothing was found and
  collisions were left.
- **O-S2.8 simple.** Stay quiet (WAIT_NONE, `rx_max` 0): RF_OK and RF_NORESP
  are both success; 02 and 25 need a UID (RF_PARAM), 26 may be non-addressed.
- **O-S2.9 option-1 write / lock.** An immediate `00` in the request's T1
  window is success (no EOF); an immediate `01 xx` -> RF_NAK (no EOF, no
  delay); any status other than RF_NORESP / RF_OK on the request aborts without
  an EOF; `delay` NULL is skipped.
- **O-S2.10 read.** count 1..256 with first + count <= 256, bsize 1..32, else
  RF_PARAM; `out_max` < count x bsize -> RF_OVERFLOW before any xfer;
  `sec_out` may be NULL; after Read Multiple answered 01/02 the rest of the
  read uses Read Single; an answer of the wrong length -> RF_FRAMEERR. Any
  other Read Multiple error (10, 0F, ...) is returned as RF_NAK at once.
  Every window is <= `ISO15693_VCD_RX_MAX` (the fake transport asserts it;
  bsize 26 + sec reads 1 block per chunk, 30-byte window).
- **O-S2.11 raw.** No interpretation of the answer flags (an error answer is
  RF_OK data, `last_err` untouched); n = 0 sends a lone EOF (tx may be NULL);
  payload > `rx_max` -> RF_OVERFLOW; wait > WAIT_NONE -> RF_PARAM.
- **O-S2.12 cmd.** `parse_req` also rejects NULL and a parameter tail > 255
  bytes (`par_len` is uint8_t); it clears the mask pad bits above `mask_len`
  and zero-fills unused mask / UID bytes. `build_req` forces Address to
  (uid != NULL) and, for a custom command, takes `par[0]` as the mfg code and
  places it before the UID; length checks never wrap. `build_inventory` returns
  0 for mask_len > 60 (16 slots) / > 64 (1 slot) and clears pad bits.
  `parse_sysinfo` requires the exact length implied by info b1..b4 (b5..b8
  ignored); `rsp_error` gives -1 for an error answer that is not 2 bytes or
  carries code 00.
- **O-S2.13 generic.** MLEN = floor((112 - 4) / 8) = 13 (0x0D); `fid` is only
  read (UID copied), the `mem` pointer is kept.
- **O-S2.14 SRAM.** RF_RAMFUNC: `iso15693_afi_match`, `iso15693_parse_req`,
  `iso15693_inv_slot`, `iso15693_mask_match`, `iso15693_vicc_prepare/_commit/
  _prepare_eof/_commit_eof/_reset/_frame_error`. No switch and no `==` chain on
  dense codes (GCC turned the first if-chain into a `.rodata` jump table at
  -O2/-O3 and `__gnu_thumb1_case_*` at -Os): commands 20..2C are tested as
  one-hot bits (`cmd_bit`), effects are one-hot. Copies via volatile stores, no
  64-bit shift. Checked on `arm-none-eabi-gcc 14.2 -mcpu=cortex-m0plus
  -DRF_FIRMWARE` objects at -O2/-Os/-O3, ratios 25 and 10: the only
  relocations in any `.time_critical.*` section are `R_ARM_THM_CALL`s from
  `vicc_prepare` to `parse_req`, `afi_match`, `mask_match`, `inv_slot`; no
  `__aeabi_*`, no memcpy/memset, no `.rodata` / literal relocation. The
  `on_custom` call is indirect (`--flash-ok` in S4). Sizes at -Os:
  `vicc_prepare` 1616 B, `parse_req` 296, `vicc_commit` 222, others <= 116.
  `iso15693_vcd.c` (flash, `string.h`) was not cross-compiled here (no newlib
  on this host); S4's firmware build covers it.
- **O-S2.15 `ISO15693_VCD_OPT_EOF_DELAY_US`** is static-asserted to
  20000..100000 (>= 20 ms [std-check]; 100 ms upper bound chosen here, §2.3
  gives no range).
- **Open.** S4: static-assert `ISO15693_VCD_RX_MAX == ISO15693_RD_RX_MAX`,
  call `commit` for every good-CRC frame and `commit_eof` for every lone EOF,
  count `stats.dual_sub` from `ign`. Bench §14.8: the [std-check] mode-filter
  cells, option-1 error timing, silence for Select/Stay quiet without Address.
- **Review fixes (after f075e20).** (1) Addressed-UID matching is tested on
  every UID byte: the mode-filter table runs "other UID" once per byte k = 0..7
  (UID differing only in byte k, IGN_NOT_US), the VCD sysinfo / select tests
  likewise. (2) Exact answer-cap limits: 2C low rate 38 B OK / 39 B 0F; 23 high
  rate bsize 3 160 B OK / 163 B 0F. (3) Reset (field off) drops a pending
  option-1 answer. (4) VCD: sysinfo `01 xx` -> RF_NAK / last_err, malformed
  error answers (1 or 3 bytes) -> RF_FRAMEERR, Read Multiple fallback on 02
  and none on 10 / 0F, the chunk window bound, child order. (5) D-S2.3. (6)
  `iso15693_cmd.h` comment fixed (info b5..b8 ignored; nothing rejected),
  O-S2.15. Each new test was run against the reviewer's mutant (uid byte 0
  only, cap `>=`, reset without pend clear, sysinfo error branch removed,
  fallback without 02 / on any error, `rl < 2`, chunk `RX_MAX - 2`, push order
  0..15) and kills it at both ratios; the D-S2.3 checks kill their own mutants
  (bound `<=`, mem / NULL check removed, init returning true, prepare and
  commit guards removed). The RF_RAMFUNC scan (-O2/-Os/-O3, r25/r10) is
  unchanged: only the four `R_ARM_THM_CALL`s from `vicc_prepare`.
- **Tests (host, both ratios, all PASS, identical counts at 25 and 10):** frame
  6359 checks, cmd 232013, vicc 1010715 (incl. 200000 random frames), generic
  644, vcd 63423; also clean under -fsanitize=address,undefined. Full `run.sh`
  suite (re-run after the review fixes): 47 PASS / 0 FAIL at r25 and 47 PASS / 0 FAIL at r10 (+ pio_check,
  gen_felica_des --check; m0sim SKIP: no ELFs). The full suite takes > 10 min
  here (test_tx_rearm.py dominates).

### S3 as built (HAL)

Files: `src/engine/rf_ratio.h` (`RF_TX_CHIP16_CLKDIV` = 2·`RF_SYS_PER_FC`,
two static asserts: 8 SM cycles = 80 ticks and ≤ 0xFFFF; = 2·`RF_TX_CHIP_CLKDIV`),
`src/hal/rf_tag.h` (`RF_TAG_CHIP16_TICKS` 80, `rf_tag_chip_init_ex()`,
`rf_tag_tx_chip16_at()`), `src/hal/tag.c` (`s_chip_nfc`, the two functions,
four static asserts: chip16 = `RF_TX_CHIP_CYCLES`·`RF_TX_CHIP16_CLKDIV` /
`RF_SYS_PER_TAG_TICK` = 80 = 2·40, `end_el` fits, 4·80·1000 ≤ 5·67800,
divider fits `SMx_CLKDIV.INT`); tests `fwtest_tag_14b_hal.c` +
`test_tag_14b_hal.py` (15693 section), `test_tx_rearm.py` (chip16 section),
`test_pio_sim.py` (chip16 and 15693 tag-env sections), `run.sh` (comment
only, mode 644 kept). Nothing calls the new HAL yet: both functions are gc'd
from every ELF of today's variants (S4 wires them).

Deviations (D) and decisions (O):

- **D-S3.1 `rf_tag_tx_chip16_at()` is a source copy, not the §7.2
  template.** The `always_inline` template (constant `chip_ticks`,
  `quarter_us`, `ready`) was built and compared first: at -O3 it changed
  `rf_tag_tx_chip_at()`'s code in three places (compare operand order swapped,
  `cmp r5, r3; bls` → `cmp r3, r5; bcs`, in the far-wait and completion
  timer checks; same size, same semantics, not byte-identical) even with the
  `limit_us` term split into a conditional add. Per §7.2 ("if the template
  changes `rf_tag_tx_chip_at`, S3 uses a source copy") the 14B function text
  is untouched and `rf_tag_tx_chip16_at()` is the copy with exactly four
  edits: the init check (`s_chip_nfc != 16u` instead of `!s_chip_ready`),
  `end_el = lead + nchips·RF_TAG_CHIP16_TICKS + 4`, `limit_us = ahead/64 +
  nchips + nchips/4u + 100`, and a comment. A header comment in tag.c says
  to keep the two in step; the harness runs the same trials and the same
  late / tail / re-arm mutations on both.
- **O-S3.1 chip-length rules of `rf_tag_chip_init_ex()`.** 8 or 16 only
  (anything else false, nothing touched). The first successful init fixes
  the length; a direct `rf_tag_chip_init()` (which is not edited and cannot
  record anything) counts as 8: `_ex(8)` after it is true, `_ex(16)` after it
  is false with nothing touched. Same value again → idempotent true, other
  value → false. A 14B image therefore cannot be switched to 16/fc chips by
  a stray call.
- **O-S3.2 the divider write.** `_ex(16)` = `rf_tag_chip_init()` (helper calls
  identical to `_ex(8)`), then one direct register write `pio1->sm[2].clkdiv
  = RF_TX_CHIP16_CLKDIV << PIO_SM0_CLKDIV_INT_LSB` (50 | 20, fraction 0) while
  SM2 is disabled and already re-armed by `rf_tag_chip_init()`'s own
  `chip_rearm()` (§7.2 "(disabled, re-armed)"). No second `chip_rearm()`
  after the write (review fix: the first S3 build had one; a CLKDIV write
  changes no SM state, so the call had no effect and no test could tell it
  was there). Not the SDK setter, so the harness
  sees and checks the exact register value; `rf_tx_chip_program_init()` and
  `pio_prog_check` stay as they are (§13). `chip_rearm()` and
  `rf_tag_chip_session_start()` never touch CLKDIV (SM_RESTART / exec clear
  execution state only; assumed from the register model, as O-S3-6 of 14B),
  and every enable carries CLKDIV_RESTART.
- **O-S3.3 `rf_tag_tx_chip_at()` after `_ex(16)`** stays a documented
  precondition violation (no divider check: codegen identity); rf_tag.h says
  so beside the new functions.
- **O-S3.4 the `nchips / 4` term is load-bearing.** The mutation without it
  is caught by *normal* trials (a 16/fc frame of a few hundred chips times out
  at 1 µs per 1.18 µs chip), not only by the dead-time-base trials.
- **O-S3.5 15693 tag env meter at G = 200 (test_pio_sim, both ratios).**
  1-of-4 and 1-of-256 frames (1-of-256 bytes 00/FF: pause gaps up to
  ≈ 2·65536/fc), 100 % pauses 81..128/fc, 10 % dips (below threshold
  81..122/fc) with comparator ripple, and other-VICC fc/32 chatter (80-tick
  lows every 160 ticks, 16..120 periods) between frames: g 47, G_eff 200;
  exact prefix sums; chatter and ripple lows make **no words**; vs the true
  edges of clean pauses START − rise 0..3 and END − 200 − fall −4..−1 ticks
  (contract −4..+2). Finding for S1/S4: a ripple **high** ≥ 4 ticks inside a
  pause belongs to the run (the meter samples every 2 ticks, every 4 right
  after a high sample; shorter highs may or may not be seen): END then moves
  up to ≈ 40 ticks late (the fall, inside tol4 240) and START up to ≈ 40 ticks
  early (the rise, t1 earlier by ≤ 8/fc, inside t1 ±32/fc). Real ripple is
  bench §14.3.
- **O-S3.6 identity proof method** (no 14B/15693 tag variant exists on this
  branch: `build.sh` has reader, tag, mf1, felica, tagfelica). (a) Object
  level: in every build's `tag.c.o` (10 builds), the sections of
  `rf_tag_tx_chip_at`, `rf_tag_chip_init`, `rf_tag_tx_felica_at`,
  `rf_tag_tx_at`, `rf_tag_chip_session_start`, `rf_tag_env_rx_start`,
  `rf_tag_env_rx_init`, `rf_tag_felica_init`, `rf_tag_init`,
  `rf_tag_rx_start/_stop`, `rf_tag_rx_pause_end` disassemble identically
  with relocations, before (HEAD 4847b60) vs after. (b) ELF level, all ten
  ELFs: every non-veneer symbol has the same address and size; the
  disassembly of every ALLOC section (code and data) is identical once calls
  to veneers are compared by veneer name; the veneer sets are the same
  (28 | 17 | 20 | 16 | 16 per variant); only the linker's veneer placement
  order differs. That order is a deterministic function of the sources (the
  same "after" source built into another directory gives a byte-identical
  .bin), here shifted by the new (gc'd) sections of tag.c.o.
- **O-S3.7 RAM-function checks (cross build).** `.time_critical.rf_tag_tx_chip16_at`
  relocations: `s_chip_nfc`, `s_chip_jmp`, `s_tx_off_ins/_mov_osr/_out32`
  only, no call of any kind (no flash call, no division helper: `nchips / 4u`
  is a shift). `rf_tag_chip_init_ex` is flash (`.text`), inlines
  `rf_tag_chip_init`'s body (its own out-of-line copy is unchanged, (a)).
  The `check_ramfunc` root `rf_tag_tx_chip16_at` (§12) is S4's: today the
  function is gc'd.
- **O-S3.8 m0sim.** Unchanged: the SM2 CLKDIV decode ("TX SM dividers always
  follow R") is S5's (§7.2).

Tests (both ratios):
- `fwtest_tag_14b_hal` (+ `test_tag_14b_hal.py`): the model's SM2 now runs at
  the divider the code programmed (program_init's clkdiv, then any CLKDIV
  write, fraction must be 0, SM2 must be disabled), so 16/fc chips on the pin
  come from the real divider. New: `_ex` on both boards (8 ≡
  `rf_tag_chip_init()`, 16 → one CLKDIV write 0x00320000 | 0x00140000, the
  length rules of O-S3.1, nine bad lengths, no `rf_tag_init()`, SM2 claimed),
  `rf_tag_tx_chip16_at` RF_PARAM cases (incl. length 0 / 8), and 1100 TX
  trials with 16/fc chips (normal, late edge, dead time base with the
  `nchips/4` limit exact to +2 µs, 360 µs underrun). Long frames (review
  fix: before it no trial went above 1500 chips, so a cap below the §7.1
  answers passed): 16/fc whole frames of 36818 (Read Multiple 28 blocks),
  41682 (high-rate cap), 41794 (low-rate cap) and 65535 chips sent in full
  (RF_OK, every chip at its 16/fc slot, time-based completion), the same four
  on a dead time base with lead 32767 ticks (give-up exact to +2 µs; at
  41794 chips 52853 µs = the §7.2 52.85 ms bound, checked explicitly), and
  one 65535-chip 8/fc frame both ways. 33160 checks (r25) / 32870 (r10),
  0 failures; **32 of 32 mutations caught** (13 old + 19 new: divider not
  doubled / in FRAC / dropped, other lengths accepted, second length true,
  direct init ignored, length not recorded, chip16 accepts 8/fc, end_el
  40-tick, limit without /4, late threshold 0, preload / feed tail not
  masked, no re-arm on the late exit / at the end, tight poll 3 early,
  chip16 cap 32767 / 41794, chip8 cap 32767). Not a mutation: the second
  `chip_rearm()` after the CLKDIV write (removed, O-S3.2).
- `test_tx_rearm.py`: chip16 SM2 at ÷50 | ÷20 (disable latency 1..2 | 1..5
  SM cycles), 15693 high- and low-rate reference answers, three per SM with
  idle time, both OSR hypotheses: 0 bad frames with the full re-arm (240 with
  restart+jmp only, as for 14B); `rf_tag_tx_chip16_at` text: 3 `chip_rearm()`
  calls on CHIP_SM, no other re-arm, no pause drain; `rf_ratio.h` form of
  `RF_TX_CHIP16_CLKDIV`. 16325 checks per ratio, 0 failures.
- `test_pio_sim.py`: chip16 (divider value, 8 SM cycles = 80 ticks = 16/fc,
  LEAD 0, 86 boundary + 12 random-feed frames, 10 reference 15693 answers:
  exact 32/fc subcarrier with 50 % duty in modulated halves, SOF prefix 768 |
  3072/fc, load off after; stall holds the level, re-feed at LEAD) and the
  G = 200 tag env (O-S3.5). 19925 checks (r25) / 19622 (r10), 0 failures.
- `pio_prog_check` unchanged and PASS (PIO1 31, PIO0 25 static).

Verified: `tests/host/run.sh` (full) **r25 42 PASS / 0 FAIL, r10 42 PASS /
0 FAIL**, plus `pio_check` and `gen_felica_des --check` PASS (m0sim stage
SKIP inside run.sh, run directly); re-run after the review fixes with the
same result (tag and tagfelica rebuilt at both ratios: 0 warnings,
check_boot2 and check_ramfunc OK). `./build.sh all`
(`RF2040_FORCE_PIOASM_LITE=ON`): 10 builds, 0 compiler warnings,
check_boot2 OK (BAUDR 4 | 2), check_ramfunc OK. m0sim `check_budget.py
--ratio R --board both` on tag (ntag), mf1, tagfelica: r25 and r10 each
**12/12 PASS** (six runs).

Not verified in S3: the 16/fc TX on the M0+ model and the SM2 divider in
m0sim (S5); anything on hardware (§14.4); `rf_tag_tx_chip16_at` inside a tag
image (S4: check_ramfunc root, budget at 10·fc).

### Integration (S1+S2+S3)

**Merges** (branch `iso15693`, on the contract commit 4847b60, `--no-ff`,
one at a time): `iso15693-s1` (0733ac2) → 4a3aefe, clean;
`iso15693-s2` (eb5431b) → b62d8b0, one conflict in `tests/host/run.sh`
(the PURE comment line and the PURE list: S1's `iso15693_codec.c` and S2's
five sources both kept; INC `src/iso15693` and `synth15693.c` came in
cleanly), the contract merged without conflict; `iso15693-s3` (3018c05) →
f6405f3, clean (run.sh comment only). run.sh stays mode 644. The three
slice worktrees had no uncommitted changes at integration.

**Cross-slice test `tests/host/test_iso15693_integ.c`** (both ratios, in the
`test_*.c` loop, no run.sh change):
- Static asserts with every header visible: `ISO15693_VICC_WIRE_MAX` ==
  `ISO15693_VICC_TX_MAX` + 2 and `_WIRE_MAX_LOW` == `_TX_MAX_LOW` + 2 (the
  §7.1 / Feas 4 asserts that §7.1 assigns to S4 hold now), `sizeof
  iso15693_ans_t.buf` == `ISO15693_VICC_WIRE_MAX`, `ISO15693_WIRE_MAX` ==
  `ISO15693_VCD_TX_MAX` == `ISO15693_VICC_RX_MAX`, `ISO15693_PCD_ACTIONS_MAX`
  == 8·`VCD_TX_MAX` + 8; the longest answers (both rates) ≤ 65535 chips (S3
  `MAX_CHIPS`), ≤ `ISO15693_VICC_WORDS_MAX`, masked stretch ≤ 678000/fc;
  t1 in ticks < 32767 (16-bit TX start); 2 chips = 1 fs; the VCD lone-EOF
  lead (131 Q) ≥ t2 and t2 ≥ `ISO15693_TAG_LONE_LEAD_TICKS` (D-S1.3); the
  lone-EOF decision (f0 + QUIET + G + lag) + `RF_TAG_TX_MIN_AHEAD_TICKS` +
  10000 ticks < r0 + t1; S1 chip = 80 ticks = 8 SM cycles at
  `RF_TX_CHIP16_CLKDIV` (S3); `ISO15693_VCD_RX_MAX` fits the 8192-word
  arena, holds an inventory answer, ≤ the VICC cap.
- Signature asserts (`__builtin_types_compatible_p`) for every S1/S2 call
  §10 and §11 make: the §10 `iso15693_rf_xfer` / `_rf_delay` shapes ==
  `iso15693_vcd_xfer_fn` / `_delay_fn`; `pcd_encode/_eof`, `rx_starts`,
  `rx_decode`, `tag_dec_start/_edge/_idle/_err_fall/_result`, `vicc_chips`,
  `iso14b_crc_ok/_append`, `vicc_init` (bool, D-S2.3), `_reset`, `_prepare`,
  `_commit`, `_prepare_eof`, `_commit_eof`, `_frame_error`,
  `generic_card`, `rf_env_acc_step`. All exist with the §10/§11 argument
  types; `vicc_chips` returns the `uint32_t` nchips `rf_tag_tx_chip16_at`
  takes.
- Runtime virtual air: S2 `iso15693_vcd_*` → an `iso15693_vcd_xfer_fn` →
  S1 `pcd_encode` / `_encode_eof` (`encode256` on request) →
  `synth15693_actions_pauses` → synth tag env words → `rf_env_acc` → S1 tag
  decoder fed as §11 (a fresh decoder per frame, `_idle` right after
  `_start`, words at their push ticks, `_idle` every 40 ticks) → CRC → S2
  `prepare` / `prepare_eof` → `commit` / `commit_eof` for every frame → S1
  `vicc_chips` → synth reader env words (window opened at EOF rise +
  4192/fc, chip 0 at the decoded `t_eof_rise` + 21760 ticks, capture end =
  the §2.4 window for the xfer's wait kind and `rx_max`) → S1 `rx_starts`
  (merge 2/fc) + `rx_decode` → S2. Per xfer: decoded request == sent bytes,
  coding, `t_eof_rise` within ±(5 + 4) ticks of the true EOF rise, LONE_EOF
  only for `n = 0` and decided ≥ f0 + 10040 and ≥ 10000 ticks before
  `t_tx` − ahead, every answer fits `rx_max` and the §2.4 window leaves ≥
  736/fc after its last chip, the reader decodes the exact answer bytes
  (single answer), and the wait kind matches §9.5 (option-0 write/lock →
  WAIT_WRITE, option 1 → WAIT_T1, stay quiet → WAIT_NONE with `rx_max` 0,
  else WAIT_T1). Scenarios, both comparator polarities: one generic card —
  16-slot inventory (16 xfers, 15 lone EOFs, slot answer), sysinfo (28 × 4,
  IC ref 01), full read with and without security status (chunked), write
  option 0 and option 1 (request, 20 ms delay call, lone-EOF answer), lock,
  write to a locked block → `RF_NAK` 0x12, option-1 lock of a locked block
  → `RF_NAK` 0x11 on the EOF, stay quiet → invisible, select → visible,
  reset to ready, AFI mismatch, a dual-subcarrier request (silent), a
  low-rate sysinfo (chips == the reference low-rate encoder, parsed), a
  1-of-256 1-slot inventory decoded by the tag and answered; two cards
  colliding in slot 8 (`…A1B2C3D8` / `…78`, offset 0) → RF_COLLISION /
  RF_FRAMEERR, never RF_OK, resolved by one 4-bit child round (32 xfers);
  depth 0 → `RF_COLLISION`, 1 counted; addressed commands reach one card.
  **3498 checks, 0 failures at 25·fc and at 10·fc.**
- Mutation sanity (scratch copies, both ratios): Read Multiple window one
  byte short, slot xfers resending the request, the VICC slot counter off by
  one, an option-0 write with a T1 window, the VCD EOF lead 60 Q — all
  killed; LONE_LEAD 16384 (still ≤ the VCD lead) survives (equivalent).

**Combined RAM-function scan** (S1 + S2 objects + `iso14b_frame.c`,
`arm-none-eabi-gcc -mcpu=cortex-m0plus -DRF_FIRMWARE`, -O2/-Os/-O3 × r25/r10):
19 RF_RAMFUNC functions (`iso14b_crc/_append/_ok`, `iso15693_parse_req`,
`_inv_slot`, `_mask_match`, `_afi_match`, `_tag_dec_start/_edge/_idle/
_err_fall/_result`, `_vicc_chips`, `_vicc_prepare/_commit/_prepare_eof/
_commit_eof/_frame_error/_reset`), 5722 B (-Os) / 6908 B (-O2) / 7578 B
(-O3), equal at both ratios; the only relocations in any `.time_critical.*`
section are the 4 calls `vicc_prepare` → `parse_req` / `afi_match` /
`mask_match` / `inv_slot`, all RAM. No flash call, helper or literal.

**Regression (merged tree, both ratios).** Full `run.sh`: **r25 49 PASS /
0 FAIL, r10 49 PASS / 0 FAIL** (S1's 43 + S2's five 15693 tests + this
test; S3's checks live inside existing tests), plus `pio_check` and
`gen_felica_des --check` PASS, m0sim stage SKIP (run directly below). 15693
counts per ratio (equal at 25 and 10): codec 13709, frame 6359, cmd
232013, vicc 1010715, generic 644, vcd 63423, integ 3498 checks, 0
failures. `./build.sh all` (`RF2040_FORCE_PIOASM_LITE=ON`): 10 builds
(reader, tag, mf1, felica, tagfelica × 25/10), 0 compiler warnings,
check_boot2 OK (BAUDR 4 | 2), check_ramfunc OK (0 failures, 0 warnings).
m0sim `check_budget.py --ratio R --board both`: tag (ntag), mf1,
tagfelica, r25 and r10 each **12/12 PASS**. No 15693 code is in any ELF
yet (S4).

**Cross-slice findings.** No disagreement between the slices: every cap,
unit and signature lines up (above). Items that are not bugs but that S4
must honour, because each slice changed something the §10/§11 text does not
say yet:

**What S4 must know.**
1. **Lone EOF at f0 + 10044 ticks** (D-S1.3), not 4964: §2.5 slack is
   60605 clk @25 / **24242 clk @10** (22886 after the TX ahead) for
   `prepare_eof` + the ≤ 12-byte chips. fwtests and S5 use 10044. Call
   `_idle(now)` right after every `iso15693_tag_dec_start` (it starts the
   decoder's carrier count; a decoder whose first call is an edge never
   reports a lone EOF on it).
2. **ERR / final-result re-feed** (O-S1.11, §11 step 6): on DONE /
   LONE_EOF / ERR returned by `_edge`, the edge was **not** used. Restart the
   decoder, feed `iso15693_tag_dec_err_fall()`'s fall first (ERR only), then
   that edge. `iso15693_tag_dec_err_fall` is RF_RAMFUNC: add it (and
   `_tag_dec_start`, `_result`, `iso15693_afi_match`) to the §12
   check_ramfunc roots.
3. **Reader TX end** (O-S1.1): the EOF pause rises `4 + (4 − pause_q)` units
   before the action end; `W_end` = rise + 128/fc as §2.4 only with
   `pause_q` 4. `rx_starts` merge = 2/fc (`RF_CYC_PER_NFC(2)`).
4. **Reader RX statuses** (D-S1.1, D-S1.2): RF_FRAMEERR also for "no lock
   but a chain of ≥ 8 STARTs" and for (M, M) with nothing after it; the
   VCD already counts RF_FRAMEERR as a collided slot. The §5.3 precedence
   (engine, NORESP, OVERFLOW, decode) is the binding's.
5. **Windows**: the binding's §2.4 window, with `rx_max` exactly as the VCD
   passes it (Read Multiple: `1 + k·per + 2`), covers every answer with ≥
   736/fc after the last chip (the integration test derives the capture
   from that formula). Static-assert `ISO15693_VCD_RX_MAX` (S2,
   `iso15693_vcd.h`, 56) == `ISO15693_RD_RX_MAX` (O-S2.6).
6. **Card validity** (D-S2.3): `iso15693_vicc_init` returns `bool`
   (= `iso15693_card_ok`); the engine / demo must refuse a false card
   (M3's image loader too). `iso15693_sysinfo_t.nblocks` is `uint16_t`
   (D-S2.1). `iso15693_ans_t` carries the effect record (D-S2.2): pass the
   **same** `in` / `n − 2` to `commit` as to `prepare`.
7. **Commit discipline** (O-S2.1, O-S2.3): `commit` for every good-CRC
   frame (also late, unparsed, dual-sub: `stats.dual_sub` from `ign ==
   IGN_DUAL_SUB`), `commit_eof` for every lone EOF; `frame_error` on bad
   CRC and on a decoder ERR in DATA only.
8. **Chip HAL** (S3): `iso15693_tag_engine_init` must call
   `rf_tag_chip_init_ex(16)` and **never** `rf_tag_chip_init()` first (a
   direct `rf_tag_chip_init()` counts as 8 and `_ex(16)` then returns false,
   O-S3.1); `rf_tag_tx_chip16_at` returns `RF_PARAM` unless `_ex(16)`
   succeeded. It is a source copy of `rf_tag_tx_chip_at` (D-S3.1): keep both
   in step. Add `rf_tag_tx_chip16_at` to the check_ramfunc roots; it is
   gc'd until S4 calls it. Static-assert `RF_TAG_CHIP16_TICKS == 16 ·
   RF_TAG_TICKS_PER_FC` where `rf_tag.h` is visible.
9. **Env ripple** (O-S3.5): a ripple high ≥ 4 ticks inside a pause moves
   the rise START up to ≈ 40 ticks early (t1 ≤ 8/fc early, inside ±32/fc)
   and the fall up to 40 ticks late (inside tol4); bench §14.3 decides
   `ISO15693_TAG_RISE_LAG_TICKS`.
10. **Build**: none of `src/iso15693/*.c` is in CMakeLists yet; `codec`,
    `frame`, `cmd`, `vicc` hold RF_RAMFUNCs; `vcd`, `generic` are flash
    (`iso15693_vcd.c` was first cross-compiled here, clean at -O2/-Os/-O3).
    `iso14b_frame.c` (CRC, C2) is already in every image. `build.sh` has no
    14B variants on this branch (L3: S4/S5 start after `iso14b` is merged
    to main and main into `iso15693`).
11. **Open, carried**: the 14B tag decoder's spike window (S1 note under
    O-S1.8) is unchecked; D-S1.3 residual (a) for 1-of-256 desync and the
    harsh/collision residuals are bench items (§14.2, §14.5).

### S4 as built (binding, engine, demos)

Branch `iso15693`, after `main` (14B S1–S5 + review fixes) was merged in
(d963f79). Commits bd5bdae, ed2eac4, 29f5b23, 29395ff, ec3fdb7, 1837941
and the closing S4 commit.

**Files.**
- `src/iso15693/iso15693_reader_rf.[ch]`: reader binding (§10), flash; the
  static encode buffer and the capture arena are SRAM statics. Pure inline
  rules shared with the tests: `iso15693_rd_window_nfc`, `iso15693_rd_fits`,
  `ISO15693_RD_EOF_TAIL_NFC`, `ISO15693_RD_RX_DELAY_NFC`.
- `src/engine/iso15693_tag_engine.[ch]`: tag loop (§11), SRAM. Pure inline
  `iso15693_tag_tx_tick` / `iso15693_tag_schedule` (t_tx from the EOF rise;
  late if more than 1 tick past) shared with `air15693`.
- `src/iso15693/iso15693_codec.h/.c`: decoder-state accessors [D-S4.1].
- `src/iso15693/iso15693_vicc.h`, `.c`: `ISO15693_VICC_BLOCKS_MAX` 80 [O-S4.8].
- `src/app/demo_15693.[ch]`, `src/main.c` hooks, `CMakeLists.txt` (options
  `RF2040_DEMO_15693` / `RF2040_DEMO_TAG_15693`, sources, the counted
  exclusion), `build.sh` (variants `iso15693`, `tag15693`, every variant
  passing all eight `-D` demo options; `ISO15693_TAG_ROOTS` for `check_ramfunc`; the
  reader variant checks `rf_engine_reader_xfer`), `README.md`.
- Tests: `tests/host/air15693.[ch]`, `test_air15693.c`,
  `fwtest_iso15693_tag_engine.c`, `fwtest_iso15693_reader_rf.c`; 80-block
  cases in `test_iso15693_vicc.c`; `run.sh` registers all of them
  (`air15693.c` in the pure source list); the host mock `pico/stdlib.h`
  gained `busy_wait_us_32`.
- 14B (C2 exception, below): `src/iso14b/iso14b_codec.c`, `.h` comment,
  `tests/host/test_iso14b_codec.c`.

**Decisions and deviations.**
- **D-S4.1 decoder-state accessors.** The engine needs "is the decoder in
  a frame" (overrun → `frame_error` only in DATA) and "is it hunting" (run
  end, field reset, idle re-anchor). `iso15693_codec.h` gained
  `iso15693_tag_dec_in_frame()` / `_idle_hunt()` (inline, one-hot state
  values that `iso15693_codec.c` static-asserts against its private TD_*),
  as 14B D-S4.1 did. No codec behaviour change.
- **D-S4.2 field gap 2000 µs** (§2.3 said 5000), as the 14B review fix
  D-RF.1: the comparator falls only after the tank decays, so it is low
  for less than the reader's field-off time and "> 5 ms" would miss a 5 ms
  reset. The longest in-frame low is one pause (≤ 19 µs); the masked TX
  stretch is not sampled. `ISO15693_FIELD_GAP_US` is overridable,
  static-asserted 1..5 ms.
- **O-S4.1 rx_delay from the configured pause.** The window opens 128/fc
  before t1min after the VCD EOF rise (§2.4). The binding derives rx_delay
  as `ISO15693_RD_OPEN_NFC` 4192 − the EOF tail of the configured pause
  width (`ISO15693_RD_EOF_TAIL_NFC`, 128 at pause_q 4) = 4064, the §2.3
  number, instead of hard-coding 4064; a `-D` pause width keeps the window
  where it belongs. Window = (T_last − 4192) + 4096 × (min(rx_max, 56) + 1)
  + 128 per §2.4, `rx_max` clamped to `ISO15693_RD_RX_MAX`.
- **O-S4.2 overflow.** More than `ISO15693_RD_RX_WORDS` words: the
  captured STARTs are still decoded into the diag struct, the call returns
  `RF_OVERFLOW` with `*rx_len` 0. Precedence: engine status, `RF_NORESP`
  (no word), `RF_OVERFLOW`, the decode status.
- **O-S4.3 diag times** are 1/fc after T_end (the VCD EOF pause rise);
  0 = not reached.
- **O-S4.4 WAIT_NONE** (Stay quiet) is TX only: `rx_delay_nfc` =
  `rx_window_nfc` = `rx_max` = 0 and the call returns `RF_OK` (the VCD's
  stay-quiet success, O-S2.8). A waiting xfer with `rx == NULL` is
  `RF_PARAM` (29f5b23). An xfer whose TX + delay + window
  exceeds `RF_ENGINE_MAX_XFER_NFC` (678000/fc) is `RF_PARAM` before any
  engine call (review fix [R-2]: a WRITE window is first clamped to the
  largest answer ≥ 4 bytes that fits).
- **O-S4.5 run end.** `duration_us` ends a run only while the decoder
  hunts, at most `ISO15693_TAG_RUN_GRACE_US` (400 ms: a 1-of-256 frame
  lasts up to 309 ms) later; a frame in progress is never cut by the
  chunking of the demo. (Extended by review fix [R-1]: nor a 16-slot round /
  pending option-1 answer, and each run starts with `frame_error`.)
- **O-S4.6 EOF → DONE wait.** After an EOF the answer is prepared with
  IRQs masked and the loop pops until the decoder's DONE (the EOF rise).
  §11 bounded this by `pause_max_ticks`; as built the bound is
  `ISO15693_TAG_EOF_WAIT_US` 500 µs on the µs timer (the decoder resolves
  it in < 40 µs); a dead meter drops the answer (`frame_err`,
  `frame_error`) instead of holding the IRQs masked.
- **O-S4.7 stats semantics** (header comments): `frames` counts frames
  decoded to their EOF and ERRs after an SOF; `ignored` counts good-CRC
  frames whose prepare returned NONE (a 16-slot inventory whose slot is
  later is NONE at the request, so it counts here and answers on a lone
  EOF later); `too_long` is also counted in `frame_err`; `low_rate` is
  also counted in `answered`; `late` counts every answer due but not sent
  (> 1 tick past t1, TX `RF_TIMEOUT`, clock lost, overrun).
- **O-S4.8 `ISO15693_VICC_BLOCKS_MAX` 80** (was 64; lead ruling O-17 from
  the M3 design: an ICODE SLIX2 has 80 blocks). Consumers checked:
  `lock[]` → 10 bytes (`iso15693_card_t` +2 B); `iso15693_vicc.c` card
  check (nblocks 1..80) and the lock bit index (block number < 80 <
  256); Get system information nb byte = nblocks − 1 = 0x4F; Read Multiple
  answers are bounded by `ISO15693_VICC_TX_MAX` (a 80-block read of 4 B
  blocks, 321 B, is error 0F; 2C over 80 blocks, 81 B, fits at the high
  rate and is 0F at the low rate, as before for > 39 B), so no answer cap
  moves; the tag engine's card check; `iso15693_generic.h` static assert
  (28 ≤ 80); the reader demo's read buffer (`DEMO_MAX_BLOCKS` × 32 =
  2560 B, flash variant only); `iso15693_vcd` is unaffected (its read
  bounds are the 8-bit protocol's, 1..256). `test_iso15693_vicc` gained
  80-block cases (80 × 32 and 80 × 1 accepted, 81 rejected, lock of block
  79 → `lock[9]` 0x80, sysinfo 0x4F).
- **Reused 14B CRC** (`iso14b_crc_ok` / `_append`), as §3.1; O-C.8 stands.
- **check_ramfunc** roots as §12 plus `iso15693_tag_dec_start/_result/
  _err_fall`, `iso15693_afi_match`, the env RX HAL entry points and
  `rf_tag_chip_session_start`; no `--flash-ok` (the generic card has no
  `on_custom`; a card with one is called through a pointer, which
  check_ramfunc only notes). The tag15693 ELF: 29 SRAM functions visited,
  OK at both ratios.

**O-S1.8 in the 14B decoder (C2 exception, probe → fix).** The task's
probe of the 14B tag decoder's spike window
(`iso14b_tag_dec_edge`): synthesized 14B tag env words with a single-tick
high (1..6 ticks) injected into the SOF low, the `00` byte and the EOF
low, 400 runs each, through `rf_env_acc_step` and the real decoder. The
same backwards report as 15693's O-S1.8 happens (a one-sample high's fall
is reported 0..6 ticks *before* its rise), and the old `0 .. spike − 1`
unsigned compare let it through: SOF-low failures 160/142/104/60/99/92 of
400 for high lengths 1..6, EOF-low failures 11/7/6/11/5/6 of 400;
injected (rise r, fall r − k) pairs: ≈ 380/400 SOF and ≈ 25/400 EOF
failures plus 150 early DONEs (an EOF rise reported before the true
rise: a 14B answer timed from it starts early). That is a real
mis-decode, so per C2 ("unless unavoidable") `iso14b_codec.c` now uses
the 15693 window: `(uint32_t)(t − t_pend + 16) < spike + 16`, i.e.
−16 .. spike − 1, and `td_advance(d, t − 1)` (monotone, a no-op for a
backwards edge). Regression test `test_tag_spikes_backward` in
`test_iso14b_codec.c` (1440 runs: synth highs 1..6 ticks plus injected
backward pairs over SOF low, `00` byte and EOF low): the old code fails
305/1440 runs (22 early DONEs), the fix 0; `test_iso14b_codec` 13794
checks, 0 failures, both ratios. After the fix: `fwtest_iso14b_tag_engine`,
`test_iso14b_integ` (`air14b`), `fwtest_iso14b_reader_rf` PASS at both ratios; m0sim
`tag14b` PASS at r25 and r10 (r10 decoder `_edge` max 122 cycles, `_idle`
146, `acc_step` 35, budget 150). Recorded in `m2c-iso14b-design.md` §15
"O-S1.8 spike window (fixed from the 15693 S4 probe)".

**Verification.**
- `fwtest_iso15693_tag_engine` (the real `iso15693_tag_engine.c` against a
  mocked HAL: env meter words with G_eff `ISO15693_TAG_ENV_GAP_TICKS`,
  16/fc chip TX recorded and compared with `synth15693` reference chips,
  the 16-bit time base, an IRQ mask model, three ISR injection points):
  params; frame flow and commit for every frame; t_tx = rise + 21760 − lag
  exactly (window lo .. lo + 4 for the meter quantisation); 16-slot rounds
  (slots 0, 1, 9, 15; a low-rate slot 5); bad CRC → silence, round end;
  pending option-1 answer on the lone EOF; dual subcarrier → silence;
  low-rate chips; late answer dropped and committed with `sent` false;
  overrun in HUNT → plain restart (round kept), in DATA → `frame_error`
  (`frame_err` 1..2: the D-S1.3 residual (b), the last symbol 2 plus the
  EOF read as an SOF); the now-before-pop race (a 100 µs ISR at any HAL
  call, inside `overrun()`, and at the end of an empty pop) never makes a
  false LONE_EOF; IRQ mask / unmask points; clock catch-up at 1 ms, restart
  at 250 ms, no restart after the longest masked answer (160 B high rate,
  41682 chips, 49.18 ms); the ERR fall re-fed as the next SOF and a
  1-of-256 frame; field reset at 3 ms (none at 1 ms); a 2.2 s idle with
  re-anchors; `rf_thresh_cal_tag_env` never called; `rf_tag_chip_init_ex`
  called with 16, `rf_tag_chip_init` never. 3763 per ratio checks, 0 failures.
  Mutants: "now" read after the pop (killed only by the end-of-empty-pop
  injection: false LONE_EOF at SOF + 3260..3320 ticks), no ERR-fall
  re-feed (killed), HUNT overrun → `frame_error` (killed).
- `fwtest_iso15693_reader_rf` (the real binding against a mock
  `rf_engine_reader_xfer`): OOK + ENV descriptor, unit 32, gap, delay 4064,
  window per wait kind and the `rx_max` clamp, EOF-only xfers, TX-only
  xfers with zero delay / window / `rx_max`, cap → `RF_PARAM`, status
  precedence, overflow diag, the VCD's transactions end to end over a
  mock air. 1139 per ratio checks, 0 failures.
- `test_air15693` + `air15693.[ch]` (§13 S4 chain, every stage the real
  code, the binding's and the engine's pure timing rules): one card under
  four comparator models (inventory, sysinfo, a full read in 4 chunks,
  write option 0 and 1, lock, lock again → NAK 12, stay quiet, select,
  reset to ready); three cards in distinct slots, then a shared slot split
  by mask (32 xfers; depth 0 reports the collision); a low-rate answer and
  1-of-256 requests; the rule checks (window, rx_delay, cap). Every answer
  starts t1 after the true EOF rise within lo = T1 − jitter .. lo + 3/fc
  quantum + 3 + 2 × jitter ticks and lies inside the capture window (118
  answers timed per ratio, no early / cut answer). 450 checks, 0 failures,
  both ratios. Limitation: VCD and cards share one time scale (drift 0);
  clock drift is S1's codec domain (`test_iso15693_codec`).
- Host suite (`OUT=… sh ./tests/host/run.sh`): 55 PASS / 0 FAIL at r25 and 55 / 0 at r10 (+ `pio_check`, `gen_felica_des --check`; the m0sim stage skipped: no `RF2040_BUDGET_ELFS`, the 15693 ELF is S5's); 15693 counts per ratio: codec 13709, frame 6359, cmd 232013, vicc 1010769, generic 646, vcd 63423, integ 3498, air 450; `test_iso14b_codec` 13794.
- `./build.sh all` (`RF2040_CMAKE_ARGS=-DRF2040_FORCE_PIOASM_LITE=ON`):
  18 ELFs (9 variants × 2 ratios), 0 compiler warnings, `check_boot2` 18
  OK, `check_ramfunc` OK for every variant (tag15693: 29 SRAM functions).
- m0sim `check_budget.py --board both`: tag, mf1, tagfelica, tag14b at
  r25 and r10, 12/12 PASS (after the 14B fix). The 15693 tag ELF's model
  is S5's.

**Open (carried to S5 / bench).** S5: m0sim variant for the tag15693 ELF
(decoder per-edge budget, the loop with IRQs on, the masked TX path, the
chip encoder for the 160 B answer). Bench (§14): reader pause shape and
reader-tap fc/32 contrast; tag ENV under the clamp (10 % ASK dips,
`ISO15693_TAG_RISE_LAG_TICKS`); t1 and load modulation against real
readers; 1-of-256 / low rate; option-flag writes. The D-S1.3 residuals
(a) and (b) stay bench items.

### S5 as built (m0sim)

Branch `iso15693`. Commits 8d6e136, b87f401, 4c966eb, f8ea39f and the
closing S5 commit.

**Files.**
- `tools/m0sim/m0sim.py`: `Iso15693Bench` (subclass of `Iso14bBench`),
  `Iso15693CardOracle`, `iso15693_vcd_falls`, `iso15693_vicc_decode`,
  `I15_SOF2_NFC`; `TagPeriph` decodes PIO1 SMx_CLKDIV at every extra TX SM
  enable (`tx_clkdiv_log` / `tx_clkdiv_errors`, `TxSm.set_div`); the FeliCa
  and 14B TX record paths take the decoded divider (`rec['div']`);
  `Core.call` passes arguments 5.. on the stack (AAPCS); `Elf` reads the
  `iso15693_*` DWARF layouts; `detect_variant` → `iso15693`.
- `tools/m0sim/check_budget.py`: `--variant iso15693`, `--vcd`,
  `iso15693_script`, `iso15693_evaluate`, `run_15693_case`,
  `print_15693_table`, `iso15693_consts`; `tx_clkdiv_viol` (FeliCa / 14B:
  CLKDIV = R; 15693: 2R); selftests (15693 CRC, VCD pause positions, the
  reference VICC decoder at both rates with a bad period, an early pulse and a
  bad tail).
- `tools/m0sim/README.md` ("ISO 15693 tag variant"), `run_all.sh` and
  `tests/host/run.sh` comments (the m0sim stage takes ELFs, so no list to
  extend).
- Firmware: `src/iso15693/iso15693_codec.c` / `.h` (D-S5.1, D-S5.2); no 14B
  source change (C2).

**What runs.** `check_budget.py <tag15693 ELF>` (variant detected from
`demo_15693_tag_run` + `iso15693_tag_engine_run`): the main.c init calls
(`iso15693_tag_engine_init` last), `demo_15693_set_id(fid)`,
`demo_15693_tag_run(2000)` of the real ELF. VCD frames become the tag-ENV
comparator's lows (`iso15693_vcd_falls`; `--vcd pause/fall/rise/jitter
[/ripple]`), the 14B `EnvMeter` + `Pio0Env` turn them into `rf_rx_env` words;
PIO1 SM2's pin is decoded by `iso15693_vicc_decode` (from ISO/IEC 15693-2 and
§2.2 / §7.1, independent of `iso15693_vicc_chips`). The expected answers come
from `iso15693_vicc` of the same ELF on a second core (generic card as the
demo builds it); the script checks them against the §9.3 facts too. Script
(30 frames): 1-slot inventory; 16-slot inventory + 15 lone EOFs; sub-carrier
inventory; bad-CRC inventory; stay quiet; inventory in QUIET; select; system
info; read multiple 28 + security; option-1 write + its EOF
`ISO15693_VCD_OPT_EOF_DELAY_US` later; read 05 as 1-of-256; low-rate
inventory; low-rate read multiple 9; read multiple 53 × 3 B (162 B on air).
Defaults: VCD shapes `128/0/0/0` (ISO's longest 100 % pause, ideal air),
`81/3/6/2` (ISO's shortest, slow comparator), `128/10/12/2/1` (10 % ASK:
slow crossings + chatter); flash IDs `5a3cc3a0123456ff` (slot 0) and
`0123456d89abcdef` (slot 13); both boards.

**Assertions** (§13 S5, all per case): t1 4320..4384/fc of the air EOF pause
end, never early; first chip = env START of the EOF rise + 21760 ticks − lag
(window below); first load-on chip 768/fc (3072/fc low rate) later; 80-tick
chips (CLKDIV 2R decoded, every pin segment on the chip grid); SOF, 8m pulses
per modulated half, EOF, ≥ `ISO15693_VICC_TAIL_CHIPS` load-off chips, load
off at the SM2 disable, no disable before the EOF end, no SM2 underrun or
overflow; bytes + CRC = the oracle; answers only in the card's slot; silence
for stay quiet, QUIET, bad CRC, sub-carrier and the option write until its
EOF; EOF rise → `rf_tag_tx_chip16_at` entry ≤ (21760 −
`RF_TAG_TX_MIN_AHEAD_TICKS`) × R/5 clk (107440 at r25, 42164 at r10) and the
162-byte encode (prepare + CRC check + CRC append + chips) within it; ≤ 200
clk per `_edge` / `_idle` call at 10·fc; every IRQ-masked stretch ≤ 50 ms
and ≤ the frames + answers it overlaps + 20 µs; no env-FIFO overrun; engine
counters exact (`frames` 14, `lone_eofs` 16, `crc_err` 1, `answered` 10,
`low_rate` 2, `coding256` 1, `dual_sub` 1, `ignored` 3 / 4 by slot, the
error counters 0); one env start per answer + 1, every env arm right, e16
within ±4 ticks; PIO1 SM0 / SM1 never enabled.

**Deviations and decisions.**
- **[D-S5.1] decoder fast path for a confirmed data fall** (S1 code,
  firmware). Measured on the real ELF at 10·fc before: `_idle` up to 266 clk
  (confirm + `td_transition` dispatch + the symbol step + `td_advance` in one
  call), `_edge` up to 265 clk (81/fc pauses on a slow comparator: the rise
  arrives before `_idle` confirmed the fall, so `_edge` does the step) —
  over the §6.3 budget of 200. Now both take the DATA fall step directly
  (no state dispatch); `_idle` returns after it (its only timeout up to
  `now` is the pause length, checked by the next call from the same
  `t_fall`), `_edge` keeps its pause-length check and makes the rise the
  pending edge as before (once final, `pend` is unused). A first variant
  (return after any confirm) broke 6 codec checks (an idle-first LONE and the
  1-of-256 byte-80 sweep expect one call to advance); a second (return after
  a data-fall confirm through `td_transition`) cost more (285 clk, GCC kept
  more registers live); a noinline `td_data_fall` was worse (279).
- **[D-S5.2] no ±1 slot correction, one path per coding.** `(q·52429) >> 18`
  = ⌊q/5⌋ for q ≤ 2566 and ⌊⌊x/128⌋/5⌋ = ⌊x/640⌋, so s = ⌊(pos + 320)/640⌋
  is already round(pos/640): the §6.3 correction could never fire. The
  1-of-4 step no longer carries the 1-of-256 fold and tolerance choice;
  |r| ≤ tol is one unsigned compare. Same decisions (codec 13709, air 450,
  integ 3498 checks unchanged at both ratios). Result at 10·fc: `_idle` ≤
  185, `_edge` ≤ 194 clk (1-of-256 ≤ 174, scratch microbench); margin 6 clk,
  codegen-sensitive, m0sim gates it.
- **[D-S5.3] SM2 CLKDIV decoded, not assumed.** The TX models ran at R clk
  per SM cycle; 15693 chips need `RF_TX_CHIP16_CLKDIV` = 2R. `TagPeriph`
  now reads SMx_CLKDIV at every extra TX SM enable and clocks the model with
  it (a fraction or an unwritten register is a violation). FeliCa and 14B
  assert CLKDIV = R, 15693 2R. The 14A SM1 model is untouched.
- **[D-S5.4] `Core.call` stack arguments** (`iso15693_vicc_commit` has 5).
- **[O-S5.1] schedule window.** "First chip at t_eof_rise + 21760 − lag" is
  checked as −2 .. +2 ticks + 24 clk: the first chip lands +4.5 .. +11 ticks
  at r10 (+1.0 .. +3.6 at r25, 5 clk ticks) after it because `rf_tag_tx_chip16_at` spins
  on the counter (13 clk per poll) and needs ~6 clk to the CTRL store
  (start16 itself is exact: counter(env rise) + 21760; the 14B bench shows
  the same HAL latency). t1 stays inside 4320..4384 with ≥ 20/fc margin.
- **[O-S5.2] the 162-byte answer** needs a card the generic 28 × 4 B card
  cannot be: the bench re-points the firmware's card (`v->card`, captured at
  the engine entry) and the oracle's at the same 53 × 3 B image before that
  frame (model RAM outside the 264 KB).
- **[O-S5.3] 10 % ASK model** is the comparator's view: slow crossings,
  jitter ≤ the rise delay, and one short high next to each crossing
  (O-S3.5); the envelope itself is not modelled.
- **[O-S5.4] gaps.** A request after an answer starts t2 (4192/fc) after the
  answer's EOF; after a silent frame t3 (6432/fc) after its EOF rise; the
  option-1 EOF `ISO15693_VCD_OPT_EOF_DELAY_US` after the write.
- **[O-S5.5] IRQ-masked maximum** is the 162-byte answer: 49.51 ms measured
  (41682 chips = 49.18 ms + t1), inside the §7.1 cap estimate 49.55 ms; the
  low-rate cap (38 B, 49.68 ms est.) is not reachable with the 4-byte-block
  generic card (37 B max) and was not run.

**Measured** (both boards, 12 cases per ratio, all PASS):

| | r10 | r25 |
| --- | --- | --- |
| t1 (/fc after the air EOF pause end) | 4353.3 .. 4363.3 | 4352.4 .. 4362.2 |
| schedule (ticks after env rise + 21760; window) | +4.5 .. +11.0 (−2 .. +14) | +1.0 .. +3.6 (−2 .. +6.8) |
| `_edge` / `_idle` max clk | 194 / 185 | 93 / 185 (not gated at r25) |
| EOF rise → TX entry max clk (budget) | 23027, the 162 B answer (42164) | 50287, a lone EOF (decided at f0 + 10044 ticks); 162 B 22648 (107440) |
| 162 B encode clk | 22140 | 22140 |
| longest masked stretch / excess | 49.51 ms / 8.1 µs | 49.51 ms / 2.5 µs |
| env FIFO max (words of 8) | 1 | 1 |

e16 − counter at env tick 0: +0 .. +1 tick everywhere. Runtime: about 100 s per case at r10 (10 min per ELF and board), 250 s at r25 (25 min).

**Verified.** `check_budget.py --selftest` PASS; `iso15693` PASS at r10
and r25 on both boards (24 cases + board-ID probes); `tag` (ntag), `mf1`,
`tagfelica`, `tag14b` PASS at both ratios on both boards with the CLKDIV
decode (12/12 each); `./build.sh all` 0 warnings, check_boot2 and
check_ramfunc OK; `tests/host/run.sh` all PASS at both ratios (114 PASS lines, incl. the 15693 codec 13709, air 450, integ 3498 checks and `fwtest_iso15693_tag_engine`), 0 warnings, m0sim stage SKIP (opt-in `RF2040_BUDGET_ELFS`).

**Open.** The decoder margin (6 clk at 10·fc) depends on GCC's register
allocation; m0sim is the gate. Bench (§14) unchanged: the comparator delays,
chatter and t1 at the antenna are model inputs here.

### Review fixes (S4/S5 review, seven findings)

Branch `iso15693`, after S5 (4e496e9). Files: `src/engine/iso15693_tag_engine.[ch]`
([R-1]), `src/iso15693/iso15693_reader_rf.[ch]` and `iso15693_vcd.h` ([R-2]),
`tools/m0sim/m0sim.py`, `check_budget.py`, `README.md` ([R-3]),
`tests/host/fwtest_iso15693_tag_engine.c`, `fwtest_iso15693_reader_rf.c`,
`air15693.[ch]`, `test_air15693.c`, `README.md`; §2.4 and §11 carry pointers
here. No 14B / FeliCa / NTAG / MF1 source change (C2). Every finding was
reproduced first; where a fix was made, the new tests fail on the old code;
every test gap was closed by a test that kills the reviewers' mutant (the
mutants were re-applied to the fixed engine with the same patterns).

**Deviations.**
- **[R-1] Run boundary vs 16-slot rounds and pending option-1 answers**
  (finding 2, major; engine). Confirmed: `iso15693_tag_engine_run` kept
  `inv_slot` / `inv_cur` / `pend_len` in `v` across runs, and a run ended
  whenever the decoder hunted (O-S4.5), which is true between the lone EOFs
  of a round. The demo runs `rf_thresh_cal_tag_env()` (tens of ms, the tag
  does not listen) between 2 s runs, so EOFs sent then were never counted and
  the card answered in a later slot than its UID gives (ISO/IEC 15693-3
  anticollision broken; the late answer can collide with the card that owns
  that slot). Reproduced at engine level by the new `t_run_boundary`: a round
  left open, two EOFs sent between the runs → the old engine answered in the
  next run (`answered 1`, slot 11 for a slot-9 card); the reviewer's VICC
  probe gives slot 5 → 6 / 7 / 8 for 1 / 2 / 3 missed EOFs. Fix, both parts:
  (a) each run starts with `iso15693_vicc_frame_error(v)` after the card
  check: the round and a pending answer end, READY / QUIET / SELECTED stay
  (missing the rest of a round is ISO-safe, the VCD finds the card in its
  next round; answering in the wrong slot is not); (b) the run end also waits
  for `v->inv_slot == ISO15693_INV_NONE && v->pend_len == 0`, bounded by the
  same `ISO15693_TAG_RUN_GRACE_US` (400 ms ≫ the rf2040 VCD's 75 ms round
  and the ≥ 20 ms option-1 EOF delay), so a round or a pending write in
  progress normally finishes before the demo recalibrates. Cost: two byte
  loads in the run-end test, evaluated only after `duration_us` (not on the
  decoder's per-edge budget). Tests (`t_run_boundary`): a run whose duration
  ends after slot 3 goes on to answer slot 9 and ends between slots 9 and 10
  (the next run hears the 6 remaining EOFs, silent); a 2 ms run waits for the
  option-1 EOF 20 ms later and answers it; a VCD that stalls 450 ms after
  slot 3 → run 1 ends at the grace with the round open, slots 4 and 5 are
  sent between the runs, run 2 hears slots 6..15 and stays silent. Mutants:
  no start `frame_error`, no deferral, deferral on the round only — all
  killed at both ratios.
- **[R-2] WRITE window clamped to the engine bound** (finding 1, minor;
  reader binding). Confirmed: the WRITE wait's window (T_last 20 ms) for
  `rx_max` 56 plus a long request exceeded `RF_ENGINE_MAX_XFER_NFC` 678000
  once n_tx + n_rx > 97, and `iso15693_rf_xfer` returned `RF_PARAM`; a
  standard option-0 Write Multiple of 8 × 4 B through `iso15693_vcd_raw` (46
  wire bytes, `rx_max` 54 → window for 56) failed (probe numbers reproduced:
  694656 > 678000). §2.4 said "not clamped, the VCD never asks for more",
  which holds for the VCD's own commands only. Fix: new pure
  `iso15693_rd_window_fit(wait, rx_max, tx_nfc, delay_nfc, &window)` (header,
  shared with `air15693`): the §2.4 window if it fits; else, for the WRITE
  wait only, the window for the largest answer k < min(rx_max, 56) that fits,
  provided k ≥ `ISO15693_RD_WRITE_ANS_MIN` 4 (an option-0 write-alike answer
  is flags + error code + CRC ≤ 4 bytes); else `RF_PARAM`. An answer that
  starts by T_last is then cut only if it is longer than k; a longer one fits
  if it starts early enough. A static assert proves a 64-byte request with
  the WRITE wait fits a 4-byte answer (k = 33 at 64 bytes, 51 at 46), so the
  `RF_PARAM` path is unreachable for any 1-of-4 request ≤ `ISO15693_WIRE_MAX`;
  T1 windows are never clamped (they always fit, static assert §10). Docs:
  `iso15693_reader_rf.h` header, O-S2.11 in `iso15693_vcd.h`. Tests:
  `fwtest_iso15693_reader_rf` (64 B request + WRITE + `rx_max` 56 → sent with
  the 33-byte window; the rule at its 4-byte floor, below it, T1 never
  clamped, NONE; `iso15693_vcd_raw` Write Multiple 8 × 4 B with a 54-byte
  buffer → `RF_OK`, `00`, memory written, window for 51 B) — 3 checks fail on
  the old binding; `test_air15693` (the same clamp through the air model, a
  1-of-256 10-byte T1 request still `RF_PARAM`, and the raw Write Multiple end
  to end through the real codecs and VICC, answer timed at t1).
- **[R-3] m0sim 15693 bench: engine counters graded at the script end**
  (`tools/m0sim/m0sim.py` `Iso15693Bench._event`, `check_budget.py`
  `iso15693_evaluate`, `tools/m0sim/README.md`). Found by the m0sim rerun
  after [R-1]: every case failed with `clock_gaps` 1 (`clock_catchups` 11, was
  10). Cause (instrumented A/B on one case, the S5 ELF vs the [R-1] ELF): the
  bench ends a session by moving the µs timer 100 s forward when the script
  is exhausted; the old loop read it at its run-end test and left, the new
  loop (one call and two loads more, so a different phase) read it first in
  `now_tick`, counted a clock gap, restarted the session and left on the next
  test. A 100 s jump is a clock gap by definition; no VCD frame was involved
  (the S5 ELF still passes, the [R-1] ELF has the identical per-frame
  results). The bench now snapshots the engine stats when the script ends
  (`st_done`, before the jump) and grades the expected counters there; after
  it only one `clock_gaps` and one `clock_catchups` may be added (anything
  else is a violation), and the summary says so. The 14B / FeliCa benches use
  the same jump and are unchanged (they pass; the same phase fragility
  applies there).
- **Finding 3 (minor): README.** The 15693 milestone entry still said the M0+
  model of the tag ELF was not done; replaced by the S5 result (PASS at r25
  and r10 on both boards, t1 4352..4363/fc, decoder ≤ 194 clk at 10·fc,
  masked ≤ 49.5 ms).

**Findings fixed by tests only (no firmware change).** All in
`fwtest_iso15693_tag_engine.c`; each new case puts the event inside a 16-slot
round (our slot 9, the frame before slot 4's EOF) and/or between an option-1
write and its EOF, so a missing `frame_error` / `commit` shows as a slot or
pending answer. `check_round_ended`: no TX, 15 lone EOFs, `inv_slot` none.
- **Finding 4 (major): decoder ERR → `frame_error` unverified.** Confirmed
  (M12 survived). `t_err_frame`: an addressed read whose EOF never comes
  (decoder ERR, missing symbol, not a CRC error) in the round → `frame_err` 1,
  `crc_err` 0, round ended; the same before an inventory → the inventory is
  answered on time; between an option-1 write and its EOF → no answer,
  `pend_len` 0. M12 killed (r25 and r10).
- **Finding 5 (major): DATA-overrun `frame_error` masked by the residual ERR.**
  Confirmed (M01 survived; the old case's frame tail, last data symbol 2 +
  EOF = 640/fc, is read as an SOF and ERRs). `t_overrun_data_exact`: the read's
  block is chosen so the last data symbol is 0 or 3 (no 1-of-4 or 1-of-256
  SOF lookalike: in-frame pause pairs are 1024 + 256 d/fc apart, only the
  last symbol + EOF can be 640 or 896), the overrun forced in byte 4 → exactly
  `frame_err` 1, `rx_overrun` 1, round ended; same with a pending answer. M01
  and N01 killed. The old residual case stays as is (documents (b)).
- **Finding 6 (major): `from_edge` re-feed never executed.** Confirmed
  (`dec_refeed`'s second edge unreached; M07, M08, M09 survived). New:
  `t_refeed_err_isr` — the reviewer's sweep: a 1-of-256 request loses its EOF,
  the next 1-of-4 request comes t2 later, an interrupt of 20 / 60 µs (any HAL
  call) at −200..+1200/fc in 20/fc steps around that request's start (142
  runs): always `frame_err` 1, answered on time. `t_refeed_edge` — (EOF, no
  answer) a 16-slot request with our slot 1, a 400 µs interrupt from 2 µs into
  its EOF pause, slot 1's EOF at t3min (6432/fc after the rise): the re-fed
  rise gives the new decoder the `ISO15693_TAG_LONE_LEAD_TICKS` of carrier,
  counted from "now" it would be missed; (LONE_EOF, no answer) a lone EOF
  outside a round, an interrupt from 120 µs after its fall (before the
  decision at ≈ 148 µs) until 10 µs after the next request's first SOF pause
  at t3min: `_edge(that fall)` returns the LONE_EOF and the fall must be
  re-fed; (the reviewer's p_eof_isr) stay quiet with a 20 µs interrupt swept
  −300..+300/fc over its EOF rise, then a read: always answered, no
  `frame_err`. M07, M08, M09 killed at both ratios.
- **Finding 7 (minor): drop paths never executed.** Confirmed by gcov, with
  one correction: a stretched EOF pause (30..1500 µs, the reviewer's
  `p_eof_stretch`) never reaches the [O-S4.6] EOF wait while the time base
  runs: `_idle` times the pause and returns ERR after
  `ISO15693_TAG_PAUSE_MAX_TICKS` (the "ERR with an answer prepared" path).
  The EOF wait only fires when the decoder's "now" stops (a stalled counter).
  `t_drop_paths`: EOF pause stretched to 100 µs (ERR with the answer
  prepared → `commit(false)`), in the round and with a pending answer; 800 µs
  with the 16-bit time base stalled from 6 µs to 700 µs after the fall (mock
  `g_freeze_from/_to`) → the EOF wait drops the answer at 500 µs (`frame_err`
  1, round ended, pending dropped) and an interrupt at fall + 600 µs runs
  before the stall ends; an env overrun at 3/4 of the EOF pause (after the
  EOF result, before DONE) → `late` 1, `rx_overrun` 1, round ended; a
  70-byte request (from the reference pause positions; clean tail) →
  `too_long` 1, round ended. M02, M03, M04, M06 killed at both ratios. A
  watchdog in the mock's cost function (run duration + grace + 1 s) turns a
  run that never ends (M02 with a dead meter) into a failure instead of a
  hang.

**Observed, not changed (open).**
- **O-RF.1 long interrupt over a no-answer LONE_EOF decision.** A LONE_EOF is
  decided by `_idle` 10044 ticks (≈ 2009/fc) after its fall; the new decoder then counts
  carrier from "now". If an interrupt of ≳ 330 µs covers that decision and
  the VCD sends the next EOF at t3min, that EOF lacks
  `ISO15693_TAG_LONE_LEAD_TICKS` and is not counted, so a later slot is
  answered one slot late (seen while writing `t_refeed_edge`: answer at
  slot 3 for a slot-2 card). Needs an interrupt ≈ 4× the env FIFO cover and a
  VCD at t3min (the rf2040 VCD waits ≈ 62000/fc); candidate fix: start the new
  decoder at the LONE_EOF's `t_rise`. Bench item with real readers.
- **O-RF.2 1-of-256 SOF lookalike after a mid-frame restart.** After an
  overrun or overflow inside a frame, a tail of last data symbol 1 + EOF
  (896/fc) is a valid 1-of-256 SOF for the restarted decoder, which then takes
  the next lone EOFs for 1-of-256 data until a position error (7 of 12
  remaining EOFs lost in a 70-byte probe). The round was already ended by
  that frame's `frame_error`, so no wrong-slot answer; a new request in that
  time may be lost. Same family as the D-S1.3 residual (b).
- Surviving engine mutants outside the findings (test gaps, behaviour
  unchanged): overrun → `frame_error` also in SOF2 / P0 (M11), the env-gap
  correction of falls ±40 ticks (N02, N03, M17: inside the decoder
  tolerances), t_rise + 1 tick (M14: inside the 0..+4 tick window), idle
  re-anchor without the hunt check (M15), `len < 2` (M18: a CRC-only frame).

**Verification.**
- Mutants (the reviewers' 24 engine patterns re-applied to the fixed engine,
  M10's pattern adapted to the new run-end test, plus three [R-1] mutants),
  `fwtest_iso15693_tag_engine` at r25 and r10: killed M01, M02, M03, M04, M05,
  M06, M07, M08, M09, M10, M12, M13, M16, M20, N01, N04, N05, R1a/b/c (before
  the review M01, M02, M03, M04, M06, M07, M08, M09, M12 survived); survivors
  as listed above.
- `fwtest_iso15693_tag_engine` 7606 checks per ratio (was 3763),
  `fwtest_iso15693_reader_rf` 1160 (was 1139), `test_air15693` 456 (was 450),
  0 failures at both ratios; the other 15693 counts unchanged (codec 13709,
  frame 6359, cmd 232013, vicc 1010769, generic 646, vcd 63423, integ 3498).
- Host suite (`OUT=… sh ./tests/host/run.sh`): 114 PASS lines, 0 FAIL, both
  ratios, 0 warnings (m0sim stage SKIP, opt-in).
- `./build.sh all` (`-DRF2040_FORCE_PIOASM_LITE=ON`): 18 ELFs, 0 compiler
  warnings, check_boot2 18 OK, check_ramfunc OK for every variant; rebuilt
  after the last (comment-only) source edit: all 18 ELFs byte-identical to
  the ones m0sim ran.
- m0sim `check_budget.py --board both`: `tag` (ntag), `mf1`, `tagfelica`,
  `tag14b` PASS at r25 and r10 (12/12 cases each, run on the bench before
  [R-3]; their benches are unchanged); `--selftest` PASS after [R-3];
  `iso15693` (tag15693 ELF with [R-1], bench with [R-3]) PASS at r25 and r10
  on both boards (10/10 cases per board and ratio): t1 4352.6..4362.0/fc
  (r25), 4353.2..4363.7/fc (r10) of 4320..4384; `_edge` / `_idle` ≤ 194 / 185
  clk at 10·fc; longest IRQ-masked stretch 49.51 ms; the session-end jump was
  read as a clock gap in every r10 case and in no r25 case. Before [R-3] the
  [R-1] ELF failed only that counter (`clock_gaps` 1) in all 12 r10 cases;
  the S5 ELF passes the same case on the same bench (A/B).

### Open items carried by this contract

- O-C.1 reader 10 % ASK per-xfer CC (`tx_ask_cc`), §4.3 / §14.7.
- O-C.2 (closed in rev 1) 1-of-256 rate offset: position-dependent
  tolerance holds to ≈ 840 ppm (§6.3, C8); no tracker.
- O-C.3 dual subcarrier (D6), reader 1-of-256 / low rate (engine cap).
- O-C.4 `ISO15693/*.BIN` card images (M3). (SLIX2 80 blocks: done in S4,
  `ISO15693_VICC_BLOCKS_MAX` 80, O-S4.8.)
- O-C.5 shared reader RX arena across protocols (M3: > 200 KB summed).
- O-C.6 migrate 14B to `rf_env_acc.h` (cleanup, not required).
- O-C.7 optional bench build: reader 1-of-256 for requests ≤ 9 wire bytes
  (1-slot inventory, 28.5 ms) as an own-reader loopback for §14.5.
- O-RF.1 / O-RF.2 (review fixes): a no-answer LONE_EOF decided under a long
  interrupt (new decoder's carrier from "now"); the 1-of-256 SOF lookalike
  after a mid-frame restart.
- O-C.8 hoist CRC-16/X-25 to `src/proto/crc16_x25.[ch]` (cleanup; ELF
  symbol diff + 14B m0sim gate, §3.1).
