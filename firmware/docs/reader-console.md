# Reading cards over USB serial

The app firmware includes reader commands by default. Open the USB serial
port, assert DTR and disable local echo. Run `info` to check the carrier
board. Place a FeliCa card on the 1.0.0 and enter each command on its own line.

```text
reader open
reader poll f
reader watch f
```

`reader poll f` polls once. `reader watch f` keeps polling until you press
Ctrl-C. Then send `reader close` to turn off the RF field. For scripts,
use `reader poll` because `reader watch` redraws the same line.

Replace `f` with `a` for NFC-A, `b` for ISO 14443B or `v` for ISO 15693.
Omitting the selector tries FeliCa, NFC-A and ISO 14443B in that order.
ISO 15693 requires an explicit `v`.

See [section 2](#2-commands-and-replies) for reply formats. The console
supports reading and diagnostics. Card write commands return `err unsupported`.

Use the up and down arrows to recall the last five console lines. Press
Enter to run an edited line. History includes the full key in `reader mblk`.
The firmware clears it on disconnect and never writes it to flash.

### Panel feedback

The panel turns white when a card command starts, blue on a successful
read and red on an error. An empty poll or inventory stays white.
`reader watch` updates the colour as cards arrive or leave. A single
`reader poll` holds its result. Ctrl-C during watch, `reader stop`,
`reader close` or disconnect clears the overlay.

On 1.0.0 with `rgb hold on`, the reader can update its status between
exchanges. Ordinary animations wait for field release, so use
`reader close` to resume them. `rgb reader` reports whether feedback is
enabled. `rgb reader off` disables it until `rgb reader on` or reboot.

### Carrier differences

Check `info` for the firmware carrier. To see the current receiver setting
without changing it, use `reader bias` on 1.0.0 or `reader dac` on B6. Either query works with the reader closed. The other carrier's
control returns `err unsupported`.

On 1.0.0, `ok bias=auto` means the reader learns GP3 polarity separately
for NFC-A, FeliCa and ISO 15693. To compare the two levels with a known
NFC-A test tag, keep the tag stationary and run the following sequence.

```text
reader open
reader bias low
reader poll a
reader bias high
reader poll a
reader bias auto
reader close
```

Each assignment releases the field and clears the current card selection,
even when repeating the same setting. The next poll applies the selected
level. By default it waits for quiet LEDs. The 1.0.0 bench command
`rgb hold off` allows LED updates during RF until `rgb hold on` or
reboot. Query the setting with `rgb hold`. Both modes verify that GP1
is idle before transmitting. ISO 14443B always uses low. GP14 remains dedicated to the
tag detector. The reader line of `/stats` reports the last applied GP3
level as `index` (0 low, 1 high). This can differ from the requested
setting until the next field start.

Forced trials preserve the automatic choices and any pending retry.
`reader bias auto`, closing the session or losing ownership restores
automatic operation. A failed field start clears the cached protocol
so a retry starts the field again. On DAC carriers, `index` stays zero.

### Receiver and RGB tests

Use a stationary card and a fixed bias for comparisons. Start with
`rgb reader off`, `reader open`, `reader bias low`, then repeat with `reader bias high`.
Keep the same brightness and budget throughout. Use the four conditions
below in rotating order. Send `rgb stress off` and reassign the bias
between blocks to release the field before changing the panel.

| Condition | Commands in order |
|---|---|
| Dark | `rgb hold on`, `rgb off` |
| Steady white | `rgb hold on`, `rgb white` |
| Repeated white frames | `rgb hold off`, `rgb white`, `rgb stress data` |
| Alternating white and black | `rgb hold off`, `rgb white`, `rgb stress load` |

For a hold control repeat either stress pattern with `rgb hold on`.
The two patterns request a frame every 751 µs at most, subject to core1
wakeups. The normal colour and current limits apply. `rgb stress` shows
the mode and the cumulative number of complete frames submitted to the
LED FIFO since boot. Stress stops after 15 s, on USB disconnect, a new
panel colour or self-test, or with `rgb stress off`.

- `reader noise off` and `reader noise on` sample GP1 for about 2 ms with
  the local carrier off or unmodulated. Both require a forced bias and
  release any selection. They wait for settling, send no card command
  and finish with the field off. A failed startup reports
  `err rf stage=field`. A capture failure is separate from a quiet window.
  `rgb` counts FIFO submissions around the sample window. Check it to
  confirm concurrent activity. USB pacing can leave some windows empty.
- `edges` counts PIO detections of the active polarity. An already active
  pin can generate the first event. `first_cyc` is latency from arming and
  `min_cyc` is the shortest inter-event period, both in system clocks
  (zero if absent). `near_fc16` counts intervals of 15–17 carrier cycles.
  Exclude `lost=1` from rates (buffer full, RX stall or undrained FIFO).
  `active/samples` is a separate software sample fraction, with
  `start_active` and `end_active` sampled at the boundaries. These are
  digital comparator measurements. They cannot measure analog noise
  amplitude or guarantee detection of every short pulse.
- To exercise real TX recovery, follow `reader poll f` with `reader rx f`.
  `reader rx a|f|b|v` returns the last transfer for that protocol since boot,
  which may be stale if the poll failed before TX. Read it only after an
  exchange. `words` counts envelope capture words, `overflow` indicates a
  truncated capture, and `start_nfc` counts carrier periods from TX end.
  For A, inspect decoded bits and FDT from the last pause. For F, inspect
  frame count and first preamble transition from command end. For B and V,
  inspect decoded bytes and SOF from the EOF rise. All `*_nfc` use carrier
  periods. Zero timing can mean that a frame was never found.
- Finish with `rgb stress off`, `reader bias auto`, `reader close`,
  `rgb hold on`, `rgb off` and `rgb reader on`. For a sensitivity check, repeat at a
  larger fixed gap where the dark control occasionally misses.

### Poll a single technology

Use `reader poll a` when testing a known NFC-A tag. It skips the FeliCa
search and keeps another technology from taking priority. Use
`reader poll f` for FeliCa, `reader poll b` for ISO 14443B, or
`reader poll v` for the ISO 15693 inventory. Plain `reader poll` still
tries FeliCa, NFC-A and ISO 14443B in that order and stops at the first hit.

For the `a`, `f` and `b` selectors, `err rf stage=field` means the reader
could not start or switch the field. On 1.0.0, check the GP1 idle signal and
LED activity. `err rf stage=poll` means the field was ready but the exchange
failed or the reply was malformed. Silence gives `ok cards=0`.

For a Type 2 test tag, send these lines over the USB console.

```text
reader open
reader poll a
reader uinfo
reader upage 16
reader udump auto
reader close
```

`uinfo` can also run immediately after `open`. It selects the tag and
requests its public version bytes without reading any memory pages.
For the repository's NTAG215 model the reply looks like this.

```text
ok uid=04112233445566 version=0004040201001103 model=ntag215 pages=135
```

The model and total page count are hints based on the version reply.
Only exact matches for the three NTAG21x profiles in
[`ntag21x.c`](../src/proto/ntag21x.c) get those hints. A different
eight-byte response still returns `uid` and `version`. A tag can report
any version bytes, so the reply cannot establish authenticity.

`reader upage 16` reads four pages beginning at 16. Use a decimal start
page from 0 to 255. A page outside the tag's memory normally returns
`err read`. A READ near the end may wrap to page zero (see §9).

`reader udump auto` asks for the version once and reads 45, 135 or 231
pages for the three recognized models. It uses a single activation for
the version and the paced reads. The result includes only pages read
successfully. A version the firmware cannot identify returns
`err unsupported`. For a tag without GET_VERSION, use `reader udump`
for 16 pages or supply a count from 1 to 256. Press Ctrl-C or send
`reader stop` to interrupt a dump without closing the session.

## 1. Architecture

```
 core1 (USB console thread)                         core0 (dispatcher)
 usb_cdc.c exec_line: "reader <words>"
   reader_cmd_parse(words, &job, reply)  --local--> "err parse" / "err unsupported" / "ok" (stop)
   job -> RF_OP_READER (src CDC, p = &job) ------->  op_reader: reader_cmd_step(&D.reader, job, rf_pn532_be())
   <------------------- response (rc, job lent back) one step's text in job->out, job->done
   print job->out; !done -> post the same job again (paced replies)
   done -> wipe job (key), s_rd_open = job->sess_open
```

- `src/host/reader_cmd.[ch]`: pure (no SDK), the parser (core1) and the step machine (core0) over
  `pn532_be_t` (the Aime reader's radio layer: `field`, `xfer`, `a_activate`, `mf1`, `f_poll`, `b_reqb`,
  `abort`, `beat`). ISO 15693 goes through `iso15693_vcd` with a transport adapter over `be->xfer`
  (proto `RF_RD_15693_ASK100`, no CRC flags: the VCD adds / checks the CRC itself; a lone EOF is
  `RF_XF_EOF_ONLY`; the adapter calls `be->beat` before each exchange and returns `RF_TIMEOUT`-class
  failure fast when `be->abort` is true). FeliCa frames use `src/felica/felica_cmd.[ch]`.
- `rf_mailbox.h`: `RF_OP_READER` (request lane), `p = reader_job_t` lent, `p == NULL` closes the session.
  Only `RF_SRC_CDC` may send it (others: rejected).
- `rf_dispatch.c`: `D.reader` (`reader_sess_t`); `op_reader`; every `is_rf_op` request and every radio
  Aime command calls `reader_cmd_lost(&D.reader)` (the new owner has the field: no field switch);
  `c0_state()` reports `RF_C0_READER` while `D.reader.open` and nothing else runs.
- Build option `RF2040_READER_CMD` (CMake, default **ON** for the app image). OFF: no `reader_cmd.c`, no
  `RF_OP_READER` case, `reader ...` answers `err unsupported` (as today), `help` unchanged. Both settings
  must build and pass their tests (as `RF2040_AIME_CMD` does both ways).

### 1.1 Console flow (core1)

- For a live terminal, run `reader open` then `reader watch`. To limit
  polling to one technology use `reader watch a`, `reader watch f`,
  `reader watch b` or `reader watch v`. The first scan runs immediately.
  Each subsequent scan starts at least 200 ms after the previous reply,
  once USB has space. Only one poll is outstanding at a time.
- Watch prints changed card details or ISO 15693 inventories once. It
  appends a consecutive count such as `x3` to the status line and redraws
  that line with carriage return, including for empty scans. Use a terminal
  that treats CR as return to column zero. The log mirror pauses during
  watch. Scripts expecting ordinary CRLF replies should use `reader poll`.
- Ctrl-C or `reader stop` ends watch with `ok stopped` and keeps the reader
  open. A new command also ends watch and runs in order. Use `reader close`
  to release the field and resume LED updates. Losing ownership ends watch
  with `err reader-closed`. Disconnecting abandons the watch and closes
  the session. Watch reserves 64 extra TX bytes for redraws and the count.
- The parser handles reader subcommands before rejecting unexpected arguments.
- The console runs one reader request at a time. While `udump`, `vdump`, `vblk`, `vinv`
  or `fsys` is in progress, send **Ctrl-C** (one byte, 0x03) or the exact line
  `reader stop` at the start of the next line. Cancellation ends the interrupted
  reply with `err cancelled`. The line form then echoes `reader stop` and returns
  its own `ok`. A read that has already completed keeps its normal status.
  The reader stays open. A long hardware transaction can finish before the abort
  takes effect. Core1 waits for the outstanding job to return before wiping it.
- Other input stays in order. A split stop prefix is held across USB packets.
  If the next line turns out to be a different command, it is echoed and run
  after the read completes. A stop queued behind other input waits its turn.
- Room: before posting each step, `tx_room()` must leave `READER_OUT_MAX + 2` free; while a step is
  outstanding, `tx_room()` reserves `READER_OUT_MAX + 2` for its answer (as `sniff` reserves
  CDC_SNIFF_OUT, D-S6.19), so the log mirror cannot take it. `exec_line`'s `need` for `reader` is
  `READER_OUT_MAX` (the first step's answer); the Enter echo and that reservation are taken together.
- Response: `usb_cdc_rsp()` matches `RF_OP_READER` and the outstanding seq; prints `job->out[0, out_len)`
  whole (it fits: reserved); `rc == RF_RC_ABORTED` / `RF_RC_REJECTED` prints `err rf` and ends the
  command (REJECTED: built without `RF2040_READER_CMD` on core0, or a non-CDC source — cannot happen from
  this console, but never hang); `!done` posts the next step when the room exists (from `usb_cdc_task`,
  retried each task while the mailbox is full or the ring lacks room); `done` wipes the job (memset 0),
  updates `s_rd_open = job->sess_open`.
- Close: a DTR edge, or the console locking to a binary protocol (PN532 or Aime frame) while `s_rd_open`,
  posts `RF_OP_READER` with `p == NULL` (abort the outstanding step first with `rf_mb_abort_upto`, as the
  Aime close does; retry the close post each task while the mailbox is full; do not reuse the job until
  the outstanding step's response came back). After the close (or `reader close`) response: emulation
  restart rule §3.
- The closed port drops any reply text (as `sniff`'s `s_sniff_drop`): a response arriving after a DTR edge
  is consumed silently, and a paced command is abandoned (no further steps).

## 2. Commands and replies

All replies end with exactly one status line, `ok ...` or `err <word>[ fields]`; data lines come before it.
Lines end CRLF; hex is upper case; `<nn>` is a decimal number of at least 2 digits (3 when >= 100) unless
stated. Any parse problem (missing / extra / malformed word, number out of range) is `err parse`; an
unknown or out-of-scope sub-command is `err unsupported`. Commands other than `open`, `close`, `stop`,
`dac` and the read-only `bias` query need an open session. Without one they answer `err reader-closed`.

Common errors of the card commands: `reader-closed` (no session, or another request took the RF front
end: §3), `rf` (the field could not be switched, or an exchange failed in a way that is not "no answer":
CRC / framing / collision where not stated otherwise, or the step was aborted), `no-card`.

| Command | Reply | Errors |
|---|---|---|
| `reader open [force]` | `ok mode=reader`: core0 stops what owns the RF front end (tag session, sniff session, PN532 continuation, Aime selection: as an RF op from a host does) and the session is open; the field, whose state is unknown (the old owner may have left a card selected), is switched off, and switched on lazily by the first card command (NFC-A, `RF_RD_14A`). Already open: `ok mode=reader` again, nothing changes | `busy owner=<i2c\|uart>` without `force` when a host link holds the RF front end (`host_link_lock()` is locked to I2C or UART); `parse` |
| `reader close [force]` | `ok mode=emulate` when an emulation runs after the close (restarted by it, §3, or already running: a host's TAG_START), else `ok mode=idle`: field off (if this session switched it on), session closed. Without a session: the same, nothing to switch off | `parse` |
| `reader stop` | `ok`. An interrupted watch ends with `ok stopped` first. Other interrupted reads end with `err cancelled`. See §1.1 for Ctrl-C and command ordering. | — |
| `reader watch [a\|f\|b\|v]` | Repeat the matching poll and update the last status line in place (§1.1). The default scans F, A and B. Use `v` for ISO 15693. | Same as the corresponding poll. RF errors are retried. |
| `reader poll` | no card: `ok cards=0`. FeliCa first (Polling SC FFFF, RC 0, TSN 0): `card tech=felica idm=<16 hex> pmm=<16 hex>`. Else NFC-A (WUPA, anticollision, select; no RATS): 4-byte UID and SAK & 0x18 != 0: `card tech=mifare uid=<8 hex> sak=<2 hex> atqa=<4 hex>`; 7-byte UID, SAK 00, ATQA 4400: `card tech=ultralight uid=<14 hex> sak=00 atqa=4400`; any other: `card tech=nfca uid=<2n hex> sak=<2 hex> atqa=<4 hex>`. Else (rf2040 extension) ISO 14443B (REQB AFI 00): `card tech=iso14b pupi=<8 hex> atqb=<hex of the whole ATQB>`. Then `ok cards=1`. ATQA in air order (byte 0 first: `4400`) | `reader-closed`; `rf` when no technology found a card and at least one gave a garbled answer (CRC / frame / collision status) or the field failed |
| `reader poll a`, `reader poll f`, `reader poll b` | Same card line and `ok cards=1` as `poll` for that technology only. Silence gives `ok cards=0`. | `parse`, `reader-closed`, `rf stage=field`, `rf stage=poll` |
| `reader poll v` | Alias of `vinv`. Returns tag lines and `ok tags=<n>[ collisions=<k>]`. | Same as `vinv` |
| `reader uinfo` | `ok uid=<14 hex> version=<16 hex>[ model=<name> pages=<n>]`. Sends GET_VERSION (60) to an NFC-A target with seven-byte UID, ATQA 4400 and SAK 00. | `reader-closed`, `no-card` (activation silent), `not-ultralight`, `unsupported` (invalid-command NAK), `no-response` (silent after activation), `rf` (field failure, corrupt or malformed reply) |
| `reader fpoll <4 hex SC>` | `card tech=felica idm=<16 hex> pmm=<16 hex>` then `ok`: Polling with that SC (RC 0, TSN 0) | `parse`, `reader-closed`, `no-card` (no answer), `rf` (malformed answer / field) |
| `reader fblk <0-13>` / `reader fblk 0x<1-2 hex>` | `blk <2 hex block> svc=<4 hex> <32 hex>` then `ok`: decimal n reads S_PAD n through service `0009`; `0x<hex>` reads that block through `000B`. The card: wildcard Polling (SC FFFF) | `parse`, `reader-closed`, `no-card`, `not-felica` (no FeliCa answer but an NFC-A card activates), `rf`, `status sf1=<2 hex> sf2=<2 hex>` |
| `reader fread <4 hex svc> <first 0-255> [<n 1-6> [<4 hex SC>]]` | `blk <nn> <32 hex>` per block (decimal block number), then `ok`. One Read Without Encryption per block. With SC the card is the one answering that SC's Polling (`no-card` if none), else the wildcard poll as `fblk`. `first + n` <= 256. A failing block keeps the lines before it and ends with the err line (no `ok`) | `parse`, `reader-closed`, `no-card`, `not-felica`, `rf`, `status sf1=<2 hex> sf2=<2 hex>` |
| `reader fsys` | paced: `sys <4 hex SC> idm=<16 hex> pmm=<16 hex>[ name=<word>]` per system, then `ok systems=<n>[ rsc=none]`. Step 1: Polling FFFF with RC 1 (the answer's RD gives the SC), then Request System Code (0x0C); each later step polls one listed code with RC 1 (TSN 0) and prints its line, or `sys <SC> idm=- pmm=-` when nothing answered it. No RSC answer: the one SC from the poll is listed and the status line ends ` rsc=none`. Names (only these): `88B4` amusement-ic, `12FC` ndef, `FE00` common-area, `0003` transit. At most READER_FSYS_MAX systems | `reader-closed`, `no-card` (step 1 silent), `rf` |
| `reader upage <0-255>` | One READ (30) returns 4 lines `<pp> <8 hex>` for pages p..p+3, then `ok`. Numbering wraps to 00 on a detected rollover (§9). | `parse`, `reader-closed`, `no-card` (no NFC-A card), `not-ultralight` (another NFC-A card), `read` (NAK, no answer, bad CRC) |
| `reader udump [auto\|<pages 1-256>]` | paced, one READ (4 pages) per step: `<pp> <8 hex>` for pages 0..pages-1 (default 16, or use `auto` to determine the NTAG21x size), then `ok len=<4 x pages> crc=<4 hex>` (§7 CRC over the page bytes printed). A READ that fails after k lines: `err read` alone when k == 0, else `err read len=<4k> crc=<4 hex>`; pages past the card's end end the dump the same way (a READ past the end NAKs; a READ that rolls over to page 0 at a known Ultralight / NTAG end, 41 / 45 / 135 / 231 pages, is cut there: §9) | as `upage`, and as `uinfo` for `auto`. `unsupported` for `emulate` / `load` (FeLeeCa's image load is out of scope) |
| `reader mblk <0-255> <a\|b> <12 hex key>` | `blk <nn> <32 hex>` then `ok`: activate the NFC-A card, authenticate the block's sector with the key, READ (30). Block numbers past 63 (4K cards) are an rf2040 extension | `parse`, `reader-closed`, `no-card`, `not-mifare` (SAK & 0x18 == 0), `auth`, `read` |
| `reader vinv` | `tag uid=<16 hex> dsfid=<2 hex>` per ISO 15693 tag, then `ok tags=<n>[ collisions=<k>]`. 16-slot Inventory with mask recursion (iso15693_vcd_inventory, depth ISO15693_VCD_DEPTH_MAX; FeLeeCa does one round of 16 without recursion: ours finds more), up to 16 tags, at most 32 rounds (512 exchanges, §4). UID most significant byte (`E0`) first | `reader-closed`, `rf` (also after tag lines: a transport error, or the 32 rounds spent) |
| `reader vinfo [<16 hex uid>]` | `ok uid=<16 hex>[ mfr=nxp\|st\|ti][ blocks=<n> bsize=<n>][ afi=<2 hex>][ dsfid=<2 hex>][ ic=<2 hex>]`: Get System Information (2B), each field the tag gives; `mfr=` from UID byte 1 (`04` nxp, `02` st, `07` ti), left out for others. Without a UID: one inventory round (depth 0); one tag: that tag; several: `err collision`; none: `err no-card` | `parse`, `reader-closed`, `rf`, `no-card`, `collision`, `status code=<2 hex>` (the tag's ISO 15693 error code) |
| `reader vblk [<16 hex uid>] <n>[,<n>..]` | paced, one block per step: `<nnn> <hex>` per block in the order given (3 decimal digits; 2 hex digits per block byte), Read Single Block (20) addressed, sent once more after a lost or garbled answer; a refused block is `<nnn> -- code=<2 hex>` and the command goes on. Then `ok blocks=<b> len=<n> crc=<4 hex>` (b and n count the blocks read, not the refused ones). 1 to 8 blocks, each 0-255 | as `vinfo` without `status`; after a block that could not be read (no answer twice, rf): `err <no-card\|rf\|reader-closed> blk=<nnn>` and, when block lines were sent, ` blocks=<b> len=<n> crc=<4 hex>` |
| `reader vdump [<16 hex uid>]` | paced: every block as `<nnn> <hex>`, then `ok blocks=<b> len=<n> crc=<4 hex>`. Count and size from Get System Information (up to 256 blocks); without it (or without its block-size field), Read Single Block from 0 until the first refusal, the block size taken from the first answer. One Read Single Block per step (an rf2040 simplification: FeLeeCa uses Read Multiple; ours trades speed for one code path) | as `vblk` |
| `reader dac [<n>\|auto]` | `ok dac=<n\|auto> top=<RF_DAC_TOP>` on B6. With no argument, reports the existing setting. A decimal value from 1 to 65535 (1–5 digits) sets a fixed threshold clamped to RF_DAC_TOP. Each field start and poll applies it on NFC-A, FeliCa and ISO 15693 without a search or idle peak probe. ISO 14443B retains its own calibration. The setting lasts until `auto` or reboot and survives `close`. No field switch. | `parse`, `unsupported` (1.0.0) |
| `reader noise off\|on` | 1.0.0 only. Sample GP1 with a forced bias and the local field off or on. See [units](#receiver-and-rgb-tests). | `set-bias`, `reader-closed`, `rf` |
| `reader rx a\|f\|b\|v` | 1.0.0 only. Read the last transfer snapshot for that technology. | `reader-closed`, `parse` |
| `reader bias [auto\|low\|high]` | `ok bias=auto`, `ok bias=low` or `ok bias=high` on 1.0.0. With no argument, reports the current policy. An assignment releases the field for a fresh trial on the next poll. Closing or losing the session clears the override. | `parse`, `unsupported` (DAC carriers), `reader-closed` (assignment only), `rf` (field release failed, setting unchanged) |

`reader open force` / `reader close force`: `force` lifts the host-link `busy owner=` refusal of `open`;
`close force` is `close` (one console, nothing else can hold this session).

<a id="sessions"></a>
## 3. Sessions and ownership (FeLeeCa §9, adapted)

- A session belongs to the USB console. It lasts until `reader close`, a DTR edge (port closed / re-
  opened), or the console locking to a binary protocol (PN532 / Aime frame on the same port).
  USB suspend with DTR still asserted keeps the session, pending input and replies. A bus reset ends it.
- **Another request takes the RF front end** (an I2C / UART / CDC-PN532 host's RF op, a TAG_START, a
  sniff start, or Aime radio-on). Core0 ends the console session. A new initiator releases the old field
  and observes the 5.1 ms reset interval. Raw transfers inherit the live field. A failed tag load leaves
  the field off. PN532 changes to retry counts, timeouts or saved analog settings alone leave another
  transport's field in place. After a takeover, the next console card command returns
  `err reader-closed`. Check `reader=usb` in `info` to identify a console session.
  The mode can still be `reader` if another host is using the RF field.
- A UART or I²C lock persists until the firmware reinitializes the host link.
  During that time `reader open` returns `err busy owner=uart` or `err busy owner=i2c`.
  Pause the host before using `reader open force`. The lock stays in place
  and the next RF request from that host can take over again.
- **Emulation restart.** Closing a live console session can restore the configured
  boot emulation if `boot_mode != 0` and no host link is locked. Once another
  host takes over, a late `reader close` or DTR change cannot restart emulation
  over that host's session.
- `info` and `status` show `mode=reader` while the console session is open or another host
  holds the RF field. In `info`, `reader=usb` means the console owns the session.
  A raw field request, PN532 selection or Aime command can leave the field on after the
  command returns. That state reports `mode=reader` and `reader=none`. Check `status` for
  the transport lock. Closing a stale console session leaves the other host's field alone.
  Release that field before using `tag start`.
- Field handling as the Aime reader (`aime_field`): one protocol at a time; switching from a protocol
  whose card may be active (`active_a`) cycles the field (off, the backend's t_RESET 5.1 ms, on) so a
  selected / authenticated card returns to IDLE; every NFC-A command starts from WUPA; a step never
  assumes the previous command's selection survived. `active_a` is set by every NFC-A activation attempt that
  reached the air (also "no answer": a lost SELECT answer leaves a card READY), and `reader open` switches the
  unknown field off, so the first command never meets a card the previous owner left selected (§9).

## 4. core0 step rules

- One step is bounded: one poll sequence, one block / READ, one inventory, or one system. No step may
  loop unboundedly (ISO 15693: at most 512 exchanges per step, `RD_V_XCH_MAX`, since CRC / framing noise counts
  as collided slots and would make the mask recursion visit 69905 rounds); `be->beat()` between exchanges; `be->abort()` checked between exchanges: true ->
  `RF_RC_ABORTED`, out_len 0.
- `job->out` is written whole per step (never more than READER_OUT_MAX; static-assert the worst cases).
- The step validates `job->cmd` and its arguments again (core0 must not trust the lent struct blindly
  for buffer indices: `nblk <= READER_VBLK_MAX`, `count <= 256`, `bsize 1..32`, etc.).
- No step keeps the MIFARE key after it returns (the MF1 executor's own cipher state is the executor's).
- Status mapping: `RF_NORESP` / `RF_TIMEOUT` = no answer; `RF_CRCERR` / `RF_FRAMEERR` / `RF_PARITYERR` /
  `RF_COLLISION` / `RF_OVERFLOW` = garbled; `RF_FIELD_OFF` / `RF_PARAM` = field / setup failure -> `rf`.

## 5. Tests

The [command tests](../tests/host/test_reader_cmd.c) cover parsing and scripted card exchanges. The [USB tests](../tests/host/fwtest_usb_cdc.c) cover serial sessions. For real cards see the [bench tests](m3-bench.md).

## 6. Help text

Use `help reader` for the commands compiled into the running image. 1.0.0 has `bias`, `noise` and `rx`.

## 7. Dump CRC

FeLeeCa §7: CRC-16/CCITT-FALSE over the bytes whose hex the data lines print after their first word, in
the order sent; refused (`--`) lines add nothing. `len=` is that byte count.

## 8. Differences from FeLeeCa

- No `mv=` / `drive=` supply fields (rf2040 has no supply measurement; FeLeeCa leaves them out when not
  measured, so clients already accept that).
- Other hosts take the RF front end instead of being refused (§3).
- `reader open` waits for the first card command before switching the field on. The interruptible
  reads and stop replies are documented in §1.1.
- Extensions: `card tech=iso14b`, `sak=` / `atqa=` on every NFC-A `card` line, `udump <pages>`, `mblk`
  blocks 64-255, `vinv` mask recursion, `info ... reader=`, `help reader`.
- Lines end CRLF (the rf2040 console's convention; FeLeeCa sends LF).
- `reader close` answers `ok mode=idle` when no emulation runs after it (no settings auto-start, a host link
  locked); FeLeeCa always restarts its emulation and answers `ok mode=emulate`.
- Plain `help` lists only the read commands: FeLeeCa's capability probes (web `core/board.js` PROBES) find
  `reader stop`, `reader vinv` and `reader fsys`, but not `reader mprng`; the `reader fsys` probe also turns on
  the client's FeliCa tools, whose `reader fsvc` / `reader fmac` answer `err unsupported` here (the client
  reports old firmware for that action).
- `udump`: a READ that fails after k > 0 lines ends `err read len=<4k> crc=<4 hex>` (FeLeeCa: plain `err read`);
  pages past the card's end end the dump the same way (§9).
- FeliCa block reads (`fblk`, `fread`) without an answer, also a card leaving mid-`fread`, are `err no-card`
  (FeLeeCa: `err rf` for every failed exchange).
- A wrong word count is `err parse` (FeLeeCa's table lookup falls through to `err unsupported`).
- NFC-A classification: `poll` prints `tech=mifare` only for a 4-byte UID with SAK & 0x18 != 0 (a 4-byte UID
  with SAK 00 / 20 is `nfca`; FeLeeCa: `mifare` for every 4-byte UID), and `mblk` takes any card with SAK & 0x18
  != 0, also a 7-byte UID with SAK 08 (FeLeeCa: `not-mifare` unless the UID has 4 bytes).
- ISO 15693 strictness: Get System Information must be exactly the length its info flags give
  (`iso15693_parse_sysinfo`; a tag that sends trailing bytes is `err rf` from `vinfo`, FeLeeCa accepts longer
  answers); an error answer longer than 2 bytes is `err rf` (FeLeeCa: a refusal, `status code=`).
- `vinfo` / `vblk` / `vdump` without a UID use one 16-slot round (one tag plus one noisy slot is
  `err collision`; FeLeeCa: a one-slot Inventory). `collisions=` of `vinv` counts slots left unresolved after the
  mask recursion (FeLeeCa: the garbled slots of its single round of 16).
- `info` says `reader=none` while a PN532 host owns the front end (FeLeeCa: `reader=pn532`); `reader open
  force` never adds ` took=`.

## 9. Reply validation and page numbering

- `upage 14` on a 16-page Ultralight prints pages 14, 15, 00 and 01.
  On an NTAG215 it prints 14, 15, 16 and 17. The reader detects rollover
  in a single READ by matching the returned UID and check bytes against
  the selected UID. The candidate page counts are 16, 20, 41, 45, 48,
  135 and 231. Page numbers also wrap at the 8-bit address limit (256).
  If a larger tag repeats the UID bytes at a candidate boundary, labels
  can wrap early. `udump auto` uses the reported NTAG21x size instead.
- FeliCa Polling replies must contain exactly 18 or 20 bytes including LEN
  and excluding CRC. Block reads and Request System Code replies must
  match the polled IDm and expected length. Malformed block replies stop
  the read with `err rf`. An unusable system list follows the existing
  `rsc=none` fallback.
- With a UID argument, `vinfo` checks the returned UID before reporting
  success to the receiver. Addressed `vblk` and `vdump` use the first
  block result once, even if the tag also supplies system information.
  A decoded refusal counts as a reply. A missing or malformed block after
  any applicable retry lets the next command try the other polarity on 1.0.0.
