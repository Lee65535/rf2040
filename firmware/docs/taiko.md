# Taiko no Tatsujin · Bandai Namco Passport reader

## The actual link

On the **BNA1 Lite** cabinet in the [Taiko service manual, wiring sheets 1/3 and 3/3](https://www.bmigaming.com/Games/Manuals/namco/Taiko-No-Tatsujin-Video-Game-Manual-Bandai-Namco-Arcade.pdf#page=132), follow the cross-reference from COM1 at 3/3.E3 to 1/3.B7. The reader is the BNG card reader (ID) assembly, separate from the QR scanner and drum I/O. The parts list calls it TNT03-24103-00. Page references here are PDF pages 132 and 134, printed 126 and 128.

| PC DE-9 COM1 | X1/J18 | J34 PA9P, reader side |
|---|---|---|
| 2 RXD | 1 | 3 TXD |
| 3 TXD | 3 | 4 RXD |
| 5 signal ground | 9 | 7 signal ground |
| Separate power | — | 1 +12 V, 2 power ground |

[gyt4's original-reader experiment](https://github.com/gyt4/banapass_reader_pn532/tree/d184167bb718fcb637ead2bb6cfb0af55137b269) reports RS-232, 12 V and the native Windows `bngrw.dll`. Its [firmware](https://github.com/gyt4/banapass_reader_pn532/blob/d184167bb718fcb637ead2bb6cfb0af55137b269/wmrw_rev_2_ok.ino) sets **38,400 8N1 toward the game** and **115,200 toward a PN532**. These are different links. The author reports an RC-S620/S inside the reader. The published project contains an implementation derived from captures, without a full timestamped trace. Its README restricts commercial use.

For a USB DIY board assign CDC to the port the game opens. Leave the cabinet's 12 V disconnected. For a cabinet harness use RS-232 level conversion between the signal lines and MCU. Never wire DE-9 voltages or reader power to logic pins. Verify the exact harness and connector orientation for other revisions.

[Aime2bngrw](https://github.com/akechi-haruka/aime2bngrw) exposes the Windows API using another reader. [OpenBanapass](https://github.com/ProjectAsakura/OpenBanapass) also operates at the software boundary. Neither establishes a native serial format. The physical reader path documented here does not need a replacement DLL.

## Framing and transaction lifetime

The [Sony RC-S620/S command reference](https://nagasm.org/ASL/Xcode/fig8/soft.pdf) §§2.2–2.3, 8.2.5 and 8.2.11 and the [NXP PN532 manual](https://www.nxp.com/docs/en/user-guide/141520.pdf) §§6–7 describe related controller protocols. The game talks at this lower level. A tap does not cause a standalone serial message containing an access code.

```text
normal    00 00 FF  LEN LCS  DATA[LEN] DCS 00
extended  00 00 FF  FF FF  LEN_H LEN_L LCS  DATA[LEN] DCS 00
ACK       00 00 FF  00 FF 00
```

- LEN includes direction and command. In a normal frame `(LEN + LCS) & 255 == 0`. In an extended frame use both length bytes in the sum. `(sum(DATA) + DCS) & 255 == 0`. No byte stuffing. Accept extra zeros during sync.
- DATA is `D4 command arguments…` toward the reader and usually `D5 command+1 result…` back. A PN532 error frame uses data `7F`. Distinguish a controller error, an RF status and a successful poll with zero targets.
- A valid command gets a reader ACK **before** processing, then a separate response. Sony specifies starting ACK within 3.5 ms of receiving the command. Queue it before RF work. Do not duplicate a downstream chip's ACK. No sequence field exists, so serialize commands.
- A host ACK can abort outstanding work or confirm a result. RF2040 applies Reset only after the host acknowledges `D5 19`. A new command before that ACK discards the unconfirmed reset. The host should wait 10 ms after the ACK before sending another command, as specified in [Sony §8.2.6](https://nagasm.org/ASL/Sketch02/RFID/sony2.pdf#page=49). The hobby bridge discards host ACKs.

## Commands

The board-specific behavior below comes from [the capture-derived dispatcher](https://github.com/gyt4/banapass_reader_pn532/blob/d184167bb718fcb637ead2bb6cfb0af55137b269/wmrw_rev_2_ok.ino#L176-L423). Hex strings are DATA only. Exact register addresses and command order need a game trace. Matching a request by length alone is a compatibility heuristic.

| Request | Reply | Reader action |
|---|---|---|
| D4 18 01 | D5 19 | Sony Reset. The project calls it wake-up. |
| D4 0C | D5 0D 20 06 00 | Board GPIO inputs |
| D4 0E 01 mode | D5 0F | Lamp mode, no extra status byte |
| D4 0E 08 mode | D5 0F | Beeper mode |
| D4 12 params | D5 13 | Acknowledge parameters locally in the bridge |
| D4 32 81 … | D5 33 | Board-specific RF config item. Standard items can go to PN532. |
| D4 06 …, LEN 12 | D5 07 FF 3F 0E F1 FF 3F 0E F1 | Eight register values |
| D4 06 …, LEN 18 | D5 07 DC F4 3F 11 4D 85 61 F1 26 6A 87 | Eleven register values |
| D4 08 FF … or D4 08 63 … | D5 09 00 | Special writes. The 63 case also forwards in the reference sketch and suppresses downstream output. Its semantics are uncertain. |
| D4 4A MaxTg BrTy … | D5 4B NbTg … | RF2040 polls Type A at 106 kb/s (00) and FeliCa at 212 kb/s (01). A 424 kb/s request (02) returns zero targets without polling. |
| D4 40 Tg … | D5 41 status … | Exchange with selected target. Preserve technology-specific data. |
| D4 A0 timeoutLE frame | D5 A1 status [frame] | Sony CommunicateThruEX. FeliCa mapping below. |
| D4 44 Tg / D4 52 Tg | D5 45 01 status / D5 53 01 status | Deselect/release. Insert 01 before PN532 status in the single-target profile. |

Lamp modes inferred by the project are 00 off, 05 blue breathing, 08 red/yellow, 0B cycling RGB, 0C green/blue, 11 green then blue, 16 red then blue, 1B steady blue. Sound modes are 80 stop/end, 81 single, 82 triple and 93 test. The [manual §6-6-5](https://www.bmigaming.com/Games/Manuals/namco/Taiko-No-Tatsujin-Video-Game-Manual-Bandai-Namco-Arcade.pdf#page=41) provides separate hardware, lamp and sound checks. Passing the serial handshake alone does not test any physical output.

### What to send to a PN532 or FeLeeCa

For a single FeliCa target, `D4 4A 01 01 00 FF FF 00 00` requests one 212 kb/s poll with wildcard system, no request data and one slot. A typical successful reply is `D5 4B 01 01 12 01 IDm[8] PMm[8]`. The first 01 counts targets, the next is Tg, 12 is the FeliCa length including itself and 01 is the polling response code. A request for system information may give length 14. See [NXP AN10609 §3.3.4](https://community.nxp.com/pwmxy87654/attachments/pwmxy87654/nfc/4394/1/PN532C106_Application%2BNote_v1.2.pdf#page=43).

With DTR low, a submitted A0 request can run longer than five seconds. The five-second USB idle timer starts again when the RF request completes or times out.

For Sony A0 the two timeout bytes are little-endian **half milliseconds**. In the observed selected-FeliCa case, remove them, insert target 01 and send `D4 40 01 [FeliCa LEN + body]`. Transform `D5 41 status [result]` to `D5 A1 status [result]` and reframe. Card loss is represented by `D5 A1 01` in the bridge. This translation covers only a selected target. General Sony raw RF semantics are broader. A host-side deadline cannot change a chip's internal RF timeout.

RF2040 preserves the controller status even when no result bytes follow. For example, `D5 41 00` becomes `D5 A1 00`. A missing response or missing status becomes `D5 A1 01`.

The project assumes 18 RF request bytes and 48 controller response bytes. Those sizes fit a two-block FeliCa Read Without Encryption request and a 45-byte RF result plus three controller bytes. This is an inference. Neither the service nor the block addresses can be recovered from those sizes alone. Use actual lengths. For a legacy Type A Banapass, preserve the hardware's native exchange path. A UID-only adapter does not implement the card data exchange.

## Worked wire bytes

These are **generated examples**, not an original startup trace. ACK is shown explicitly on the first transaction and omitted for subsequent commands. The two poll responses are alternatives. The A0 example uses a synthetic IDm, illustrative service 000B, blocks 0 and 1 and a 100 ms deadline.

```text
H 00 00 FF 03 FD D4 18 01 13 00
R 00 00 FF 00 FF 00
R 00 00 FF 02 FE D5 19 12 00
H 00 00 FF 00 FF 00

H 00 00 FF 04 FC D4 0E 01 1B 02 00
R 00 00 FF 02 FE D5 0F 1C 00

H 00 00 FF 09 F7 D4 4A 01 01 00 FF FF 00 00 E2 00
R 00 00 FF 03 FD D5 4B 00 E0 00
R 00 00 FF 16 EA D5 4B 01 01 12 01 01 23 45 67 89 AB CD EF 00 01 02 03 04 05 06 07 EF 00

H 00 00 FF 16 EA D4 A0 C8 00 12 06 01 23 45 67 89 AB CD EF 01 0B 00 02 80 00 80 01 DD 00
R 00 00 FF 03 FD D5 A1 01 89 00   (timeout)

H 00 00 FF 03 FD D4 52 01 D9 00
R 00 00 FF 04 FC D5 53 01 00 D7 00
```

On a bench capture, first check direction, length, ACK latency and DCS. Then look for the first unsupported configuration command, a poll returning no targets, or a selected card timing out during exchange. Only the latter two point directly to RF. Keep private card data out of shared traces.

### Two details worth checking in a reimplementation

- The [reference sketch's deselect failure](https://github.com/gyt4/banapass_reader_pn532/blob/d184167bb718fcb637ead2bb6cfb0af55137b269/wmrw_rev_2_ok.ino#L354) hard-codes BF as DCS for `D5 45 01 27`. Those four bytes sum to 42 hex modulo 256. The required DCS is **BE**. The test suite checks the computed result below.
- For `D4 18`, the sketch assigns 01 to the function byte in its condition. The Sony manual specifies a fixed function of 01. The implementation here validates that byte.

```text
H 00 00 FF 03 FD D4 44 01 E7 00
R 00 00 FF 04 FC D5 45 01 27 BE 00
```
