# SOUND VOLTEX and beatmania IIDX · ACIO reader protocol

## Pick a bus topology first

The PC is the master. A reader is a numbered node on a serial chain. Enumeration discovers **all** nodes. The reader does local RF work, while the PC starts reads and polls for status. Do not send unsolicited card numbers. A cabinet's main input board and its reader may be on different links.

| Target | Starting profile | Evidence and limitations |
|---|---|---|
| IIDX 19–20 | Two ICCA 1.6.0 nodes, first and second player. Command `0161` returns one byte `01`. | [ACreal_IO game list](https://github.com/Nadeflore/ACreal_IO) and [node setup](https://github.com/Nadeflore/ACreal_IO/blob/master/acrealio/acrealio.ino). IIDX 13–18 uses slotted readers and different sensor states. |
| SDVX older ACIO setup | ICCA 1.6.0 then KFCA game I/O in the [Arduino implementation](https://github.com/Nadeflore/ACreal_IO/blob/master/acrealio/IoBoard.cpp). Same one-byte `0161` reply. | A lone reader cannot satisfy a game expecting the second I/O board. Do not advertise a second ICCA in place of KFCA. |
| IIDX LDJ with libaio / Lightning path | COM1, ICCA 1.7.0, empty `0161` reply. | [IIDX integration](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/games/iidx/iidx.cpp#L457-L464) handles BI2X separately. |
| SDVX Valkyrie KFC G/H | COM1, ICCA 1.7.0, empty `0161` reply. | [SDVX integration](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/games/sdvx/sdvx.cpp#L147-L177). |

For both newer paths, the [serial emulator](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/acioemu/handle.cpp#L18-L20) registers **two logical readers**. This is evidence of an emulator configuration, not a physical reader count. Its [ICCA implementation](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/acioemu/icca.cpp) selects version, power-up and poll behavior by game. With one antenna, map it to one player and keep the other node empty. Two real players require independent card state.

## Byte stream

Start at **57,600 baud, 8N1**. The [SpiceTools host driver](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/reader/reader.cpp#L185-L278) also tries 38,400, 19,200 and 9,600. On CDC these are line coding requests. No baud conversion is necessary unless another physical UART is involved.

1. During synchronization the host sends repeated `AA` and expects `AA` back. ACreal_IO returns one on consecutive markers. SpiceTools has a BIO2 workaround that returns two. Ignore leading noise, accept repeated markers and restart a partial packet on an unescaped `AA`.
2. Decode `FF 55` as `AA` and `FF 00` as `FF`. This applies through the checksum. No terminator.
3. Interpret unescaped bytes after the marker as below. Sum the header and data modulo 256. The last byte **equals** the sum. Escape after computing it.

```text
AA  ADDR  CMD_H CMD_L  SEQ  N  DATA[N]  SUM
AA  70    N  DATA[N]  SUM                     broadcast, separate layout
```

Command is big-endian. Echo command and sequence. Normal replies set bit 7 of the address. Address assignment stays at address 00. Broadcast traffic has no ordinary command header and receives no reader reply here. [Definitions](https://github.com/djhackersdev/bemanitools/blob/5ae0b175170d9ae657b7634ca514b7848923401e/src/main/acio/acio.h) · [encoder](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/acioemu/device.cpp#L82-L107) · [parser](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/acioemu/acioemu.cpp).

## Commands and order

A useful startup sequence is sync → assign → query version per node → startup → start queue → optional session setup → trigger a read → poll. The [Windows reader client](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/reader/reader.cpp#L51-L165) waits 200 ms between triggering and reading encrypted state. This is a client example, not a mandated game delay. Keep serving status from a cache during RF operations.

| Hex | Host payload / meaning | Response data |
|---|---|---|
| 0001 | Address 00, one byte initially 00 | Add number of local nodes to running count. First local address is previous count + 1. A complete chain emulator returns the final count. |
| 0002 | Version | 44 bytes described below |
| 0003 | Startup | 00. Reset the addressed node and stop its scan. |
| 0100 | Clear | 00. Preserve node state, matching the acknowledgement in [Bemanitools](https://github.com/djhackersdev/bemanitools/blob/5ae0b175170d9ae657b7634ca514b7848923401e/src/main/acioemu/icca.c#L104-L108) and [SpiceTools](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/acioemu/icca.cpp#L328-L339). |
| 0080 | Keepalive | Empty in Bemanitools, 00 in SpiceTools |
| 00FF, 0116, 0120 | Compatibility probes, purpose uncertain | 00 |
| 0130 | Start/reinitialize queue, e.g. 00 | 00 |
| 013A | Device control, power-up probe on 1.7 | SpiceTools returns 01 then 00 on subsequent requests. Bemanitools returns 00. |
| 0161 | Initiate card read, examples `01 03 FF FF` or `00 03 FF FF` | Profile-dependent acknowledgement above. No IDm in this acknowledgement. |
| 0134 | Plain status | 16 bytes |
| 0160 | Four host session bytes | Four reader session bytes. Maintain separate session state per address. |
| 0164 | Encrypted status, e.g. `10` | 18 protected bytes. The 16-byte status and big-endian CRC travel together inside the protection. The outer ACIO checksum still covers transmitted bytes. |
| 0131, 0135 | Older engage and slot action | Slotted-reader behavior varies. See [reader driver](https://github.com/djhackersdev/bemanitools/blob/5ae0b175170d9ae657b7634ca514b7848923401e/src/main/aciodrv/icca.c). |

The version body is `03 00 00 00 | 00 | 01 07 00 | 49 43 43 41 | date[16] | time[16]` for ICCA 1.7.0. Date and time are NUL-padded ASCII, e.g. `Dec 26 2026` and `10:00:00`. Minor version 06 changes host expectations. See [Bemanitools command handling](https://github.com/djhackersdev/bemanitools/blob/5ae0b175170d9ae657b7634ca514b7848923401e/src/main/acioemu/icca.c) and [ACreal_IO reader](https://github.com/Nadeflore/ACreal_IO/blob/master/acrealio/Reader.cpp).

### Wavepass status payload

| Offset (decimal) | Meaning |
|---|---|
| 0 | 02 valid card. Common idle 04. The SpiceTools LDJ/Valkyrie profile uses 00 when empty for power-up compatibility. Bemanitools also forces 00 before queue start. |
| 1 | 01 FeliCa, 00 ISO 15693. Slotted hardware uses sensor bits here instead. |
| 2–9 | Eight identifier bytes in reported order, zeros when absent. FeliCa uses IDm, without PMm. |
| 10 | Technology again in Bemanitools and SpiceTools. ACreal_IO leaves this zero. |
| 11 | 03 ready/keypad flag. Omitting it can stall SDVX after a game. |
| 12–13 | Latest and previous key-down event in Bemanitools. High nibble cycles 8–F, low nibble is bit index. RF2040 processes simultaneous presses from the lowest bit to the highest and retains the last two. |
| 14–15 | Big-endian held-key mask. Bits 0–3 are empty/correct, 3, 6, 9. Bits 8–11 are 0, 1, 4, 7. Bits 12–15 are 00, 2, 5, 8. |

Check the [packed state and keypad definitions](https://github.com/djhackersdev/bemanitools/blob/5ae0b175170d9ae657b7634ca514b7848923401e/src/main/acio/icca.h). A card-only board needs another input source when the game expects keypad entry. Keep identifiers out of diagnostic logs.

### Worked wire bytes

Synthetic examples, one marker per frame. H is host, R is reader. The two `0161` replies are alternatives. The last poll shows FeliCa IDm `01 23 45 67 89 AB CD EF`.

```text
H AA 00 00 01 01 01 00 03
R AA 00 00 01 01 01 02 05
H AA 01 00 02 02 00 05
  (44-byte version body as above)
H AA 01 00 03 03 00 07
R AA 81 00 03 03 01 00 88
H AA 01 01 30 04 01 00 37
R AA 81 01 30 04 01 00 B7
H AA 01 01 61 05 04 01 03 FF 00 FF 00 6E
R AA 81 01 61 05 01 01 EA  (1.6)
R AA 81 01 61 05 00 E8     (1.7)
H AA 01 01 34 06 00 3C
R AA 81 01 34 06 10 02 01 01 23 45 67 89 AB CD EF 01 03 00 00 00 00 93
```

For a scope trace, check that the `0161` request length is **four**, even though its escaped data occupies six bytes. If a host issues `0160` and `0164`, plain `0134` support alone will not work. Record the actual command sequence before diagnosing the antenna. A successful COM1 open does not establish which poll mode a game uses.

## Protected poll interoperability

The reader-side format below follows the [Bemanitools session implementation](https://github.com/djhackersdev/bemanitools/blob/5ae0b175170d9ae657b7634ca514b7848923401e/src/main/acioemu/icca.c#L444-L526) and [SpiceTools reader codec](https://github.com/spicetools/spicetools/blob/8957d9d4463e82d4b8c874c25324bd93e655ce5d/reader/crypt.cpp). This session is between the PC and ICCA. It is separate from any card-side authentication.

For `0160`, read H from the host's four payload bytes and send a fresh four-byte R, both big-endian. Initialize the four unsigned 32-bit words for **this reader** in the order below. All arithmetic wraps to 32 bits. For each `0164` response, form the 16-byte status, append its CRC-16/XMODEM (polynomial 1021 hex, initial 0, MSB first, no final XOR, high byte first), then encode the 18 bytes.

```text
session start
  s = [R XOR 05491333, H XOR 1F123BB5, R XOR 159A55E5, H XOR 075BCD15]

for each group of up to four status + CRC bytes
  t = s[3] XOR (s[3] << 11)
  w = s[0] XOR (s[0] >> 19) XOR t XOR (t >> 8)
  s = [w, s[0], s[1], s[2]]
  XOR the group with the corresponding leading bytes of big-endian w
```

Discard the last two unused word bytes, keep the four updated words for the next poll. Each report advances five times. Apply the normal ACIO sum and escaping **after** this step. Do not advance on plain status, another player's poll, bad checksum or a short key exchange.

Test fixture with H = `AB CD EF 01`, R = `12 34 56 78`. Two identical empty 1.7 reports (all zeros except byte 11 = 03) produce the following two successive payloads. This tests the boundary between reports as well as initial setup.

```text
0A E6 43 32 7D 23 1B 18 37 13 1A 7F CA B9 56 C8 1C AC
97 E0 5D F2 38 8F 75 88 38 80 6B 44 39 E4 9A BA 42 AC
```

## Radio byte order

Use the FeliCa IDm as returned by polling. For legacy ISO 15693 inventory, reverse the eight on-air UID bytes into canonical order before inserting them at status offset 2. [ACreal_IO's PN5180 driver](https://github.com/Nadeflore/ACreal_IO/blob/master/acrealio/PN5180Reader.cpp) also filters for an E0 04 prefix. That is a compatibility filter, not proof that a particular card is a game pass. PN532 has no native ISO 15693 inventory command. FeLeeCa can switch the ST25R3916 to NFC-V.
