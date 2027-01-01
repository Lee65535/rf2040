# Aime reader over USB CDC

The M3 app accepts the FeLeeCa Aime reader format when built with
`RF2040_AIME_CMD=ON`. The option defaults to `OFF`. It adds no UART or I²C
protocol and does not change the USB device descriptors.

For a 1.0.0 with RP2040-Zero, build the app from the firmware directory.

```sh
RF2040_CMAKE_ARGS="-DRF2040_AIME_CMD=ON" ./build.sh 1.0.0
```

This builds r25 by default. For r10, prefix the command with `RF2040_RATIOS=10`.

Open the USB serial port with DTR asserted. To verify the build, send
`info` and a newline on the [USB console](m3-design.md#64-usb-cdc-usb_cdcc)
before binary traffic. Look for `aime=on` in the `ok` reply. Send one
binary request at a time.
The first valid Aime or PN532 frame selects that protocol until DTR changes.
Close and reopen the port to switch back to the console or the other protocol.
The Aime session runs on core 0 through the existing reader backend.

## Check the connection without turning on the radio

These hexadecimal vectors include the sync and checksum. The version values
identify the emulated reader. Both are fixed compatibility replies.

| Query | Request | Expected reply |
| --- | --- | --- |
| Firmware | `E0 05 00 01 30 00 36` | `E0 07 00 01 30 00 01 94 CD` |
| Hardware | `E0 05 00 02 32 00 39` | `E0 0F 00 02 32 00 09 38 33 37 2D 31 35 33 39 36 23` |

With pySerial installed, replace the port name with the board's CDC port.
The baud setting is conventional for the reader protocol. USB transports
the bytes in bulk packets.

```python
import serial

with serial.Serial("/dev/ttyACM0", baudrate=38400, timeout=1) as port:
    port.dtr = True
    port.write(bytes.fromhex("E0 05 00 01 30 00 36"))
    reply = port.read(9)
    if reply != bytes.fromhex("E0 07 00 01 30 00 01 94 CD"):
        raise RuntimeError(f"Unexpected Aime reply {reply.hex(' ')}")
    print("Aime reader responded")
```

## Frame format

```text
request    E0 LEN ADDR SEQ CMD        PLEN PAYLOAD SUM
response   E0 LEN ADDR SEQ CMD STATUS PLEN PAYLOAD SUM
```

Each field except the payload occupies one byte. LEN counts unescaped bytes
from LEN through the last payload byte, giving `5 + PLEN` for requests and
`6 + PLEN` for replies. SUM is the low byte of the sum of those same bytes.
Escape every byte after sync, including LEN and SUM. Encode `D0` as `D0 CF`
and `E0` as `D0 DF`. The receiver restarts on an unescaped `E0` even
during a partial frame. It silently drops bad lengths, bad checksums and
incomplete frames after an idle gap of 200 ms. When LEN and PLEN disagree,
the console ignores trailing text until a 200 ms idle gap. A fresh `E0`
can still start a new request immediately.

The response echoes ADDR, SEQ and CMD. A request carries at most 250 payload
bytes. The largest supported command reply carries 120 bytes and fits in
255 bytes on the wire even with worst-case escaping.

| STATUS | Meaning |
| --- | --- |
| `00` | Command accepted. Check the card's own response status inside a FeliCa reply. |
| `01` | Reader unavailable, radio off for an operation that requires it, wrong selection, missing key, authentication failure, RF failure or unusable response. |
| `02` | Unsupported command or an operation outside the supported data blocks. |
| `03` | Invalid command payload length or malformed FeliCa envelope. |

All errors carry an empty payload. A poll with the radio off or no card
present succeeds with a one-byte payload of `00`.

## Commands

Codes and literal byte strings below are hexadecimal. A dash denotes an
empty payload. Versions, radio commands, poll and compatibility
acknowledgements ignore additional request bytes, as FeLeeCa does.

| CMD | Request payload | Successful response payload and effect |
| --- | --- | --- |
| `30` | — | `94` |
| `32` | — | ASCII `837-15396` |
| `40` | Optional reader mode byte | —. Enable the reader field. |
| `41` | — | —. Disable the field and clear selection and authentication. |
| `42` | — | `00` or one card record as described below. |
| `43` | UID, 4 bytes | —. Activate Type A with WUPA and check the UID. |
| `44` | UID, 4 bytes | —. Halt the selected card and clear its selection. |
| `50`, `54` | 6 bytes | —. Replace key slot A or B for this session. |
| `51`, `55` | UID, 4 bytes, then block number | —. Authenticate the sector with supplied key A or B. |
| `52` | UID, 4 bytes, then block number | 16 data bytes from that block. |
| `53` | UID, 4 bytes, block number, 16 data bytes | —. Write one data block after authentication. |
| `71` | IDm, 8 bytes, then a FeliCa packet starting with its LEN | The card's answer starting with LEN and excluding the RF CRC. |
| `62`, `81`, `F0`, `F5` | Ignored | —. Compatibility acknowledgements only. These do not reset the board, clear keys or drive an LED. |

**Poll** tries FeliCa at 212 kbps with system code `FFFF`, request code zero
and one slot. If there is no reply, it tries Type A. A FeliCa result is
`01 20 10` followed by IDm and PMm, eight bytes each. A Type A result is
`01 10`, the UID length (`04` or `07`) and the UID. The four-byte result is
already selected. Polling again clears the previous selection and authentication.
If a Type A activation loses a reply, the next poll or selection cycles the
field so a card left in READY or ACTIVE can answer again.

After a successful `40`, a field loss clears the selected card and authentication.
The next poll, Type A selection or FeliCa Polling request can reopen the field.
The reader never replays a data command. After `41`, a disconnect or a change
of reader ownership, send `40` again before polling.

**MIFARE Classic** requires the selected four-byte UID and an explicitly
loaded key. A seven-byte UID is reported by poll only. Loading keys before
radio-on is allowed. Slots survive radio-off but are cleared when the CDC
session closes or another RF operation takes over. A read or write requires
successful authentication to the corresponding sector. Failed RF exchanges
invalidate authentication. Sector trailers cannot be read or written through
this interface, and writes to block zero are refused.

**FeliCaThru** passes the inner packet to the card. The eight-byte outer
IDm is host metadata. The inner LEN must equal the remaining byte count,
including LEN. Polling (`00`) uses the packet's time-slot number. Other
supported commands are Request Service (`02`), Request Response (`04`),
Read and Write Without Encryption (`06`, `08`), Search Service Code (`0A`)
and Request System Code (`0C`). A reply with a length outside 2–120 bytes
or a mismatched LEN is reported as a card error. The host must inspect
the FeliCa answer for card-level errors such as a refused write.

## Compatibility and verification

The reference files are `firmware/src/aime_proto.{c,h}`,
`firmware/src/aime_cmd.{c,h}` and `firmware/src/nfc_poller.c` in the
FeLeeCa Rev A (`feleeca-development`) and Rev B (`feleeca-fw-rev-b`)
trees. The startup acknowledgements follow the commands used by their
`bench/cab_sim.py`. Compared with the permissive FeLeeCa dispatcher,
RF2040 refuses unrecognized commands, restricts FeliCaThru to the listed
operations and enforces the key and block restrictions above. Type A
selection checks the single card activated by the RF2040 backend. It
does not search multiple cards for a matching UID.

The implementation is in [aime_cmd.c](../src/host/aime_cmd.c) and
[aime_cmd.h](../src/host/aime_cmd.h). Run the [host test](../tests/host/test_aime_cmd.c)
with `ONLY=test_aime_cmd.c sh tests/host/run.sh` from the firmware directory.
It checks the example frames, escaping, bounds, timeout, status mapping and
reader exchanges against a simulated backend at both clock ratios. Physical
card interoperability requires a separate hardware test.
