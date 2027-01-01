# SEGA Aime · maimai DX, ONGEKI and CHUNITHM

A native Windows host sends requests to the reader's serial port. The same link addresses the NFC engine and the RGB board. The game controls when to poll and when to read a card. It does not expect an access code as text. This page specifies the compatibility profile used in the [RF2040 arcade build](rf2040.md).

## Choosing the speed and port

| Game family | Common installation | CDC line coding | Reader response set |
|---|---|---|---|
| maimai DX (SDEZ) | COM1 | 115200 8N1 | 837-15396 |
| ONGEKI (SDDT) | COM1 | 115200 8N1 | 837-15396 |
| CHUNITHM NEW and later (SDHD), CVT | COM4 | 38400 8N1 | TN32MSEC003S |
| CHUNITHM NEW and later (SDHD), SP | COM4 | 115200 8N1 | 837-15396 |
| Older CHUNITHM (SDBT) | COM12 | 38400 8N1 | TN32MSEC003S |

These are starting points from the [Arduino-Aime-Reader game matrix](https://github.com/Sucareto/Arduino-Aime-Reader/blob/main/README.md) and [HINATA's native serial setup](https://hinata.neri.moe/en/game-setting/sega/manual/serial/). The host's actual configuration takes precedence. In AMDaemon inspect the active `aime` settings, including `unit.port` and `high_baudrate` where present. Check `config_common.json` and the applicable CHUNITHM `config_cvt.json` or `config_sp.json`. [HINATA describes the overrides and occupied ports](https://hinata.neri.moe/en/game-setting/sega/manual/serial/com_port). A CHUNITHM slider can own COM1. To share one board across games, use one free port in each configurable host or change the Windows port assignment between games.

A reader hook can consume the requests inside the game. When using a physical serial reader, leave the game's reader path available to Windows. For example, [Segatools' Aime configuration](https://github.com/djhackersdev/segatools/blob/master/doc/config/common.md#aime) has an enable switch. There is no replacement DLL in this project.

## Link and packet structure

The original reader speaks serial. [Historical notes on the board and link](https://github.com/djhackersdev/segatools/blob/master/doc/nfc.txt) describe an RS-232 interface. RF2040 implements the byte stream over USB CDC. Its USB bulk endpoint receives the same bytes at either line rate. The firmware uses the requested rate to choose the identification strings. A USB packet can contain part of a frame or several frames.

```text
host     E0 LEN ADDR SEQ CMD        PLEN PAYLOAD SUM
reader   E0 LEN ADDR SEQ CMD STATUS PLEN PAYLOAD SUM
```

1. Each field apart from PAYLOAD is one byte. Numbers below are hex unless indicated otherwise. NFC normally uses address `00`, the LED controller `08`. The response echoes address, sequence and command.
2. LEN counts itself through the final payload byte in the decoded packet. For requests it is 5 + PLEN, for responses 6 + PLEN. SUM is the sum of that same range modulo 256. The sync byte and checksum are excluded.
3. Escape every byte after sync, **including SUM**. Encode `D0` as `D0 CF` and `E0` as `D0 DF`. A bare `E0` restarts framing. RF2040 drops invalid lengths, bad checksums and partial packets idle for 200 ms.
4. The usual transaction has one reply with no separate ACK. Command `81` is an exception. Never wait for its response. RF2040 uses status `00` for success, `01` for RF or selection errors, `02` for unsupported operations and `03` for malformed payloads. These are the firmware's mappings, not a complete catalog of SEGA errors.

## Startup and card exchange

The command set comes from RF2040’s existing Aime module, the [Arduino device definitions](https://github.com/Sucareto/Arduino-Aime-Reader/blob/main/Aime_Reader.h), [its dispatcher](https://github.com/Sucareto/Arduino-Aime-Reader/blob/main/Arduino-Aime-Reader.ino) and the [older NFC notes](https://github.com/djhackersdev/segatools/blob/master/doc/nfc.txt). The table describes the implemented contract. The precise order of the startup commands can vary.

| ADDR / CMD | Host payload | Successful result in arcade mode |
|---|---|---|
| 00 / 62 | Empty | Status `03`, empty payload when already in normal mode, as observed on both boards in the [Arduino implementation](https://github.com/Sucareto/Arduino-Aime-Reader/blob/main/Aime_Reader.h#L290-L298). No firmware update or reboot. |
| 08 / F5 | Empty | LED board normal mode, status `00` and empty payload. |
| 00 / 30 | Empty | High speed `94`. Classic ASCII `TN32MSEC003S F/W Ver1.2`. |
| 00 / 32 | Empty | High speed ASCII `837-15396`. Classic ASCII `TN32MSEC003S H/W Ver3.0`. |
| 08 / F0 | Empty | High speed ASCII `000-00000` then `FF 11 40`. Classic ASCII `15084` then `FF 10 00 12`. |
| 08 / 81 | Red, green, blue | No reply. Set the panel colour. |
| 00 / 40, 41 | 40 may include a mode byte | Field on or off. Radio-off clears selection. |
| 00 / 42 | Empty | `00` for no card. One card is `01 TYPE LENGTH DATA`. See below. |
| 00 / 71 | Outer IDm[8] then a FeliCa command starting with its own length | FeliCa reply from its length byte, no RF CRC. Check card-level status separately. |
| 00 / 43, 44 | Type A UID[4] | Select or halt the card. |
| 00 / 50, 54 | Six bytes | Load a session key into slot A or B. |
| 00 / 51, 55 | UID[4] and block | Authenticate with the selected slot. |
| 00 / 52, 53 | UID[4] and block, plus 16 data bytes for a write | Read one data block or return empty success after a permitted write. The bench probe never issues writes. |

The classic string lengths are 23 decimal bytes, with no terminator. Old notes show different suffixes and an LED revision byte. These choices follow the Arduino compatibility implementation. A host requiring another board revision or firmware updater needs separate validation. The arcade build rejects unsupported update operations. Never use the game to update RP2040 firmware.

Poll first tries FeliCa at 212 kbit/s, system `FFFF`, request code 0, one slot. A hit returns `01 20 10 IDm[8] PMm[8]`. A FeliCa-through request contains **two layers**. The outer IDm identifies the destination to the reader, then the embedded FeliCa packet carries the command, usually including its own IDm. The outer IDm is metadata in RF2040. The inner length includes itself. Supported commands include polling, service and system queries and plain block I/O. Maximum returned packet length is 120 bytes.

On no FeliCa response the reader tries ISO 14443-A. It reports `01 10 04 UID[4]` or `01 10 07 UID[7]`. RF2040 only performs Classic operations on a selected four-byte UID, with host-supplied session keys and the existing block restrictions. Reading a UID alone cannot establish that a legacy card's application data is usable. Aime, e-amusement and Banapass branding alone does not select the RF technology.

## Worked byte stream

These are calculated examples, not a capture. H denotes the host and R the reader. The first exchange uses high speed. The two polls show no card and then a synthetic FeliCa card. The final example uses the classic profile with an escaped sequence number, followed by an LED command with escaped colour bytes.

```text
H E0 05 00 01 30 00 36
R E0 07 00 01 30 00 01 94 CD
H E0 05 00 02 32 00 39
R E0 0F 00 02 32 00 09 38 33 37 2D 31 35 33 39 36 23
H E0 05 08 03 F0 00 00
R E0 12 08 03 F0 00 0C 30 30 30 2D 30 30 30 30 30 FF 11 40 16
H E0 06 00 04 40 01 03 4E
R E0 06 00 04 40 00 00 4A
H E0 05 00 05 42 00 4C
R E0 07 00 05 42 00 01 00 4F
H E0 05 00 06 42 00 4D
R E0 19 00 06 42 00 13 01 20 10 01 02 03 04 05 06 07 08 00 11 22 33 44 55 66 77 A5
H E0 05 00 07 41 00 4D
R E0 06 00 07 41 00 00 4E

H E0 05 00 D0 CF 30 00 05
R E0 1D 00 D0 CF 30 00 17 54 4E 33 32 4D 53 45 43 30 30 33 53 20 46 2F 57 20 56 65 72 31 2E 32 13
H E0 08 08 08 81 03 D0 DF D0 CF 00 4C
```
