# PN532 目标模式

用 `TgInitAsTarget` 让 RF2040 在外部读卡器的场里模拟一张卡。NFC-A 的防冲突和选卡、FeliCa 的 Polling 都由固件处理。选卡后，上位机收发原始命令，也可以用 ISO-DEP 收发 APDU。

如果已经有卡片镜像，可以直接用串口的 [`tag start`](../README.md#读卡和卡模拟)。这种方式由固件读文件并应答，启动后可以关闭串口。

## 用 ISO-DEP 收发一条 APDU

准备一台能发 APDU 的 NFC-A 读卡器。主机通过 USB 串口（打开 DTR）或 UART（默认 921600）连接 RF2040。激活后，读卡器约 300 ms 没有发帧，固件就会结束本次会话。建议用程序连续收发。

以下是完整的 PN532 串口帧，按十六进制收发，不加换行。TX 表示主机发送，RX 表示主机收到。每次 TX 后，RF2040 都会先回 ACK（`00 00 FF 00 FF 00`）。下文省略了 ACK。

1. 用 `SetParameters` 打开 ISO-DEP PICC 模式。

   ```text
   TX  00 00 FF 03 FD D4 12 34 E6 00
   RX  00 00 FF 02 FE D5 13 18 00
   ```

2. 发送 `TgInitAsTarget`。这帧指定 Mode 为 `05`，ATQA 为 `04 00`，UID 为 `08 01 02 03`，SAK 为 `20`。

   ```text
   TX  00 00 FF 27 D9 D4 8C 05 04 00 01 02 03 20 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 71 00
   ```

   收到 ACK 后，RF2040 等待读卡器选卡。假设读卡器发来 RATS `E0 50`，固件在射频侧回 ATS `04 65 90 02`，主机收到下面这帧。`D5 8D` 后的 `08` 表示已进入 ISO-DEP，后面是读卡器发来的 RATS。

   ```text
   RX  00 00 FF 05 FB D5 8D 08 E0 50 66 00
   ```

3. 主机用 `TgGetData` 等待 APDU。让读卡器发送 `00 A4 04 00 05 F0 12 34 56 78`，主机收到后用 `TgSetData` 回 `90 00`。

   ```text
   TX  00 00 FF 02 FE D4 86 A6 00
   RX  00 00 FF 0D F3 D5 87 00 00 A4 04 00 05 F0 12 34 56 78 F3 00
   TX  00 00 FF 04 FC D4 8E 90 00 0E 00
   RX  00 00 FF 03 FD D5 8F 00 9C 00
   ```

   `90 00` 是本例的应用应答。换一条 APDU 时，由主机程序决定回复内容。继续收发只需重复第 3 步。

   如果用原始帧测试读卡器，收到等待时间扩展请求 `F2 02` 时要回 `F2 02`。使用 ISO-DEP 协议栈的读卡器通常会自动处理这一步。

<a id="felica"></a>
## FeliCa 查询系统码

下面用 FeliCa 212 kbit/s 演示一次 Request System Code。先发 `TgInitAsTarget`，把 `Mode` 设为 `01`，NFC-A 的 6 字节参数全填零。`FeliCaParams` 依次填入 IDm、PMm 和系统码。

| 字段 | 示例值 |
|---|---|
| IDm（NFCID2t） | `01 02 03 04 05 06 07 08` |
| PMm（PAD） | `00 01 02 03 04 05 06 07` |
| System Code | `12 FC` |

```text
TX  00 00 FF 27 D9 D4 8C 01 00 00 00 00 00 00 01 02 03 04 05 06 07 08 00 01 02 03 04 05 06 07 12 FC 00 00 00 00 00 00 00 00 00 00 00 00 51 00
```

读卡器发来 `06 00 FF FF 01 00`（Polling）时，RF2040 自动回复 IDm、PMm 和系统码。此时上位机只收到 ACK。`TgInitAsTarget` 继续等待读卡器的第一条业务命令。

读卡器接着发送 `0A 0C 01 02 03 04 05 06 07 08`（Request System Code）。上位机收到下面的第一帧，随后用 `TgResponseToInitiator` 回一个系统码 `12 FC`。

```text
RX  00 00 FF 0D F3 D5 8D 12 0A 0C 01 02 03 04 05 06 07 08 52 00
TX  00 00 FF 0F F1 D4 90 0D 0D 01 02 03 04 05 06 07 08 01 12 FC 4F 00
RX  00 00 FF 03 FD D5 91 00 9A 00
```

`D5 8D` 后的 `12` 表示 FeliCa 212 kbit/s。收发时保留 FeliCa 帧的长度字节，CRC 由固件处理。因此 `D4 90` 后面有两个 `0D`，第一个是长度 13，第二个是应答码。

外部读卡器用 424 kbit/s 时，初始化参数相同，激活模式变成 `22`，`TgGetTargetStatus` 返回 `D5 8B 01 22`。

之后用 `TgGetInitiatorCommand` 等下一条命令，再用 `TgResponseToInitiator` 回复。外部读卡器有应答时限，建议用程序处理。需要模拟整张 Lite-S 卡时，也可以直接[加载镜像](felica-lite-s-msc.md)。

## 命令表

下表只列命令体。[I²C 数据端口](m3-design.md#通过-i²c-收发-pn532-命令)直接收发这些字节。字段定义见 [NXP PN532 用户手册 §7.3.14–21](https://www.nxp.com/docs/en/user-guide/141520.pdf#page=151)。

| 命令体 | 命令 | 用法 |
|---|---|---|
| `D4 8C …` | `TgInitAsTarget` | 设置卡片参数，等待激活。返回 `D5 8D`、激活模式和第一条命令。 |
| `D4 8A` | `TgGetTargetStatus` | 返回状态和速率。上面的 ISO-DEP 示例为 `D5 8B 81 00`，FeliCa 示例为 `D5 8B 01 11`。 |
| `D4 86` | `TgGetData` | 读取 ISO-DEP 或 NFC-DEP 数据。 |
| `D4 8E …` | `TgSetData` | 发送完整应答或最后一段数据。 |
| `D4 94 …` | `TgSetMetaData` | 发送 NFC-DEP 应答的非末段。 |
| `D4 92 …` | `TgSetGeneralBytes` | 手动应答 NFC-DEP 的 ATR_REQ，参数为 General Bytes。 |
| `D4 88` | `TgGetInitiatorCommand` | 读取下一条 NFC-A 或 FeliCa 原始命令。 |
| `D4 90 …` | `TgResponseToInitiator` | 应答当前 NFC-A 或 FeliCa 原始命令。 |

### TgInitAsTarget 参数

```text
D4 8C Mode ATQA[2] NFCID1t[3] SAK FeliCaParams[18] NFCID3t[10] GtLen Gt TkLen Tk
```

方括号内是字节数。NFC-A 的 UID 首字节固定为 `08`，后三字节由 `NFCID1t` 指定。NFC-A 模式也要保留 18 字节的 `FeliCaParams`。ISO-DEP 示例在 SAK 后填了 30 个 `00`，最后两个分别是 NFC-DEP 的通用字节长度 `GtLen` 和 ISO-DEP 的历史字节长度 `TkLen`。

| 用途 | Mode | SAK | 激活后如何收发 |
|---|---|---|---|
| NFC-A 原始帧 | `01` | `00` | `TgInitAsTarget` 已经返回第一条命令。先用 `TgResponseToInitiator` 回复，再用 `TgGetInitiatorCommand` 等下一条。 |
| FeliCa 原始帧 | `01` | `00` | 固件应答 Polling，下一条命令由 `TgInitAsTarget` 返回。 |
| ISO-DEP | `05` | `20` | 先发 `D4 12 34` 启用 PICC。读卡器发 RATS 后用 `TgGetData` 和 `TgSetData` 收发 APDU。 |
| NFC-DEP | `03` | `40` | 默认自动回复 ATR_REQ。要手动回复，初始化前发 `D4 12 00`，收到 ATR_REQ 后发 `TgSetGeneralBytes`。 |

同时填入非零的 NFC-A 和 FeliCa 参数时，固件每隔约 8 ms 切换一次监听协议。收到 FeliCa Polling 后，会留 32 ms 等下一条命令。读卡器只发 Polling 时，即使连续轮询，最多约 64 ms 也会恢复监听 NFC-A。激活后一直用选中的协议。

只模拟一种卡时，另一组参数填零。设置 Mode 寄存器（`6301`）的 ModeDetOff 位后，由 TxMode 和 RxMode 的低两位指定 NFC-A（`00`）或 FeliCa（`10`）。

启用 FeliCa 时，1.0.0 默认通过 GP26 采样，按包络峰值的 94% 设置接收阈值。切换监听协议时沿用当前阈值，选卡期间保持不变。编译时关闭 `RF2040_TAG_RSSI` 后，固件在监听间隙用比较器分步测量峰值。

NFC-DEP 可用 NFC-A 106 或 FeliCa 212/424 kbit/s 激活，返回模式分别是 `04`、`16`、`26`。ATR_RES 最多容纳 47 字节的 `Gt`。ISO-DEP 的 `Tk` 最多填 48 字节，读卡器指定的帧长较小时，固件会截短 ATS 中的历史字节。

NFC-A 原始帧默认每帧 1–64 字节，不含 CRC_A。TxMode、RxMode 的 bit 7 分别控制自动添加、检查 CRC。回复 4 位 ACK 时，先用 `D4 08 63 3D 04` 设置 TxLastBits，再发 `D4 90 0A`，之后用 `D4 08 63 3D 00` 恢复整字节。

ISO-DEP 和 NFC-DEP 由固件处理射频分帧和等待时间扩展，串口每条数据命令最多传 262 字节。NFC-DEP 下，`TgGetData` 返回的状态字节置位 `0x40` 时，继续发 `TgGetData` 读取下一段。

## 会话和超时

初始化、收发和结束会话都用同一接口。USB 上的 `TgGetData` 不能读取 UART 启动的会话。换接口后需重新发 `TgInitAsTarget`。

- 读卡器激活卡片前，`TgInitAsTarget` 会一直等。串口主机可发 ACK 帧中止等待。
- **激活后**，等待 WTX、RTOX 回复或分帧确认的时限为 155 ms。NFC-A 的帧间静默超时约为 300 ms。FeliCa 在读卡器维持载波时可以继续等待，检测到掉场超过 5 ms 后结束会话。
- **主动结束**时，等当前命令返回，再从原接口发送 `RFConfiguration`（命令体 `D4 32 01 00`）。USB 串口拉低 DTR 也会关闭该端口的目标会话，再次打开即可回到文本控制台。

I²C 单次最多传 256 字节命令体。`TgGetData` 最多交付 253 字节 APDU，超限时返回 `D5 87 0E` 并结束会话。

上面的 APDU 示例对应 [主机仿真里的 `example()`](../tests/host/test_pn532_target.c)。跨接口切换和中止测试见 [fwtest_app_e2e.c](../tests/host/fwtest_app_e2e.c)。

[协议实现](../src/host/pn532_target.c) · [射频接口](../src/app/rf_pn532_target.c)
