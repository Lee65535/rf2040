# App 固件的运行方式

本文介绍 App 固件的双核调度、射频接口和存储布局。串口读卡见[命令表](reader-console.md)，硬件调试见[底板和引脚](board-design.md)及[上板检查](m3-bench.md)。

## 1. 硬件资源

### 1.3 PIO

| 指令存储器 | 常驻程序 | 占用 |
|---|---|---|
| PIO0 | 读卡周期计数 8、包络计数 17、Zero 状态灯 4 | Zero 29/32，Pico 25/32 |
| PIO1 | 暂停检测 15、Manchester 发射 10、面板灯 4、FeliCa 和芯片序列发射各 1 | 31/32 |

Zero 的 GP16 由 PIO0 SM3 驱动，Pico 上该状态机空闲。面板灯在 PIO1 SM3，1.0.0 默认在读卡期间推迟面板更新。编译时用 [check_pio_budget.py](../tools/check_pio_budget.py) 核对 ELF 中加载的程序。

### 1.4 DMA 和 1.5 SRAM

读卡用 PIO 采集，DMA 将数据写入内存。各协议的临时收发缓冲区共用一个 [union](../src/app/rf_arena.h)。只有核 0 使用这块内存。监听会话或 Flash 写回占用时，读卡请求不能覆盖它。采集溢出时这次结果不完整，不能当成无卡。

这块内存共 70,944 字节，大小由监听缓冲区决定。读 ISO 14443-B 时，前 32 KiB 放发射序列，后 32 KiB 放最多 8192 个采样值。DMA 停止后，固件从头开始逐个读取采样值，把每个 4 字节采样值转换成 8 字节事件，写回这 64 KiB。即使采满，写指针也只会在最后一个采样值读完时追上读指针。

模拟 ISO 14443-B、FeliCa 或 ISO 15693 卡时，发射波形临时使用这块内存的前 5228 字节。每次发送完成后即可复用。监听期间用到的 NFC-A 模拟有独立的发射缓冲区。

### 1.6 Flash 布局

按 [rf_flash_log.h](../src/store/rf_flash_log.h) 中的字节偏移列出，最小容量 2 MiB。

| 偏移 | 用途 |
|---|---|
| `0x000000` 到 `0x1BFFFF` | 固件 |
| `0x1C0000` | 16 个卡槽，每槽 4 KiB |
| `0x1D0000`、`0x1D1000` | 设置 A、B 两份 |
| `0x1D2000`、`0x1D3000` | FAT 写入暂存和日志 |
| `0x1D4000`、`0x1D5000` | 卡槽提交日志和轮换备用区 |
| `0x1E0000` 到 `0x1FFFFF` | FAT12，256 个 512 字节扇区 |

### 1.7 引脚

见[引脚表](board-design.md)。GP2、GP7 用来识别主控模块。1.0.0 固件还会检查这两脚是否可靠接地。

## 2. 时序

r10 和 r25 分别用每个载波周期 10 和 25 个系统时钟，载波均为 13.56 MHz。单位换算在 [rf_ratio.h](../src/engine/rf_ratio.h)。USB 的 `clock` 返回启动自检结果。这个检查不能测得天线上的实际波形。

## 3. 双核调度

- **核 0** 在 [rf_dispatch.c](../src/app/rf_dispatch.c) 处理射频与存储请求。读卡、模拟卡、监听共用前端。模拟卡通过分段运行让出处理时间。
- **核 1** 在 [rf_core1.c](../src/app/rf_core1.c) 处理 USB、UART、I²C、面板灯和命令回复。[邮箱](../src/app/rf_mailbox.h)区分普通请求和 Flash 操作，[状态区](../src/app/rf_status.h)记录 BUSY、状态和接收长度。
- [读卡逻辑](../src/app/rf_reader.c)随硬件变化。1.0.0 通过 GP3 切换偏置。

### 射频会话

同一时刻只有一个会话使用射频前端。`info` 显示工作模式，`status` 的 `lock` 表示固件选中了 UART 还是 I²C。USB 串口独立于这把锁。

| 观察到的状态 | 含义 |
|---|---|
| `mode=reader`，`reader=usb` | USB 文本控制台已执行 `reader open`。此时可以用 `reader poll`。 |
| `mode=reader`，`reader=none` | 其他读卡操作正在进行，或读卡器仍在发场。即使命令来自 USB 上的 PN532 程序，`reader` 也显示 `none`。 |
| `mode=emulate` | 当前为卡模拟。用 `tag status` 查看文件模拟，用原接口的 `TgGetTargetStatus` 查询 PN532 目标状态。 |
| `lock=uart` 或 `lock=i2c` | 主机接口已锁定。即使主机停止发命令，普通的 `reader open` 仍会返回 `err busy owner=…`。 |

要临时从 USB 读卡，先让外部主机停止收发，再发 `reader open force`。它只接管射频，接口锁保持到固件重新初始化。假如 UART 主机随后发起寻卡，USB 控制台再发 `reader poll a` 会收到 `err reader-closed`。这时关闭 USB 串口不会切断 UART 的射频场。详见[控制台会话](reader-console.md#sessions)和[目标模式](pn532-target.md#会话和超时)。

## 4. 存储

### 4.1 Flash 写入

核 0 执行擦写。擦写期间无法从外部 Flash 取指，默认由核 1 在 [SRAM 循环](../src/store/rf_flash_park.c)中继续响应 I²C。编译选项 `RF2040_APP_FLASH_PARK=0` 切回 SDK 的双核锁定流程。

### 4.2 设置和卡槽

[设置](../src/store/rf_settings.h)有版本、序号和校验。卡槽操作由 [rf_tagstore](../src/store/rf_tagstore.h) 管理。原始 Flash 卡槽和 USB 磁盘里的卡文件分别存储，不能按同一个编号互相替代。

## 5. I²C

I²C1 的 7 位地址为 `0x48`。寄存器地址高字节在前，16 位数据低字节在前。例如设置 Mode 为 `0x0100`，发送 `00 04 00 01`。仅读寄存器时先写两个地址字节，再发读请求。触发操作取决于写事务的起始地址。详见 [i2c_slave.h](../src/host/i2c_slave.h)、[regmap.h](../src/host/regmap.h) 和 [regmap.c](../src/host/regmap.c)。

| 地址 | 功能 |
|---|---|
| `0004`、`0006`、`0008` | Mode、TagAddr、RFConfig |
| `0010`、`0012`、`0014` | NFCStatus、RxLen、Shortcut |
| `0020`、`0029` | RFOn、EpWrite |
| `0100` | 数据端口，读 RX，写 TX，单次最多 256 字节 |
| `1000–1FFF` | 4 KiB 卡片缓冲区 |
| `2000–201F`、`2020` | 设置暂存区和保存、重载、恢复默认操作 |
| `2040`、`2080` | 16 字节固件版本和日志流 |

### 通过 I²C 收发 PN532 命令

I²C 数据端口只传命令体，省去串口帧头、长度和校验。以 `GetFirmwareVersion` 为例，下面每次写入的前两个字节是寄存器地址。

1. 写入 `00 14 20 00`，选择 PN532 通道。连续收发时只需设置一次。
2. 写入 `00 10 00 00` 清除上次状态，再写入 `01 00 D4 02` 发送命令。
3. 轮询 `0x0010`（NFCStatus）。`0x8000` 表示忙，`0x0080` 表示 PN532 命令已完成。
4. 从 `0x0012`（RxLen）读到长度 6，再从 `0x0100` 读出 `D5 03 32 01 06 07`。

每次最多传 256 字节，包含 `D4` 或 `D5` 和命令码。用 [`TgInitAsTarget`](pn532-target.md) 等待激活时，BUSY 会一直置位，直到外部读卡器激活卡片或主机中止等待。`TgGetData` 最多返回 253 字节的应用数据。超限时返回 `D5 87 0E` 并结束会话。

## 6. UART 和 USB

UART 默认 921600，可通过设置选 115200。UART 和 CDC 分别处理 [PN532 帧](../src/host/pn532_frame.h)。读卡示例见 [PN532 读卡](pn532-reader.md)，模拟卡片时的收发流程见 [PN532 目标模式](pn532-target.md)。寄存器隧道使用独立游标，范围为 `0x0000–0x2FFF`。SPI 只预留引脚，选为主机接口时固件回退到 UART。

### 6.4 USB CDC (`usb_cdc.c`)

CDC 常驻，和 UART 使用相同的 PN532 帧格式。它有独立的 `pn532_sess_t`，不受 `rf_transport_t` 控制。

USB CDC 收到 1200 波特率设置后，主机显式将 DTR 从高拉低会请求进入 BOOTSEL。拉低前改用其他波特率会取消触发。只改 RTS、挂起或拔线都不会触发。核 1 在退出 `tud_task` 后处理一次请求，沿用 `boot` 的存储检查和缓存写回，不向已关闭的串口发回复。检查或写回失败时继续运行，不自动重试。

#### 文本命令

打开串口，置位 DTR，关掉终端的本地回显。板子不会主动发欢迎信息。每次发一行可打印的 ASCII 字符，等回复后再发下一行。命令用小写，单词之间只能用空格分隔。

- 板子逐字回显。BS 和 DEL 都会删掉最后一个字符，回显十六进制的 `08 20 08`，空行时无回显。每行最多 159 个可打印字节，输多了可以退格。
- Tab（`09`）补全当前单词。只有一个匹配项且行内还有空位时，末尾会补一个空格。有多个匹配项时，先补齐公共前缀。如果无法继续补全，就列出候选项并重画当前行。按回车才会执行命令。
- ↑、↓ 浏览最近 5 条命令，支持 CSI 和应用光标键序列。按 ↓ 越过最新记录恢复草稿。包括 `reader mblk` 密钥在内的完整输入保存在 RAM 中，DTR 变化或断开连接时清空。
- CR、LF 和 CRLF 都只回显一次 CRLF，空行没有其他回复。例如发送 `ping\n`，收到 `ping\r\nok pong\r\n`。脚本可以跳过与所发命令完全相同的首行。
- PN532 唤醒序列中的两个 `55` 字节看起来像两个大写的 `U`。固件会等下一个按键或二进制帧前导码，最多推迟 100 ms 再回显。二进制帧不回显。DTR 变化时会清掉待处理的字符。

#### 与 FeLeeCa 通用的命令

回复可以有零到多行数据，最后一行是状态。成功时返回 `ok`，后面可以带字段。失败时返回 `err <reason>`。

| 命令 | 回复和作用 |
| --- | --- |
| `ping` | `ok pong` |
| `info` | 1.0.0 r10 固件空闲时的示例为 `ok fw=rf2040-m3-r10 version=1.0.0 mode=idle keys=none hw=rf2040 carrier=1.0.0 aime=off reader=none console=partial`。只有启用 `RF2040_READER_CMD`（默认开启）才有 `reader=`，`carrier=` 取编译时的 `RF2040_CARRIER`。 |
| `help` | 列出支持的命令，最后单独一行返回 `ok`。 |
| `reset` | 写回存储缓存，回复 `ok reset` 后重启。 |
| `boot` | 写回存储缓存，回复 `ok boot` 后进入 USB BOOTSEL 模式。 |

`version` 在当前提交带有三段式 Git 标签（如 `1.0.0`）且已跟踪文件无改动时显示标签。开发版显示提交日期和短哈希（如 `20261214-a1b2c3d`），已跟踪文件有未提交改动时再加 `-dirty`。无法获取 Git 信息时显示 `unknown`。

解析 `info` 时按字段名取值。固件名的后缀为 `r10` 或 `r25`。工作模式有 `idle`、`reader`、`emulate`、`sniff` 和 `flash`。`aime` 表示编译时是否启用了 Aime 二进制协议（`on` 或 `off`），`keys` 表示内置的 FeLeeCa 密钥格式。RF2040 只兼容上表这几条 FeLeeCa 命令，因此省略了 `proto=1`。

`ping`、`info` 和 `help` 会忽略多余的参数。`boot` 和 `reset` 不接受参数，执行前请先在操作系统中弹出磁盘。如果缓存写回失败，板子会返回 `err save` 并继续运行。命令不带斜杠时，无法识别的命令或错误的参数个数会得到 `err unsupported`，行过长会得到 `err len`。

#### 读卡命令

App 固件默认开启 CMake 选项 `RF2040_READER_CMD`。发 `reader open` 打开读卡器，再用 `reader poll` 自动寻卡，或用 `reader poll a|f|b|v` 指定协议。连续寻卡用 `reader watch [a|f|b|v]`。

| 协议 | `reader` 子命令 |
| --- | --- |
| FeliCa | `fpoll`、`fblk`、`fread`、`fsys` |
| NFC-A | `uinfo`、`upage`、`udump`、`mblk` |
| ISO 15693 | `vinv`、`vinfo`、`vblk`、`vdump` |

调整接收参数时，带 DAC 的板子用 `reader dac`，1.0.0 用 `reader bias`。完整命令列表见 `help reader`，用法见[读卡控制台](reader-console.md)。

按 Ctrl-C 或发 `reader stop` 可中断当前操作。连续寻卡结束时返回 `ok stopped`，其他分步读取中断时返回 `err cancelled`。如果用的是 `reader stop`，这条命令还会单独返回 `ok`。用 `reader close` 释放会话。DTR 变化、切换二进制协议和开机卡模拟对会话的影响见[射频会话归属](reader-console.md#sessions)。

RF2040 的读卡和卡模拟各自独立，切换射频场后不会自动恢复先前模拟的卡。FeLeeCa 的卡库、电池和板级诊断命令不适用。FeLeeCa 网页只列出 USB 标识为 `1209:0001` 的串口设备，因此看不到标识为 `2E8A:000A` 的 RF2040。

#### RF2040 扩展命令

直接输入命令即可。为兼容旧脚本，命令前也可以加一个 `/`。回复不带前导斜杠，例如 `board` 和 `/board` 的回复都以 `board carrier=` 开头。带斜杠时，顶层命令解析出错或输入行过长会返回 `err`。`reader` 子命令的错误回复始终以 `err` 开头。

`help stats` 列出统计分组，`help usb` 介绍存储、日志和 LED 命令，`help tag` 列出当前固件支持的卡片镜像格式。

| 命令 | 回复和作用 |
| --- | --- |
| `ver` | `ver rf2040 m3 2E8A:000A default`，兼容模式下末尾为 `compat`。 |
| `board` | 显示编译时选择的载板、模块及其识别方式、GP2 和 GP7 的低电平采样次数、标称时钟、接收器和 LED 配置。 |
| `clock` | 显示启动时的时钟倍率、SDK 的 `sys_hz` 和 `peri_hz`、每个节拍的载波周期数、节拍数，以及以微秒计的实测值、预期值和允许偏差。核 0 在启动核 1 前保存节拍器自检结果，查询时不会重新配置硬件。 |
| `status` | 显示当前模式、主机接口锁、射频功能编号（`pers`）、NFC 状态（含 BUSY）、回复长度、监听数据字节数和开机时长（毫秒）。 |
| `set` | `set` 后跟启动时的设置快照，没有快照时返回 `set none`。 |
| `log [on\|off\|status]` | 不带参数时切换诊断日志回显。用 `on` 或 `off` 明确指定开关状态，`status` 查询状态。返回 `log on` 或 `log off`。I²C 占用日志时返回 `log off i2c`。 |
| `stats [group]` | 指定一组或省略参数查看全部。核 1 的统计值可直接读取，无需请求核 0。每组一行 `stats <group> <key>=<value> ...`，最后返回 `stats end`。缺少核 0 快照时输出 `stats c0 none`。邮箱已满时只返回 `stats busy`。 |
| `sniff` | 与 I²C 数据端口共用环形缓冲区，每次最多取 256 字节。重复读取，直到收到 `sniff none`。监听已停止时返回 `sniff off`，邮箱已满时返回 `sniff busy`。见[记录格式](sniff-r10.md#build-and-run)。 |
| `tag [status]` | 读取寄存器中的 Mode 和从 0 开始的 TagAddr、卡模拟激活状态及 BUSY。PN532 目标模式在这里显示 `active=0 busy=1`，请在原接口上用 `TgGetTargetStatus` 查询。通过寄存器启动模拟后，等 BUSY 清零再看 `session_mode` 和 `session_record`，两者表示当前会话实际使用的模式和记录。 |
| `tag start <type> <record>` | 从下表对应的文件中选择记录，编号用十进制（0–65535）。要求板子空闲、Mode 和 TagAddr 均为默认值、存储就绪且主机接口未锁定。开启 MSC 时，先在操作系统中弹出磁盘。 |
| `tag stop` | 停止用镜像文件模拟卡片，将 Mode 和 TagAddr 恢复为默认值。丢弃未保存的改动，不写入 Flash。 |
| `rgb breathe`、`rgb cycle`、`rgb chase`、`rgb wave`、`rgb rainbow` | [面板灯效](../README.md#面板灯效)。呼吸、跑马灯和波浪可指定颜色，回复 `rgb` 加模式和参数。 |
| `rgb reader [on\|off]` | 查询或切换读卡灯效，默认开启。白色等待，蓝色读到卡，红色出错。 |
| `rgb speed [n]` | 查询或设置动画速度（0–255%，默认 100%），回复 `rgb speed=<n>`。0 暂停，非零从当前位置继续。未保存时重启恢复上次保存的速度，默认 100%。 |
| `rgb save` | 把当前面板颜色、灯效、亮度、速度合并到最新的双副本设置记录，重启后直接恢复。成功返回 `rgb saved`，保存仍在进行时返回 `rgb pending`，已有操作时返回 `err busy`，写入失败时返回 `err save`。 |
| `rgb level [n]` | 读取或设置亮度（0–255），自检期间也可调整。重启后恢复已保存的开机亮度。 |
| `rgb` | 测试面板灯。`rgb <r> <g> <b>` 设置整块面板的颜色，分量范围为 `0` 到 `255` 或 `0x00` 到 `0xFF`，支持六位颜色 `#RRGGBB`、`0xRRGGBB`、`RRGGBB`，也可以直接指定 `red`、`green`、`blue` 或 `white`。设色会停止正在进行的自检，回复 `rgb r=<r> g=<g> b=<b>`。`rgb off` 熄灯并回复 `rgb off`。`rgb test` 运行开机自检，先显示各功能对应的颜色，再逐颗点亮，回复 `rgb test`。见 [rf_leds.h](../src/hal/rf_leds.h)。 |
| `rgb budget`、`rgb hold`、`rgb stress` | 仅 1.0.0 可用。参数范围见 `help usb`，操作顺序见[接收器测试](reader-console.md#receiver-and-rgb-tests)。 |
| `format` | 擦除并重建 FAT 卷，见 §7.1。先弹出磁盘，至少等 1 秒再执行。返回 `format ok`、`format refused`、`format failed` 或 `format pending`。收到 pending 后仍可能执行擦除。 |
| `format status` | 查询开机以来控制台最近一次受理的格式化请求，不修改磁盘。返回 `format none`、`format pending`、`format ok` 或 `format failed`。被拒绝的请求不会覆盖上次结果。 |
| `msc`、`msc on\|off\|toggle` | 查询当前状态，或保存更改并重新连接 USB。回复以 `on`、`off`、`failed` 或 `pending` 结尾。延迟的保存操作仍可能成功并触发重连，重试前先查状态。 |
| `msc status`、`msc sync` | 前者查询 MSC 是否开启、存储是否就绪、磁盘是否已弹出、缓存是否有未写回的数据，以及是否有操作正在进行。后者写回设备端缓存，返回 `msc synced` 或 `msc failed`。保存设置或格式化尚未完成时，状态显示 pending，同步返回 `msc pending`。要写回主机端缓存，请在操作系统中弹出磁盘。 |
| `reboot`、`bootsel` | 分别执行与 `reset`、`boot` 相同的操作，回复 `reboot` 和 `bootsel`。缓存写回失败时返回 `err`，板子继续运行。 |

<a id="card-images"></a>

#### 卡片镜像

记录从 0 开始编号。每条记录在文件中的起始偏移量等于记录编号乘以每条记录的字节数。`help tag` 按编译配置列出支持的类型，启用 ISO 15693 卡模拟时会列出 `iso15693`。这条命令不会读盘，也不会检查文件是否存在。

| 类型 | Mode | 每条记录的字节数 | 文件 |
| --- | --- | ---: | --- |
| `ntag` | `0x0403` | 1024 | `ISO14A/NTAG21X.BIN` |
| `felica` | `0x0430` | 402 | `FeliCa Lite-S/FELICA.BIN` |
| `iso15693` | `0x040F` | 512 | `ISO15/ISO15.BIN` |
| `iso14b` | `0x0420` | 8 | `ISO14B/CHINA_ID.BIN` |
| `mf1-4b1k` | `0x0404` | 1024 | `ISO14A/MF1_4B1K.BIN` |
| `mf1-7b1k` | `0x0405` | 1024 | `ISO14A/MF1_7B1K.BIN` |
| `mf1-4b4k` | `0x0406` | 4096 | `ISO14A/MF1_4B4K.BIN` |
| `mf1-7b4k` | `0x0407` | 4096 | `ISO14A/MF1_7B4K.BIN` |

选择卡片时，固件把 Mode 和 TagAddr 一起提交，和主机命令共用寄存器队列及存储同步机制。主机后续的写入可以取代尚未执行的启动请求，但不能让这次请求改用另一条记录。即使主机已写好下一个地址，停止请求仍会按顺序执行。

- 收到 `tag busy` 或 `tag eject` 表示本次更改被拒绝。
- 控制台等待启动或停止完成时，USB 仍正常工作。启动成功时会返回类似 `tag started type=felica record=1` 的回复，停止成功时返回 `tag stopped`，失败时返回 `tag failed`。加载失败后用 `tag stop` 清除选择。
- 等待 2.5 秒后仍未完成，控制台返回 `tag pending`。等 BUSY 清零后再用 `tag status` 确认。撤销 DTR 会丢弃待发的回复，已提交的操作仍然有效。

#### 格式化和 USB 重连

格式化请求已提交但等待超时时，请保持供电，用 `format status` 查询结果。保存设置或格式化期间，控制台不能重启板子、进入引导程序、再次格式化或选择卡片镜像。

如果主机在格式化期间重新加载磁盘，TEST UNIT READY 和 READ(10) 会返回 NOT READY（02/04/04）。写请求要等格式化操作返回结果后才能填充缓存块。格式化成功后，设备会报告一次 UNIT ATTENTION。格式化失败时，卷上的数据可能已被部分改写。

如果 USB 挂起时 DTR 仍置位，固件会保留当前协议、已收到的输入和待发的回复，恢复后才会执行下一步读卡操作。USB 总线复位仍会关闭会话。

切换 USB 存储时，固件会等 TinyUSB 发送 FIFO 排空，且最后一次 CDC IN 传输完成。等待时间最短 50 ms、最长 500 ms，随后断开 USB 50 ms。进入引导程序或重启前，固件最多等 20 ms 发完回复。

#### 二进制会话

诊断日志回显仍以 `# ` 开头。用脚本收发时建议关闭日志回显。固件按第一个有效帧选择二进制协议（PN532 或编译时启用的 [Aime](aime-cmd.md)），同时关闭日志回显。协议选定后一直保持到 DTR 变化。两种协议的帧格式均保持不变。

同步到二进制帧时，固件会丢弃尚未输入完的命令行。如果 PN532 帧头校验失败，或 Aime 帧长度小于 5，请让串口空闲 200 ms 再重试文本命令。

PN532 传输中断后，解析器可能还在等剩余的帧数据。关闭再打开串口可重置 CDC 会话，回到文本模式。这样会丢弃所有待发回复。如果 `sniff` 已从环形缓冲区取走记录，这些记录也会随回复一起丢失。

## 7. USB 存储

### 7.1 枚举和写回

USB 设备标识为 `2E8A:000A`。CDC 常驻，MSC 可开关。接口名称为 `rf2040 CDC` 和 `rf2040 MSC`。实际描述符见 [usb_desc.c](../src/host/usb_desc.c)。

先在操作系统中安全弹出磁盘。设备端的 `msc sync` 只能清设备端缓存。格式化会清空磁盘，`format pending` 仍可能完成，等待 `format status` 确认后再断电。

### 7.2 FAT12 和 7.3 文件记录

[rf_store.h](../src/store/rf_store.h) 描述启动检查和日志重放。元数据有日志保护，写普通数据时断电仍可能损坏文件。文件名及记录长度见上面的类型表和 [rf_filerec.c](../src/store/rf_filerec.c)，另有 [FeliCa Lite-S 文件说明](felica-lite-s-msc.md)。

## 8. NFC-A 监听

Shortcut `0x0005` 在两个时钟倍率下都可用。控制台 `sniff` 只取回已有记录。先读完再停止，否则剩余记录会丢失。步骤见[被动监听](sniff-r10.md)。

## 11.1 构建

在 `firmware/` 目录运行 `./build.sh 1.0.0` 默认只编译 r25 版 1.0.0 App。需要 r10 时用 `RF2040_RATIOS=10 ./build.sh 1.0.0`，两档的区别见[时钟倍率](clk-ratio-design.md)。不带参数的 `./build.sh` 编译演示固件。可选的 [Aime](aime-cmd.md) 和[街机协议](rf2040.md)需在构建时开启。

## 12.3 验证

[构建脚本](../build.sh)检查 SRAM、启动代码、栈和 PIO 预算。要比较两版固件中对时序敏感的代码，见 [App 对比](app-codegen.md)。主机测试和模拟器不能替代[上板测试](m3-bench.md)。
