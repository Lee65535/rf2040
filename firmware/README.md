# RF2040 固件

日常使用编译 **App**。核 0 负责射频，核 1 处理 USB 串口、U 盘、I²C 和 UART。只运行 `./build.sh` 得到的是单独的读卡演示，没有下面这套 USB 命令。

<a id="build"></a>
## 编译 1.0.0

准备 [Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.3.1（含 TinyUSB 子模块）、Arm GNU 工具链（含 newlib 和 libstdc++）、CMake、Ninja 和 Python 3。这里用过的编译器是 arm-none-eabi-gcc 14.2.1。

从仓库根目录运行，把第一行换成自己的 SDK 路径。

```sh
export PICO_SDK_PATH=/path/to/pico-sdk
cmake -S firmware -B firmware/build-1.0.0-r25 -G Ninja \
  -DPICO_SDK_PATH="$PICO_SDK_PATH" -DRF2040_APP=ON \
  -DRF2040_CARRIER=1.0.0 -DRF2040_BOARD=ZERO
cmake --build firmware/build-1.0.0-r25
```

默认编译 r25，主频 339 MHz。要用 135.6 MHz 的 r10，在第一条 CMake 命令末尾加 `-DRF2040_SYS_PER_FC=10`，两条命令里的目录都改成 `build-1.0.0-r10`。两档都是超频，换模块后要确认能跑稳。射频载波都是 13.56 MHz。

刷入编译目录里的 `rf2040.uf2`。按住 Zero 的 BOOT 键插上 USB，松开按键，把 UF2 复制到 `RPI-RP2`。写完会重启。再刷时也可以在串口输入 `boot` 进入下载模式。

**刷机前先[核对底板丝印](../README.md)。** 1.0.0 要主动驱动 GP3，旧板的 GP3 连着串口接收线。固件能辨认模块，认不出底板。1.0.0 要求 Zero 的 GP2 和 GP7 各采样八次全为低电平，否则会在 USB 启动前停下。焊好模块再试。

<a id="build-an-app-for-c2-or-1.0.0"></a>
### 构建选项

- `RF2040_ARCADE=ON` 启用 [Aime、ICCA 和 Taiko](docs/rf2040.md)。只用 [Aime](docs/aime-cmd.md) 可以单开 `RF2040_AIME_CMD=ON`。这两个选项默认关闭。
- 调试旧板可改为 `RF2040_CARRIER=C2` 和 `RF2040_BOARD=AUTO`。省略底板配置时默认选 C2。[C2 的历史、局限和现状](docs/c2.md)。
- [build.sh](build.sh) 还能做栈深、SRAM、PIO 和 UF2 检查。默认从仓库根目录的 `pico-sdk/` 和 `tool/` 读取 SDK 和运行库。可用 `RF2040_PICO_SDK_PATH`、`RF2040_TOOL_ROOT` 和 `PYBIN` 指定其他路径。进入 `firmware/`，执行 `./build.sh 1.0.0`，得到 `build-1.0.0-r25/rf2040-1.0.0-r25.uf2`。只编 r10 用 `RF2040_RATIOS=10 ./build.sh 1.0.0`，两档都编用 `RF2040_RATIOS="25 10" ./build.sh 1.0.0`。

## USB 串口命令

串口选 115200，打开 DTR，关闭本地回显。每行一条命令，按回车执行。输入 `board` 或旧写法 `/board`，设备都会先回显输入，再返回以 `/board carrier=` 开头的一行。

按 Tab 补全命令和参数。比如 `rea<Tab>po<Tab>a` 会补成 `reader poll a`，`tag start <Tab>` 会列出可用卡型。终端需要把 Tab 键发给串口。

Zero 上的指示灯蓝色表示等待 USB，绿色表示已枚举，挂起时熄灭，启动出错时为红色。它和面板上的四颗灯分开控制。

| 功能 | 命令 |
|---|---|
| 检查连接 | `ping` 应答 `ok pong`。用 `info` 看固件版本、时钟倍率和编译时选的底板 |
| 引脚、时钟和工作状态 | `board`、`clock`、`status` |
| 读卡 | `reader open` → `reader poll a` → `reader close`。可换成 `f`、`b` 或 `v`，详见[命令表](docs/reader-console.md) |
| 接收偏置和读卡统计 | `reader bias` 查看 1.0.0 偏置，`stats reader` 查看命中和漏读计数 |
| 面板灯测试 | `rgb test`、`rgb off`。1.0.0 用 `rgb budget` 查看限流设置，默认 60 mA，读卡开场期间默认暂停刷新 |
| 卡模拟 | `help tag` 列出卡型、文件名和记录大小。用法见 [FeliCa Lite-S 示例](docs/felica-lite-s-msc.md) |
| 切回控制台 | 串口进入二进制协议后，关闭再打开端口，让 DTR 重新拉高 |

自动偏置下，NFC-A、FeliCa 和 ISO 15693 各自记住上次成功的极性，漏读后在下次寻卡时切换。Type B 固定用低电平。排查时固定卡片，在打开的读卡会话里分别试 `reader bias low` 和 `reader bias high`，最后用 `reader bias auto` 恢复。见 [1.0.0 测试记录](docs/1.0.0-rgb-bench.md)。

### 读卡和卡模拟

`reader open` 成功后，`info` 会显示 `mode=reader` 和 `reader=usb`。`reader stop` 停止当前操作，`reader close` 结束会话。

如果收到 `err busy owner=uart` 或 `err busy owner=i2c`，先让外部主机停止收发，再用 `reader open force` 接管射频。`force` 会保留接口锁，外部主机再次寻卡时仍能接管读卡器。详见[会话切换](docs/m3-design.md#射频会话)。

用文件模拟卡前先关闭读卡会话，在电脑上弹出 USB 存储卷，保持供电。记录从 0 开始。关闭串口后模拟仍会继续，用 `tag status` 查看，用 `tag stop` 停止。停止时会丢弃只存在内存里的改动。

## PN532

USB 串口和硬件 UART 默认都能收发 PN532 二进制帧。用 USB 测试时选 115200，打开 DTR。硬件 UART 默认是 921600。

以 `GetFirmwareVersion` 为例，串口工具选十六进制发送，不加回车换行。发送 TX 行的字节后，设备会先回 ACK，再回版本号。

```text
TX   00 00 FF 02 FE D4 02 2A 00
ACK  00 00 FF 00 FF 00
RX   00 00 FF 06 FA D5 03 32 01 06 07 E8 00
```

这是 PN532 兼容接口的固定应答。要看 RF2040 自己的固件版本，关闭再打开 USB 串口，让 DTR 先拉低再拉高，然后发文本命令 `info`。

- [读卡](docs/pn532-reader.md)时，`InListPassiveTarget` 指定一种协议，`InAutoPoll` 按顺序轮询多种协议。支持 NFC-A、NFC-B 和 FeliCa 212/424 kbit/s，每次返回一张卡。
- 用 `InDataExchange` [读写 NTAG 数据页](docs/pn532-reader.md#ntag)，或与 ISO 14443-4 A/B 卡收发 APDU。收发原始帧用 `InCommunicateThru`。
- [模拟卡片](docs/pn532-target.md)时，`TgInitAsTarget` 等待外部读卡器激活 NFC-A 或 FeliCa。上位机可以收发原始命令、ISO-DEP APDU 或 NFC-DEP 数据。
- I²C 通过寄存器转发命令体（例如 `D4 02`），见 [I²C 收发示例](docs/m3-design.md#通过-i²c-收发-pn532-命令)。

[命令实现](src/host/pn532_cmd.c) · [串口帧格式](src/host/pn532_frame.h)

<a id="test-the-four-app-images"></a>
## 测试和源码

[固件文档目录](docs/README.md)按上板、主机接口和协议整理了操作步骤和设计笔记。

- 首次上电看[上板检查](docs/m3-bench.md)。没有实板也可以跑 [USB 串口模拟测试](docs/aime-sniff-verification.md#主机测试)。
- [引脚和模块识别](docs/board-design.md)、[双核调度和存储布局](docs/m3-design.md)、[监听模式](docs/sniff-r10.md)。
- 在 `firmware/` 运行 `sh tests/host/run.sh` 做主机测试。要核对四份镜像，先把 `RF2040_BUILD_ROOT` 导出为绝对路径，再分别运行 `RF2040_RATIOS="25 10" ./build.sh c2` 和 `RF2040_RATIOS="25 10" ./build.sh 1.0.0`。装好[模拟器依赖](tools/m0sim/README.md)，指定 `M0SIM_PYTHON`，再运行 `sh tests/check_apps.sh "$RF2040_BUILD_ROOT" "$TMPDIR/app-checks"`。第二个路径必须是新目录。只校验镜像可在路径前加 `--images-only`。

## 代码来源

固件源码采用 MIT 许可。部分协议实现来自项目作者的 FeLeeCa，包括 Crypto1、MIFARE Classic 和 FeliCa，详见 [M2B 设计记录](docs/m2b-design.md)。PIO 汇编器见 [pioasm_lite](tools/README-pioasm_lite.md)。`uf2conv.py` 和 `uf2families.json` 来自 Microsoft UF2 工具，附[许可声明](tools/LICENSE-uf2.txt)。
