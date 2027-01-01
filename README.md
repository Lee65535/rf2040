# RF2040

简体中文 · [English](README.en.md)

**rf2040** 是基于树莓派 RP2040 的 13.56 MHz NFC 读卡器，不依赖现成的 NFC 前端芯片，仅靠 RP2040 本身和外围模拟电路实现读写卡与卡模拟（card emulation）。

![RF2040 1.0.0 的 KiCad 渲染图，白色阻焊、沉金焊盘，装有贴片元件和蓝色 RP2040-Zero](hardware/1.0.0/RF2040-1.0.0.png)

支持 ISO 14443-A/B、ISO 15693 和 FeliCa。可以读写 NTAG 的数据页和 MIFARE Classic 的数据块，也可以和 ISO 14443-B 卡收发原始帧。

USB 串口和 UART 都支持[部分 PN532 命令](firmware/README.md#pn532)。上位机可以用 `InAutoPoll` 寻卡，用 `InDataExchange` 读写 NTAG 或与 ISO-DEP 卡收发 APDU。用 [`TgInitAsTarget`](firmware/docs/pn532-target.md) 模拟 NFC-A 或 FeliCa 卡时，由上位机处理读卡器发来的命令。

NTAG21x、MIFARE Classic、[FeliCa Lite-S](firmware/docs/felica-lite-s-msc.md) 等卡片也可以直接用镜像模拟。镜像保存在板载 Flash 里，通过 USB 以 U 盘的方式读写。

固件支持[监听 NFC-A 通信](firmware/docs/sniff-r10.md)。编译时加 `-DRF2040_ARCADE=ON` 可启用 [Aime、ICCA 和 Taiko 街机读卡器协议](firmware/docs/rf2040.md)。

## 硬件与打样

[原理图（A2 PDF）](hardware/1.0.0/RF2040-1.0.0.pdf) · [嘉立创下单说明](hardware/1.0.0/JLC.md) · [Gerbers](hardware/1.0.0/jlc/RF2040-1.0.0-gerbers.zip) · [BOM](hardware/1.0.0/jlc/BOM.csv) · [贴片坐标](hardware/1.0.0/jlc/position.csv)

PCB 左侧是四匝天线，右侧是收发电路。嘉立创经济型 SMT 下单时跳过 U6，收板后手焊一块**不带排针的 RP2040-Zero**。嘉立创 EDA 工程见[硬件说明](hardware/1.0.0/README.md)，[外壳和焊接夹具](mech/README.md)可以直接下载 3MF 打印。

## 固件烧录与读卡测试

**C4** 是 1.0.0 的硬件迭代代号，丝印为 `C4` 或 `1.0.0` 的板子都用[同一份固件](firmware/README.md#build)。这份固件会把 GP3 设为输出，别刷到用 GP3 接收串口数据的板子上。

默认的 r25 把 RP2040 超到 339 MHz。如果你的 Zero 跑不稳，编译时加 `-DRF2040_SYS_PER_FC=10`，改用 135.6 MHz 的 r10。

按住 Zero 上的 BOOT 键接 USB。电脑上出现 `RPI-RP2` 盘后松开按键，把编译出的 `rf2040.uf2` 复制进去。写完后板子自动重启。

打开 USB 串口，波特率选 115200，启用 DTR，关闭本地回显。输入 `info` 后回车，确认回复中有 `carrier=1.0.0`。按 Tab 可以补全命令。

把一张 NFC-A 标签放在线圈中央，逐行输入以下命令。

```text
reader open
reader poll a
```

看到 `card tech=… uid=…` 就读到了卡号。如果只收到 `ok cards=0`，再发一次 `reader poll a`。默认设置下，读卡器会换个接收极性再试。读完发 `reader close`。

其他卡型用 `reader poll b`（NFC-B）、`reader poll f`（FeliCa）或 `reader poll v`（ISO 15693）。读页、读块的用法见 `help reader` 和[串口命令表](firmware/docs/reader-console.md)。

## 用镜像模拟卡片

NTAG21x 镜像放在板上 U 盘的 `ISO14A/NTAG21X.BIN`，每张卡占 1024 字节。复制完在电脑上弹出 U 盘，保持 USB 供电。

在串口输入 `tag start ntag 0` 模拟文件里的第一张卡，输入 `tag stop` 停止。其他卡型的文件名和记录大小见 `help tag`。

[面板灯对读卡的影响](firmware/docs/1.0.0-rgb-bench.md) · [固件文档目录](firmware/docs/README.md)

## 许可

RF2040 的原创固件和工具用 MIT，电路、PCB、生产文件、机械设计和外壳用 CERN-OHL-W-2.0，原创文档用 CC BY 4.0。第三方内容沿用原许可。详见 [LICENSE](LICENSE)。
