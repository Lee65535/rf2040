# 固件文档

| 主题 | 文档 |
|---|---|
| 编译、刷机 | [固件说明](../README.md) |
| 硬件调试 | [上板检查](m3-bench.md) · [接线和指示灯](board-design.md) |
| USB 串口 | [常用命令和 Tab 补全](../README.md#usb-串口命令) · [读卡命令](reader-console.md) |
| 接收偏置和灯光干扰 | [测试步骤](reader-console.md#receiver-and-rgb-tests) · [实测记录](1.0.0-rgb-bench.md) |
| 卡片镜像 | [文件名和记录大小](m3-design.md#card-images) · [FeliCa Lite-S](felica-lite-s-msc.md) |
| 主机接口 | [I²C、UART 和 USB](m3-design.md) · [PN532 命令](../README.md#pn532) |
| PN532 读卡 | [轮询、APDU、重选和原始帧](pn532-reader.md) |
| PN532 目标模式 | [TgInitAsTarget 参数、APDU 收发示例和命令表](pn532-target.md) |
| 街机读卡器 | [串口和游戏设置](rf2040.md) · [Aime](aime.md) · [ACIO](acio.md) · [太鼓达人](taiko.md) |
| Aime 独立模式 | [USB 协议](aime-cmd.md) · [模拟测试](aime-sniff-verification.md) |
| NFC-A 监听 | [配置和抓包](sniff-r10.md) |

## 开发参考

修改时序前先看[时钟倍率](clk-ratio-design.md)和[固件对比方法](app-codegen.md)。[NFC-A 接收](m1-design.md)讲的是从 PIO 到解码的过程。

下面几篇是各协议最初实现时的设计笔记，保留了编码、时序推导和模拟结果。里面的构建命令、资源占用和测试数量都对应当时的版本。要复现双档测试，构建时请显式设置 `RF2040_RATIOS="25 10"`。当前的引脚、接收电路和 PIO 分配见[板型说明](board-design.md)和[App 实现](m3-design.md)。

- [ISO 14443A 和 NTAG21x](m2a-design.md)
- [MIFARE Classic](m2b-design.md)
- [FeliCa](m2c-felica-design.md)
- [ISO 14443B](m2c-iso14b-design.md)
- [ISO 15693](m2c-iso15693-design.md)

旧板资料见 [C2 的历史、局限和现状](c2.md)。
