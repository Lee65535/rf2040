# 上板检查

先用一张已知能读的测试卡。记下底板、模块、固件版本、卡片型号和线圈间距。重试时固定位置，分别统计寻卡成功和读到正确数据的次数。

## 1.0.0

1. 核对[板号](../../README.md)和 Zero 模块，刷对应的 [App 固件](../README.md)。1.0.0 的 GP3 会输出电平，旧板不能刷。
2. 打开 USB 串口，启用 DTR。依次发 `info`、`board`、`clock`。确认固件报告 1.0.0、Zero 和预期的 r10 或 r25。若前端无法启动，先查 GP2 和 GP7 的接地焊点。
3. 天线上不放卡，发 `reader open`，再发 `reader poll f`。空场应返回 `ok cards=0`。放上 FeliCa 卡，重复轮询，确认 IDm 一致。测试 NFC-A 时换用 `reader poll a`，ISO 15693 用 `reader poll v`。
4. 用 `reader watch f` 观察反复放卡和移卡，Ctrl-C 停止。结束后发 `reader close` 释放射频场。若结果不稳定，参考[偏置与面板对照实验](reader-console.md#receiver-and-rgb-tests)和[实测数据](1.0.0-rgb-bench.md)。同一位置能寻卡不代表能读完整数据，也不能用来估算读距。

## 被动监听

用独立读卡器和测试标签产生已知的 NFC-A 交互，观察板保持关场。照[监听说明](sniff-r10.md)启动、取回记录，最后停止。先在强信号下比对帧数、方向、长度和校验，再改变距离。单独记录丢帧和缓冲区溢出。

## 主机接口和存储

用 [GetFirmwareVersion](../README.md#pn532) 核对串口应答。要试模拟卡，使用自制的测试数据并备份原文件。先让系统安全弹出磁盘，再拔 USB 或重启。需要检查文件布局时见 [FeliCa Lite-S 说明](felica-lite-s-msc.md)。
