# NFC-A 寻卡和接收

## 1. 入口

USB 控制台发送 `reader open`、`reader poll a` 会执行完整的 NFC-A 寻卡和选卡。只想检查最早的 REQA 或 WUPA 应答时，看 [iso14a_reader.c](../src/proto/iso14a_reader.c) 的 `iso14a_reqa`。它和完整选卡过程共用 `iso14a_reader_xfer`。

## 2. 时间单位

载波频率为 13.56 MHz。106 kbit/s 下每位占 128 个载波周期，发射端按每 32 个周期一步安排 Miller 暂停。r10 和 r25 的系统时钟不同，[rf_ratio.h](../src/engine/rf_ratio.h) 负责换算。

## 3. 收发流程

### 3.1 发射

[iso14a.c](../src/proto/iso14a.c) 生成帧和调制动作，[engine.c](../src/engine/engine.c) 执行动作并定时开接收窗。发送和采集期间使用[共用缓冲区](../src/app/rf_arena.h)的 `a14` 成员。

### 3.2 采集

读卡端选择 `RF_RX_METER_ENV`。[包络计数程序](../src/pio/rf_rx_env.pio)在 PIO0 SM1 运行，DMA 记录 START 和 END 事件。NFC-A 的间隙阈值是 3 个载波周期。[capture.c](../src/hal/capture.c) 管理启停和有效长度。若发生溢出，不能把截断的数据当成完整帧。

### 3.3 解码

`envelope_starts` 校验 START 和 END 的顺序，原地整理出起始时间。事件缺失会破坏后续时间基准。[rx_decode.c](../src/engine/rx_decode.c) 从帧头估计相位，再解 Manchester 编码。

### 3.4 REQA 和 WUPA

两种请求都是 7 位短帧，不带奇偶校验位。ATQA 是两个字节和两个奇校验位，共 18 位。输出按空中顺序排列，例如 `44 00`。多卡同时应答时，即使已经填了两个字节也可能返回 `RF_COLLISION`。后续防冲突和选卡由 [iso14a_pcd.c](../src/proto/iso14a_pcd.c) 负责。

## 4. 上板

用[引脚表](board-design.md)找到 CARR_A。Pico 是 GP18，Zero 是 GP29。1.0.0 上可以在寻卡后用 `reader rx a` 查看上次传输。若开场失败，保存的记录可能仍来自上一次传输，见[诊断命令](reader-console.md#receiver-and-rgb-tests)。
