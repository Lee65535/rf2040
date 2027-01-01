# 系统时钟和射频时序

## 1. 时钟倍率

载波频率固定在 13.56 MHz。r25 表示每个载波周期有 25 个系统时钟周期，r10 则有 10 个。构建脚本默认只编 r25。在 `firmware/` 目录下按需选择一条命令。

| 1.0.0 App | 命令 |
|---|---|
| r25（默认） | `./build.sh 1.0.0` |
| r10 | `RF2040_RATIOS=10 ./build.sh 1.0.0` |
| 两档都编 | `RF2040_RATIOS="25 10" ./build.sh 1.0.0` |

`./build.sh all` 也用 `RF2040_RATIOS` 选时钟。直接运行 `./build.sh` 时每次只能选一档。

| 参数 | r10 | r25 |
|---|---:|---:|
| 系统时钟 | 135.6 MHz | 339 MHz |
| 核心电压设置 | 1.15 V | 1.30 V |
| Boot2 Flash 分频 | 2 | 4 |
| QSPI 时钟 | 67.8 MHz | 84.75 MHz |
| 阈值 PWM 的 TOP | 4095 | 8191 |
| 阈值 PWM 默认比较值 | 480 | 960 |
| 每个模拟卡计时单位对应的系统时钟周期 | 2 | 5 |

参见 [clock.c](../src/hal/clock.c)、[rf_ratio.h](../src/engine/rf_ratio.h) 和 [rf2040_pins.h](../config/rf2040_pins.h)。直接用 CMake 时，`RF2040_SYS_PER_FC` 默认为 `25`，可用 `-DRF2040_SYS_PER_FC=10` 切换到 r10。传给 C 代码的宏叫 `RF_SYS_PER_FC`。用构建脚本时只设 `RF2040_RATIOS`，不要同时传这个 CMake 选项。

## 2. PIO

模拟卡的时间基准保持在 67.8 MHz，每个载波周期有 5 个计时单位。暂停检测和模拟卡包络检测使用相同的分频。Manchester 和 FeliCa 发射状态机工作在 13.56 MHz。ISO 15693 发射使用两倍分频。

## 3. NFC-A 应答

[rf_tag.h](../src/hal/rf_tag.h) 中的 `RF_TAG_TB_OFFSET` 在 r10 为 −2，在 r25 为 0。[rf_tag_engine.h](../src/engine/rf_tag_engine.h) 分别计算暂停检测延迟和发射提前量。改动循环、编译选项或 PIO 程序后，要在两个倍率下复查应答时刻。

## 4. 验证

[构建脚本](../build.sh)会检查 Boot2 分频和射频路径在 SRAM 的位置。用 [m0sim](../tools/m0sim/README.md) 可以对照两个倍率下的执行周期。上板后用 `clock` 看启动自检。两个倍率都高于 RP2040 的常规工作频率，需在实际模块上检查稳定性。启动自检只反映计时结果，天线波形和收发时序要另测。
