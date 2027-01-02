# 底板、模块和 GPIO

刷机前先[核对底板丝印](../../README.md)。**1.0.0 只装 RP2040-Zero，必须用 1.0.0 固件。** 旧板上 GP3 连着 UART 接收线，1.0.0 用它输出读卡比较器的偏置。即使两块板都装了 Zero，固件也不能混刷。

| 底板 | 模块 | GP3（Zero） | 面板灯 | 默认面板电流预算 |
|---|---|---|---|---|
| 1.0.0 | Zero | RD_POL 输出 | 4 颗 | 100 mA |
| B6 | Zero 或 Pico | 高阻，无上下拉 | 12 颗 | 300 mA |

底板的编译选项见 [rf2040_carrier.h](../config/rf2040_carrier.h)。

## 1. 模块识别

[board_hw.c](../src/hal/board_hw.c) 先给 GP2 和 GP7 开上拉，等 120 µs，再各采 8 次，相邻两次间隔 12 µs。两脚全低是 Zero，全高是 Pico。读数不一致时，只要任一脚至少 4 次为低，自动模式就按 Zero 处理，否则按 Pico 处理。判定函数在 [rf_board.c](../src/board/rf_board.c)。

1.0.0 固件编译时指定 Zero，但依然检查焊接。只有两脚各 8 次全低，[接收前端](../src/carrier/v1_0_0_frontend.c) 才允许 GP3 输出。模块识别通过也无法证明底板是 1.0.0。

## 2. 引脚表

下表是 GPIO 编号，按板上的信号名排列。改板时先改 [rf2040_pins.h](../config/rf2040_pins.h)，再检查模块识别和外设复用。

| 信号 | RP2040-Zero | Pico |
|---|---|---|
| CARR_A / CARR_B | 29 / 28 | 18 / 19 |
| 阈值 DAC / RSSI | 14 / 26 | 26 / 28 |
| 读卡接收 / 模拟卡接收 | 1 / 0 | 14 / 15 |
| 负载调制 | 8 | 9 |
| UART TX / RX | 4 / 9 | 12 / 13 |
| I²C SDA / SCL / BUSY | 6 / 15 / 5 | 10 / 27 / 11 |
| SPI MOSI / CS / SCK / MISO（预留） | 12 / 13 / 10 / 11 | 4 / 1 / 6 / 3 |
| 面板灯 / 模块状态灯 | 27 / 16 | 20 / 无 |

## 3. 载波和接收

Zero 上的 CARR_A 接 PWM 6B，CARR_B 接 6A。Pico 分别接 1A、1B。差分驱动时反相的是 CARR_B。[rf_carrier_derive](../src/board/rf_board_derive.c) 根据走线交换 ASK 比较值，不能按 GPIO 从小到大推定 A、B。

1.0.0 读卡用 GP3 选择偏置，GP1 的输入反相设置随偏置切换。GP14 只负责模拟卡的检测阈值。比较两档偏置时固定卡片，按[控制台步骤](reader-console.md#carrier-differences)测试。

## 4. 灯

Zero 模块的 WS2812 直连 GP16，占用 PIO0 SM3。核 0 在启动检查后或遇到致命错误时初始化，核 1 跟踪 USB 状态。蓝灯表示已启动但 USB 未挂载，绿灯表示已挂载，挂起时熄灭，启动失败时为红灯。详见 [status_led.c](../src/hal/status_led.c)。

面板走独立的 PIO1 SM3 和反相电平转换。1.0.0 默认在读卡场开启时暂停刷新，关场后补发最近一帧。电流预算是软件按通道估算的亮度限制，实际电流需要测量。见 [1.0.0 干扰测试](1.0.0-rgb-bench.md)。
