# USB 串口、Aime 和被动监听测试

[串口控制台](m3-design.md#64-usb-cdc-usb_cdcc)在进入二进制协议前接受 `ping` 和 `info`。先确认 `aime=on`，再照 [Aime 协议说明](aime-cmd.md)发送版本查询。需要重新进入文本模式时关闭并重开串口，确保 DTR 发生变化。

## 主机测试

在 firmware 目录运行，输出和临时文件放到磁盘目录。

```sh
export TMPDIR="$HOME/.cache/rf2040/cdc"
mkdir -p "$TMPDIR"
OUT="$TMPDIR/tests" ONLY="fwtest_usb_cdc.c fwtest_usb_aime fwtest_usb_reader_v1_0_0" sh tests/host/run.sh
```

[CDC 测试](../tests/host/fwtest_usb_cdc.c)覆盖文本输入、协议切换和 DTR 变化。[端到端测试](../tests/host/fwtest_app_e2e.c)使用模拟的 USB 和射频输入。

## 实机

在串口依次发 `info`、`board`、`clock`，记录底板、时钟和固件选项。协议握手通过后，再用测试卡检查实际收发。被动监听需要另一个读卡器产生可核对的交互，见[监听步骤和限制](sniff-r10.md)。模拟结果不能说明实机读距或游戏兼容性。
