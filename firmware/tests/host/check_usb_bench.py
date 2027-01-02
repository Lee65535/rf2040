#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check one USB diagnostic session against the simulated firmware console."""
import subprocess
import sys


def check(executable, carrier, ratio):
    counters = {
        "reader": "hits misses duty proto index search_steps search_ms",
        "tag": "chunks frames answered late rx_overrun field_resets",
        "tagrssi": "rssi_now rssi_min rssi_max field_ms deaf_switches",
        "stack": "c0_used c0_size c1_used c1_size",
    }
    commands = ["ver", "ping", "info", "board", "clock", "status", "msc status", "tag status"]
    commands.extend("stats " + group for group in counters)
    request = "".join(command + "\r\n" for command in commands)
    result = subprocess.run([executable], input=request.encode("ascii"),
                            stdout=subprocess.PIPE, check=True, timeout=5)
    lines = iter(result.stdout.decode("ascii").split("\r\n"))

    def expect(want):
        got = next(lines, None)
        if got != want:
            raise ValueError(f"expected {want!r}, received {got!r}")

    def fields(command, prefix, **expected):
        expect(command)
        line = next(lines, "")
        if not line.startswith(prefix + " "):
            raise ValueError(f"unexpected {command} reply: {line!r}")
        items = line[len(prefix) + 1:].split(" ")
        values = dict(item.split("=") for item in items)
        if len(items) != len(values) or any(values.get(k) != str(v) for k, v in expected.items()):
            raise ValueError(f"expected {expected!r} in {line!r}")
        return values

    expect("ver")
    expect("ver rf2040 m3 2E8A:000A default")
    expect("ping")
    expect("ok pong")
    info = fields("info", "ok", fw=f"rf2040-m3-r{ratio}", hw="rf2040", carrier=carrier,
                  mode="idle", aime="off", reader="none")
    if not info.get("version"):
        raise ValueError("missing firmware version")
    zero = carrier == "1.0.0"
    fields("board", "board", carrier=carrier, sys_khz=13560 * ratio, source="forced",
           module="RP2040-Zero" if zero else "Pico", reader="polarity" if zero else "dac",
           rx_gp=1 if zero else 14, tag_gp=0 if zero else 15, leds=4, led_ma=60 if zero else 300,
           samples=8, gp2_low=8 if zero else 0, gp7_low=8 if zero else 0)
    fields("clock", "clock", ratio=ratio, sys_hz=13560000 * ratio, peri_hz=48000000,
           tick_fc=32, ticks=10000, elapsed_us=23601, expected_us=23599, tol_us=3)
    status = fields("status", "status", mode="idle", lock="none", pers=0,
                    nfc="0x0000", rx_len=0, sniff_bytes=0)
    if not status["up_ms"].isdecimal():
        raise ValueError("invalid uptime")
    fields("msc status", "msc", enabled=1, storage_ready=1, ejected=0, dirty=0, pending=0)
    fields("tag status", "tag", mode="0x0000", record=0, active=0, busy=0)
    for group, names in counters.items():
        command = "stats " + group
        values = fields(command, command)
        for name in names.split():
            if not values[name].isdecimal() or int(values[name]) > 0xffffffff:
                raise ValueError(f"invalid {group} counter {name}")
        expect("stats end")
    if list(lines) != [""]:
        raise ValueError("unexpected trailing output or missing CRLF")


if __name__ == "__main__":
    check(sys.argv[1], sys.argv[2], int(sys.argv[3]))
