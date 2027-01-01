# Passive 14A diagnostics at 135.6 MHz

The `app` and `applock` images now support Shortcut `0x0005` at both
clock ratios. At ratio 10 the RP2040 runs at 135.6 MHz. The external
reader supplies the 13.56 MHz carrier and the test tag answers at
106 kbit/s. The observing board keeps its field and load off.
**Hardware sensitivity and range still need the [bench test](m3-bench.md#被动监听).**

## Build and run

Check the carrier before flashing. The 1.0.0 build defaults to r25. For this 135.6 MHz test on an RP2040-Zero, select r10 from the firmware directory.

```sh
RF2040_RATIOS=10 ./build.sh 1.0.0
```

Flash `build-1.0.0-r10/rf2040-1.0.0-r10.uf2` on the 1.0.0 observer. Use a separate reader and
a test NTAG with known public data. Start with a REQA, anticollision,
SELECT and READ sequence. A second RF2040 in reader mode can generate
these commands. The observer remains passive throughout.

1. Write little-endian value `0x0005` to Shortcut register `0x0014`. Mode
   becomes `0x0404` and BUSY stays set for the entire session.
2. For an I²C fetch, write one zero byte to data port `0x0100`, allow the
   request to complete, then read RxLen at `0x0012` and that many bytes
   from the data port. A fetch returns up to 256 bytes. Repeat while
   traffic runs. Waiting for BUSY to clear would stall the fetch loop.
3. Alternatively, in a fresh USB CDC console session with DTR asserted,
   send `sniff` followed by a newline. Repeat until `/sniff none`.
   This command drains the same record ring. It cannot start a capture.
   If using the USB PN532 register tunnel to control Shortcut, close and
   reopen the serial port before using console commands.
4. Drain the ring before writing `0x0007` to Shortcut. Stopping releases
   the arena and discards any unread records.

Each record carries the start time in carrier periods since the first
meter enable, flags, protocol, data bit count, data and a parity bitmap.
Detector setup time is excluded. Later meter restarts keep this time
origin. 1.0.0 restores the boot bias (GP3 low, GP1 inverted) and allows
50 µs to settle before enabling the meters.
See [sniff_rec.h](../src/sniff/sniff_rec.h) for the binary format.
The CDC format is `/sniff <time hex> <flags hex> <protocol hex> <bit count> <data hex> <parity hex>`.
Flag bit 0 denotes a tag reply, bit 1 a valid CRC_A and bit 3 a preceding loss.
The 32-bit time wraps after approximately 316.7 seconds.

## What ratio 10 records

| Reader command | Accepted tag response |
| --- | --- |
| REQA or WUPA, 7 bits | ATQA, 16 bits |
| Anticollision at any cascade level, including split bytes | Remaining UID and BCC bits |
| SELECT with valid CRC_A | SAK with valid CRC_A |
| READ with valid CRC_A | 16 data bytes and CRC_A |
| FAST_READ with valid CRC_A, 1–32 pages | The requested 4–128 data bytes and CRC_A |

Every request supersedes the previous pairing. Only the first matching
reply is eligible, with a start between 1156 and 67800 carrier periods
after the request's last pause. The lower bound allows a subcarrier
period of timing uncertainty. A restart clears the pairing. Unsupported
requests, authentication exchanges, unsolicited or duplicate replies,
malformed requests, and truncated frames produce no r10 records. The
decoder can flag parity and collision errors on public replies. The
`sdec` group in the `/stats` response counts decoded frames before this filter.
Use test fixtures with public data. A frame decoder cannot determine
whether an individual test page contains sensitive content.

## Timing and limits

Both ratios batch alternating END/START pairs only up to the next
possible reader pause, burst boundary or buffer limit. All other words
use the original 64-bit meter path. During reader-frame closure, both
the edge input and the silence test stop at that closure time. This
preserves request order even when one poll contains multiple replies.
Ratio 25 keeps the original reader lattice decoder. Ratio 10 uses a
single pass over each burst with 32-bit relative times, two distinct
pulses per active half-bit and a phase correction on each bit.

The compact decoder assumes a clean first subcarrier pulse. In the
300-exchange synthetic test with ±1 carrier period of jitter and 0.3%
pulse loss, all 300 reader frames and 299 tag frames met the full
comparison. The remaining reply had matching data and parity but a
timestamp 17 carrier periods late after loss of the first pulse.
Separate 128-byte test replies with ±0.2% carrier drift decoded correctly.
Noise or missing pulses can suppress replies or shift timestamps.

The table reports [m0sim](../tools/m0sim/README.md#tag-on-sniff-decode-check_sniffpy)
replays of the app ELF with every flash fetch missing. Aime enabled and
disabled builds gave the same results. The standard run has 40 reads
and 90 total frames. The long run has 12 reads with 128-byte answers
plus CRC_A and 28 total frames.

| Clock ratio | Reply data | Clocks per envelope word | Budget | Peak envelope words | Peak pause words |
| --- | ---: | ---: | ---: | ---: | ---: |
| 10 | 16 B | 118.1 | 174 | 186 | 32 |
| 10 | 128 B | 94.6 | 174 | 2216 | 43 |
| 25 | 16 B | 282.0 | 435 | 387 | 38 |
| 25 | 128 B | 235.4 | 435 | 3766 | 36 |

All replay records matched, including parity, direction and timestamps
within 16 carrier periods. Meter enables were two system clocks apart.
The standard and long runs also passed with `--xip-contention 1 --apb-wait 4`.
Long-run envelope peaks under contention were 2254 and 3830 words at
ratios 10 and 25. The timing gate counts the poll itself. The simulator
estimates the surrounding firmware work separately when advancing DMA.

The firmware compares the original read positions to DMA progress before
and after a productive poll. More than 4080 of 4096 envelope words or
1008 of 1024 pause words outstanding, or a stalled receiver, restarts
both meters. A full 16 KiB record ring instead drops new records. In
both cases the next stored record carries OVERFLOW. Stop and drain
behaviour, including simulated DMA laps, is covered by `fwtest_sniff.c`.

Run the focused host checks from the firmware directory. `ONLY` runs
the selected host binaries and skips the simulator stages.

```sh
export OUT="$HOME/.cache/rf2040/sniff-tests"
ONLY="test_env_edges.c test_sniff14a_dec.c test_sniff14a_dec_ram fwtest_sniff.c fwtest_sniff_rearm fwtest_sniff_deferred" \
RF2040_RATIOS="10 25" sh tests/host/run.sh
```

To run the timing checks separately, build the app ELF for each ratio
and set `M0SIM_PYTHON` to the interpreter with the
[simulator dependencies](../tools/m0sim/requirements.txt). From the
same shell, generate captures and replay them as follows.

```sh
for ratio in 10 25; do
    dir="$OUT/r$ratio"
    elf="build-app$ratio/rf2040.elf"
    SNIFF_CAPTURE="$dir/standard.bin" "$dir/test_sniff14a_dec"
    SNIFF_CAPTURE="$dir/long.bin" SNIFF_CAPTURE_N=12 SNIFF_CAPTURE_BYTES=128 \
        "$dir/test_sniff14a_dec"
    for capture in "$dir/standard.bin" "$dir/long.bin"; do
        "$M0SIM_PYTHON" tools/m0sim/check_sniff.py "$elf" "$capture" \
            --ratio "$ratio" --xip always-miss
    done
done
```

For the negative control, rerun a standard capture with
`--corrupt-frame 3 -v`. It must fail at record 3 with exit code 1.
The full host suite without `ONLY` runs these stages automatically
when the ELFs and Python dependencies are available.
