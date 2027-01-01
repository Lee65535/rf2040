# pioasm_lite

`pioasm_lite.py` is a small, independent (MIT) assembler for RP2040 PIO programs
(`.pio`, PIO version 0). It exists because the build host has no host C++
compiler, so the Pico SDK's `pioasm` cannot be built. It needs only Python 3.

    python3 tools/pioasm_lite.py [-o c-sdk|hex] [-v 0] [-p opt] input.pio [output.h | -]

The argument order mirrors `pioasm`, so CMake can call either. The default format
is `c-sdk`; the header layout follows `pioasm -o c-sdk` (wrap defines,
`_program_instructions[]`, `struct pio_program` with `.origin`, `.pio_version`
and `.used_gpio_ranges`, `_program_get_default_config()`, public symbols, and
`% c-sdk { ... %}` blocks passed through).

Errors are reported as `file:line: error: message` with the source line and exit
status 1 (unknown mnemonic, out-of-range operand, delay/side-set overflow, more
than 32 instructions, undefined symbol, ...).

## Supported

`.program`, `.side_set N [opt] [pindirs]`, `.wrap_target`, `.wrap`, `.origin`,
`.define [public]` (also before the first `.program`, as globals), `.word`,
`.in/.out/.set`, `.clock_div`, `.fifo txrx|tx|rx`, `.mov_status txfifo|rxfifo < N`,
`.pio_version 0|rp2040`, labels (including `public`), `//`, `;` and `/* */`
comments, integer/hex/binary literals and expressions (`+ - * / & | ^ << >>`,
unary `-` and `::`, with pioasm's operator precedence), all RP2040 instructions
with `side N` and `[delay]` in either order. `.lang_opt` lines are ignored.

## Not supported

PIO version 1 / RP2350 features (`irq prev/next`, `wait jmppin`, `mov pindirs`,
`mov rxfifo[]`, `.fifo txput/txget/putget`, `.mov_status irq`), output formats other
than `c-sdk` and `hex` (no python/go/ada/json), `.pio_version 1` and `-v 1`.
Error recovery and message wording differ from `pioasm`.

## Verification

`tests/host/run_pio_check.sh` builds `tests/host/pio_encode_check.c` with the
host C compiler against the SDK's own `hardware/pio_instructions.h`, assembles
`tests/host/pio_check.pio`, and diffs the two encodings. Environment:
`PYTHON`, `HOSTCC`, `PICO_SDK_PATH`.
