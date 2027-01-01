#!/bin/sh
# SPDX-License-Identifier: MIT
# Cross-check pioasm_lite.py against the Pico SDK's own instruction encoders.
#   1. build tests/host/pio_encode_check.c with the HOST C compiler (SDK
#      pio_instructions.h + stub pico.h) and run it -> reference encodings
#   2. assemble tests/host/pio_check.pio with tools/pioasm_lite.py
#   3. diff the two encoding streams.
# Env: PICO_SDK_PATH (default ../../../pico-sdk relative to firmware/),
#      PYTHON (default python3), HOSTCC (default cc, falling back to gcc).
set -eu

here=$(cd "$(dirname "$0")" && pwd)
fw=$(cd "$here/../.." && pwd)
sdk=${PICO_SDK_PATH:-$fw/../pico-sdk}
PYTHON=${PYTHON:-python3}
CC=${HOSTCC:-$(command -v cc || command -v gcc)}
work=${PIO_CHECK_WORKDIR:-$(mktemp -d)}
mkdir -p "$work"

inc="$sdk/src/rp2_common/hardware_pio/include"
[ -f "$inc/hardware/pio_instructions.h" ] || { echo "SDK header not found under $sdk" >&2; exit 2; }

"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 \
    -I"$here/stubs" -I"$inc" \
    -o "$work/pio_encode_check" "$here/pio_encode_check.c"
"$work/pio_encode_check" > "$work/sdk.txt"

"$PYTHON" "$fw/tools/pioasm_lite.py" -o c-sdk "$here/pio_check.pio" "$work/pio_check.h"

# Pull the instruction arrays back out of the generated header in the same
# "@program / 0xHHHH" form that the C program prints.
awk '
  /^static __pio_const uint16_t .*_program_instructions\[\]/ {
      name = $4; sub(/_program_instructions\[\]/, "", name); print "@" name; inarr = 1; next }
  inarr && /^};/ { inarr = 0; next }
  inarr && /^ *0x[0-9a-f]+,/ { v = $1; sub(/,/, "", v); print v }
' "$work/pio_check.h" > "$work/lite.txt"

n_sdk=$(grep -c '^0x' "$work/sdk.txt")
n_lite=$(grep -c '^0x' "$work/lite.txt")
if diff -u "$work/sdk.txt" "$work/lite.txt" > "$work/diff.txt"; then
    echo "PASS: $n_lite instructions compared across $(grep -c '^@' "$work/lite.txt") programs, 0 mismatches"
    [ -n "${PIO_CHECK_WORKDIR:-}" ] || rm -rf "$work"
    exit 0
fi
cat "$work/diff.txt"
echo "FAIL: sdk=$n_sdk lite=$n_lite encodings, mismatches above (workdir $work)" >&2
exit 1
