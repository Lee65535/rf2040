#!/bin/sh
# SPDX-License-Identifier: MIT
# Compare the shipped PIO programs (src/pio/*.pio assembled by tools/pioasm_lite.py)
# with hand-written expected encodings built from the SDK's pio_encode_* helpers
# (tests/host/pio_prog_check.c): instruction words, wrap_target/wrap, entry
# offset, length and exported #defines.  For rf_tx_manchester also the c-sdk
# helpers: pio_prog_check.c built with -DRF_TX_CSDK_MOCK against the generated
# header and a mock of hardware/pio.h prints what rf_tx_manchester_add() (incl.
# the oe_mode SET PINS -> SET PINDIRS patch) and rf_tx_manchester_program_init()
# do; compared with the expected trace (SDK-encoded words). Likewise for the
# rf_rx_pause / rf_rx_period init helpers (clock divider, pins, shift, FIFO),
# with the pins of both boards (rf_board_table, src/board/rf_board.c), and the
# ISO 14443B additions: rf_tx_chip (encoding, oe_mode OUT PINS -> OUT PINDIRS
# patch, init) and rf_rx_env_program_init_nopad (tag-RX instance on PIO0 SM2,
# ÷clk_sys/(5 fc), no pad / pull / pindir call), docs/m2c-iso14b-design.md §13.
# Clock ratio (docs/clk-ratio-design.md): RF_SYS_PER_FC (env, 25 default or
# 10) is passed as -DRF_SYS_PER_FC to both builds; the .pio files define no
# clock divider, the expected trace derives it from the ratio and the mock
# driver passes the firmware's values (src/engine/rf_ratio.h).
# Env: PICO_SDK_PATH, PYTHON (default python3), HOSTCC (default cc/gcc),
#      RF_SYS_PER_FC (default 25).
set -eu

here=$(cd "$(dirname "$0")" && pwd)
fw=$(cd "$here/../.." && pwd)
sdk=${PICO_SDK_PATH:-$fw/../pico-sdk}
PYTHON=${PYTHON:-python3}
CC=${HOSTCC:-$(command -v cc || command -v gcc)}
R=${RF_SYS_PER_FC:-25}
case "$R" in 25|10) ;; *) echo "RF_SYS_PER_FC must be 25 or 10, got '$R'" >&2; exit 2 ;; esac
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

inc="$sdk/src/rp2_common/hardware_pio/include"
[ -f "$inc/hardware/pio_instructions.h" ] || { echo "SDK header not found under $sdk" >&2; exit 2; }

# Both sides take the pins of both boards from rf_board_table (src/board).
board="-I$fw/src/board -I$fw/config -I$fw/src/engine"
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 -DRF_SYS_PER_FC="$R" -I"$here/stubs" -I"$inc" $board \
    -o "$work/pio_prog_check" "$here/pio_prog_check.c" "$fw/src/board/rf_board.c"
"$work/pio_prog_check" > "$work/expected.txt" 2> /dev/null

: > "$work/actual.txt"
for p in rf_rx_period rf_rx_pause rf_tx_manchester rf_rx_env rf_tx_felica rf_tx_chip; do
    "$PYTHON" "$fw/tools/pioasm_lite.py" -o c-sdk -v 0 "$fw/src/pio/$p.pio" "$work/$p.h"
    {
        echo "@$p"
        awk -v p="$p" '
            $0 ~ "^static __pio_const uint16_t " p "_program_instructions\\[\\]" { inarr = 1; next }
            inarr && /^};/ { inarr = 0; next }
            inarr && /^ *0x[0-9a-f]+,/ { v = $1; sub(/,/, "", v); print v }
            $0 ~ "^#define " p "_wrap_target " { print "wrap_target " $3 }
            $0 ~ "^#define " p "_wrap " { print "wrap " $3 }
            $0 ~ "^#define " p "_offset_[a-z0-9_]+ " { k = $2; sub("^" p "_", "", k); v = $3; sub(/u$/, "", v); print k " " v }
            $0 ~ "\\.length = " { v = $3; sub(/,/, "", v); print "length " v }
            /^#define RF_(RX_PERIOD|RX_PAUSE|TX_MANCHESTER|RX_ENV|TX_FELICA|TX_CHIP)_[A-Z0-9_]+ / { print "define " $2 " " $3 }
        ' "$work/$p.h" > "$work/$p.body"
        # instructions first (already in order), then keyed lines in expected order
        grep '^0x' "$work/$p.body"
        for k in wrap_target wrap; do grep "^$k " "$work/$p.body" || true; done
        grep '^offset_' "$work/$p.body" || true
        grep '^length ' "$work/$p.body" || true
        grep '^define ' "$work/$p.body" | sort
    } >> "$work/actual.txt"
done

# c-sdk helpers against a mock hardware/pio.h (empty file: the mock lives in
# pio_prog_check.c, which includes the generated headers and rf_ratio.h).
mkdir -p "$work/mock/hardware"
echo '#pragma once' > "$work/mock/hardware/pio.h"
for p in rf_rx_period rf_rx_pause rf_tx_manchester rf_rx_env rf_tx_felica rf_tx_chip; do
    cp "$work/$p.h" "$work/mock/$p.pio.h"
done
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 -DRF_TX_CSDK_MOCK -DRF_SYS_PER_FC="$R" \
    -I"$here/stubs" -I"$work/mock" $board \
    -o "$work/pio_csdk_check" "$here/pio_prog_check.c" "$fw/src/board/rf_board.c"
"$work/pio_csdk_check" >> "$work/actual.txt"

# expected side: same canonical form (defines sorted within each program)
awk '
    /^@/ { flush(); print; next }
    /^define / { d[++nd] = $0; next }
    { print }
    function flush(   i, j, t) {
        for (i = 1; i <= nd; i++) for (j = i + 1; j <= nd; j++) if (d[j] < d[i]) { t = d[i]; d[i] = d[j]; d[j] = t }
        for (i = 1; i <= nd; i++) print d[i]
        nd = 0
    }
    END { flush() }
' "$work/expected.txt" > "$work/expected.canon"

n=$(sed '/^@rf_tx_manchester_csdk/,$d' "$work/actual.txt" | grep -c '^0x')
if diff -u "$work/expected.canon" "$work/actual.txt" > "$work/diff.txt"; then
    echo "PASS (RF_SYS_PER_FC=$R): $n instructions + wrap/entry/length/defines of 6 programs and the c-sdk helpers (rf_tx_manchester / rf_tx_felica / rf_tx_chip incl. oe_mode patch, rf_rx_pause/rf_rx_period/rf_rx_env init, rf_rx_env tag instance without pad change, clock dividers, both boards) match the SDK-encoded expectation"
    exit 0
fi
cat "$work/diff.txt"
echo "FAIL: pioasm_lite output differs from expected program encodings" >&2
exit 1
