#!/bin/sh
# SPDX-License-Identifier: MIT
# Run the host suite against the four named application builds. Use a new
# output directory so a failed capture cannot fall back to an older one.
set -eu
part=
images_only=0
case "${1:-}" in
    --gap-only) part=gap:; shift ;;
    --images-only) images_only=1; shift ;;
esac
if [ "$#" -ne 2 ]; then
    echo "usage: sh tests/check_apps.sh [--images-only|--gap-only] BUILD_ROOT NEW_OUTPUT_DIR" >&2
    exit 2
fi
root=$(cd "$1" && pwd)
case "$root" in
    *[[:space:]]*|*:*|*\**|*\?*|*\[*)
        echo "check_apps: build paths must fit the host suite's ratio:path lists" >&2
        exit 2 ;;
esac
M0SIM_PYTHON=${M0SIM_PYTHON:-python3}
"$M0SIM_PYTHON" -c 'import unicorn, capstone, elftools'
for tool in "${ARM_OBJCOPY:-arm-none-eabi-objcopy}" "${ARM_OBJDUMP:-arm-none-eabi-objdump}"; do
    command -v "$tool" >/dev/null || { echo "check_apps: missing $tool" >&2; exit 2; }
done
if [ "$images_only" = 0 ]; then
    command -v "${ARM_CC:-arm-none-eabi-gcc}" >/dev/null || { echo "check_apps: missing Arm GCC" >&2; exit 2; }
fi
for carrier in c2 1.0.0; do
    for ratio in 10 25; do
        elf="$root/build-$carrier-r$ratio/rf2040.elf"
        if [ ! -s "$elf" ]; then echo "check_apps: missing $elf" >&2; exit 2; fi
        uf2="${elf%/*}/rf2040-$carrier-r$ratio.uf2"
        if [ ! -s "$uf2" ]; then echo "check_apps: missing $uf2" >&2; exit 2; fi
    done
done
mkdir -- "$2"
OUT=$(cd "$2" && pwd)
cd "$(dirname "$0")/.."

"$M0SIM_PYTHON" -B tests/host/test_uf2.py
# Verify both the image labels and the checks themselves before spending
# time on the C builds. A missing capture must not count as a ratio error.
reject_ratio() {
    rc=0
    "$M0SIM_PYTHON" "$@" --ratio "$wrong" >"$OUT/$carrier-r$ratio-$test_name.log" 2>&1 || rc=$?
    if [ "$rc" != 2 ] || ! grep -q "ELF built for ratio $ratio, --ratio $wrong" "$OUT/$carrier-r$ratio-$test_name.log"; then
        cat "$OUT/$carrier-r$ratio-$test_name.log"
        echo "FAIL $carrier r$ratio $test_name ratio check" >&2
        exit 1
    fi
}
RF2040_CARRIER_ELFS=
RF2040_CARRIER_REV_ELFS=
RF2040_BUDGET_ELFS=
for carrier in c2 1.0.0; do
    case "$carrier" in c2) expected=C2 ;; 1.0.0) expected=1.0.0 ;; esac
    for ratio in 10 25; do
        elf="$root/build-$carrier-r$ratio/rf2040.elf"
        "$M0SIM_PYTHON" -B tools/check_uf2.py "$elf" "${elf%/*}/rf2040-$carrier-r$ratio.uf2"
        "$M0SIM_PYTHON" tools/m0sim/check_budget.py "$elf" --ratio "$ratio" --carrier "$expected" --app-only carrier
        wrong=$((35 - ratio))
        test_name=budget
        reject_ratio tools/m0sim/check_budget.py "$elf" --app-only carrier
        test_name=decode
        reject_ratio tools/m0sim/check_decode.py "$elf" --caps "$OUT"
        echo "PASS $carrier r$ratio budget and decode reject ratio $wrong"
        RF2040_CARRIER_ELFS="$RF2040_CARRIER_ELFS $ratio:$elf"
        RF2040_CARRIER_REV_ELFS="$RF2040_CARRIER_REV_ELFS $expected:$elf"
        RF2040_BUDGET_ELFS="$RF2040_BUDGET_ELFS $ratio:$part$elf"
    done
done
if [ "$images_only" = 1 ]; then
    echo "PASS check_apps images only (C2 and 1.0.0, r10 and r25)"
    exit 0
fi
"$M0SIM_PYTHON" -B tests/host/test_decode_capture.py
export OUT M0SIM_PYTHON RF2040_CARRIER_ELFS RF2040_CARRIER_REV_ELFS RF2040_BUDGET_ELFS
export RF2040_SNIFF_ELFS="$RF2040_CARRIER_ELFS" RF2040_DECODE_ELFS="$RF2040_CARRIER_ELFS"
export RF2040_BUS="${RF2040_BUS:-core1}" RF2040_BUDGET_BOARDS=both RF2040_RATIOS="10 25"
export RF_RD_CAPTURE_DIR="$OUT/rdcap" PIO_CHECK_WORKDIR="$OUT/pio"
unset ONLY SKIP_PURE RF2040_QUICK
echo "Running host and ELF checks with RF2040_BUS=$RF2040_BUS. Follow $OUT/run.log"
rc=0
sh tests/host/run.sh >"$OUT/run.log" 2>&1 || rc=$?
if [ "$rc" != 0 ] || grep -qE '^SKIP |^check_[a-z_]+: SKIP' "$OUT/run.log"; then
    grep -E '^(FAIL|SKIP|check_[a-z_]+: SKIP)' "$OUT/run.log" || tail -20 "$OUT/run.log"
    echo "FAIL check_apps (see $OUT/run.log)" >&2
    exit 1
fi
# Individual check_decode runs can use a subset. This run promised the
# complete suite, including each source of chatter or overflow.
for ratio in 10 25; do
    for name in 14a 14a_chatter 14b 14b_overflow felica_overflow 15693; do
        cap="$RF_RD_CAPTURE_DIR/rd_${name}_r$ratio.cap"
        if [ ! -s "$cap" ]; then echo "FAIL check_apps missing capture $cap" >&2; exit 1; fi
    done
done
budget=${part%:}
echo "PASS check_apps (C2 and 1.0.0, r10 and r25, budget ${budget:-all}, see $OUT/run.log)"
