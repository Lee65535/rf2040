#!/bin/sh
# Carrier and clock selection matrix, configure only:
#   sh tests/cmake_carrier_matrix.sh <scratch dir>     (one build dir per case under it; removed at the end)
# Cases: RF2040_CARRIER=B6 / C2 / C3 / 1.0.0, unset (C2), the deprecated RF2040_C3_LEDS=ON alone (C3 with a
# deprecation message), C3_LEDS=ON with C3 (accepted), C3_LEDS=ON with B6 / C2 (FATAL_ERROR), an
# unknown value (FATAL_ERROR), and a reconfigure B6 -> C3 of one dir. For accepted cases the
# compile definitions in compile_commands.json must carry exactly the one RF2040_CARRIER_<X>=1 and the
# derived RF2040_C3_LEDS, and the LED program the matching .pio. Exit 0 = all cases as expected.
set -u
unset RF2040_RATIOS RF2040_BUILD_DIR
cd "$(dirname "$0")/.."
FW=$(pwd)
S=${1:?usage: cmake_carrier_matrix.sh <scratch dir>}
mkdir -p "$S" || exit 2
# The caller may use an existing scratch root shared with other builds.
S=$(cd "$S" && mktemp -d "$PWD/carrier-matrix.XXXXXXXX") || exit 2
fail=0
n=0
cfg() {   # cfg <dir> <args>: configure only; output in <dir>.log
    RF2040_CONFIGURE_ONLY=1 RF2040_CODEGEN_SKIP=1 RF2040_BUILD_DIR="$S/$1" \
        RF2040_CMAKE_ARGS="-DRF2040_APP=ON -DRF2040_FORCE_PIOASM_LITE=ON $2" \
        timeout 300 sh "$FW/build.sh" >"$S/$1.log" 2>&1
}
defs() {  # defs <dir>: "B6 C2 C3 1.0.0 C3_LEDS" values of the rf_board.c compile line
    line=$(grep '"command":.* -c [^ ]*/src/board/rf_board.c"' "$S/$1/compile_commands.json" | head -1)
    for k in B6 C2 C3 V1_0_0; do
        v=$(printf '%s\n' "$line" | grep -o -- "-DRF2040_CARRIER_$k=[01]" | tail -1 | cut -d= -f2)
        printf '%s ' "${v:-?}"
    done
    v=$(printf '%s\n' "$line" | grep -o -- "-DRF2040_C3_LEDS=[01]" | tail -1 | cut -d= -f2)
    printf '%s' "${v:-?}"
}
ok() {    # ok <name> <dir> <args> <carrier> [deprecation]
    n=$((n + 1))
    if ! cfg "$2" "$3"; then echo "FAIL $1: configure failed ($S/$2.log)"; fail=1; return; fi
    case $4 in B6) want="1 0 0 0 0" ;; C2) want="0 1 0 0 0" ;; C3) want="0 0 1 0 1" ;; 1.0.0) want="0 0 0 1 1" ;; esac
    got=$(defs "$2")
    frontend=no
    if grep -q '/src/carrier/v1_0_0_frontend.c"' "$S/$2/compile_commands.json"; then frontend=yes; fi
    if { [ "$4" = 1.0.0 ] && [ "$frontend" != yes ]; } || { [ "$4" != 1.0.0 ] && [ "$frontend" = yes ]; }; then
        echo "FAIL $1: 1.0.0 driver present=$frontend for $4"; fail=1; return
    fi
    pio=rf_ws2812.pio; case $4 in C3|1.0.0) pio=rf_ws2812_sk6812d.pio ;; esac
    if [ "$got" != "$want" ]; then echo "FAIL $1: defines B6 C2 C3 1.0.0 C3_LEDS = $got (want $want)"; fail=1; return; fi
    if ! grep -Fq "rf2040: carrier $4 (LED program $pio)" "$S/$2.log"; then
        echo "FAIL $1: no 'rf2040: carrier $4 (LED program $pio)' status line"; fail=1; return
    fi
    if [ "${5:-}" = deprecation ] && ! grep -q "RF2040_C3_LEDS=ON is deprecated" "$S/$2.log"; then
        echo "FAIL $1: no deprecation message"; fail=1; return
    fi
    if [ "${5:-}" != deprecation ] && grep -q "is deprecated" "$S/$2.log"; then
        echo "FAIL $1: unexpected deprecation message"; fail=1; return
    fi
    echo "PASS $1: carrier $4 (B6 C2 C3 1.0.0 C3_LEDS = $got, $pio)${5:+, $5 message}"
}
bad() {   # bad <name> <dir> <args> <message>
    n=$((n + 1))
    if cfg "$2" "$3"; then echo "FAIL $1: configure accepted it"; fail=1; return; fi
    if ! grep -q "CMake Error" "$S/$2.log" || ! grep -Fq -- "$4" "$S/$2.log"; then
        echo "FAIL $1: no FATAL_ERROR matching '$4' ($S/$2.log)"; fail=1; return
    fi
    echo "PASS $1: FATAL_ERROR ($(grep -Fo -- "$4" "$S/$2.log" | head -1))"
}
ok  "B6"                  b6    "-DRF2040_CARRIER=B6" B6
ok  "C2"                  c2    "-DRF2040_CARRIER=C2" C2
ok  "C3"                  c3    "-DRF2040_CARRIER=C3" C3
ok  "unset (default C2)"  dflt  "" C2
ok  "C3_LEDS=ON alone"    leds  "-DRF2040_C3_LEDS=ON" C3 deprecation
ok  "C3_LEDS=ON with C3"  leds3 "-DRF2040_CARRIER=C3 -DRF2040_C3_LEDS=ON" C3
bad "C3_LEDS=ON with B6"  cfl6  "-DRF2040_CARRIER=B6 -DRF2040_C3_LEDS=ON" "RF2040_C3_LEDS=ON conflicts with RF2040_CARRIER=B6"
bad "C3_LEDS=ON with C2"  cfl2  "-DRF2040_CARRIER=C2 -DRF2040_C3_LEDS=ON" "RF2040_C3_LEDS=ON conflicts with RF2040_CARRIER=C2"
ok  "1.0.0"                  1.0.0    "-DRF2040_CARRIER=1.0.0 -DRF2040_BOARD=ZERO" 1.0.0
ok  "1.0.0 alias"      old4  "-DRF2040_V1_0_0=ON -DRF2040_BOARD=ZERO" 1.0.0
bad "1.0.0 auto"             auto4 "-DRF2040_CARRIER=1.0.0" "1.0.0 needs RF2040_APP=ON and RF2040_BOARD=ZERO"
bad "1.0.0 Pico"             pico4 "-DRF2040_CARRIER=1.0.0 -DRF2040_BOARD=PICO" "1.0.0 needs RF2040_APP=ON and RF2040_BOARD=ZERO"
bad "1.0.0 demo"             demo4 "-DRF2040_CARRIER=1.0.0 -DRF2040_BOARD=ZERO -DRF2040_APP=OFF" "1.0.0 needs RF2040_APP=ON and RF2040_BOARD=ZERO"
bad "1.0.0 with C2"          cfl4  "-DRF2040_CARRIER=C2 -DRF2040_V1_0_0=ON" "RF2040_V1_0_0=ON conflicts with RF2040_CARRIER=C2"
bad "1.0.0 with C3_LEDS"     mix4  "-DRF2040_CARRIER=1.0.0 -DRF2040_C3_LEDS=ON" "RF2040_C3_LEDS=ON conflicts with RF2040_CARRIER=1.0.0"
bad "unknown lower-case"  unkl  "-DRF2040_CARRIER=c2" "RF2040_CARRIER must be B6, C2, C3 or 1.0.0, got 'c2'"
ok  "reconfigure 1.0.0"      re4   "-DRF2040_CARRIER=1.0.0 -DRF2040_BOARD=ZERO" 1.0.0
ok  "reconfigure -> C2"   re4   "-DRF2040_CARRIER=C2 -DRF2040_BOARD=ZERO" C2
ok  "clear 1.0.0 cache"      1.0.0    "" C2
ok  "clear 1.0.0 alias"      old4  "" C2
ok  "clear C3 alias"      leds  "" C2
# one dir reconfigured: B6, then C3 (the cache must not keep the old carrier's definitions)
ok  "reconfigure B6"      re    "-DRF2040_CARRIER=B6" B6
ok  "reconfigure -> C3"   re    "-DRF2040_CARRIER=C3" C3
# A named app target must be repeatable in an existing build directory.
# Keep user overrides for this invocation only, including CMake's other
# spellings of true/false. Inspect both the cache and the compiler flags.
has_ratio() {
    grep -q "^RF2040_SYS_PER_FC:STRING=$2$" "$1/CMakeCache.txt" &&
        grep -q -- "-DRF_SYS_PER_FC=$2 " "$1/compile_commands.json"
}
named_app() {
    RF2040_CONFIGURE_ONLY=1 RF2040_BUILD_ROOT="$S" RF2040_RATIOS=10 \
        RF2040_CMAKE_ARGS="$2" timeout 300 sh "$FW/build.sh" "$1" >"$S/named-$1.log" 2>&1
}
for carrier in c2 1.0.0; do
    cache="$S/build-$carrier-r10/CMakeCache.txt"
    commands="$S/build-$carrier-r10/compile_commands.json"
    n=$((n + 1))
    if named_app "$carrier" "-DRF2040_APP_FLASH_PARK=0 -DRF2040_TAG_RSSI=OFF -DRF2040_READER_CMD=OFF -DRF2040_AIME_CMD=YES -DRF2040_USB_COMPAT_STRINGS=ON -DRF2040_ISO15693_TX_PAUSE_CYCLES=96" &&
       has_ratio "$S/build-$carrier-r10" 10 && [ ! -e "$S/build-$carrier-r25" ] &&
       grep -q -- '-DRF_APP_FLASH_PARK=0 ' "$commands" &&
       grep -q -- '-DRF2040_AIME_CMD=1 ' "$commands" &&
       ! grep -q -- '-DRF2040_TAG_RSSI=1 ' "$commands" &&
       grep -q 'RF2040_ISO15693_TX_PAUSE_CYCLES:STRING=96$' "$cache" &&
       named_app "$carrier" "" &&
       grep -q -- '-DRF_APP_FLASH_PARK=1 ' "$commands" &&
       grep -q -- '-DRF2040_TAG_RSSI=1 ' "$commands" &&
       grep -q -- '-DRF2040_READER_CMD=1 ' "$commands" &&
       ! grep -qE -- '-DRF2040_(USB_COMPAT_STRINGS|AIME_CMD)=1 ' "$commands" &&
       grep -q 'RF2040_ISO15693_TX_PAUSE_CYCLES:STRING=128$' "$cache"; then
        echo "PASS $carrier app defaults restored after overrides"
    else
        echo "FAIL $carrier app configuration ($S/named-$carrier.log)"
        fail=1
    fi
done
# Invoke from the repository root. The recursive all build must keep the
# selected ratio and put its cache under the requested build root, even
# when the entry point was spelled with a relative path.
matrix_app() {
    (cd "$FW/.." && RF2040_CONFIGURE_ONLY=1 RF2040_CODEGEN_SKIP=1 RF2040_BUILD_ROOT="$S" \
        RF2040_VARIANTS=app RF2040_RATIOS="$1" RF2040_CMAKE_ARGS="$2" \
        timeout 300 sh firmware/build.sh all) >"$S/matrix-app.log" 2>&1
}
n=$((n + 1))
commands="$S/build-app10/compile_commands.json"
if matrix_app 10 "-DRF2040_TAG_RSSI=OFF" &&
   has_ratio "$S/build-app10" 10 && [ ! -e "$S/build-app25" ] &&
   ! grep -q -- '-DRF2040_TAG_RSSI=1 ' "$commands" &&
   matrix_app 10 "" && grep -q -- '-DRF2040_TAG_RSSI=1 ' "$commands"; then
    echo "PASS all from project root, output directory and restored defaults"
else
    echo "FAIL all build root or app configuration ($S/matrix-app.log)"
    fail=1
fi
n=$((n + 1))
if ! matrix_app 10 "-DRF2040_SYS_PER_FC:STRING=25" && grep -q 'RF2040_RATIOS' "$S/matrix-app.log" &&
   ! matrix_app "25 7" "" && grep -q 'Expected ratio 10 or 25' "$S/matrix-app.log" &&
   [ ! -e "$S/build-app25" ]; then
    echo "PASS all rejects inconsistent ratios before configuring"
else
    echo "FAIL all ratio validation ($S/matrix-app.log)"
    fail=1
fi
# Use fresh roots so an earlier invocation cannot supply a missing ratio.
configure_ratios() ( # root, ratios (empty = unset), CMake flags, optional target
    export RF2040_BUILD_ROOT="$1" RF2040_CMAKE_ARGS="$3" RF2040_VARIANTS=app
    export RF2040_CONFIGURE_ONLY=1 RF2040_CODEGEN_SKIP=1
    if [ -n "$2" ]; then export RF2040_RATIOS="$2"; fi
    shift 3
    timeout 300 sh "$FW/build.sh" "$@"
)
for target in c2 1.0.0 all; do
    prefix=build-$target-r
    if [ "$target" = all ]; then prefix=build-app; fi
    root="$S/ratios-$target"
    n=$((n + 1))
    if configure_ratios "$root/default" "" "" "$target" >"$root.log" 2>&1 &&
       has_ratio "$root/default/${prefix}25" 25 && [ ! -e "$root/default/${prefix}10" ] &&
       configure_ratios "$root/both" "25 10" "" "$target" >>"$root.log" 2>&1 &&
       has_ratio "$root/both/${prefix}25" 25 && has_ratio "$root/both/${prefix}10" 10 &&
       ! configure_ratios "$root/conflict" 10 "-DRF2040_SYS_PER_FC=25" "$target" >"$root-reject.log" 2>&1 &&
       grep -q RF2040_RATIOS "$root-reject.log" && [ ! -e "$root/conflict" ]; then
        echo "PASS $target defaults to r25 only, accepts both clocks and rejects conflicting flags"
    else
        echo "FAIL $target clock selection ($root.log, $root-reject.log)"
        fail=1
    fi
done

# Reuse one bare build cache, including a legacy direct -D override.
root="$S/ratios-bare"
n=$((n + 1))
if configure_ratios "$root" 10 "" >"$root.log" 2>&1 && has_ratio "$root/build" 10 &&
   configure_ratios "$root" "" "" >>"$root.log" 2>&1 && has_ratio "$root/build" 25 &&
   configure_ratios "$root" "" "-DRF2040_SYS_PER_FC:STRING=10" >>"$root.log" 2>&1 &&
   has_ratio "$root/build" 10 &&
   ! configure_ratios "$root" 25 "-DRF2040_SYS_PER_FC=10" >"$root-reject.log" 2>&1 &&
   grep -q RF2040_RATIOS "$root-reject.log" &&
   ! configure_ratios "$root" "25 10" "" >"$root-multiple.log" 2>&1 &&
   grep -q RF2040_RATIOS "$root-multiple.log" && has_ratio "$root/build" 10; then
    echo "PASS bare build resets cached r10 to r25 and rejects multiple clock selections"
else
    echo "FAIL bare build clock selection ($root.log, $root-reject.log, $root-multiple.log)"
    fail=1
fi
if [ "$fail" = 0 ]; then rm -rf -- "$S"; else echo "Logs kept in $S"; fi
echo "cmake_carrier_matrix: $([ $fail = 0 ] && echo PASS || echo FAIL) ($n cases)"
exit $fail
