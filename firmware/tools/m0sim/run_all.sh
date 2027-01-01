#!/bin/sh
# SPDX-License-Identifier: MIT
# Run the m0sim cycle-budget check over already-built ELFs (builds nothing).
#
#   tools/m0sim/run_all.sh [--board pico|zero|both] [--bus PROFILE] <elf>...
#
# Every ELF runs for BOTH boards by default (docs/board-design.md §5: the
# Pico map, tag-RX GP15 / GP2 + GP7 high, and the RP2040-Zero map, tag-RX
# GP0 / GP2 + GP7 low; the firmware's rf_board_init() detects the board in
# the model).
# --board (or M0SIM_BOARD) picks one; a pre-board single-map ELF runs as
# pico only.
#
# Environment:
#   M0SIM_PYTHON       interpreter with requirements.txt installed
#                      (default: python3)
#   CHECK_BUDGET_ARGS  extra check_budget.py options for every ELF, e.g.
#                      "--t1 28 --id 000000000000" for a quick pass
#   M0SIM_BOARD        pico | zero | both (default both; --board wins)
#   M0SIM_BUS          bus contention profile (default none; --bus wins)
#
# --bus (S7a, m3-design.md §15.15; opt-in, the default gate runs without
# it) passes a core1 contention model to check_budget.py and
# check_carrier.py:
#   none   the pre-S7 model (cold XIP per session, no APB wait)
#   s7     --xip always-miss --xip-contention 2 --apb-wait 4: every core0
#          flash line entry misses and waits for 2 core1 refills, every
#          core0 APB access +4 clk (stress profile, §15.18)
#   core1  --xip core1 --apb-wait 4: core1 refills one line per 8 core0
#          instructions on the shared QSPI (release gate, §15.18, O-9)
#   core1-sa  --xip core1-sa --apb-wait 4: the same core1 traffic on the
#          real 2-way set geometry (random sets; the realistic continuous case)
#   apb4   --apb-wait 4 only;  am2  --xip always-miss --xip-contention 2 only
#
# Ratio and variant (ntag, mf1, felica, iso14b, iso15693) are detected from each ELF;
# reader-only builds get no budget check but the per-net carrier check
# instead (check_carrier.py --board both: rf_carrier_init + ASK
# rf_engine_reader_xfer, Pico vs Zero; docs/board-design.md "Rev B6 pin
# map"); tag builds skip that one. An RF2040_APP ELF (build-app25 /
# build-app10) runs the app suite (m3-design.md §12.3; check_budget.py
# app_suite): every personality through rf_pers_start + rf_pers_run (timer
# ISR injected), the switch bench, the switch matrix and the dispatcher
# chunk gap; it links the reader engine, so it also gets the carrier check.
# Exit: 0 all pass (or skipped), 1 a budget / carrier violation, 2 setup /
# simulation error, 3 the Python dependencies are missing (nothing ran:
# callers such as tests/host/run.sh report SKIP).
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
PY=${M0SIM_PYTHON:-python3}
ARGS=${CHECK_BUDGET_ARGS:-}
BOARD=${M0SIM_BOARD:-both}
BUS=${M0SIM_BUS:-none}
USAGE="usage: $0 [--board pico|zero|both] [--bus none|s7|core1|core1-sa|apb4|am2] <elf>..."

while [ $# -gt 0 ]; do
    case $1 in
        --board|--bus)
            if [ $# -lt 2 ]; then
                echo "$USAGE" >&2
                exit 2
            fi
            if [ "$1" = "--board" ]; then BOARD=$2; else BUS=$2; fi
            shift 2 ;;
        *) break ;;
    esac
done
case $BOARD in
    pico|zero|both) ;;
    *) echo "$0: --board must be pico, zero or both (got '$BOARD')" >&2; exit 2 ;;
esac
case $BUS in
    none)  BUSARGS= ;;
    s7)    BUSARGS="--xip always-miss --xip-contention 2 --apb-wait 4" ;;
    core1) BUSARGS="--xip core1 --apb-wait 4" ;;
    core1-sa) BUSARGS="--xip core1-sa --apb-wait 4" ;;
    apb4)  BUSARGS="--apb-wait 4" ;;
    am2)   BUSARGS="--xip always-miss --xip-contention 2" ;;
    *) echo "$0: --bus must be none, s7, core1, core1-sa, apb4 or am2 (got '$BUS')" >&2; exit 2 ;;
esac
if [ $# -eq 0 ]; then
    echo "$USAGE" >&2
    exit 2
fi
[ -z "$BUSARGS" ] || echo "m0sim: bus profile $BUS ($BUSARGS)"

"$PY" "$HERE/check_budget.py" --selftest > /dev/null 2>&1
rc=$?
if [ $rc -eq 3 ]; then
    "$PY" "$HERE/check_budget.py" --selftest   # prints the SKIP reason
    exit 3
fi
if [ $rc -ne 0 ]; then
    "$PY" "$HERE/check_budget.py" --selftest
    echo "m0sim: FAIL selftest"
    exit 2
fi
echo "m0sim: PASS selftest"

worst=0
for elf in "$@"; do
    # shellcheck disable=SC2086
    "$PY" "$HERE/check_budget.py" "$elf" --skip-non-tag --board "$BOARD" $BUSARGS $ARGS
    rc=$?
    case $rc in
        0) ;;
        1) [ $worst -eq 2 ] || worst=1 ;;
        *) worst=2 ;;
    esac
    # reader builds: per-net carrier drive (tag builds: SKIP line, exit 0)
    "$PY" "$HERE/check_carrier.py" "$elf" --skip-non-reader --board "$BOARD" $BUSARGS
    rc=$?
    case $rc in
        0) ;;
        1) [ $worst -eq 2 ] || worst=1 ;;
        *) worst=2 ;;
    esac
    echo
done

if [ $worst -eq 0 ]; then
    echo "m0sim: PASS ($# ELF(s), board $BOARD${BUSARGS:+, bus $BUS})"
else
    echo "m0sim: FAIL (exit $worst)"
fi
exit $worst
