#!/bin/sh
# rf2040 host unit tests: builds every tests/host/test_*.c with host gcc
# against the pure (SDK-free) firmware modules and runs it.
#   HOSTCC=gcc ./tests/host/run.sh
# Env: OUT (build dir; per ratio $OUT/r25, $OUT/r10), RF2040_RATIOS (default
# "25 10"), ONLY, SKIP_PURE, PYTHON, RF2040_BUDGET_ELFS / RF2040_BUDGET_BOARDS
# (default "both", 1.0.0 uses Zero) / M0SIM_PYTHON, RF2040_CARRIER_ELFS (default: the
# reader build-<v><R> ELFs that exist), RF2040_CARRIER_REV_ELFS (carrier
# revision B6/C2/C3/1.0.0; default: the build-app<R> ELFs), RF2040_SNIFF_ELFS (default: the
# build-app<R> ELFs that exist; M3-S6 check_sniff.py), RF2040_DECODE_ELFS
# (opt-in, M3-S7a check_decode.py), RF2040_BUS (opt-in m0sim bus contention
# profile for the budget / carrier / sniff / decode stages, M3-S7a).
set -e
cd "$(dirname "$0")"
FW=../..
HOSTCC=${HOSTCC:-gcc}
OUT=${OUT:-./out}
mkdir -p "$OUT"

# Pure modules (docs/m1-design.md §1, m2a-design.md §1, m2b-design.md §1,
# board-design.md §2/§4, m2c-felica-design.md §1/§8, m2c-iso14b-design.md §1,
# m2c-iso15693-design.md §1) — only those that exist yet.
# SKIP_PURE="src/mf1/x.c ...": leave modules out (another agent's work in progress).
PURE=""
for f in src/board/rf_tx.c src/board/rf_board.c src/board/rf_board_derive.c src/board/rf_led_budget.c \
         src/engine/rf_types.c src/proto/iso14a.c src/engine/rx_decode.c src/proto/host_select.c \
         src/engine/tag_rx_decode.c src/proto/iso14a_picc.c src/proto/ntag21x.c src/proto/iso14a_pcd.c \
         src/mf1/crypto1.c src/mf1/mf1_frame.c src/mf1/mf1_card.c src/mf1/mf1_emul.c \
         src/mf1/mf1_reader.c src/mf1/mf1_dict.c src/engine/rf_thresh_search.c src/app/rf_tag_thr.c \
         src/felica/felica_frame.c src/felica/felica_codec.c \
         src/felica/felica_mac.c src/felica/felica_card.c src/felica/felica_cmd.c src/felica/felica_pcd.c \
         src/iso14b/iso14b_codec.c \
         src/iso14b/iso14b_frame.c src/iso14b/iso14b_cmd.c src/iso14b/iso14b_picc.c \
         src/iso14b/iso14b_china2.c src/iso14b/iso14b_pcd.c \
         src/iso15693/iso15693_codec.c \
         src/iso15693/iso15693_frame.c src/iso15693/iso15693_cmd.c src/iso15693/iso15693_vicc.c \
         src/iso15693/iso15693_generic.c src/iso15693/iso15693_vcd.c \
         tests/host/synth14a.c tests/host/synth14a_tag.c tests/host/air14a.c \
         tests/host/synthfelica.c tests/host/airfelica.c tests/host/synth14b.c tests/host/air14b.c \
         tests/host/synth15693.c tests/host/air15693.c; do
    case " ${SKIP_PURE:-} " in *" $f "*) continue ;; esac
    [ -f "$FW/$f" ] && PURE="$PURE $FW/$f"
done

# M3 pure modules (docs/m3-design.md §1.1) and their host tests (§12.1): linked only into the M3
# tests below (M3_TESTS), which build with -pthread and -fsanitize=address,undefined (M3_CFLAGS)
# and the M3 include dirs; every other test keeps its flags. A slice adds its module to the list
# and its test to M3_TESTS. SKIP_PURE applies here too. RF2040_QUICK=1 shortens the long stress
# loops (test_mailbox: RF_MB_STRESS_N 10^6 instead of 10^7), for quick edit loops only.
M3_PURE=""
# src/app/rf_status.c: the §3.2 status-slot accessors (M3-S1b; host branch: atomic_flag lock, BUSY pin
# variable); tests/host/m3_fake_status.c is now only the tests' view of it (the regmap calls
# rf_status_get / rf_status_busy_early directly).
for f in src/app/rf_mailbox.c src/store/rf_crc32.c src/store/rf_flash_log.c src/store/rf_settings.c \
         src/store/rf_slot_img.c src/host/nfcstatus.c src/host/regmap.c src/app/rf_status.c src/app/rf_log.c tests/host/m3_fake_status.c \
         src/host/pn532_target.c tests/host/mock_pn532_target.c \
         src/host/pn532_frame.c src/host/pn532_cmd.c src/host/pn532_isodep.c src/host/host_lock.c src/host/pn532_glue.c \
         src/store/fat12.c src/store/rf_filerec.c src/sniff/sniff_rec.c src/sniff/env_edges.c src/sniff/sniff14a_dec.c \
         src/app/rf_pers_lookup.c src/app/rf_reader_frame.c src/app/rf_flash_allow.c src/app/rf_stats.c \
         src/app/rf_rd_search.c; do
    case " ${SKIP_PURE:-} " in *" $f "*) continue ;; esac
    [ -f "$FW/$f" ] && M3_PURE="$M3_PURE $FW/$f"
done
M3_TESTS="test_mailbox.c test_crc32.c test_settings.c test_flash_logs.c test_slot_layouts.c \
test_nfcstatus.c test_regmap.c test_pn532_frame.c test_pn532_cmd.c test_pn532_isodep.c test_pn532_target.c test_host_lock.c \
test_fat12.c test_sniff_rec.c test_env_edges.c test_m3_integration.c test_pers_lookup.c \
test_reader_frame.c test_flash_allow.c test_sniff14a_dec.c test_stats.c test_aime_cmd.c test_reader_cmd.c \
test_rd_search.c"
AIME_SRC="-DRF2040_AIME_CMD=1 $FW/src/host/aime_cmd.c"
# reader console commands (docs/reader-console.md): the pure module, whatever RF2040_READER_CMD the image has
READER_SRC="$FW/src/host/reader_cmd.c"
# docs/reader-console.md: the console / dispatcher plumbing of RF2040_READER_CMD against a test double of
# src/host/reader_cmd.c (fake_reader_cmd.h); the module itself: test_reader_cmd.c
READER_FAKE="-DRF2040_READER_CMD=1 fake_reader_cmd.c"
M3_CFLAGS="-pthread -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer \
-I$FW/src/app -I$FW/src/store -I$FW/src/host -I$FW/src/sniff"
if [ "${RF2040_QUICK:-0}" = 1 ] && [ -z "${RF_MB_STRESS_N:-}" ]; then
    RF_MB_STRESS_N=1000000
    export RF_MB_STRESS_N
fi

# SDK for the PIO cross-checks: PICO_SDK_PATH, else RF2040_PICO_SDK_PATH,
# else <repo>/pico-sdk (found via git's common dir, so git worktrees work).
if [ -z "${PICO_SDK_PATH:-}" ]; then
    for d in "${RF2040_PICO_SDK_PATH:-}" "$FW/../pico-sdk" \
             "$(git -C "$FW" rev-parse --git-common-dir 2>/dev/null)/../pico-sdk"; do
        if [ -n "$d" ] && [ -f "$d/pico_sdk_init.cmake" ]; then
            PICO_SDK_PATH=$(cd "$d" && pwd)
            export PICO_SDK_PATH
            break
        fi
    done
fi

# ONLY="test_a.c test_b.c": build/run just those host tests (and skip the
# PIO stages and every fwtest not named in ONLY) — for parallel work on disjoint modules.
ONLY=${ONLY:-}

# Clock ratio (docs/clk-ratio-design.md §4, src/engine/rf_ratio.h): every C
# test and every fwtest are built and run once per clk_sys/fc ratio with
# -DRF_SYS_PER_FC=$R into $OUT/r$R; result lines "PASS r$R <test>".
# RF2040_RATIOS="25" (or "10") limits the loop.
RATIOS=${RF2040_RATIOS:-25 10}
OUTBASE=$OUT
# M3-S7a: the reader binding fwtests dump their decode-bench captures here (tests/host/rd_capture.h; small,
# tools/m0sim/check_decode.py replays them on the app ELF, the RF2040_DECODE_ELFS stage below)
RF_RD_CAPTURE_DIR=${RF_RD_CAPTURE_DIR:-$OUTBASE/rdcap}
mkdir -p "$RF_RD_CAPTURE_DIR"
export RF_RD_CAPTURE_DIR
PYTHON=${PYTHON:-python3}
export PYTHON

# Include path of every C test: the board slice (src/board: rf_board.h,
# rp2040_gpio_fn.h, rf_led_budget.h) and config/rf2040_pins.h (board
# tables) are visible to all of them.
INC="-I$FW/src -I$FW/src/engine -I$FW/src/proto -I$FW/src/mf1 -I$FW/src/felica -I$FW/src/iso14b -I$FW/src/iso15693 -I$FW/src/board -I$FW/config"

# rf_rx_env word-format constants for the pure tests (synthfelica,
# test_felica_codec): the RF_RX_ENV_* #defines of the c-sdk block of
# src/pio/rf_rx_env.pio (the generated rf_rx_env.pio.h needs hardware/pio.h),
# extracted verbatim into $OUT/gen/rf_rx_env_defs.h, so the env-meter model
# uses the PIO program's own numbers (m2c-felica-design.md §15 integration).
GEN="$OUT/gen"
mkdir -p "$GEN"
"$PYTHON" -B "$FW/tools/fw_version.py" "$GEN/rf2040_version.h"
if [ -f "$FW/src/pio/rf_rx_env.pio" ]; then
    {
        echo "/* generated by tests/host/run.sh from src/pio/rf_rx_env.pio: do not edit */"
        echo "#ifndef RF_RX_ENV_DEFS_H"
        echo "#define RF_RX_ENV_DEFS_H"
        grep -E '^#define RF_RX_ENV_[A-Z0-9_]+ ' "$FW/src/pio/rf_rx_env.pio"
        echo "#endif"
    } > "$GEN/rf_rx_env_defs.h"
fi
INC="$INC -I$GEN"

fail=0

# Firmware-binding tests (fwtest_*.c, NOT matched by the test_*.c loop):
# (M3: every reader binding links src/app/rf_arena.c, its buffers' home; docs/m3-design.md §3.5)
# they compile REAL SDK-dependent firmware files against the host mocks of
# pico.h / hardware/sync.h / hardware/structs/timer.h in mock/ and define
# the HAL functions those files call. Each has its own explicit line.
# fwtest_as <name> <test.c> <sources / flags...>: one more build of a fwtest under its own name
# (another compile-time configuration of the same test).
fwtest_run() {
    case "$1" in
        fwtest_usb_bench_c2) "$PYTHON" -B check_usb_bench.py "$2" C2 "$R" ;;
        fwtest_usb_bench_v1_0_0) "$PYTHON" -B check_usb_bench.py "$2" 1.0.0 "$R" ;;
        *) "$2" ;;
    esac
}
fwtest_as() {
    n=$1; t=$2; shift 2
    # ONLY also selects fwtests by name ("fwtest_dispatch.c" or a fwtest_as name), M3-S1b
    if [ -n "$ONLY" ]; then case " $ONLY " in *" $n "*|*" $n.c "*) ;; *) return 0 ;; esac; fi
    exe="$OUT/$n"
    if $HOSTCC -std=c11 -O1 -g -Wall -Wextra -Werror -DRF_SYS_PER_FC="$R" \
        $INC -I. -Imock "$@" \
        -o "$exe" "$t" $PURE -lm; then
        if fwtest_run "$n" "$exe" >"$exe.log" 2>&1; then echo "PASS r$R $n"; else cat "$exe.log"; echo "FAIL r$R $n"; fail=1; fi
    else
        echo "FAIL r$R $n (build)"; fail=1
    fi
}
fwtest() {
    t=$1; shift
    fwtest_as "$t" "$t" "$@"
}

for R in $RATIOS; do
    case "$R" in 25|10) ;; *) echo "FAIL r$R (RF2040_RATIOS: 25 and/or 10)"; fail=1; continue ;; esac
    OUT=$OUTBASE/r$R
    mkdir -p "$OUT"

    for t in test_*.c; do
        [ -f "$t" ] || continue
        if [ -n "$ONLY" ]; then
            case " $ONLY " in *" $t "*) ;; *) continue ;; esac
        fi
        exe="$OUT/${t%.c}"
        case " $M3_TESTS " in
            *" $t "*) xflags=$M3_CFLAGS; xsrc=$M3_PURE ;;
            *) xflags=""; xsrc="" ;;
        esac
        if [ "$t" = test_aime_cmd.c ]; then xsrc="$xsrc $AIME_SRC"; fi
        if [ "$t" = test_reader_cmd.c ]; then xsrc="$xsrc $READER_SRC"; fi
        if [ "$t" = test_mailbox.c ]; then xflags="$xflags -include mailbox_events.h"; fi
        if [ "$t" = test_capture_dma.c ]; then xflags="$xflags -I$FW/src/hal"; fi
        if $HOSTCC -std=c11 -O1 -g -Wall -Wextra -Werror -DRF_SYS_PER_FC="$R" \
            $INC -I. $xflags -o "$exe" "$t" $PURE $xsrc -lm; then
            if "$exe"; then echo "PASS r$R $t"; else echo "FAIL r$R $t"; fail=1; fi
        else
            echo "FAIL r$R $t (build)"; fail=1
        fi
    done

    # LED chain per carrier (config/rf2040_carrier.h; the plain test_led_budget above is the host default C2):
    # B6 12 pixels and C3 4 pixels on the C3 program; the deprecated RF2040_C3_LEDS=1 still maps to C3
    fwtest fwtest_v1_0_0_frontend.c -DRF2040_CARRIER_V1_0_0=1 -DRF2040_APP=1
    fwtest fwtest_v1_0_0_diag.c "$FW/src/carrier/v1_0_0_diag.c" "$FW/src/app/rf_arena.c" -DRF2040_CARRIER_V1_0_0=1 -DRF2040_APP=1
    fwtest fwtest_status_led.c -iquote mock_leds "$FW/src/hal/status_led.c"
    fwtest fwtest_leds.c -iquote mock_leds "$FW/src/hal/leds.c" -DRF2040_APP=1 -DRF2040_CARRIER_C2=1
    fwtest_as fwtest_leds_v1_0_0 fwtest_leds.c -iquote mock_leds "$FW/src/hal/leds.c" \
        "$FW/src/carrier/v1_0_0_frontend.c" -DRF2040_APP=1 -DRF2040_CARRIER_V1_0_0=1
    # shellcheck disable=SC2086
    fwtest_as test_reader_cmd_v1_0_0 test_reader_cmd.c -DRF2040_CARRIER_V1_0_0=1 $M3_CFLAGS $M3_PURE $READER_SRC
    fwtest_as test_led_budget_v1_0_0 test_led_budget.c -DRF2040_CARRIER_V1_0_0=1
    fwtest_as test_led_budget_b6 test_led_budget.c -DRF2040_CARRIER_B6=1
    fwtest_as test_led_budget_c3 test_led_budget.c -DRF2040_CARRIER_C3=1
    fwtest_as test_led_budget_c3_legacy test_led_budget.c -DRF2040_C3_LEDS=1

    # tag engine loop (src/engine/tag_engine.c) vs a cycle-level tag HAL mock
    fwtest fwtest_tag_engine.c "$FW/src/engine/tag_engine.c" -DRF2040_APP=1
    # reader binding (src/proto/iso14a_reader.c) vs a mock rf_engine_reader_xfer
    fwtest fwtest_reader_binding.c "$FW/src/proto/iso14a_reader.c" "$FW/src/app/rf_arena.c"
    # carrier init (src/hal/carrier.c rf_carrier_init) on mock PWM / IO / PADS registers, both boards:
    # CSR polarity, CC, rf_carrier_hw.cc_ask -> per-net waveform vs the hardware.md §2.1 net GPIOs
    # (the naked rf_field_on/off assembly is dropped on the host: mock pico.h, -Dnaked=noinline)
    fwtest fwtest_carrier.c "$FW/src/hal/carrier.c" -I"$FW/src/hal" -Dnaked=noinline
    # ... single-ended drive (RF_CARRIER_DIFFERENTIAL 0: no channel inverted, ASK B = A)
    fwtest_as fwtest_carrier_se fwtest_carrier.c "$FW/src/hal/carrier.c" -I"$FW/src/hal" -Dnaked=noinline \
        -DRF_CARRIER_DIFFERENTIAL=0
    # FeliCa tag engine (src/engine/felica_tag_engine.c) vs a cycle-level FeliCa tag HAL mock
    fwtest fwtest_felica_tag_engine.c "$FW/src/engine/felica_tag_engine.c"
    fwtest_as fwtest_felica_tag_engine_app fwtest_felica_tag_engine.c "$FW/src/engine/felica_tag_engine.c" "$FW/src/app/rf_arena.c" -DRF2040_APP=1
    # ... with the random answer slot (FELICA_TAG_SLOT_POLICY 1; m2c-felica-design.md §15.5)
    fwtest_as fwtest_felica_tag_engine_policy1 fwtest_felica_tag_engine.c "$FW/src/engine/felica_tag_engine.c" \
        -DFELICA_TAG_SLOT_POLICY=1
    # FeliCa reader binding (src/felica/felica_reader_rf.c) vs a mock rf_engine_reader_xfer (env meter words)
    fwtest fwtest_felica_reader_rf.c "$FW/src/felica/felica_reader_rf.c" "$FW/src/app/rf_arena.c"
    # ... with a requested env gap that is not a meter step (G != G_eff; §15.5)
    fwtest_as fwtest_felica_reader_rf_gap5 fwtest_felica_reader_rf.c "$FW/src/felica/felica_reader_rf.c" "$FW/src/app/rf_arena.c" \
        -DFELICA_ENV_GAP_NFC=5
    # ISO 14443B tag engine (src/engine/iso14b_tag_engine.c) vs a cycle-level 14B tag HAL mock (env meter, chip TX)
    fwtest fwtest_iso14b_tag_engine.c "$FW/src/engine/iso14b_tag_engine.c"
    fwtest_as fwtest_iso14b_tag_engine_app fwtest_iso14b_tag_engine.c \
        "$FW/src/engine/iso14b_tag_engine.c" "$FW/src/app/rf_arena.c" -DRF2040_APP=1
    # ISO 14443B reader binding (src/iso14b/iso14b_reader_rf.c) vs a mock rf_engine_reader_xfer (env meter words)
    fwtest fwtest_iso14b_reader_rf.c "$FW/src/iso14b/iso14b_reader_rf.c" "$FW/src/app/rf_arena.c"
    # ... with a requested env gap that is not a meter step (G != G_eff)
    fwtest_as fwtest_iso14b_reader_rf_gap5 fwtest_iso14b_reader_rf.c "$FW/src/iso14b/iso14b_reader_rf.c" "$FW/src/app/rf_arena.c" \
        -DISO14B_ENV_GAP_NFC=5
    # ... as the M3 app builds it: O-18 wait cap = the engine cap (S1 review fix)
    fwtest_as fwtest_iso14b_reader_rf_app fwtest_iso14b_reader_rf.c "$FW/src/iso14b/iso14b_reader_rf.c" "$FW/src/app/rf_arena.c" \
        -DISO14B_RD_WAIT_CAP_NFC=678000u -DT_APP_CAP=1
    # ISO 15693 tag engine (src/engine/iso15693_tag_engine.c) vs a cycle-level tag HAL mock (env meter, 16/fc chips)
    fwtest fwtest_iso15693_tag_engine.c "$FW/src/engine/iso15693_tag_engine.c"
    fwtest_as fwtest_iso15693_tag_engine_app fwtest_iso15693_tag_engine.c \
        "$FW/src/engine/iso15693_tag_engine.c" "$FW/src/app/rf_arena.c" -DRF2040_APP=1
    # ISO 15693 reader binding (src/iso15693/iso15693_reader_rf.c) vs a mock rf_engine_reader_xfer (env meter words)
    fwtest fwtest_iso15693_reader_rf.c "$FW/src/iso15693/iso15693_reader_rf.c" "$FW/src/app/rf_arena.c"
    # Keep the default 128-cycle capture for the production m0sim replay.
    RF_RD_CAPTURE_DIR='' fwtest_as fwtest_iso15693_reader_rf_pause96 fwtest_iso15693_reader_rf.c \
        "$FW/src/iso15693/iso15693_reader_rf.c" "$FW/src/app/rf_arena.c" -DISO15693_PCD_PAUSE_Q=3
    # M3-S1 reader exchange job (src/app/rf_reader.c, 15693 profiles built) vs mock transports / HAL
    # (+ the real PN532 command layer over rf_reader_xfer_pn532: the backend's result units, S1 review fix)
    # shellcheck disable=SC2086
    fwtest fwtest_rf_reader.c "$FW/src/app/rf_reader.c" "$FW/src/app/rf_arena.c" \
        -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE
    # shellcheck disable=SC2086
    fwtest_as fwtest_rf_reader_v1_0_0 fwtest_rf_reader.c "$FW/src/app/rf_mf1_exec.c" "$FW/src/app/rf_reader.c" "$FW/src/app/rf_arena.c" \
        -DRF2040_HAVE_ISO15693=1 -DRF2040_CARRIER_V1_0_0=1 $M3_CFLAGS $M3_PURE
    # M3-S1 personality runtime (src/app/rf_pers.c: §3.6 switch, §2.3 idle reset, own copies, export,
    # threshold cache) with the real personality models vs mock engines modelling the SM2 / env owners
    fwtest fwtest_pers_switch.c "$FW/src/app/rf_pers.c" "$FW/src/app/rf_pers_lookup.c" "$FW/src/store/rf_slot_img.c" \
        -DRF2040_HAVE_ISO15693=1 -I"$FW/src/app" -I"$FW/src/store"
    # ... as the app image compiles rf_pers.c (RF2040_APP=1): the shipped rf_pers_mf1_take_auth, the tag-off
    # sniffer's drain (M3-S6 review fix; fwtest_sniff fakes the personality runtime)
    # c2-fix §2 T4: the app build has the RSSI field gate (RF2040_TAG_RSSI, the host stub of src/hal/rf_rssi.c);
    # the v4 scenarios above run first with the RSSI unavailable (rf_rssi_ready false), then the gate's
    fwtest_as fwtest_pers_switch_app fwtest_pers_switch.c "$FW/src/app/rf_pers.c" "$FW/src/app/rf_pers_lookup.c" \
        "$FW/src/store/rf_slot_img.c" "$FW/src/hal/rf_rssi.c" -DRF2040_HAVE_ISO15693=1 -DRF2040_APP=1 \
        -DRF2040_TAG_RSSI=1 -I"$FW/src/app" -I"$FW/src/store"
    # ... and the app image built with RF2040_TAG_RSSI=OFF (no ADC code: v4 throughout)
    fwtest_as fwtest_pers_switch_app_norssi fwtest_pers_switch.c "$FW/src/app/rf_pers.c" \
        "$FW/src/app/rf_pers_lookup.c" "$FW/src/store/rf_slot_img.c" -DRF2040_HAVE_ISO15693=1 -DRF2040_APP=1 \
        -DRF2040_TAG_RSSI=0 -I"$FW/src/app" -I"$FW/src/store"
    # ... the app on the B6 and C3 carriers: no stepped C2 NFC-A tag policy (RF_CARRIER_TAG_STEPPED 0)
    fwtest_as fwtest_pers_switch_app_b6 fwtest_pers_switch.c "$FW/src/app/rf_pers.c" "$FW/src/app/rf_pers_lookup.c" \
        "$FW/src/store/rf_slot_img.c" -DRF2040_HAVE_ISO15693=1 -DRF2040_APP=1 -DRF2040_CARRIER_B6=1 \
        -I"$FW/src/app" -I"$FW/src/store"
    fwtest_as fwtest_pers_switch_app_c3 fwtest_pers_switch.c "$FW/src/app/rf_pers.c" "$FW/src/app/rf_pers_lookup.c" \
        "$FW/src/store/rf_slot_img.c" -DRF2040_HAVE_ISO15693=1 -DRF2040_APP=1 -DRF2040_CARRIER_C3=1 \
        -I"$FW/src/app" -I"$FW/src/store"
    # 1.0.0: real PN532 activation, decoder switching and RSSI tracking with simulated tag engines.
    fwtest_as fwtest_pers_switch_app_v1_0_0 fwtest_pers_switch.c "$FW/src/app/rf_pers.c" "$FW/src/app/rf_pn532_target.c" \
        "$FW/src/hal/rf_rssi.c" -DRF2040_HAVE_ISO15693=1 -DRF2040_APP=1 -DRF2040_CARRIER_V1_0_0=1 \
        -DRF2040_TAG_RSSI=1 $M3_CFLAGS $M3_PURE
    # M3-S1 review fix: the threshold calibrations' cancel predicate (real src/hal/rf_thresh.c vs a filtered
    # DAC / comparator model and the us timer)
    fwtest fwtest_thresh_cancel.c "$FW/src/hal/rf_thresh.c" -I"$FW/src/hal"
    # M3-S1 personality table with the 15693 rows built (the M3_TESTS build above has them unsupported)
    fwtest_as test_pers_lookup_15693 test_pers_lookup.c -DRF2040_HAVE_ISO15693=1 -I"$FW/src/app" -I"$FW/src/store" \
        "$FW/src/app/rf_pers_lookup.c" "$FW/src/store/rf_slot_img.c"
    # M3-S1b: the regmap and NFCStatus tests with the 15693 reader profiles built (RFConfig 0x0B / 0x0C,
    # as the app builds regmap.c / nfcstatus.c); the M3_TESTS builds above have them "not built" (D5)
    # shellcheck disable=SC2086
    fwtest_as test_regmap_15693 test_regmap.c -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE
    # shellcheck disable=SC2086
    fwtest_as test_nfcstatus_15693 test_nfcstatus.c -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE
    # M3-S1b dispatcher + core1 loop (§12.2): the real rf_dispatch.c / rf_core1.c over the M3 modules,
    # mocks pico/multicore.h (core1 = pthread) and pico/flash.h; RF layer and slice hooks faked in the test
    # shellcheck disable=SC2086
    fwtest fwtest_dispatch.c "$FW/src/app/rf_dispatch.c" "$FW/src/app/rf_core1.c" $M3_CFLAGS $M3_PURE
    # ... with RF2040_READER_CMD (docs/reader-console.md §5): RF_OP_READER against the test double of
    # reader_cmd.c (fake_reader_cmd.c: scripted steps; the real module is test_reader_cmd.c's)
    # shellcheck disable=SC2086
    fwtest_as fwtest_dispatch_reader fwtest_dispatch.c "$FW/src/app/rf_dispatch.c" "$FW/src/app/rf_core1.c" \
        $M3_CFLAGS $M3_PURE $READER_FAKE
    # M3-S7b (§12.3 "Stacks", O-10): the app's stack paint / high-water readout (src/app/rf_stack.c) on host
    # memory: guard page, readout rules, a real stack through ucontext (no sanitizer: stack switches)
    fwtest fwtest_stack.c "$FW/src/app/rf_stack.c" -I"$FW/src/app"
    # M3-S4 UART host (src/host/uart_host.c) on the UART / DMA model (mock_uart_dma.c): Pico with a small DMA
    # reload count (count laps, D-S4.1), Zero with the target's 0xFFFFFFFF
    fwtest fwtest_uart_host.c "$FW/src/host/uart_host.c" mock_uart_dma.c -DUH_BOARD=0 -DRF_UART_RX_COUNT=3000u \
        $M3_CFLAGS
    fwtest_as fwtest_uart_host_zero fwtest_uart_host.c "$FW/src/host/uart_host.c" mock_uart_dma.c -DUH_BOARD=1 \
        $M3_CFLAGS
    # M3-S4 review fix: the real src/hal/host_detect.c on a pad model; the app build (RF2040_APP=1) returns
    # the static strap without locking (host_link records it, SPI as UART), the demo build locks at boot
    fwtest fwtest_host_detect.c -DRF2040_APP=1
    fwtest_as fwtest_host_detect_demo fwtest_host_detect.c
    # M3-S4 the UART PN532 path end to end (§11 S4 "done when", host-link lock tests): uart_host + host_link +
    # pn532 session + the real dispatcher / core1 loop + rf_pn532_be + rf_reader over the 14A air model with
    # an NTAG215 (air14a + ntag21x); one build per board (Pico UART0 GP12/13, Zero UART1 GP4/9)
    S4_E2E="$FW/src/host/uart_host.c $FW/src/host/host_link.c $FW/src/app/rf_core1.c $FW/src/app/rf_dispatch.c \
$FW/src/app/rf_pn532_be.c $FW/src/app/rf_reader.c $FW/src/app/rf_arena.c mock_uart_dma.c"
    # shellcheck disable=SC2086
    fwtest fwtest_pn532_uart.c $S4_E2E -DUH_BOARD=0 -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE
    # shellcheck disable=SC2086
    fwtest_as fwtest_pn532_uart_zero fwtest_pn532_uart.c $S4_E2E -DUH_BOARD=1 -DRF2040_HAVE_ISO15693=1 \
        $M3_CFLAGS $M3_PURE
    # M3-S2 storage (§11 S2, §12.2): EpWrite / settings / journalled block-0 flush / first boot through the
    # real dispatcher + core1 + storage backend over a 2 MB NOR model with a power cut at every flash step
    # (RF_APP_FLASH_PARK=0: the lockout-fallback init; the park itself is fwtest_flash_park)
    # shellcheck disable=SC2086
    fwtest fwtest_store.c "$FW/src/app/rf_dispatch.c" "$FW/src/app/rf_core1.c" "$FW/src/store/rf_store.c" \
        "$FW/src/store/rf_flash.c" "$FW/src/store/rf_flash_park.c" "$FW/src/store/rf_tagstore.c" \
        "$FW/src/store/rf_settings_flash.c" "$FW/src/app/rf_arena.c" -DRF_APP_FLASH_PARK=0 $M3_CFLAGS $M3_PURE
    # M3-S2 cooperative park (§4.1 rule 3): rf_flash_park.c (RF_APP_FLASH_PARK=1) + rf_flash.c with core1 and an
    # I2C master as pthreads, the SDK helper sequence (MOCK_FLASH_HELPER) and an address check by
    # -finstrument-functions: nothing outside the rf_ramtext section runs while core1 is parked
    # shellcheck disable=SC2086
    fwtest fwtest_flash_park.c "$FW/src/store/rf_flash.c" "$FW/src/store/rf_flash_park.c" \
        "$FW/src/store/rf_flash_log.c" "$FW/src/store/rf_crc32.c" -DMOCK_FLASH_HELPER -DRF_APP_FLASH_PARK=1 \
        -finstrument-functions -finstrument-functions-exclude-file-list=mock/ $M3_CFLAGS

    # M3-S3 I2C slave driver (§5.10, §12.2): the real i2c_slave.c on the DW_apb_i2c register model
    # (i2c_model.c, mock/hardware/i2c.h), bound by the real core1 init to the real regmap, dispatcher and
    # status slot; RF layer, flash park and the other slices' hooks faked in the test
    # shellcheck disable=SC2086
    fwtest fwtest_i2c_slave.c "$FW/src/host/i2c_slave.c" i2c_model.c "$FW/src/app/rf_dispatch.c" \
        "$FW/src/app/rf_core1.c" -DRF_APP_FLASH_PARK=0 $M3_CFLAGS $M3_PURE
    # M3-S3 e2e (§11 S3 "done when", §12.3 e2e row): an I2C master on the register model -> the real driver,
    # regmap, core1 loop, dispatcher, reader exchange job, MF1 reader executor and the S2 store over a NOR
    # model -> the virtual 14A air (air14a.c) with real PICC models (NTAG215, MIFARE Classic 1K emulator):
    # the T2 script, MF1 reader mode with known keys, EpWrite over I2C
    # shellcheck disable=SC2086
    fwtest fwtest_i2c_e2e.c "$FW/src/host/i2c_slave.c" i2c_model.c "$FW/src/app/rf_dispatch.c" \
        "$FW/src/app/rf_core1.c" "$FW/src/app/rf_reader.c" "$FW/src/app/rf_arena.c" "$FW/src/app/rf_mf1_exec.c" \
        "$FW/src/store/rf_store.c" "$FW/src/store/rf_flash.c" "$FW/src/store/rf_flash_park.c" \
        "$FW/src/store/rf_tagstore.c" "$FW/src/store/rf_settings_flash.c" \
        -DRF_APP_FLASH_PARK=0 -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE

    # S3 + S4 merge (§15.12): BOTH hosts in one image -- the real I2C slave on the DW_apb_i2c model and the
    # real UART host on the PL011 + DMA model under the real host_link, core1 loop, regmap / PN532 tunnel,
    # dispatcher, rf_pn532_be, rf_mf1_exec (its hook counted through --wrap) and rf_reader over the 14A air
    # (NTAG215, MIFARE Classic 1K): FR-HOST-1 lock either way, the I2C tunnel and the UART session through
    # S3's MF1 executor, the flash park serving I2C while the UART DMA ring fills, the lock tie rule, a UART
    # lock with an I2C write open
    # shellcheck disable=SC2086
    fwtest fwtest_host_both.c "$FW/src/host/i2c_slave.c" i2c_model.c "$FW/src/host/uart_host.c" \
        "$FW/src/host/host_link.c" mock_uart_dma.c "$FW/src/app/rf_core1.c" "$FW/src/app/rf_dispatch.c" \
        "$FW/src/app/rf_pn532_be.c" "$FW/src/app/rf_mf1_exec.c" "$FW/src/app/rf_reader.c" "$FW/src/app/rf_arena.c" \
        -Wl,--wrap=rf_hook_mf1_exec -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE

    # M3-S5 USB (§7.1-§7.3, §12.2): the real usb_app / usb_desc / usb_msc / usb_cdc over the mock TinyUSB
    # (mock_tusb.c: TinyUSB 0.18's real headers with src/host/tusb_config.h, a scripted bus / host), the
    # real core1 loop, dispatcher and S2 store over a NOR model: the start gate from bus events, the MSC
    # double buffer, the write10 stall (>= 1 tick per retry), SYNCHRONIZE CACHE / eject durability, the
    # first-boot format, FILE_TAG records end to end (FILE_PROGRAM), the console format rule; one build
    # with the S11 compat strings (INQUIRY)
    USB_SRC="$FW/src/host/usb_app.c $FW/src/host/usb_desc.c $FW/src/host/usb_msc.c $FW/src/host/usb_cdc.c mock_tusb.c"
    TUSB_INC="-I$PICO_SDK_PATH/lib/tinyusb/src"
    USB_STORE="$FW/src/app/rf_dispatch.c $FW/src/app/rf_core1.c $FW/src/store/rf_store.c $FW/src/store/rf_flash.c \
$FW/src/store/rf_flash_park.c $FW/src/store/rf_tagstore.c $FW/src/store/rf_settings_flash.c $FW/src/app/rf_arena.c"
    # descriptors / strings / INQUIRY byte-compared (default and compat), usb_desc.c on the real TinyUSB headers
    fwtest fwtest_usb_desc.c "$FW/src/host/usb_desc.c" $TUSB_INC -I"$FW/src/host"
    fwtest_as fwtest_usb_desc_compat fwtest_usb_desc.c "$FW/src/host/usb_desc.c" -DRF2040_USB_COMPAT_STRINGS=1 \
        $TUSB_INC -I"$FW/src/host"
    # shellcheck disable=SC2086
    fwtest fwtest_usb_msc.c $USB_SRC $USB_STORE -DRF_APP_FLASH_PARK=0 -DRF2040_HAVE_ISO15693=1 $TUSB_INC $M3_CFLAGS $M3_PURE
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_msc_compat fwtest_usb_msc.c $USB_SRC $USB_STORE -DRF_APP_FLASH_PARK=0 \
        -DRF2040_USB_COMPAT_STRINGS=1 $TUSB_INC $M3_CFLAGS $M3_PURE

    # M3-S6 sniff (§8, §11 S6, §12): the session (src/sniff/sniff14a.c + the decoder) through the real I2C
    # slave on the register model, regmap, core1 loop and dispatcher; capture HAL / personality / FAT faked
    # (fwtest_sniff.c header): tag-off AUTH records vs the reader's view, tag-on records vs the synthetic
    # air frames, I2C and CDC fetch, BUSY, quit, OVERFLOW, overrun / idle restart at both ratios
    # shellcheck disable=SC2086
    fwtest fwtest_sniff.c "$FW/src/host/i2c_slave.c" i2c_model.c "$FW/src/app/rf_dispatch.c" \
        "$FW/src/app/rf_core1.c" "$FW/src/app/rf_arena.c" "$FW/src/sniff/sniff14a.c" -DRF_APP_FLASH_PARK=0 \
        -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE
    # A 1.0.0 receiver can have a different GP3 bias left over from a reader trial.
    # shellcheck disable=SC2086
    fwtest_as fwtest_sniff_v1_0_0 fwtest_sniff.c "$FW/src/host/i2c_slave.c" i2c_model.c "$FW/src/app/rf_dispatch.c" \
        "$FW/src/app/rf_core1.c" "$FW/src/app/rf_arena.c" "$FW/src/sniff/sniff14a.c" -DRF_APP_FLASH_PARK=0 \
        -DRF2040_CARRIER_V1_0_0=1 -DRF2040_HAVE_ISO15693=1 $M3_CFLAGS $M3_PURE
    # ... also exercise the legacy deferred-mode response explicitly
    if [ "$R" = 10 ]; then
        # shellcheck disable=SC2086
        fwtest_as fwtest_sniff_deferred fwtest_sniff.c "$FW/src/host/i2c_slave.c" i2c_model.c \
            "$FW/src/app/rf_dispatch.c" "$FW/src/app/rf_core1.c" "$FW/src/app/rf_arena.c" \
            "$FW/src/sniff/sniff14a.c" -DRF_APP_FLASH_PARK=0 -DRF2040_HAVE_ISO15693=1 \
            -DRF_SNIFF_TAGON_DEFERRED=1 $M3_CFLAGS $M3_PURE
    fi
    # ... the ring re-arm before TRANS_COUNT runs low, with the threshold at 1024 words (inside the first
    # READ answer of the scenario) so a short capture reaches it (fwtest_sniff.c header, D-S6.13; tag-on
    # built at both ratios)
    # shellcheck disable=SC2086
    fwtest_as fwtest_sniff_rearm fwtest_sniff.c "$FW/src/host/i2c_slave.c" i2c_model.c \
        "$FW/src/app/rf_dispatch.c" "$FW/src/app/rf_core1.c" "$FW/src/app/rf_arena.c" \
        "$FW/src/sniff/sniff14a.c" -DRF_APP_FLASH_PARK=0 -DRF2040_HAVE_ISO15693=1 \
        -DRF_SNIFF_TAGON_DEFERRED=0 -DFWTEST_SNIFF_REARM=1 -DRF_SNIFF_REARM_POS=1024u $M3_CFLAGS $M3_PURE
    # rx_decode.c / the sniff decoder with RF_SNIFF_DECODE_RAM=1 (the ratio-25 app's SRAM build: helper-free
    # %, / and 64-bit products, D-S6.6) through the decoders' own host tests
    fwtest_as test_rx_decode_ram test_rx_decode.c -DRF_SNIFF_DECODE_RAM=1
    fwtest_as test_air14a_ram test_air14a.c -DRF_SNIFF_DECODE_RAM=1
    # shellcheck disable=SC2086
    fwtest_as test_sniff14a_dec_ram test_sniff14a_dec.c -DRF_SNIFF_DECODE_RAM=1 $M3_CFLAGS $M3_PURE

    # M3-S7c (§12.3 e2e row, §15.17): the app's three hosts in one image -- fwtest_host_both's harness (real
    # I2C slave + UART host + host_link + core1 + regmap / tunnel + dispatcher + rf_pn532_be + rf_mf1_exec +
    # rf_reader over the 14A air) with the real usb_*.c on the mock TinyUSB and the real /stats code: the T2
    # script over I2C, PN532 MF1 known-key sessions over CDC and UART, /stats field by field
    # shellcheck disable=SC2086
    APP_E2E="$FW/src/host/i2c_slave.c i2c_model.c $FW/src/host/uart_host.c $FW/src/host/host_link.c \
        mock_uart_dma.c $FW/src/app/rf_core1.c $FW/src/app/rf_dispatch.c $FW/src/app/rf_pn532_be.c \
        $FW/src/app/rf_mf1_exec.c $FW/src/app/rf_reader.c $FW/src/app/rf_arena.c $USB_SRC \
        $FW/src/app/rf_stats_c0.c $FW/src/app/rf_stats_c1.c $FW/src/app/rf_stats_stack.c $FW/src/app/rf_stack.c \
        -Wl,--wrap=rf_hook_mf1_exec -DRF2040_HAVE_ISO15693=1 $TUSB_INC $M3_CFLAGS $M3_PURE"
    # shellcheck disable=SC2086
    fwtest fwtest_app_e2e.c $APP_E2E
    # shellcheck disable=SC2086
    fwtest_as fwtest_app_aime fwtest_app_e2e.c $APP_E2E $AIME_SRC
    # Check diagnostic replies from the firmware CDC parser in one session.
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_bench_c2 fwtest_usb_bench.c $APP_E2E $READER_SRC -DRF2040_READER_CMD=1 -DRF2040_CARRIER_C2=1
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_bench_v1_0_0 fwtest_usb_bench.c $APP_E2E $READER_SRC -DRF2040_READER_CMD=1 -DRF2040_CARRIER_V1_0_0=1

    # M3-S5 CDC (§6.4-§6.6): the CDC PN532 session + console through the real host_link / pn532 / core1 /
    # dispatcher / rf_pn532_be / air path (fwtest_pn532_uart's harness, included) and the real usb_*.c on
    # the mock TinyUSB: CDC + UART / I2C lock interplay, /log mirror (D-S4.12), DTR disconnect, reboot
    # shellcheck disable=SC2086
    fwtest fwtest_usb_cdc.c $S4_E2E $USB_SRC -DUH_BOARD=0 -DRF2040_HAVE_ISO15693=1 $TUSB_INC $M3_CFLAGS $M3_PURE
    # ... built for the B6 carrier: `info` names it (carrier=B6; the default above is C2, contract §3 C5)
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_cdc_b6 fwtest_usb_cdc.c $S4_E2E $USB_SRC -DUH_BOARD=0 -DRF2040_HAVE_ISO15693=1 $TUSB_INC \
        $M3_CFLAGS $M3_PURE -DRF2040_CARRIER_B6=1
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_aime fwtest_usb_cdc.c $S4_E2E $USB_SRC -DUH_BOARD=0 -DRF2040_HAVE_ISO15693=1 \
        $TUSB_INC $M3_CFLAGS $M3_PURE $AIME_SRC
    # ... with RF2040_READER_CMD (docs/reader-console.md §1.1, §5): the `reader` console flow over the real
    # dispatcher and rf_pn532_be with the test double of reader_cmd.c, plus every scenario above
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_reader fwtest_usb_cdc.c $S4_E2E $USB_SRC -DUH_BOARD=0 -DRF2040_HAVE_ISO15693=1 \
        $TUSB_INC $M3_CFLAGS $M3_PURE $READER_FAKE
    # ... and with the REAL src/host/reader_cmd.c (docs/reader-console.md §5, integration): `reader` lines over
    # CDC end to end to the 14A (NTAG215), FeliCa, 14B and 15693 air models, exact reply bytes and dump CRCs
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_reader_real fwtest_usb_cdc.c $S4_E2E $USB_SRC -DUH_BOARD=0 -DRF2040_HAVE_ISO15693=1 \
        $TUSB_INC $M3_CFLAGS $M3_PURE -DRF2040_READER_CMD=1 -DFWTEST_READER_REAL=1 $READER_SRC
    # shellcheck disable=SC2086
    fwtest_as fwtest_usb_reader_v1_0_0 fwtest_usb_cdc.c $S4_E2E $USB_SRC -DUH_BOARD=1 -DRF2040_HAVE_ISO15693=1 \
        $TUSB_INC $M3_CFLAGS $M3_PURE -DRF2040_READER_CMD=1 -DFWTEST_READER_REAL=1 -DRF2040_CARRIER_V1_0_0=1 $READER_SRC
    # shellcheck disable=SC2086
    for board in c2 v1_0_0; do
        carrier="-DUH_BOARD=0"
        if [ "$board" = v1_0_0 ]; then carrier="-DUH_BOARD=1 -DRF2040_CARRIER_V1_0_0=1"; fi
        fwtest_as fwtest_arcade_$board fwtest_usb_cdc.c $S4_E2E $USB_SRC $carrier -DRF2040_HAVE_ISO15693=1 \
            $TUSB_INC $M3_CFLAGS $M3_PURE -DRF2040_READER_CMD=1 -DFWTEST_READER_REAL=1 $READER_SRC $AIME_SRC \
            -DRF2040_ARCADE=1 -DRF2040_ICCA_MINOR=7 -DRF2040_ICCA_NODES=2 -DRF2040_ICCA_PLAYER=1 \
            "$FW"/src/host/arcade/*.c
    done
    fwtest_as fwtest_usb_aime_reader fwtest_usb_cdc.c $S4_E2E $USB_SRC -DUH_BOARD=0 -DRF2040_HAVE_ISO15693=1 \
        $TUSB_INC $M3_CFLAGS $M3_PURE -DRF2040_READER_CMD=1 -DFWTEST_READER_REAL=1 $READER_SRC $AIME_SRC

    [ -z "$ONLY" ] || continue

    # PIO program cross-check (shipped .pio programs vs hand-written
    # SDK-encoded expectation) and the cycle-accurate PIO simulations, per
    # ratio: the ratio reaches them as RF_SYS_PER_FC in the environment
    # (dividers / tick length of the 10x build).
    if [ -f run_pio_prog_check.sh ]; then
        if RF_SYS_PER_FC=$R sh ./run_pio_prog_check.sh; then echo "PASS r$R pio_prog_check"
        else echo "FAIL r$R pio_prog_check"; fail=1; fi
    fi
    # rf_rx_period / rf_rx_pause (claims in the .pio headers)
    if [ -f test_pio_sim.py ]; then
        if RF_SYS_PER_FC=$R "$PYTHON" test_pio_sim.py; then echo "PASS r$R test_pio_sim.py"
        else echo "FAIL r$R test_pio_sim.py"; fail=1; fi
    fi
    # M3-S6: the tag-on sniff's PIO0 SM1 env + PIO1 SM0 pause meters started back to back on one air
    # timeline, read as the sniff decoder reads them (common time base, cross-channel order)
    if [ -f test_sniff_meters.py ]; then
        if RF_SYS_PER_FC=$R "$PYTHON" test_sniff_meters.py >"$OUT/test_sniff_meters.log" 2>&1
        then tail -1 "$OUT/test_sniff_meters.log"; echo "PASS r$R test_sniff_meters.py"
        else cat "$OUT/test_sniff_meters.log"; echo "FAIL r$R test_sniff_meters.py"; fail=1; fi
    fi
    # rf_tag_tx_at()'s cut-frame + re-arm protocol (src/hal/tag.c) on the PIO simulator
    if [ -f test_tx_rearm.py ]; then
        if RF_SYS_PER_FC=$R "$PYTHON" test_tx_rearm.py "$FW"; then echo "PASS r$R test_tx_rearm.py"
        else echo "FAIL r$R test_tx_rearm.py"; fail=1; fi
    fi
    # ISO 14443B / 15693 tag HAL (src/hal/tag.c: rf_tag_chip_init, rf_tag_env_rx_init,
    # rf_tag_tx_chip_at, rf_tag_chip_init_ex, rf_tag_tx_chip16_at): the real function
    # text against a PIO1-SM2 / time-base model (fwtest_tag_14b_hal.c), both boards,
    # plus mutations that must fail
    if [ -f test_tag_14b_hal.py ]; then
        if RF_SYS_PER_FC=$R HOSTCC="$HOSTCC" "$PYTHON" test_tag_14b_hal.py --out "$OUT" "$FW" >"$OUT/test_tag_14b_hal.log" 2>&1
        then grep -E 'checks, |mutations caught' "$OUT/test_tag_14b_hal.log"; echo "PASS r$R test_tag_14b_hal.py"
        else cat "$OUT/test_tag_14b_hal.log"; echo "FAIL r$R test_tag_14b_hal.py"; fail=1; fi
    fi
done

[ -z "$ONLY" ] || exit $fail

# PIO assembler cross-check (tools/pioasm_lite.py vs SDK pio_encode_*):
# ratio-independent, once.
if [ -f run_pio_check.sh ]; then
    sh ./run_pio_check.sh >/dev/null && echo "PASS pio_check" || { echo "FAIL pio_check"; fail=1; }
fi

# M3-S7b (§12.3 "Stacks" / "test_pio_sim", O-10): tools/stack_depth.py and tools/check_pio_budget.py on
# synthetic arm-none-eabi-gcc ELFs (exact frames, GCC prologues, ISR nesting, jump tables, negative controls);
# ratio independent, once. SKIP inside the test without arm-none-eabi-gcc.
if [ -f test_stack_tools.py ]; then
    if "$PYTHON" test_stack_tools.py "$FW" "$OUTBASE/stack_tools" >"$OUTBASE/test_stack_tools.log" 2>&1
    then tail -1 "$OUTBASE/test_stack_tools.log"; echo "PASS test_stack_tools.py"
    else cat "$OUTBASE/test_stack_tools.log"; echo "FAIL test_stack_tools.py"; fail=1; fi
fi

# Timing roots and app-to-app identity, including deliberate mismatches.
if [ -f test_codegen_identity.py ]; then
    if "$PYTHON" test_codegen_identity.py >"$OUTBASE/test_codegen_identity.log" 2>&1
    then
        if grep -q '^OK (skipped=' "$OUTBASE/test_codegen_identity.log"; then
            echo "SKIP test_codegen_identity.py (needs Arm GCC and objdump)"
        else echo "PASS test_codegen_identity.py"; fi
    else cat "$OUTBASE/test_codegen_identity.log"; echo "FAIL test_codegen_identity.py"; fail=1; fi
fi

# FeliCa DES tables / MAC vectors: checked-in headers vs a fresh generation, pure-Python DES vs FIPS known answers
# (tools/gen_felica_des.py --check; ratio independent, once).
if [ -f "$FW/tools/gen_felica_des.py" ]; then
    if "$PYTHON" "$FW/tools/gen_felica_des.py" --check >/dev/null; then echo "PASS gen_felica_des --check"
    else echo "FAIL gen_felica_des --check"; fail=1; fi
fi

# Tag-path cycle budget on the real ELFs (tools/m0sim, docs/clk-ratio-design.md
# §4, board-design.md §5): optional. RF2040_BUDGET_ELFS="<ratio>:<elf> ..."
# names the firmware builds to check; each ELF runs once per board
# (RF2040_BUDGET_BOARDS, default "both" asks check_budget.py to select
# every supported map independently for each ELF, including Zero-only 1.0.0).
# The variant is detected from each ELF: ntag / mf1 (RF2040_DEMO_TAG),
# felica (RF2040_DEMO_TAG_FELICA, m2c-felica-design.md §13 / §15.4),
# iso14b (RF2040_DEMO_TAG_14B, m2c-iso14b-design.md §13 / §15 S5) and
# iso15693 (RF2040_DEMO_TAG_15693, m2c-iso15693-design.md §13 / §15 S5;
# about 10 min per ELF and board at r10, 25 min at r25), e.g.
#   RF2040_BUDGET_ELFS="25:$PWD/build-tag25/rf2040.elf 10:$PWD/build-tag1569310/rf2040.elf"
# Reader-only ELFs are skipped (--skip-non-tag).
# An RF2040_APP ELF (build-app25 / build-app10, m3-design.md §12.3) has no
# demo entry: check_budget.py runs its app suite (every personality through
# rf_pers_start + rf_pers_run with the timer ISR injected, the switch bench,
# the switch matrix, the dispatcher chunk gap). A spec "<ratio>:<part>:<elf>"
# runs one part of it: a variant (ntag, mf1, felica, iso14b, iso15693) or
# benches / switch / matrix / gap, e.g.
#   RF2040_BUDGET_ELFS="10:gap:$PWD/build-app10/rf2040.elf"
# Runs only when tools/m0sim/check_budget.py exists and its Python deps
# (unicorn, capstone, pyelftools) import with M0SIM_PYTHON.
M0SIM_PYTHON=${M0SIM_PYTHON:-$PYTHON}
# M3-S7a (m3-design.md §2.4, §12.3, §15.15): RF2040_BUS=<profile> runs the m0sim stages under a core1 bus
# contention model (opt-in; unset = none, the pre-S7 model and the default gate's time):
#   s7        --xip always-miss --xip-contention 2 --apb-wait 4   (stress profile; sniff: its own per-access
#             always-miss + --xip-contention 2 --apb-wait 4)
#   core1     --xip core1 --apb-wait 4      (continuous core1 XIP, §15.18 release gate)
#   core1-sa  --xip core1-sa --apb-wait 4   (continuous core1 XIP on the 2-way set geometry)
#   apb4 / am2  the APB part / the XIP part of s7 alone
# (sniff has no core1 mode: core1 / core1-sa run its per-access always-miss with --xip-contention 1, the
# core1 models' bound: a core0 miss waits for at most the one core1 refill in flight; S7a review fix. The
# sniff polls make no APB access: check_sniff charges --apb-wait on its glue estimate, 4 TIMER reads per poll)
case ${RF2040_BUS:-none} in
    none) BUS_ARGS=""; SNIFF_BUS_ARGS="" ;;
    s7) BUS_ARGS="--xip always-miss --xip-contention 2 --apb-wait 4"; SNIFF_BUS_ARGS="--xip-contention 2 --apb-wait 4" ;;
    core1) BUS_ARGS="--xip core1 --apb-wait 4"; SNIFF_BUS_ARGS="--xip-contention 1 --apb-wait 4" ;;
    core1-sa) BUS_ARGS="--xip core1-sa --apb-wait 4"; SNIFF_BUS_ARGS="--xip-contention 1 --apb-wait 4" ;;
    apb4) BUS_ARGS="--apb-wait 4"; SNIFF_BUS_ARGS="--apb-wait 4" ;;
    am2) BUS_ARGS="--xip always-miss --xip-contention 2"; SNIFF_BUS_ARGS="--xip-contention 2" ;;
    *) echo "FAIL RF2040_BUS '$RF2040_BUS' (none, s7, core1, core1-sa, apb4, am2)"; exit 1 ;;
esac
[ -z "$BUS_ARGS" ] || echo "m0sim bus profile $RF2040_BUS: $BUS_ARGS (sniff: $SNIFF_BUS_ARGS)"
BUDGET_BOARDS=${RF2040_BUDGET_BOARDS:-both}
budget="$FW/tools/m0sim/check_budget.py"
if [ -z "${RF2040_BUDGET_ELFS:-}" ]; then
    echo "SKIP m0sim budget (set RF2040_BUDGET_ELFS=\"<ratio>:<elf> ...\")"
elif [ ! -f "$budget" ]; then
    echo "SKIP m0sim budget (tools/m0sim/check_budget.py not found)"
elif ! "$M0SIM_PYTHON" -c 'import unicorn, capstone, elftools' >/dev/null 2>&1; then
    echo "SKIP m0sim budget (unicorn/capstone/pyelftools not importable by $M0SIM_PYTHON)"
elif ! grep -q -e "'--board'" "$budget"; then
    # both boards are part of the contract: an m0sim without the option
    # cannot check the Zero pin map, so this is a failure, not a skip
    echo "FAIL m0sim budget (check_budget.py has no --board pico|zero option)"; fail=1
else
    # The model self-test first, once (as tools/m0sim/run_all.sh does): it
    # cross-checks the hand-written models against the real programs, e.g.
    # the 14B env meter (m0sim.py EnvMeter) word for word against pio_sim.py
    # running the rf_rx_env.pio words (env_meter_crosscheck), so a changed
    # PIO program cannot leave the ELF runs below passing on a stale model
    # (m2c-iso14b-design.md §15 "Review fixes" D-RF.3).
    rc=0
    "$M0SIM_PYTHON" "$budget" --selftest >"$OUTBASE/m0sim_selftest.log" 2>&1 || rc=$?
    case $rc in
        0) echo "PASS m0sim selftest" ;;
        3) echo "SKIP m0sim selftest (Python deps missing)" ;;
        *) cat "$OUTBASE/m0sim_selftest.log"; echo "FAIL m0sim selftest (exit $rc)"; fail=1 ;;
    esac
    # check_budget.py: <elf> --ratio R --board B (a ratio mismatch with the
    # ELF is an error); exit 0 pass, 1 violation, 2 setup error, 3 deps
    # missing. ELF paths: absolute (this script runs in tests/host).
    for spec in $RF2040_BUDGET_ELFS; do
        R=${spec%%:*}; elf=${spec#*:}
        part=""; partarg=""
        case "$elf" in
            /*) ;;
            *:*) part=${elf%%:*}; elf=${elf#*:} ;;
        esac
        case "$part" in
            "") ;;
            ntag|mf1|felica|iso14b|iso15693) partarg="--variant $part" ;;
            benches|switch|matrix|gap|carrier) partarg="--app-only $part" ;;
            *) echo "FAIL r$R m0sim budget (RF2040_BUDGET_ELFS part '$part': a variant or benches|switch|matrix|gap|carrier)"; fail=1; continue ;;
        esac
        if [ ! -f "$elf" ]; then echo "SKIP r$R m0sim budget ($elf not found)"; continue; fi
        for B in $BUDGET_BOARDS; do
            case "$B" in pico|zero|both) ;; *) echo "FAIL r$R m0sim budget (RF2040_BUDGET_BOARDS: pico, zero or both, got '$B')"; fail=1; continue ;; esac
            rc=0
            # shellcheck disable=SC2086
            "$M0SIM_PYTHON" "$budget" "$elf" --ratio "$R" --board "$B" --skip-non-tag $partarg $BUS_ARGS || rc=$?
            case $rc in
                0) echo "PASS r$R $B m0sim budget $elf${part:+ ($part)}" ;;
                3) echo "SKIP r$R $B m0sim budget (Python deps missing)" ;;
                *) echo "FAIL r$R $B m0sim budget $elf${part:+ ($part)} (exit $rc)"; fail=1 ;;
            esac
        done
    done
fi

# Reader-side carrier drive on the real ELFs (tools/m0sim/check_carrier.py,
# docs/board-design.md "Rev B6 pin map"). RF2040_CARRIER_ELFS="<ratio>:<elf>
# ..." names reader builds (felica, iso14b, iso15693, reader, and the M3 app,
# which links the reader engine: m3-design.md §15.8); unset, every
# existing build-{felica,iso14b,iso15693,reader,app}<R>/rf2040.elf of the
# RF2040_RATIOS is used (so it runs by default whenever the ELFs are built
# and M0SIM_PYTHON has the m0sim deps). Each runs rf_carrier_init +
# rf_field_on + ASK transfers through rf_engine_reader_xfer on BOTH boards
# and compares the per-NET pad waveforms (Pico vs Zero, against the
# intended per-count waveform, one store path for both levels). ~1 s per
# ELF. The only check of the engine's use of rf_carrier_hw.cc_ask
# (fwtest_carrier covers rf_carrier_init on the host).
carrier="$FW/tools/m0sim/check_carrier.py"
if [ -z "${RF2040_CARRIER_ELFS:-}" ]; then
    for R in $RATIOS; do
        for v in felica iso14b iso15693 reader app; do
            e="$(cd "$FW" && pwd)/build-$v$R/rf2040.elf"
            if [ -f "$e" ]; then RF2040_CARRIER_ELFS="${RF2040_CARRIER_ELFS:-} $R:$e"; fi
        done
    done
fi
if [ -z "${RF2040_CARRIER_ELFS:-}" ]; then
    echo "SKIP m0sim carrier (no build-{felica,iso14b,iso15693,reader,app}<R> ELF; or set RF2040_CARRIER_ELFS=\"<ratio>:<elf> ...\")"
elif [ ! -f "$carrier" ]; then
    echo "SKIP m0sim carrier (tools/m0sim/check_carrier.py not found)"
elif ! "$M0SIM_PYTHON" -c 'import unicorn, capstone, elftools' >/dev/null 2>&1; then
    echo "SKIP m0sim carrier (unicorn/capstone/pyelftools not importable by $M0SIM_PYTHON)"
else
    for spec in $RF2040_CARRIER_ELFS; do
        R=${spec%%:*}; elf=${spec#*:}
        if [ ! -f "$elf" ]; then echo "SKIP r$R m0sim carrier ($elf not found)"; continue; fi
        rc=0
        # shellcheck disable=SC2086
        "$M0SIM_PYTHON" "$carrier" "$elf" --ratio "$R" --board both $BUS_ARGS || rc=$?
        case $rc in
            0) echo "PASS r$R m0sim carrier $elf" ;;
            3) echo "SKIP r$R m0sim carrier (Python deps missing)" ;;
            *) echo "FAIL r$R m0sim carrier $elf (exit $rc)"; fail=1 ;;
        esac
    done
fi

# Carrier revision of the real ELFs (docs/c2-fix-contract.md §3 C3 / C5; tools/m0sim/m0sim.py carrier):
# the rf_carrier_id flash byte (B6 = 6, C2 = 2, C3 = 3, 1.0.0 = 4) and its consistency with the LED program, the
# info text's carrier=<name> and the LED frame buffer. RF2040_CARRIER_REV_ELFS="[<B6|C2|C3|1.0.0>:]<elf> ..."
# (absolute paths; the optional prefix is the carrier the ELF must be built for); unset, every existing
# build-app<R>/rf2040.elf of the RF2040_RATIOS is checked (any carrier). A pre-carrier ELF (no
# rf_carrier_id) passes with a warning (the carrier inferred from the LED program / CMakeCache).
if [ -z "${RF2040_CARRIER_REV_ELFS:-}" ]; then
    for R in $RATIOS; do
        e="$(cd "$FW" && pwd)/build-app$R/rf2040.elf"
        if [ -f "$e" ]; then RF2040_CARRIER_REV_ELFS="${RF2040_CARRIER_REV_ELFS:-} $e"; fi
    done
fi
if [ -z "${RF2040_CARRIER_REV_ELFS:-}" ]; then
    echo "SKIP m0sim carrier revision (no build-app<R> ELF; or set RF2040_CARRIER_REV_ELFS=\"[<B6|C2|C3|1.0.0>:]<elf> ...\")"
elif ! "$M0SIM_PYTHON" -c 'import unicorn, capstone, elftools' >/dev/null 2>&1; then
    echo "SKIP m0sim carrier revision (unicorn/capstone/pyelftools not importable by $M0SIM_PYTHON)"
else
    for spec in $RF2040_CARRIER_REV_ELFS; do
        want=""; elf=$spec
        case "$spec" in B6:*|C2:*|C3:*|1.0.0:*) want=${spec%%:*}; elf=${spec#*:} ;; esac
        if [ ! -f "$elf" ]; then echo "SKIP m0sim carrier revision ($elf not found)"; continue; fi
        rc=0
        # shellcheck disable=SC2086
        "$M0SIM_PYTHON" "$FW/tools/m0sim/m0sim.py" carrier "$elf" $want || rc=$?
        case $rc in
            0) echo "PASS m0sim carrier revision $elf${want:+ ($want)}" ;;
            *) echo "FAIL m0sim carrier revision $elf${want:+ ($want)} (exit $rc)"; fail=1 ;;
        esac
    done
fi

# Keep both carriers' results when checking the two named app images of a ratio.
app_log_dir() {
    dir=${1%/*}
    case "${dir##*/}" in
        build-c2-r"$2"|build-1.0.0-r"$2") echo "$OUTBASE/r$2/${dir##*/}" ;;
        *) echo "$OUTBASE/r$2" ;;
    esac
}

# Tag-on 14A sniff decode budget on the real app ELF (tools/m0sim/check_sniff.py, m3-design.md §8.2,
# M3-S6 D-S6.6 / D-S6.7). RF2040_SNIFF_ELFS="<ratio>:<elf> ..." names app builds; unset, every existing
# build-app<R>/rf2040.elf of the RF2040_RATIOS is used. The capture is the synthetic one this run's
# r<R>/test_sniff14a_dec writes (SNIFF_CAPTURE, 40 exchanges); the bench runs the ELF's decode path with
# every flash fetch missing (--xip always-miss): <= 435 clk per env word at ratio 25, <= 174 at 10, no
# overrun, the records equal to the capture. ~1-3 min per ELF.
sniffchk="$FW/tools/m0sim/check_sniff.py"
if [ -z "${RF2040_SNIFF_ELFS:-}" ]; then
    for R in $RATIOS; do
        e="$(cd "$FW" && pwd)/build-app$R/rf2040.elf"
        if [ -f "$e" ]; then RF2040_SNIFF_ELFS="${RF2040_SNIFF_ELFS:-} $R:$e"; fi
    done
fi
if [ -z "${RF2040_SNIFF_ELFS:-}" ]; then
    echo "SKIP m0sim sniff (no build-app<R> ELF; or set RF2040_SNIFF_ELFS=\"<ratio>:<elf> ...\")"
elif [ ! -f "$sniffchk" ]; then
    echo "SKIP m0sim sniff (tools/m0sim/check_sniff.py not found)"
elif ! "$M0SIM_PYTHON" -c 'import unicorn, capstone, elftools' >/dev/null 2>&1; then
    echo "SKIP m0sim sniff (unicorn/capstone/pyelftools not importable by $M0SIM_PYTHON)"
else
    if "$M0SIM_PYTHON" test_sniff_capture.py >"$OUTBASE/test_sniff_capture.log" 2>&1; then
        echo "PASS test_sniff_capture.py"
    else
        cat "$OUTBASE/test_sniff_capture.log"; echo "FAIL test_sniff_capture.py"; fail=1
    fi
    for spec in $RF2040_SNIFF_ELFS; do
        R=${spec%%:*}; elf=${spec#*:}
        gen="$OUTBASE/r$R/test_sniff14a_dec"
        logs=$(app_log_dir "$elf" "$R")
        mkdir -p "$logs"
        cap="$logs/sniff_capture.bin"
        if [ ! -f "$elf" ]; then echo "SKIP r$R m0sim sniff ($elf not found)"; continue; fi
        if [ ! -x "$gen" ]; then echo "SKIP r$R m0sim sniff (no r$R test_sniff14a_dec in this run)"; continue; fi
        if ! SNIFF_CAPTURE="$cap" "$gen" >"$logs/sniff_capture.log" 2>&1; then
            cat "$logs/sniff_capture.log"; echo "FAIL r$R m0sim sniff (capture)"; fail=1; continue
        fi
        rc=0
        # shellcheck disable=SC2086
        "$M0SIM_PYTHON" "$sniffchk" "$elf" "$cap" --ratio "$R" --xip always-miss $SNIFF_BUS_ARGS >"$logs/check_sniff.log" 2>&1 || rc=$?
        case $rc in
            0) tail -1 "$logs/check_sniff.log"; echo "PASS r$R m0sim sniff $elf" ;;
            3) echo "SKIP r$R m0sim sniff (Python deps missing)" ;;
            *) cat "$logs/check_sniff.log"; echo "FAIL r$R m0sim sniff $elf (exit $rc)"; fail=1 ;;
        esac
        # S7a review fix (m3-design.md §15.15 "Review fixes"): negative control of G3 and of -v: one bit of
        # capture frame 3 flipped must give exit 1 with "FAIL G3 record 3" (not an argparse error / a crash)
        if [ $rc -eq 0 ] && ! grep -q "^check_sniff: SKIP" "$logs/check_sniff.log"; then
            rc=0
            "$M0SIM_PYTHON" "$sniffchk" "$elf" "$cap" --ratio "$R" --xip always-miss --corrupt-frame 3 -v \
                >"$logs/check_sniff_neg.log" 2>&1 || rc=$?
            if [ $rc -eq 1 ] && grep -q "FAIL G3 record 3:" "$logs/check_sniff_neg.log" \
                    && grep -q "^  record 3:" "$logs/check_sniff_neg.log" \
                    && ! grep -q "Traceback" "$logs/check_sniff_neg.log"; then
                echo "PASS r$R m0sim sniff negative control (frame 3 corrupted -> G3 FAIL)"
            else
                cat "$logs/check_sniff_neg.log"
                echo "FAIL r$R m0sim sniff negative control: a corrupted frame did not FAIL G3 (exit $rc)"; fail=1
            fi
        fi
        # M3-S6 review fix: the documented decode-latency limit (m3-design.md §15.14 review fixes): back-to-back
        # card answers of 128 data bytes + CRC_A (12 READ-paced exchanges, FDT ~1236-1300/fc, 1300-3300/fc
        # gaps) stay inside the 4080-word guard before and after each poll (docs/sniff-r10.md)
        capl="$logs/sniff_capture_long.bin"
        if ! SNIFF_CAPTURE="$capl" SNIFF_CAPTURE_N=12 SNIFF_CAPTURE_BYTES=128 "$gen" >"$logs/sniff_capture_long.log" 2>&1; then
            cat "$logs/sniff_capture_long.log"; echo "FAIL r$R m0sim sniff long answers (capture)"; fail=1; continue
        fi
        rc=0
        # shellcheck disable=SC2086
        "$M0SIM_PYTHON" "$sniffchk" "$elf" "$capl" --ratio "$R" --xip always-miss $SNIFF_BUS_ARGS >"$logs/check_sniff_long.log" 2>&1 || rc=$?
        case $rc in
            0) tail -1 "$logs/check_sniff_long.log"; echo "PASS r$R m0sim sniff long answers $elf" ;;
            3) echo "SKIP r$R m0sim sniff long answers (Python deps missing)" ;;
            *) cat "$logs/check_sniff_long.log"; echo "FAIL r$R m0sim sniff long answers $elf (exit $rc)"; fail=1 ;;
        esac
    done
fi
# M3-S7a: reader binding decode time on the real app ELF (tools/m0sim/check_decode.py, m3-design.md §2.2
# "binding decode <= 5 ms at ratio 10, measured in S7", §15.15; M3-S8: the limit is the amended bound, 20 ms r10 /
# 8 ms r25, §15.18 S7a-3, §15.21). Opt-in: RF2040_DECODE_ELFS="<ratio>:<elf> ..."
# names app builds (no default: the §2.2 limit is an open issue, §15.15). The captures are the ones this run's
# binding fwtests wrote into RF_RD_CAPTURE_DIR (14A FAST_READ 64 / chatter, 14B longest / overflow, FeliCa
# 16-slot overflow, 15693 56-byte answer); each is replayed with the engine stubbed, the timer ISR injected and
# the result compared to the host's; then the tool's negative controls (--negative). Seconds per ELF.
decchk="$FW/tools/m0sim/check_decode.py"
if [ -z "${RF2040_DECODE_ELFS:-}" ]; then
    echo "SKIP m0sim decode (opt-in: RF2040_DECODE_ELFS=\"<ratio>:<elf> ...\")"
elif [ ! -f "$decchk" ]; then
    echo "SKIP m0sim decode (tools/m0sim/check_decode.py not found)"
elif ! "$M0SIM_PYTHON" -c 'import unicorn, capstone, elftools' >/dev/null 2>&1; then
    echo "SKIP m0sim decode (unicorn/capstone/pyelftools not importable by $M0SIM_PYTHON)"
else
    for spec in $RF2040_DECODE_ELFS; do
        R=${spec%%:*}; elf=${spec#*:}
        if [ ! -f "$elf" ]; then echo "SKIP r$R m0sim decode ($elf not found)"; continue; fi
        logs=$(app_log_dir "$elf" "$R")
        mkdir -p "$logs"
        if ! ls "$RF_RD_CAPTURE_DIR"/rd_*_r"$R".cap >/dev/null 2>&1; then
            echo "SKIP r$R m0sim decode (no r$R capture in $RF_RD_CAPTURE_DIR: run the binding fwtests)"; continue
        fi
        rc=0
        # shellcheck disable=SC2086
        "$M0SIM_PYTHON" "$decchk" "$elf" --ratio "$R" --caps "$RF_RD_CAPTURE_DIR" --board both $BUS_ARGS \
            >"$logs/check_decode.log" 2>&1 || rc=$?
        case $rc in
            0) tail -1 "$logs/check_decode.log"; echo "PASS r$R m0sim decode $elf" ;;
            3) echo "SKIP r$R m0sim decode (Python deps missing)" ;;
            *) cat "$logs/check_decode.log"; echo "FAIL r$R m0sim decode $elf (exit $rc)"; fail=1 ;;
        esac
        rc=0
        "$M0SIM_PYTHON" "$decchk" "$elf" --ratio "$R" --caps "$RF_RD_CAPTURE_DIR" --negative >"$logs/check_decode_neg.log" 2>&1 || rc=$?
        case $rc in
            0) echo "PASS r$R m0sim decode negative controls" ;;
            3) echo "SKIP r$R m0sim decode negative controls (Python deps missing)" ;;
            *) cat "$logs/check_decode_neg.log"; echo "FAIL r$R m0sim decode negative controls (exit $rc)"; fail=1 ;;
        esac
        # S7a review fix (m3-design.md §15.15 "Review fixes"): the controls themselves are live: with the result
        # or the descriptor comparison defeated (--defeat, the tool's test hook) --negative must exit 1, its
        # control 2 / 3 failing
        for d in result descriptor; do
            rc=0
            "$M0SIM_PYTHON" "$decchk" "$elf" --ratio "$R" --caps "$RF_RD_CAPTURE_DIR" --negative --defeat $d \
                >"$logs/check_decode_defeat_$d.log" 2>&1 || rc=$?
            case $d in result) k=2 ;; *) k=3 ;; esac
            if [ $rc -eq 1 ] && grep -q "^FAIL check_decode negative control $k:" "$logs/check_decode_defeat_$d.log"; then
                echo "PASS r$R m0sim decode negative control $k detects a defeated $d comparison"
            elif [ $rc -eq 3 ]; then
                echo "SKIP r$R m0sim decode defeated $d (Python deps missing)"
            else
                cat "$logs/check_decode_defeat_$d.log"
                echo "FAIL r$R m0sim decode: --negative with the $d comparison defeated did not fail control $k (exit $rc)"; fail=1
            fi
        done
    done
fi
exit $fail
