#!/bin/sh
# rf2040 build with split toolchain packages (Debian trixie).
#
# Toolchain layout relative to the repository root:
#   - arm-none-eabi gcc/binutils: Debian system packages.
#   - newlib + libstdc++ for arm-none-eabi: extracted from .debs obtained
#     with `apt-get download` (no root) into
#     tool/{newlib,newlib-dev,stdcpp-dev,stdcpp-lib}.
#   - cmake 4.5 / ninja 1.13: pip wheels.
#   - pico-sdk: pico-sdk/ in the repository root.
#   - .uf2 via tools/uf2conv.py (Microsoft UF2 utils, MIT).
#
# On a normal dev box (arm-none-eabi toolchain with newlib + picotool),
# none of the workaround flags below are needed: plain
#   cmake -B build -S . -DPICO_SDK_PATH=<sdk> && cmake --build build
# works with the stock CMakeLists.txt.
set -e
cd "$(dirname "$0")"

# All targets default to r25. Use RF2040_RATIOS=10 for r10, or
# RF2040_RATIOS="25 10" for both clocks with c2, 1.0.0 or all.
# Validate the entire list before creating any build directories.
check_ratios() {
  if [ "$#" -eq 0 ]; then echo "Expected at least one ratio" >&2; exit 2; fi
  for ratio do
    case "$ratio" in 10|25) ;; *) echo "Expected ratio 10 or 25, got $ratio" >&2; exit 2 ;; esac
  done
}

ratios=${RF2040_RATIOS:-25}
set -f  # split lists and CMake arguments without expanding globs such as -URF2040_*
# shellcheck disable=SC2086
check_ratios $ratios

# Carrier apps have independent CMake caches. The image name and the GPIO
# selection must always agree, even if a build directory is reused.
case "${1:-}" in
  c2|1.0.0)
    case "$1" in
      c2) carrier=C2; board=AUTO ;;
      1.0.0) carrier=1.0.0; board=ZERO ;;
    esac
    case "${RF2040_CMAKE_ARGS:-}" in
      *RF2040_CARRIER*|*RF2040_V1_0_0*|*RF2040_C3_LEDS*|*RF2040_BOARD*|*RF2040_SYS_PER_FC*|*RF2040_APP=*|*RF2040_APP:*|*RF2040_DEMO_*)
        echo "build.sh $1 selects the carrier, module and app. Set RF2040_RATIOS for clocks." >&2
        exit 2 ;;
    esac
    for r in $ratios; do
      dir="${RF2040_BUILD_ROOT:-.}/build-$1-r$r"
      # Reset project options only. An earlier experimental build may
      # have disabled RSSI, changed flash parking or set a different TX
      # pause. CMake restores defaults unless this invocation overrides them.
      RF2040_BUILD_DIR="$dir" RF2040_RATIOS="$r" \
        RF2040_CMAKE_ARGS="-URF2040_* ${RF2040_CMAKE_ARGS:-} -DRF2040_APP=ON -DRF2040_BOARD=$board -DRF2040_CARRIER=$carrier" \
        sh ./build.sh
      if [ "${RF2040_CONFIGURE_ONLY:-0}" != 1 ]; then
        image="$dir/rf2040-$1-r$r.uf2"
        python3 -B tools/check_uf2.py "$dir/rf2040.elf" "$dir/rf2040.uf2" --publish "$image"
        echo "Carrier $carrier, ratio $r: $image"
      fi
    done
    exit 0 ;;
  ""|all) ;;
  *) echo "usage: ./build.sh [c2|1.0.0|all]" >&2; exit 2 ;;
esac

# `./build.sh all`: every firmware variant at the requested clock ratios, each in its own
# build dir build-<variant><ratio> (reader, tag = NTAG215, mf1 = MF1 1K tag,
# felica = FeliCa reader, tagfelica = FeliCa Lite-S tag; docs/m2c-felica-design.md
# §12; iso14b = ISO 14443B reader, tag14b = 14B CHINA_II tag; docs/m2c-iso14b-design.md
# §12; iso15693 = ISO 15693 reader, tag15693 = 15693 generic SLIX-like tag;
# docs/m2c-iso15693-design.md §12; app = the M3 runtime image, every personality and host, dual core,
# docs/m3-design.md §11.1; applock = the same image with the §4.1 rule 3 build fallback
# RF_APP_FLASH_PARK=0, the SDK multicore_lockout victim instead of the cooperative park, M3-S2 review fix). RF2040_VARIANTS / RF2040_RATIOS narrow the set; RF2040_CMAKE_ARGS is
# applied before each variant's options. Each variant passes EVERY demo option
# (ON or OFF): CMake keeps option() values in the cache, so a variant that only
# turned its own options on would inherit a stale ON from an earlier run. A
# -DRF2040_DEMO_* in RF2040_CMAKE_ARGS would select the image of all the dirs
# at once: refused here (review fix, m2c-felica-design.md §15.5).
#
# Codegen identity (docs/m3-design.md §12.3, review fix S1 finding 15): `all` refuses to run without a
# baseline unless the skip is explicit: RF2040_CODEGEN_BASE=<baseline firmware root> (build it with
# `sh tools/codegen_baseline.sh <dir>`), or RF2040_CODEGEN_SKIP=1 (then every variant prints a SKIPPED
# line and `all` ends with one). A single-directory build without either warns on stderr.
if [ "${1:-}" = "all" ]; then
  case " ${RF2040_CMAKE_ARGS:-} " in
    *RF2040_DEMO_*|*RF2040_APP*|*RF2040_SYS_PER_FC*)
      echo "build.sh all: use RF2040_VARIANTS and RF2040_RATIOS to select the image and clock" >&2; exit 2 ;;
  esac
  if [ -z "${RF2040_CODEGEN_BASE:-}" ] && [ "${RF2040_CODEGEN_SKIP:-}" != 1 ]; then
    echo "build.sh all: no codegen-identity baseline (docs/m3-design.md §12.3)." >&2
    echo "  build one:  sh tools/codegen_baseline.sh <empty dir>   (1.0.0, both ratios)" >&2
    echo "  then:       RF2040_CODEGEN_BASE=<dir>/firmware ./build.sh all" >&2
    echo "  or skip it explicitly: RF2040_CODEGEN_SKIP=1 ./build.sh all" >&2
    exit 2
  fi
  if [ -n "${RF2040_CODEGEN_BASE:-}" ] && [ ! -d "$RF2040_CODEGEN_BASE" ]; then
    echo "build.sh all: RF2040_CODEGEN_BASE=$RF2040_CODEGEN_BASE is not a directory" >&2
    exit 2
  fi
  for v in ${RF2040_VARIANTS:-reader tag mf1 felica tagfelica iso14b tag14b iso15693 tag15693 app applock}; do
    case "$v" in
      reader)    va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      tag)       va="-DRF2040_DEMO_TAG=ON  -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      mf1)       va="-DRF2040_DEMO_TAG=ON  -DRF2040_DEMO_TAG_MF1=ON  -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      felica)    va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=ON  -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      tagfelica) va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=ON  -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      iso14b)    va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=ON  -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      tag14b)    va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=ON  -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      iso15693)  va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=ON  -DRF2040_DEMO_TAG_15693=OFF" ;;
      tag15693)  va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=ON" ;;
      app|applock) va="-DRF2040_DEMO_TAG=OFF -DRF2040_DEMO_TAG_MF1=OFF -DRF2040_DEMO_FELICA=OFF -DRF2040_DEMO_TAG_FELICA=OFF -DRF2040_DEMO_14B=OFF -DRF2040_DEMO_TAG_14B=OFF -DRF2040_DEMO_15693=OFF -DRF2040_DEMO_TAG_15693=OFF" ;;
      *) echo "build.sh: unknown variant '$v'" >&2; exit 2 ;;
    esac
    # RF2040_APP / RF2040_APP_FLASH_PARK are cached like the demo options: every variant passes them.
    case "$v" in
      app)     va="$va -DRF2040_APP=ON -DRF2040_APP_FLASH_PARK=1" ;;
      applock) va="$va -DRF2040_APP=ON -DRF2040_APP_FLASH_PARK=0" ;;
      *)       va="$va -DRF2040_APP=OFF -DRF2040_APP_FLASH_PARK=1" ;;
    esac
    for r in $ratios; do
      dir="${RF2040_BUILD_ROOT:-.}/build-$v$r"
      echo "=== build.sh: $v ratio $r -> $dir ==="
      RF2040_BUILD_DIR="$dir" RF2040_RATIOS="$r" \
        RF2040_CMAKE_ARGS="-URF2040_* ${RF2040_CMAKE_ARGS:-} $va" sh ./build.sh
    done
  done
  if [ -n "${RF2040_CODEGEN_BASE:-}" ]; then
    echo "build.sh all: codegen identity checked against $RF2040_CODEGEN_BASE"
  else
    echo "build.sh all: codegen identity SKIPPED (RF2040_CODEGEN_SKIP=1)"
  fi
  exit 0
fi

# Project-specific overrides keep a globally configured SDK from changing builds.
root=$(cd .. && pwd)
PICO_SDK_PATH=${RF2040_PICO_SDK_PATH:-$root/pico-sdk}
RF2040_TOOL_ROOT=${RF2040_TOOL_ROOT:-$root/tool}
# pip may install cmake and ninja alongside the current interpreter, off PATH.
if [ -z "${PYBIN:-}" ] && ! (command -v cmake && command -v ninja) >/dev/null; then
  PYBIN=$(python3 -c 'import sysconfig; print(sysconfig.get_path("scripts"))')
fi
if [ -n "${PYBIN:-}" ]; then export PATH="$PYBIN:$PATH"; fi

ARCH="-mcpu=cortex-m0plus -mthumb -mfloat-abi=soft -ftls-model=local-exec"
CXXROOT=$RF2040_TOOL_ROOT/stdcpp-dev/usr/include/newlib/c++/14.2.1

B=${RF2040_BUILD_DIR:-${RF2040_BUILD_ROOT:-.}/build}   # separate dirs allow parallel builds
# Extra configure options, e.g. RF2040_CMAKE_ARGS="-DRF2040_DEMO_TAG=ON".
# Native arcade readers: RF2040_CMAKE_ARGS="-DRF2040_ARCADE=ON" ./build.sh c2 (or 1.0.0).
# Opt-in Aime: RF2040_CMAKE_ARGS="-DRF2040_APP=ON -DRF2040_AIME_CMD=ON".
# Pass OFF before overrides so a later default build cannot inherit ON from the cache.
# Reader console commands (docs/reader-console.md) default ON; opt out with -DRF2040_READER_CMD=OFF (the
# default is passed first for the same reason).
# A single build directory holds one clock. Set it on every invocation so a
# previous r10 configure cannot silently change the default. Keep supporting
# direct -D overrides used by existing single-directory build scripts.
# shellcheck disable=SC2086
set -- $ratios
if [ "$#" -ne 1 ]; then
  echo 'build.sh: for multiple RF2040_RATIOS use c2, 1.0.0 or all' >&2
  exit 2
fi
case "${RF2040_CMAKE_ARGS:-}" in
  *RF2040_SYS_PER_FC*)
    if [ -n "${RF2040_RATIOS:-}" ]; then
      echo 'build.sh: set either RF2040_RATIOS or -DRF2040_SYS_PER_FC, not both' >&2
      exit 2
    fi ;;
  *) RF2040_CMAKE_ARGS="${RF2040_CMAKE_ARGS:-} -DRF2040_SYS_PER_FC=$1" ;;
esac
# shellcheck disable=SC2086
cmake -B "$B" -S . -G Ninja \
  -DPICO_SDK_PATH="$PICO_SDK_PATH" \
  -DPICO_BOARD=pico \
  -DRF2040_CARRIER= -DRF2040_C3_LEDS=OFF -DRF2040_V1_0_0=OFF \
  -DRF2040_ARCADE=OFF -DRF2040_AIME_CMD=OFF \
  -DRF2040_READER_CMD=ON \
  -DCMAKE_EXE_LINKER_FLAGS="-L$RF2040_TOOL_ROOT/newlib/usr/lib/arm-none-eabi/newlib/thumb/v6-m/nofp -L$RF2040_TOOL_ROOT/stdcpp-lib/usr/lib/arm-none-eabi/newlib/thumb/v6-m/nofp" \
  -DCMAKE_C_FLAGS="$ARCH -isystem $RF2040_TOOL_ROOT/newlib-dev/usr/include/newlib" \
  -DCMAKE_CXX_FLAGS="$ARCH -isystem $RF2040_TOOL_ROOT/newlib-dev/usr/include/newlib -isystem $CXXROOT -isystem $CXXROOT/arm-none-eabi/thumb/v6-m/nofp" \
  ${RF2040_CMAKE_ARGS:-}
set +f

# RF2040_CONFIGURE_ONLY=1: stop after the configure step (tests/cmake_carrier_matrix.sh)
if [ "${RF2040_CONFIGURE_ONLY:-0}" = 1 ]; then exit 0; fi
cmake --build "$B"

# Use the actual compiler definitions. CMake accepts e.g. YES and 1
# as true and does not necessarily write a BOOL=ON cache entry.
if [ ! -s "$B/compile_commands.json" ]; then
  echo "build.sh: missing $B/compile_commands.json for variant selection" >&2
  exit 1
fi
firmware_defines() {
  grep -Fq -- "-D$1 " "$B/compile_commands.json"
}

# Tag-path guard (m2b-design §10): the SRAM-resident RX/TX path must never
# call into flash or a division helper. Roots absent in this build variant
# (reader-only, no MF1) are skipped. on_select/on_deselect are the NTAG
# personality hooks (static, RF_RAMFUNC); the MF1 ones are listed by name.
python3 tools/check_ramfunc.py "$B/rf2040.elf" --optional-roots \
  rf_tag_engine_run iso14a_picc_prepare iso14a_picc_prepare_fast \
  iso14a_picc_commit rf_engine_reader_xfer \
  mf1_emul_on_raw mf1_emul_on_select mf1_emul_on_deselect \
  on_select on_deselect
# Strict pass: the roots this variant MUST contain (a missing one fails, so
# a renamed hook cannot silently drop out of the check). The tag engine
# answers through iso14a_picc_prepare_fast / _prepare / _commit (the one-shot
# iso14a_picc_rx is host-only and gc'd from the firmware).
PICC_ROOTS="iso14a_picc_prepare iso14a_picc_prepare_fast iso14a_picc_commit"
# FeliCa tag (m2c-felica-design §2.3, §15 S4): the engine loop and every SRAM
# entry point of its timed path; felica_tag_engine_process() is the one
# documented flash boundary (felica_process, after the command end).
FELICA_TAG_ROOTS="felica_tag_engine_run rf_tag_tx_felica_at felica_tag_dec_start \
  felica_tag_dec_step felica_tag_dec_idle felica_tag_dec_result felica_picc_halves \
  felica_des3_core rf_tag_rx_level"
# ISO 14443B tag (m2c-iso14b-design §12, §15 S4): the engine loop and every SRAM entry point of its
# timed path; the CHINA_II on_frame hook (iso14b_china2_frame, called through the card's function
# pointer from iso14b_picc_prepare) may live in flash: the documented --flash-ok boundary.
ISO14B_TAG_ROOTS="iso14b_tag_engine_run rf_tag_tx_chip_at iso14b_tag_dec_start iso14b_tag_dec_edge \
  iso14b_tag_dec_idle iso14b_tag_dec_result iso14b_env_acc_init iso14b_env_acc_step iso14b_picc_chips \
  iso14b_picc_prepare iso14b_picc_commit iso14b_picc_reset iso14b_crc_append iso14b_crc_ok \
  rf_tag_env_rx_start rf_tag_env_rx_pop rf_tag_env_rx_overrun rf_tag_chip_session_start rf_tag_rx_level"
# ISO 15693 tag (m2c-iso15693-design §12, §15 S4): the engine loop and every SRAM entry point of its timed
# path (decoder incl. the O-S1.11 err_fall, VICC prepare / commit / EOF variants / reset / frame_error, the
# parser, slot and mask helpers, AFI, the 16/fc chip encoder and HAL, the reused 14B CRC). The card's
# on_custom hook is called through a pointer (none in the generic card): check_ramfunc only notes it.
ISO15693_TAG_ROOTS="iso15693_tag_engine_run rf_tag_tx_chip16_at iso15693_tag_dec_start iso15693_tag_dec_edge \
  iso15693_tag_dec_idle iso15693_tag_dec_result iso15693_tag_dec_err_fall iso15693_vicc_chips \
  iso15693_vicc_prepare iso15693_vicc_commit iso15693_vicc_prepare_eof iso15693_vicc_commit_eof \
  iso15693_vicc_reset iso15693_vicc_frame_error iso15693_parse_req iso15693_inv_slot iso15693_mask_match \
  iso15693_afi_match iso14b_crc_append iso14b_crc_ok rf_tag_env_rx_start rf_tag_env_rx_pop \
  rf_tag_env_rx_overrun rf_tag_chip_session_start rf_tag_rx_level"
if firmware_defines RF2040_APP=1; then
  # M3 app (docs/m3-design.md §11.1): every personality in one image, so check_ramfunc runs once per
  # personality with that personality's documented flash boundaries only, then the host roots.
  python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_tag_engine_run $PICC_ROOTS \
    mf1_emul_on_raw mf1_emul_on_select mf1_emul_on_deselect on_select on_deselect
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --flash-ok felica_tag_engine_process $FELICA_TAG_ROOTS
  # Indirect callbacks and deferred target replies are separate roots.
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --no-flash-data tg_deselect \
    rf_tag_engine_send felica_tag_engine_send pn532_target_felica_frame_at
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --flash-ok iso14b_china2_frame $ISO14B_TAG_ROOTS
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --flash-ok on_custom $ISO15693_TAG_ROOTS
  python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_engine_reader_xfer iso14b_env_events
  # M3-S6 review fix: the tag-on sniff meters' back-to-back enable (src/hal/capture.c) runs from SRAM with
  # no flash literal (an XIP miss between its two stores skews the channels' common time base).
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --no-flash-data rf_sniff_meters_start
  # Check the linked image, including a rebuild in a previously enabled directory. Read the
  # effective definition so all CMake true values (ON, 1, YES, ...) work.
  if firmware_defines RF2040_AIME_CMD=1; then
    arm-none-eabi-nm "$B/rf2040.elf" | grep -q ' T aime_cmd_handle$' || {
      echo "build.sh: enabled app is missing aime_cmd_handle" >&2; exit 1
    }
  elif arm-none-eabi-nm "$B/rf2040.elf" | grep -Eq ' [[:alpha:]] ([[:alnum:]_]*_)?aime(_|$)'; then
    echo "build.sh: default app contains Aime symbols" >&2; exit 1
  fi
  if firmware_defines RF2040_ARCADE=1; then
    for symbol in arc_acio arc_taiko arc_feed arc_tick; do
      arm-none-eabi-nm "$B/rf2040.elf" | grep -q " T ${symbol}$" || {
        echo "build.sh: enabled arcade app is missing $symbol" >&2; exit 1
      }
    done
  elif arm-none-eabi-nm "$B/rf2040.elf" | grep -Eq ' [[:alpha:]] arc_(acio|taiko|tick|feed)$'; then
    echo "build.sh: default app contains arcade symbols" >&2; exit 1
  fi
  # The same for the reader console commands (docs/reader-console.md; default ON).
  if firmware_defines RF2040_READER_CMD=1; then
    arm-none-eabi-nm "$B/rf2040.elf" | grep -q ' T reader_cmd_step$' || {
      echo "build.sh: enabled app is missing reader_cmd_step" >&2; exit 1
    }
  elif arm-none-eabi-nm "$B/rf2040.elf" | grep -Eq ' [[:alpha:]] reader_(cmd|crc16)'; then
    echo "build.sh: app built with RF2040_READER_CMD=OFF contains reader_cmd symbols" >&2; exit 1
  fi
  # Host roots (§12.3): what core1's ISRs and the status / mailbox paths run. The I2C slave ISR, its
  # service and the regmap's ISR entry points are strict roots since M3-S3 (below); so is
  # host_link_i2c_note (M3-S4, SRAM: the I2C lock note the slave service calls; strict since the S3 + S4
  # merge, §15.12). The flash park (M3-S2, §4.1 rule 3) is a strict root with no --flash-ok: nothing it
  # reaches may lie in flash (the park loop's service is an indirect call, noted). The flash-op callback
  # (§4.1 rule 1) is strict too except for ONE documented boundary (§15.9 D-S2.1): the SDK's own
  # flash_range_erase / flash_range_program call hard_assertion_failure (flash, noreturn) when
  # offs + count > PICO_FLASH_SIZE_BYTES; rf_flash.c's gate refuses every such op before the callback,
  # so that call is dead (and would stop core0 either way).
  python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_status_get rf_status_busy_early \
    rf_log_drain rf_log_port_byte rf_core1_tick rf_core1_tick_isr rf_mb_req_push rf_mb_abort_upto rf_mb_next_seq
  # --no-flash-data (M3-S2 review fix): XIP is off while these run, so a literal pointing into any XIP
  # alias (a const table, a flash function pointer) FAILS instead of warning; the one documented exception
  # is the SDK's flash_init_boot2_copyout (a biased SRAM address and the boot2 source it reads before XIP
  # goes off). M3-S3: the I2C slave ISR / service roots run in the park loop with XIP off, so they get the
  # same flags (strict, no --flash-ok, --no-flash-data), with every rm_isr_* entry and rf_log_isr_note.
  # RF_APP_FLASH_PARK (CMake RF2040_APP_FLASH_PARK; 0 = the multicore_lockout fallback, variant applock):
  # the park roots exist only with 1; with 0 core1's SIO_IRQ_PROC1 handler is the SDK's
  # multicore_lockout_handler, a strict root and a core1 ISR root instead (review fix).
  if firmware_defines RF_APP_FLASH_PARK=0; then
    python3 tools/check_ramfunc.py "$B/rf2040.elf" --no-flash-data multicore_lockout_handler
    C1_ISR="--isr-root rf_core1_tick_isr --isr-root rf_core1_tick --isr-root multicore_lockout_handler \
--isr-root rf_i2c_slave_isr --isr-root rf_i2c_slave_service"
    if arm-none-eabi-nm "$B/rf2040.elf" | grep -q ' rf_flash_park_isr$'; then
      echo "build.sh: RF_APP_FLASH_PARK=0 build contains rf_flash_park_isr" >&2; exit 1
    fi
  else
    python3 tools/check_ramfunc.py "$B/rf2040.elf" --no-flash-data rf_flash_park_isr rf_flash_park_loop
    C1_ISR=""
  fi
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --no-flash-data --flash-data-ok flash_init_boot2_copyout \
    --flash-ok hard_assertion_failure rf_flash_op_cb
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --no-flash-data rf_i2c_slave_isr rf_i2c_slave_service \
    rm_isr_start rm_isr_restart rm_isr_write_byte rm_isr_read_byte rm_isr_stop rf_log_isr_note \
    host_link_i2c_note
  # M3-S8 (docs/m3-design.md §15.21): the app's SRAM moves (RF_APP_RAMFUNC; the `moved` lines of
  # tools/codegen_roots.txt) must be SRAM functions of this image (--placed: not walked, they may call flash)
  # and core1 must not reach them (--forbid: core0's RF / decode code)
  S8_MOVED=$(sed 's/#.*//' tools/codegen_roots.txt | awk '$1 == "moved" { print $2 }')
  if [ -z "$S8_MOVED" ]; then echo "build.sh: no 'moved' line in tools/codegen_roots.txt" >&2; exit 1; fi
  # The app-specific 14A decoder and the inter-engine chunk wrapper
  # also need low-latency code placement. Both may call into flash.
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --placed "rf_rx14a_decode,rf_pers_run,$(echo $S8_MOVED | tr ' ' ',')"
  # shellcheck disable=SC2086
  python3 tools/check_core1_calls.py "$B/rf2040.elf" $C1_ISR $(printf -- '--forbid %s ' $S8_MOVED rf_rx14a_decode rf_pers_run iso14b_env_events)
  python3 tools/check_sram_budget.py "$B/rf2040.elf"
  python3 tools/check_flash_end.py "$B/rf2040.elf"
  # M3-S7b (§12.3 "Stacks", O-10; §1.3): static worst-case stack depth per core with the declared indirect
  # edges and core1's ISR nesting (core0 <= 4 KB SCRATCH_Y, core1 <= 8 KB; fails on an unknown edge), and
  # the PIO instruction budget of the image (PIO0 25/32, PIO1 31/32 at the contract's placement)
  python3 tools/stack_depth.py "$B/rf2040.elf" --config tools/stack_depth_app.cfg
  python3 tools/check_pio_budget.py "$B/rf2040.elf"
elif firmware_defines RF2040_DEMO_TAG_15693=1; then
  python3 tools/check_ramfunc.py "$B/rf2040.elf" $ISO15693_TAG_ROOTS
elif firmware_defines RF2040_DEMO_15693=1; then
  python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_engine_reader_xfer
elif firmware_defines RF2040_DEMO_TAG_14B=1; then
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --flash-ok iso14b_china2_frame $ISO14B_TAG_ROOTS
elif firmware_defines RF2040_DEMO_14B=1; then
  python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_engine_reader_xfer iso14b_env_events
elif firmware_defines RF2040_DEMO_TAG_FELICA=1; then
  python3 tools/check_ramfunc.py "$B/rf2040.elf" --flash-ok felica_tag_engine_process \
    $FELICA_TAG_ROOTS
elif firmware_defines RF2040_DEMO_FELICA=1; then
  python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_engine_reader_xfer
elif firmware_defines RF2040_DEMO_TAG=1; then
  if firmware_defines RF2040_DEMO_TAG_MF1=1; then
    python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_tag_engine_run $PICC_ROOTS \
      mf1_emul_on_raw mf1_emul_on_select mf1_emul_on_deselect
  else
    python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_tag_engine_run $PICC_ROOTS \
      on_select on_deselect
  fi
else
  python3 tools/check_ramfunc.py "$B/rf2040.elf" rf_engine_reader_xfer
fi

# Codegen identity (docs/m3-design.md §12.3): the timed functions of this build vs a baseline build of
# the same variant and ratio (the app vs the reader demo: neither has a demo definition) when
# RF2040_CODEGEN_BASE names the baseline firmware root (its build-<variant><ratio> dirs, e.g. a 1.0.0
# checkout built with `sh tools/codegen_baseline.sh <dir>`). Without it: SKIPPED with RF2040_CODEGEN_SKIP=1,
# else a warning on stderr (`all` refuses to start without one or the other, review fix S1 finding 15).
if [ -n "${RF2040_CODEGEN_BASE:-}" ]; then
  bn=$(basename "$B")
  case "$bn" in
    build-c2-r*|build-1.0.0-r*) bb="build-reader${bn##*-r}" ;;
    build-applock*) bb="build-reader${bn#build-applock}" ;;
    build-app*)     bb="build-reader${bn#build-app}" ;;
    *)              bb="$bn" ;;
  esac
  python3 tools/check_codegen_identity.py "$RF2040_CODEGEN_BASE/$bb" "$B"
  # M3-S8 (docs/m3-design.md §15.21): the `moved` directive's negative controls (an edited moved function, an
  # undeclared move, a stale list, an edited moved switch table must each FAIL) on a scratch copy of the app objects
  if firmware_defines RF2040_APP=1; then
    python3 tools/check_codegen_moved_neg.py "$RF2040_CODEGEN_BASE/$bb" "$B"
  fi
elif [ "${RF2040_CODEGEN_SKIP:-}" = 1 ]; then
  echo "check_codegen_identity: SKIPPED (RF2040_CODEGEN_SKIP=1)"
else
  echo "WARNING: check_codegen_identity NOT RUN: RF2040_CODEGEN_BASE not set (docs/m3-design.md §12.3;" >&2
  echo "  sh tools/codegen_baseline.sh <dir> builds the baseline; RF2040_CODEGEN_SKIP=1 silences this)" >&2
fi

echo
echo "$B/rf2040.uf2 ready (BOOTSEL flash)."
