# rf2040 firmware — RP2040 software-defined NFC tool
# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(rf2040 C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

pico_sdk_init()

# Reproducibility guard: the HAL relies on pico-sdk 2.3.1 behavior.
if(PICO_SDK_VERSION_STRING VERSION_LESS 2.3.1)
    message(FATAL_ERROR
        "rf2040 needs pico-sdk >= 2.3.1 (found ${PICO_SDK_VERSION_STRING})")
elseif(NOT PICO_SDK_VERSION_STRING VERSION_EQUAL 2.3.1)
    message(WARNING
        "rf2040 is validated on pico-sdk 2.3.1 (found ${PICO_SDK_VERSION_STRING}); re-run T1")
endif()

# ---- Clock ratio (docs/clk-ratio-design.md §1) ----
# clk_sys = RF2040_SYS_PER_FC x fc (13.56 MHz): 25 -> 339 MHz (default),
# 10 -> 135.6 MHz. ONE global definition, set before any target is created,
# so every target sees the same RF_SYS_PER_FC (src/engine/rf_ratio.h): the
# firmware, the pure modules, and the generated PIO headers' c-sdk blocks
# (compiled inside rf2040). Use a separate build dir per ratio, e.g.
#   RF2040_BUILD_DIR=build10 RF2040_RATIOS=10 ./build.sh
set(RF2040_SYS_PER_FC 25 CACHE STRING "clk_sys / fc: 25 (339 MHz, default) or 10 (135.6 MHz, opt-in)")
set_property(CACHE RF2040_SYS_PER_FC PROPERTY STRINGS 25 10)
if(NOT RF2040_SYS_PER_FC STREQUAL "25" AND NOT RF2040_SYS_PER_FC STREQUAL "10")
    message(FATAL_ERROR
        "RF2040_SYS_PER_FC must be 25 (339 MHz) or 10 (135.6 MHz), got '${RF2040_SYS_PER_FC}'")
endif()
add_compile_definitions(RF_SYS_PER_FC=${RF2040_SYS_PER_FC})
math(EXPR RF2040_SYSCLK_KHZ "13560 * ${RF2040_SYS_PER_FC}")
message(STATUS "rf2040: clk_sys = 13.56 MHz x ${RF2040_SYS_PER_FC} = ${RF2040_SYSCLK_KHZ} kHz")

# ---- Board (docs/board-design.md §1) ----
# One image serves a Pico-layout board and a Waveshare RP2040-Zero on the
# Rev B shield; the board is identified at boot from GP2 + GP7. AUTO
# (default) trusts them; PICO / ZERO force the board (the GP2/GP7 samples are
# still taken and printed: bench aid, e.g. a bare Zero without the shield
# reads as Pico).
set(RF2040_BOARD AUTO CACHE STRING "Board: AUTO (GP2 + GP7 at boot), PICO or ZERO (forced)")
set_property(CACHE RF2040_BOARD PROPERTY STRINGS AUTO PICO ZERO)
if(RF2040_BOARD STREQUAL "AUTO")
    set(RF2040_BOARD_FORCED -1)
elseif(RF2040_BOARD STREQUAL "PICO")
    set(RF2040_BOARD_FORCED 0)
elseif(RF2040_BOARD STREQUAL "ZERO")
    set(RF2040_BOARD_FORCED 1)
else()
    message(FATAL_ERROR
        "RF2040_BOARD must be AUTO, PICO or ZERO, got '${RF2040_BOARD}'")
endif()
message(STATUS "rf2040: board ${RF2040_BOARD} (RF2040_BOARD_FORCED=${RF2040_BOARD_FORCED})")

set(RF2040_SOURCES
    src/app/main.c
    src/board/rf_board.c        # board tables + ID decision (pure C)
    src/board/rf_tx.c           # C2 reader drive and ASK profiles
    src/board/rf_board_derive.c # board-derived HAL pin state (pure C)
    src/board/rf_led_budget.c   # LED frame + current budget scaling (pure C)
    src/hal/board_hw.c          # board ID from GP2 + GP7 (first thing in main)
    src/hal/clock.c
    src/hal/carrier.c
    src/hal/metronome.c
    src/hal/dac.c
    src/hal/modulate.c
    src/hal/leds.c
    src/hal/status_led.c
    src/hal/host_detect.c      # FR-HOST-1 auto-detect (replaces strap.c)
    src/hal/capture.c          # M1: PIO + DMA capture (BEH-CAP-1/2)
    src/engine/rf_types.c      # M1: shared types (pure C)
    src/engine/rx_decode.c     # M1: periods -> 14A bits (pure C)
    src/engine/engine.c        # M1: paced TX + timed RX window (SRAM)
    src/proto/iso14a.c         # M1: 14A codec (pure C)
    src/proto/iso14a_reader.c  # M1: REQA/WUPA transceive
    src/proto/host_select.c    # FR-HOST-1 detection logic (pure C)
    src/engine/tag_rx_decode.c # M2a: tag RX Miller decode (pure C, RAMFUNC)
    src/proto/iso14a_picc.c    # M2a: PICC state machine (pure C, RAMFUNC)
    src/proto/ntag21x.c        # M2a: NTAG213/215/216 personality (pure C)
    src/proto/iso14a_pcd.c     # M2a: reader logic (pure C)
    src/hal/tag.c              # M2a: tag front end (SRAM)
    src/engine/tag_engine.c    # M2a: tag listen/answer loop (SRAM)
    src/app/demo14a.c          # M2a: reader / tag demos (+ M2b MF1)
    src/mf1/crypto1.c          # M2b: crypto1 cipher (pure C, RAMFUNC)
    src/mf1/mf1_frame.c        # M2b: encrypted framing (pure C, RAMFUNC)
    src/mf1/mf1_card.c         # M2b: MF1 card model (pure C, RAMFUNC)
    src/mf1/mf1_emul.c         # M2b: MF1 tag personality (pure C, RAMFUNC)
    src/mf1/mf1_reader.c       # M2b: MF1 reader transactions (pure C)
    src/mf1/mf1_dict.c         # M2b: dictionary key check (pure C)
    src/felica/felica_frame.c  # M2c: FeliCa constants, CRC, framing (pure C, RAMFUNC)
    src/felica/felica_codec.c  # M2c: FeliCa air codec (pure C, tag path RAMFUNC)
    src/felica/felica_mac.c    # M2c: FeliCa Lite-S MAC / 3DES (pure C, des3 core RAMFUNC)
    src/felica/felica_card.c   # M2c: FeliCa Lite-S card image + command handler (pure C)
    src/felica/felica_cmd.c    # M2c: FeliCa command builders / parsers (pure C)
    src/felica/felica_pcd.c    # M2c: FeliCa reader transactions over a transport (pure C)
    src/engine/rf_thresh_search.c # M2c: threshold binary search (pure C)
    src/hal/rf_thresh.c        # M2c: threshold calibration probes (flash)
    src/felica/felica_reader_rf.c # M2c: FeliCa reader binding over the engine (flash)
    src/engine/felica_tag_engine.c # M2c: FeliCa tag listen/answer loop (SRAM)
    src/app/demo_felica.c      # M2c: FeliCa reader / tag demos (flash)
    src/iso14b/iso14b_codec.c  # M2c: ISO 14443B PHY codec (pure C, tag path RAMFUNC)
    src/iso14b/iso14b_frame.c  # M2c: 14B constants, CRC_B (pure C, CRC RAMFUNC)
    src/iso14b/iso14b_cmd.c    # M2c: 14B command builders / parsers (pure C, tag parsers RAMFUNC)
    src/iso14b/iso14b_picc.c   # M2c: 14B PICC state machine (pure C, prepare/commit RAMFUNC)
    src/iso14b/iso14b_china2.c # M2c: CHINA_II personality + generic card (pure C)
    src/iso14b/iso14b_pcd.c    # M2c: 14B reader transactions over a transport (pure C)
    src/iso14b/iso14b_reader_rf.c # M2c: 14B reader binding over the engine (flash)
    src/engine/iso14b_tag_engine.c # M2c: 14B tag listen/answer loop (SRAM)
    src/app/demo_14b.c         # M2c: 14B reader / tag demos (flash)
    src/iso15693/iso15693_codec.c   # M2c: ISO 15693 PHY codec (pure C, tag path RAMFUNC)
    src/iso15693/iso15693_frame.c   # M2c: 15693 constants, AFI / UID helpers (pure C, AFI RAMFUNC)
    src/iso15693/iso15693_cmd.c     # M2c: 15693 request parser / builders (pure C, tag parsers RAMFUNC)
    src/iso15693/iso15693_vicc.c    # M2c: 15693 VICC state machine (pure C, prepare/commit RAMFUNC)
    src/iso15693/iso15693_generic.c # M2c: generic SLIX-like personality (pure C)
    src/iso15693/iso15693_vcd.c     # M2c: 15693 reader transactions over a transport (pure C)
    src/iso15693/iso15693_reader_rf.c # M2c: 15693 reader binding over the engine (flash)
    src/engine/iso15693_tag_engine.c  # M2c: 15693 tag listen/answer loop (SRAM)
    src/app/demo_15693.c       # M2c: 15693 reader / tag demos (flash)
    src/app/rf_arena.c         # M3-S1: reader buffer arena (every build: the bindings' buffers, §3.5)
    src/store/rf_slot_img.c    # M3-S1: slot image check (pure C; M3-S2 owns the store)
    src/app/rf_pers_lookup.c   # M3-S1: personality table (pure C)
    src/app/rf_pers.c          # M3-S1: personality runtime, engine switch (flash)
    src/app/rf_tag_thr.c       # c2-fix §2 T2: tag A / V threshold policy (pure C, flash)
    src/app/rf_reader_frame.c  # M3-S1: 14A reader framing helpers (pure C)
    src/app/rf_reader.c        # M3-S1: reader profiles + exchange job (flash)
    src/app/rf_rd_search.c     # c2-fix R1: reader threshold search planner (pure C)
)
# M3-S1 app sources: their include dir and the 15693 personality / reader profiles are set on THESE
# files only, so no existing translation unit (and none of the timed code) sees a changed command line
# (codegen gate, tools/check_codegen_identity.py; docs/m3-design.md §15.7).
set(RF2040_M3_APP_SOURCES
    src/store/rf_slot_img.c
    src/app/rf_pers_lookup.c
    src/app/rf_pers.c
    src/app/rf_tag_thr.c
    src/app/rf_reader_frame.c
    src/app/rf_reader.c
    src/app/rf_rd_search.c
)
set_source_files_properties(${RF2040_M3_APP_SOURCES} PROPERTIES
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/src/app;${CMAKE_CURRENT_SOURCE_DIR}/src/store"
    COMPILE_DEFINITIONS "RF2040_HAVE_ISO15693=1")

add_executable(rf2040 ${RF2040_SOURCES})

# BEH-CLK-5: the stock pico boot2 runs QSPI SCK at clk_sys / 2, i.e.
# 169.5 MHz after a 339 MHz switch — far beyond the W25Q16-class 133 MHz
# rating. Clone boot2 with the divider for the ratio (= RF_BOOT2_SPI_CLKDIV
# in rf_ratio.h; clock.c static-asserts the two agree): 4 at ratio 25
# (84.75 MHz SCK), 2 at ratio 10 (67.8 MHz; the stock value, so the guard
# below cannot tell a lost override from the clone there — harmless). It
# must be boot2: the SDK re-runs boot2 after every flash op, and the SSI
# divider cannot be changed while executing from XIP. (Setting the define on
# the app target does not reach the boot2 assembly.) Guarded post-build by
# tools/check_boot2.py.
if(RF2040_SYS_PER_FC STREQUAL "25")
    set(RF2040_FLASH_SPI_CLKDIV 4)
else()
    set(RF2040_FLASH_SPI_CLKDIV 2)
endif()
math(EXPR _rf_sck_khz "${RF2040_SYSCLK_KHZ} / ${RF2040_FLASH_SPI_CLKDIV}")
if(_rf_sck_khz GREATER 133000)
    message(FATAL_ERROR "rf2040: QSPI SCK ${_rf_sck_khz} kHz > 133 MHz flash rating (BEH-CLK-5)")
endif()
pico_clone_default_boot_stage2(rf2040_boot2)
target_compile_definitions(rf2040_boot2 PRIVATE PICO_FLASH_SPI_CLKDIV=${RF2040_FLASH_SPI_CLKDIV})
pico_set_boot_stage2(rf2040 rf2040_boot2)
target_compile_definitions(rf2040 PRIVATE RF2040_FLASH_SPI_CLKDIV=${RF2040_FLASH_SPI_CLKDIV})

# src/engine on the path: pure modules include "rf_types.h" unqualified
# (they are also built by tests/host with -Isrc/engine).
target_include_directories(rf2040 PRIVATE config src src/board src/engine src/proto src/mf1 src/felica src/iso14b
    src/iso15693)
# Pure modules mark SRAM-resident functions with RF_RAMFUNC (rf_types.h),
# active only on the firmware build (docs/m2a-design.md §2.3).
target_compile_definitions(rf2040 PRIVATE RF_FIRMWARE=1)
target_compile_definitions(rf2040 PRIVATE RF2040_BOARD_FORCED=${RF2040_BOARD_FORCED})

# Keep 128 cycles as the default pending wider C2 bench coverage.
set(RF2040_ISO15693_TX_PAUSE_CYCLES 128 CACHE STRING "ISO 15693 reader TX pause in carrier cycles (96 or 128)")
set_property(CACHE RF2040_ISO15693_TX_PAUSE_CYCLES PROPERTY STRINGS 96 128)
if(NOT RF2040_ISO15693_TX_PAUSE_CYCLES STREQUAL "96" AND NOT RF2040_ISO15693_TX_PAUSE_CYCLES STREQUAL "128")
    message(FATAL_ERROR "RF2040_ISO15693_TX_PAUSE_CYCLES must be 96 or 128")
endif()
if(RF2040_ISO15693_TX_PAUSE_CYCLES STREQUAL "96")
    # Only the encoder and the reader's EOF-relative RX timing consume
    # the pause width. Keep their values together and default flags intact.
    set_property(SOURCE src/iso15693/iso15693_codec.c src/iso15693/iso15693_reader_rf.c
                 APPEND PROPERTY COMPILE_DEFINITIONS ISO15693_PCD_PAUSE_Q=3)
endif()
# M2a demo selection: OFF = reader demo, ON = emulate an NTAG215.
option(RF2040_DEMO_TAG "Main loop emulates an NTAG215 instead of reading cards" OFF)
if(RF2040_DEMO_TAG)
    target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_TAG=1)
endif()
# M2b: the tag demo emulates a MIFARE Classic 1K (4-byte UID) instead of the
# NTAG215 and prints its auth log between sessions (docs/m2b-design.md §9).
option(RF2040_DEMO_TAG_MF1 "Tag demo emulates an MF1 1K instead of an NTAG215 (needs RF2040_DEMO_TAG)" OFF)
if(RF2040_DEMO_TAG_MF1)
    if(RF2040_DEMO_TAG)
        target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_TAG_MF1=1)
    else()
        message(WARNING "RF2040_DEMO_TAG_MF1 has no effect without RF2040_DEMO_TAG=ON (reader demo built)")
    endif()
endif()

# M2c FeliCa demos (docs/m2c-felica-design.md §12): reader (Polling + Read Without Encryption) or
# tag (Lite-S emulation). Each replaces the main loop, so they exclude each other and the 14A demos.
option(RF2040_DEMO_FELICA "Main loop polls FeliCa cards (212 kbps) instead of the 14A reader demo" OFF)
option(RF2040_DEMO_TAG_FELICA "Main loop emulates a FeliCa Lite-S instead of the 14A reader demo" OFF)
# (mutual exclusion of every demo option: the counted rule after the 15693 options below)
if(RF2040_DEMO_FELICA)
    target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_FELICA=1)
endif()
if(RF2040_DEMO_TAG_FELICA)
    target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_TAG_FELICA=1)
endif()

# M2c ISO 14443B demos (docs/m2c-iso14b-design.md §12): reader (WUPB N = 4, ATTRIB, CHINA_II UID
# command, HLTB) or tag (CHINA_II emulation, unverified).
option(RF2040_DEMO_14B "Main loop reads ISO 14443B cards instead of the 14A reader demo" OFF)
option(RF2040_DEMO_TAG_14B "Main loop emulates a CHINA_II ISO 14443B card instead of the 14A reader demo" OFF)
# M2c ISO 15693 demos (docs/m2c-iso15693-design.md §12): reader (16-slot inventory, sysinfo, full read)
# or tag (generic SLIX-like card, unverified on hardware).
option(RF2040_DEMO_15693 "Main loop reads ISO 15693 cards instead of the 14A reader demo" OFF)
option(RF2040_DEMO_TAG_15693 "Main loop emulates a generic ISO 15693 card instead of the 14A reader demo" OFF)
# Each demo replaces the main loop: at most one of TAG (incl. TAG_MF1), FELICA, TAG_FELICA, 14B, TAG_14B,
# 15693 and TAG_15693 (one counted rule over all eight options; m2c-iso15693-design.md §12). TAG_MF1 counts
# as TAG (it needs TAG and changes only the tag personality); without TAG it only warns (above).
set(_rf_demo_count 0)
set(_rf_demo_on)
foreach(_rf_opt RF2040_DEMO_TAG RF2040_DEMO_FELICA RF2040_DEMO_TAG_FELICA RF2040_DEMO_14B RF2040_DEMO_TAG_14B
                RF2040_DEMO_15693 RF2040_DEMO_TAG_15693)
    if(${_rf_opt})
        math(EXPR _rf_demo_count "${_rf_demo_count} + 1")
        list(APPEND _rf_demo_on ${_rf_opt})
    endif()
endforeach()
if(RF2040_DEMO_TAG_MF1 AND NOT RF2040_DEMO_TAG AND _rf_demo_count GREATER 0)
    math(EXPR _rf_demo_count "${_rf_demo_count} + 1")
    list(APPEND _rf_demo_on RF2040_DEMO_TAG_MF1)
endif()
if(_rf_demo_count GREATER 1)
    message(FATAL_ERROR
        "rf2040: at most one demo main loop: RF2040_DEMO_TAG (+ RF2040_DEMO_TAG_MF1), RF2040_DEMO_FELICA, RF2040_DEMO_TAG_FELICA, RF2040_DEMO_14B, RF2040_DEMO_TAG_14B, RF2040_DEMO_15693, RF2040_DEMO_TAG_15693 (ON: ${_rf_demo_on})")
endif()
# M3 app image (docs/m3-design.md §11.1; M3-S1b): one runtime with every personality, the hosts and the
# store, dual core. Mutually exclusive with every demo main loop. The app-only sources get the M3 include
# dirs and RF2040_HAVE_ISO15693=1 per source (as RF2040_M3_APP_SOURCES above); the definitions and SDK
# libraries below apply to the whole target, and the codegen gate (tools/check_codegen_identity.py,
# tools/codegen_roots.txt allow-define / allow-include) proves no timed object reads them.
option(RF2040_APP "One runtime image: all personalities, hosts, storage (M3)" OFF)
option(RF2040_AIME_CMD "M3 app: accept Aime reader commands on USB CDC" OFF)
option(RF2040_ARCADE "M3: native Aime / ICCA / Taiko USB CDC reader" OFF)
set(RF2040_ICCA_MINOR 7 CACHE STRING "ICCA 1.6 or 1.7 minor number")
set(RF2040_ICCA_NODES 2 CACHE STRING "Number of ICCA nodes (1 or 2)")
set(RF2040_ICCA_PLAYER 1 CACHE STRING "Node attached to this antenna")
if(RF2040_ARCADE)
    if(NOT RF2040_APP OR NOT RF2040_ICCA_MINOR MATCHES "^[67]$" OR
       NOT RF2040_ICCA_NODES MATCHES "^[12]$" OR NOT RF2040_ICCA_PLAYER MATCHES "^[12]$" OR
       RF2040_ICCA_PLAYER GREATER RF2040_ICCA_NODES)
        message(FATAL_ERROR "Arcade mode needs an app, ICCA minor 6/7 and a valid player and node count")
    endif()
    set(RF2040_AIME_CMD ON)
endif()
# FeLeeCa-style `reader ...` console commands on USB CDC (docs/reader-console.md): default ON for the app image;
# OFF builds no reader_cmd.c and answers `reader` with `err unsupported` (as before)
option(RF2040_READER_CMD "M3 app: FeLeeCa reader console commands (poll / read) on USB CDC" ON)
# Flash-op core1 handling (docs/m3-design.md §4.1 rule 3, O-16): 1 = the cooperative park (default),
# 0 = the SDK multicore_lockout victim (the documented build fallback; build.sh variant "applock"
# builds it and gates it with its own ISR root, M3-S2 review fix). App builds only.
set(RF2040_APP_FLASH_PARK 1 CACHE STRING "M3 app: 1 cooperative flash park, 0 SDK multicore_lockout fallback")
if(NOT RF2040_APP_FLASH_PARK MATCHES "^[01]$")
    message(FATAL_ERROR "RF2040_APP_FLASH_PARK must be 0 or 1 (got '${RF2040_APP_FLASH_PARK}')")
endif()
if(RF2040_APP)
    if(_rf_demo_count GREATER 0 OR RF2040_DEMO_TAG_MF1)
        message(FATAL_ERROR "rf2040: RF2040_APP excludes every RF2040_DEMO_* (ON: ${_rf_demo_on} ${RF2040_DEMO_TAG_MF1})")
    endif()
    set(RF2040_APP_ONLY_SOURCES
        src/app/rf_status.c        # M3-S1b: status slot (§3.2)
        src/app/rf_mailbox.c       # M3-S1: core0 <-> core1 mailboxes (§3.1)
        src/app/rf_log.c           # M3-S1b: log rings, stdio driver (§3.9)
        src/app/rf_dispatch.c      # M3-S1b: core0 dispatcher (§3.3)
        src/app/rf_core1.c         # M3-S1b: core1 host loop, watchdog (§3.4)
        src/app/rf_app_hooks.c     # M3-S1b: S1 defaults of the later slices' hooks
        src/host/regmap.c          # M3: I2C register map (§5)
        src/host/nfcstatus.c       # M3: NFCStatus mapping (§5.5)
        src/host/pn532_frame.c     # M3: PN532 framing (§6.1)
        src/host/pn532_target.c    # passive NFC-A / NFC-F target (Tg*)
        src/host/pn532_cmd.c       # M3: PN532 command layer (§6.2)
        src/host/pn532_isodep.c
        src/host/pn532_glue.c      # M3: PN532 jobs / regmap tunnel (§6.3)
        src/host/host_lock.c       # M3: host lock (§6.5)
        src/host/uart_host.c       # M3-S4: UART host, RX DMA ring + TX DMA queue (§6.3)
        src/host/host_link.c       # M3-S4: host link, UART PN532 session, diagnostics policy (§6.5, §6.6)
        src/app/rf_pn532_target.c
        src/app/rf_pn532_be.c      # M3-S4: core0 PN532 backend (§6.2)
        src/sniff/sniff_rec.c      # M3: sniff record ring (§8.3)
        src/store/rf_crc32.c       # M3: CRC-32 (§4)
        src/store/rf_flash_log.c   # M3: slot / log layout helpers (§4)
        src/store/rf_settings.c    # M3: settings record (§4.2)
        src/store/fat12.c          # M3-S2: FAT12 check / format for STORE_BOOT (§4.1 rule 8, §7.2)
        src/store/rf_flash.c       # M3-S2: flash access, flash_safe_execute + verify (§4.1)
        src/store/rf_flash_park.c  # M3-S2: cooperative park (§4.1 rule 3, O-16)
        src/store/rf_tagstore.c    # M3-S2: tag slots + commit log (§4.3)
        src/store/rf_settings_flash.c  # M3-S2: settings load / save (§4.2)
        src/store/rf_store.c       # M3-S2: flash-lane ops, journal, STORE_BOOT (§4)
        src/app/rf_flash_allow.c   # M3-S2: flash-lane start gate predicate (§4.1 rule 6, §7.1)
        src/host/i2c_slave.c       # M3-S3: I2C slave driver, core1 (§5.10)
        src/app/rf_mf1_exec.c      # M3-S3: MF1 reader mode executor, core0 (§5.9)
        src/store/rf_filerec.c     # M3-S5: FILE_TAG records (§7.3)
        src/host/usb_app.c         # M3-S5: TinyUSB on core1, start gate, hooks (§7.1)
        src/host/usb_desc.c        # M3-S5: descriptors, strings, INQUIRY (§7.1)
        src/host/usb_msc.c         # M3-S5: MSC over the FAT12 volume, write-back cache (§7.1)
        src/host/usb_cdc.c         # M3-S5: CDC PN532 session, console, #log mirror (§6.4)
        src/sniff/env_edges.c      # M3-S6: env word -> edge adapter (§8.2)
        src/sniff/sniff14a_dec.c   # M3-S6: tag-on 14A sniff decoder (§8.2)
        src/sniff/sniff14a.c       # M3-S6: sniff session, dispatcher hooks (§8)
        src/app/rf_stack.c         # M3-S7b: stack painting, high-water readout (§12.3 "Stacks", O-10)
        src/app/rf_stats.c         # M3-S7c: #stats groups + line format (pure)
        src/app/rf_stats_c0.c      # M3-S7c: core0 counters snapshot (RF_OP_STATS)
        src/app/rf_stats_c1.c      # M3-S7c: core1 counter groups
        src/app/rf_stats_stack.c   # M3-S7 integration: "#stats stack" = S7b's stack high-water (rf_hook_stats_more)
    )
    if(RF2040_AIME_CMD)
        list(APPEND RF2040_APP_ONLY_SOURCES src/host/aime_cmd.c)
    endif()
    if(RF2040_READER_CMD)
        list(APPEND RF2040_APP_ONLY_SOURCES src/host/reader_cmd.c)
    endif()
    # c2-fix §2 T1: RSSI (ENV) on the free-running ADC for the C2 tag field gate and /stats tag rssi_*;
    # OFF builds no ADC code (rf_pers.c then behaves as v4)
    option(RF2040_TAG_RSSI "M3 app: read RSSI on the ADC (C2 tag threshold field gate, /stats tag rssi_*)" ON)
    if(RF2040_TAG_RSSI)
        list(APPEND RF2040_APP_ONLY_SOURCES src/hal/rf_rssi.c)
    endif()
    if(RF2040_ARCADE)
        list(APPEND RF2040_APP_ONLY_SOURCES src/host/arcade/acio.c src/host/arcade/reader.c
             src/host/arcade/taiko.c src/host/arcade/wire.c)
    endif()
    target_sources(rf2040 PRIVATE ${RF2040_APP_ONLY_SOURCES})
    set_source_files_properties(${RF2040_APP_ONLY_SOURCES} src/app/main.c PROPERTIES
        INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/src/app;${CMAKE_CURRENT_SOURCE_DIR}/src/store;${CMAKE_CURRENT_SOURCE_DIR}/src/host;${CMAKE_CURRENT_SOURCE_DIR}/src/sniff"
        COMPILE_DEFINITIONS "RF2040_HAVE_ISO15693=1")
    set_source_files_properties(${RF2040_APP_ONLY_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
    if(RF2040_ARCADE)
        set_property(SOURCE src/host/usb_cdc.c src/app/rf_dispatch.c APPEND PROPERTY
            COMPILE_DEFINITIONS RF2040_ARCADE=1 RF2040_ICCA_MINOR=${RF2040_ICCA_MINOR}
            RF2040_ICCA_NODES=${RF2040_ICCA_NODES} RF2040_ICCA_PLAYER=${RF2040_ICCA_PLAYER})
    endif()
    if(RF2040_AIME_CMD)
        # Keep the timed engine and demo compile flags identical to the default build.
        set_property(SOURCE src/host/usb_cdc.c src/app/rf_dispatch.c src/host/aime_cmd.c
            APPEND PROPERTY COMPILE_DEFINITIONS "RF2040_AIME_CMD=1")
    endif()
    if(RF2040_TAG_RSSI)
        set_property(SOURCE src/hal/rf_rssi.c src/app/rf_pers.c src/app/main.c
            APPEND PROPERTY COMPILE_DEFINITIONS "RF2040_TAG_RSSI=1")
    endif()
    if(RF2040_READER_CMD)
        # As RF2040_AIME_CMD: only the console, the dispatcher, core1's emulation restart entry and the module see
        # it (no timed object), so the OFF image is main's (docs/reader-console.md §9.4)
        set_property(SOURCE src/host/usb_cdc.c src/app/rf_dispatch.c src/app/rf_core1.c src/host/reader_cmd.c
            APPEND PROPERTY COMPILE_DEFINITIONS "RF2040_READER_CMD=1")
        # Console text and parsing on no timed path: -Os (at the image's -O3 the step machine alone was 21 KB of
        # inlined text appenders; docs/reader-console.md §9.3)
        set_property(SOURCE src/host/reader_cmd.c APPEND PROPERTY COMPILE_OPTIONS "-Os")
    endif()
    # The target's NFC-F callback and shared DEP handlers run from SRAM.
    set_property(SOURCE src/host/pn532_target.c APPEND PROPERTY COMPILE_OPTIONS "-Os")
    # Both ratios run the sniffer's per-word path in SRAM. Use -Os to contain the aligned .bss hole.
    set_property(SOURCE src/sniff/env_edges.c src/sniff/sniff14a_dec.c src/sniff/sniff_rec.c
        APPEND PROPERTY COMPILE_DEFINITIONS "RF_SNIFF_DECODE_RAM=1")
    set_property(SOURCE src/sniff/env_edges.c src/sniff/sniff14a_dec.c src/sniff/sniff_rec.c
        APPEND PROPERTY COMPILE_OPTIONS "-Os")
    # Both app ratios share the SRAM Type A decoder with the sniffer.
    set_property(SOURCE src/engine/rx_decode.c APPEND PROPERTY COMPILE_DEFINITIONS "RF_SNIFF_DECODE_RAM=1")
    # O-18 (§0.5): with RF owning core0 the 14B reader waits min(FWT, the 50 ms engine cap), not 10 ms; the
    # binding's window clamp (iso14b_rd_clamp_window) still keeps TX + delay + window <= the cap. Flash
    # binding only (no timed function reads it: codegen allow-define); rf_reader.c static-asserts it.
    # M3-S7b (D-S7b.1, §1.5 "Arena alignment hole"): the app links the reader arena (.bss.rf_arena, 16384-aligned
    # for the sniff DMA ring) first in RAM through an override of the SDK's section_ram_vector_table.incl
    # (src/app/ld/). The demo images keep the SDK file (and stay byte-identical). main.c zeroes the arena.
    pico_add_linker_script_override_path(rf2040 ${CMAKE_CURRENT_SOURCE_DIR}/src/app/ld FILES section_ram_vector_table.incl)
    target_compile_definitions(rf2040 PRIVATE RF2040_APP=1 PICO_STACK_SIZE=0x1000 PICO_USE_STACK_GUARDS=1
        PICO_RP2040_USB_DEVICE_ENUMERATION_FIX=0 RF_APP_FLASH_PARK=${RF2040_APP_FLASH_PARK} ISO14B_RD_WAIT_CAP_NFC=678000u)
    # The app's SDK libraries are linked after the common ones (below), so their include dirs append to
    # the common list instead of reordering it (codegen gate: compile flags compared token by token).
endif()
if(RF2040_DEMO_14B)
    target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_14B=1)
endif()
if(RF2040_DEMO_TAG_14B)
    target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_TAG_14B=1)
endif()
if(RF2040_DEMO_15693)
    target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_15693=1)
endif()
if(RF2040_DEMO_TAG_15693)
    target_compile_definitions(rf2040 PRIVATE RF2040_DEMO_TAG_15693=1)
endif()

# Warnings for the project's own sources only (not the SDK).
set_source_files_properties(${RF2040_SOURCES}
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
if(RF2040_APP)
    # Keep the SRAM Type A decoder compact at both ratios.
    set_property(SOURCE src/engine/rx_decode.c APPEND PROPERTY COMPILE_OPTIONS "-Os")
endif()

# ---- PIO programs (D10: pioasm language, BEH-CAP-1/2) ----
# Headers are generated as <name>.pio.h in ${RF2040_PIO_HEADER_DIR} (the
# name pico_generate_pio_header uses), so sources do not care which
# assembler ran. The choice is made at CONFIGURE time:
#   1. the SDK's `pioasm` target points at an executable that EXISTS
#      (pioasm package via -Dpioasm_DIR=..., or <build>/pioasm-install
#      from an earlier SDK build) -> pico_generate_pio_header;
#   2. else a pioasm executable via -DPIOASM_PATH=<dir|file>, env
#      PIOASM_PATH, or PATH -> custom command with the SDK's arguments;
#   3. else tools/pioasm_lite.py (Python, MIT; tools/README-pioasm_lite.md).
# Note: pico_sdk_init() already defines `pioasm` (pico_status_led calls
# pico_generate_pio_header) and, with no installed pioasm, that target is
# the SDK's build-from-source ExternalProject, which needs a host C++
# compiler this build host lacks. Depending on it would trigger that build,
# so case 1 requires the executable to exist on disk.
# -DRF2040_FORCE_PIOASM_LITE=ON forces case 3.
# ---- Carrier revision (docs/c2-fix-contract.md §3; config/rf2040_carrier.h) ----
# The GP2/GP7 straps identify the MCU module, not the carrier PCB, so the carrier is a build option:
#   B6  Rev B6 shield, 12 SK6812-EC20, legacy LED timing
#   C2  C2 carrier (default), 4 SK6812-EC20, legacy LED timing, C3 role mapping, stepped C2 tag policy
#   C3  Legacy, 4 SK6812D-EC3210R, rf_ws2812_sk6812d.pio
#   1.0.0  Zero app only, GP3 reader polarity and C3 LED timing
set(RF2040_CARRIER "" CACHE STRING "Carrier revision: B6, C2 (default), C3 or 1.0.0")
set_property(CACHE RF2040_CARRIER PROPERTY STRINGS B6 C2 C3 1.0.0)
option(RF2040_C3_LEDS "Deprecated: use RF2040_CARRIER=C3" OFF)
option(RF2040_V1_0_0 "Compatibility option for RF2040_CARRIER=1.0.0" OFF)
set(_rf_carrier "${RF2040_CARRIER}")
if(RF2040_V1_0_0)
    if(NOT _rf_carrier STREQUAL "" AND NOT _rf_carrier STREQUAL "1.0.0")
        message(FATAL_ERROR "RF2040_V1_0_0=ON conflicts with RF2040_CARRIER=${RF2040_CARRIER}")
    endif()
    set(_rf_carrier 1.0.0)
endif()
if(RF2040_C3_LEDS)
    if(_rf_carrier STREQUAL "")
        message(DEPRECATION "rf2040: RF2040_C3_LEDS=ON is deprecated; it selects RF2040_CARRIER=C3")
        set(_rf_carrier C3)
    elseif(NOT _rf_carrier STREQUAL "C3")
        message(FATAL_ERROR "RF2040_C3_LEDS=ON conflicts with RF2040_CARRIER=${_rf_carrier}")
    endif()
endif()
if(_rf_carrier STREQUAL "")
    set(_rf_carrier C2)
elseif(_rf_carrier STREQUAL "1.0.0")
    if(NOT RF2040_APP OR NOT RF2040_BOARD STREQUAL "ZERO")
        message(FATAL_ERROR "1.0.0 needs RF2040_APP=ON and RF2040_BOARD=ZERO")
    endif()
    target_sources(rf2040 PRIVATE src/carrier/v1_0_0_frontend.c src/carrier/v1_0_0_diag.c)
elseif(NOT _rf_carrier MATCHES "^(B6|C2|C3)$")
    message(FATAL_ERROR "RF2040_CARRIER must be B6, C2, C3 or 1.0.0, got '${RF2040_CARRIER}'")
endif()
foreach(_rf_c B6 C2 C3 1.0.0)
    set(_rf_id "${_rf_c}")
    if(_rf_c STREQUAL "1.0.0")
        set(_rf_id V1_0_0)
    endif()
    if(_rf_carrier STREQUAL _rf_c)
        target_compile_definitions(rf2040 PRIVATE RF2040_CARRIER_${_rf_id}=1)
    else()
        target_compile_definitions(rf2040 PRIVATE RF2040_CARRIER_${_rf_id}=0)
    endif()
endforeach()
if(_rf_carrier STREQUAL "C3" OR _rf_carrier STREQUAL "1.0.0")
    target_compile_definitions(rf2040 PRIVATE RF2040_C3_LEDS=1)
    set(_rf_led_pio rf_ws2812_sk6812d.pio)
else()
    target_compile_definitions(rf2040 PRIVATE RF2040_C3_LEDS=0)
    set(_rf_led_pio rf_ws2812.pio)
endif()
# rf_carrier_id (src/board/rf_board.c): one flash byte nothing references; tools/m0sim reads it from the
# ELF. A required symbol is a --gc-sections root, and the link fails if it is missing.
target_link_options(rf2040 PRIVATE "LINKER:--require-defined=rf_carrier_id")
message(STATUS "rf2040: carrier ${_rf_carrier} (LED program ${_rf_led_pio})")

set(RF2040_PIO_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/rf_rx_period.pio
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/rf_rx_pause.pio
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/rf_status_pixel.pio
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/${_rf_led_pio}
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/rf_tx_manchester.pio
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/rf_rx_env.pio      # M2c: FeliCa reader RX (PIO0 SM1)
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/rf_tx_felica.pio   # M2c: FeliCa tag TX (PIO1 SM2)
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pio/rf_tx_chip.pio     # M2c: ISO 14443B tag TX (PIO1 SM2, shared)
)
set(RF2040_PIO_HEADER_DIR ${CMAKE_CURRENT_BINARY_DIR}/rf2040_pio)
option(RF2040_FORCE_PIOASM_LITE "Assemble .pio with tools/pioasm_lite.py even if pioasm exists" OFF)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(RF2040_PIO_TOOL lite)
if(NOT RF2040_FORCE_PIOASM_LITE)
    if(TARGET pioasm)
        get_target_property(_rf_pioasm_loc pioasm LOCATION)
        if(_rf_pioasm_loc AND EXISTS "${_rf_pioasm_loc}")
            set(RF2040_PIO_TOOL sdk)
        endif()
    endif()
    if(RF2040_PIO_TOOL STREQUAL "lite")
        if(NOT DEFINED PIOASM_PATH AND DEFINED ENV{PIOASM_PATH})
            set(PIOASM_PATH $ENV{PIOASM_PATH})
        endif()
        set(_rf_pioasm_hints)
        if(PIOASM_PATH)
            if(IS_DIRECTORY "${PIOASM_PATH}")
                list(APPEND _rf_pioasm_hints ${PIOASM_PATH} ${PIOASM_PATH}/pioasm)
            else()
                get_filename_component(_rf_dir "${PIOASM_PATH}" DIRECTORY)
                list(APPEND _rf_pioasm_hints ${_rf_dir})
            endif()
        endif()
        find_program(RF2040_PIOASM_EXECUTABLE pioasm
            HINTS ${_rf_pioasm_hints} NO_CMAKE_FIND_ROOT_PATH)
        if(RF2040_PIOASM_EXECUTABLE)
            set(RF2040_PIO_TOOL exe)
        endif()
    endif()
endif()

if(RF2040_PIO_TOOL STREQUAL "sdk")
    message(STATUS "rf2040: PIO headers via pioasm ${_rf_pioasm_loc} (pico_generate_pio_header)")
    pico_generate_pio_header(rf2040 ${RF2040_PIO_SOURCES} OUTPUT_DIR ${RF2040_PIO_HEADER_DIR})
else()
    if(RF2040_PIO_TOOL STREQUAL "exe")
        message(STATUS "rf2040: PIO headers via ${RF2040_PIOASM_EXECUTABLE}")
        set(_rf_asm ${RF2040_PIOASM_EXECUTABLE})
        set(_rf_asm_dep ${RF2040_PIOASM_EXECUTABLE})
    else()
        message(STATUS "rf2040: no usable pioasm; PIO headers via tools/pioasm_lite.py")
        set(_rf_asm ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/pioasm_lite.py)
        set(_rf_asm_dep ${CMAKE_CURRENT_SOURCE_DIR}/tools/pioasm_lite.py)
    endif()
    file(MAKE_DIRECTORY ${RF2040_PIO_HEADER_DIR})
    set(_rf_pio_headers)
    foreach(_pio ${RF2040_PIO_SOURCES})
        get_filename_component(_name ${_pio} NAME)
        set(_hdr ${RF2040_PIO_HEADER_DIR}/${_name}.h)
        # same arguments as pico_generate_pio_header (PIO version 0, RP2040)
        add_custom_command(OUTPUT ${_hdr}
            COMMAND ${_rf_asm} -o c-sdk -v 0 ${_pio} ${_hdr}
            DEPENDS ${_pio} ${_rf_asm_dep}
            COMMENT "rf2040: assembling ${_name}"
            VERBATIM)
        list(APPEND _rf_pio_headers ${_hdr})
    endforeach()
    add_custom_target(rf2040_pio_headers DEPENDS ${_rf_pio_headers})
    add_dependencies(rf2040 rf2040_pio_headers)
    target_include_directories(rf2040 PRIVATE ${RF2040_PIO_HEADER_DIR})
endif()

target_link_libraries(rf2040
    pico_stdlib
    hardware_pwm
    hardware_clocks
    hardware_vreg
    hardware_flash
    hardware_pio
    hardware_dma
)
if(RF2040_APP)
    # Refresh on incremental builds too, including commits and tag changes.
    add_custom_target(rf2040_version
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/fw_version.py
                ${CMAKE_CURRENT_BINARY_DIR}/rf2040_version.h
        BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/rf2040_version.h
        VERBATIM)
    add_dependencies(rf2040 rf2040_version)
    set_property(SOURCE src/host/usb_cdc.c APPEND PROPERTY INCLUDE_DIRECTORIES
        "${CMAKE_CURRENT_BINARY_DIR}")

    # M3-S5: tinyusb_device (TinyUSB 0.18.0, MIT, used as a library; device stack on core1, §7.1).
    target_link_libraries(rf2040 pico_multicore pico_flash hardware_i2c hardware_watchdog pico_unique_id
        tinyusb_device)
    if(RF2040_TAG_RSSI)
        target_link_libraries(rf2040 hardware_adc)
    endif()
    # src/host/tusb_config.h reaches TinyUSB's own sources per source (tusb_option.h includes it), not as a
    # target-wide include dir: the timed objects' flags gain only the library's interface entries
    # (tools/codegen_roots.txt allow-define / allow-include, codegen identity gate).
    # Optional device and SCSI strings. The CDC and MSC interface names stay the same.
    option(RF2040_USB_COMPAT_STRINGS "M3 app: Pico device strings and TinyUSB INQUIRY" OFF)
    set(_rf_tusb_src)
    foreach(_lib tinyusb_common_base tinyusb_device_base)
        get_target_property(_s ${_lib} INTERFACE_SOURCES)
        if(_s)
            list(APPEND _rf_tusb_src ${_s})
        endif()
    endforeach()
    set_source_files_properties(${_rf_tusb_src} PROPERTIES INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/src/host")
    if(RF2040_USB_COMPAT_STRINGS)
        set_property(SOURCE src/host/usb_desc.c APPEND PROPERTY COMPILE_DEFINITIONS RF2040_USB_COMPAT_STRINGS=1)
    endif()
endif()

# Diagnostics over the board's UART @ 921600 (behaviors.md BEH-CLK-4):
# Pico UART0 TX GP12 / RX GP13, RP2040-Zero UART1 TX GP4 / RX GP9, chosen at
# run time from rf_board (main.c retargets stdio; the SDK default UART pins
# are never initialised). USB intentionally off for M0.
# The app (§11.1): no SDK stdio driver; stdio is the rf_log driver only (main.c, rf_log.c).
if(RF2040_APP)
    pico_enable_stdio_uart(rf2040 0)
else()
    pico_enable_stdio_uart(rf2040 1)
endif()
pico_enable_stdio_usb(rf2040 0)

# Build host has no native C++ for picotool; generate the .bin/.uf2
# artifacts directly with tools/uf2conv.py (Microsoft UF2 utils, MIT;
# notice and provenance caveats in tools/LICENSE-uf2.txt).
# (Python3 was found above for the PIO headers.)
# BYPRODUCTS on the TARGET signature needs CMake >= 3.20; older versions
# still build, they just don't tell Ninja about the generated files.
set(RF2040_BYPRODUCTS)
if(NOT CMAKE_VERSION VERSION_LESS 3.20)
    set(RF2040_BYPRODUCTS BYPRODUCTS rf2040.bin rf2040.uf2)
endif()
add_custom_command(TARGET rf2040 POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:rf2040> rf2040.bin
    # T1.6 / BEH-CLK-5: fail the build if boot2 lost the QSPI divider.
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/check_boot2.py
            rf2040.bin --expect ${RF2040_FLASH_SPI_CLKDIV} --sys-per-fc ${RF2040_SYS_PER_FC}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/uf2conv.py
            -c -b 0x10000000 -f RP2040 -o rf2040.uf2 rf2040.bin
    ${RF2040_BYPRODUCTS}
    COMMENT "rf2040: generating rf2040.bin / rf2040.uf2"
    VERBATIM)
