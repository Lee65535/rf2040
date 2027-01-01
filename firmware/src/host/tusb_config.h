// SPDX-License-Identifier: MIT
/* TinyUSB configuration of the rf2040 app image (docs/m3-design.md §7.1; M3-S5). TinyUSB (MIT, pico-sdk
 * lib/tinyusb 0.18.0) is used as a library: one device, CDC (PN532 + console) + MSC (FAT12 volume).
 *
 * Runs on core1 only (tusb_init / tud_task in the core1 loop, USBCTRL_IRQ in core1's NVIC at 0x80, §1.2).
 *
 * OS layer: OPT_OS_NONE (as built, D-S5.2). The SDK's tinyusb CMake passes -DCFG_TUSB_OS=OPT_OS_PICO
 * (family.cmake TINYUSB_OPT_OS default), whose queue / FIFO mutexes use pico mutexes with timeouts
 * (mutex_enter_timeout_ms -> best_effort_wfe_or_timeout on the SDK default alarm pool): core1 must never
 * use a default-pool time API (§1.2, tools/check_core1_calls.py). With OPT_OS_NONE TinyUSB guards its
 * event queue by masking USBCTRL_IRQ on the calling core (core1) and needs no mutex; tud_task is called
 * with no timeout (it never blocks). Every TinyUSB source includes this file through tusb_option.h
 * before it reads CFG_TUSB_OS, so the override reaches all of them. */
#ifndef RF2040_TUSB_CONFIG_H
#define RF2040_TUSB_CONFIG_H

#ifdef CFG_TUSB_OS
#undef CFG_TUSB_OS
#endif
#define CFG_TUSB_OS OPT_OS_NONE

#ifndef CFG_TUSB_MCU
#define CFG_TUSB_MCU OPT_MCU_RP2040
#endif

#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUD_ENABLED       1
#define CFG_TUH_ENABLED       0
#define CFG_TUD_ENDPOINT0_SIZE 64

#ifndef CFG_TUSB_DEBUG
#define CFG_TUSB_DEBUG 0
#endif

/* class drivers: one CDC (interfaces 0/1), one MSC (interface 2); nothing else */
#define CFG_TUD_CDC    1
#define CFG_TUD_MSC    1
#define CFG_TUD_HID    0
#define CFG_TUD_MIDI   0
#define CFG_TUD_VENDOR 0

/* §7.1: CDC FIFOs 512 + 512, MSC endpoint buffer 512 (one sector per write10 / read10 callback) */
#define CFG_TUD_CDC_RX_BUFSIZE 512
#define CFG_TUD_CDC_TX_BUFSIZE 512
#define CFG_TUD_CDC_EP_BUFSIZE 64
#define CFG_TUD_MSC_EP_BUFSIZE 512

#endif /* RF2040_TUSB_CONFIG_H */
