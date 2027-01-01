// SPDX-License-Identifier: MIT
/* USB descriptors of the rf2040 app (docs/m3-design.md §7.1, G-35, D2; M3-S5). core1 (TinyUSB's
 * descriptor callbacks run in tud_task), flash.
 *
 * Identity (S11 1-USB/usb_descriptors.c facts, MIT, (c) MCUer; values only, no code copied):
 *   - device: bcdUSB 0x0200, IAD composite (class 0xEF / subclass 0x02 / protocol 0x01), EP0 64 B,
 *     VID:PID 2E8A:000A (D2), bcdDevice 0x0100, strings 1 / 2 / 3 (manufacturer, product, serial),
 *     one configuration;
 *   - configuration 1: 3 interfaces, bus-powered (bmAttributes 0x80), 500 mA (bMaxPower 250);
 *     CDC interfaces 0 / 1 (IAD, string 4; notify EP 0x81 8 B, data OUT 0x02 / IN 0x82 64 B),
 *     MSC interface 2 (string 5; bulk OUT 0x03 / IN 0x83 64 B). Full speed only (the RP2040 has no HS).
 *     The MSC interface can be switched off at run time (usb_desc_set_msc): configuration 1 then
 *     carries only the CDC function (2 interfaces, 75 B), and the CDC interface / endpoint numbers
 *     stay unchanged.
 * Strings (index: default | RF2040_USB_COMPAT_STRINGS=1):
 *   0 language 0x0409; 1 "rf2040" | "Raspberry Pi"; 2 "rf2040 NFC" | "Pico";
 *   3 the flash unique ID as 16 upper-case hex digits (rf_core1_boot_args.usb_serial, cached by core0
 *     before the clock switch: core1 never issues flash_get_unique_id, §7.1) | "000000000000";
 *   4 "rf2040 CDC"; 5 "rf2040 MSC" (both builds).
 * SCSI INQUIRY (tud_msc_inquiry_cb fills these into TinyUSB's space-padded fields): vendor "rf2040",
 *   product "NFC Storage", revision "1.0" | the S11 strings "TinyUSB" / "Mass Storage" / "1.0"
 *   (usb_msc_driver.c:30-32) for host tools that match on them and the T5.4 descriptor diff.
 * The E5 enumeration fix stays off (PICO_RP2040_USB_DEVICE_ENUMERATION_FIX 0, static-asserted in
 * usb_desc.c): it drives GPIO15, which both boards use (§1.7). */
#ifndef USB_DESC_H
#define USB_DESC_H

#include <stdbool.h>
#include <stdint.h>

#ifndef RF2040_USB_COMPAT_STRINGS
#define RF2040_USB_COMPAT_STRINGS 0
#endif

#define USB_DESC_VID        0x2E8Au
#define USB_DESC_PID        0x000Au
#define USB_DESC_BCD_DEVICE 0x0100u
#define USB_DESC_POWER_MA   500u

enum { USB_ITF_CDC = 0, USB_ITF_CDC_DATA = 1, USB_ITF_MSC = 2, USB_ITF_TOTAL = 3 };
#define USB_EP_CDC_NOTIF 0x81u
#define USB_EP_CDC_OUT   0x02u
#define USB_EP_CDC_IN    0x82u
#define USB_EP_MSC_OUT   0x03u
#define USB_EP_MSC_IN    0x83u
#define USB_EP_CDC_NOTIF_SIZE 8u
#define USB_EP_BULK_SIZE      64u

enum { USB_STR_LANG = 0, USB_STR_MANUF, USB_STR_PRODUCT, USB_STR_SERIAL, USB_STR_CDC, USB_STR_MSC, USB_STR_COUNT };
#define USB_STR_MAX_CHARS 31u   /* longest string descriptor payload in UTF-16 units */

/* The serial string (16 hex digits from core0's cache; NULL or empty -> "0000000000000000"). Call once
 * before tusb_init (usb_app_init). Ignored with the compat strings (S11's fixed "000000000000"). */
void        usb_desc_set_serial(const char *hex);
/* ASCII text of string idx (1..5), NULL for 0 (the language ID) or an unknown index. */
const char *usb_desc_string(uint8_t idx);
/* The descriptor bytes TinyUSB hands to the host (the same buffers the tud_descriptor_*_cb return). */
const uint8_t *usb_desc_device(void);                 /* 18 bytes */
const uint8_t *usb_desc_config(uint16_t *len);        /* wTotalLength bytes */
/* Runtime switch of the MSC function in configuration 1 (default on). The caller re-enumerates the
 * host after a change (usb_app.c): the descriptors are read only during enumeration. */
void        usb_desc_set_msc(bool on);
bool        usb_desc_msc_enabled(void);
/* String descriptor idx as sent (bLength, 0x03, UTF-16LE); NULL for an unknown index. */
const uint16_t *usb_desc_string_desc(uint8_t idx);
/* SCSI INQUIRY strings, copied without terminator into fields the caller pre-filled with spaces. */
void usb_desc_inquiry(uint8_t vendor[8], uint8_t product[16], uint8_t rev[4]);

#endif /* USB_DESC_H */
