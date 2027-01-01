// SPDX-License-Identifier: MIT
/* USB descriptors (docs/m3-design.md §7.1; M3-S5). See usb_desc.h. core1 (TinyUSB's descriptor
 * callbacks run inside tud_task), flash. Built for the app image and for the host test test_usb_desc
 * (compiled against the real TinyUSB headers, byte-compared with golden arrays written from §7.1). */
#include "usb_desc.h"

#include <string.h>

#include "tusb.h"

/* §7.1 / §1.7: the E5 enumeration workaround drives GPIO15 (RX_TAG on the Pico board, a host pin on the
 * Zero): it must stay off. The SDK's tinyusb_device leaves it undefined (= 0); this catches a CMake or
 * board change that turns it on. */
#if defined(PICO_RP2040_USB_DEVICE_ENUMERATION_FIX) && PICO_RP2040_USB_DEVICE_ENUMERATION_FIX
#error "PICO_RP2040_USB_DEVICE_ENUMERATION_FIX uses GPIO15, which both rf2040 boards use (§7.1)"
#endif
#if defined(TUD_OPT_RP2040_USB_DEVICE_ENUMERATION_FIX) && TUD_OPT_RP2040_USB_DEVICE_ENUMERATION_FIX
#error "TUD_OPT_RP2040_USB_DEVICE_ENUMERATION_FIX uses GPIO15, which both rf2040 boards use (§7.1)"
#endif

/* ---------------------------------------------------------------- device */
static const tusb_desc_device_t s_dev = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = TUSB_CLASS_MISC,          /* IAD composite */
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_DESC_VID,
    .idProduct          = USB_DESC_PID,
    .bcdDevice          = USB_DESC_BCD_DEVICE,
    .iManufacturer      = USB_STR_MANUF,
    .iProduct           = USB_STR_PRODUCT,
    .iSerialNumber      = USB_STR_SERIAL,
    .bNumConfigurations = 1,
};
_Static_assert(sizeof(tusb_desc_device_t) == 18u, "device descriptor size");

/* ---------------------------------------------------------------- configuration */
#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_MSC_DESC_LEN)
#define CONFIG_TOTAL_LEN_CDC (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)
static const uint8_t s_cfg[] = {
    /* config 1, 3 interfaces, no string, total, attributes 0x00 (TinyUSB adds the reserved bit 7:
     * bus-powered, no remote wakeup), 500 mA */
    TUD_CONFIG_DESCRIPTOR(1, USB_ITF_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, USB_DESC_POWER_MA),
    /* CDC: IAD + interfaces 0 / 1, string 4, notify EP 0x81 (8 B), data OUT 0x02 / IN 0x82 (64 B) */
    TUD_CDC_DESCRIPTOR(USB_ITF_CDC, USB_STR_CDC, USB_EP_CDC_NOTIF, USB_EP_CDC_NOTIF_SIZE, USB_EP_CDC_OUT,
                       USB_EP_CDC_IN, USB_EP_BULK_SIZE),
    /* MSC: interface 2, string 5, bulk OUT 0x03 / IN 0x83 (64 B, full speed) */
    TUD_MSC_DESCRIPTOR(USB_ITF_MSC, USB_STR_MSC, USB_EP_MSC_OUT, USB_EP_MSC_IN, USB_EP_BULK_SIZE),
};
_Static_assert(sizeof s_cfg == CONFIG_TOTAL_LEN, "configuration wTotalLength");

/* MSC switched off: the same configuration header and CDC function, 2 interfaces, no MSC. */
static const uint8_t s_cfg_cdc[] = {
    TUD_CONFIG_DESCRIPTOR(1, USB_ITF_CDC_DATA + 1u, 0, CONFIG_TOTAL_LEN_CDC, 0x00, USB_DESC_POWER_MA),
    TUD_CDC_DESCRIPTOR(USB_ITF_CDC, USB_STR_CDC, USB_EP_CDC_NOTIF, USB_EP_CDC_NOTIF_SIZE, USB_EP_CDC_OUT,
                       USB_EP_CDC_IN, USB_EP_BULK_SIZE),
};
_Static_assert(sizeof s_cfg_cdc == CONFIG_TOTAL_LEN_CDC, "CDC-only configuration wTotalLength");

static bool s_msc_on = true;

void usb_desc_set_msc(bool on) { s_msc_on = on; }
bool usb_desc_msc_enabled(void) { return s_msc_on; }

/* ---------------------------------------------------------------- strings */
#if RF2040_USB_COMPAT_STRINGS
/* Legacy device and storage identity, with the same interface names as the default build. */
static const char *const s_txt[USB_STR_COUNT] = {
    (const char *)0, "Raspberry Pi", "Pico", "000000000000", "rf2040 CDC", "rf2040 MSC",
};
static const char s_inq_vendor[] = "TinyUSB";
static const char s_inq_product[] = "Mass Storage";
#else
static char s_serial[17] = "0000000000000000";
static const char *const s_txt[USB_STR_COUNT] = {
    (const char *)0, "rf2040", "rf2040 NFC", s_serial, "rf2040 CDC", "rf2040 MSC",
};
static const char s_inq_vendor[] = "rf2040";
static const char s_inq_product[] = "NFC Storage";
#endif
static const char s_inq_rev[] = "1.0";
_Static_assert(sizeof s_inq_vendor - 1u <= 8u && sizeof s_inq_product - 1u <= 16u && sizeof s_inq_rev - 1u <= 4u,
               "INQUIRY field widths");

/* the string descriptors as sent: bLength | 0x03 << 8, then UTF-16LE (ASCII) */
static uint16_t s_sd[USB_STR_COUNT][1u + USB_STR_MAX_CHARS];
static bool s_sd_built;

static void build_strings(void)
{
    s_sd[USB_STR_LANG][0] = (uint16_t)((TUSB_DESC_STRING << 8) | 4u);
    s_sd[USB_STR_LANG][1] = 0x0409u;                              /* English (US) */
    for (uint32_t i = 1u; i < USB_STR_COUNT; i++) {
        const char *t = s_txt[i];
        uint32_t n = (uint32_t)strlen(t);
        if (n > USB_STR_MAX_CHARS) n = USB_STR_MAX_CHARS;
        for (uint32_t k = 0; k < n; k++) s_sd[i][1u + k] = (uint8_t)t[k];
        s_sd[i][0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2u * n + 2u));
    }
    s_sd_built = true;
}

void usb_desc_set_serial(const char *hex)
{
#if !RF2040_USB_COMPAT_STRINGS
    memset(s_serial, '0', 16);
    s_serial[16] = '\0';
    if (hex != (const char *)0) {
        for (uint32_t i = 0; i < 16u && hex[i] != '\0'; i++) s_serial[i] = hex[i];
    }
#else
    (void)hex;
#endif
    build_strings();
}

const char *usb_desc_string(uint8_t idx)
{
    return idx != 0u && idx < USB_STR_COUNT ? s_txt[idx] : (const char *)0;
}

const uint8_t *usb_desc_device(void) { return (const uint8_t *)&s_dev; }

const uint8_t *usb_desc_config(uint16_t *len)
{
    const uint8_t *cfg = s_msc_on ? s_cfg : s_cfg_cdc;
    if (len != (uint16_t *)0) *len = (uint16_t)(s_msc_on ? sizeof s_cfg : sizeof s_cfg_cdc);
    return cfg;
}

const uint16_t *usb_desc_string_desc(uint8_t idx)
{
    if (idx >= USB_STR_COUNT) return (const uint16_t *)0;
    if (!s_sd_built) build_strings();
    return s_sd[idx];
}

void usb_desc_inquiry(uint8_t vendor[8], uint8_t product[16], uint8_t rev[4])
{
    memcpy(vendor, s_inq_vendor, sizeof s_inq_vendor - 1u);
    memcpy(product, s_inq_product, sizeof s_inq_product - 1u);
    memcpy(rev, s_inq_rev, sizeof s_inq_rev - 1u);
}

/* ---------------------------------------------------------------- TinyUSB callbacks */
uint8_t const *tud_descriptor_device_cb(void) { return usb_desc_device(); }

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;                                                   /* one configuration */
    return usb_desc_config((uint16_t *)0);
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    return usb_desc_string_desc(index);                            /* NULL: STALL (unknown index) */
}
