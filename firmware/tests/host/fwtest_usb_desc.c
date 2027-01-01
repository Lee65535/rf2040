// SPDX-License-Identifier: MIT
/* fwtest_usb_desc (docs/m3-design.md §7.1, §11 S5 "descriptors byte-compared, default and compat incl.
 * INQUIRY"; M3-S5): src/host/usb_desc.c compiled on the host against the real TinyUSB 0.18 headers
 * (pico-sdk lib/tinyusb/src) with src/host/tusb_config.h, its descriptors dumped through the TinyUSB
 * callbacks and byte-compared with golden arrays written out here from §7.1 and the USB 2.0 / CDC 1.2 /
 * MSC BOT layouts (field by field, not through TinyUSB's macros):
 *   device 18 B: bcdUSB 2.00, IAD class EF/02/01, EP0 64, 2E8A:000A, bcdDevice 1.00, strings 1/2/3, 1 config
 *   configuration 98 B: 3 interfaces, bus-powered (0x80), 500 mA; CDC IAD (interfaces 0-1) + control
 *   interface 0 (string 4, notify EP 0x81 interrupt 8 B, interval 16) + data interface 1 (bulk 0x02 /
 *   0x82, 64 B); MSC interface 2 (SCSI transparent / BOT, string 5, bulk 0x03 / 0x83, 64 B)
 *   strings: 0 = 0x0409; default "rf2040", "rf2040 NFC", serial (16 hex), "rf2040 CDC", "rf2040 MSC";
 *   compat (-DRF2040_USB_COMPAT_STRINGS=1, a second build): "Raspberry Pi", "Pico",
 *   "000000000000", "rf2040 CDC", "rf2040 MSC"
 *   INQUIRY (space-padded as TinyUSB sends it): "rf2040  " / "NFC Storage     " / "1.0 ", compat
 *   "TinyUSB " / "Mass Storage    " / "1.0 "
 * The dump is written to $OUT/fwtest_usb_desc[_compat].dump (hex) for a T5.4-style diff against a host's
 * lsusb -v. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tusb.h"
#include "usb_desc.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

static const uint8_t g_dev[18] = {
    18, 0x01,             /* bLength, DEVICE */
    0x00, 0x02,           /* bcdUSB 2.00 */
    0xEF, 0x02, 0x01,     /* Miscellaneous / Common / Interface Association */
    64,                   /* bMaxPacketSize0 */
    0x8A, 0x2E,           /* idVendor 2E8A */
    0x0A, 0x00,           /* idProduct 000A */
    0x00, 0x01,           /* bcdDevice 1.00 */
    1, 2, 3,              /* iManufacturer, iProduct, iSerialNumber */
    1,                    /* bNumConfigurations */
};

static const uint8_t g_cfg[98] = {
    /* configuration */
    9, 0x02, 98, 0, 3, 1, 0, 0x80, 250,
    /* IAD: first interface 0, 2 interfaces, CDC / ACM / no protocol, no string */
    8, 0x0B, 0, 2, 0x02, 0x02, 0x00, 0,
    /* interface 0: alt 0, 1 endpoint, CDC / ACM / none, string 4 */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x00, 4,
    /* CS header, CDC 1.20 */
    5, 0x24, 0x00, 0x20, 0x01,
    /* CS call management: no capabilities, data interface 1 */
    5, 0x24, 0x01, 0x00, 1,
    /* CS ACM: line coding + serial state, send break */
    4, 0x24, 0x02, 0x06,
    /* CS union: master 0, slave 1 */
    5, 0x24, 0x06, 0, 1,
    /* EP 0x81 interrupt, 8 B, interval 16 */
    7, 0x05, 0x81, 0x03, 8, 0, 16,
    /* interface 1: alt 0, 2 endpoints, CDC data */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    /* EP 0x02 bulk OUT 64, EP 0x82 bulk IN 64 */
    7, 0x05, 0x02, 0x02, 64, 0, 0,
    7, 0x05, 0x82, 0x02, 64, 0, 0,
    /* interface 2: alt 0, 2 endpoints, MSC / SCSI transparent / BOT, string 5 */
    9, 0x04, 2, 0, 2, 0x08, 0x06, 0x50, 5,
    /* EP 0x03 bulk OUT 64, EP 0x83 bulk IN 64 */
    7, 0x05, 0x03, 0x02, 64, 0, 0,
    7, 0x05, 0x83, 0x02, 64, 0, 0,
};

static const uint8_t g_cfg_cdc[75] = {
    /* configuration: 2 interfaces (CDC only), bus-powered, 500 mA */
    9, 0x02, 75, 0, 2, 1, 0, 0x80, 250,
    /* IAD: first interface 0, 2 interfaces, CDC / ACM / no protocol, no string */
    8, 0x0B, 0, 2, 0x02, 0x02, 0x00, 0,
    /* interface 0: alt 0, 1 endpoint, CDC / ACM / none, string 4 */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x00, 4,
    /* CS header, CDC 1.20 */
    5, 0x24, 0x00, 0x20, 0x01,
    /* CS call management: no capabilities, data interface 1 */
    5, 0x24, 0x01, 0x00, 1,
    /* CS ACM: line coding + serial state, send break */
    4, 0x24, 0x02, 0x06,
    /* CS union: master 0, slave 1 */
    5, 0x24, 0x06, 0, 1,
    /* EP 0x81 interrupt, 8 B, interval 16 */
    7, 0x05, 0x81, 0x03, 8, 0, 16,
    /* interface 1: alt 0, 2 endpoints, CDC data */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    /* EP 0x02 bulk OUT 64, EP 0x82 bulk IN 64 */
    7, 0x05, 0x02, 0x02, 64, 0, 0,
    7, 0x05, 0x82, 0x02, 64, 0, 0,
};

#if RF2040_USB_COMPAT_STRINGS
static const char *const g_str[6] = { 0, "Raspberry Pi", "Pico", "000000000000", "rf2040 CDC", "rf2040 MSC" };
static const char g_inq[28] = "TinyUSB Mass Storage    1.0 ";
#define TAG "compat"
#else
static const char *const g_str[6] = { 0, "rf2040", "rf2040 NFC", "0123456789ABCDEF", "rf2040 CDC", "rf2040 MSC" };
static const char g_inq[28] = "rf2040  NFC Storage     1.0 ";
#define TAG "default"
#endif

static void dump(FILE *f, const char *what, const uint8_t *b, uint32_t n)
{
    if (f == (FILE *)0) return;
    fprintf(f, "%s (%u):", what, (unsigned)n);
    for (uint32_t i = 0; i < n; i++) fprintf(f, " %02X", b[i]);
    fprintf(f, "\n");
}

int main(int argc, char **argv)
{
    char path[600];
    snprintf(path, sizeof path, "%s.dump", argc > 0 ? argv[0] : "fwtest_usb_desc");
    FILE *f = fopen(path, "w");

    usb_desc_set_serial("0123456789ABCDEF");
    const uint8_t *d = tud_descriptor_device_cb();
    CHECK(memcmp(d, g_dev, sizeof g_dev) == 0, "device descriptor");
    dump(f, "device", d, 18u);

    const uint8_t *c = tud_descriptor_configuration_cb(0);
    uint16_t len = 0;
    CHECK(usb_desc_config(&len) == c && len == sizeof g_cfg, "configuration length %u", len);
    CHECK(c[2] == 98u && c[3] == 0u, "wTotalLength");
    for (uint32_t i = 0; i < sizeof g_cfg; i++)
        CHECK(c[i] == g_cfg[i], "configuration byte %u: %02X, golden %02X", (unsigned)i, c[i], g_cfg[i]);
    dump(f, "configuration", c, len);

    CHECK(usb_desc_msc_enabled(), "MSC is on by default");
    usb_desc_set_msc(false);
    CHECK(!usb_desc_msc_enabled(), "MSC switched off");
    c = tud_descriptor_configuration_cb(0);
    CHECK(usb_desc_config(&len) == c && len == sizeof g_cfg_cdc, "CDC-only configuration length %u", len);
    CHECK(c[2] == 75u && c[3] == 0u && c[4] == 2u, "CDC-only wTotalLength / bNumInterfaces");
    for (uint32_t i = 0; i < sizeof g_cfg_cdc; i++)
        CHECK(c[i] == g_cfg_cdc[i], "CDC-only configuration byte %u: %02X, golden %02X", (unsigned)i, c[i],
              g_cfg_cdc[i]);
    dump(f, "configuration_cdc", c, len);
    usb_desc_set_msc(true);
    CHECK(usb_desc_msc_enabled() && usb_desc_config(&len) == tud_descriptor_configuration_cb(0) &&
          len == sizeof g_cfg,
          "MSC switched back on");

    const uint16_t *s0 = tud_descriptor_string_cb(0, 0);
    CHECK(s0 != (const uint16_t *)0 && s0[0] == 0x0304u && s0[1] == 0x0409u, "language ID 0x0409");
    for (uint8_t i = 1; i < 6u; i++) {
        const uint16_t *s = tud_descriptor_string_cb(i, 0x0409u);
        const uint32_t n = (uint32_t)strlen(g_str[i]);
        CHECK(s != (const uint16_t *)0 && (s[0] & 0xFFu) == 2u * n + 2u && (s[0] >> 8) == 0x03u,
              "string %u header (%04X)", i, s ? s[0] : 0u);
        bool same = s != (const uint16_t *)0;
        for (uint32_t k = 0; same && k < n; k++) same = s[1u + k] == (uint16_t)(uint8_t)g_str[i][k];
        CHECK(same, "string %u = \"%s\"", i, g_str[i]);
        CHECK(usb_desc_string(i) != (const char *)0 && strcmp(usb_desc_string(i), g_str[i]) == 0, "text %u", i);
        if (s != (const uint16_t *)0) {
            char what[24];
            snprintf(what, sizeof what, "string %u", i);
            dump(f, what, (const uint8_t *)s, s[0] & 0xFFu);
        }
    }
    CHECK(tud_descriptor_string_cb(6, 0x0409u) == (const uint16_t *)0, "string 6: none (STALL)");
#if !RF2040_USB_COMPAT_STRINGS
    usb_desc_set_serial((const char *)0);
    CHECK(strcmp(usb_desc_string(3), "0000000000000000") == 0, "no serial: zeros");
    usb_desc_set_serial("ABC");
    CHECK(strcmp(usb_desc_string(3), "ABC0000000000000") == 0, "short serial padded");
    usb_desc_set_serial("0123456789ABCDEF");
#endif

    uint8_t inq[28];
    memset(inq, ' ', sizeof inq);                 /* TinyUSB space-pads, then calls tud_msc_inquiry_cb */
    usb_desc_inquiry(inq, inq + 8, inq + 24);
    CHECK(memcmp(inq, g_inq, 28) == 0, "INQUIRY '%.28s'", (const char *)inq);
    dump(f, "inquiry", inq, 28u);
    if (f != (FILE *)0) fclose(f);
    printf("fwtest_usb_desc (%s): %d checks, %d failures\n", TAG, g_checks, g_fail);
    return g_fail != 0;
}
