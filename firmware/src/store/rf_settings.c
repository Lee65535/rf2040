// SPDX-License-Identifier: MIT
/* Two-copy settings record, pure part (docs/m3-design.md §4.2). See rf_settings.h. */
#include "rf_settings.h"

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void rf_settings_encode(const rf_settings_t *s, uint8_t out[RF_SET_REC_SIZE])
{
    put32(out + 0, s->magic);
    put16(out + 4, s->version);
    put16(out + 6, s->len);
    put32(out + 8, s->seq);
    out[12] = s->transport;
    out[13] = s->uart_baud;
    out[14] = s->diag;
    out[15] = s->led_level;
    put16(out + 16, s->boot_mode);
    put16(out + 18, s->boot_rfconfig);
    put16(out + 20, s->boot_tag_addr);
    out[22] = s->led_mode;
    out[23] = s->led_speed;
    out[24] = s->usb_flags;
    for (uint32_t i = 0; i < 3u; i++) out[25 + i] = s->led_rgb[i];
    put32(out + RF_SET_CRC_OFF, s->crc32);
}

void rf_settings_decode(const uint8_t in[RF_SET_REC_SIZE], rf_settings_t *s)
{
    s->magic = get32(in + 0);
    s->version = get16(in + 4);
    s->len = get16(in + 6);
    s->seq = get32(in + 8);
    s->transport = in[12];
    s->uart_baud = in[13];
    s->diag = in[14];
    s->led_level = in[15];
    s->boot_mode = get16(in + 16);
    s->boot_rfconfig = get16(in + 18);
    s->boot_tag_addr = get16(in + 20);
    s->led_mode = in[22];
    s->led_speed = in[23];
    s->usb_flags = in[24];
    for (uint32_t i = 0; i < 3u; i++) s->led_rgb[i] = in[25 + i];
    s->crc32 = get32(in + RF_SET_CRC_OFF);
}

static uint32_t rec_crc(const rf_settings_t *s)
{
    uint8_t raw[RF_SET_REC_SIZE];
    rf_settings_encode(s, raw);
    return rf_crc32(raw, RF_SET_CRC_OFF);
}

void rf_settings_seal(rf_settings_t *s)
{
    s->magic = RF_SET_MAGIC;
    s->version = RF_SET_VERSION;
    s->len = (uint16_t)sizeof(rf_settings_t);
    s->usb_flags &= RF_SET_USB_MSC_OFF;   /* keep the USB MSC flag, normalize its reserved bits */
    s->crc32 = rec_crc(s);
}

void rf_settings_defaults(rf_settings_t *s)
{
    s->seq = 0;
    s->transport = RF_SET_TRANSPORT_AUTO;
    s->uart_baud = RF_SET_BAUD_921600;
    s->diag = RF_SET_DIAG_AUTO;
    s->led_level = RF_SET_LED_DEFAULT;
    s->boot_mode = 0;
    s->boot_rfconfig = 0;
    s->boot_tag_addr = 0;
    s->led_mode = s->led_speed = s->usb_flags = 0;
    for (uint32_t i = 0; i < 3u; i++) s->led_rgb[i] = 0;
    rf_settings_seal(s);
}

bool rf_settings_valid(const rf_settings_t *s)
{
    if (!s) return false;
    if (s->magic != RF_SET_MAGIC || s->version != RF_SET_VERSION || s->len != sizeof(rf_settings_t))
        return false;
    return s->crc32 == rec_crc(s);
}

uint8_t rf_settings_pick_copy(const rf_settings_t *a, const rf_settings_t *b)
{
    bool va = rf_settings_valid(a), vb = rf_settings_valid(b);
    if (va && vb) return rf_settings_seq_newer(b->seq, a->seq) ? RF_SET_COPY_B : RF_SET_COPY_A;
    if (va) return RF_SET_COPY_A;
    if (vb) return RF_SET_COPY_B;
    return RF_SET_COPY_NONE;
}

const rf_settings_t *rf_settings_pick(const rf_settings_t *a, const rf_settings_t *b)
{
    switch (rf_settings_pick_copy(a, b)) {
    case RF_SET_COPY_A: return a;
    case RF_SET_COPY_B: return b;
    default: return (const rf_settings_t *)0;
    }
}

uint8_t rf_settings_target(const rf_settings_t *a, const rf_settings_t *b, uint32_t *next_seq)
{
    uint8_t w = rf_settings_pick_copy(a, b);
    uint32_t seq = 1u;
    uint8_t t = RF_SET_COPY_A;
    if (w == RF_SET_COPY_A) { seq = a->seq + 1u; t = RF_SET_COPY_B; }
    else if (w == RF_SET_COPY_B) { seq = b->seq + 1u; t = RF_SET_COPY_A; }
    if (next_seq) *next_seq = seq;
    return t;
}

uint8_t rf_settings_load_dev(const rf_fl_dev_t *dev, rf_settings_t *out)
{
    rf_settings_t a, b;
    rf_settings_decode(dev->ptr(dev->ctx, RF_FLASH_SET_A_OFF), &a);
    rf_settings_decode(dev->ptr(dev->ctx, RF_FLASH_SET_B_OFF), &b);
    uint8_t w = rf_settings_pick_copy(&a, &b);
    if (w == RF_SET_COPY_A) *out = a;
    else if (w == RF_SET_COPY_B) *out = b;
    else rf_settings_defaults(out);
    return w;
}

rf_fl_err_t rf_settings_save_dev(const rf_fl_dev_t *dev, const rf_settings_t *s, rf_settings_t *saved)
{
    rf_settings_t a, b, rec = *s;
    rf_settings_decode(dev->ptr(dev->ctx, RF_FLASH_SET_A_OFF), &a);
    rf_settings_decode(dev->ptr(dev->ctx, RF_FLASH_SET_B_OFF), &b);
    uint32_t seq;
    uint8_t t = rf_settings_target(&a, &b, &seq);
    rec.seq = seq;
    rf_settings_seal(&rec);

    uint8_t page[RF_FLASH_PAGE];
    for (uint32_t i = 0; i < RF_FLASH_PAGE; i++) page[i] = 0xFFu;
    rf_settings_encode(&rec, page);
    uint32_t off = rf_settings_copy_off(t);
    rf_fl_err_t e = rf_fl_dev_write(dev, off, page, RF_FLASH_PAGE);
    if (e != RF_FL_OK) return e;

    const uint8_t *p = dev->ptr(dev->ctx, off);
    for (uint32_t i = 0; i < RF_FLASH_SECTOR; i++)
        if (p[i] != (i < RF_FLASH_PAGE ? page[i] : 0xFFu)) return RF_FL_VERIFY;
    rf_settings_t back;
    rf_settings_decode(p, &back);
    if (!rf_settings_valid(&back) || back.seq != seq) return RF_FL_VERIFY;
    if (saved) *saved = rec;
    return RF_FL_OK;
}
