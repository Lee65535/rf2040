// SPDX-License-Identifier: MIT
/* Slot image layouts: validators and writers (docs/m3-design.md §4.4). See rf_slot_img.h.
 * 15693 geometry table: facts from S11 X_15693_info (X_ISO15_App.c:13-125, MIT, © 2026 MCUer),
 * re-expressed as the §3.7 table; no S11 code. */
#include "rf_slot_img.h"

static bool all_ff(const uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        if (p[i] != 0xFFu) return false;
    return true;
}

static void copy(uint8_t *d, const uint8_t *s, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) d[i] = s[i];
}

static void info_clear(rf_img_info_t *o, uint8_t kind)
{
    uint8_t *p = (uint8_t *)o;
    for (uint32_t i = 0; i < sizeof *o; i++) p[i] = 0;
    o->kind = kind;
}

uint16_t rf_img_ntag_variant(uint8_t cc2)
{
    switch (cc2) {
    case 0x12u: return 213u;
    case 0x6Du: return 216u;
    default:    return 215u;   /* 0x3E and anything else (S11 X_Ntag.c:290-293) */
    }
}

uint16_t rf_img_ntag_pages(uint16_t variant)
{
    switch (variant) {
    case 213u: return 45u;
    case 215u: return 135u;
    case 216u: return 231u;
    default:   return 0u;
    }
}

uint16_t rf_img_15693_blocks(const uint8_t uid[8])
{
    if (uid[7] != 0xE0u) return 28u;
    switch (uid[6]) {
    case 0x07u:   /* TI Tag-it HF-I */
        switch (uid[5]) {
        case 0x00u: case 0x01u: case 0x81u: return 64u;
        case 0x80u: return 28u;
        case 0xC0u: case 0xC1u: case 0xC4u: case 0xC5u: return 8u;
        default: return 28u;
        }
    case 0x04u:   /* NXP ICODE */
        if (uid[5] == 0x01u) return (uid[4] & 0x18u) == 0x08u ? 80u : 28u;   /* SLIX2 : SLIX / SLI / other */
        if (uid[5] == 0x03u) return 8u;                                     /* SLIX-L */
        return 28u;
    case 0x02u:   /* ST LRI2K */
        return 64u;
    default:
        return 28u;
    }
}

int32_t rf_img_felica_block_off(uint8_t blk)
{
    if (blk < RF_IMG_FEL_USER) return (int32_t)(RF_IMG_FEL_HDR + 16u * blk);
    if (blk >= 0x80u && blk < 0x80u + RF_IMG_FEL_SYS)
        return (int32_t)(RF_IMG_FEL_HDR + 16u * (RF_IMG_FEL_USER + (uint32_t)(blk - 0x80u)));
    return -1;
}

rf_img_err_t rf_img_ntag(const uint8_t *img, uint32_t len, uint16_t expect, rf_img_info_t *o)
{
    info_clear(o, RF_PERS_NTAG);
    if (len < 16u) return RF_IMG_SHORT;
    uint16_t v = rf_img_ntag_variant(img[14]);
    uint32_t n = (uint32_t)rf_img_ntag_pages(v) * 4u;
    o->variant = v;
    o->blocks = rf_img_ntag_pages(v);
    o->img_len = (uint16_t)n;
    if (len < n) return RF_IMG_SHORT;
    if (all_ff(img, n)) return RF_IMG_BLANK;
    if (expect != 0u && expect != v) o->warn |= RF_IMG_W_MODE;
    o->uid_len = 7;
    o->uid[0] = img[0]; o->uid[1] = img[1]; o->uid[2] = img[2];
    copy(o->uid + 3, img + 4, 4);
    o->atqa[0] = 0x44u; o->atqa[1] = 0x00u; o->sak = 0x00u;
    if (img[3] != (uint8_t)(0x88u ^ img[0] ^ img[1] ^ img[2])) return RF_IMG_UID;
    if (img[8] != (uint8_t)(img[4] ^ img[5] ^ img[6] ^ img[7])) return RF_IMG_UID;
    if (img[0] == 0x88u || img[4] == 0x88u) return RF_IMG_UID;
    return RF_IMG_OK;
}

rf_img_err_t rf_img_mf1(const uint8_t *img, uint32_t len, uint8_t tag_type, rf_img_info_t *o)
{
    info_clear(o, RF_PERS_MF1);
    if (tag_type < 0x04u || tag_type > 0x07u) return RF_IMG_KIND;
    bool k4 = tag_type >= 0x06u;
    bool u7 = (tag_type & 1u) != 0u;
    uint32_t n = k4 ? 4096u : 1024u;
    o->variant = k4 ? 4u : 1u;
    o->blocks = (uint16_t)(n / 16u);
    o->img_len = (uint16_t)n;
    o->uid_len = u7 ? 7u : 4u;
    o->atqa[0] = (uint8_t)((u7 ? 0x40u : 0x00u) | (k4 ? 0x02u : 0x04u));
    o->atqa[1] = 0x00u;
    o->sak = k4 ? 0x18u : 0x08u;
    if (len < n) return RF_IMG_SHORT;
    if (all_ff(img, n)) return RF_IMG_BLANK;
    copy(o->uid, img, o->uid_len);
    if (img[0] == 0x88u) return RF_IMG_UID;
    if (u7) {
        if (img[3] == 0x88u) return RF_IMG_UID;
    } else if (img[4] != (uint8_t)(img[0] ^ img[1] ^ img[2] ^ img[3])) {
        o->warn |= RF_IMG_W_BCC;
    }
    return RF_IMG_OK;
}

rf_img_err_t rf_img_15693(const uint8_t *img, uint32_t len, uint8_t tag_type, rf_img_info_t *o)
{
    info_clear(o, RF_PERS_ISO15);
    if (len < RF_IMG_15693_HDR) return RF_IMG_SHORT;
    uint16_t nb = rf_img_15693_blocks(img);
    uint32_t n = rf_img_15693_len(nb);
    o->blocks = nb;
    o->img_len = (uint16_t)n;
    o->uid_len = 8;
    copy(o->uid, img, 8);
    o->afi = img[10];
    o->dsfid = img[11];
    if (nb > RF_IMG_15693_BLOCKS_MAX) return RF_IMG_UNSUPPORTED;
    if (len < n) return RF_IMG_SHORT;
    if (all_ff(img, n)) return RF_IMG_BLANK;
    if (img[7] != 0xE0u) o->warn |= RF_IMG_W_UID;
    if (img[8] | img[9] | img[12] | img[13] | img[14] | img[15]) o->warn |= RF_IMG_W_RSVD;
    if (tag_type == 0x0Cu && img[6] != 0x07u) o->warn |= RF_IMG_W_MODE;
    if (tag_type >= 0x08u && tag_type <= 0x0Bu && img[6] != 0x04u) o->warn |= RF_IMG_W_MODE;
    return RF_IMG_OK;
}

rf_img_err_t rf_img_china2(const uint8_t *img, uint32_t len, rf_img_info_t *o)
{
    info_clear(o, RF_PERS_CHINA2);
    o->img_len = RF_IMG_CHINA2_LEN;
    o->uid_len = 8;
    if (len < RF_IMG_CHINA2_LEN) return RF_IMG_SHORT;
    if (all_ff(img, RF_IMG_CHINA2_LEN)) return RF_IMG_BLANK;
    copy(o->uid, img, 8);
    return RF_IMG_OK;
}

rf_img_err_t rf_img_felica(const uint8_t *img, uint32_t len, rf_img_info_t *o)
{
    info_clear(o, RF_PERS_FELICA);
    o->img_len = (uint16_t)RF_IMG_FEL_LEN;
    o->blocks = RF_IMG_FEL_USER + RF_IMG_FEL_SYS;
    o->uid_len = 8;
    if (len < RF_IMG_FEL_LEN) return RF_IMG_SHORT;
    if (all_ff(img, RF_IMG_FEL_LEN)) return RF_IMG_BLANK;
    copy(o->uid, img, 8);
    o->sys_code = (uint16_t)((img[16] << 8) | img[17]);
    return RF_IMG_OK;
}

rf_img_err_t rf_img_check(uint8_t kind, uint16_t mode, const uint8_t *img, uint32_t len, rf_img_info_t *o)
{
    uint8_t tt = (uint8_t)mode;
    bool file = (mode >> 8) == 0x04u;
    switch (kind) {
    case RF_PERS_NTAG: {
        uint16_t expect = 0;
        if (!file) expect = tt == 0x01u ? 213u : tt == 0x02u ? 215u : tt == 0x03u ? 216u : 0u;
        return rf_img_ntag(img, len, expect, o);
    }
    case RF_PERS_MF1:    return rf_img_mf1(img, len, tt, o);
    case RF_PERS_ISO15:  return rf_img_15693(img, len, tt, o);
    case RF_PERS_CHINA2: return rf_img_china2(img, len, o);
    case RF_PERS_FELICA: return rf_img_felica(img, len, o);
    default:
        info_clear(o, kind);
        return RF_IMG_KIND;
    }
}

uint32_t rf_img_ntag_put(uint8_t *img, uint32_t max, const uint8_t *pages, uint16_t npages)
{
    uint32_t n = (uint32_t)npages * 4u;
    if (max < n) return 0;
    copy(img, pages, n);
    return n;
}

uint32_t rf_img_mf1_put(uint8_t *img, uint32_t max, const uint8_t *blocks, uint16_t nblocks)
{
    uint32_t n = (uint32_t)nblocks * 16u;
    if (max < n) return 0;
    copy(img, blocks, n);
    return n;
}

uint32_t rf_img_15693_put(uint8_t *img, uint32_t max, const uint8_t uid[8], uint8_t afi, uint8_t dsfid,
                          const uint8_t *mem, uint16_t nblocks)
{
    uint32_t n = rf_img_15693_len(nblocks);
    if (max < n) return 0;
    copy(img, uid, 8);
    for (uint32_t i = 8; i < RF_IMG_15693_HDR; i++) img[i] = 0;
    img[10] = afi;
    img[11] = dsfid;
    copy(img + RF_IMG_15693_HDR, mem, (uint32_t)nblocks * RF_IMG_15693_BLK);
    return n;
}

uint32_t rf_img_china2_put(uint8_t *img, uint32_t max, const uint8_t uid[8])
{
    if (max < RF_IMG_CHINA2_LEN) return 0;
    copy(img, uid, RF_IMG_CHINA2_LEN);
    return RF_IMG_CHINA2_LEN;
}

uint32_t rf_img_felica_put(uint8_t *img, uint32_t max, const uint8_t idm[8], const uint8_t pmm[8],
                           uint16_t sys_code, const uint8_t *user, const uint8_t *sysblk)
{
    if (max < RF_IMG_FEL_LEN) return 0;
    copy(img, idm, 8);
    copy(img + 8, pmm, 8);
    img[16] = (uint8_t)(sys_code >> 8);
    img[17] = (uint8_t)sys_code;
    copy(img + RF_IMG_FEL_HDR, user, 16u * RF_IMG_FEL_USER);
    copy(img + RF_IMG_FEL_HDR + 16u * RF_IMG_FEL_USER, sysblk, 16u * RF_IMG_FEL_SYS);
    return RF_IMG_FEL_LEN;
}
