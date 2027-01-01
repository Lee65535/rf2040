// SPDX-License-Identifier: MIT
/* Personality table (docs/m3-design.md §3.7, §4.4, §7.3); contract in rf_pers_lookup.h. Pure C. */
#include "rf_pers_lookup.h"
#include "store/rf_filerec.h"

#if defined(RF2040_HAVE_ISO15693) && RF2040_HAVE_ISO15693
#define PERS_15693 1
#else
#define PERS_15693 0
#endif

static void desc(rf_pers_desc_t *d, rf_pers_kind_t kind, uint8_t sm2, uint8_t uid_len, uint32_t img_len,
                 uint16_t blocks)
{
    d->kind = kind;
    d->sm2 = sm2;
    d->uid_len = uid_len;
    d->img_len = (uint16_t)img_len;
    d->blocks = blocks;
}

/* NTAG21x Mode type 1..3 -> pages (S10: 1 = 213, 2 = 215, 3 = 216); FILE 0x0403 = any -> 216 nominal */
static uint16_t ntag_pages(uint8_t tt)
{
    return tt == 0x01u ? 45u : tt == 0x02u ? 135u : 231u;
}

/* 15693 nominal block counts per Mode type (S10 X_RegPara.h:22-27; ISO15 has none: S11 FILE keeps 64) */
static uint16_t v15_nominal(uint8_t tt)
{
    switch (tt) {
    case 0x08u: return 28u;   /* iSLI */
    case 0x09u: return 28u;   /* iSLIX */
    case 0x0Au: return 80u;   /* iSLIX2 (O-17) */
    case 0x0Bu: return 8u;    /* iSLI_L */
    case 0x0Cu: return 64u;   /* TagIt HF-I Plus */
    case 0x0Fu: return 64u;   /* ISO15 */
    default:    return 0u;
    }
}

static bool row_flash(uint8_t hi, uint8_t tt, uint16_t rfconfig, rf_pers_desc_t *d)
{
    if (tt >= 0x01u && tt <= 0x03u) {
        const uint16_t p = ntag_pages(tt);
        desc(d, RF_PERS_NTAG, RF_PERS_SM2_NONE, 7u, (uint32_t)p * 4u, p);
        return true;
    }
    if (tt >= 0x04u && tt <= 0x07u) {
        const bool k4 = tt >= 0x06u;
        const bool b7 = (tt & 1u) != 0u;   /* 05, 07: 7-byte UID */
        desc(d, RF_PERS_MF1, RF_PERS_SM2_NONE, b7 ? 7u : 4u, k4 ? 4096u : 1024u, k4 ? 256u : 64u);
        return true;
    }
    if (v15_nominal(tt) != 0u) {
        if (!PERS_15693) {
            return false;
        }
        const uint16_t n = v15_nominal(tt);
        desc(d, RF_PERS_ISO15, RF_PERS_SM2_CHIP16, 8u, rf_img_15693_len(n), n);
        return true;
    }
    if (tt == 0x20u) {
        desc(d, RF_PERS_CHINA2, RF_PERS_SM2_CHIP8, 8u, RF_IMG_CHINA2_LEN, 0u);
        return true;
    }
    if (hi == RF_PERS_MODE_TAG && tt == 0x00u) {
        /* TAG, type NONE: the tag config byte picks FeliCa 212 (0x09); 424 (0x0A) is not built (G-55) */
        if ((rfconfig & 0xFFu) != 0x09u) {
            return false;
        }
        desc(d, RF_PERS_FELICA, RF_PERS_SM2_FELICA, 8u, RF_IMG_FEL_LEN, RF_IMG_FEL_USER + RF_IMG_FEL_SYS);
        return true;
    }
    return false;
}

static bool row_file(uint8_t tt, rf_pers_desc_t *d)
{
    d->src = RF_PERS_SRC_FILE;
    switch (tt) {
    case 0x03u:
        d->file = "ISO14A/NTAG21X.BIN";
        d->rec_size = 1024u;
        break;
    case 0x04u:
        d->file = "ISO14A/MF1_4B1K.BIN";
        d->rec_size = 1024u;
        break;
    case 0x05u:
        d->file = "ISO14A/MF1_7B1K.BIN";
        d->rec_size = 1024u;
        break;
    case 0x06u:
        d->file = "ISO14A/MF1_4B4K.BIN";
        d->rec_size = 4096u;
        break;
    case 0x07u:
        d->file = "ISO14A/MF1_7B4K.BIN";
        d->rec_size = 4096u;
        break;
    case 0x0Fu:
        if (!PERS_15693) {
            return false;
        }
        d->file = "ISO15/ISO15.BIN";
        d->rec_size = 512u;
        break;
    case 0x20u:
        d->file = "ISO14B/CHINA_ID.BIN";
        d->rec_size = 8u;
        break;
    case RF_FILEREC_FELICA_TT:
        d->file = RF_FILEREC_FELICA_PATH;
        d->rec_size = RF_IMG_FEL_LEN;
        /* The FILE type selects Lite-S directly. RFConfig only selects the
         * engine for an untyped TAG slot (0x0200), never a FILE record. */
        desc(d, RF_PERS_FELICA, RF_PERS_SM2_FELICA, 8u, RF_IMG_FEL_LEN, RF_IMG_FEL_USER + RF_IMG_FEL_SYS);
        return true;
    default:
        return false;
    }
    return row_flash(RF_PERS_MODE_FLASH, tt, 0u, d);
}

bool rf_pers_lookup(uint16_t mode, uint16_t rfconfig, rf_pers_desc_t *d)
{
    if (d == (rf_pers_desc_t *)0) {
        return false;
    }
    *d = (rf_pers_desc_t){ 0 };
    const uint8_t hi = (uint8_t)(mode >> 8);
    const uint8_t tt = (uint8_t)mode;
    d->tag_type = tt;
    if (mode == 0x0000u) {
        d->kind = RF_PERS_NONE;   /* stop + register reset (§3.7 row 0x0000) */
        return true;
    }
    bool ok = false;
    if (hi == RF_PERS_MODE_FLASH || hi == RF_PERS_MODE_TAG) {
        d->src = RF_PERS_SRC_SLOT;
        ok = row_flash(hi, tt, rfconfig, d);
    } else if (hi == RF_PERS_MODE_FILE) {
        ok = row_file(tt, d);
    }
    if (!ok) {
        *d = (rf_pers_desc_t){ 0 };
        d->tag_type = tt;
    }
    return ok;
}

rf_img_err_t rf_pers_resolve(rf_pers_desc_t *d, const uint8_t *img, uint32_t len, rf_img_info_t *info)
{
    rf_img_info_t local;
    rf_img_info_t *o = info != (rf_img_info_t *)0 ? info : &local;
    if (d == (rf_pers_desc_t *)0 || img == (const uint8_t *)0) {
        *o = (rf_img_info_t){ 0 };
        return RF_IMG_SHORT;
    }
    const rf_img_err_t e = rf_img_check((uint8_t)d->kind, rf_pers_desc_mode(d), img, len, o);
    if (e != RF_IMG_OK) {
        return e;
    }
    d->img_len = o->img_len;
    d->blocks = o->blocks;
    d->uid_len = o->uid_len;
    return RF_IMG_OK;
}
