// SPDX-License-Identifier: MIT
/* FILE_TAG records (docs/m3-design.md §7.3); see rf_filerec.h. Written fresh for rf2040. */
#include "rf_filerec.h"
#include "rf_slot_img.h"

#include <stddef.h>

static const rf_filerec_desc_t k_recs[] = {
    { 0x03u, 1024u, "ISO14A/NTAG21X.BIN" },
    { 0x04u, 1024u, "ISO14A/MF1_4B1K.BIN" },
    { 0x05u, 1024u, "ISO14A/MF1_7B1K.BIN" },
    { 0x06u, 4096u, "ISO14A/MF1_4B4K.BIN" },
    { 0x07u, 4096u, "ISO14A/MF1_7B4K.BIN" },
    { 0x0Fu, 512u,  "ISO15/ISO15.BIN" },
    { 0x20u, 8u,    "ISO14B/CHINA_ID.BIN" },
    { RF_FILEREC_FELICA_TT, RF_IMG_FEL_LEN, RF_FILEREC_FELICA_PATH },
};

const rf_filerec_desc_t *rf_filerec_lookup(uint8_t tt)
{
    for (uint32_t i = 0; i < sizeof k_recs / sizeof k_recs[0]; i++) {
        if (k_recs[i].tt == tt) {
            return &k_recs[i];
        }
    }
    return NULL;
}

bool rf_filerec_find(const fat12_dev_t *d, const fat12_bpb_t *b, uint8_t tt, uint32_t tagaddr,
                     fat12_ent_t *e, uint32_t *off)
{
    const rf_filerec_desc_t *r = rf_filerec_lookup(tt);
    if (r == NULL || tagaddr > 0xFFFFu) {
        return false;
    }
    fat12_ent_t f;
    if (!fat12_find(d, b, r->path, &f) || (f.attr & FAT12_ATTR_DIR) != 0u) {
        return false;
    }
    const uint32_t o = tagaddr * r->size;         /* <= 0xFFFF * 4096 < 2^28 */
    if (o >= f.size || f.size - o < r->size) {
        return false;
    }
    /* A padded slot dump would put every subsequent IDm at the wrong offset.
     * Also reject incomplete copies and cyclic chains before a packed record
     * can overwrite a neighbour. Other formats retain their legacy tail rules. */
    if (tt == RF_FILEREC_FELICA_TT &&
        (f.size % RF_IMG_FEL_LEN != 0u || !fat12_chain_complete(d, b, &f))) {
        return false;
    }
    if (e != NULL) {
        *e = f;
    }
    if (off != NULL) {
        *off = o;
    }
    return true;
}

uint32_t rf_filerec_read(const fat12_dev_t *d, const fat12_bpb_t *b, uint8_t tt, uint32_t tagaddr,
                         uint8_t *dst, uint32_t max)
{
    fat12_ent_t f;
    uint32_t o;
    if (dst == NULL || !rf_filerec_find(d, b, tt, tagaddr, &f, &o)) {
        return 0u;
    }
    const uint32_t size = rf_filerec_lookup(tt)->size;
    if (max < size) {
        return 0u;
    }
    return fat12_read(d, b, &f, o, dst, size) == size ? size : 0u;
}

uint32_t rf_filerec_plan(const fat12_dev_t *d, const fat12_bpb_t *b, uint8_t tt, uint32_t tagaddr,
                         rf_filerec_seg_t *seg, uint32_t max)
{
    fat12_ent_t f;
    uint32_t o;
    if (seg == NULL || !rf_filerec_find(d, b, tt, tagaddr, &f, &o)) {
        return 0u;
    }
    if (tt == RF_FILEREC_FELICA_TT && (f.attr & FAT12_ATTR_RO) != 0u) {
        return 0u;
    }
    const uint32_t size = rf_filerec_lookup(tt)->size;
    uint32_t n = 0u, done = 0u;
    while (done < size) {
        uint16_t lba;
        if (n >= max || !fat12_locate(d, b, &f, o + done, &lba)) {
            return 0u;
        }
        const uint32_t in_s = (o + done) & (FAT12_SECTOR - 1u);
        uint32_t k = FAT12_SECTOR - in_s;
        if (k > size - done) {
            k = size - done;
        }
        seg[n].lba = lba;
        seg[n].sec_off = (uint16_t)in_s;
        seg[n].len = (uint16_t)k;
        seg[n].rec_off = (uint16_t)done;
        n++;
        done += k;
    }
    return n;
}

uint32_t rf_filerec_erase_blocks(const rf_filerec_seg_t *seg, uint32_t n, uint16_t *blk, uint32_t max)
{
    uint32_t m = 0u;
    if (seg == NULL || blk == NULL) {
        return 0u;
    }
    for (uint32_t i = 0; i < n; i++) {
        const uint16_t x = (uint16_t)(seg[i].lba / RF_FILEREC_SEC_PER_ERASE);
        bool seen = false;
        for (uint32_t j = 0; j < m; j++) {
            if (blk[j] == x) {
                seen = true;
                break;
            }
        }
        if (!seen && m < max) {
            blk[m++] = x;
        }
    }
    return m;
}
