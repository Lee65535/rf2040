// SPDX-License-Identifier: MIT
/* ISO 15693-3 request parser, slot / mask helpers, builders and response parsers (iso15693_cmd.h;
 * docs/m2c-iso15693-design.md §9.1). The tag-path functions (parse_req, inv_slot, mask_match) are RF_RAMFUNC: no
 * libc (copies through volatile stores so they never become memcpy / memset calls), no division, no 64-bit shift. */
#include "iso15693_cmd.h"

bool RF_RAMFUNC(iso15693_parse_req)(const uint8_t *d, uint32_t n, iso15693_req_t *r)
{
    if (!d || !r || n < 2u)
        return false;
    volatile uint8_t *vu = r->uid;
    volatile uint8_t *vm = r->mask;
    for (uint32_t i = 0; i < 8u; i++) {
        vu[i] = 0;
        vm[i] = 0;
    }
    const uint8_t fl = d[0], cmd = d[1];
    r->flags = fl;
    r->cmd = cmd;
    r->mfg = 0;
    r->inventory = (fl & ISO15693_REQ_INVENTORY) ? 1u : 0u;
    r->addressed = 0;
    r->selected = 0;
    r->afi_present = 0;
    r->afi = 0;
    r->nslots = 0;
    r->mask_len = 0;
    r->par = 0;
    r->par_len = 0;

    uint32_t i = 2;
    if (ISO15693_IS_CUSTOM(cmd)) {
        if (i >= n)
            return false;
        r->mfg = d[i++];
    }
    if (r->inventory) {
        r->afi_present = (fl & ISO15693_REQ_AFI) ? 1u : 0u;
        r->nslots = (fl & ISO15693_REQ_NB_SLOTS_1) ? 1u : 16u;
        if (r->afi_present) {
            if (i >= n)
                return false;
            r->afi = d[i++];
        }
        if (i >= n)
            return false;
        const uint32_t ml = d[i++];
        if (ml > (r->nslots == 1u ? ISO15693_MASK_MAX_1 : ISO15693_MASK_MAX_16))
            return false;
        const uint32_t mb = (ml + 7u) >> 3;
        if (n - i < mb)
            return false;
        for (uint32_t k = 0; k < mb; k++)
            vm[k] = d[i + k];
        if (ml & 7u)
            vm[mb - 1u] = (uint8_t)(vm[mb - 1u] & ((1u << (ml & 7u)) - 1u));   /* pad bits ignored */
        r->mask_len = (uint8_t)ml;
        i += mb;
    } else {
        r->selected = (fl & ISO15693_REQ_SELECT) ? 1u : 0u;
        r->addressed = (fl & ISO15693_REQ_ADDRESS) ? 1u : 0u;
        if (r->addressed) {
            if (n - i < 8u)
                return false;
            for (uint32_t k = 0; k < 8u; k++)
                vu[k] = d[i + k];
            i += 8u;
        }
    }
    if (n - i > 255u)
        return false;
    r->par = d + i;
    r->par_len = (uint8_t)(n - i);
    return true;
}

uint8_t RF_RAMFUNC(iso15693_inv_slot)(const uint8_t uid[8], uint8_t mask_len)
{
    if (mask_len > ISO15693_MASK_MAX_16)
        return 0;
    const uint32_t byte = (uint32_t)mask_len >> 3, sh = (uint32_t)mask_len & 7u;
    uint32_t v = (uint32_t)uid[byte] >> sh;
    if (sh > 4u)
        v |= (uint32_t)uid[byte + 1u] << (8u - sh);   /* straddles two bytes (byte <= 6 here) */
    return (uint8_t)(v & 0x0Fu);
}

bool RF_RAMFUNC(iso15693_mask_match)(const uint8_t uid[8], const uint8_t *mask, uint8_t mask_len)
{
    if (mask_len > ISO15693_MASK_MAX_1)
        return false;
    const uint32_t full = (uint32_t)mask_len >> 3, rem = (uint32_t)mask_len & 7u;
    for (uint32_t i = 0; i < full; i++)
        if (uid[i] != mask[i])
            return false;
    if (rem) {
        const uint32_t m = (1u << rem) - 1u;
        if (((uid[full] ^ mask[full]) & m) != 0u)
            return false;
    }
    return true;
}

size_t iso15693_build_inventory(uint8_t *out, uint8_t flags_base, bool one_slot, bool afi_en, uint8_t afi,
                                uint8_t mask_len, const uint8_t *mask)
{
    if (!out || mask_len > (one_slot ? ISO15693_MASK_MAX_1 : ISO15693_MASK_MAX_16) || (mask_len && !mask))
        return 0;
    size_t i = 0;
    out[i++] = (uint8_t)(flags_base | ISO15693_REQ_INVENTORY | (afi_en ? ISO15693_REQ_AFI : 0u) |
                         (one_slot ? ISO15693_REQ_NB_SLOTS_1 : 0u));
    out[i++] = ISO15693_CMD_INVENTORY;
    if (afi_en)
        out[i++] = afi;
    out[i++] = mask_len;
    const size_t mb = ((size_t)mask_len + 7u) >> 3;
    for (size_t k = 0; k < mb; k++)
        out[i + k] = mask[k];
    if (mask_len & 7u)
        out[i + mb - 1u] &= (uint8_t)((1u << (mask_len & 7u)) - 1u);
    return i + mb;
}

size_t iso15693_build_req(uint8_t *out, size_t max, uint8_t flags, uint8_t cmd, const uint8_t *uid,
                          const uint8_t *par, size_t par_len)
{
    if (!out || (par_len && !par))
        return 0;
    const bool custom = ISO15693_IS_CUSTOM(cmd) && par_len > 0u;
    const size_t hdr = 2u + (uid ? 8u : 0u);
    if (max < hdr || par_len > max - hdr)   /* no wrap */
        return 0;
    size_t i = 0;
    out[i++] = (uint8_t)(uid ? (flags | ISO15693_REQ_ADDRESS) : (flags & (uint8_t)~ISO15693_REQ_ADDRESS));
    out[i++] = cmd;
    size_t p = 0;
    if (custom)
        out[i++] = par[p++];                         /* IC mfg code precedes the UID */
    if (uid)
        for (size_t k = 0; k < 8u; k++)
            out[i++] = uid[k];
    while (p < par_len)
        out[i++] = par[p++];
    return i;
}

bool iso15693_parse_inventory_rsp(const uint8_t *d, size_t n, uint8_t *dsfid, uint8_t uid[8])
{
    if (!d || n != ISO15693_INV_RSP_LEN || (d[0] & ISO15693_RSP_ERROR))
        return false;
    if (dsfid)
        *dsfid = d[1];
    if (uid)
        for (size_t i = 0; i < 8u; i++)
            uid[i] = d[2u + i];
    return true;
}

bool iso15693_parse_sysinfo(const uint8_t *d, size_t n, iso15693_sysinfo_t *s)
{
    if (!d || !s || n < 10u || (d[0] & ISO15693_RSP_ERROR))
        return false;
    const uint8_t info = d[1];
    const size_t need = 10u + ((info & ISO15693_SYSINFO_DSFID) ? 1u : 0u) + ((info & ISO15693_SYSINFO_AFI) ? 1u : 0u) +
                        ((info & ISO15693_SYSINFO_MEM) ? 2u : 0u) + ((info & ISO15693_SYSINFO_ICREF) ? 1u : 0u);
    if (n != need)
        return false;
    s->info = info;
    s->has = (uint8_t)(info & 0x0Fu);
    for (size_t i = 0; i < 8u; i++)
        s->uid[i] = d[2u + i];
    s->dsfid = 0;
    s->afi = 0;
    s->nblocks = 0;
    s->bsize = 0;
    s->ic_ref = 0;
    size_t i = 10;
    if (info & ISO15693_SYSINFO_DSFID)
        s->dsfid = d[i++];
    if (info & ISO15693_SYSINFO_AFI)
        s->afi = d[i++];
    if (info & ISO15693_SYSINFO_MEM) {
        s->nblocks = (uint16_t)(d[i] + 1u);
        s->bsize = (uint8_t)((d[i + 1u] & 0x1Fu) + 1u);
        i += 2u;
    }
    if (info & ISO15693_SYSINFO_ICREF)
        s->ic_ref = d[i++];
    return true;
}

int iso15693_rsp_error(const uint8_t *d, size_t n)
{
    if (!d || n == 0u)
        return -1;
    if (!(d[0] & ISO15693_RSP_ERROR))
        return 0;
    if (n != 2u || d[1] == 0u)
        return -1;
    return d[1];
}
