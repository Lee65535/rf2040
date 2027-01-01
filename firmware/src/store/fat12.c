// SPDX-License-Identifier: MIT
/* FAT12 volume (docs/m3-design.md §7.2); see fat12.h. Written fresh for rf2040 from the FAT
 * on-disk format (Microsoft FAT specification facts: BPB offsets, 12-bit FAT packing, 32-byte
 * directory entries, VFAT long-name entries); geometry values per S11 `flash.c` (MIT). */
#include "fat12.h"

#include <stddef.h>

#define SEC_SHIFT       9u
#define DIRENT          32u
#define ENTS_PER_SEC    16u
#define FAT12_EOC_MIN   0xFF8u
#define FAT12_BAD       0xFF7u
#define LFN_MAX         255u

static inline uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline void wr16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static inline const uint8_t *sec(const fat12_dev_t *d, uint32_t lba)
{
    if (lba >= FAT12_SECTORS) {
        return NULL;
    }
    return d->sec(d->c, (uint16_t)lba);
}

static uint32_t log2_spc(uint32_t spc)
{
    uint32_t k = 0u;
    while (k < 8u && (1u << k) != spc) {
        k++;
    }
    return k;
}

static inline uint32_t root_secs(const fat12_bpb_t *b)
{
    return ((uint32_t)b->root_ents * DIRENT + FAT12_SECTOR - 1u) >> SEC_SHIFT;
}

static inline bool clus_ok(const fat12_bpb_t *b, uint32_t c)
{
    return c >= 2u && c < (uint32_t)b->nclus + 2u;
}

static inline uint32_t clus_lba(const fat12_bpb_t *b, uint32_t c)
{
    return (uint32_t)b->data_lba + ((c - 2u) << log2_spc(b->spc));
}

static const char k_readme_sfn[11] = { 'R', 'E', 'A', 'D', 'M', 'E', ' ', ' ', 'T', 'X', 'T' };

static bool eq11(const uint8_t *a, const char *b)
{
    for (uint32_t i = 0; i < 11u; i++) {
        if (a[i] != (uint8_t)b[i]) {
            return false;
        }
    }
    return true;
}

/* ---- check --------------------------------------------------------------- */

bool fat12_check(const fat12_dev_t *d, fat12_bpb_t *out)
{
    if (d == NULL || d->sec == NULL) {
        return false;
    }
    const uint8_t *s0 = sec(d, 0u);
    if (s0 == NULL) {
        return false;
    }
    fat12_bpb_t b;
    b.bps = rd16(s0 + 11);
    b.spc = s0[13];
    b.rsvd = rd16(s0 + 14);
    b.nfats = s0[16];
    b.root_ents = rd16(s0 + 17);
    uint32_t total = rd16(s0 + 19);
    const uint8_t media = s0[21];
    b.fatsz = rd16(s0 + 22);
    if (total == 0u) {
        total = rd32(s0 + 32);
    }
    if (b.bps != FAT12_SECTOR || b.spc == 0u || (b.spc & (b.spc - 1u)) != 0u || b.rsvd == 0u ||
        b.nfats == 0u || b.nfats > 2u || b.root_ents == 0u || total == 0u || total > FAT12_SECTORS ||
        (media != 0xF0u && media < 0xF8u) || b.fatsz == 0u) {
        return false;
    }
    b.total = (uint16_t)total;
    const uint32_t root_lba = (uint32_t)b.rsvd + (uint32_t)b.nfats * b.fatsz;
    const uint32_t data_lba = root_lba + root_secs(&b);
    if (data_lba >= total) {
        return false;
    }
    const uint32_t nclus = (total - data_lba) >> log2_spc(b.spc);
    if (nclus == 0u || nclus >= 4085u) {
        return false;
    }
    /* the FAT must hold entries 0 .. nclus + 1: 12 bits each */
    const uint32_t need = (nclus + 2u) + ((nclus + 2u + 1u) >> 1);
    if (((uint32_t)b.fatsz << SEC_SHIFT) < need) {
        return false;
    }
    b.root_lba = (uint16_t)root_lba;
    b.data_lba = (uint16_t)data_lba;
    b.nclus = (uint16_t)nclus;

    bool marked = s0[510] == 0x55u && s0[511] == 0xAAu;
    if (!marked && b.root_ents >= 2u) {
        const uint8_t *r = sec(d, root_lba);
        marked = r != NULL && eq11(r + DIRENT, k_readme_sfn);
    }
    if (!marked) {
        return false;
    }
    if (out != NULL) {
        *out = b;
    }
    return true;
}

/* ---- FAT ----------------------------------------------------------------- */

uint16_t fat12_fat_get(const fat12_dev_t *d, const fat12_bpb_t *b, uint16_t n)
{
    if (d == NULL || b == NULL || (uint32_t)n >= (uint32_t)b->nclus + 2u) {
        return 0xFFFFu;
    }
    const uint32_t off = (uint32_t)n + ((uint32_t)n >> 1);
    const uint32_t lba = (uint32_t)b->rsvd + (off >> SEC_SHIFT);
    const uint32_t i = off & (FAT12_SECTOR - 1u);
    const uint8_t *s = sec(d, lba);
    if (s == NULL) {
        return 0xFFFFu;
    }
    uint32_t lo = s[i], hi;
    if (i + 1u < FAT12_SECTOR) {
        hi = s[i + 1u];
    } else {
        const uint8_t *s2 = sec(d, lba + 1u);
        if (s2 == NULL) {
            return 0xFFFFu;
        }
        hi = s2[0];
    }
    const uint32_t v = lo | (hi << 8);
    return (uint16_t)((n & 1u) ? (v >> 4) : (v & 0xFFFu));
}

/* Follow the chain from c by k links. Returns the cluster, or 0 if the chain breaks first. */
static uint32_t chain_skip(const fat12_dev_t *d, const fat12_bpb_t *b, uint32_t c, uint32_t k)
{
    if (k > b->nclus) {
        return 0u;                    /* longer than any loop-free chain */
    }
    while (k-- != 0u) {
        if (!clus_ok(b, c)) {
            return 0u;
        }
        c = fat12_fat_get(d, b, (uint16_t)c);
    }
    return clus_ok(b, c) ? c : 0u;
}

/* ---- directory walk ---------------------------------------------------- */

typedef struct {
    const fat12_dev_t *d;
    const fat12_bpb_t *b;
    uint32_t clus;          /* 0: the fixed root region */
    uint32_t lba;           /* current sector */
    uint32_t sec_left;      /* sectors left in this cluster / the root region, current included */
    uint32_t idx;           /* next entry in the current sector */
    uint32_t ents_left;     /* root: entries left */
    uint32_t links;         /* clusters followed (loop guard) */
    const uint8_t *s;
    uint32_t cur_lba, cur_idx;
} dir_it_t;

static void dir_open(dir_it_t *it, const fat12_dev_t *d, const fat12_bpb_t *b, uint32_t clus)
{
    it->d = d;
    it->b = b;
    it->clus = clus;
    it->idx = 0u;
    it->links = 0u;
    it->s = NULL;
    if (clus == 0u) {
        it->lba = b->root_lba;
        it->sec_left = root_secs(b);
        it->ents_left = b->root_ents;
    } else {
        it->lba = clus_ok(b, clus) ? clus_lba(b, clus) : FAT12_SECTORS;
        it->sec_left = clus_ok(b, clus) ? b->spc : 0u;
        it->ents_left = 0xFFFFFFFFu;
    }
}

/* Next 32-byte entry, or NULL at the end (0x00 entry, end of region / chain, unreadable sector). */
static const uint8_t *dir_next(dir_it_t *it)
{
    for (;;) {
        if (it->ents_left == 0u) {
            return NULL;
        }
        if (it->idx >= ENTS_PER_SEC) {
            it->idx = 0u;
            it->s = NULL;
            it->lba++;
            it->sec_left--;
        }
        if (it->sec_left == 0u) {
            if (it->clus == 0u) {
                return NULL;
            }
            if (++it->links > it->b->nclus) {
                return NULL;
            }
            const uint32_t nx = fat12_fat_get(it->d, it->b, (uint16_t)it->clus);
            if (!clus_ok(it->b, nx)) {
                return NULL;
            }
            it->clus = nx;
            it->lba = clus_lba(it->b, nx);
            it->sec_left = it->b->spc;
        }
        if (it->s == NULL) {
            it->s = sec(it->d, it->lba);
            if (it->s == NULL) {
                return NULL;
            }
        }
        const uint8_t *e = it->s + it->idx * DIRENT;
        it->cur_lba = it->lba;
        it->cur_idx = it->idx;
        it->idx++;
        if (it->ents_left != 0xFFFFFFFFu) {
            it->ents_left--;
        }
        if (e[0] == 0x00u) {
            return NULL;
        }
        return e;
    }
}

/* ---- names ----------------------------------------------------------------- */

static inline uint8_t up(uint8_t c)
{
    return (c >= 'a' && c <= 'z') ? (uint8_t)(c - 'a' + 'A') : c;
}

static bool sfn_char_ok(uint8_t c)
{
    if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) {
        return true;
    }
    switch (c) {
    case '!': case '#': case '$': case '%': case '&': case '\'': case '(': case ')':
    case '-': case '@': case '^': case '_': case '`': case '{': case '}': case '~':
        return true;
    default:
        return false;
    }
}

/* path component [p, p + n) -> 11-byte SFN if it is a valid 8.3 name */
static bool to83(const char *p, uint32_t n, uint8_t out[11])
{
    for (uint32_t i = 0; i < 11u; i++) {
        out[i] = ' ';
    }
    uint32_t i = 0u, k = 0u;
    while (i < n && p[i] != '.') {
        const uint8_t c = up((uint8_t)p[i]);
        if (k >= 8u || !sfn_char_ok(c)) {
            return false;
        }
        out[k++] = c;
        i++;
    }
    if (k == 0u) {
        return false;
    }
    if (i < n) {
        i++;                                            /* the dot */
        if (i == n) {
            return false;
        }
        k = 8u;
        while (i < n) {
            const uint8_t c = up((uint8_t)p[i]);
            if (k >= 11u || !sfn_char_ok(c)) {
                return false;
            }
            out[k++] = c;
            i++;
        }
    }
    return true;
}

uint8_t fat12_lfn_checksum(const char sfn[11])
{
    uint32_t s = 0u;
    for (uint32_t i = 0; i < 11u; i++) {
        s = (((s & 1u) << 7) | (s >> 1)) + (uint8_t)sfn[i];
        s &= 0xFFu;
    }
    return (uint8_t)s;
}

/* LFN character offsets inside a 32-byte LFN entry (13 UCS-2 characters) */
static const uint8_t k_lfn_off[13] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };

typedef struct {
    uint8_t  name[LFN_MAX + 1u];  /* ASCII, upper-cased; 0xFF for a non-ASCII character */
    uint32_t len;                 /* characters before the 0x0000 terminator */
    uint8_t  expect;              /* next sequence number expected (counting down to 1) */
    uint8_t  nent;                /* entries in the run (the sequence number of the 0x40 entry) */
    uint8_t  chk;
    uint8_t  valid;               /* a complete run is waiting for its SFN entry */
    uint8_t  active;
} lfn_t;

static void lfn_entry(lfn_t *l, const uint8_t *e)
{
    const uint8_t ord = e[0];
    const uint32_t seq = ord & 0x1Fu;
    if ((ord & 0xA0u) != 0u || e[11] != FAT12_ATTR_LFN || e[12] != 0u || rd16(e + 26) != 0u) {
        l->active = l->valid = 0u;
        return;
    }
    if ((ord & 0x40u) != 0u) {
        l->active = 1u;
        l->valid = 0u;
        l->expect = (uint8_t)seq;
        l->nent = (uint8_t)seq;
        l->chk = e[13];
        l->len = 0xFFFFFFFFu;
        if (seq == 0u || seq * 13u > 20u * 13u) {
            l->active = 0u;
            return;
        }
    } else if (!l->active || seq != l->expect || e[13] != l->chk) {
        l->active = 0u;
        l->valid = 0u;
        return;
    }
    const uint32_t base = (seq - 1u) * 13u;
    for (uint32_t k = 0; k < 13u; k++) {
        const uint32_t ch = rd16(e + k_lfn_off[k]);
        const uint32_t pos = base + k;
        if (ch == 0x0000u) {
            /* Only the last chunk may have a terminator. An exact 13-character
             * name can fill one entry or have a separate NUL + padding entry. */
            if (seq != l->nent) {
                l->active = l->valid = 0u;
                return;
            }
            for (uint32_t j = k + 1u; j < 13u; j++) {
                if (rd16(e + k_lfn_off[j]) != 0xFFFFu) {
                    l->active = l->valid = 0u;
                    return;
                }
            }
            l->len = pos;
            break;
        }
        if (pos < LFN_MAX) {
            l->name[pos] = ch < 0x80u ? up((uint8_t)ch) : 0xFFu;
        }
    }
    l->expect--;
    if (l->expect == 0u) {
        l->active = 0u;
        l->valid = 1u;
        if (l->len == 0xFFFFFFFFu) {
            /* no terminator: the name fills all nent entries (13·N characters). Not `seq`, which
             * is 1 here (review fix: a 26-character name came out as 13). */
            l->len = (uint32_t)l->nent * 13u;
        }
        if (l->len > LFN_MAX) {
            l->valid = 0u;
        }
    }
}

static bool lfn_match(const lfn_t *l, const char *p, uint32_t n)
{
    if (l->len != n) {
        return false;
    }
    for (uint32_t i = 0; i < n; i++) {
        const uint8_t c = (uint8_t)p[i];
        if (c >= 0x80u || l->name[i] != up(c)) {
            return false;
        }
    }
    return true;
}

/* Search directory clus (0 = root) for component [p, p + n). */
static bool dir_find(const fat12_dev_t *d, const fat12_bpb_t *b, uint32_t clus, const char *p,
                     uint32_t n, fat12_ent_t *e)
{
    uint8_t sfn[11];
    const bool has83 = to83(p, n, sfn);
    lfn_t l;
    l.active = 0u;
    l.valid = 0u;
    l.len = 0u;
    dir_it_t it;
    dir_open(&it, d, b, clus);
    const uint8_t *x;
    while ((x = dir_next(&it)) != NULL) {
        if (x[0] == 0xE5u) {
            l.active = 0u;
            l.valid = 0u;
            continue;
        }
        if ((x[11] & 0x3Fu) == FAT12_ATTR_LFN) {
            lfn_entry(&l, x);
            continue;
        }
        const bool lfn_ok = l.valid && fat12_lfn_checksum((const char *)x) == l.chk;
        l.valid = 0u;
        l.active = 0u;
        if ((x[11] & FAT12_ATTR_VOLUME) != 0u) {
            continue;
        }
        bool hit = false;
        if (has83) {
            hit = true;
            for (uint32_t i = 0; i < 11u; i++) {
                if (up(x[i]) != sfn[i]) {
                    hit = false;
                    break;
                }
            }
        }
        if (!hit && lfn_ok) {
            hit = lfn_match(&l, p, n);
        }
        if (hit) {
            for (uint32_t i = 0; i < 11u; i++) {
                e->name[i] = (char)x[i];
            }
            e->attr = x[11];
            e->clus = rd16(x + 26);
            e->size = (x[11] & FAT12_ATTR_DIR) != 0u ? 0u : rd32(x + 28);
            e->dir_lba = (uint16_t)it.cur_lba;
            e->dir_idx = (uint16_t)it.cur_idx;
            return true;
        }
    }
    return false;
}

bool fat12_find(const fat12_dev_t *d, const fat12_bpb_t *b, const char *path, fat12_ent_t *e)
{
    if (d == NULL || d->sec == NULL || b == NULL || path == NULL || e == NULL) {
        return false;
    }
    const char *p = path;
    while (*p == '/') {
        p++;
    }
    if (*p == '\0') {
        return false;
    }
    uint32_t clus = 0u;
    uint32_t depth = 0u;
    for (;;) {
        uint32_t n = 0u;
        while (p[n] != '\0' && p[n] != '/') {
            n++;
        }
        if (n == 0u || n > LFN_MAX || ++depth > 32u) {
            return false;
        }
        fat12_ent_t t;
        if (!dir_find(d, b, clus, p, n, &t)) {
            return false;
        }
        p += n;
        while (*p == '/') {
            p++;
        }
        if (*p == '\0') {
            *e = t;
            return true;
        }
        if ((t.attr & FAT12_ATTR_DIR) == 0u) {
            return false;
        }
        /* A damaged directory entry must not redirect a nested file lookup
         * into the root. Paths never accept "." or "..". */
        if (!clus_ok(b, t.clus)) {
            return false;
        }
        clus = t.clus;
    }
}

/* ---- read / locate ------------------------------------------------------------ */

bool fat12_chain_complete(const fat12_dev_t *d, const fat12_bpb_t *b, const fat12_ent_t *e)
{
    if (d == NULL || b == NULL || e == NULL || e->size == 0u) {
        return false;
    }
    const uint32_t last = (e->size - 1u) >> (log2_spc(b->spc) + SEC_SHIFT);
    const uint32_t c = chain_skip(d, b, e->clus, last);
    if (c == 0u) {
        return false;
    }
    const uint16_t end = fat12_fat_get(d, b, (uint16_t)c);
    if (end < FAT12_EOC_MIN || end > 0xFFFu) {
        return false;
    }
    if (e->dir_lba < b->data_lba) {
        return true;          /* the root occupies fixed sectors outside all chains */
    }
    /* Any two intersecting FAT chains share their last cluster. Check the
     * enclosing directory and every other root chain, including README and
     * sibling folders. All root chains together fit in nclus on a valid disk.
     * This is a bounded metadata guard, not a recursive file-system check. */
    const uint32_t dir = 2u + (((uint32_t)e->dir_lba - b->data_lba) >> log2_spc(b->spc));
    dir_it_t it;
    dir_open(&it, d, b, 0u);
    const uint8_t *entry;
    uint32_t budget = b->nclus;
    bool parent = false;
    while ((entry = dir_next(&it)) != NULL) {
        if (entry[0] == 0xE5u || (entry[11] & FAT12_ATTR_VOLUME) != 0u) {
            continue;       /* deleted entry, volume label or LFN fragment */
        }
        uint32_t link = rd16(entry + 26);
        if (link == 0u) {
            continue;       /* empty file */
        }
        while (clus_ok(b, link)) {
            if (budget == 0u || link == c) {
                return false;
            }
            budget--;
            if (link == dir && (entry[11] & FAT12_ATTR_DIR) != 0u) {
                parent = true;
            }
            link = fat12_fat_get(d, b, (uint16_t)link);
        }
        if (link < FAT12_EOC_MIN || link > 0xFFFu) {
            return false;
        }
    }
    return parent;
}

bool fat12_locate(const fat12_dev_t *d, const fat12_bpb_t *b, const fat12_ent_t *e, uint32_t off,
                  uint16_t *lba)
{
    if (d == NULL || b == NULL || e == NULL || off >= e->size) {
        return false;
    }
    const uint32_t sh = log2_spc(b->spc) + SEC_SHIFT;
    const uint32_t c = chain_skip(d, b, e->clus, off >> sh);
    if (c == 0u) {
        return false;
    }
    const uint32_t l = clus_lba(b, c) + ((off >> SEC_SHIFT) & ((uint32_t)b->spc - 1u));
    if (l >= b->total) {
        return false;
    }
    if (lba != NULL) {
        *lba = (uint16_t)l;
    }
    return true;
}

uint32_t fat12_read(const fat12_dev_t *d, const fat12_bpb_t *b, const fat12_ent_t *e, uint32_t off,
                    uint8_t *dst, uint32_t n)
{
    if (d == NULL || b == NULL || e == NULL || dst == NULL || off >= e->size) {
        return 0u;
    }
    if (n > e->size - off) {
        n = e->size - off;
    }
    const uint32_t csh = log2_spc(b->spc) + SEC_SHIFT;
    const uint32_t cbytes = 1u << csh;
    uint32_t c = chain_skip(d, b, e->clus, off >> csh);
    uint32_t links = off >> csh;
    uint32_t done = 0u;
    while (done < n && c != 0u) {
        const uint32_t in_c = off & (cbytes - 1u);
        const uint32_t lba = clus_lba(b, c) + (in_c >> SEC_SHIFT);
        const uint8_t *s = lba < b->total ? sec(d, lba) : NULL;
        if (s == NULL) {
            break;
        }
        const uint32_t in_s = off & (FAT12_SECTOR - 1u);
        uint32_t k = FAT12_SECTOR - in_s;
        if (k > n - done) {
            k = n - done;
        }
        for (uint32_t i = 0; i < k; i++) {
            dst[done + i] = s[in_s + i];
        }
        done += k;
        off += k;
        if ((off & (cbytes - 1u)) == 0u && done < n) {
            if (++links > b->nclus) {
                break;
            }
            const uint32_t nx = fat12_fat_get(d, b, (uint16_t)c);
            c = clus_ok(b, nx) ? nx : 0u;
        }
    }
    return done;
}

/* ---- format ------------------------------------------------------------- */

#define FMT_DATE 0x5C21u      /* 2026-01-01: ((2026 - 1980) << 9) | (1 << 5) | 1 */

static const char k_readme[] =
    "rf2040 NFC storage\r\n"
    "\r\n"
    "FILE tags (Mode 0x04tt). TagAddr selects record n at n x size.\r\n"
    "\r\n"
    "ISO14A/NTAG21X.BIN   NTAG21x         1024 B\r\n"
    "ISO14A/MF1_4B1K.BIN  MF1 1K 4B UID   1024 B\r\n"
    "ISO14A/MF1_7B1K.BIN  MF1 1K 7B UID   1024 B\r\n"
    "ISO14A/MF1_4B4K.BIN  MF1 4K 4B UID   4096 B\r\n"
    "ISO14A/MF1_7B4K.BIN  MF1 4K 7B UID   4096 B\r\n"
    "ISO15/ISO15.BIN      ISO 15693        512 B\r\n"
    "ISO14B/CHINA_ID.BIN  China ID           8 B\r\n"
    FAT12_FELICA_DIR_NAME "/FELICA.BIN  0x0430     402 B\r\n"
    "\r\n"
    "Settings are not stored in this drive.\r\n";
_Static_assert(sizeof k_readme - 1u <= FAT12_SECTOR, "README.TXT fits its one cluster");

static void put_dirent(uint8_t *e, const char *name11, uint8_t attr, uint32_t clus, uint32_t size)
{
    for (uint32_t i = 0; i < 11u; i++) {
        e[i] = (uint8_t)name11[i];
    }
    e[11] = attr;
    for (uint32_t i = 12u; i < DIRENT; i++) {
        e[i] = 0u;
    }
    if ((attr & FAT12_ATTR_VOLUME) == 0u) {
        wr16(e + 16, FMT_DATE);      /* create date */
        wr16(e + 18, FMT_DATE);      /* access date */
        wr16(e + 24, FMT_DATE);      /* write date */
    } else {
        wr16(e + 24, FMT_DATE);
    }
    wr16(e + 26, clus);
    wr32(e + 28, size);
}

static void fat_set(uint8_t *fat, uint32_t n, uint32_t v)
{
    const uint32_t off = n + (n >> 1);
    if ((n & 1u) != 0u) {
        fat[off] = (uint8_t)((fat[off] & 0x0Fu) | ((v << 4) & 0xF0u));
        fat[off + 1u] = (uint8_t)(v >> 4);
    } else {
        fat[off] = (uint8_t)v;
        fat[off + 1u] = (uint8_t)((fat[off + 1u] & 0xF0u) | ((v >> 8) & 0x0Fu));
    }
}

/* Formatted geometry: cluster 2 is LBA 3. Keeping the fifth directory at the
 * end of the disk preserves the first free cluster (7) and contiguous free space. */
#define FELICA_DIR_CLUSTER (FAT12_FELICA_DIR_LBA - 1u)
_Static_assert(sizeof FAT12_FELICA_DIR_NAME - 1u == 13u, "Lite-S fills one LFN entry");

static void put_lfn_dir(uint8_t *l, const char *name, uint32_t len, const char sfn[11], uint32_t clus)
{
    l[0] = 0x41u;               /* last logical entry, sequence 1 */
    l[11] = FAT12_ATTR_LFN;
    l[13] = fat12_lfn_checksum(sfn);
    for (uint32_t k = 0; k < 13u; k++) {
        const uint32_t ch = k < len ? (uint8_t)name[k] : (k == len ? 0x0000u : 0xFFFFu);
        wr16(l + k_lfn_off[k], ch);
    }
    put_dirent(l + DIRENT, sfn, FAT12_ATTR_DIR, clus, 0u);
}

static void put_dots(uint8_t *dsec, uint32_t clus)
{
    put_dirent(dsec, ".          ", FAT12_ATTR_DIR, clus, 0u);
    put_dirent(dsec + DIRENT, "..         ", FAT12_ATTR_DIR, 0u, 0u);
}

void fat12_format_felica_dir(uint8_t out[FAT12_SECTOR])
{
    put_dots(out, FELICA_DIR_CLUSTER);
    for (uint32_t i = 2u * DIRENT; i < FAT12_SECTOR; i++) {
        out[i] = 0u;
    }
}

uint32_t fat12_format(uint8_t out[FAT12_FORMAT_BYTES])
{
    for (uint32_t i = 0; i < FAT12_FORMAT_BYTES; i++) {
        out[i] = 0u;
    }
    /* sector 0: boot sector + BPB */
    uint8_t *s = out;
    static const uint8_t k_head[11] = { 0xEB, 0x3C, 0x90, 'M', 'S', 'D', 'O', 'S', '5', '.', '0' };
    for (uint32_t i = 0; i < 11u; i++) {
        s[i] = k_head[i];
    }
    wr16(s + 11, FAT12_SECTOR);     /* BPB_BytsPerSec */
    s[13] = 1u;                     /* BPB_SecPerClus */
    wr16(s + 14, 1u);               /* BPB_RsvdSecCnt */
    s[16] = 1u;                     /* BPB_NumFATs */
    wr16(s + 17, 16u);              /* BPB_RootEntCnt */
    wr16(s + 19, FAT12_SECTORS);    /* BPB_TotSec16 */
    s[21] = 0xF8u;                  /* BPB_Media */
    wr16(s + 22, 1u);               /* BPB_FATSz16 */
    wr16(s + 24, 1u);               /* BPB_SecPerTrk */
    wr16(s + 26, 1u);               /* BPB_NumHeads */
    s[36] = 0x80u;                  /* BS_DrvNum */
    s[38] = 0x29u;                  /* BS_BootSig */
    wr32(s + 39, 0x20400001u);      /* BS_VolID [inf] */
    static const char k_label[11] = { 'P', 'I', 'C', 'O', '_', 'U', 'D', 'I', 'S', 'K', ' ' };
    static const char k_fstype[8] = { 'F', 'A', 'T', '1', '2', ' ', ' ', ' ' };
    for (uint32_t i = 0; i < 11u; i++) {
        s[43 + i] = (uint8_t)k_label[i];
    }
    for (uint32_t i = 0; i < 8u; i++) {
        s[54 + i] = (uint8_t)k_fstype[i];
    }
    s[510] = 0x55u;
    s[511] = 0xAAu;

    /* sector 1: FAT. Entries 0/1 reserved; clusters 2..6 and 254 allocated. */
    uint8_t *fat = out + 1u * FAT12_SECTOR;
    fat_set(fat, 0u, 0xFF8u);
    fat_set(fat, 1u, 0xFFFu);
    for (uint32_t c = 2u; c <= 6u; c++) {
        fat_set(fat, c, 0xFFFu);
    }
    fat_set(fat, FELICA_DIR_CLUSTER, 0xFFFu);

    /* sector 2: root directory (16 entries) */
    uint8_t *root = out + 2u * FAT12_SECTOR;
    put_dirent(root + 0u * DIRENT, k_label, FAT12_ATTR_VOLUME, 0u, 0u);
    put_dirent(root + 1u * DIRENT, k_readme_sfn, FAT12_ATTR_ARCHIVE, 2u, sizeof k_readme - 1u);
    put_dirent(root + 2u * DIRENT, "ISO14A     ", FAT12_ATTR_DIR, 3u, 0u);
    put_dirent(root + 3u * DIRENT, "ISO14B     ", FAT12_ATTR_DIR, 4u, 0u);
    put_dirent(root + 4u * DIRENT, "ISO15      ", FAT12_ATTR_DIR, 5u, 0u);
    put_lfn_dir(root + 5u * DIRENT, "Amiibo", 6u, "AMIIBO     ", 6u);
    put_lfn_dir(root + 7u * DIRENT, FAT12_FELICA_DIR_NAME, sizeof FAT12_FELICA_DIR_NAME - 1u,
                "FELICA~1   ", FELICA_DIR_CLUSTER);

    /* sector 3 = cluster 2: README.TXT */
    uint8_t *rd = out + 3u * FAT12_SECTOR;
    for (uint32_t i = 0; i + 1u < sizeof k_readme; i++) {
        rd[i] = (uint8_t)k_readme[i];
    }

    /* sectors 4..7 = clusters 3..6: empty directories with "." and ".." */
    for (uint32_t c = 3u; c <= 6u; c++) {
        put_dots(out + (c + 1u) * FAT12_SECTOR, c);
    }
    return FAT12_FORMAT_BYTES;
}
