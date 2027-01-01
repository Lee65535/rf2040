// SPDX-License-Identifier: MIT
/* Host test of the FAT12 volume and the FILE_TAG records (docs/m3-design.md §7.2, §7.3, §12.1
 * test_fat12; src/store/fat12.[ch], src/store/rf_filerec.[ch], tools/fat12_check.py):
 *  - fat12_format: the image is accepted by fat12_check with the S11 geometry, README.TXT / the five
 *    directories (Amiibo and FeliCa Lite-S by LFN and by SFN) are found and the rest of the volume is free;
 *    the image passes tools/fat12_check.py (stdlib Python, always) and, when
 *    mtools is installed, `mdir` / `mcopy` (else SKIP: mtools is not on the build host);
 *  - fat12_check: the S11 rule (0x55AA, or README.TXT in root entry 1) and every BPB rejection;
 *  - foreign volumes written by an independent mini FAT writer in this file (a host reformat): 1-2
 *    FATs, 16..512 root entries, 1..8 sectors per cluster, 1-4 reserved sectors, multi-sector FATs,
 *    fragmented files, LFN names (S11's "ISO14A/MF1_4B1K_NAME.TXT", "Amiibo/key_retail.bin"), NT
 *    lower-case 8.3 names, deleted entries, a directory spanning several clusters, nested paths:
 *    find (case variants), read (whole, random slices), locate (byte-exact against the image), the
 *    FILE_TAG plan / read / erase blocks; every image also passes fat12_check.py;
 *  - fat12_check.py rejects corrupted images (cross-link, LFN checksum, size/chain mismatch, lost
 *    cluster, loop, differing FAT copies) and the C reader terminates on them;
 *  - fuzz: random metadata corruption of foreign images; every call terminates (ASan/UBSan clean).
 * Pure: links src/store/fat12.c + rf_filerec.c (run.sh M3_PURE). */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>

#include "fat12.h"
#include "rf_filerec.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t g_rng = 0xFA712u;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5;
    return g_rng;
}

static char g_dir[512];           /* where the image files go (the test executable's directory) */
static const char *g_py;

/* ---- device over an image --------------------------------------------- */

#define VOL_BYTES (FAT12_SECTORS * FAT12_SECTOR)
typedef struct { uint8_t *img; uint32_t nsec; } mem_t;
static const uint8_t *mem_sec(void *c, uint16_t lba)
{
    mem_t *m = c;
    return lba < m->nsec ? m->img + (uint32_t)lba * FAT12_SECTOR : NULL;
}

static int write_img(const char *name, const uint8_t *img, uint32_t n, char *path, size_t pmax)
{
    snprintf(path, pmax, "%s/%s", g_dir, name);
    FILE *f = fopen(path, "wb");
    if (!f) return 0;
    int ok = fwrite(img, 1, n, f) == n;
    return fclose(f) == 0 && ok;
}

static int py_check(const uint8_t *img, const char *tag, const char *extra)
{
    char path[700], cmd[4096];
    if (!write_img(tag, img, VOL_BYTES, path, sizeof path)) return -1;
    snprintf(cmd, sizeof cmd, "\"%s\" -I ../../tools/fat12_check.py -q %s \"%s\" > \"%s.log\" 2>&1",
             g_py, extra ? extra : "", path, path);
    int rc = system(cmd);
    if (rc == -1) return -1;
    return WEXITSTATUS(rc);
}

/* ---- independent mini FAT writer (a "host" that formats and writes files) ---- */

typedef struct {
    uint8_t img[VOL_BYTES];
    uint32_t spc, nfats, root_ents, fatsz, rsvd, total, media;
    uint32_t root_lba, data_lba, nclus, cbytes;
} vol_t;

static void fat_put(vol_t *v, uint32_t n, uint32_t val)
{
    for (uint32_t k = 0; k < v->nfats; k++) {
        uint8_t *f = v->img + (v->rsvd + k * v->fatsz) * 512;
        uint32_t o = n + n / 2;
        if (n & 1) {
            f[o] = (uint8_t)((f[o] & 0x0F) | ((val << 4) & 0xF0));
            f[o + 1] = (uint8_t)(val >> 4);
        } else {
            f[o] = (uint8_t)val;
            f[o + 1] = (uint8_t)((f[o + 1] & 0xF0) | ((val >> 8) & 0x0F));
        }
    }
}

static uint32_t fat_val(const vol_t *v, uint32_t n)
{
    const uint8_t *f = v->img + v->rsvd * 512;
    uint32_t o = n + n / 2, x = f[o] | (f[o + 1] << 8);
    return (n & 1) ? x >> 4 : x & 0xFFF;
}

static void vol_init(vol_t *v, uint32_t spc, uint32_t nfats, uint32_t root_ents, uint32_t fatsz,
                     uint32_t rsvd, uint32_t total)
{
    memset(v->img, 0xFF, sizeof v->img);   /* erased flash outside what is written */
    v->spc = spc; v->nfats = nfats; v->root_ents = root_ents; v->fatsz = fatsz; v->rsvd = rsvd;
    v->total = total; v->media = 0xF8;
    v->root_lba = rsvd + nfats * fatsz;
    v->data_lba = v->root_lba + (root_ents * 32 + 511) / 512;
    v->nclus = (total - v->data_lba) / spc;
    v->cbytes = spc * 512;
    memset(v->img, 0, v->data_lba * 512);
    uint8_t *s = v->img;
    s[0] = 0xEB; s[1] = 0x3C; s[2] = 0x90;
    memcpy(s + 3, "MSWIN4.1", 8);
    s[11] = 0; s[12] = 2; s[13] = (uint8_t)spc; s[14] = (uint8_t)rsvd; s[15] = 0; s[16] = (uint8_t)nfats;
    s[17] = (uint8_t)root_ents; s[18] = (uint8_t)(root_ents >> 8);
    s[19] = (uint8_t)total; s[20] = (uint8_t)(total >> 8); s[21] = (uint8_t)v->media;
    s[22] = (uint8_t)fatsz; s[23] = (uint8_t)(fatsz >> 8);
    s[38] = 0x29; memcpy(s + 43, "HOST VOLUME", 11); memcpy(s + 54, "FAT12   ", 8);
    s[510] = 0x55; s[511] = 0xAA;
    fat_put(v, 0, 0xF00 | v->media);
    fat_put(v, 1, 0xFFF);
}

static uint32_t clus_lba(const vol_t *v, uint32_t c) { return v->data_lba + (c - 2) * v->spc; }

/* allocate n clusters (random free ones when frag, else the first free run) and chain them */
static uint32_t alloc_chain(vol_t *v, uint32_t n, int frag, uint32_t *list)
{
    uint32_t got = 0;
    for (uint32_t tries = 0; got < n && tries < 100000; tries++) {
        uint32_t c = frag ? 2 + rnd() % v->nclus : 2 + tries;
        if (c >= v->nclus + 2) break;
        if (fat_val(v, c) != 0) continue;
        int dup = 0;
        for (uint32_t i = 0; i < got; i++) if (list[i] == c) dup = 1;
        if (dup) continue;
        list[got++] = c;
        fat_put(v, c, 0xFFF);   /* reserve */
    }
    if (got < n) return 0;
    for (uint32_t i = 0; i < n; i++) fat_put(v, list[i], i + 1 < n ? list[i + 1] : 0xFFF);
    for (uint32_t i = 0; i < n; i++) memset(v->img + clus_lba(v, list[i]) * 512, 0, v->cbytes);
    return list[0];
}

static int isalnum_c(char c)
{
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
}

static int is83(const char *s, int *lower_base, int *lower_ext)
{
    size_t n = strlen(s), i = 0, k = 0;
    int up = 0, lo = 0, eup = 0, elo = 0;
    while (i < n && s[i] != '.') {
        char c = s[i];
        if (k >= 8 || !(isalnum_c(c) || strchr("!#$%&'()-@^_`{}~", c))) return 0;
        if (c >= 'a' && c <= 'z') lo = 1;
        if (c >= 'A' && c <= 'Z') up = 1;
        i++; k++;
    }
    if (k == 0) return 0;
    if (i < n) {
        i++;
        if (i == n) return 0;
        k = 0;
        while (i < n) {
            char c = s[i];
            if (k >= 3 || !(isalnum_c(c) || strchr("!#$%&'()-@^_`{}~", c))) return 0;
            if (c >= 'a' && c <= 'z') elo = 1;
            if (c >= 'A' && c <= 'Z') eup = 1;
            i++; k++;
        }
    }
    if ((up && lo) || (eup && elo)) return 0;   /* mixed case needs an LFN */
    *lower_base = lo; *lower_ext = elo;
    return 1;
}

static uint8_t lfn_sum(const uint8_t *sfn)
{
    uint8_t s = 0;
    for (int i = 0; i < 11; i++) s = (uint8_t)((((s & 1) << 7) | (s >> 1)) + sfn[i]);
    return s;
}

/* directory slot iterator for the writer: returns a pointer to a free entry run of `need` slots */
static uint8_t *dir_slots(vol_t *v, uint32_t dclus, uint32_t need)
{
    for (int pass = 0; pass < 2; pass++) {
        /* collect the directory's entry pointers */
        static uint8_t *ents[8192];
        uint32_t ne = 0;
        if (dclus == 0) {
            for (uint32_t i = 0; i < v->root_ents; i++) ents[ne++] = v->img + v->root_lba * 512 + i * 32;
        } else {
            uint32_t c = dclus, guard = 0;
            while (c >= 2 && c < v->nclus + 2 && guard++ < v->nclus) {
                for (uint32_t i = 0; i < v->cbytes / 32; i++) ents[ne++] = v->img + clus_lba(v, c) * 512 + i * 32;
                uint32_t nx = fat_val(v, c);
                if (nx >= 0xFF8) break;
                c = nx;
            }
        }
        /* free run at the end (after the last used entry) */
        uint32_t last = 0;
        for (uint32_t i = 0; i < ne; i++) if (ents[i][0] != 0) last = i + 1;
        if (last + need <= ne) {
            /* contiguous in memory only within a sector; the writer uses per-slot pointers */
            static uint8_t *run[32];
            for (uint32_t i = 0; i < need; i++) run[i] = ents[last + i];
            return (uint8_t *)run;    /* array of slot pointers */
        }
        if (dclus == 0 || pass == 1) return NULL;
        /* grow the directory by one cluster */
        uint32_t c = dclus;
        while (fat_val(v, c) < 0xFF8) c = fat_val(v, c);
        uint32_t nc[1];
        if (!alloc_chain(v, 1, 1, nc)) return NULL;
        fat_put(v, c, nc[0]);
    }
    return NULL;
}

/* add a directory entry: LFN entries when the name is not a plain 8.3 name; returns the SFN slot */
static uint8_t *add_entry(vol_t *v, uint32_t dclus, const char *name, uint8_t attr, uint32_t clus,
                          uint32_t size, uint32_t *seq_tail)
{
    uint8_t sfn[11];
    memset(sfn, ' ', 11);
    int lb = 0, le = 0;
    int plain = is83(name, &lb, &le);
    const char *dot = strrchr(name, '.');
    size_t bl = dot ? (size_t)(dot - name) : strlen(name);
    char t[12] = "";
    if (!plain) snprintf(t, sizeof t, "~%u", (unsigned)++*seq_tail);   /* unique numeric tail */
    const uint32_t blmax = 8u - (uint32_t)strlen(t);
    uint32_t k = 0;
    for (size_t i = 0; i < bl && k < blmax; i++) {
        char c = name[i];
        if (c == ' ' || c == '.') continue;
        if (c >= 'a' && c <= 'z') c = (char)(c - 32);
        if (!isalnum_c(c) && !strchr("!#$%&'()-@^_`{}~", c)) c = '_';
        sfn[k++] = (uint8_t)c;
    }
    memcpy(sfn + k, t, strlen(t));
    if (dot) {
        for (size_t i = 1, e = 8; dot[i] && e < 11; i++) {
            char c = dot[i];
            if (c >= 'a' && c <= 'z') c = (char)(c - 32);
            if (!isalnum_c(c) && !strchr("!#$%&'()-@^_`{}~", c)) c = '_';
            sfn[e++] = (uint8_t)c;
        }
    }
    size_t nl = strlen(name);
    uint32_t nlfn = plain ? 0 : (uint32_t)((nl + 12) / 13);
    /* a deleted entry in front of every 3rd file, to be skipped */
    int del = dclus != 0 && (rnd() % 3) == 0;    /* not in the root: it may hold only 16 entries */
    uint8_t **slots = (uint8_t **)dir_slots(v, dclus, nlfn + 1 + (uint32_t)del);
    if (!slots) return NULL;
    uint32_t si = 0;
    if (del) {
        uint8_t *d = slots[si++];
        memset(d, 0, 32);
        memcpy(d, sfn, 11);
        d[0] = 0xE5;
        d[11] = 0x20;
    }
    uint8_t chk = lfn_sum(sfn);
    static const uint8_t off[13] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
    for (uint32_t n = nlfn; n >= 1; n--) {
        uint8_t *l = slots[si++];
        memset(l, 0, 32);
        l[0] = (uint8_t)(n | (n == nlfn ? 0x40 : 0));
        l[11] = 0x0F;
        l[13] = chk;
        for (uint32_t j = 0; j < 13; j++) {
            size_t pos = (n - 1) * 13 + j;
            uint32_t ch = pos < nl ? (uint8_t)name[pos] : (pos == nl ? 0x0000 : 0xFFFF);
            l[off[j]] = (uint8_t)ch;
            l[off[j] + 1] = (uint8_t)(ch >> 8);
        }
    }
    uint8_t *e = slots[si];
    memset(e, 0, 32);
    memcpy(e, sfn, 11);
    e[11] = attr;
    if (plain) e[12] = (uint8_t)((lb ? 0x08 : 0) | (le ? 0x10 : 0));   /* NT lower-case bits */
    e[26] = (uint8_t)clus; e[27] = (uint8_t)(clus >> 8);
    e[28] = (uint8_t)size; e[29] = (uint8_t)(size >> 8); e[30] = (uint8_t)(size >> 16); e[31] = (uint8_t)(size >> 24);
    return e;
}

static uint32_t g_seq;

static uint32_t mkdir_(vol_t *v, uint32_t parent, const char *name)
{
    uint32_t c[1];
    if (!alloc_chain(v, 1, 1, c)) return 0;
    uint8_t *d = v->img + clus_lba(v, c[0]) * 512;
    memset(d, 0, 64);
    memset(d, ' ', 11); d[0] = '.'; d[11] = 0x10; d[26] = (uint8_t)c[0]; d[27] = (uint8_t)(c[0] >> 8);
    memset(d + 32, ' ', 11); d[32] = '.'; d[33] = '.'; d[43] = 0x10;
    d[58] = (uint8_t)parent; d[59] = (uint8_t)(parent >> 8);
    if (!add_entry(v, parent, name, 0x10, c[0], 0, &g_seq)) return 0;
    return c[0];
}

typedef struct {
    char path[128];
    uint8_t *data;
    uint32_t size;
    uint32_t chain[512];
    uint32_t nch;
} hfile_t;

static int mkfile(vol_t *v, uint32_t dclus, const char *dirpath, const char *name, uint32_t size,
                  int frag, hfile_t *f)
{
    snprintf(f->path, sizeof f->path, "%s%s%s", dirpath, dirpath[0] ? "/" : "", name);
    f->size = size;
    f->data = malloc(size ? size : 1);
    for (uint32_t i = 0; i < size; i++) f->data[i] = (uint8_t)rnd();
    f->nch = (size + v->cbytes - 1) / v->cbytes;
    uint32_t first = 0;
    if (f->nch) {
        first = alloc_chain(v, f->nch, frag, f->chain);
        if (!first) return 0;
        for (uint32_t i = 0; i < size; i++)
            v->img[clus_lba(v, f->chain[i / v->cbytes]) * 512 + i % v->cbytes] = f->data[i];
    }
    return add_entry(v, dclus, name, 0x20, first, size, &g_seq) != NULL;
}

/* ---- tests ------------------------------------------------------------------ */

static void format_image(uint8_t img[VOL_BYTES])
{
    CHECK(fat12_format(img) == FAT12_FORMAT_BYTES, "format size");
    fat12_format_felica_dir(img + 255 * 512);
}

static void test_format(void)
{
    static uint8_t img[VOL_BYTES], img2[FAT12_FORMAT_BYTES];
    memset(img, 0xFF, sizeof img);
    format_image(img);
    fat12_format(img2);
    CHECK(memcmp(img, img2, FAT12_FORMAT_BYTES) == 0, "format is a constant");
    mem_t m = { img, FAT12_SECTORS };
    fat12_dev_t d = { mem_sec, &m };
    fat12_bpb_t b;
    CHECK(fat12_check(&d, &b), "format accepted");
    CHECK(b.bps == 512 && b.spc == 1 && b.rsvd == 1 && b.nfats == 1 && b.root_ents == 16 &&
          b.total == 256 && b.fatsz == 1 && b.root_lba == 2 && b.data_lba == 3 && b.nclus == 253,
          "S11 geometry");
    CHECK(memcmp(img + 3, "MSDOS5.0", 8) == 0 && img[21] == 0xF8 && memcmp(img + 43, "PICO_UDISK ", 11) == 0 &&
          img[510] == 0x55 && img[511] == 0xAA, "OEM, media, label, signature");
    CHECK(memcmp(img + 2 * 512, "PICO_UDISK ", 11) == 0 && img[2 * 512 + 11] == 0x08, "label entry");
    CHECK(memcmp(img + 2 * 512 + 32, "README  TXT", 11) == 0, "README in root entry 1");
    for (uint16_t c = 0; c <= 6; c++)
        CHECK(fat12_fat_get(&d, &b, c) >= 0xFF8, "FAT[%u] = %03X", c, fat12_fat_get(&d, &b, c));
    for (uint16_t c = 7; c < 254; c++)
        CHECK(fat12_fat_get(&d, &b, c) == 0, "FAT[%u] free", c);
    CHECK(fat12_fat_get(&d, &b, 254) >= 0xFF8, "last cluster allocated to FeliCa Lite-S");
    CHECK(fat12_fat_get(&d, &b, 255) == 0xFFFF, "FAT entry beyond nclus + 1");

    fat12_ent_t e;
    static const char *names[] = { "README.TXT", "/README.TXT", "readme.txt", "ReadMe.Txt", "//README.TXT" };
    for (int i = 0; i < 5; i++)
        CHECK(fat12_find(&d, &b, names[i], &e) && e.clus == 2 && e.attr == 0x20 && e.dir_lba == 2 &&
              e.dir_idx == 1, "find %s", names[i]);
    fat12_find(&d, &b, "README.TXT", &e);
    uint8_t buf[600];
    CHECK(e.size > 100 && e.size <= 512, "README size %u", e.size);
    CHECK(fat12_read(&d, &b, &e, 0, buf, sizeof buf) == e.size && memcmp(buf, img + 3 * 512, e.size) == 0 &&
          memcmp(buf, "rf2040 NFC storage", 18) == 0, "read README");
    buf[e.size < sizeof buf ? e.size : sizeof buf - 1] = 0;
    CHECK(strstr((const char *)buf, "FeliCa Lite-S/FELICA.BIN") && strstr((const char *)buf, "402"),
          "README advertises packed FeliCa Lite-S records");
    CHECK(fat12_read(&d, &b, &e, 10, buf, 5) == 5 && memcmp(buf, img + 3 * 512 + 10, 5) == 0, "slice");
    CHECK(fat12_read(&d, &b, &e, e.size, buf, 5) == 0, "read at EOF");
    uint16_t lba = 0;
    CHECK(fat12_locate(&d, &b, &e, 0, &lba) && lba == 3, "locate README");
    CHECK(!fat12_locate(&d, &b, &e, e.size, &lba), "locate at EOF");
    static const char *dirs[] = { "ISO14A", "iso14b", "ISO15", "Amiibo", "AMIIBO", "amiibo", "/Amiibo" };
    static const uint16_t dcl[] = { 3, 4, 5, 6, 6, 6, 6 };
    for (int i = 0; i < 7; i++)
        CHECK(fat12_find(&d, &b, dirs[i], &e) && (e.attr & FAT12_ATTR_DIR) && e.clus == dcl[i] && e.size == 0,
              "dir %s", dirs[i]);
    CHECK(memcmp(img + 2 * 512 + 6 * 32, "AMIIBO     ", 11) == 0 && img[2 * 512 + 5 * 32 + 11] == 0x0F,
          "Amiibo = LFN + SFN AMIIBO");
    CHECK(fat12_find(&d, &b, "FeliCa Lite-S", &e) && e.attr == FAT12_ATTR_DIR && e.clus == 254 &&
          fat12_find(&d, &b, "FELICA~1", &e) && e.clus == 254, "Lite-S directory by long and short names");
    uint8_t *lfn = img + 2 * 512 + 7 * 32, *sfn = lfn + 32, *dir = img + 255 * 512;
    CHECK(lfn[0] == 0x41 && lfn[11] == 0x0F && lfn[13] == lfn_sum(sfn) &&
          memcmp(sfn, "FELICA~1   ", 11) == 0, "one full-length LFN followed by matching SFN");
    static const uint8_t pos[] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
    for (size_t i = 0; i < sizeof pos; i++)
        CHECK(lfn[pos[i]] == "FeliCa Lite-S"[i] && !lfn[pos[i] + 1], "FeliCa Lite-S LFN char %zu", i);
    CHECK(dir[0] == '.' && dir[26] == 254 && dir[32] == '.' && dir[33] == '.' && dir[58] == 0 && !dir[64],
          "fresh dot entries point to self and root");
    lfn[13] ^= 1;
    CHECK(!fat12_find(&d, &b, "FeliCa Lite-S", &e), "a stale LFN cannot redirect the Lite-S path");
    lfn[13] ^= 1;
    CHECK(!fat12_find(&d, &b, "ISO14A/MF1_4B1K.BIN", &e), "no files created");
    CHECK(!fat12_find(&d, &b, "FeliCa Lite-S/FELICA.BIN", &e), "no placeholder Lite-S card");
    /* A corrupt directory entry cannot turn an explicit save into an
     * overwrite of README or another folder on the formatted disk. */
    uint8_t *entry = dir + 64;
    memcpy(entry, "FELICA  BIN", 11);
    entry[11] = 0x20; entry[28] = 0x92; entry[29] = 1;
    for (uint8_t c = 2; c <= 6; c++) {
        entry[26] = c;
        rf_filerec_seg_t seg;
        CHECK(!rf_filerec_read(&d, &b, 0x30, 0, buf, sizeof buf) &&
              !rf_filerec_plan(&d, &b, 0x30, 0, &seg, 1), "root cross-link to cluster %u", c);
    }
    memset(entry, 0, 32);
    CHECK(!fat12_find(&d, &b, "PICO_UDISK", &e), "the label is not a file");
    CHECK(!fat12_find(&d, &b, "README.TXT/x", &e), "through a file");
    CHECK(!fat12_find(&d, &b, "", &e) && !fat12_find(&d, &b, "/", &e) && !fat12_find(&d, &b, NULL, &e),
          "empty paths");
    CHECK(fat12_find(&d, &b, "ISO14A//", &e) && e.clus == 3, "trailing slashes");
    CHECK(fat12_find(&d, &b, "ISO14A/..", &e) == false, "no dot handling (8.3 '..' is not valid)");
    CHECK(rf_filerec_read(&d, &b, 0x04, 0, buf, sizeof buf) == 0, "FILE record missing");

    /* the complete formatted image, including the final directory sector */
    int rc = py_check(img, "fat12_format.img", NULL);
    CHECK(rc == 0, "fat12_check.py on the formatted image: rc %d", rc);
    char path[700], cmd[4096];
    snprintf(path, sizeof path, "%s/fat12_format.img", g_dir);
    snprintf(cmd, sizeof cmd, "\"%s\" -I ../../tools/fat12_check.py -q --extract README.TXT \"%s.readme\" \"%s\"",
             g_py, path, path);
    rc = system(cmd);
    char rp[720];
    snprintf(rp, sizeof rp, "%s.readme", path);
    FILE *f = fopen(rp, "rb");
    uint8_t pyb[600];
    size_t pn = f ? fread(pyb, 1, sizeof pyb, f) : 0;
    if (f) fclose(f);
    fat12_find(&d, &b, "README.TXT", &e);
    CHECK(rc == 0 && pn == e.size && memcmp(pyb, img + 3 * 512, pn) == 0, "python extract == README");

    /* mtools when installed */
    if (system("command -v mdir >/dev/null 2>&1 && command -v mcopy >/dev/null 2>&1") == 0) {
        snprintf(cmd, sizeof cmd, "mdir -i \"%s\" ::/ > \"%s.mdir\" 2>&1 && mcopy -n -i \"%s\" ::README.TXT \"%s.mcopy\"",
                 path, path, path, path);
        rc = system(cmd);
        snprintf(rp, sizeof rp, "%s.mcopy", path);
        f = fopen(rp, "rb");
        pn = f ? fread(pyb, 1, sizeof pyb, f) : 0;
        if (f) fclose(f);
        CHECK(rc == 0 && pn == e.size && memcmp(pyb, img + 3 * 512, pn) == 0, "mtools mdir/mcopy");
        printf("  mtools: mdir + mcopy PASS\n");
    } else {
        printf("  SKIP mtools (mdir/mcopy not installed; fat12_check.py covers the image)\n");
    }

    /* S11 rule: no signature but README in root entry 1 -> accepted; neither -> rejected */
    img[510] = 0;
    CHECK(fat12_check(&d, &b), "README rule without 0x55AA");
    img[2 * 512 + 32] = 'X';
    CHECK(!fat12_check(&d, &b), "no signature, no README");
    img[2 * 512 + 32] = 'R';
    img[510] = 0x55;
}

static void test_bpb_reject(void)
{
    static uint8_t img[VOL_BYTES];
    mem_t m = { img, FAT12_SECTORS };
    fat12_dev_t d = { mem_sec, &m };
    fat12_bpb_t b;
    struct { uint32_t off, len, val; int ok; const char *what; } mut[] = {
        { 11, 2, 1024, 0, "bps 1024" }, { 11, 2, 256, 0, "bps 256" },
        { 13, 1, 0, 0, "spc 0" }, { 13, 1, 3, 0, "spc 3" }, { 13, 1, 2, 1, "spc 2" },
        { 14, 2, 0, 0, "rsvd 0" }, { 14, 2, 4, 1, "rsvd 4" }, { 16, 1, 0, 0, "nfats 0" },
        { 16, 1, 3, 0, "nfats 3" }, { 16, 1, 2, 1, "nfats 2" }, { 17, 2, 0, 0, "root 0" },
        { 17, 2, 512, 1, "root 512" }, { 17, 2, 8000, 0, "root beyond the volume" },
        { 19, 2, 300, 0, "total 300" }, { 19, 2, 200, 1, "total 200" }, { 19, 2, 3, 0, "total 3 (no data)" },
        { 21, 1, 0x00, 0, "media 0" }, { 21, 1, 0xF0, 1, "media F0" }, { 21, 1, 0xF7, 0, "media F7" },
        { 22, 2, 0, 0, "fatsz 0" }, { 22, 2, 300, 0, "fatsz 300" },
    };
    for (size_t i = 0; i < sizeof mut / sizeof mut[0]; i++) {
        memset(img, 0xFF, sizeof img);
        format_image(img);
        for (uint32_t k = 0; k < mut[i].len; k++) img[mut[i].off + k] = (uint8_t)(mut[i].val >> (8 * k));
        int ok = fat12_check(&d, &b);
        /* README rule: the moved root may not show README; keep the signature so only the BPB decides */
        CHECK(ok == mut[i].ok, "%s: %d", mut[i].what, ok);
    }
    /* TotSec16 0 -> TotSec32 */
    memset(img, 0xFF, sizeof img);
    format_image(img);
    img[19] = img[20] = 0;
    img[32] = 200; img[33] = img[34] = img[35] = 0;
    CHECK(fat12_check(&d, &b) && b.total == 200, "TotSec32 200");
    img[32] = 0x2C; img[33] = 0x01;
    CHECK(!fat12_check(&d, &b), "TotSec32 300");
    /* FAT too small: 2 sectors/cluster... use spc 1, fatsz 1, but total 256 is fine; make a volume
     * whose clusters need > 1 FAT sector: impossible at 256 sectors (342 entries per sector), so the
     * check is exercised via a short-device: sector 0 unreadable */
    mem_t m0 = { img, 0 };
    fat12_dev_t d0 = { mem_sec, &m0 };
    CHECK(!fat12_check(&d0, &b), "sector 0 unreadable");
    CHECK(!fat12_check(NULL, &b), "NULL dev");
}

typedef struct { uint32_t spc, nfats, root, fatsz, rsvd, total; } geo_t;

static int build_foreign(vol_t *v, const geo_t *g, hfile_t *files, uint32_t *nfiles, int frag)
{
    g_seq = 0;
    vol_init(v, g->spc, g->nfats, g->root, g->fatsz, g->rsvd, g->total);
    uint32_t n = 0;
    uint8_t *lab = add_entry(v, 0, "HOSTVOL", 0x08, 0, 0, &g_seq);
    if (!lab) return 0;
    uint32_t a = mkdir_(v, 0, "ISO14A"), bb = mkdir_(v, 0, "ISO14B"), c = mkdir_(v, 0, "ISO15");
    uint32_t am = mkdir_(v, 0, "Amiibo");
    uint32_t deep = mkdir_(v, 0, "deep dir");
    uint32_t er = deep ? mkdir_(v, deep, "er") : 0;
    if (!a || !bb || !c || !am || !er) return 0;
    if (!mkfile(v, 0, "", "README.TXT", 300, frag, &files[n++])) return 0;
    uint32_t fel = mkdir_(v, 0, "Felica Lite-S");
    if (!fel || !mkfile(v, fel, "Felica Lite-S", "felica.bin", 3 * 402, frag, &files[n++])) return 0;
    if (!mkfile(v, a, "ISO14A", "MF1_4B1K.BIN", 3 * 1024 + 100, frag, &files[n++])) return 0;
    if (!mkfile(v, a, "ISO14A", "MF1_4B4K.BIN", 2 * 4096, frag, &files[n++])) return 0;
    if (!mkfile(v, a, "ISO14A", "MF1_4B1K_NAME.TXT", 77, frag, &files[n++])) return 0;
    if (!mkfile(v, a, "ISO14A", "ntag21x.bin", 1024, frag, &files[n++])) return 0;
    if (!mkfile(v, bb, "ISO14B", "CHINA_ID.BIN", 5 * 8, frag, &files[n++])) return 0;
    if (!mkfile(v, c, "ISO15", "ISO15.BIN", 2 * 512, frag, &files[n++])) return 0;
    if (!mkfile(v, am, "Amiibo", "key_retail.bin", 160, frag, &files[n++])) return 0;
    if (!mkfile(v, am, "Amiibo", "all.bin", 1500, frag, &files[n++])) return 0;
    if (!mkfile(v, am, "Amiibo", "allname.txt", 0, frag, &files[n++])) return 0;
    if (!mkfile(v, am, "Amiibo", "ABCDEFGH.I", 10, frag, &files[n++])) return 0;
    if (!mkfile(v, er, "deep dir/er", "a file name with spaces and more than 26 characters.txt", 700,
                frag, &files[n++])) return 0;
    /* a crowded directory: up to 40 more files (several directory clusters at spc 1..2), as many as
     * the volume has clusters for */
    int ncrowd = (int)v->nclus - 30;
    if (ncrowd > 40) ncrowd = 40;
    for (int i = 0; i < ncrowd; i++) {
        char nm[32];
        snprintf(nm, sizeof nm, i & 1 ? "File number %02d.dat" : "F%02d.DAT", i);
        if (!mkfile(v, er, "deep dir/er", nm, (uint32_t)(rnd() % 1200), frag, &files[n++])) return 0;
    }
    *nfiles = n;
    return 1;
}

static void check_foreign(vol_t *v, const geo_t *g, hfile_t *files, uint32_t nfiles, const char *tag)
{
    mem_t m = { v->img, FAT12_SECTORS };
    fat12_dev_t d = { mem_sec, &m };
    fat12_bpb_t b;
    CHECK(fat12_check(&d, &b), "%s: accepted", tag);
    CHECK(b.spc == g->spc && b.nfats == g->nfats && b.root_ents == g->root && b.fatsz == g->fatsz &&
          b.rsvd == g->rsvd && b.total == g->total && b.root_lba == v->root_lba &&
          b.data_lba == v->data_lba && b.nclus == v->nclus, "%s: parsed BPB", tag);
    static uint8_t buf[16384];
    for (uint32_t i = 0; i < nfiles; i++) {
        hfile_t *f = &files[i];
        fat12_ent_t e;
        char alt[160];
        snprintf(alt, sizeof alt, "%s", f->path);
        for (char *p = alt; *p; p++) if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 32); else if (*p >= 'A' && *p <= 'Z') *p = (char)(*p + 32);
        int found = fat12_find(&d, &b, f->path, &e);
        CHECK(found && e.size == f->size && !(e.attr & FAT12_ATTR_DIR), "%s: find %s", tag, f->path);
        fat12_ent_t e2;
        CHECK(fat12_find(&d, &b, alt, &e2) && e2.clus == e.clus, "%s: find %s (case swapped)", tag, alt);
        if (!found) continue;
        CHECK(fat12_read(&d, &b, &e, 0, buf, sizeof buf) == f->size && memcmp(buf, f->data, f->size) == 0,
              "%s: read %s", tag, f->path);
        for (int k = 0; k < 20 && f->size; k++) {
            uint32_t off = rnd() % f->size, n = rnd() % 2000;
            uint32_t want = n < f->size - off ? n : f->size - off;
            CHECK(fat12_read(&d, &b, &e, off, buf, n) == want && memcmp(buf, f->data + off, want) == 0,
                  "%s: slice %s %u+%u", tag, f->path, off, n);
            uint16_t lba;
            CHECK(fat12_locate(&d, &b, &e, off, &lba) &&
                  lba == clus_lba(v, f->chain[off / v->cbytes]) + (off % v->cbytes) / 512 &&
                  v->img[lba * 512 + off % 512] == f->data[off], "%s: locate %s %u", tag, f->path, off);
        }
        uint16_t lba;
        CHECK(!fat12_locate(&d, &b, &e, f->size, &lba), "%s: locate EOF", tag);
        CHECK(fat12_read(&d, &b, &e, f->size, buf, 10) == 0, "%s: read EOF", tag);
    }
    fat12_ent_t e;
    /* the SFN of an LFN file finds the same entry */
    CHECK(fat12_find(&d, &b, "ISO14A/MF1_4B1K_NAME.TXT", &e) && e.size == 77, "%s: LFN file", tag);
    {
        char sp[32], *q = sp;
        q += sprintf(q, "ISO14A/");
        for (int i = 0; i < 8 && e.name[i] != ' '; i++) *q++ = e.name[i];
        *q++ = '.';
        for (int i = 8; i < 11 && e.name[i] != ' '; i++) *q++ = e.name[i];
        *q = 0;
        fat12_ent_t e3;
        CHECK(memcmp(e.name, "MF1_4B~", 7) == 0 && fat12_find(&d, &b, sp, &e3) && e3.clus == e.clus,
              "%s: SFN %s", tag, sp);
    }
    CHECK(fat12_find(&d, &b, "deep dir/er", &e) && (e.attr & FAT12_ATTR_DIR), "%s: LFN dir", tag);
    CHECK(!fat12_find(&d, &b, "deep dir/er/nothing.txt", &e), "%s: missing", tag);
    CHECK(!fat12_find(&d, &b, "ISO14A/MF1_4B1K_NAME", &e) && !fat12_find(&d, &b, "ISO14A/MF1_4B1K_NAME.TX", &e),
          "%s: a prefix of a long name does not match", tag);
    CHECK(fat12_find(&d, &b, "Amiibo/abcdefgh.i", &e) && !fat12_find(&d, &b, "Amiibo/ABCDEFGHI", &e) &&
          !fat12_find(&d, &b, "Amiibo/ABCDEFGH.IJKL", &e), "%s: 8.3 limits", tag);
    CHECK(!fat12_find(&d, &b, "ISO14A/MF1_4B1K.BIN/x", &e), "%s: through a file", tag);
    CHECK(!fat12_find(&d, &b, "HOSTVOL", &e), "%s: label", tag);

    /* FILE_TAG records */
    rf_filerec_seg_t seg[RF_FILEREC_SEG_MAX];
    struct { uint8_t tt; uint32_t addr; uint32_t want; const char *file; } rc[] = {
        { 0x04, 0, 1024, "ISO14A/MF1_4B1K.BIN" }, { 0x04, 2, 1024, "ISO14A/MF1_4B1K.BIN" },
        { 0x04, 3, 0, NULL },                               /* 3 x 1024 + 100: record 3 past EOF */
        { 0x06, 1, 4096, "ISO14A/MF1_4B4K.BIN" }, { 0x06, 2, 0, NULL },
        { 0x03, 0, 1024, "ISO14A/ntag21x.bin" }, { 0x05, 0, 0, NULL },   /* no MF1_7B1K.BIN */
        { 0x0F, 1, 512, "ISO15/ISO15.BIN" }, { 0x20, 4, 8, "ISO14B/CHINA_ID.BIN" }, { 0x20, 5, 0, NULL },
        { 0x08, 0, 0, NULL }, { 0x20, 0x10000, 0, NULL },
        { 0x30, 0, 402, "Felica Lite-S/felica.bin" }, { 0x30, 1, 402, "Felica Lite-S/felica.bin" },
        { 0x30, 2, 402, "Felica Lite-S/felica.bin" }, { 0x30, 3, 0, NULL }, { 0x30, 0xFFFF, 0, NULL },
    };
    for (size_t i = 0; i < sizeof rc / sizeof rc[0]; i++) {
        uint32_t ns = rf_filerec_plan(&d, &b, rc[i].tt, rc[i].addr, seg, RF_FILEREC_SEG_MAX);
        uint32_t nr = rf_filerec_read(&d, &b, rc[i].tt, rc[i].addr, buf, sizeof buf);
        if (!rc[i].want) {
            CHECK(ns == 0 && nr == 0, "%s: record tt %02X #%u missing", tag, rc[i].tt, rc[i].addr);
            continue;
        }
        const hfile_t *f = NULL;
        for (uint32_t k = 0; k < nfiles; k++) if (strcmp(files[k].path, rc[i].file) == 0) f = &files[k];
        const uint8_t *src = f->data + rc[i].addr * rc[i].want;
        CHECK(nr == rc[i].want && memcmp(buf, src, nr) == 0, "%s: filerec read tt %02X", tag, rc[i].tt);
        uint32_t sum = 0, ok = ns > 0;
        for (uint32_t k = 0; k < ns; k++) {
            ok &= seg[k].rec_off == sum && seg[k].sec_off + seg[k].len <= 512 &&
                  memcmp(v->img + seg[k].lba * 512 + seg[k].sec_off, src + sum, seg[k].len) == 0;
            sum += seg[k].len;
        }
        CHECK(ok && sum == rc[i].want, "%s: plan tt %02X #%u (%u segments)", tag, rc[i].tt, rc[i].addr, ns);
        uint16_t blk[16];
        uint32_t nb = rf_filerec_erase_blocks(seg, ns, blk, 16);
        int bok = nb >= 1 && nb <= ns;
        for (uint32_t k = 0; k < ns; k++) {
            int in = 0;
            for (uint32_t j = 0; j < nb; j++) if (blk[j] == seg[k].lba / 8) in = 1;
            bok &= in;
        }
        for (uint32_t j = 0; j < nb; j++) for (uint32_t k = j + 1; k < nb; k++) bok &= blk[j] != blk[k];
        CHECK(bok, "%s: erase blocks tt %02X", tag, rc[i].tt);
        CHECK(rf_filerec_plan(&d, &b, rc[i].tt, rc[i].addr, seg, ns - 1) == 0 || ns == 1,
              "%s: plan with too few segments", tag);
    }
    CHECK(rf_filerec_lookup(0x07) && rf_filerec_lookup(0x07)->size == 4096 &&
          strcmp(rf_filerec_lookup(0x07)->path, "ISO14A/MF1_7B4K.BIN") == 0 && !rf_filerec_lookup(0x01),
          "lookup");
    int rcp = py_check(v->img, "fat12_foreign.img", NULL);
    if (rcp != 0) {
        char cmd[1500];
        snprintf(cmd, sizeof cmd, "cat \"%s/fat12_foreign.img.log\"", g_dir);
        (void)!system(cmd);
    }
    CHECK(rcp == 0, "%s: fat12_check.py rc %d", tag, rcp);
}

static hfile_t g_files[64];

static void free_files(uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) free(g_files[i].data);
}

static void test_foreign(void)
{
    static vol_t v;
    static const geo_t geos[] = {
        { 1, 2, 512, 1, 1, 256 },     /* Windows-style small volume: 2 FATs, 512 root entries */
        { 4, 2, 512, 1, 1, 256 },
        { 2, 1, 224, 1, 1, 256 },
        { 1, 2, 16, 2, 4, 256 },      /* multi-sector FAT, 4 reserved sectors */
        { 1, 1, 16, 1, 1, 256 },      /* the rf2040 geometry, written by a host */
        { 8, 2, 64, 1, 2, 240 },      /* 8 sectors per cluster, smaller total */
    };
    for (size_t gi = 0; gi < sizeof geos / sizeof geos[0]; gi++) {
        for (int frag = 0; frag < 2; frag++) {
            uint32_t n = 0;
            char tag[64];
            snprintf(tag, sizeof tag, "spc%u fats%u root%u fatsz%u rsvd%u %s", geos[gi].spc, geos[gi].nfats,
                     geos[gi].root, geos[gi].fatsz, geos[gi].rsvd, frag ? "fragmented" : "contiguous");
            int ok = build_foreign(&v, &geos[gi], g_files, &n, frag);
            CHECK(ok, "%s: build", tag);
            if (ok) check_foreign(&v, &geos[gi], g_files, n, tag);
            free_files(n);
        }
    }
}

static void test_python_rejects(void)
{
    static uint8_t img[VOL_BYTES];
    mem_t m = { img, FAT12_SECTORS };
    fat12_dev_t d = { mem_sec, &m };
    fat12_bpb_t b;
    uint8_t *fat = img + 512, *root = img + 1024;
    struct { const char *what; int k; } cases[] = {
        { "cross-link README -> ISO14A cluster", 0 }, { "LFN checksum", 1 }, { "size needs 2 clusters", 2 },
        { "lost cluster", 3 }, { "loop", 4 }, { "free cluster in chain", 5 }, { "no signature", 6 },
        { "dot entry wrong", 7 },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        memset(img, 0xFF, sizeof img);
        format_image(img);
        switch (cases[i].k) {
        case 0: fat[3] = 0x03; fat[4] = (uint8_t)((fat[4] & 0xF0) | 0x0); break;          /* FAT[2] = 3 */
        case 1: root[5 * 32 + 13] ^= 1; break;
        case 2: root[32 + 28] = 0x58; root[32 + 29] = 0x02; break;                            /* 600 B */
        case 3: fat[10] = 0xFF; fat[11] = (uint8_t)(fat[11] | 0x0F); break;                   /* FAT[7] */
        case 4: fat[3] = 0x02; fat[4] = (uint8_t)(fat[4] & 0xF0); break;                      /* FAT[2] = 2 */
        case 5: fat[3] = 0x07; fat[4] = (uint8_t)(fat[4] & 0xF0); break;                      /* FAT[2] = 7 (free) */
        case 6: img[510] = 0; break;
        case 7: img[4 * 512 + 26] = 9; break;                                                  /* ISO14A '.' */
        }
        char tag[32];
        snprintf(tag, sizeof tag, "fat12_bad%zu.img", i);
        int rc = py_check(img, tag, NULL);
        CHECK(rc == 1, "fat12_check.py must reject: %s (rc %d)", cases[i].what, rc);
        /* the C reader terminates on it */
        if (fat12_check(&d, &b)) {
            fat12_ent_t e;
            uint8_t buf[2048];
            if (fat12_find(&d, &b, "README.TXT", &e)) {
                uint32_t n = fat12_read(&d, &b, &e, 0, buf, sizeof buf);
                CHECK(n <= e.size, "read bounded");
            }
            (void)fat12_find(&d, &b, "ISO14A/x.bin", &e);
        }
    }
    /* a looped chain under a huge size: locate past nclus clusters fails, read stops after at most
     * nclus + 1 clusters (the loop guards), both quickly */
    {
        memset(img, 0xFF, sizeof img);
        format_image(img);
        fat[3] = 0x02; fat[4] = (uint8_t)(fat[4] & 0xF0);                    /* FAT[2] = 2 */
        root[32 + 28] = root[32 + 29] = root[32 + 30] = root[32 + 31] = 0xFF; /* size 4 GB */
        fat12_ent_t e;
        CHECK(fat12_check(&d, &b) && fat12_find(&d, &b, "README.TXT", &e) && e.size == 0xFFFFFFFFu, "loop setup");
        uint16_t lba;
        CHECK(fat12_locate(&d, &b, &e, 100, &lba) && lba == 3, "loop: early offset");
        CHECK(!fat12_locate(&d, &b, &e, (uint32_t)(b.nclus + 1u) * 512u, &lba), "loop: locate guard");
        CHECK(!fat12_locate(&d, &b, &e, 0xFFFFFF00u, &lba), "loop: locate far");
        static uint8_t big[300000];
        uint32_t got = fat12_read(&d, &b, &e, 0, big, sizeof big);
        CHECK(got <= (uint32_t)(b.nclus + 1u) * 512u && got >= 512u, "loop: read guard (%u)", got);
    }
    /* FILE_TAG bounds: a record only partly inside the file is missing */
    {
        static vol_t v2;
        static const geo_t g2 = { 1, 1, 16, 1, 1, 256 };
        uint32_t n2 = 0;
        build_foreign(&v2, &g2, g_files, &n2, 0);
        free_files(n2);
        mem_t m2 = { v2.img, FAT12_SECTORS };
        fat12_dev_t d2 = { mem_sec, &m2 };
        fat12_bpb_t b2;
        fat12_ent_t e;
        uint32_t off = 0;
        CHECK(fat12_check(&d2, &b2) && rf_filerec_find(&d2, &b2, 0x04, 2, &e, &off) && off == 2048, "rec 2");
        CHECK(!rf_filerec_find(&d2, &b2, 0x04, 3, &e, &off), "rec 3: only 100 of 1024 bytes in the file");
        CHECK(!rf_filerec_find(&d2, &b2, 0x04, 4, &e, &off), "rec 4: past EOF");
        CHECK(rf_filerec_find(&d2, &b2, 0x03, 0, NULL, NULL), "ntag21x.bin record 0");
    }
    /* differing FAT copies in a 2-FAT volume */
    static vol_t v;
    static const geo_t g = { 1, 2, 512, 1, 1, 256 };
    uint32_t n = 0;
    build_foreign(&v, &g, g_files, &n, 1);
    free_files(n);
    v.img[(v.rsvd + v.fatsz) * 512 + 100] ^= 0x10;
    CHECK(py_check(v.img, "fat12_badcopy.img", NULL) == 1, "differing FAT copies rejected");
}

/* An LFN run with a wrong checksum or a broken sequence must not match by its long name; the SFN
 * still does. */
static void test_lfn_integrity(void)
{
    static vol_t v;
    static const geo_t g = { 1, 1, 16, 1, 1, 256 };
    uint32_t n = 0, tested = 0;
    build_foreign(&v, &g, g_files, &n, 0);
    mem_t m = { v.img, FAT12_SECTORS };
    fat12_dev_t d = { mem_sec, &m };
    fat12_bpb_t b;
    CHECK(fat12_check(&d, &b), "lfn: accepted");
    for (uint32_t i = 0; i < n; i++) {
        fat12_ent_t e, e2;
        const char *base = strrchr(g_files[i].path, '/');
        base = base ? base + 1 : g_files[i].path;
        if (strlen(base) <= 13 || !fat12_find(&d, &b, g_files[i].path, &e) || e.dir_idx == 0) continue;
        uint8_t *lfn1 = v.img + e.dir_lba * 512 + (e.dir_idx - 1u) * 32;   /* sequence 1 entry */
        if (lfn1[11] != 0x0F || (lfn1[0] & 0x1F) != 1 || (lfn1[0] & 0x40)) continue;
        tested++;
        char sp[160];
        snprintf(sp, sizeof sp, "%.*s", (int)(base - g_files[i].path), g_files[i].path);
        size_t k = strlen(sp);
        for (int j = 0; j < 8 && e.name[j] != ' '; j++) sp[k++] = e.name[j];
        sp[k++] = '.';
        for (int j = 8; j < 11 && e.name[j] != ' '; j++) sp[k++] = e.name[j];
        sp[k] = 0;
        lfn1[13] ^= 0x01;                                    /* checksum */
        CHECK(!fat12_find(&d, &b, g_files[i].path, &e2), "lfn: bad checksum must not match %s", g_files[i].path);
        CHECK(fat12_find(&d, &b, sp, &e2) && e2.clus == e.clus, "lfn: SFN %s still matches", sp);
        lfn1[13] ^= 0x01;
        lfn1[0] = 2;                                         /* sequence gap */
        CHECK(!fat12_find(&d, &b, g_files[i].path, &e2), "lfn: bad sequence must not match");
        lfn1[0] = 1;
        CHECK(fat12_find(&d, &b, g_files[i].path, &e2), "lfn: restored");
        /* a consistent LFN run whose SFN changed (an old DOS rename): the checksum no longer matches */
        uint8_t *sfn = v.img + e.dir_lba * 512 + e.dir_idx * 32u;
        sfn[1] ^= 0x01;
        CHECK(!fat12_find(&d, &b, g_files[i].path, &e2), "lfn: SFN changed, LFN must not match");
        sfn[1] ^= 0x01;
    }
    free_files(n);
    CHECK(tested >= 10, "lfn: %u long names tested", tested);
}

/* Long names of every length class: a run of N entries with no 0x0000 terminator (13·N
 * characters, N >= 2) must be found by its full name and not by its first 13 characters (review
 * finding: the length came out as 13); 255 characters (20 entries) is the longest; a 21-entry run
 * (beyond the VFAT limit) must not match even when a terminator inside it gives a short length. */
static void test_lfn_lengths(void)
{
    static vol_t v;
    static const uint32_t lens[] = { 13, 14, 25, 26, 27, 38, 39, 40, 52, 65, 247, 255 };
    enum { NL = sizeof lens / sizeof lens[0] };
    static char names[NL][256];
    g_seq = 0;
    vol_init(&v, 4, 1, 16, 1, 1, 256);    /* 64 entries per directory cluster: a 22-slot run fits */
    uint32_t dir = mkdir_(&v, 0, "Amiibo");
    CHECK(dir != 0, "lfnlen: mkdir");
    for (uint32_t i = 0; i < NL; i++) {
        for (uint32_t k = 0; k < lens[i]; k++) names[i][k] = (char)('a' + (k + i) % 26);
        names[i][lens[i] - 4] = '.';                       /* a long base, a 3-letter extension */
        names[i][lens[i]] = 0;
        uint32_t c[1];
        CHECK(alloc_chain(&v, 1, 0, c) != 0, "lfnlen: alloc");
        CHECK(add_entry(&v, dir, names[i], 0x20, c[0], 1 + i, &g_seq) != NULL, "lfnlen: add %u", lens[i]);
    }
    /* a 21-entry run whose sequence-2 entry has a terminator at character 18: 18 letters spell
     * "evil21entry.bin...", the SFN is EVIL21~1.BIN with the right checksum */
    static const char evil[] = "evil21entry.binxyz";      /* 18 characters */
    uint8_t **slots = (uint8_t **)dir_slots(&v, dir, 22);
    CHECK(slots != NULL, "lfnlen: slots");
    if (slots) {
        uint8_t sfn[11];
        memcpy(sfn, "EVIL21~1BIN", 11);
        const uint8_t chk = lfn_sum(sfn);
        static const uint8_t off[13] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
        uint8_t *sl[22];
        for (uint32_t i = 0; i < 22; i++) sl[i] = slots[i];
        for (uint32_t n = 21, si = 0; n >= 1; n--, si++) {
            uint8_t *l = sl[si];
            memset(l, 0, 32);
            l[0] = (uint8_t)(n | (n == 21 ? 0x40 : 0));
            l[11] = 0x0F;
            l[13] = chk;
            for (uint32_t j = 0; j < 13; j++) {
                uint32_t pos = (n - 1) * 13 + j;
                uint32_t ch = pos < 18 ? (uint8_t)evil[pos] : (pos == 18 ? 0x0000 : 0xFFFF);
                l[off[j]] = (uint8_t)ch;
                l[off[j] + 1] = (uint8_t)(ch >> 8);
            }
        }
        uint8_t *e = sl[21];
        memset(e, 0, 32);
        memcpy(e, sfn, 11);
        e[11] = 0x20;
    }
    mem_t m = { v.img, FAT12_SECTORS };
    fat12_dev_t d = { mem_sec, &m };
    fat12_bpb_t b;
    CHECK(fat12_check(&d, &b), "lfnlen: accepted");
    for (uint32_t i = 0; i < NL; i++) {
        char path[300];
        fat12_ent_t e;
        snprintf(path, sizeof path, "AMIIBO/%s", names[i]);
        CHECK(fat12_find(&d, &b, path, &e) && e.size == 1 + i, "lfnlen: %u-char name found", lens[i]);
        for (uint32_t k = 0; path[k]; k++)
            if (path[k] >= 'a' && path[k] <= 'z') path[k] = (char)(path[k] - 32);
        CHECK(fat12_find(&d, &b, path, &e) && e.size == 1 + i, "lfnlen: %u-char name, upper case", lens[i]);
        /* every 13·k prefix (and one character short / long of the full name) must not match */
        for (uint32_t k = 13; k < lens[i]; k += 13) {
            snprintf(path, sizeof path, "Amiibo/%.*s", (int)k, names[i]);
            CHECK(!fat12_find(&d, &b, path, &e) || e.size != 1 + i, "lfnlen: %u-char name, %u-char prefix must not match",
                  lens[i], k);
        }
        snprintf(path, sizeof path, "Amiibo/%.*s", (int)lens[i] - 1, names[i]);
        CHECK(!fat12_find(&d, &b, path, &e), "lfnlen: %u-char name minus one must not match", lens[i]);
        if (lens[i] < 255) {
            snprintf(path, sizeof path, "Amiibo/%sx", names[i]);
            CHECK(!fat12_find(&d, &b, path, &e), "lfnlen: %u-char name plus one must not match", lens[i]);
        }
    }
    fat12_ent_t e;
    CHECK(!fat12_find(&d, &b, "Amiibo/evil21entry.binxyz", &e), "lfnlen: 21-entry LFN run must not match");
    CHECK(fat12_find(&d, &b, "Amiibo/EVIL21~1.BIN", &e), "lfnlen: its SFN still matches");
}

static void test_felica_errors(void)
{
    static vol_t v;
    vol_init(&v, 1, 1, 16, 1, 1, 256);
    mem_t m = { v.img, 256 };
    fat12_dev_t d = { mem_sec, &m };
    fat12_bpb_t b;
    uint8_t buf[402];
    rf_filerec_seg_t plan[2];
    g_seq = 8;  /* host creates a different SFN than the formatter */
    const uint32_t dir = mkdir_(&v, 0, "felica lite-s");  /* previous formatter spelling */
    uint32_t chain[3];
    CHECK(dir && alloc_chain(&v, 3, 1, chain), "FeliCa test allocation");
    uint8_t *e = add_entry(&v, dir, "FELICA.BIN", 0x20, chain[0], 1206, &g_seq);
    fat12_ent_t folder;
    CHECK(e && fat12_check(&d, &b) && fat12_find(&d, &b, "FELICA~9", &folder) &&
          rf_filerec_read(&d, &b, 0x30, 1, buf, sizeof buf) == 402, "legacy lowercase folder and alternate host SFN");
    CHECK(!rf_filerec_read(&d, &b, 0x30, 1, buf, 401) && !rf_filerec_plan(&d, &b, 0x30, 1, plan, 1),
          "short buffer or missing second segment rejected");
    CHECK(rf_filerec_plan(&d, &b, 0x30, 1, plan, 2) == 2 && plan[0].sec_off == 402 &&
          plan[0].len == 110 && plan[1].len == 292 && plan[1].rec_off == 110, "packed save plan");
    e[11] |= FAT12_ATTR_RO;
    CHECK(rf_filerec_read(&d, &b, 0x30, 1, buf, 402) == 402 &&
          !rf_filerec_plan(&d, &b, 0x30, 1, plan, 2), "read-only FELICA.BIN can emulate but cannot save");
    e[11] = 0x20;
    e[28]--;
    CHECK(!rf_filerec_read(&d, &b, 0x30, 0, buf, 402) && !rf_filerec_plan(&d, &b, 0x30, 0, plan, 2),
          "partial final record invalidates the entire file");
    e[28]++;
    const uint32_t broken[] = { 0, 1, 0xFF7, chain[0], chain[1], chain[2] };
    for (size_t i = 0; i < sizeof broken / sizeof broken[0]; i++) {
        fat_put(&v, chain[2], broken[i]);
        CHECK(!rf_filerec_read(&d, &b, 0x30, 0, buf, 402) && !rf_filerec_plan(&d, &b, 0x30, 1, plan, 2),
              "invalid tail %03x even beyond chosen record", broken[i]);
    }
    fat_put(&v, chain[2], 0xFFF);
    fat_put(&v, chain[1], 0xFFF);
    CHECK(!rf_filerec_find(&d, &b, 0x30, 0, NULL, NULL), "premature EOC");
    fat_put(&v, chain[1], chain[2]);
    fat_put(&v, dir, 0);
    CHECK(!rf_filerec_read(&d, &b, 0x30, 0, buf, 402) && !rf_filerec_plan(&d, &b, 0x30, 0, plan, 2),
          "freed parent directory prevents access");
    fat_put(&v, dir, 0xFFF);
    e[26] = (uint8_t)dir; e[28] = 0x92; e[29] = 1;  /* 402 bytes inside the parent itself */
    CHECK(!rf_filerec_read(&d, &b, 0x30, 0, buf, 402) && !rf_filerec_plan(&d, &b, 0x30, 0, plan, 2),
          "one-sector file cannot read or overwrite its own directory");
    e[26] = (uint8_t)chain[0]; e[28] = 0xB6; e[29] = 4;
    fat_put(&v, chain[1], dir);
    CHECK(!rf_filerec_read(&d, &b, 0x30, 0, buf, 402) && !rf_filerec_plan(&d, &b, 0x30, 1, plan, 2),
          "parent directory overlap at the end of the chain invalidates all records");
    fat_put(&v, chain[1], chain[2]);
    uint8_t *lfn = v.img + 512 * v.root_lba;
    const uint8_t damaged[] = { 0, 11, 12, 13, 26, 32 + 11, 32 + 26 };
    for (size_t i = 0; i < sizeof damaged; i++) {
        const uint8_t old = lfn[damaged[i]];
        lfn[damaged[i]] = old ? 0 : 1;
        CHECK(!rf_filerec_read(&d, &b, 0x30, 1, buf, 402) && !rf_filerec_plan(&d, &b, 0x30, 1, plan, 2),
              "invalid directory entry byte %u", damaged[i]);
        lfn[damaged[i]] = old;
    }
    CHECK(rf_filerec_read(&d, &b, 0x30, 1, buf, 402) == 402, "directory restored");
}

static void test_fuzz(void)
{
    static vol_t v;
    static uint8_t img[VOL_BYTES], buf[8192];
    static const geo_t g = { 1, 2, 64, 1, 1, 256 };
    uint32_t n = 0;
    build_foreign(&v, &g, g_files, &n, 1);
    mem_t m = { img, FAT12_SECTORS };
    fat12_dev_t d = { mem_sec, &m };
    uint32_t accepted = 0, found = 0;
    for (int it = 0; it < 3000; it++) {
        memcpy(img, v.img, sizeof img);
        uint32_t nm = 1 + rnd() % 24;
        for (uint32_t k = 0; k < nm; k++) {
            uint32_t at;
            switch (rnd() % 4) {
            case 0: at = rnd() % 64; break;                                  /* BPB */
            case 1: at = (v.rsvd * 512) + rnd() % 512; break;                /* FAT */
            case 2: at = v.root_lba * 512 + rnd() % (64 * 32); break;        /* root */
            default: at = v.data_lba * 512 + rnd() % (60 * 512); break;      /* directories / data */
            }
            img[at] = (uint8_t)rnd();
        }
        fat12_bpb_t b;
        if (!fat12_check(&d, &b)) continue;
        accepted++;
        for (uint32_t i = 0; i < n; i++) {
            fat12_ent_t e;
            if (!fat12_find(&d, &b, g_files[i].path, &e)) continue;
            found++;
            uint32_t got = fat12_read(&d, &b, &e, 0, buf, sizeof buf);
            CHECK(got <= sizeof buf && got <= e.size, "fuzz read bounded");
            uint16_t lba;
            if (fat12_locate(&d, &b, &e, e.size ? e.size - 1 : 0, &lba)) CHECK(lba < b.total, "fuzz lba");
            rf_filerec_seg_t seg[RF_FILEREC_SEG_MAX];
            (void)rf_filerec_plan(&d, &b, 0x04, rnd() % 4, seg, RF_FILEREC_SEG_MAX);
        }
    }
    free_files(n);
    printf("  fuzz: 3000 corrupted images, %u accepted, %u finds, all calls terminated\n", accepted, found);
    CHECK(accepted > 100 && found > 100, "fuzz reached the walkers");
}

int main(int argc, char **argv)
{
    (void)argc;
    snprintf(g_dir, sizeof g_dir, "%s", argv[0]);
    char *slash = strrchr(g_dir, '/');
    if (slash) *slash = '\0'; else snprintf(g_dir, sizeof g_dir, ".");
    g_py = getenv("PYTHON");
    if (!g_py || !*g_py) g_py = "python3";
    test_format();
    test_bpb_reject();
    test_foreign();
    test_felica_errors();
    test_python_rejects();
    test_lfn_integrity();
    test_lfn_lengths();
    test_fuzz();
    printf("test_fat12: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
