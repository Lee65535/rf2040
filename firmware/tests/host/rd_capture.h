// SPDX-License-Identifier: MIT
/* Reader-capture dump for the m0sim binding-decode bench (docs/m3-design.md §2.2 "binding decode <= 5 ms at
 * ratio 10, measured in S7", §15.15 D-S7a.6; tools/m0sim/check_decode.py). Test-only, header-only.
 *
 * A reader binding fwtest's mock rf_engine_reader_xfer calls rd_cap_note(x, r) after it has written the
 * synthesised meter words into x->rx_buf; while a case has armed the dump (rd_cap_arm), the descriptor
 * fields the decode depends on and the words are kept. The case then calls rd_cap_write(): when the
 * environment names a directory (RF_RD_CAPTURE_DIR), it writes <dir>/rd_<name>_r<ratio>.cap with
 *   - the rf_reader job (rf_reader.h rf_xfer_job_t fields) that makes rf_reader_xfer call the binding with
 *     the SAME arguments the case used (the case builds them the way rf_reader.c does; check_decode.py
 *     replays the job on the ELF and requires the binding's descriptor to equal the one recorded here);
 *   - the descriptor (rx_max words, rx_window_nfc, rx_delay_nfc, rx_env_gap_cyc, rx_meter);
 *   - the engine result (rx_count, rx_start_nfc, overflow) and the words;
 *   - the host's binding result (status, rx_len and the bytes as rf_reader_xfer delivers them), which the
 *     replay on the ELF must reproduce.
 * Format (little-endian u32 unless noted): "RDC1", ratio, proto, flags, fwi, egt, slot, tx_len, rx_max,
 * wait_nfc, tx bytes padded to 4, desc rx_max, rx_window_nfc, rx_delay_nfc, rx_env_gap_cyc, rx_meter,
 * rx_count, rx_start_nfc, overflow, words[rx_count], host status (i32), host rx_len, host bytes padded to 4. */
#ifndef RD_CAPTURE_H
#define RD_CAPTURE_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf_engine.h"
#include "rf_ratio.h"

#define RD_CAP_WORDS_MAX 16384u

typedef struct {
    uint8_t proto, flags, fwi, egt, slot;
    uint16_t tx_len, rx_max;
    uint32_t wait_nfc;
    const uint8_t *tx;
} rd_cap_job_t;

static struct {
    int armed, noted;
    uint32_t rx_max, window, delay, gap, meter, count, start, overflow;
    uint32_t words[RD_CAP_WORDS_MAX];
} g_rdcap;

static inline void rd_cap_arm(void)
{
    g_rdcap.armed = 1;
    g_rdcap.noted = 0;
}

/* from the mock rf_engine_reader_xfer, after the words are in x->rx_buf (r filled) */
static inline void rd_cap_note(const rf_xfer_t *x, const rf_xfer_result_t *r)
{
    if (!g_rdcap.armed || g_rdcap.noted < 0 || x == NULL || r == NULL) {
        return;
    }
    g_rdcap.noted++;
    g_rdcap.rx_max = x->rx_max;
    g_rdcap.window = x->rx_window_nfc;
    g_rdcap.delay = x->rx_delay_nfc;
    g_rdcap.gap = x->rx_env_gap_cyc;
    g_rdcap.meter = x->rx_meter;
    g_rdcap.count = r->rx_count;
    g_rdcap.start = r->rx_start_nfc;
    g_rdcap.overflow = r->overflow ? 1u : 0u;
    if (g_rdcap.count > RD_CAP_WORDS_MAX || g_rdcap.count > x->rx_max ||
        (g_rdcap.count && x->rx_buf == NULL)) {
        g_rdcap.noted = -1;   /* reject an incomplete record before touching the buffer */
    } else if (g_rdcap.count) {
        memcpy(g_rdcap.words, x->rx_buf, g_rdcap.count * sizeof(uint32_t));
    }
}

static inline void rd_cap_u32(FILE *f, uint32_t v)
{
    const uint8_t b[4] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
    fwrite(b, 1, 4, f);
}

static inline void rd_cap_bytes(FILE *f, const uint8_t *p, uint32_t n)
{
    static const uint8_t z[4] = { 0, 0, 0, 0 };
    if (n) {
        fwrite(p, 1, n, f);
    }
    fwrite(z, 1, (4u - (n & 3u)) & 3u, f);
}

/* Write the armed capture (exactly one engine transfer must have been noted); disarms. Returns 0 when no
 * directory is set (nothing written), 1 written, -1 error (the caller CHECKs it). */
static inline int rd_cap_write(const char *name, const rd_cap_job_t *j, int32_t host_st, uint32_t host_rx_len,
                               const uint8_t *host_rx, uint32_t host_bytes)
{
    const int noted = g_rdcap.armed && g_rdcap.noted == 1;
    g_rdcap.armed = 0;
    const char *dir = getenv("RF_RD_CAPTURE_DIR");
    if (dir == NULL || !*dir) {
        return 0;
    }
    if (!noted) {
        return -1;
    }
    char path[512];
    const int len = snprintf(path, sizeof path, "%s/rd_%s_r%d.cap", dir, name, (int)RF_SYS_PER_FC);
    if (len < 0 || (size_t)len >= sizeof path || host_rx_len != host_bytes || host_bytes > j->rx_max ||
        (host_bytes && !host_rx) || (j->tx_len && !j->tx)) {
        return -1;
    }
    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        return -1;
    }
    fwrite("RDC1", 1, 4, f);
    rd_cap_u32(f, (uint32_t)RF_SYS_PER_FC);
    rd_cap_u32(f, j->proto);
    rd_cap_u32(f, j->flags);
    rd_cap_u32(f, j->fwi);
    rd_cap_u32(f, j->egt);
    rd_cap_u32(f, j->slot);
    rd_cap_u32(f, j->tx_len);
    rd_cap_u32(f, j->rx_max);
    rd_cap_u32(f, j->wait_nfc);
    rd_cap_bytes(f, j->tx, j->tx_len);
    rd_cap_u32(f, g_rdcap.rx_max);
    rd_cap_u32(f, g_rdcap.window);
    rd_cap_u32(f, g_rdcap.delay);
    rd_cap_u32(f, g_rdcap.gap);
    rd_cap_u32(f, g_rdcap.meter);
    rd_cap_u32(f, g_rdcap.count);
    rd_cap_u32(f, g_rdcap.start);
    rd_cap_u32(f, g_rdcap.overflow);
    for (uint32_t i = 0; i < g_rdcap.count; i++) {
        rd_cap_u32(f, g_rdcap.words[i]);
    }
    rd_cap_u32(f, (uint32_t)host_st);
    rd_cap_u32(f, host_rx_len);
    rd_cap_bytes(f, host_rx, host_bytes);
    const int bad = ferror(f);
    if (fclose(f) != 0 || bad) return -1;
    printf("  decode capture: %s (%u words, window %u/fc, host %d len %u)\n", path, (unsigned)g_rdcap.count,
           (unsigned)g_rdcap.window, (int)host_st, (unsigned)host_rx_len);
    return 1;
}

#endif /* RD_CAPTURE_H */
