// SPDX-License-Identifier: MIT
/* Independent wire builder shared by the two CDC harnesses. status = -1 for a request.
 * Use escaped addresses and sequences to exercise framing in both directions. */
#ifndef TEST_AIME_USB_H
#define TEST_AIME_USB_H

#include <assert.h>
#include "aime_cmd.h"

static unsigned awire(uint8_t out[513], uint8_t seq, uint8_t cmd, int status, const void *p, uint8_t len)
{
    uint8_t b[256] = { 0, 0xe0, seq, cmd };
    unsigned n = 4;
    if (status >= 0) b[n++] = (uint8_t)status;
    b[n++] = len;
    assert(n + len < sizeof b);
    if (len) memcpy(b + n, p, len);
    n += len;
    b[0] = (uint8_t)n;
    b[n] = 0;
    for (unsigned i = 0; i < n; i++) b[n] += b[i];
    unsigned k = 0;
    out[k++] = 0xe0;
    for (unsigned i = 0; i <= n; i++) {
        if (b[i] == 0xe0 || b[i] == 0xd0) {
            out[k++] = 0xd0;
            b[i]--;
        }
        out[k++] = b[i];
    }
    return k;
}

#if RF2040_AIME_CMD
static void acheck(uint8_t cmd, const void *p, uint8_t len, uint8_t status, const void *ans, uint8_t alen)
{
    uint8_t wire[513];
    const unsigned from = mtu.host_in_n;
    unsigned n = awire(wire, 0xd0, cmd, -1, p, len);
    mtu_cdc_host_write(wire, n);
    crun(100u);
    n = awire(wire, 0xd0, cmd, status, ans, alen);
    CHECK(mtu.host_in_n == from + n && !memcmp(mtu.host_in + from, wire, n),
          "Aime %02x expected status %u, payload %u, wire %u, got %u bytes", cmd, status, alen, n,
          (unsigned)(mtu.host_in_n - from));
}
#endif

#endif
