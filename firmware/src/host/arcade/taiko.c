#include "internal.h"

static void error_frame(arc_reader *r)
{
    const uint8_t error = 0x7f;
    arc_reply(r, &error, 1);
}

/* Local replies are board behavior, not PN532 register definitions.
 * See docs/taiko.md for the provenance and limits of the two size matches. */
void arc_taiko(arc_reader *r, const uint8_t *q, size_t n)
{
    static const uint8_t regs8[] = {0xd5,7,255,63,14,241,255,63,14,241};
    static const uint8_t regs11[] = {0xd5,7,0xdc,0xf4,0x3f,0x11,0x4d,0x85,0x61,0xf1,0x26,0x6a,0x87};
    static const uint8_t gpio[] = {0xd5,0x0d,0x20,6,0};
    uint8_t ok[] = {0xd5, (uint8_t)(q[1] + 1), 0};
    r->opcode = q[1];
    switch (q[1]) {
    case 0x18:
        if (n != 3 || q[2] != 1) { error_frame(r); return; }
        /* Sony Reset takes effect only when the host confirms D5 19. */
        r->reset_wait_ack = true;
        break;
    case 0x0c: arc_reply(r, gpio, sizeof gpio); return;
    case 0x0e:
        if (n < 4) { error_frame(r); return; }
        if ((q[2] == 1 || q[2] == 8) && r->cfg.output)
            r->cfg.output(r->cfg.user, q[2], q[3]);
        break;
    case 0x12:
        if (n != 3) { error_frame(r); return; }
        break;
    case 0x32:
        if (n < 3) { error_frame(r); return; }
        if (q[2] != 0x81) goto relay;
        break;
    case 0x06:
        if (n == 0x12) arc_reply(r, regs8, sizeof regs8);
        else if (n == 0x18) arc_reply(r, regs11, sizeof regs11);
        else goto relay;
        return;
    case 0x08:
        if (n < 5 || (n - 2) % 3) { error_frame(r); return; }
        if (q[2] != 255 && q[2] != 0x63) goto relay;
        arc_reply(r, ok, sizeof ok);
        return;
    case 0xa0: {
        if (n < 6 || q[4] != n - 4) { error_frame(r); return; }
        unsigned ticks = q[2] | ((unsigned)q[3] << 8);
        r->request[0] = 0xd4;
        r->request[1] = 0x40;
        r->request[2] = 1;
        memcpy(r->request + 3, q + 4, n - 4);
        arc_submit(r, NFC_HOST, r->request, n - 1, ticks ? (ticks + 1) / 2 : 250);
        return;
    }
    /* Initiator commands only. Do not expose target mode or change HSU speed. */
    case 0x00: case 0x02: case 0x04: case 0x14:
    case 0x40: case 0x42: case 0x44: case 0x4a:
    case 0x52: case 0x54: case 0x60:
relay:
        arc_submit(r, NFC_HOST, q, n, 500);
        return;
    default: { error_frame(r); return; }
    }
    arc_reply(r, ok, 2);
}

void arc_result(arc_reader *r, const uint8_t *data, size_t n)
{
    if (r->opcode == 0xa0) {
        uint8_t *b = r->request;
        b[0] = 0xd5;
        b[1] = 0xa1;
        if (n < 3) {
            b[2] = 1;
            n = 3;
        } else memcpy(b + 2, data + 2, n - 2);
        arc_reply(r, b, n);
    } else if (r->opcode == 0x44 || r->opcode == 0x52) {
        uint8_t b[] = {0xd5, (uint8_t)(r->opcode + 1), 1, n == 3 ? data[2] : 1};
        arc_reply(r, b, sizeof b);
    } else if (n) arc_reply(r, data, n);
    else error_frame(r);
}
