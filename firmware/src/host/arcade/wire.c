#include "internal.h"

const uint8_t arc_ack[6] = {0,0,255,0,255,0};

size_t arc_pn_frame(uint8_t *dst, const uint8_t *data, size_t n)
{
    if (!n || n > ARC_MAX) return 0;
    size_t i = 3;
    dst[0] = dst[1] = 0;
    dst[2] = 255;
    if (n > 255) {
        dst[i++] = 255;
        dst[i++] = 255;
        dst[i++] = (uint8_t)(n >> 8);
    }
    dst[i++] = (uint8_t)n;
    dst[i++] = (uint8_t)(0u - n - (n >> 8));
    uint8_t check = 0;
    for (size_t j = 0; j < n; ++j) {
        check -= data[j];
        dst[i++] = data[j];
    }
    dst[i++] = check;
    dst[i++] = 0;
    return i;
}

enum arc_event arc_pn_byte(arc_parser *p, uint8_t b)
{
    enum { SYNC, ZERO, PREFIX, LEN, LCS, HIGH, LOW, EXT_CHECK, BODY, DCS, END, ACK_END };
    switch (p->state) {
    case SYNC: if (!b) p->state = ZERO; break;
    case ZERO: p->state = b ? SYNC : PREFIX; break;
    case PREFIX: if (b) p->state = b == 255 ? LEN : SYNC; break;
    case LEN: p->need = b; p->state = LCS; break;
    case LCS:
        if (!p->need && b == 255) p->state = ACK_END;
        else if (p->need == 255 && b == 255) p->state = HIGH;
        else if (!p->need || (uint8_t)(p->need + b)) goto bad;
        else { p->state = BODY; p->pos = p->sum = 0; }
        break;
    case HIGH: p->need = (uint16_t)b << 8; p->state = LOW; break;
    case LOW: p->need |= b; p->state = EXT_CHECK; break;
    case EXT_CHECK:
        if (!p->need || p->need > ARC_MAX || (uint8_t)((p->need >> 8) + p->need + b)) goto bad;
        p->state = BODY;
        p->pos = p->sum = 0;
        break;
    case BODY:
        p->data[p->pos++] = b;
        p->sum += b;
        if (p->pos == p->need) p->state = DCS;
        break;
    case DCS: p->sum += b; p->state = END; break;
    case END:
        if (p->sum || b) goto bad;
        p->state = SYNC;
        return ARC_PACKET;
    case ACK_END:
        if (b) goto bad;
        /* A missing postamble is indistinguishable from the first zero
         * of a new frame. Accept the ACK and retain that possible prefix. */
        p->state = ZERO;
        return ARC_ACK;
    default: goto bad;
    }
    return ARC_MORE;
bad:
    /* A retry can start inside a truncated length header. Retain the
     * longest suffix matching 00 00 FF, without rescanning packet data. */
    if (p->state == EXT_CHECK && !p->need && b == 255)
        p->state = LEN;
    else if ((p->state == LCS || p->state == EXT_CHECK) && !(uint8_t)p->need && !b)
        p->state = PREFIX;
    else
        p->state = b ? SYNC : ZERO;
    return ARC_BAD;
}

static void escaped(arc_reader *r, uint8_t b)
{
    if (b == 0xaa || b == 0xff) {
        r->tx[r->out++] = 0xff;
        b = (uint8_t)~b;
    }
    r->tx[r->out++] = b;
}

/* ACIO responses here have at most 44 payload bytes, even after stuffing
 * a whole response fits the TX buffer. The header comes from the request. */
void arc_reply(arc_reader *r, const uint8_t *payload, size_t n)
{
    if (r->cfg.profile == ARC_TAIKO) {
        r->out += arc_pn_frame(r->tx + r->out, payload, n);
        return;
    }
    if (n > 44) return;
    const uint8_t *q = r->host.data;
    uint8_t head[] = {q[0] ? q[0] | 128 : 0, q[1], q[2], q[3], (uint8_t)n};
    uint8_t sum = 0;
    r->tx[r->out++] = 0xaa;
    for (size_t i = 0; i < sizeof head + n; ++i) {
        uint8_t b = i < sizeof head ? head[i] : payload[i - sizeof head];
        sum += b;
        escaped(r, b);
    }
    escaped(r, sum);
}

static void acio_byte(arc_reader *r, uint8_t b)
{
    arc_parser *p = &r->host;
    if (b == 0xaa) {
        if (p->state == 1 && !p->pos) r->tx[r->out++] = 0xaa;
        p->state = 1;
        p->pos = p->need = p->sum = 0;
        return;
    }
    if (!p->state) return;
    if (p->state == 2) {
        if (b != 0 && b != 0x55) { p->state = 0; return; }
        b = (uint8_t)~b;
        p->state = 1;
    } else if (b == 255) { p->state = 2; return; }
    if (p->need && p->pos == p->need) {
        p->state = 0;
        if (b == p->sum && p->data[0] != 0x70) arc_acio(r, p->data);
        return;
    }
    p->data[p->pos++] = b;
    p->sum += b;
    unsigned header = p->data[0] == 0x70 ? 2 : 5;
    if (p->pos == header) p->need = header + b;
}

bool arc_feed(arc_reader *r, uint8_t b)
{
    if (r->out) return false;
    r->last_rx = r->now;
    if (r->cfg.profile != ARC_TAIKO) acio_byte(r, b);
    else {
        enum arc_event e = arc_pn_byte(&r->host, b);
        if (e == ARC_ACK && (r->pending || r->reset_wait_ack)) {
            r->reset_wait_ack = false;
            arc_abort(r);
        }
        if (e == ARC_PACKET && r->host.pos >= 2 && r->host.data[0] == 0xd4) {
            r->reset_wait_ack = false; /* another command supersedes unconfirmed Reset */
            if (r->pending) arc_abort(r);
            memcpy(r->tx, arc_ack, sizeof arc_ack);
            r->out = sizeof arc_ack;
            arc_taiko(r, r->host.data, r->host.pos);
        }
    }
    return true;
}

size_t arc_read(arc_reader *r, uint8_t *dst, size_t capacity)
{
    size_t n = r->out - r->sent;
    if (n > capacity) n = capacity;
    if (n) memcpy(dst, r->tx + r->sent, n);
    r->sent += n;
    if (r->sent == r->out) r->sent = r->out = 0;
    return n;
}
