#include "internal.h"

/* ICCA reader-side encoding, compatible with Bemanitools and SpiceTools.
 * Each protected poll consumes five whole words, including the partial tail. */
static void protect(arc_node *node, uint8_t status[18])
{
    uint16_t crc = 0;
    for (unsigned i = 0; i < 16; ++i) {
        crc ^= (uint16_t)status[i] << 8;
        for (unsigned j = 0; j < 8; ++j)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    status[16] = crc >> 8;
    status[17] = (uint8_t)crc;
    uint32_t *s = node->session;
    for (unsigned off = 0; off < 18; off += 4) {
        uint32_t t = s[3] ^ (s[3] << 11);
        uint32_t word = s[0] ^ (s[0] >> 19) ^ t ^ (t >> 8);
        memmove(s + 1, s, 3 * sizeof *s);
        s[0] = word;
        for (unsigned j = 0; j < 4 && off + j < 18; ++j)
            status[off + j] ^= (uint8_t)(word >> (24 - 8*j));
    }
}

static void version(arc_reader *r, bool modern)
{
    uint8_t v[44] = {3,0,0,0,0,1,modern ? 7 : 6,0,'I','C','C','A'};
    memcpy(v + 12, __DATE__, sizeof __DATE__);
    memcpy(v + 28, __TIME__, sizeof __TIME__);
    arc_reply(r, v, sizeof v);
}

void arc_acio(arc_reader *r, const uint8_t *q)
{
    unsigned cmd = ((unsigned)q[1] << 8) | q[2];
    uint8_t b[18] = {0};
    bool modern = r->cfg.profile == ARC_ICCA17;
    if (!q[0] && cmd == 1 && q[4] == 1 && q[5] + r->cfg.nodes < 0x70) {
        r->first = q[5] + 1;
        b[0] = q[5] + r->cfg.nodes;
        arc_reply(r, b, 1);
        return;
    }
    if (q[0] < r->first || q[0] >= r->first + r->cfg.nodes) return;
    unsigned player = q[0] - r->first + 1;
    arc_node *node = &r->node[player - 1];
    switch (cmd) {
    case 0x0002: version(r, modern); return;
    case 0x0003:
        if (player == r->cfg.antenna) arc_stop_scan(r);
        memset(node, 0, sizeof *node);
        break;
    case 0x0080: arc_reply(r, b, modern ? 1 : 0); return;
    case 0x00ff: case 0x0100: case 0x0116: case 0x0120: break;
    case 0x0130: node->running = true; break;
    case 0x013a:
        b[0] = modern && !node->powered;
        node->powered = true;
        break;
    case 0x0160: {
        if (q[4] != 4 || !r->cfg.nonce) return;
        uint32_t host = 0, local = r->cfg.nonce(r->cfg.user);
        for (unsigned i = 0; i < 4; ++i) {
            host = (host << 8) | q[5+i];
            b[i] = (uint8_t)(local >> (24 - 8*i));
        }
        node->session[0] = local ^ 0x05491333u;
        node->session[1] = host ^ 0x1f123bb5u;
        node->session[2] = local ^ 0x159a55e5u;
        node->session[3] = host ^ 0x075bcd15u;
        node->keyed = true;
        arc_reply(r, b, 4);
        return;
    }
    case 0x0161:
        if (player == r->cfg.antenna) {
            r->last_scan_cmd = r->now;
            r->immediate = r->scanning = true;
        }
        b[0] = 1;
        arc_reply(r, b, modern ? 0 : 1);
        return;
    case 0x0134: case 0x0164:
        if (cmd == 0x0164 && (!node->keyed || q[4] != 1)) return;
        if (player == r->cfg.antenna && node->running) {
            r->last_scan_cmd = r->now;
            r->scanning = true;
        }
        if (node->running && node->tech) {
            b[0] = 2;
            b[1] = b[10] = node->tech == ARC_FELICA;
            memcpy(b + 2, node->id, 8);
        } else if (!modern && node->running) b[0] = 4;
        b[11] = 3;
        memcpy(b + 12, node->events, 2);
        b[14] = node->keys >> 8;
        b[15] = (uint8_t)node->keys;
        if (cmd == 0x0164) protect(node, b);
        arc_reply(r, b, cmd == 0x0164 ? 18 : 16);
        return;
    default: return;
    }
    arc_reply(r, b, 1);
}
