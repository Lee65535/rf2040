#include "internal.h"

bool arc_init(arc_reader *r, const arc_config *cfg)
{
    if (!r || !cfg || (unsigned)cfg->profile > ARC_TAIKO) return false;
    if (cfg->profile != ARC_TAIKO &&
        (!cfg->nodes || cfg->nodes > 2 || cfg->antenna > cfg->nodes)) return false;
    arc_config copy = *cfg;
    memset(r, 0, sizeof *r);
    r->cfg = copy;
    r->first = 1;
    return true;
}

void arc_card(arc_reader *r, unsigned player, enum arc_card tech, const uint8_t id[8])
{
    if (player < 1 || player > 2 || (unsigned)tech > ARC_FELICA) return;
    arc_node *node = &r->node[player - 1];
    node->tech = id ? tech : ARC_EMPTY;
    if (node->tech) memcpy(node->id, id, 8);
    else memset(node->id, 0, 8);
}

void arc_keys(arc_reader *r, unsigned player, uint16_t held)
{
    if (player < 1 || player > 2) return;
    arc_node *node = &r->node[player - 1];
    uint16_t rising = held & ~node->keys;
    node->keys = held;
    /* A single sample has no timestamps. Break ties by ascending key index
     * and advance the event counter for every press, retaining the last two. */
    for (unsigned bit = 0; rising; ++bit, rising >>= 1) {
        if (!(rising & 1u)) continue;
        node->events[1] = node->events[0];
        unsigned next = node->events[0] ? (node->events[0] + 16u) & 0x70 : 0;
        node->events[0] = 0x80 | next | bit;
    }
}

void arc_abort(arc_reader *r)
{
    r->cancel = true;
    r->pending = NFC_IDLE;
    r->req_len = 0;
}

void arc_stop_scan(arc_reader *r)
{
    if (!r->scanning) return;
    r->scanning = r->immediate = false;
    /* Session close checks field ownership. An explicit RFConfiguration
     * off could turn off a field another port acquired after our scan. */
    arc_abort(r);
}

bool arc_take_cancel(arc_reader *r)
{
    bool cancel = r->cancel;
    r->cancel = false;
    return cancel;
}

void arc_submit(arc_reader *r, unsigned kind, const uint8_t *data, size_t n, uint32_t ms)
{
    if (data != r->request) memcpy(r->request, data, n);
    r->req_len = n;
    r->pending = kind;
    r->started = r->now;
    r->timeout = ms;
}

size_t arc_take_request(arc_reader *r, const uint8_t **data)
{
    if (r->cancel || r->out || !r->req_len) return 0;
    size_t n = r->req_len;
    *data = r->request;
    r->req_len = 0;
    r->started = r->now;
    return n;
}

void arc_complete(arc_reader *r, const uint8_t *data, size_t n)
{
    if (!r->pending || r->req_len) return;
    unsigned kind = r->pending;
    r->pending = NFC_IDLE;
    if (!data || n > ARC_MAX || n < 2 || data[0] != 0xd5 ||
        data[1] != (uint8_t)(r->request[1] + 1)) n = 0;
    if (kind == NFC_HOST) arc_result(r, data, n);
    if (kind != NFC_SCAN) return;
    /* The private ISO 15693 result must pass the same pending-job check. */
    if (n == 12 && data[2] == 1 && data[3] == 0x56) {
        arc_card(r, r->cfg.antenna, ARC_ISO15693, data + 4);
        r->last_seen = r->now;
    } else if ((n == 22 || n == 24) && data[2] == 1 && data[3] == 1 &&
        data[4] == n - 4 && data[5] == 1) {
        arc_card(r, r->cfg.antenna, ARC_FELICA, data + 6);
        r->last_seen = r->now;
    }
}

void arc_tick(arc_reader *r, uint32_t now)
{
    r->now = now;
    if (now - r->last_rx >= 100) r->host.state = 0;
    if (r->pending && !r->req_len && now - r->started >= r->timeout) {
        arc_complete(r, NULL, 0);
        arc_abort(r);
    }
    if (r->cfg.profile == ARC_TAIKO || !r->cfg.antenna) return;
    if (now - r->last_seen >= 160) arc_card(r, r->cfg.antenna, ARC_EMPTY, NULL);
    if (now - r->last_scan_cmd >= 750) arc_stop_scan(r);
    if (!r->scanning || r->pending || r->out) return;
    if (r->immediate || now - r->last_poll >= 45) {
        static const uint8_t poll[] = {0xd4,0x4a,1,1,0,255,255,0,0};
        arc_submit(r, NFC_SCAN, poll, sizeof poll, 250);
        r->last_poll = now;
        r->immediate = false;
    }
}
