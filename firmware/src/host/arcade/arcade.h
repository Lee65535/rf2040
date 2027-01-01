#ifndef ARCADE_H
#define ARCADE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* One context per PC port. Single-threaded, no allocation. All times in ms. */
enum arc_profile { ARC_ICCA16, ARC_ICCA17, ARC_TAIKO };
enum arc_card { ARC_EMPTY, ARC_ISO15693, ARC_FELICA };
enum { ARC_MAX = 265, ARC_FRAME = ARC_MAX + 10 };

typedef struct {
    enum arc_profile profile;
    uint8_t nodes;       /* 1 or 2 ICCAs */
    uint8_t antenna;     /* local player 1 or 2, 0 for external arc_card() */
    void *user;
    uint32_t (*nonce)(void *user);
    void (*output)(void *user, uint8_t group, uint8_t mode);
} arc_config;

typedef struct {
    uint8_t data[ARC_MAX];
    uint16_t pos, need;
    uint8_t state, sum;
} arc_parser;

typedef struct {
    uint32_t session[4];
    uint16_t keys;
    uint8_t events[2], id[8], tech;
    bool running, powered, keyed;
} arc_node;

typedef struct {
    arc_config cfg;
    arc_parser host;
    arc_node node[2];
    uint8_t tx[ARC_FRAME + 6], request[ARC_MAX];
    uint16_t out, sent, req_len;
    uint32_t now, last_rx, last_scan_cmd, started, last_poll, last_seen, timeout;
    uint8_t first, pending, opcode;
    bool cancel, scanning, immediate, reset_wait_ack;
} arc_reader;

bool arc_init(arc_reader *r, const arc_config *cfg);
void arc_tick(arc_reader *r, uint32_t now);
/* Drain output before feeding another host byte. false means retry this byte. */
bool arc_feed(arc_reader *r, uint8_t byte);
size_t arc_read(arc_reader *r, uint8_t *dst, size_t capacity);
void arc_card(arc_reader *r, unsigned player, enum arc_card tech, const uint8_t id[8]);
void arc_keys(arc_reader *r, unsigned player, uint16_t held);

/* Controller seam. Dispatch after the host ACK has been transmitted.
 * On cancel, release any field still owned by this session and discard
 * old completions before the next request, even on idle scan shutdown.
 * Take once, copy D4... immediately. Complete with D5... or NULL,0 on failure. */
bool arc_take_cancel(arc_reader *r);
size_t arc_take_request(arc_reader *r, const uint8_t **data);
void arc_complete(arc_reader *r, const uint8_t *data, size_t n);

/* Normal + extended PN53x/Sony wire codec, also usable by an external HSU driver.
 * dst must have ARC_FRAME bytes. Zero-init each independent parser. */
enum arc_event { ARC_MORE, ARC_PACKET, ARC_ACK, ARC_BAD };
enum arc_event arc_pn_byte(arc_parser *p, uint8_t b);
size_t arc_pn_frame(uint8_t *dst, const uint8_t *data, size_t n);
extern const uint8_t arc_ack[6];
#endif
