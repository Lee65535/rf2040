/* Included in usb_cdc.c on core1. No RF calls here. The normal CDC PN532
 * session still owns its job and gets it back via usb_cdc_rsp(). */
#include "arcade/arcade.h"

static arc_reader game;
static bool game_active;
static uint32_t game_baud;
static unsigned game_minor = RF2040_ICCA_MINOR;
static unsigned game_player = RF2040_ICCA_PLAYER;
static unsigned game_nodes = RF2040_ICCA_NODES;
static uint32_t binary_last_ms;
_Static_assert(ARC_FRAME == PN532_FRAME_MAX, "PN532 envelope size");
static uint8_t game_wire[ARC_FRAME + 6];

static bool game_rate_supported(void)
{
    return game_baud == 9600 || game_baud == 19200 || game_baud == 38400 ||
           game_baud == 57600 || game_baud == 115200;
}

static uint32_t game_nonce(void *ctx)
{
    (void)ctx;
    static uint32_t serial;
    return usb_now_ms() ^ (++serial * 0x9e3779b9u);
}

static void game_output(void *ctx, uint8_t group, uint8_t mode)
{
    (void)ctx;
    if (group != 1) return; /* no buzzer on these carriers */
    switch (mode) {
    case 0x00: rf_leds_panel(0, 0, 0); break;
    case 0x08: case 0x16: rf_leds_panel(128, 0, 0); break;
    case 0x0b: rf_leds_selftest_start(); break;
    case 0x0c: case 0x11: rf_leds_panel(0, 128, 0); break;
    case 0x05: case 0x1b: rf_leds_panel(0, 0, 128); break;
    }
}

static void game_begin(bool taiko)
{
    arc_config cfg = {
        .profile = taiko ? ARC_TAIKO : game_minor == 6 ? ARC_ICCA16 : ARC_ICCA17,
        .nodes = game_nodes, .antenna = game_player,
        .nonce = game_nonce, .output = game_output
    };
    arc_init(&game, &cfg);
    game_active = true;
    arc_tick(&game, usb_now_ms());
}

/* The inner session already validated its own command and built this reply.
 * Ignore its ACK, since the PC got one before the transaction was posted. */
static void game_response(const uint8_t *wire, uint16_t n)
{
    if (n == PN532_ACK_LEN) return;
    unsigned h = n >= 10 && wire[3] == 255 && wire[4] == 255 ? 8u : 5u;
    if (n < h + 3u) { arc_complete(&game, NULL, 0); return; }
    const uint8_t *data = wire + h;
    unsigned size = n - h - 2;
    arc_complete(&game, data, size);
}

static bool game_drain(void)
{
    if (!game.out) return true;
    if (tx_room() < game.out) return false;
    size_t count = arc_read(&game, game_wire, sizeof game_wire);
    return tx_put(game_wire, (uint32_t)count);
}

static void game_task(void)
{
    if (!game_active || !game_drain()) return;
    if (arc_take_cancel(&game)) pn532_sess_disconnect(&s_sess);
    if (s_sess.inflight || s_sess.reinit || s_sess.field_pending || s_sess.field_seq || s_sess.held) return;
    const uint8_t *q;
    size_t n = arc_take_request(&game, &q);
    if (n) {
        /* Default PN532 retries are infinite. A scanner needs a real empty reply. */
        if (q[1] == 0x4a && s_sess.pn.max_retry_passive == 255) s_sess.pn.max_retry_passive = 0;
        uint32_t len = pn_build_frame(game_wire, q, (uint16_t)n);
        if (!len || pn532_sess_rx(&s_sess, game_wire, len) != len) arc_complete(&game, NULL, 0);
    }
}

/* Called only after ownership of the validated Aime frame returns to core1.
 * The classic board and the high-speed board identify differently. */
static int game_aime_reply(int n)
{
    const aime_rx_t *rx = &s_aime.rx;
    bool old = game_baud == 38400;
    const uint8_t *p = NULL;
    int len = 0;
    switch (aime_cmd(rx)) {
    case AIME_CMD_RESET:
        /* Both generations report 03 when already in normal mode (0x62).
         * The LED board's 0xf5 still returns success. */
        return aime_encode_resp(aime_addr(rx), aime_seq(rx), aime_cmd(rx), AIME_STATUS_INVALID,
                                NULL, 0, s_aime.out, sizeof s_aime.out);
    case AIME_CMD_FW_VERSION:
        if (!old) return n;
        p = (const uint8_t *)"TN32MSEC003S F/W Ver1.2";
        len = 23;
        break;
    case AIME_CMD_HW_VERSION:
        if (!old) return n;
        p = (const uint8_t *)"TN32MSEC003S H/W Ver3.0";
        len = 23;
        break;
    case AIME_CMD_LED_INFO:
        p = old ? (const uint8_t *)"15084\xff\x10\x00\x12" : (const uint8_t *)"000-00000\xff\x11\x40";
        len = old ? 9 : 12;
        break;
    case AIME_CMD_LED_SET:
        if (aime_plen(rx) == 3) {
            p = aime_payload(rx);
            rf_leds_panel(p[0], p[1], p[2]);
        }
        return 0; /* no reply, including on an ignored colour */
    default: return n;
    }
    return aime_encode_resp(aime_addr(rx), aime_seq(rx), aime_cmd(rx), 0, p, len,
                            s_aime.out, sizeof s_aime.out);
}
