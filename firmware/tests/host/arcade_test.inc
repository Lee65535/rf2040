/* Exercise the firmware's actual USB parser, mailbox, radio backend and air models. */
#include "arcade/arcade.h"
static const uint8_t game_id[8] = {1,2,3,4,5,6,7,8};
static void game_open(uint32_t baud)
{
    cdc_line_coding_t coding = {.bit_rate=baud, .data_bits=8};
    tud_cdc_line_coding_cb(0, &coding);
}
static void game_reopen(uint32_t baud)
{
    mtu_dtr(false);
    crun(12);
    CHECK(!g_field, "field off after disconnect");
    game_open(baud);
    mtu_dtr(true);
    crun(4);
}
static void game_write(const void *p, unsigned len, unsigned wait)
{
    mtu_cdc_host_write(p, len);
    crun(wait);
}
static void game_start(void)
{
    game_open(57600);
    unsigned at = mtu.host_in_n;
    game_write("\xaa\xaa\xaa",3,5);
    CHECK(mtu.host_in_n == at + 2 && mtu.host_in[at] == 0xaa, "sync");
    at = mtu.host_in_n;
    game_write("\xaa\0\0\1\1\1\0\3",8,5);
    /* A new AA immediately after the handshake is also the final sync echo. */
    CHECK(mtu.host_in_n == at+9 && mtu.host_in[at] == 0xaa && !memcmp(mtu.host_in+at+1,"\xaa\0\0\1\1\1\2\5",8), "ICCA enumeration");
    game_write("\xaa\1\1\x30\4\1\0\x37",8,5);
    at = mtu.host_in_n;
    game_write("\xaa\1\1\x61\5\4\1\3\xff",9,2);
    game_write("\0\xff\0\x6e",4,120);
    CHECK(mtu.host_in_n == at+7 && !memcmp(mtu.host_in+at,"\xaa\x81\1\x61\5\0\xe8",7), "1.7 read trigger");
}
static void game_status(unsigned tech, const uint8_t *uid)
{
    unsigned at = mtu.host_in_n;
    game_write("\xaa\1\1\x34\6\0\x3c",7,8);
    uint8_t decoded[22];
    unsigned have = 0;
    for (unsigned i=at+1; i<mtu.host_in_n && have<sizeof decoded; ++i) {
        uint8_t b = mtu.host_in[i];
        if (b == 255 && i+1 < mtu.host_in_n) b = (uint8_t)~mtu.host_in[++i];
        decoded[have++] = b;
    }
    CHECK(have == 22 && mtu.host_in[at] == 0xaa && decoded[0] == 0x81 &&
          decoded[4] == 16 && decoded[5] == (uid ? 2 : 0) && decoded[6] == tech &&
          (!uid || !memcmp(decoded+7,uid,8)), "ICCA status tech %u card %u (got %u bytes)", tech, uid != NULL, have);
}
static void sc_arcade(void)
{
    uboot(0,0);
    wake_and_sam();
    g_card=false;
    CHECK(airfelica_add_card(&g_air_f, game_id, 0) == 0, "F card");
    g_card_f=true;
    game_start();
    game_status(1,game_id);
    CHECK(g_f_xfers, "poll reached FeliCa air");
    mtu_suspend(true);
    crun(850);
    CHECK(!g_field, "ACIO idle shutdown while USB is suspended");
    mtu_suspend(false);
    crun(5);
    game_status(0,NULL);
    crun(100);
    game_status(1,game_id);
    g_card_f=false;
    crun(300);
    game_status(0,NULL);
    crun(850);
    CHECK(!g_field, "idle power down");
    game_status(0,NULL);
    crun(50);
    CHECK(g_field, "resumed scan before mailbox saturation");
    for (;;) {
        rf_req_t fill = { RF_OP_NOP, RF_SRC_BOOT, rf_mb_next_seq(RF_SRC_BOOT), {0}, NULL };
        if (!rf_mb_req_push(RF_LANE_REQ,&fill)) break;
    }
    crun_c0_busy(800);
    crun(100);
    CHECK(!g_field, "idle field-off retried after a full mailbox");
    game_status(0,NULL);
    for (unsigned i=0; i<10; ++i)
        game_write("\xaa\1\1\x34\6\0\x3d",7,100); /* invalid checksum */
    CHECK(!g_field, "corrupt polls cannot keep the field on");
    game_status(0,NULL);
    crun(50);
    game_write("\xaa\1\0\3\3\0\7",7,50);
    CHECK(!g_field, "ICCA startup stops the old scan");
    /* Take over after the last 45 ms scan, before the 750 ms idle close. */
    g_card_f=true;
    game_start();
    crun(610);
    uint8_t ans[PN532_BODY_MAX];
    CHECK(CMD(ans,50,"UART field on",0xd4,0x32,1,1)==2 && g_field, "UART took over");
    const unsigned offs = g_field_offs;
    crun(100);
    CHECK(g_field && g_field_offs == offs, "late ACIO close preserves the UART field");
    CHECK(CMD(ans,50,"UART field off",0xd4,0x32,1,0)==2 && !g_field, "UART released field");
    game_reopen(115200);
    exchange("ping\n", "ping\r\nok pong\r\n");
}
static void sc_arcade_v(void)
{
    uboot(0,0);
    g_card=false;
    CHECK(air15693_add_card(&g_air_v,game_id)==0, "V card");
    g_card_v=true;
    game_start();
    uint8_t uid[8];
    for (unsigned i=0; i<8; ++i) uid[i]=g_air_v.cards[0].card.uid[7-i];
    game_status(0,uid);
    game_reopen(115200);
}
static void sc_arcade_switch(void)
{
    uboot(0,0);
    exchange("/arcade\n", "/arcade\r\n/arcade aime taiko icca=1.7 nodes=2 player=1\r\n");
    exchange("arcade\n", "arcade\r\n/arcade aime taiko icca=1.7 nodes=2 player=1\r\n");
    game_open(38400);
    acheck(AIME_CMD_RESET,NULL,0,AIME_STATUS_INVALID,NULL,0);
    acheck(AIME_CMD_LED_VERSION,NULL,0,0,NULL,0);
    acheck(AIME_CMD_FW_VERSION,NULL,0,0,"TN32MSEC003S F/W Ver1.2",23);
    acheck(AIME_CMD_LED_INFO,NULL,0,0,"15084\xff\x10\x00\x12",9);
    uint8_t wire[513], answer[PN532_BODY_MAX];
    unsigned at = mtu.host_in_n;
    game_write(wire,awire(wire,1,AIME_CMD_LED_SET,-1,"\xaa\0\xff",3),10);
    CHECK(at == mtu.host_in_n, "no LED reply");
    game_reopen(38400);
    g_card=false;
    CHECK(airfelica_add_card(&g_air_f, game_id, 0) == 0, "F card");
    g_card_f=true;
    CHECK(CCMD(answer,80,"Reset",0xd4,0x18,1)==2 && answer[1]==0x19, "Sony reset");
    game_write("\0\0\xff\0\xff\0",6,15);
    CHECK(CCMD(answer,80,"ReadGPIO",0xd4,12)==5 && answer[2]==32, "BNGRW GPIO");
    CHECK(CCMD(answer,200,"NFC-F",0xd4,0x4a,1,1,0,255,255,0,0)==22 &&
          !memcmp(answer+6,game_id,8), "Namco FeliCa poll");
    CHECK(CCMD(answer,80,"unconfirmed Reset",0xd4,0x18,1)==2 && g_field, "wait for reset ACK");
    CHECK(CCMD(answer,200,"A0",0xd4,0xa0,200,0,18,6,1,2,3,4,5,6,7,8,1,11,0,2,128,0,128,1)==48 &&
          answer[1]==0xa1 && !answer[2] && answer[3]==45 && answer[4]==7, "A0 two-block read");
    CHECK(CCMD(answer,100,"Release",0xd4,0x52,1)==4 && answer[2]==1 && !answer[3], "release layout");
    CHECK(CCMD(answer,200,"reselect",0xd4,0x4a,1,1,0,255,255,0,0)==22, "reselect before reset");
    CHECK(CCMD(answer,80,"confirmed Reset",0xd4,0x18,1)==2 && g_field, "hold field until ACK");
    game_write("\0\0\xff\0\xff\0",6,15);
    CHECK(!g_field, "confirmed reset drops field");
    game_reopen(115200);
    CHECK(CCMD(answer,100,"ordinary PN532",0xd4,0x02)==6 && answer[2]==0x32, "PN532 restored");
    game_reopen(115200);
    acheck(AIME_CMD_RESET,NULL,0,AIME_STATUS_INVALID,NULL,0);
    acheck(AIME_CMD_HW_VERSION,NULL,0,0,"837-15396",9);
    CHECK(!usb_cdc_stats()->tx_dropped, "no CDC drops");
}

static void game_low_dtr(void)
{
    uboot(0,0);
    mtu_dtr(false);
    crun(5);
    g_card = false;
    CHECK(airfelica_add_card(&g_air_f,game_id,0)==0, "DTR-low F card");
    g_card_f = true;
    /* No SET_LINE_CODING. TinyUSB defaults to 115200. */
    game_write("\0\0\xff\x20\xe0\xd4\x00",7,250); /* incomplete, ignored PN532 */
    acheck(AIME_CMD_HW_VERSION,NULL,0,0,"837-15396",9);
    acheck(AIME_CMD_RADIO_ON,NULL,0,0,NULL,0);
    game_start(); /* Aime -> ACIO without a DTR edge */
    game_status(1,game_id);
    game_write("\xaa\1\1\x60\7\4\1\2\3\4\x77",11,10);
    crun(5100);
    CHECK(!g_field, "idle ACIO released RF");
    game_open(57600); /* same line coding must preserve the session */
    unsigned at = mtu.host_in_n;
    game_write("\xaa\1\1\x64\x08\1\x10\x7f",8,120);
    CHECK(mtu.host_in_n >= at+25 && mtu.host_in[at+5] == 18, "protected poll resumed");
    game_status(1,game_id);
    game_open(38400);
    uint8_t a[PN532_BODY_MAX];
    CHECK(CCMD(a,80,"Reset",0xd4,0x18,1)==2 && a[1]==0x19, "ACIO -> Taiko on rate change");
    for (unsigned baud=19200; baud>=9600; baud/=2) {
        mtu_dtr(true);
        crun(5);
        mtu_dtr(false);
        crun(5);
        game_open(baud);
        at = mtu.host_in_n;
        game_write("\xaa\0\0\1\1\1\0\3",8,10);
        CHECK(mtu.host_in_n == at+8 && !memcmp(mtu.host_in+at,"\xaa\0\0\1\1\1\2\5",8),
              "ACIO fallback baud %u",baud);
    }
    game_open(38400);
    game_write("\xaa\0\0\1\1\1\0\3",8,10);
    crun(5100);
    acheck(AIME_CMD_HW_VERSION,NULL,0,0,"TN32MSEC003S H/W Ver3.0",23);
    /* First transfer of another game lands on the idle-expiry tick. */
    g_now += 5100000u;
    CHECK(CCMD(a,80,"Reset after gap",0xd4,0x18,1)==2 && a[1]==0x19,
          "DTR-low timeout preserves already queued new input");

    game_write("\0\0\xff\0\xff\0",6,15);
    CHECK(CCMD(a,200,"select F",0xd4,0x4a,1,1,0,255,255,0,0)==22, "DTR-low FeliCa poll");
    /* Keep the RF core busy for the full A0 timeout (12000 half-ms ticks). */
    const unsigned closes = usb_cdc_stats()->disconnects;
    const uint8_t req[] = {0xd4,0xa0,0xe0,0x2e,10,4,1,2,3,4,5,6,7,8};
    cflush();
    cframe(req,sizeof req);
    crun_c0_busy(5900);
    const ev_t *ack = cnext(0);
    CHECK(ack && ack->kind==PN_RX_ACK && !cnext(0) && usb_cdc_stats()->disconnects==closes,
          "DTR-low Taiko keeps waiting past the idle deadline");
    crun_c0_busy(150);
    const ev_t *reply = cnext(0);
    CHECK(reply && reply->kind==PN_RX_FRAME && reply->n==3 && !memcmp(reply->body,"\xd5\xa1\1",3),
          "DTR-low A0 reports the six-second RF timeout");
    crun(4800);
    CHECK(usb_cdc_stats()->disconnects==closes, "Taiko idle timer starts after the reply");
    crun(300);
    CHECK(usb_cdc_stats()->disconnects==closes+1, "idle DTR-low Taiko still closes");
}

static void game_empty_result(void)
{
    arc_reader r;
    const arc_config cfg = {.profile=ARC_TAIKO};
    CHECK(arc_init(&r,&cfg), "Taiko codec");
    uint8_t wire[ARC_FRAME];
    const uint8_t cmd[] = {0xd4,0xa0,200,0,2,4};
    size_t n = arc_pn_frame(wire,cmd,sizeof cmd);
    for (size_t i=0; i<n; ++i) CHECK(arc_feed(&r,wire[i]), "A0 request");
    CHECK(arc_read(&r,wire,sizeof wire)==6, "A0 ACK");
    const uint8_t *request;
    CHECK(arc_take_request(&r,&request)==5 && request[1]==0x40, "A0 translated");
    arc_complete(&r,(const uint8_t[]){0xd5,0x41,0},3);
    CHECK(arc_read(&r,wire,sizeof wire)==10 && !memcmp(wire,"\0\0\xff\3\xfd\xd5\xa1\0\x8a\0",10),
          "status-only success remains success");
}

static void game_icca_keys(void)
{
    arc_reader r;
    const arc_config cfg = {.profile=ARC_ICCA17, .nodes=2};
    CHECK(arc_init(&r,&cfg), "ICCA keypad");
    const uint8_t poll[] = {0xaa,1,1,0x34,6,0,0x3c};
    const struct { uint16_t held; uint8_t latest, previous; } samples[] = {
        {0x0300, 0x99, 0x88},  /* two new keys, lowest index first */
        {0x0300, 0x99, 0x88},  /* holding and releasing add no events */
        {0x0000, 0x99, 0x88},
        {0x803f, 0x8f, 0xf5},  /* seven presses wrap the counter */
    };
    for (size_t i=0; i<sizeof samples/sizeof samples[0]; ++i) {
        uint16_t held = samples[i].held;
        arc_keys(&r,1,held);
        for (size_t j=0; j<sizeof poll; ++j) CHECK(arc_feed(&r,poll[j]), "ICCA keypad poll");
        uint8_t wire[ARC_FRAME];
        /* No escaped bytes precede or occur in these keypad fields. */
        CHECK(arc_read(&r,wire,sizeof wire) >= 23 && wire[5] == 16 &&
              wire[18] == samples[i].latest && wire[19] == samples[i].previous &&
              wire[20] == held >> 8 && wire[21] == (uint8_t)held,
              "ICCA key events and held mask, sample %zu",i);
    }
}

static void sc_arcade_legacy(void)
{
    game_icca_keys();
    game_empty_result();
    game_low_dtr();
    uboot(0,0);
    exchange("arcade 16\n", "arcade 16\r\n/arcade aime taiko icca=1.6 nodes=2 player=1\r\n");
    exchange("/arcade p2\n", "/arcade p2\r\n/arcade aime taiko icca=1.6 nodes=2 player=2\r\n");
    game_reopen(57600);
    unsigned at = mtu.host_in_n;
    game_write("\xaa\2\1\x61\5\4\1\3\xff\0\xff\0\x6f",13,15);
    CHECK(mtu.host_in_n == at + 8 && !memcmp(mtu.host_in+at,"\xaa\x82\1\x61\5\1\1\xeb",8), "1.6, player 2");
    game_reopen(115200);
    exchange("/arcade default\n", "/arcade default\r\n/arcade aime taiko icca=1.7 nodes=2 player=1\r\n");
    mtu_dtr(false);
    crun(5);
    game_open(115200);
    at = mtu.host_in_n;
    game_write("reset\n",6,10);
    CHECK(!g_reboots && mtu.host_in_n == at, "no console with DTR low");
    acheck(AIME_CMD_HW_VERSION,NULL,0,0,"837-15396",9);
    acheck(AIME_CMD_RADIO_ON,NULL,0,0,NULL,0);
    CHECK(g_field, "DTR-low RF on");
    tud_cdc_line_state_cb(0, false, true);
    crun(10);
    CHECK(g_field, "RTS-only change preserves a DTR-low session");
    crun(5100);
    CHECK(!g_field, "DTR-low field off on inactivity");
    game_open(38400);
    uint8_t a[PN532_BODY_MAX];
    CHECK(CCMD(a,80,"Reset",0xd4,0x18,1)==2 && a[1]==0x19, "DTR-low Taiko");
    mtu_dtr(true);
    crun(10);
    exchange("ping\n", "ping\r\nok pong\r\n");
}

/* Optional host-only bridge for a serial client. Run --probe BAUD CARD,
 * then exchange length-prefixed chunks on stdin/stdout, little endian.
 * Advance simulated time after each OUT chunk, including an empty one. */
static int game_probe(const char *baud, const char *card)
{
    uboot(0,0);
    if (!strcmp(baud,"38400")) game_open(38400);
    else if (!strcmp(baud,"57600")) game_open(57600);
    else if (!strcmp(baud,"115200")) game_open(115200);
    else return 2;
    g_card = !strcmp(card,"a");
    if (!strcmp(card,"f")) {
        if (airfelica_add_card(&g_air_f, game_id, 0) != 0) return 3;
        g_card_f = true;
    } else if (!strcmp(card,"v")) {
        if (air15693_add_card(&g_air_v,game_id) != 0) return 3;
        g_card_v = true;
    } else if (!g_card && strcmp(card,"none")) return 2;
    uint8_t packet[513];
    for (;;) {
        int lo = getchar();
        if (lo == EOF) return g_fail ? 1 : 0;
        int hi = getchar();
        if (hi == EOF) return 4;
        unsigned n = (unsigned)(lo | (hi << 8));
        if (n > sizeof packet || fread(packet,1,n,stdin) != n) return 4;
        unsigned at = mtu.host_in_n;
        if (n) mtu_cdc_host_write(packet,n);
        crun(100);
        unsigned count = mtu.host_in_n - at;
        if (count > 65535) return 4;
        putchar(count & 255);
        putchar(count >> 8);
        if (fwrite(mtu.host_in+at,1,count,stdout) != count || fflush(stdout)) return 4;
    }
}

static void sc_arcade_cancel(void)
{
    uboot(0,0);
    game_open(38400);
    g_card = false;
    cflush();
    /* Hold the radio core. A host ACK cancels its outstanding job. */
    cframe((const uint8_t[]){0xd4,0x4a,1,0},4);
    crun_c0_busy(4);
    CHECK(g_cev_n == g_cev_rd + 1 && g_cev[g_cev_rd].kind == PN_RX_ACK, "ACK before RF");
    cflush();
    unsigned at = mtu.host_in_n;
    mtu_cdc_host_write((const uint8_t *)"\0\0\xff\0\xff\0",6);
    crun_c0_busy(4);
    crun(60);
    CHECK(mtu.host_in_n == at && !g_field, "no stale reply after host cancel");
    uint8_t out[PN532_BODY_MAX];
    CHECK(CCMD(out,100,"no target",0xd4,0x4a,1,0)==3 && !out[2], "empty Type A result");
    /* Switch directly from the second outstanding Namco job to ACIO. */
    cframe((const uint8_t[]){0xd4,0x4a,1,0},4);
    crun_c0_busy(4);
    mtu_dtr(false);
    crun_c0_busy(3);
    game_open(57600);
    mtu_dtr(true);
    crun_c0_busy(3);
    at = mtu.host_in_n;
    game_write("\xaa\0\0\1\1\1\0\3",8,90);
    CHECK(mtu.host_in_n == at+8 && !memcmp(mtu.host_in+at,"\xaa\0\0\1\1\1\2\5",8) &&
          !g_field,"old RF work cannot contaminate the new ACIO port");
}

static void game_header_retries(void)
{
    uint8_t body[ARC_MAX], wire[ARC_FRAME];
    const uint8_t retry[] = {0,0,255,2,254,0xd4,12,0x20,0};
    for (unsigned i=0; i<sizeof body; ++i) body[i]=(uint8_t)(17*i+19);
    for (unsigned len=1; len<=ARC_MAX; ++len) {
        size_t n = arc_pn_frame(wire,body,len);
        arc_parser parser = {0};
        enum arc_event e = ARC_MORE;
        for (size_t i=0; i<n; ++i) e = arc_pn_byte(&parser,wire[i]);
        CHECK(e==ARC_PACKET && parser.pos==len && !memcmp(parser.data,body,len),
              "Sony round trip length %u",len);
        for (size_t cut=1; cut+len+2<n; ++cut) {
            memset(&parser,0,sizeof parser);
            for (size_t i=0; i<cut; ++i) arc_pn_byte(&parser,wire[i]);
            for (size_t i=0; i<sizeof retry; ++i) e = arc_pn_byte(&parser,retry[i]);
            CHECK(e==ARC_PACKET && parser.pos==2 && !memcmp(parser.data,retry+5,2),
                  "Sony retry length %u after %u header bytes",len,(unsigned)cut);
        }
    }
}

static void sc_arcade_flow(void)
{
    uboot(0,0);
    game_header_retries();
    game_open(57600);
    unsigned at = mtu.host_in_n;
    game_write("\xaa\0\0\1\1\1\0\4",8,10);
    CHECK(mtu.host_in_n == at, "reject corrupt ACIO enumeration");
    mtu.host_reads = false;
    for (unsigned i = 0; i < 260; i++)
        mtu_cdc_host_write((const uint8_t *)"\xaa\0\0\1\1\1\0\3",8);
    crun(60);
    CHECK(mtu.host_in_n == at && mtu.rx_head != mtu.rx_tail, "backpressure applied");
    mtu.host_reads = true;
    crun(400);
    CHECK(mtu.host_in_n == at + 260*8 && !usb_cdc_stats()->tx_dropped,"all ACIO replies delivered");
    for (unsigned i=at; i+8<=mtu.host_in_n; i+=8)
        CHECK(!memcmp(mtu.host_in+i,"\xaa\0\0\1\1\1\2\5",8), "ACIO byte order at %u",i);
    /* Restart an incomplete packet, then stuff both reserved checksum values. */
    at = mtu.host_in_n;
    game_write("\xaa\1\1\xaa\1\1\x30\xf7\1\0\x2a",11,5);
    game_write("\xaa\1\1\x30\x4c\1\0\x7f",8,5);
    CHECK(mtu.host_in_n == at+18 &&
          !memcmp(mtu.host_in+at,"\xaa\x81\1\x30\xf7\1\0\xff\x55"
                                 "\xaa\x81\1\x30\x4c\1\0\xff\0",18), "escaped ACIO checksums");
    game_reopen(38400);
    /* Embedded markers in a bad Sony frame cannot select ACIO or Aime. */
    at = mtu.host_in_n;
    game_write("\0\0\xff\4\xfc\xd4\x0e\xaa\xe0\0\0",11,10);
    CHECK(mtu.host_in_n == at, "no ACK for invalid checksum");
    uint8_t ans[PN532_BODY_MAX];
    CHECK(CCMD(ans,80,"GPIO after corrupt frame",0xd4,12)==5 && ans[2]==32,"recover after bad checksum");
    game_write("\0\0\xff",3,2); /* truncated header immediately before a retry */
    CHECK(CCMD(ans,80,"GPIO retry",0xd4,12)==5 && ans[2]==32,"recover after truncated header");
    game_write("\0\0\xff\0\xff",5,2);
    CHECK(CCMD(ans,80,"GPIO after short ACK",0xd4,12)==5 && ans[2]==32,"recover after missing ACK postamble");
}
