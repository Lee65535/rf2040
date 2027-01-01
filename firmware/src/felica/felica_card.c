// SPDX-License-Identifier: MIT
/* FeliCa Lite-S application layer (docs/m2c-felica-design.md §9.1). Pure C.
 * Ported from FeLeeCa felica.c (project owner's code, D11), which is itself
 * ported from the SiliCa fork (commit 7f40ed7, src/1_1/src/main.cpp,
 * Unlicense): function structure, status flags and edge-case behaviour follow
 * the fork's main.cpp. See felica_card.h for what was dropped. */
#include "felica_card.h"
#include <stddef.h>
#include <string.h>
#include "rf_types.h"   /* RF_APP_RAMFUNC (M3-S8, docs/m3-design.md §15.21) */

/* Status flags */
#define SF1_OK 0x00
#define SF1_ERROR 0xFF
#define SF2_OK 0x00
#define SF2_SERVICE_COUNT 0xA1      /* service/node count out of range */
#define SF2_BLOCK_COUNT 0xA2        /* block count out of range */
#define SF2_NO_NODE 0xA6            /* referenced node does not exist / bad block list */
#define SF2_BLOCK_NUMBER 0xA8       /* block number out of range */
#define SF2_MAC_MIXED 0xB0          /* MAC (81) and MAC_A (91) in one read (MAC on) */
#define SF2_RC_MAC_WCNT 0xB2        /* MAC_A without RC this session, a MAC_A that does not check, WCNT at its end */

#define WCNT_MAX 0xFFFFFFu          /* the write count stops there; a write with MAC_A is refused then */

static felica_card_t *card;
static uint8_t *response;
static uint8_t events;

static const uint8_t default_pmm[8] = {0x00, 0xF1, 0x00, 0x00, 0x00, 0x01, 0x43, 0x00}; /* FeliCa Lite-S */

void felica_default_pmm(uint8_t pmm[8])
{
    memcpy(pmm, default_pmm, 8);
}

void felica_defaults(felica_card_t *c, const uint8_t uid[8])
{
    memset(c, 0, sizeof(*c));
    if (uid) {
        memcpy(c->idm, uid, 8);
        c->idm[0] &= 0x0F; /* upper nibble = system index 0 */
    }
    memcpy(c->pmm, default_pmm, 8);
    felica_default_codes(c->system_code, c->service_code, c->id_tail);
    /* a blank Lite-S card is exactly an Amusement IC card: that kind's defaults, write protection on, MAC
     * off; the factory keys (zero, key_check 0) */
    c->flags = FELICA_IMG_OWN | FELICA_IMG_PROTECT | FELICA_IMG_KEYS;
}

void felica_default_codes(uint8_t sys[8], uint8_t svc[8], uint8_t tail[8])
{
    memset(sys, 0, 2 * FELICA_SYSTEM_MAX);
    memset(svc, 0, 2 * FELICA_SERVICE_MAX);
    memset(tail, 0, 8);
    sys[0] = FELICA_SC_AIC_HI;   /* 88B4: FeliCa Lite-S, the Amusement IC code */
    sys[1] = FELICA_SC_AIC_LO;
    svc[0] = 0x09;   /* 0x0009 read/write */
    svc[2] = 0x0B;   /* 0x000B read only */
    tail[1] = 0x78;  /* DFC 0x0078 (Amusement IC, as in the SiliCa fork) */
}

void felica_init(felica_card_t *c)
{
    card = c;
    events = 0;
}

/* A reader wrote part: it stays in the image (readable while the field lasts); the event says whether to persist. */
static void wrote(uint8_t ev)
{
    events |= ev;
}

static bool protect_on(void)
{
    return card && (card->flags & FELICA_IMG_PROTECT) != 0;
}

uint8_t felica_key_check(const felica_card_t *c)
{
    const uint8_t *p = c->ckv;
    uint8_t x = 0;
    for (int i = 0; i < 2 + 3 + 16; i++)     /* ckv, wcnt, ck: rotate, then add the byte in */
        x = (uint8_t)(((x << 1) | (x >> 7)) ^ p[i]);
    return x;
}

void felica_keys_seal(felica_card_t *c)
{
    c->key_check = felica_key_check(c);
}

bool felica_key_set(const uint8_t ck[16])
{
    uint8_t any = 0;
    for (int i = 0; i < 16; i++) any |= ck[i];
    return any != 0;
}

static bool mac_on(void)
{
    return (card->flags & FELICA_IMG_MAC) != 0;
}

/* A write command that went through with MAC on: one more write counted (it stops at WCNT_MAX). */
static void count_write(void)
{
    uint32_t w = card->wcnt[0] | card->wcnt[1] << 8 | (uint32_t)card->wcnt[2] << 16;
    if (w >= WCNT_MAX) return;
    w++;
    card->wcnt[0] = (uint8_t)w;
    card->wcnt[1] = (uint8_t)(w >> 8);
    card->wcnt[2] = (uint8_t)(w >> 16);
    felica_keys_seal(card);
    wrote(FELICA_EV_DATA_CHANGED);
}

uint8_t RF_APP_RAMFUNC(felica_take_events)(void)
{
    uint8_t e = events;
    events = 0;
    if (protect_on())
        e &= (uint8_t)~FELICA_EV_DATA_CHANGED;   /* protected: nothing to save (a new IDm still reaches the front end) */
    return e;
}

static void set_status(uint8_t sf1, uint8_t sf2)
{
    response[0] = 12;
    response[10] = sf1;
    response[11] = sf2;
}

/* The image's system codes include the NFC Forum Type 3 Tag (NDEF) system code 12FC : it is then a Lite-S with
 * NDEF on (MC SYS_OP = 01, read_block()), one system that also answers to 12FC. */
static bool has_ndef_system(void)
{
    for (int i = 0; i < FELICA_SYSTEM_MAX; i++) {
        const uint8_t *sc = card->system_code + 2 * i;
        if (sc[0] == 0 && sc[1] == 0)
            break;
        if (sc[0] == FELICA_SC_NDEF_HI && sc[1] == FELICA_SC_NDEF_LO)
            return true;
    }
    return false;
}

/* true: answered (response filled); false: no answer. */
static bool polling(const uint8_t *command)
{
    if (command[0] < 6)
        return false;

    /* find system code */
    int system_index = -1;
    for (int i = 0; i < FELICA_SYSTEM_MAX; i++) {
        uint8_t sc1 = card->system_code[2 * i];
        uint8_t sc2 = card->system_code[2 * i + 1];
        if (sc1 == 0 && sc2 == 0)
            break;
        if ((command[2] == sc1 || command[2] == 0xFF) && (command[3] == sc2 || command[3] == 0xFF)) {
            system_index = i;
            break;
        }
    }

    /* avoid bricking cards: always answer the wildcard */
    if (command[2] == 0xFF && command[3] == 0xFF)
        system_index = 0;

    if (system_index == -1)
        return false;

    /* A Lite-S with NDEF on (12FC among the codes) has one system that also answers to 12FC: every poll gets the IDm as
     * it is (system index 0, as a real Lite-S with SYS_OP 01), and request code 01 names the code that matched (12FC for
     * a 12FC poll). Without 12FC a code past the first carries its index in the IDm's upper nibble, as before. */
    const uint8_t *named = card->system_code + 2 * system_index;
    if (has_ndef_system())
        system_index = 0;

    uint8_t request_code = command[4];
    if (request_code > 0x02)
        return false;

    response[0] = (request_code == 0x00) ? 18 : 20;
    response[1] = 0x01;
    memcpy(response + 2, card->idm, 8);
    memcpy(response + 10, card->pmm, 8);

    /* the upper nibble of IDm carries the system index */
    if (system_index > 0)
        response[2] = (uint8_t)((system_index << 4) | (response[2] & 0x0F));

    if (request_code == 0x01) {
        memcpy(response + 18, named, 2);
    } else if (request_code == 0x02) {
        response[18] = 0x00; /* reserved */
        response[19] = 0x01; /* 212 kbps only */
    }
    return true;
}

static bool request_service(const uint8_t *command)
{
    if (command[0] < 11)
        return false;

    int n = command[10];
    if (!(1 <= n && n <= 32) || command[0] < 11 + 2 * n)
        return false;

    response[0] = (uint8_t)(11 + 2 * n);
    response[10] = (uint8_t)n;
    /* always key version 0 */
    memset(response + 11, 0x00, 2 * n);
    return true;
}

/* Returns the size of the block list, 0 on error. */
static int parse_block_list(int n, const uint8_t *block_list, int avail, uint8_t *block_nums)
{
    int j = 0;
    for (int i = 0; i < n; i++) {
        if (j + 2 > avail)
            return 0;
        if (block_list[j] == 0x80) {
            block_nums[i] = block_list[j + 1]; /* 2-byte element */
            j += 2;
        } else if (block_list[j] == 0x00) {
            if (j + 3 > avail || block_list[j + 2] != 0x00) /* 3-byte element */
                return 0;
            block_nums[i] = block_list[j + 1];
            j += 3;
        } else {
            return 0;
        }
    }
    return j;
}

/* Fill one 16-byte block for Read Without Encryption. Returns false for an invalid block number. With MAC on, MAC (81)
 * and MAC_A (91) read zeros here: read_without_encryption() puts the MAC in when the block is the last one read. */
static bool read_block(int block_num, uint8_t *dst, const felica_session_t *s)
{
    if (block_num < FELICA_USER_BLOCKS) {
        memcpy(dst, card->block[block_num], 16);
        return true;
    }
    if (FELICA_BLK_ERROR <= block_num && block_num < FELICA_BLK_ERROR + FELICA_ERROR_BLOCKS) {
        /* the command as logged: length, code, the card's IDm, bytes 10-16 (felica_card.h), zeros after them */
        uint8_t log[2 * 16] = {0};
        log[0] = card->last_error[0];
        log[1] = card->last_error[1];
        if (log[0]) memcpy(log + 2, card->idm, 8);
        memcpy(log + 10, card->last_error + 2, FELICA_LOG_LEN - 2);
        memcpy(dst, log + 16 * (block_num - FELICA_BLK_ERROR), 16);
        return true;
    }

    switch (block_num) {
    case FELICA_BLK_MAC: /* MAC: not computed (all zeros) */
        memset(dst, 0, 16);
        return true;

    case FELICA_BLK_ID: /* IDd (= IDm) + DFC + arbitrary */
        memcpy(dst, card->idm, 8);
        memcpy(dst + 8, card->id_tail, 8);
        return true;

    case FELICA_BLK_D_ID:
        memcpy(dst, card->idm, 8);
        memcpy(dst + 8, card->pmm, 8);
        return true;

    case FELICA_BLK_SER_C:
        memset(dst, 0, 16);
        memcpy(dst, card->service_code, 2 * FELICA_SERVICE_MAX);
        return true;

    case FELICA_BLK_SYS_C:
        memset(dst, 0, 16);
        memcpy(dst, card->system_code, 2 * FELICA_SYSTEM_MAX);
        return true;

    case FELICA_BLK_CKV: /* the card key version: with MAC on as stored, else zeros */
        memset(dst, 0, 16);
        if (mac_on()) memcpy(dst, card->ckv, 2);
        return true;

    case FELICA_BLK_CK:  /* the card key: never read back */
        memset(dst, 0, 16);
        return true;

    case FELICA_BLK_RC:  /* with MAC on, zeros (write-only, as a Lite-S); off, refused as before */
        memset(dst, 0, 16);
        return mac_on();

    case FELICA_BLK_MC:
        memset(dst, 0x00, 16);
        memset(dst, 0xFF, 3); /* access permission */
        dst[3] = has_ndef_system() ? 0x01 : 0x00;   /* SYS_OP: 01 NDEF on (12FC among the codes); AIC images 00 */
        dst[4] = 0xFF;        /* RF parameter */
        return true;

    case FELICA_BLK_WCNT: /* the write count: with MAC on as stored, else zeros */
        memset(dst, 0, 16);
        if (mac_on()) memcpy(dst, card->wcnt, 3);
        return true;

    case FELICA_BLK_MAC_A:
        memset(dst, 0, 16);
        return true;

    case FELICA_BLK_STATE: /* byte 0 EXT_AUTH: 01 once the reader authenticated this session (MAC on) */
        memset(dst, 0, 16);
        if (mac_on() && s && (s->state & FELICA_SESS_AUTH)) dst[0] = 0x01;
        return true;
    }
    return false;
}

/* MAC on and the read names MAC (81) or MAC_A (91): the Lite-S rules (Flipper Zero's listener and nfcpy agree): at most
 * FELICA_MAC_BLOCKS_MAX blocks (block count error); MAC_A without RC written this session, element i: SF1 1 << i, SF2 B2;
 * both in one read: SF1 1 << (MAC_A's i), SF2 B0. True when it set such a status. */
static bool mac_read_refused(const uint8_t *nums, int n, felica_session_t *s)
{
    int at81 = -1, at91 = -1;
    for (int i = n - 1; i >= 0; i--) {
        if (nums[i] == FELICA_BLK_MAC) at81 = i;
        if (nums[i] == FELICA_BLK_MAC_A) at91 = i;
    }
    if (at81 < 0 && at91 < 0) return false;
    if (n > FELICA_MAC_BLOCKS_MAX) {
        set_status(SF1_ERROR, SF2_BLOCK_COUNT);
    } else if (at91 >= 0 && !(s && (s->state & FELICA_SESS_RC))) {
        set_status((uint8_t)(1u << at91), SF2_RC_MAC_WCNT);
    } else if (at81 >= 0 && at91 >= 0) {
        set_status((uint8_t)(1u << at91), SF2_MAC_MIXED);
    } else {
        return false;
    }
    return true;
}

/* A read MAC_A's first input: each block number read, 00, FF after the last (felica_mac.h). */
static void mac_a_head(const uint8_t *nums, int n, uint8_t head[8])
{
    memset(head, 0xFF, 8);
    for (int i = 0; i < n; i++) {
        head[2 * i] = nums[i];
        head[2 * i + 1] = 0x00;
    }
}

/* The MAC of a read whose last block (of n, n > 1) is MAC (81) or MAC_A (91), into that block's bytes 0-7 at the end of
 * the response: over the blocks before it, a MAC_A over the block numbers first. Needs RC written this session; without
 * it MAC reads zeros (a MAC_A read is refused before, mac_read_refused()). The donor's precompute-ahead cache is not
 * ported (CH592 flash work-around; the RP2040 core runs from SRAM, felica_mac.h). */
static void put_mac(const uint8_t *nums, int n, felica_session_t *s)
{
    const int last = n - 1;
    const uint8_t b = nums[last];
    if (last == 0 || (b != FELICA_BLK_MAC && b != FELICA_BLK_MAC_A) || !s || !(s->state & FELICA_SESS_RC))
        return;
    uint8_t head[8];
    mac_a_head(nums, n, head);
    const uint8_t *h = b == FELICA_BLK_MAC_A ? head : NULL;
    const int inputs = 2 * last + (h != NULL);
    uint32_t v[2] = { s->iv[0], s->iv[1] };
    (void)felica_mac_feed(s, v, h, response + 13, 0, inputs, false, NULL);
    felica_mac_out(v, response + 13 + 16 * last);
}

static bool read_without_encryption(const uint8_t *command, felica_session_t *s)
{
    const int len = command[0];
    if (len < 16)
        return false;

    int m = command[10]; /* number of services */
    if (m != 1) {
        set_status(SF1_ERROR, SF2_SERVICE_COUNT);
        return true;
    }

    uint16_t target_service_code = (uint16_t)(command[11] | (command[12] << 8));
    int n = command[13]; /* number of blocks */

    /* Find the service code. Like the fork, an empty (0x0000) slot also matches service 0x0000. */
    bool service_found = (target_service_code == 0xFFFF);
    for (int i = 0; i < FELICA_SERVICE_MAX && !service_found; i++) {
        uint16_t sc = (uint16_t)(card->service_code[2 * i] | (card->service_code[2 * i + 1] << 8));
        if (target_service_code == sc)
            service_found = true;
    }
    if (!service_found) {
        set_status(SF1_ERROR, SF2_NO_NODE);
        return true;
    }

    if (!(1 <= n && n <= FELICA_MAX_BLOCKS_PER_CMD)) {
        set_status(SF1_ERROR, SF2_BLOCK_COUNT);
        return true;
    }

    uint8_t block_nums[FELICA_MAX_BLOCKS_PER_CMD];
    if (parse_block_list(n, command + 14, len - 14, block_nums) == 0) {
        set_status(SF1_ERROR, SF2_NO_NODE);
        return true;
    }

    const bool mac = mac_on();
    if (mac && mac_read_refused(block_nums, n, s))
        return true;
    for (int i = 0; i < n; i++) {
        if (!read_block(block_nums[i], response + 13 + 16 * i, s)) {
            set_status(SF1_ERROR, SF2_BLOCK_NUMBER);
            return true;
        }
    }
    if (mac)
        put_mac(block_nums, n, s);

    response[0] = (uint8_t)(13 + 16 * n);
    response[10] = SF1_OK;
    response[11] = SF2_OK;
    response[12] = (uint8_t)n;
    return true;
}

/* Write one block. Returns false for an invalid/read-only block number. */
static bool write_block(int block_num, const uint8_t *src, bool single, felica_session_t *s)
{
    if (block_num < FELICA_USER_BLOCKS) {
        if (memcmp(card->block[block_num], src, 16) != 0) {
            memcpy(card->block[block_num], src, 16);
            wrote(FELICA_EV_DATA_CHANGED);
        }
        return true;
    }

    switch (block_num) {
    /* Mutual authentication: the reader writes RC, reads ID with MAC (81) or MAC_A (91), then writes STATE with MAC_A
     * (write_without_encryption()). With MAC off (as before 2026-11-20) these writes are accepted and ignored, and
     * readers that check a MAC reject the card. With MAC on, RC makes this session's key (the time it takes:
     * felica_mac.c), a new RC ending an authentication; STATE and MAC_A written without a MAC_A are ignored. */
    case FELICA_BLK_RC:
        if (mac_on() && s)
            felica_mac_session(s, src, card->ck);
        else
        return true;
    case FELICA_BLK_STATE:
    case FELICA_BLK_MAC_A:
        return true;
    }

    /* System blocks: single-block writes only (provisioning interface of the SiliCa tools). */
    if (!single)
        return false;

    switch (block_num) {
    case FELICA_BLK_ID: /* bytes 0..7 are IDd (= IDm, not writable); keep DFC + arbitrary */
        memcpy(card->id_tail, src + 8, 8);
        wrote(FELICA_EV_DATA_CHANGED);
        return true;

    case FELICA_BLK_D_ID:
        memcpy(card->idm, src, 8);
        memcpy(card->pmm, src + 8, 8);
        wrote(FELICA_EV_DATA_CHANGED | FELICA_EV_IDENTITY_CHANGED);
        return true;

    case FELICA_BLK_SER_C:
        memcpy(card->service_code, src, 2 * FELICA_SERVICE_MAX);
        wrote(FELICA_EV_DATA_CHANGED);
        return true;

    case FELICA_BLK_SYS_C:
        memcpy(card->system_code, src, 2 * FELICA_SYSTEM_MAX);
        wrote(FELICA_EV_DATA_CHANGED | FELICA_EV_IDENTITY_CHANGED);
        return true;

    case FELICA_BLK_CKV:   /* MAC on: the card key version (bytes 0-1), the card key; off: refused as before */
    case FELICA_BLK_CK:
        if (!mac_on()) return false;
        if (block_num == FELICA_BLK_CK) memcpy(card->ck, src, 16);
        else                            memcpy(card->ckv, src, 2);
        felica_keys_seal(card);
        wrote(FELICA_EV_DATA_CHANGED);
        return true;
    }
    return false;
}

/* MAC on, a write of block n then MAC_A (91): block 91 carries the MAC in bytes 0-7 (and the reader's WCNT in 8-10),
 * computed over the card's WCNT, n and the 16 bytes for n with the session key's halves swapped (felica_mac.h). No RC this
 * session, a MAC that does not check or WCNT at its end: SF1 02, SF2 B2, nothing written (Flipper Zero's listener). Else
 * block n is written as a single-block write would be, and a STATE write sets or clears EXT_AUTH (byte 0 01: the reader
 * proved it holds the card key). False: SF set. */
static bool mac_a_write_ok(const uint8_t *nums, const uint8_t *data, felica_session_t *s)
{
    if (!s || !(s->state & FELICA_SESS_RC)) {
        set_status(0x02, SF2_RC_MAC_WCNT);
        return false;
    }
    uint8_t head[8] = { card->wcnt[0], card->wcnt[1], card->wcnt[2], 0x00, nums[0], 0x00, FELICA_BLK_MAC_A, 0x00 }, mac[8];
    felica_mac(s, head, data, 2, true, mac);
    uint8_t diff = 0;                        /* every byte compared, whatever the first that differs (no early exit) */
    for (int i = 0; i < 8; i++) diff |= (uint8_t)(mac[i] ^ data[16 + i]);
    if (diff || (card->wcnt[0] & card->wcnt[1] & card->wcnt[2]) == 0xFF) {
        set_status(0x02, SF2_RC_MAC_WCNT);
        return false;
    }
    if (!write_block(nums[0], data, true, s)) {
        set_status(SF1_ERROR, SF2_BLOCK_NUMBER);
        return false;
    }
    if (nums[0] == FELICA_BLK_STATE) {
        s->state = (uint8_t)((s->state & ~FELICA_SESS_AUTH) | (data[0] == 0x01 ? FELICA_SESS_AUTH : 0));           /* write_block() called it ignored: with its MAC_A it is not */
    }
    return true;
}

static bool write_without_encryption(const uint8_t *command, felica_session_t *s)
{
    const int len = command[0];
    if (len < 32)
        return false;

    int m = command[10]; /* number of services */
    int n = command[13]; /* number of blocks */

    if (m != 1) {
        set_status(SF1_ERROR, SF2_SERVICE_COUNT);
        return true;
    }
    if (!(1 <= n && n <= FELICA_MAX_BLOCKS_PER_CMD)) {
        set_status(SF1_ERROR, SF2_BLOCK_COUNT);
        return true;
    }

    uint8_t block_nums[FELICA_MAX_BLOCKS_PER_CMD];
    int list_len = parse_block_list(n, command + 14, len - 14, block_nums);
    if (list_len == 0) {
        set_status(SF1_ERROR, SF2_NO_NODE);
        return true;
    }
    if (len != 14 + list_len + 16 * n)
        return false;

    const uint8_t *data = command + 14 + list_len;
    const bool mac = mac_on();
    if (mac && n == 2 && block_nums[1] == FELICA_BLK_MAC_A) {
        if (!mac_a_write_ok(block_nums, data, s))
            return true;
    } else {
        for (int i = 0; i < n; i++) {
            if (!write_block(block_nums[i], data + 16 * i, n == 1, s)) {
                set_status(SF1_ERROR, SF2_BLOCK_NUMBER);
                return true;
            }
        }
    }
    if (mac)
        count_write();   /* every write that went through, an RC write included (Flipper Zero's listener) */

    set_status(SF1_OK, SF2_OK);
    return true;
}

static void search_service_code(int index)
{
    response[0] = 12;
    if (index < 0 || index >= FELICA_SERVICE_MAX ||
        (card->service_code[2 * index] == 0x00 && card->service_code[2 * index + 1] == 0x00)) {
        response[10] = 0xFF;
        response[11] = 0xFF;
        return;
    }
    response[10] = card->service_code[2 * index];
    response[11] = card->service_code[2 * index + 1];
}

static bool request_system_code(void)
{
    int n = 0;
    for (int i = 0; i < FELICA_SYSTEM_MAX; i++) {
        uint8_t sc1 = card->system_code[2 * i];
        uint8_t sc2 = card->system_code[2 * i + 1];
        if (sc1 == 0x00 && sc2 == 0x00)
            break;
        response[11 + 2 * i] = sc1;
        response[12 + 2 * i] = sc2;
        n++;
    }
    response[0] = (uint8_t)(11 + 2 * n);
    response[10] = (uint8_t)n;
    return n != 0;
}

/* The log (felica_card.h): the length byte (at most FELICA_LOG_CMD, the bytes it gives back), the command code and
 * bytes 10-16; the key fields and the flags after it are never touched here. */
static void save_error(const uint8_t *command)
{
    int len = command[0];
    memset(card->last_error, 0, sizeof(card->last_error));
    card->last_error[0] = (uint8_t)(len > FELICA_LOG_CMD ? FELICA_LOG_CMD : len);
    card->last_error[1] = command[1];
    for (int i = 10; i < len && i < FELICA_LOG_CMD; i++)
        card->last_error[2 + i - 10] = command[i];
    events |= FELICA_EV_DATA_CHANGED;
}

uint8_t RF_APP_RAMFUNC(felica_process)(const uint8_t *command, uint8_t *resp, felica_session_t *s)
{
    response = resp;
    if (command == NULL || card == NULL || command[0] < 2) {
        return 0;
    }

    const int len = command[0];
    const uint8_t command_code = command[1];

    if (command_code == 0x00) { /* Polling */
        return polling(command) ? response[0] : 0;
    }

    /* Echo (non-standard, SiliCa test aid). The donor's front end capped the frame; here LEN comes straight from the
     * air (up to FELICA_PKT_MAX = 255) and resp holds only FELICA_RESP_MAX (205): a longer echo is not answered
     * (review fix, §15.5). */
    if (command_code == 0xF0 && len >= 3 && command[2] == 0x00) {
        if (len > FELICA_RESP_MAX)
            return 0;
        memcpy(response, command, len);
        return response[0];
    }

    if (len < 10) {
        return 0;
    }

    /* IDm must match; the upper nibble of byte 0 is the system index */
    if ((command[2] & 0x0F) != (card->idm[0] & 0x0F) || memcmp(command + 3, card->idm + 1, 7) != 0) {
        return 0;
    }

    if (command_code & 0x01) {
        return 0;
    }

    response[1] = (uint8_t)(command_code + 1);
    memcpy(response + 2, command + 2, 8);

    switch (command_code) {
    case 0x02: /* Request Service */
        if (!request_service(command))
            goto silent;
        break;

    case 0x04: /* Request Response */
        if (len != 10)
            goto silent;
        response[0] = 11;
        response[10] = 0x00; /* mode 0 */
        break;

    case 0x06: /* Read Without Encryption */
        if (!read_without_encryption(command, s))
            goto silent;
        if (response[10] != SF1_OK)
            save_error(command);
        break;

    case 0x08: /* Write Without Encryption */
        if (!write_without_encryption(command, s))
            goto silent;
        break;

    case 0x0A: /* Search Service Code */
        if (len != 12)
            goto silent;
        search_service_code(command[10] | (command[11] << 8));
        break;

    case 0x0C: /* Request System Code */
        if (len != 10)
            goto silent;
        if (!request_system_code())
            goto silent;
        break;

    case 0x10: /* Authentication1: unsupported */
    default:
        goto silent;
    }
    return response[0];
silent:
    return 0;
}

uint8_t RF_APP_RAMFUNC(felica_poll_tsn)(const uint8_t *cmd)
{
    if (!cmd || cmd[0] < 6 || cmd[1] != 0x00)
        return 0;
    return cmd[5] > 15 ? 15 : cmd[5];   /* the contract's TSN is 0..15 (1..16 slots) */
}
