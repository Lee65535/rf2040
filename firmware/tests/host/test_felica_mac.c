// SPDX-License-Identifier: MIT
/* FeliCa Lite-S MAC / MAC_A: felica_mac.c against known answers from an independent implementation
 * (tools/gen_felica_des.py --vectors: a pure-Python FIPS 46-3 DES with nfcpy's FelicaLite(S) conventions; made-up
 * keys). Ported from FeLeeCa tests/test_felica_mac.c (project owner's code, D11); the whole mutual authentication
 * through felica_process() is in test_felica_card.c. */
#include "felica_mac.h"
#include "felica_mac_vectors.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static int fails, checks;
#define CHECK(c)                                                                  \
    do {                                                                          \
        checks++;                                                                 \
        if (!(c)) {                                                               \
            fails++;                                                              \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                   \
        }                                                                         \
    } while (0)

static void test_des(void)
{
    for (size_t i = 0; i < sizeof(kat_des) / sizeof(kat_des[0]); i++) {
        felica_des_ks_t ks;
        uint8_t b[8];
        felica_des_key(&ks, kat_des[i].key);
        memcpy(b, kat_des[i].pt, 8);
        felica_des_block(&ks, b, false);
        CHECK(!memcmp(b, kat_des[i].ct, 8));
        felica_des_block(&ks, b, true);
        CHECK(!memcmp(b, kat_des[i].pt, 8));
    }
}

/* The read MAC_A's first block: each block number, 00, FF after the last. */
static void first_read(const uint8_t *nums, int n, uint8_t out[8])
{
    memset(out, 0xFF, 8);
    for (int i = 0; i < n; i++) {
        out[2 * i] = nums[i];
        out[2 * i + 1] = 0;
    }
}

static void test_vectors(void)
{
    for (size_t i = 0; i < sizeof(vec_mac) / sizeof(vec_mac[0]); i++) {
        felica_session_t s;
        memset(&s, 0xA5, sizeof(s));
        felica_mac_session(&s, vec_mac[i].rc, vec_mac[i].ck);
        CHECK(s.state == FELICA_SESS_RC);
        uint8_t mac[8], head[8], data[48];

        felica_mac(&s, NULL, vec_id_block, 2, false, mac);                  /* nfcpy authenticate: read 82, 81 */
        CHECK(!memcmp(mac, vec_mac[i].mac_id, 8));

        first_read((const uint8_t[]){ 0x82, 0x91 }, 2, head);              /* Proxmark3 liteauth: read 82, 91 */
        felica_mac(&s, head, vec_id_block, 2, false, mac);
        CHECK(!memcmp(mac, vec_mac[i].maca_id, 8));

        first_read((const uint8_t[]){ 0x82, 0x86, 0x90, 0x91 }, 4, head);  /* ID, CKV, WCNT with MAC_A */
        memcpy(data, vec_id_block, 16);
        memcpy(data + 16, vec_ckv_block, 16);
        memcpy(data + 32, vec_wcnt_block, 16);
        felica_mac(&s, head, data, 6, false, mac);
        CHECK(!memcmp(mac, vec_mac[i].maca_aic, 8));

        uint8_t wh[8] = { vec_wcnt_block[0], vec_wcnt_block[1], vec_wcnt_block[2], 0, 0x92, 0, 0x91, 0 };
        felica_mac(&s, wh, vec_state, 2, true, mac);                         /* nfcpy write_with_mac(STATE) */
        CHECK(!memcmp(mac, vec_mac[i].maca_w_state, 8));

        uint8_t wu[8] = { 0, 0, 0, 0, 0x05, 0, 0x91, 0 };
        felica_mac(&s, wu, vec_user, 2, true, mac);
        CHECK(!memcmp(mac, vec_mac[i].maca_w_user, 8));

        memcpy(data, vec_user, 16);                                          /* read 00, 01, 02, 81 */
        memcpy(data + 16, vec_id_block, 16);
        memcpy(data + 32, vec_state, 16);
        felica_mac(&s, NULL, data, 6, false, mac);
        CHECK(!memcmp(mac, vec_mac[i].mac_user3, 8));

        felica_mac(&s, NULL, vec_id_block, 2, true, mac);                    /* the swapped key: another MAC */
        CHECK(memcmp(mac, vec_mac[i].mac_id, 8) != 0);
    }
}

/* felica_mac_feed() / felica_mac_out(): a MAC in two parts split anywhere, and stopped by go_on, is the MAC in one. */
static int left;
static bool go(void)
{
    return left-- > 0;
}

static void test_parts(void)
{
    felica_session_t s;
    memset(&s, 0, sizeof(s));
    felica_mac_session(&s, vec_mac[0].rc, vec_mac[0].ck);
    CHECK(s.state == FELICA_SESS_RC);
    uint8_t head[8] = { 0x82, 0, 0x86, 0, 0x90, 0, 0x91, 0 }, data[48], mac[8];
    memcpy(data, vec_id_block, 16);
    memcpy(data + 16, vec_ckv_block, 16);
    memcpy(data + 32, vec_wcnt_block, 16);
    for (int k = 0; k <= 7; k++) {
        uint32_t v[2] = { s.iv[0], s.iv[1] };
        left = k;
        int got = felica_mac_feed(&s, v, head, data, 0, 7, false, go);
        CHECK(got == k);
        CHECK(felica_mac_feed(&s, v, head, data, got, 7, false, NULL) == 7);
        felica_mac_out(v, mac);
        CHECK(!memcmp(mac, vec_mac[0].maca_aic, 8));
    }
    /* the session is a pure function of RC and CK: a second one gives the same MAC, a new RC another */
    felica_session_t t;
    memset(&t, 0xA5, sizeof(t));
    felica_mac_session(&t, vec_mac[0].rc, vec_mac[0].ck);
    felica_mac(&t, NULL, vec_id_block, 2, false, mac);
    CHECK(!memcmp(mac, vec_mac[0].mac_id, 8));
    felica_mac_session(&t, vec_mac[1].rc, vec_mac[0].ck);
    felica_mac(&t, NULL, vec_id_block, 2, false, mac);
    CHECK(memcmp(mac, vec_mac[0].mac_id, 8) != 0);
}

int main(void)
{
    test_des();
    test_vectors();
    test_parts();
    printf("test_felica_mac: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
