// SPDX-License-Identifier: MIT
/* Test double of src/host/reader_cmd.c: see fake_reader_cmd.h. */
#include "reader_cmd.h"
#include "fake_reader_cmd.h"
#include "rf_mailbox.h"

#include <stdio.h>
#include <string.h>

frd_stats_t frd;
void frd_reset(void) { memset(&frd, 0, sizeof frd); }

static int reply(char *r, uint32_t max, const char *s)
{
    (void)snprintf(r, max, "%s", s);
    return READER_PARSE_REPLY;
}

/* next word of w (single spaces) into b; returns the rest or NULL at the end */
static const char *word(const char *w, char *b, unsigned max)
{
    unsigned n = 0;
    if (*w == '\0') return (const char *)0;
    while (*w && *w != ' ') {
        if (n + 1u < max) b[n++] = *w;
        w++;
    }
    b[n] = '\0';
    if (*w == ' ') w++;
    return w;
}

static int hexv(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int atoi_like(const char *s)   /* decimal, -1 if empty / not a number / > 999 */
{
    int v = 0;
    if (*s == '\0') return -1;
    for (; *s; s++) {
        if (*s < '0' || *s > '9' || v > 99) return -1;
        v = v * 10 + (*s - '0');
    }
    return v;
}

int reader_cmd_parse(const char *words, reader_job_t *job, char *r, uint32_t max)
{
    frd.parses++;
    memset(job, 0, sizeof *job);
    char w0[16], w1[16], w2[16], w3[16];
    const char *p = word(words, w0, sizeof w0);
    if (p == (const char *)0) return reply(r, max, "err parse\r\n");
    if (!strcmp(w0, "stop")) return *p ? reply(r, max, "err parse\r\n") : reply(r, max, "ok\r\n");
    if (!strcmp(w0, "open") || !strcmp(w0, "close")) {
        job->cmd = (uint8_t)(w0[0] == 'o' ? RDC_OPEN : RDC_CLOSE);
        if (*p) {
            p = word(p, w1, sizeof w1);
            if (strcmp(w1, "force") || *p) return reply(r, max, "err parse\r\n");
            job->force = 1u;
        }
        return READER_PARSE_JOB;
    }
    if (!strcmp(w0, "poll") || !strcmp(w0, "vinv")) {
        if (*p) return reply(r, max, "err parse\r\n");
        job->cmd = (uint8_t)(w0[0] == 'p' ? RDC_POLL : RDC_VINV);
        return READER_PARSE_JOB;
    }
    if (!strcmp(w0, "udump")) {
        job->cmd = (uint8_t)RDC_UDUMP;
        job->a0 = 3u;
        if (*p) {
            p = word(p, w1, sizeof w1);
            const int n = atoi_like(w1);
            if (n < 1 || n > 50 || *p) return reply(r, max, "err parse\r\n");
            job->a0 = (uint16_t)n;
        }
        return READER_PARSE_JOB;
    }
    if (!strcmp(w0, "mblk")) {
        p = word(p, w1, sizeof w1);
        p = p ? word(p, w2, sizeof w2) : p;
        p = p ? word(p, w3, sizeof w3) : p;
        if (p == (const char *)0 || *p || strlen(w3) != 12u || (strcmp(w2, "a") && strcmp(w2, "b")))
            return reply(r, max, "err parse\r\n");
        job->cmd = (uint8_t)RDC_MBLK;
        job->a0 = (uint16_t)atoi_like(w1);
        job->a1 = w2[0] == 'b';
        for (unsigned i = 0; i < 6u; i++) {
            const int h = hexv(w3[2u * i]), l = hexv(w3[2u * i + 1u]);
            if (h < 0 || l < 0) { memset(job, 0, sizeof *job); return reply(r, max, "err parse\r\n"); }
            job->key[i] = (uint8_t)(h * 16 + l);
        }
        return READER_PARSE_JOB;
    }
    return reply(r, max, "err unsupported\r\n");
}

void reader_cmd_init(reader_sess_t *s) { memset(s, 0, sizeof *s); }

void reader_cmd_lost(reader_sess_t *s)
{
    frd.lost++;
    s->open = false;
    s->radio_on = false;
    s->active_a = false;
    s->proto = 0u;
}

void reader_cmd_close(reader_sess_t *s, const pn532_be_t *be, void *ctx)
{
    frd.closes++;
    if (s->radio_on) {
        frd.field_off++;
        (void)be->field(ctx, (rf_rd_proto_t)s->proto, false);
    }
    reader_cmd_init(s);
}

static void put(reader_job_t *j, const char *t)
{
    const size_t n = strlen(t);
    if (j->out_len + n <= READER_OUT_MAX) {
        memcpy(&j->out[j->out_len], t, n);
        j->out_len = (uint16_t)(j->out_len + n);
    }
}

int32_t reader_cmd_step(reader_sess_t *s, reader_job_t *j, const pn532_be_t *be, void *ctx)
{
    frd.steps++;
    frd.last_cmd = j->cmd;
    frd.job = j;
    j->out_len = 0u;
    j->done = 0u;
    if (be->abort(ctx)) {
        frd.aborted++;
        return (int32_t)RF_RC_ABORTED;
    }
    char t[96];
    switch (j->cmd) {
    case RDC_OPEN:
        frd.last_owner_ok = j->owner_ok;
        s->open = true;
        put(j, "ok mode=reader\r\n");
        j->done = 1u;
        break;
    case RDC_CLOSE:
        if (s->radio_on) {
            frd.field_off++;
            (void)be->field(ctx, (rf_rd_proto_t)s->proto, false);
        }
        reader_cmd_init(s);
        put(j, j->a0 ? "ok mode=emulate\r\n" : "ok mode=idle\r\n");   /* a0: op_reader's "a tag session runs" */
        j->done = 1u;
        break;
    default:
        if (!s->open) {
            put(j, "err reader-closed\r\n");
            j->done = 1u;
            break;
        }
        if (!s->radio_on) {
            frd.field_on++;
            if (be->field(ctx, RF_RD_14A, true) != RF_OK) {
                put(j, "err rf\r\n");
                j->done = 1u;
                break;
            }
            s->radio_on = true;
            s->proto = (uint8_t)RF_RD_14A;
        }
        be->beat(ctx);
        if (j->cmd == RDC_POLL) {
            put(j, "ok cards=0\r\n");
            j->done = 1u;
        } else if (j->cmd == RDC_VINV) {
            frd.aborted++;
            j->sess_open = s->open;
            return (int32_t)RF_RC_ABORTED;
        } else if (j->cmd == RDC_MBLK) {
            memcpy(frd.key_seen, j->key, 6);
            (void)snprintf(t, sizeof t, "blk %02u %02X%02X%02X%02X%02X%02X\r\nok\r\n", (unsigned)j->a0, j->key[0],
                           j->key[1], j->key[2], j->key[3], j->key[4], j->key[5]);
            put(j, t);
            j->done = 1u;
        } else if (j->cmd == RDC_UDUMP) {
            if (j->a0 == 0u || j->a0 > 50u) {   /* core0 checks the lent struct again */
                put(j, "err parse\r\n");
                j->done = 1u;
                break;
            }
            for (unsigned k = 0; k < FRD_LINES; k++) {
                /* 64 characters: "SS LL " + 56 characters + CRLF */
                (void)snprintf(t, sizeof t, "%02u %02u ", (unsigned)j->step, k);
                for (unsigned c = 6u; c < 62u; c++) t[c] = (char)('A' + (j->step + k + c) % 26u);
                t[62] = '\r';
                t[63] = '\n';
                t[64] = '\0';
                put(j, t);
            }
            j->step++;
            j->lines = (uint16_t)(j->lines + FRD_LINES);
            if (j->step >= j->a0) {
                (void)snprintf(t, sizeof t, "ok steps=%u\r\n", (unsigned)j->step);
                put(j, t);
                j->done = 1u;
            }
        } else {
            put(j, "err unsupported\r\n");
            j->done = 1u;
        }
        break;
    }
    j->sess_open = s->open;
    return (int32_t)RF_RC_OK;
}

uint16_t reader_crc16(uint16_t crc, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(b[i] << 8);
        for (int k = 0; k < 8; k++) crc = (uint16_t)((crc & 0x8000u) != 0u ? (uint16_t)(crc << 1) ^ 0x1021u : (uint16_t)(crc << 1));
    }
    return crc;
}
