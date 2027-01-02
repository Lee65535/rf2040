// SPDX-License-Identifier: MIT
/* FeLeeCa-style `reader` console commands: poll and read a card in the field over the USB CDC console
 * (docs/reader-console.md is the contract; FeLeeCa docs/console-protocol.md §5.5 / §7 / §9 the model).
 *
 * Split (one pure module, two cores):
 *  - core1 (usb_cdc.c, console thread): reader_cmd_parse() turns one console line's `reader ...` words into
 *    a job, or a local reply (parse errors, unsupported sub-commands, `reader stop`). The job is lent to
 *    core0 with RF_OP_READER (rf_mailbox.h); every response carries one step's text; core1 prints it and,
 *    while !done, posts the same job again for the next step (paced replies: udump, fsys, vblk, vdump).
 *  - core0 (rf_dispatch.c): reader_cmd_step() runs ONE step of the job over the PN532 backend (pn532_be_t,
 *    rf_pn532_be.c: the same radio layer the Aime reader uses), writes that step's console text into
 *    job->out and sets job->done when the status line (`ok ...` / `err ...`) has been written.
 *    reader_cmd_lost() is called by the dispatcher when another request takes the RF front end;
 *    reader_cmd_close() when the console closes the session (`reader close`, DTR edge, binary lock).
 *
 * Pure C: no SDK headers (host gcc: tests/host/test_reader_cmd.c with a fake pn532_be_t and fake cards;
 * firmware: core0 flash for the step functions, core1 flash for parse). Text uses CRLF line ends and upper-
 * case hex, as the rest of the rf2040 console. */
#ifndef READER_CMD_H
#define READER_CMD_H

#include <stdbool.h>
#include <stdint.h>

#include "pn532_cmd.h"   /* pn532_be_t, rf_status_t, rf_rd_proto_t, rf_xfer_job_t */

/* One step's text (CRLF lines). The largest single step is `reader vinv` with 16 tags (16 x 33 + status).
 * usb_cdc.c reserves this much TX-ring room before it posts a step (as /sniff's CDC_SNIFF_OUT). */
#define READER_OUT_MAX 600u

typedef enum {
    RDC_NONE = 0,
    RDC_OPEN,      /* reader open [force]            */
    RDC_CLOSE,     /* reader close [force]           */
    RDC_POLL,      /* reader poll [a|f|b] (v aliases vinv) */
    RDC_FPOLL,     /* reader fpoll <SC>              */
    RDC_FBLK,      /* reader fblk <0-13>|0x<hex>     */
    RDC_FREAD,     /* reader fread <svc> <first> [<n> [<SC>]] */
    RDC_FSYS,      /* reader fsys                    (paced: one system per step) */
    RDC_UPAGE,     /* reader upage <0-255>           */
    RDC_UDUMP,     /* reader udump [auto|<pages 1-256>] (paced: one READ per step) */
    RDC_MBLK,      /* reader mblk <0-255> <a|b> <12 hex key> */
    RDC_VINV,      /* reader vinv                    */
    RDC_VINFO,     /* reader vinfo [<16 hex uid>]    */
    RDC_VBLK,      /* reader vblk [<16 hex uid>] <n>[,<n>..]  (paced: one block per step) */
    RDC_VDUMP,     /* reader vdump [<16 hex uid>]    (paced: one read per step) */
    RDC_DAC,       /* reader dac [<n>|auto]         (DAC carriers) */
    RDC_UINFO,     /* reader uinfo                   (Type 2 GET_VERSION) */
    RDC_BIAS,      /* reader bias [auto|low|high]   (1.0.0) */
    RDC_TX,        /* reader tx [full|high|mid|low] (C2) */
    RDC_FSCAN,     /* reader fscan [TX] [trials [pct|dac lo [hi step]]] (C2) */
    RDC_ASK,       /* reader ask TX [auto|A B] (C2) */
    RDC_NOISE,     /* reader noise on|off (1.0.0) */
    RDC_RX,        /* reader rx a|f|b|v (1.0.0) */
    RDC_N
} reader_cmd_id_t;

#define READER_VBLK_MAX 8u      /* blocks one `reader vblk` names */
#define READER_FREAD_MAX 6u     /* blocks one `reader fread` reads */
#define READER_FSYS_MAX 16u     /* system codes `reader fsys` lists at most */

typedef struct {
    uint8_t tx, hits;
    uint16_t peak, value, duty;
} reader_fscan_result_t;

typedef struct {
    uint16_t trials, lo, hi, stride;
    uint8_t pct, target;        /* 0 all drives, otherwise rf_tx_level_t + 1 */
    uint8_t peak_only;
    uint16_t run_start, run_count, best_lo, best_hi, best_count;
    uint16_t peak, hits;        /* core0 state for current TX and current row */
    reader_fscan_result_t best;
} reader_fscan_t;

/* The lent job. core1 owns it except between a post and its response (rf_mb_lend_t rules, rf_mailbox.h).
 * core1 zeroes it before parsing a new line and again after the final step (the console history stores the original line separately). */
typedef struct {
    /* ---- in: written by reader_cmd_parse (core1), read-only for core0 ---- */
    uint8_t  cmd;               /* reader_cmd_id_t */
    uint8_t  watch;             /* core1 repeats poll or vinv until stopped */
    uint8_t  force;             /* open / close: `force` given */
    uint8_t  has_uid;           /* vinfo / vblk / vdump: a UID was given */
    uint8_t  nblk;              /* vblk: entries in blk[]; fread: n (1..READER_FREAD_MAX) */
    uint16_t a0, a1;            /* poll protocol (RF_RD_NONE for auto); fpoll SC; fblk block + (svc in a1);
                                   fread svc (a0) first (a1);
                                   upage page; udump pages (16 default, a1=1 for auto); mblk block (a0) key type 0 A / 1 B (a1);
                                   dac duty (a0, 1..65535) or auto (a1 = 1), bias mode (a0).
                                   dac and bias queries have a1 = 2 */
    uint8_t ask_a, ask_b;       /* ASK compare counts in net order */
    uint16_t sc;                /* fread: the SC to poll (has_sc) */
    uint8_t  has_sc;
    uint8_t  owner_ok;          /* open: core1 granted access. Close: core0 confirmed ownership before closing */
    uint8_t  uid[8];            /* vinfo / vblk / vdump: UID as printed, MSB (E0) first */
    uint8_t  key[6];            /* mblk key (wiped by core1 after the command) */
    uint8_t  blk[READER_VBLK_MAX];
    /* ---- state: core0's between steps of one command (core1 zeroes it at parse, never reads it) ---- */
    reader_fscan_t scan;
    uint16_t step;              /* 0 on the first post */
    uint16_t lines;             /* data lines sent (blocks / pages / systems) */
    uint32_t len;               /* payload bytes covered by crc */
    uint16_t crc;               /* CRC-16/CCITT-FALSE running value (FeLeeCa §7) */
    uint16_t count;             /* paced total (pages, blocks, systems) */
    uint8_t  bsize;             /* 15693 block size */
    uint8_t  flags;             /* command-private bits */
    uint8_t  idm[8];            /* fsys: the card's first IDm */
    uint8_t  tag[8];            /* 15693 tag addressed (wire order is LSB first; this is MSB first) */
    uint16_t sys[READER_FSYS_MAX];
    /* ---- out: core0 writes every step ---- */
    uint8_t  done;              /* 1: the status line is in out (last step) */
    uint8_t  sess_open;         /* the console reader session is open after this step */
    uint16_t out_len;
    char     out[READER_OUT_MAX];
} reader_job_t;

/* ---- core1: parse ----
 * words: the text after "reader" (leading spaces skipped, single spaces between words; the console line
 * buffer, NUL-terminated). Returns:
 *   READER_PARSE_JOB    job filled (job zeroed first): post it;
 *   READER_PARSE_REPLY  a complete local reply was written to reply (CRLF line(s), NUL-terminated,
 *                       <= reply_max - 1 chars): `err parse`, `err unsupported`, `ok` for `reader stop`. */
#define READER_PARSE_JOB   0
#define READER_PARSE_REPLY 1
int reader_cmd_parse(const char *words, reader_job_t *job, char *reply, uint32_t reply_max);

/* ---- core0: session + steps ---- */
typedef struct {
    bool     open;              /* `reader open` succeeded and nothing took the RF front end since */
    bool     radio_on;          /* this session switched the field on (proto) */
    bool     active_a;          /* a Type A card is (or may be) active: the next 14A use cycles the field */
    uint8_t  proto;             /* rf_rd_proto_t the field is on with, RF_RD_NONE = off */
    uint8_t  uid_len;           /* the 14A card selected last (0 none): upage / udump / mblk */
    uint8_t  uid[10];
    uint8_t  sak, atqa[2];
} reader_sess_t;

void reader_cmd_init(reader_sess_t *s);
/* One step of job (core0, RF_OP_READER). be: rf_pn532_be() in firmware, a fake in tests; ctx: NULL.
 * Returns RF_RC_OK (0) when job->out / done / sess_open are valid, RF_RC_ABORTED (-1) when be->abort()
 * reported the request aborted between exchanges (out_len 0, nothing to print). */
int32_t reader_cmd_step(reader_sess_t *s, reader_job_t *job, const pn532_be_t *be, void *ctx);
/* Another request took the RF front end (the dispatcher's is_rf_op path, a radio Aime command): the
 * session is closed without touching the field (the new owner has it). */
void reader_cmd_lost(reader_sess_t *s);
/* The console closes the session (DTR edge, binary protocol lock: RF_OP_READER with p == NULL): field off
 * if this session switched it on, session closed. */
void reader_cmd_close(reader_sess_t *s, const pn532_be_t *be, void *ctx);

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR): "123456789" -> 0x29B1. */
uint16_t reader_crc16(uint16_t crc, const uint8_t *b, uint32_t n);

#endif /* READER_CMD_H */
