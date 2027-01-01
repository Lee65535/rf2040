// SPDX-License-Identifier: MIT
/* Test double of src/host/reader_cmd.c (docs/reader-console.md §5: the console flow and the dispatcher are
 * tested against it; the real module has its own test, tests/host/test_reader_cmd.c). It implements
 * reader_cmd.h with a scripted command set, so the console / dispatcher plumbing is checked independently of
 * the radio work:
 *   open [force] | close [force]   the session (close switches the field off if a command switched it on)
 *   stop                           local `ok`
 *   poll                           `ok cards=0` (a card command: needs the session, switches the field on)
 *   udump [<steps 1-50>]           paced: <steps> steps (default 3) of FRD_LINES lines of 64 characters each
 *                                  (576 B: near READER_OUT_MAX), the last one + `ok steps=<n>`
 *   mblk <n> <a|b> <12 hex>        `blk <nn> <the key>` then `ok` (the key is lent: the console must wipe it)
 *   vinv                           the step answers RF_RC_ABORTED (out_len 0)
 *   any other word                 local `err unsupported`; extra / malformed words: local `err parse`
 * A card command without an open session answers `err reader-closed` without a field call. Every step checks
 * be->abort() first (RF_RC_ABORTED). The counters below are the test's view. */
#ifndef FAKE_READER_CMD_H
#define FAKE_READER_CMD_H

#include <stdint.h>

#include "reader_cmd.h"

#define FRD_LINES 9u
typedef struct {
    unsigned parses, steps, lost, closes, field_on, field_off, aborted;
    uint8_t last_cmd;
    uint8_t last_owner_ok;
    uint8_t key_seen[6];        /* the key of the last mblk step */
    const reader_job_t *job;    /* the job the last step ran on (the console's, lent: wiped after the command) */
} frd_stats_t;
extern frd_stats_t frd;
void frd_reset(void);

#endif
