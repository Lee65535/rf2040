#ifndef ARCADE_INTERNAL_H
#define ARCADE_INTERNAL_H
#include "arcade.h"
#include <string.h>
enum { NFC_IDLE, NFC_SCAN, NFC_HOST };
void arc_acio(arc_reader *r, const uint8_t *body);
void arc_taiko(arc_reader *r, const uint8_t *data, size_t n);
void arc_reply(arc_reader *r, const uint8_t *payload, size_t n);
void arc_result(arc_reader *r, const uint8_t *data, size_t n);
void arc_abort(arc_reader *r);
void arc_stop_scan(arc_reader *r);
void arc_submit(arc_reader *r, unsigned kind, const uint8_t *data, size_t n, uint32_t ms);
#endif
