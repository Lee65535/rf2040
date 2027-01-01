// SPDX-License-Identifier: MIT
/*
 * Ported from FeLeeCa felica_reader.[ch] (project owner's code, D11), renamed felica_cmd_* (docs/m2c-felica-design.md
 * §9.3); felica_cmd_build_poll gains the time slot count tsn. RF transport: felica_pcd.h.
 *
 * FeliCa (JIS X 6319-4) reader / PCD command logic — hardware-independent.
 *
 * Builds the frames a reader transmits and parses the card's responses for the subset the FeLeeCa
 * needs: Polling, Read Without Encryption and Write Without Encryption, and (2026-11-21, `reader fsys`,
 * `reader fsvc`) Request System Code and Search Service Code, public commands that need no key. Reads
 * and writes go through the plain service 0x000B (read-only) / 0x0009 (read-write) blocks directly. The
 * Lite-S MAC of a read can be checked with a card key the caller holds (felica_cmd_mac_check(),
 * `reader fmac`); no mutual authentication.
 *
 * Frames use the same LEN-prefixed layout as felica_card.c (packet[0] = total length incl. itself, CRC
 * stripped by the RF layer), so the reader loopback-tests directly against the felica_card.c emulator.
 * The RF poll backend (RFAL NFC-F poll) is supplied separately and is hardware-gated.
 */
#ifndef FELICA_CMD_H
#define FELICA_CMD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* FeliCa Lite-S service codes */
#define FELICA_SVC_RO 0x000B   /* read without encryption */
#define FELICA_SVC_RW 0x0009   /* read/write without encryption */

/* Largest frame these builders produce: Write, 1 block = 2+8+1+2+1 + 2 + 16 = 32 bytes. */
#define FELICA_CMD_FRAME_MAX 96
/* Most blocks one Read Without Encryption frame built here may request (the felica_card.c emulator's
 * limit; a real Lite-S accepts 4). */
#define FELICA_CMD_MAX_BLOCKS 12

/* Polling. sc_hi/sc_lo are the system code in wire (big-endian) order; 0xFF/0xFF is the wildcard.
 * request_code: 0 = none, 1 = system code, 2 = comm performance. tsn: the time slot byte, the highest slot
 * number, 0..15 (1..16 slots; values above 15 are clamped); a card answers in slot 0..tsn. Returns the frame length (6). */
int felica_cmd_build_poll(uint8_t sc_hi, uint8_t sc_lo, uint8_t request_code, uint8_t tsn, uint8_t *tx);

/* The parsers take the response as received (rx, rxlen bytes). A frame whose LEN byte claims more
 * than rxlen bytes is truncated and rejected as malformed. */

/* Parse a Polling (SENSF_RES) response: fills idm[8] and pmm[8]. Returns 0 on success, -1 on a
 * malformed / non-Polling response. */
int felica_cmd_parse_poll(const uint8_t *rx, int rxlen, uint8_t idm[8], uint8_t pmm[8]);

/* Read Without Encryption for n blocks (block numbers 0..255) of one service. Returns frame length. */
int felica_cmd_build_read(const uint8_t idm[8], uint16_t service,
                             const uint8_t *block_nums, int n, uint8_t *tx);

/* Parse the 0x07 response. out must hold 16*n bytes. On a status-flag error (sf1 != 0) the block
 * data is not valid. Returns 0 if the frame is well-formed (check *sf1), -1 if malformed. */
int felica_cmd_parse_read(const uint8_t *rx, int rxlen, int n, uint8_t *out, uint8_t *sf1, uint8_t *sf2);

/* Write Without Encryption of a single 16-byte block. Returns frame length. */
int felica_cmd_build_write(const uint8_t idm[8], uint16_t service, uint8_t block_num,
                              const uint8_t data[16], uint8_t *tx);

/* Parse the 0x09 response. Returns 0 if well-formed (check *sf1 == 0 for success), -1 if malformed. */
int felica_cmd_parse_write(const uint8_t *rx, int rxlen, uint8_t *sf1, uint8_t *sf2);

/* ---- discovery (2026-11-21): public commands, no key ---- */

/* Most system codes a card lists (one per IDm system nibble). */
#define FELICA_CMD_SYSTEMS_MAX 16

/* Request System Code (0x0C) to the card idm. Returns the frame length (10). */
int felica_cmd_build_rsc(const uint8_t idm[8], uint8_t *tx);

/* Parse the 0x0D response: the system codes (2 bytes each, wire order, big endian as in Polling) into codes, at most max
 * of them. Returns how many it put there (0 for a card that lists none), -1 if malformed. */
int felica_cmd_parse_rsc(const uint8_t *rx, int rxlen, uint8_t *codes, int max);

/* Search Service Code (0x0A) of the entry at index (0, 1, ... in the polled system). Returns the frame length (12). */
int felica_cmd_build_ssc(const uint8_t idm[8], uint16_t index, uint8_t *tx);

/* Parse the 0x0B response (nfcpy tt3_sony.py FelicaStandard.search_service_code(): 2 data bytes a service code, 4 an area
 * code and the last service index of the area, little endian; FFFF past the last entry). */
enum { FELICA_SSC_END = 0, FELICA_SSC_SERVICE = 1, FELICA_SSC_AREA = 2 };
int felica_cmd_parse_ssc(const uint8_t *rx, int rxlen, uint16_t *code, uint16_t *end);

/* The system code a Polling response with request code 1 carries (bytes 18-19, wire order) into sc. Returns 0, or -1 when
 * the response has none. */
int felica_cmd_poll_sc(const uint8_t *rx, int rxlen, uint8_t sc[2]);

/* ---- the Lite-S MAC of a read, checked with the card key (2026-11-21, `reader fmac`) ---- */

/* Most blocks one read with MAC may name, the MAC block included (felica_card.c FELICA_MAC_BLOCKS_MAX, the Lite-S rule). */
#define FELICA_CMD_MAC_BLOCKS 4

/* Whether the last of the n blocks read (nums: the block numbers as sent, the last MAC 0x81 or MAC_A 0x91; blocks: the
 * response's n blocks, 16 bytes each) holds the MAC the card key ck (block 87 order, as `felica ck` takes it) gives for
 * the RC written this field session (rc, block 80 as written) over the blocks before it (felica_mac.h). n is 2 to
 * FELICA_CMD_MAC_BLOCKS. The DES core is the RF_RAMFUNC one of felica_mac.c, and the session key lives on this function's own stack, wiped before it returns. Every
 * MAC byte is compared, whatever the first that differs. */
bool felica_cmd_mac_check(const uint8_t ck[16], const uint8_t rc[16], const uint8_t *nums, int n,
                             const uint8_t *blocks);

#ifdef __cplusplus
}
#endif

#endif
