// SPDX-License-Identifier: MIT
/* The narrow regmap interface the PN532 tunnel needs (docs/m3-design.md §5.3 "tunnel accessors",
 * §6.2 ReadRegister / WriteRegister 0x0000-0x2FFF) [G-25].
 *
 * M3-S4 (pure subset) was written before M3-S3 and carried a weak, opaque stand-in for this interface;
 * at integration (§15.6) the stand-in was removed: the declarations are regmap.h's (rm_t, the
 * three-field rm_cursor_t, rm_read_at / rm_write_at / rm_commit_at). The tunnel never sets
 * rm_cursor_t.flags: rm_write_at clears it at idx 0 and rm_commit_at after the commit.
 *
 * Semantics pn532_cmd.c relies on (the §5.1 bus rules applied to an explicit cursor):
 *   - The caller anchors a virtual transaction by setting c->addr = start address, c->idx = 0
 *     (what AH AL of a real I2C write/read do to the bus cursor).
 *   - rm_write_at(m, c, b): stores b at the cursor by the §5.1 rules (register file: addr + idx,
 *     data port 0x0100: tx[idx], window: addr - 0x1000 + idx, write admission §5.3), then idx++.
 *   - rm_read_at(m, c): the byte at the cursor (register image / data port rx[idx] / staging),
 *     then idx++.
 *   - rm_commit_at(m, c, start, len): the "STOP" of a write with len >= 1 data bytes: committed
 *     exactly as a bus transaction (an actionable one -- trigger start address, NFCStatus, EpWrite --
 *     enters txq for the thread's trigger decoding §5.4; plain registers and the window take effect
 *     in the image at once). A write to a lent buffer (data port, window, settings shadow) is
 *     refused for the whole virtual transaction (RM_CUR_DROP, rm_t.dropped counts it).
 *   - Each call masks I2Cn_IRQ itself (§5.3 thread-side exclusion); the bus cursor is never used. */
#ifndef PN532_RM_TUNNEL_H
#define PN532_RM_TUNNEL_H

#include <stdint.h>

#include "regmap.h"   /* rm_t, rm_cursor_t, rm_read_at, rm_write_at, rm_commit_at (M3-S3) */

#define PN532_RM_ADDR_END 0x3000u   /* 0x0000-0x2FFF: the S10 regmap through the tunnel (§6.2) */

#endif /* PN532_RM_TUNNEL_H */
