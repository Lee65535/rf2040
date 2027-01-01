// SPDX-License-Identifier: MIT
/* Demo reader timing (src/app/demo14a.c), SDK-free so host tests use the
 * firmware value instead of a copy (tests/host/test_air14a.c 4c2), like
 * MF1_RX_WAIT_NFC in src/mf1/mf1_reader.h. */
#ifndef DEMO14A_CFG_H
#define DEMO14A_CFG_H

/* Extra SOF search time after FDT(n = 9) for non-anticollision transceives:
 * 4096/fc = 32 FDT slots, answers up to n = 41 (ISO/IEC 14443-3 lets a PICC
 * answer at any n >= 9 on the 128/fc grid; the emulated/real NTAG computes
 * GET_VERSION/READ in its personality code, which may be in flash and miss
 * n = 9). An rf2040 NTAG emulator's READ is CPU work in clk_sys (M0+ cycle
 * model, docs/clk-ratio-design.md): n = 9..10 at 339 MHz but n = 17 at
 * 135.6 MHz as built (20..21 before the streaming decoder, past the former
 * 1280/fc, n <= 19). Same value at both ratios, like MF1_RX_WAIT_NFC (a
 * reader must catch either emulator build); it only costs time when no
 * answer comes. Anticollision and SELECT answers are fixed at n = 9 and
 * keep wait 0. tools/m0sim/check_budget.py reads this value (NTAG limit). */
#define NTAG_ANSWER_WAIT_NFC 4096u

#endif /* DEMO14A_CFG_H */
