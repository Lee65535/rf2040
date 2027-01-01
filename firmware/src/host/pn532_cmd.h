// SPDX-License-Identifier: MIT
/* PN532 command layer (docs/m3-design.md §6.2; M3-S4 pure subset).
 *
 * Command, status and register facts from NXP UM0701 (PN532 user manual) and the PN532 CIU register
 * map (public facts, [UM0701]); no GPL source used. Pure: no SDK headers, no libc calls; builds for
 * host gcc (tests/host/test_pn532_cmd.c, fake backend) and arm-none-eabi-gcc -mcpu=cortex-m0plus.
 *
 * Three layers, all pure:
 *   1. pn532_local_exec (core1): the "L" rows of the §6.2 table plus every "not supported" row
 *      (status 0x27) and unknown commands (error frame). ReadRegister/WriteRegister reach the CIU
 *      shadow and, for 0x0000-0x2FFF, the S10 regmap through the instance's own rm_cursor_t
 *      (pn532_rm_tunnel.h).
 *   2. pn532_exec (core0, via RF_OP_PN532 and the pn532_be_t vtable): the "R" rows (RFConfiguration,
 *      InListPassiveTarget, InAutoPoll, InDataExchange, InCommunicateThru, InSelect, InDeselect,
 *      InRelease, Diagnose 06, PowerDown and Tg*), one attempt
 *      per call, PN532_EXEC_AGAIN for a continuation (§3.3).
 *   3. pn532_sess_* (core1, UART and CDC): the frame-level session over a pn_rx_t: ACK, local
 *      answers, lending the whole pn532_t with an RF_OP_PN532 request, ACK-abort, NACK resend, a frame
 *      while lent (held + abort), host disconnect (orphan + re-init + field off), SetSerialBaudRate
 *      after the host's ACK. The I2C tunnel instance (Shortcut 0x0020) uses layers 1 and 2 only
 *      (no frame layer, §6.2 "I2C tunnel"): the regmap (S3) calls them directly.
 *
 * Body convention (both exec functions): in = D4 cmd params (in[0] = TFI 0xD4), out = D5 cmd+1 ...;
 * out must hold PN532_BODY_MAX bytes. Return = out length; 0 = answer with the syntax error frame.
 *
 * Status encoding for "status 0x27" rows whose real response has no status byte (Diagnose NumTst != 0,
 * SetSerialBaudRate, SAMConfiguration mode != 1, the unsupported In commands): D5 cmd+1 27
 * (one status byte), except InListPassiveTarget, which answers NbTg 0 (D5 4B 00) [inf, §15.4]. */
#ifndef PN532_CMD_H
#define PN532_CMD_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"         /* rf_status_t (src/engine) */
#include "rf_reader.h"        /* rf_rd_proto_t, rf_xfer_job_t, RF_XF_* (src/app, M3-P0) */
#include "rf_mailbox.h"       /* rf_req_t, rf_rsp_t, rf_pn532_job_t, struct pn532 (src/app, M3-P0) */
#include "pn532_frame.h"
#include "pn532_rm_tunnel.h"

/* ---------------------------------------------------------------- command codes [UM0701 §7] */
#define PN532_TFI_HOST 0xD4u
#define PN532_TFI_PN   0xD5u
#define PN532_CMD_DIAGNOSE             0x00u
#define PN532_CMD_GET_FIRMWARE_VERSION 0x02u
#define PN532_CMD_GET_GENERAL_STATUS   0x04u
#define PN532_CMD_READ_REGISTER        0x06u
#define PN532_CMD_WRITE_REGISTER       0x08u
#define PN532_CMD_READ_GPIO            0x0Cu
#define PN532_CMD_WRITE_GPIO           0x0Eu
#define PN532_CMD_SET_SERIAL_BAUD_RATE 0x10u
#define PN532_CMD_SET_PARAMETERS       0x12u
#define PN532_CMD_SAM_CONFIGURATION    0x14u
#define PN532_CMD_POWER_DOWN           0x16u
#define PN532_CMD_RF_CONFIGURATION     0x32u
#define PN532_CMD_RF_REGULATION_TEST   0x58u
#define PN532_CMD_IN_DATA_EXCHANGE     0x40u
#define PN532_CMD_IN_COMMUNICATE_THRU  0x42u
#define PN532_CMD_IN_DESELECT          0x44u
#define PN532_CMD_IN_JUMP_FOR_PSL      0x46u
#define PN532_CMD_IN_LIST_PASSIVE      0x4Au
#define PN532_CMD_IN_PSL               0x4Eu
#define PN532_CMD_IN_ATR               0x50u
#define PN532_CMD_IN_RELEASE           0x52u
#define PN532_CMD_IN_SELECT            0x54u
#define PN532_CMD_IN_JUMP_FOR_DEP      0x56u
#define PN532_CMD_IN_AUTO_POLL         0x60u
#define PN532_CMD_TG_FIRST             0x86u   /* 0x86..0x94 (even): Tg* target-mode commands */
#define PN532_CMD_TG_GET_DATA          0x86u
#define PN532_CMD_TG_GET_INITIATOR     0x88u
#define PN532_CMD_TG_GET_STATUS        0x8Au
#define PN532_CMD_TG_INIT              0x8Cu
#define PN532_CMD_TG_SET_DATA          0x8Eu
#define PN532_CMD_TG_RESPONSE          0x90u
#define PN532_CMD_TG_SET_GENERAL       0x92u
#define PN532_CMD_TG_SET_META          0x94u
#define PN532_CMD_TG_LAST              0x94u

/* ---------------------------------------------------------------- status byte [UM0701 Table 61] */
#define PN532_ST_OK           0x00u
#define PN532_ST_TIMEOUT      0x01u
#define PN532_ST_CRC          0x02u
#define PN532_ST_PARITY       0x03u
#define PN532_ST_FRAMING      0x05u
#define PN532_ST_COLLISION    0x06u
#define PN532_ST_RF_OVERFLOW  0x09u
#define PN532_ST_FIELD        0x0Au
#define PN532_ST_BUF_OVERFLOW 0x0Eu   /* internal buffer overflow: a response above PN532_BODY_MAX */
#define PN532_ST_AUTH         0x14u
#define PN532_ST_NOT_ACCEPT   0x27u   /* not acceptable in the current context; unsupported; lane full */
#define PN532_ST_RELEASED     0x29u   /* target released (field switched off under it) */
#define PN532_ST_DESELECTED   0x2Bu

/* ---------------------------------------------------------------- CIU shadow (0x6300..0x633F) */
#define PN532_CIU_BASE        0x6300u
#define PN532_CIU_LEN         0x40u
#define PN532_CIU_MODE        0x01u   /* bit2 ModeDetOff */
#define PN532_CIU_TXMODE      0x02u   /* bit7 TxCRCEn */
#define PN532_CIU_RXMODE      0x03u   /* bit7 RxCRCEn */
#define PN532_CIU_TXCONTROL   0x04u   /* bits 1:0 track the virtual RF drivers */
#define PN532_CIU_MANUALRCV   0x0Du   /* bit4 ParityDisable */
#define PN532_CIU_ERROR       0x36u   /* bit4 BufferOvfl, bit3 CollErr, bit2 CRCErr, bit1 ParityErr, bit0 ProtocolErr */
#define PN532_CIU_STATUS2     0x38u   /* bit3 MFCrypto1On */
#define PN532_CIU_CONTROL     0x3Cu   /* bits2:0 RxLastBits (read back after InCommunicateThru) */
#define PN532_CIU_BITFRAMING  0x3Du   /* bits2:0 TxLastBits */
#define PN532_CIU_COLL        0x3Eu   /* bit5 CollPosNotValid, bits4:0 CollPos */

/* SetParameters flags [UM0701 §7.2.9] */
#define PN532_PAR_AUTO_ATR_RES 0x04u  /* answer ATR_REQ before returning TgInitAsTarget */
#define PN532_PAR_PICC         0x20u  /* ISO-DEP target */
#define PN532_PAR_AUTO_RATS    0x10u  /* honoured: RATS after a SAK with bit5 */
#define PN532_PAR_DEFAULT      (PN532_PAR_AUTO_ATR_RES | PN532_PAR_AUTO_RATS)

/* RFConfiguration item 2 timeout code n: 100 us * 2^(n-1) (n = 1..16), 0 = none; clamped to the
 * engine cap 678000/fc = 50 ms (RF_ENGINE_MAX_XFER_NFC, src/engine/rf_engine.h:56; that header is not
 * pure, so the value is repeated here; S1 adds a static assert where both are visible). */
#define PN532_WAIT_CAP_NFC    678000u
#define PN532_100US_NFC       1356u    /* 100 us at fc = 13.56 MHz */
#define PN532_ATS_MAX         (PN532_BODY_MAX - 18u)   /* ATS room in an InListPassiveTarget 106A answer */
/* S(DESELECT) answer window (InDeselect / InRelease of an ISO-DEP target): 5.3 ms >= FWT_activation
 * 71680/fc (5.29 ms), the RATS window the backend uses (rf_pn532_be.h) */
#define PN532_DESELECT_WAIT_NFC (53u * PN532_100US_NFC)

/* ---------------------------------------------------------------- backend (§6.2) */
typedef struct {     /* implemented by rf2040 on core0 (src/app/rf_pn532_be.c, S4); fakes in test_pn532_cmd */
    rf_status_t (*field)(void *c, rf_rd_proto_t p, bool on);
    /* a 4-bit answer (MIFARE ACK/NAK) comes back as rx_len 1, rx_last_bits 4, whatever the CRC flags */
    rf_status_t (*xfer)(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o);
    /* 14A activation (atqa[2] in air order, atqa[0] received first). On entry *uid_len is zero
     * for anticollision, or 4/7/10 for directed SELECT of uid[] without cascade tags. On success
     * uid[] and *uid_len identify the activated card. ats == NULL: no RATS; else the
     * backend sends RATS iff SAK bit5 is set and writes the ATS (TL first, at most PN532_ATS_MAX bytes,
     * truncated) and *ats_len (0 = none). */
    rf_status_t (*a_activate)(void *c, bool wupa, uint8_t *uid, uint8_t *uid_len, uint8_t atqa[2], uint8_t *sak,
                              uint8_t *ats, uint8_t *ats_len);
    /* §5.9 data-port layout (PN532 MIFARE layout); *out_n = capacity in, bytes out */
    rf_status_t (*mf1)(void *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t *out_n);
    /* FeliCa polling; out = the response as received without CRC: LEN 01 IDm[8] PMm[8] [RD[2]]
     * (LEN counts itself); *out_n = capacity in, bytes out */
    rf_status_t (*f_poll)(void *c, uint16_t sc, uint8_t rc, uint8_t tsn, uint8_t *out, uint16_t *out_n);
    /* 14B REQB; atqb = 50 PUPI[4] AppData[4] ProtInfo[3..]; *n = capacity in, bytes out */
    rf_status_t (*b_reqb)(void *c, uint8_t afi, uint8_t *atqb, uint16_t *n);
    bool        (*abort)(void *c);                           /* rf_mb_abort_check(src, seq) of this job */
    void        (*beat)(void *c);                            /* rf_status_beat, between attempts */
} pn532_be_t;

typedef struct pn532 {
    uint8_t  ciu[PN532_CIU_LEN]; /* CIU shadow 0x6300..0x633F (TxMode, RxMode, BitFraming, ManualRCV, Control, ...) */
    uint8_t  max_retry_atr, max_retry_psl, max_retry_passive;     /* RFConfiguration item 5 */
    uint8_t  max_rty_com;        /* item 4 (MaxRtyCOM) */
    uint8_t  t_atr, t_retry;     /* item 2 codes (0..16), clamped to the engine caps on use */
    uint8_t  params;             /* SetParameters flags (stored; honoured bits per §6.2) */
    uint8_t  tg_active;          /* 0 or 1 (one target only) */
    uint8_t  tg_proto;           /* rf_rd_proto_t of the active target */
    uint8_t  tg_uid[10], tg_uid_len;
    uint8_t  iso_fsc, iso_fwi, iso_seq;     /* per-target ISO-DEP reader link */
    bool     tg_sleeping;                   /* InDeselect retains identity for InSelect */
    uint8_t  tg_poll[5];                    /* FeliCa Polling parameters or B AFI */
    uint8_t  poll_index;                    /* next type in an InAutoPoll pass */
    bool     tg_resume_iso_dep;             /* InSelect must restore the previous A/B link */
    uint32_t next_poll_us;                  /* start of the next pass, modulo 2^32 */
    bool     field_on, sam_done, target_mode;
    uint8_t  lent;               /* 1 while an RF_OP_PN532 job owns this instance (mirror; see pn532_sess) */
    /* ---- rf2040 additions (§15.4) ---- */
    uint8_t  tg_sak;             /* SAK of the 14A target (MIFARE Classic / NTAG / ISO-DEP split) */
    uint8_t  tg_iso_dep;         /* ISO-DEP after RATS or ATTRIB. Release with S(DESELECT). */
    uint8_t  tg_released;        /* the field went off under the target: next Tg 1 access -> 0x29 */
    uint8_t  field_proto;        /* rf_rd_proto_t the field was last switched on with */
    uint8_t  wm_proto;           /* regmap RFConfig high byte snapshot (work mode, InCommunicateThru fallback) */
    uint8_t  last_err;           /* GetGeneralStatus Err: status of the last RF command */
    uint8_t  baud_code;          /* SetSerialBaudRate code waiting for the host's ACK; 0xFF none */
    uint8_t  gpio[2];            /* virtual P3 and P7, independent of the RP2040 GPIOs */
    bool     mf_authenticated;   /* set only by a successful Classic authentication */
    bool     ciu_profile;        /* explicit TxMode/RxMode writes override the regmap profile */
    uint8_t  an_a[11], an_f[8], an_b[3], an_dep[9];   /* RFConfiguration items 0x0A..0x0D, stored */
} pn532_t;                       /* three instances: UART, CDC, I2C tunnel */

void     pn532_init(pn532_t *p);
bool     pn532_in_list_valid(const uint8_t *in, uint16_t n);
bool     pn532_auto_poll_uses_rf(const uint8_t *in, uint16_t n);
/* Core0, while lent. A failed field start or restoration left the carrier off. */
void     pn532_field_failed(pn532_t *p, rf_status_t st);
/* Core 0 publishes source + 1 (zero for idle) before returning the loan.
 * Core 1 reconciles an idle port before local queries or HSU wake-up. */
void     pn532_publish_owners(uint8_t reader, uint8_t target);
void     pn532_sync_owner(pn532_t *p, uint8_t src);

bool     pn532_is_local(uint8_t cmd);       /* true: answered on core1 by pn532_local_exec */
/* Diagnose 06 needs a live RF transaction. Other diagnostics stay on core 1. */
static inline bool pn532_body_is_local(const uint8_t *in, uint16_t n)
{
    return n >= 2u && pn532_is_local(in[1]) && !(in[1] == PN532_CMD_DIAGNOSE && n == 3u && in[2] == 6u);
}
uint16_t pn532_local_exec(pn532_t *p, rm_t *rm, rm_cursor_t *cur, const uint8_t *in, uint16_t n, uint8_t *out);
            /* rm may be NULL (no regmap: regmap addresses read 0x00, writes ignored) */
uint16_t pn532_exec(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n, uint8_t *out,
                    uint32_t *attempt);
            /* core0; returns the out length, 0 = send the error frame,
               PN532_EXEC_AGAIN = one attempt done, call again with the same *attempt (continuation, §3.3) */
#define PN532_EXEC_AGAIN 0xFFFFu

/* Another host took the radio. Polls report zero targets, TgInitAsTarget
 * has no activation response, and exchanges report timeout. */
uint16_t pn532_exec_finish(pn532_t *p, const uint8_t *in, uint16_t n, uint8_t *out);

/* core1, before lending p with an R command: snapshot the regmap RFConfig high byte (work mode,
 * §6.2 [G-43]) into p->wm_proto through the instance cursor. rm may be NULL (keeps wm_proto). */
void     pn532_prepare_lend(pn532_t *p, rm_t *rm, rm_cursor_t *cur);

/* Pure helpers (exposed for the tests and the core0 backend) */
uint8_t  pn532_status_from_rf(rf_status_t st);              /* §6.2 status table */
uint32_t pn532_timeout_nfc(uint8_t code);                   /* item 2 code -> wait in 1/fc, capped */
uint8_t  pn532_ciu_flags(const pn532_t *p, uint8_t proto, uint8_t *tx_last_bits);  /* CIU shadow -> RF_XF_* */
uint16_t pn532_build_status(uint8_t cmd, uint8_t st, uint8_t *out);   /* D5 cmd+1 st, NbTg 0 or no TgInit body */
uint32_t pn532_baud_from_code(uint8_t code);                /* 0x04 115200, 0x07 921600, else 0 */

/* ---------------------------------------------------------------- session (core1; UART and CDC) */
typedef struct {
    void    *ctx;
    bool     (*post)(void *ctx, const rf_req_t *rq);        /* rf_mb_req_push(RF_LANE_REQ, rq) */
    void     (*abort_upto)(void *ctx, uint8_t src, uint16_t seq);   /* rf_mb_abort_upto */
    uint16_t (*next_seq)(void *ctx, uint8_t src);           /* rf_mb_next_seq */
    bool     (*send)(void *ctx, uint8_t src, const uint8_t *b, uint16_t n);   /* transport TX queue */
} pn532_sess_io_t;

typedef struct {
    pn532_t  pn;                 /* lent whole with the job (§6.2 lending rule) */
    pn_rx_t  rx;                 /* a frame received while lent is held in rx.body (parser not fed) */
    rf_pn532_job_t job;
    const pn532_sess_io_t *io;
    rm_t    *rm; rm_cursor_t cur;
    uint8_t  src;                /* rf_src_t */
    uint8_t  hsu;                /* 1: UART (a 55 55 wake-up while in flight = host reconnect) */
    uint16_t inflight;           /* seq of the RF_OP_PN532 in flight, 0 none */
    uint8_t  orphan;             /* drop the in-flight reply (ACK-abort, frame while lent, disconnect) */
    uint8_t  reinit;             /* pn532_init + field off once the in-flight response is back */
    uint8_t  held;               /* rx.body holds a frame to process after the in-flight response */
    uint8_t  cmd;                /* command code in flight */
    uint8_t  field_pending;      /* field-off owed, request lane was full */
    uint16_t field_seq;          /* FIELD-off seq held across retries until answered, 0 none */
    uint32_t wake_seen;          /* rx.wake at the last check */
    uint32_t baud;               /* baud rate to apply now (after the host ACKed SetSerialBaudRate); 0 none */
    uint16_t last_n;             /* last[0..last_n): the last response frame (NACK resend) */
    uint8_t  in[PN532_BODY_MAX];   /* lent: D4 cmd params */
    uint8_t  out[PN532_BODY_MAX];  /* lent: D5 cmd+1 ... */
    uint8_t  last[PN532_FRAME_MAX];
    uint32_t frames, acks, nacks, aborts, orphans, posts_failed, disconnects;   /* counters */
} pn532_sess_t;

void     pn532_sess_init(pn532_sess_t *s, uint8_t src, bool hsu, const pn532_sess_io_t *io, rm_t *rm);
/* Feed host bytes; returns how many were consumed. Fewer than n while a frame is held (a frame that
 * arrived while the instance is lent): feed the rest after the in-flight response was handled. */
uint32_t pn532_sess_rx(pn532_sess_t *s, const uint8_t *b, uint32_t n);
/* A popped response of this session's source: true if it was this session's (in-flight PN532 or its
 * own FIELD-off), false otherwise. Sends the reply, unlends, re-inits, then processes a held frame. */
bool     pn532_sess_rsp(pn532_sess_t *s, const rf_rsp_t *rs);
/* CDC line-state change (DTR drop / re-open) or any other host loss. */
void     pn532_sess_disconnect(pn532_sess_t *s);
/* Retry deferred cleanup even without RX. False until the old loan and
 * any conditional field-off are complete. Do not start a new session yet. */
bool     pn532_sess_poll(pn532_sess_t *s);
/* Baud rate to switch to now (SetSerialBaudRate answered and ACKed), 0 if none; clears it. */
uint32_t pn532_sess_take_baud(pn532_sess_t *s);
static inline bool pn532_sess_busy(const pn532_sess_t *s) { return s->inflight != 0u; }

#endif /* PN532_CMD_H */
