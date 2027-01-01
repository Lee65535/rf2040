// SPDX-License-Identifier: MIT
/* Mock TinyUSB device stack for the M3-S5 fwtests (docs/m3-design.md §12.2 "tusb.h": MSC / CDC callbacks
 * driven by a script; write10 returning 0 re-posts at once, as TinyUSB 0.18.0).
 *
 * The REAL TinyUSB headers (pico-sdk lib/tinyusb/src, MIT) with src/host/tusb_config.h give the types,
 * descriptor macros and callback prototypes, so src/host/usb_*.c compile exactly as on the target; this
 * file implements the device API they call (tusb_rhport_init, tud_task_ext, tud_mounted, tud_cdc_n_*,
 * tud_msc_set_sense) over a model of the bus, the host's CDC side and the host's SCSI commands:
 *   - bus events (mount / unmount / suspend / resume / line state) are delivered by the next tud_task,
 *     like the dcd ISR queueing them; a bus reset clears mounted / suspended / DTR silently (no
 *     callback, as TinyUSB 0.18's usbd_reset);
 *   - one SCSI command at a time (mtu_scsi_*); tud_task moves at most mtu.pkts_per_task 512 B packets
 *     of a READ10 / WRITE10 per call; a WRITE10 callback that returns 0 is called again in the SAME
 *     tud_task (TinyUSB 0.18 re-posts the transfer-complete event and tud_task drains its queue,
 *     msc_device.c proc_write10_new_data), a partial count is re-offered with the rest of the packet;
 *     a negative return fails the command and sets "medium not present" (as TinyUSB);
 *   - TEST UNIT READY / START STOP UNIT with TinyUSB's default sense when the callback set none;
 *     INQUIRY with the fields pre-filled with spaces; SYNCHRONIZE CACHE and unknown commands through
 *     tud_msc_scsi_cb;
 *   - CDC: host -> device bytes in a FIFO, device TX into a 512 B FIFO (CFG_TUD_CDC_TX_BUFSIZE).
 *     Flushing removes one packet into the IN endpoint even if the host stops polling.
 * mtu.in_cb counts nesting so a test can assert that no callback runs while core1 is "parked". */
#ifndef MOCK_TUSB_H
#define MOCK_TUSB_H

#include <stdbool.h>
#include <stdint.h>

#include "tusb.h"

enum { MTU_NONE = 0, MTU_READ10, MTU_WRITE10, MTU_TUR, MTU_SYNC, MTU_STARTSTOP, MTU_INQUIRY, MTU_CAPACITY,
       MTU_OTHER };
enum { MTU_BUSY = 0, MTU_PASS, MTU_FAIL };

typedef struct {
    bool inited, mounted, suspended, dtr;
    bool led_mounted, led_suspended;
    int irq_prio;                      /* not modelled on the host (-1) */
    bool pullup;                       /* D+ pull-up (tud_disconnect / tud_connect) */
    uint32_t disconnects, connects;
    /* pending bus events, delivered by the next tud_task in this order */
    bool ev_mount, ev_umount, ev_suspend, ev_resume, ev_line;
    bool ev_reset;                     /* bus reset: processed first, NO callback (TinyUSB 0.18 usbd_reset) */
    /* SCSI */
    int cmd;                           /* MTU_* in progress */
    uint8_t cdb[16];
    uint32_t lba, count, xfer;         /* blocks, bytes done */
    uint8_t *data;                     /* host buffer (count x 512) */
    int status;                        /* MTU_BUSY / PASS / FAIL */
    uint8_t sense_key, asc, ascq;      /* as TinyUSB holds it (REQUEST SENSE would return it) */
    uint8_t pkt[CFG_TUD_MSC_EP_BUFSIZE];
    uint32_t pkt_n, pkt_off;           /* the packet being offered to write10 */
    uint32_t pkts_per_task;            /* default 2 */
    uint32_t w10_calls, w10_zero, w10_partial, w10_spin_max, r10_calls;
    uint64_t w10_zero_t_last;          /* time_us_64 of the last write10 that returned 0 */
    uint64_t w10_zero_gap_min;         /* the shortest time between two zero returns in a row */
    bool w10_last_zero;
    uint32_t tasks;
    int in_cb;                         /* nesting of TinyUSB callbacks (asserted against the park flag) */
    uint32_t cb_while_parked;
    /* CDC */
    uint8_t rx[8192];
    uint32_t rx_head, rx_tail;
    uint8_t tx[CFG_TUD_CDC_TX_BUFSIZE];
    uint32_t tx_n;
    uint8_t ep_in[CFG_TUD_CDC_EP_BUFSIZE];
    uint32_t ep_in_n;                  /* submitted packet awaiting an IN completion */
    uint32_t delay_in;                 /* skip this many tud_task polls with a packet pending */
    bool host_reads;                   /* the host drains IN transfers (default true) */
    uint8_t host_in[32768];
    uint32_t host_in_n;
    uint32_t write_clears;
} mtu_t;
extern mtu_t mtu;

void mtu_reset(void);
/* bus events */
void mtu_plug_mount(void);             /* configured: tud_mount_cb at the next tud_task */
void mtu_unplug(void);                 /* tud_umount_cb */
void mtu_suspend(bool s);
/* bus reset (a replug of a self-powered board, a host port reset): TinyUSB 0.18 clears mounted / suspended /
 * the CDC line state in usbd_reset and calls no callback (no tud_umount_cb, no tud_resume_cb); the dcd
 * forces VBUS detect, so an unplug is never reported either (M3-S5 review fix) */
void mtu_bus_reset(void);
void mtu_dtr(bool dtr);                /* line state: tud_cdc_line_state_cb */
/* SCSI: start a command; the test then runs the system until mtu.status != MTU_BUSY */
void mtu_scsi_read(uint32_t lba, uint32_t count, uint8_t *buf);
void mtu_scsi_write(uint32_t lba, uint32_t count, const uint8_t *buf);
void mtu_scsi_simple(int cmd);         /* MTU_TUR, MTU_SYNC, MTU_INQUIRY (data: 36 B into mtu.data), MTU_CAPACITY */
void mtu_scsi_startstop(bool start, bool load_eject);
void mtu_scsi_other(uint8_t opcode);
/* CDC host side */
void mtu_cdc_host_write(const void *b, uint32_t n);
/* bool hook the harness provides: core1 is parked for a flash op now (callbacks must not run) */
extern bool (*mtu_parked)(void);
/* INQUIRY result of the last MTU_INQUIRY (vendor 8, product 16, rev 4, as TinyUSB fills them) */
extern uint8_t mtu_inq[28];
extern uint32_t mtu_cap_blocks;
extern uint16_t mtu_cap_size;

#endif /* MOCK_TUSB_H */
