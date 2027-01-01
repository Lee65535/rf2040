// SPDX-License-Identifier: MIT
/* Mock TinyUSB device stack (M3-S5 fwtests). See mock_tusb.h. Written for these tests (not derived from
 * TinyUSB's sources); the behaviour it models is TinyUSB 0.18.0's as documented in mock_tusb.h. */
#include "mock_tusb.h"
#include "hal/rf_status_led.h"
#include "device/usbd_pvt.h"
#include "usb_desc.h"

#include <assert.h>
#include <string.h>

#include "pico/stdlib.h"   /* time_us_64 (the fwtest's virtual clock) */

mtu_t mtu;
bool (*mtu_parked)(void);
uint8_t mtu_inq[28];
uint32_t mtu_cap_blocks;
uint16_t mtu_cap_size;

void rf_status_led_usb(bool mounted, bool suspended)
{
    mtu.led_mounted = mounted;
    mtu.led_suspended = suspended;
}

void mtu_reset(void)
{
    memset(&mtu, 0, sizeof mtu);
    mtu.irq_prio = -1;
    mtu.pkts_per_task = 2u;
    mtu.host_reads = true;
    mtu.pullup = false;
    mtu.w10_zero_gap_min = UINT64_MAX;
}

static void cb_enter(void)
{
    mtu.in_cb++;
    if (mtu_parked != (bool (*)(void))0 && mtu_parked()) mtu.cb_while_parked++;
}
static void cb_leave(void) { mtu.in_cb--; }

void mtu_plug_mount(void) { mtu.ev_mount = true; }
void mtu_unplug(void) { mtu.ev_umount = true; }
void mtu_bus_reset(void) { mtu.ev_reset = true; }
void mtu_suspend(bool s)
{
    if (s) mtu.ev_suspend = true;
    else mtu.ev_resume = true;
}
void mtu_dtr(bool dtr)
{
    mtu.dtr = dtr;
    mtu.ev_line = true;
}

static void scsi_start(int cmd, uint8_t op)
{
    assert(mtu.cmd == MTU_NONE || mtu.status != MTU_BUSY);
    mtu.cmd = cmd;
    memset(mtu.cdb, 0, sizeof mtu.cdb);
    mtu.cdb[0] = op;
    mtu.xfer = 0u;
    mtu.pkt_n = mtu.pkt_off = 0u;
    mtu.status = MTU_BUSY;
    mtu.sense_key = mtu.asc = mtu.ascq = 0u;   /* a new command (the host read the old sense) */
    mtu.w10_last_zero = false;
}
void mtu_scsi_read(uint32_t lba, uint32_t count, uint8_t *buf)
{
    scsi_start(MTU_READ10, 0x28u);
    mtu.lba = lba;
    mtu.count = count;
    mtu.data = buf;
}
void mtu_scsi_write(uint32_t lba, uint32_t count, const uint8_t *buf)
{
    scsi_start(MTU_WRITE10, 0x2Au);
    mtu.lba = lba;
    mtu.count = count;
    mtu.data = (uint8_t *)buf;
}
void mtu_scsi_simple(int cmd)
{
    static const uint8_t op[] = { 0, 0x28, 0x2A, 0x00, 0x35, 0x1B, 0x12, 0x25, 0 };
    scsi_start(cmd, op[cmd]);
}
void mtu_scsi_startstop(bool start, bool load_eject)
{
    scsi_start(MTU_STARTSTOP, 0x1Bu);
    mtu.cdb[4] = (uint8_t)((start ? 1u : 0u) | (load_eject ? 2u : 0u));
}
void mtu_scsi_other(uint8_t opcode) { scsi_start(MTU_OTHER, opcode); }

void mtu_cdc_host_write(const void *b, uint32_t n)
{
    const uint8_t *p = (const uint8_t *)b;
    for (uint32_t i = 0; i < n; i++) {
        assert(mtu.rx_head - mtu.rx_tail < sizeof mtu.rx);
        mtu.rx[mtu.rx_head++ % sizeof mtu.rx] = p[i];
    }
}

static void fail_medium(void)
{
    if (mtu.sense_key == 0u) {                 /* TinyUSB's default sense: medium not present */
        mtu.sense_key = SCSI_SENSE_NOT_READY;
        mtu.asc = 0x3A;
        mtu.ascq = 0x00;
    }
    mtu.status = MTU_FAIL;
}

/* one SCSI step: at most pkts_per_task data packets */
static void scsi_step(void)
{
    if (mtu.cmd == MTU_NONE || mtu.status != MTU_BUSY) return;
    const uint32_t total = mtu.count * 512u;
    switch (mtu.cmd) {
    case MTU_READ10:
        for (uint32_t k = 0; k < mtu.pkts_per_task && mtu.xfer < total; k++) {
            const uint32_t n = total - mtu.xfer < CFG_TUD_MSC_EP_BUFSIZE ? total - mtu.xfer : CFG_TUD_MSC_EP_BUFSIZE;
            cb_enter();
            mtu.r10_calls++;
            const int32_t r = tud_msc_read10_cb(0, mtu.lba + mtu.xfer / 512u, mtu.xfer % 512u, mtu.pkt, n);
            cb_leave();
            if (r < 0) {
                fail_medium();
                return;
            }
            assert(r > 0 && (uint32_t)r <= n);
            memcpy(mtu.data + mtu.xfer, mtu.pkt, (uint32_t)r);
            mtu.xfer += (uint32_t)r;
        }
        if (mtu.xfer >= total) mtu.status = MTU_PASS;
        return;
    case MTU_WRITE10: {
        uint32_t pk = 0u, spin = 0u;
        while (mtu.xfer < total && pk < mtu.pkts_per_task) {
            if (mtu.pkt_off == mtu.pkt_n) {       /* the next packet from the host */
                const uint32_t n = total - mtu.xfer < CFG_TUD_MSC_EP_BUFSIZE ? total - mtu.xfer : CFG_TUD_MSC_EP_BUFSIZE;
                memcpy(mtu.pkt, mtu.data + mtu.xfer, n);
                mtu.pkt_n = n;
                mtu.pkt_off = 0u;
            }
            const uint32_t left = mtu.pkt_n - mtu.pkt_off;
            cb_enter();
            mtu.w10_calls++;
            const int32_t r = tud_msc_write10_cb(0, mtu.lba + mtu.xfer / 512u, mtu.xfer % 512u,
                                                 mtu.pkt + mtu.pkt_off, left);
            cb_leave();
            if (r < 0) {
                mtu.sense_key = 0u;               /* TinyUSB overrides it: medium not present */
                fail_medium();
                return;
            }
            assert((uint32_t)r <= left);
            if (r == 0) {
                /* re-posted at once: the same tud_task calls it again (its queue is not empty) */
                const uint64_t t = time_us_64();
                if (mtu.w10_last_zero && t - mtu.w10_zero_t_last < mtu.w10_zero_gap_min)
                    mtu.w10_zero_gap_min = t - mtu.w10_zero_t_last;
                mtu.w10_zero_t_last = t;
                mtu.w10_last_zero = true;
                mtu.w10_zero++;
                if (++spin > mtu.w10_spin_max) mtu.w10_spin_max = spin;
                assert(spin < 1000000u);          /* a livelock inside tud_task */
                continue;
            }
            mtu.w10_last_zero = false;
            if ((uint32_t)r < left) mtu.w10_partial++;
            mtu.pkt_off += (uint32_t)r;
            mtu.xfer += (uint32_t)r;
            if (mtu.pkt_off == mtu.pkt_n) pk++;
        }
        if (mtu.xfer >= total) mtu.status = MTU_PASS;
        return;
    }
    case MTU_TUR: {
        cb_enter();
        const bool ok = tud_msc_test_unit_ready_cb(0);
        cb_leave();
        if (ok) mtu.status = MTU_PASS;
        else fail_medium();
        return;
    }
    case MTU_STARTSTOP: {
        cb_enter();
        const bool ok = tud_msc_start_stop_cb(0, 0, (mtu.cdb[4] & 1u) != 0u, (mtu.cdb[4] & 2u) != 0u);
        cb_leave();
        if (ok) mtu.status = MTU_PASS;
        else fail_medium();
        return;
    }
    case MTU_INQUIRY:
        memset(mtu_inq, ' ', sizeof mtu_inq);
        cb_enter();
        tud_msc_inquiry_cb(0, mtu_inq, mtu_inq + 8, mtu_inq + 24);
        cb_leave();
        mtu.status = MTU_PASS;
        return;
    case MTU_CAPACITY:
        cb_enter();
        tud_msc_capacity_cb(0, &mtu_cap_blocks, &mtu_cap_size);
        cb_leave();
        mtu.status = MTU_PASS;
        return;
    case MTU_SYNC:
    case MTU_OTHER: {
        uint8_t buf[64];
        cb_enter();
        const int32_t r = tud_msc_scsi_cb(0, mtu.cdb, buf, sizeof buf);
        cb_leave();
        if (r < 0) {
            if (mtu.sense_key == 0u) {           /* TinyUSB: ILLEGAL REQUEST, invalid command */
                mtu.sense_key = SCSI_SENSE_ILLEGAL_REQUEST;
                mtu.asc = 0x20;
            }
            mtu.status = MTU_FAIL;
        } else {
            mtu.status = MTU_PASS;
        }
        return;
    }
    default:
        return;
    }
}

/* ---------------------------------------------------------------- the TinyUSB device API */
bool tusb_rhport_init(uint8_t rhport, const tusb_rhport_init_t *rh_init)
{
    (void)rhport;
    (void)rh_init;
    mtu.inited = true;
    mtu.pullup = true;
    return true;
}

bool tud_mounted(void) { return mtu.mounted; }
bool tud_suspended(void) { return mtu.suspended; }
bool tud_disconnect(void)
{
    mtu.disconnects++;
    mtu.pullup = false;
    return true;
}
bool tud_connect(void)
{
    mtu.connects++;
    mtu.pullup = true;
    return true;
}

/* TinyUSB's queue is non-empty while a bus event, a CDC OUT packet, a SCSI command phase (its data
 * stage, or write10's 0-return re-post) or an IN transfer the host drains is pending (usb_app_task runs
 * tud_task only then, §7.1). */
bool tud_task_event_ready(void)
{
    return mtu.ev_reset || mtu.ev_umount || mtu.ev_mount || mtu.ev_suspend || mtu.ev_resume || mtu.ev_line ||
           mtu.rx_head != mtu.rx_tail || (mtu.cmd != MTU_NONE && mtu.status == MTU_BUSY) ||
           (mtu.host_reads && mtu.ep_in_n != 0u);
}

void tud_task_ext(uint32_t timeout_ms, bool in_isr)
{
    (void)timeout_ms;
    (void)in_isr;
    assert(mtu.inited);
    mtu.tasks++;
    if (mtu_parked != (bool (*)(void))0 && mtu_parked()) mtu.cb_while_parked++;   /* tud_task in a park */
    if (mtu.ev_reset) {                         /* usbd_reset: state cleared, no callback */
        mtu.ev_reset = false;
        mtu.mounted = mtu.suspended = mtu.dtr = false;
        mtu.ep_in_n = mtu.tx_n = 0u;
    }
    if (mtu.ev_umount) {
        mtu.ev_umount = false;
        mtu.ep_in_n = mtu.tx_n = 0u;
        mtu.mounted = false;
        mtu.dtr = false;
        cb_enter();
        tud_umount_cb();
        cb_leave();
    }
    if (mtu.ev_mount) {
        mtu.ev_mount = false;
        mtu.mounted = true;
        cb_enter();
        tud_mount_cb();
        cb_leave();
    }
    if (mtu.ev_suspend) {
        mtu.ev_suspend = false;
        mtu.suspended = true;
        cb_enter();
        tud_suspend_cb(false);
        cb_leave();
    }
    if (mtu.ev_resume) {
        mtu.ev_resume = false;
        mtu.suspended = false;
        cb_enter();
        tud_resume_cb();
        cb_leave();
    }
    if (mtu.ev_line) {
        mtu.ev_line = false;
        cb_enter();
        tud_cdc_line_state_cb(0, mtu.dtr, false);
        cb_leave();
    }
    if (mtu.rx_head != mtu.rx_tail) {
        cb_enter();
        tud_cdc_rx_cb(0);
        cb_leave();
    }
    scsi_step();
    if (mtu.suspended) return;          /* no CDC IN while the bus sleeps */
    if (mtu.host_reads && mtu.ep_in_n && mtu.delay_in) {
        mtu.delay_in--;
        return;
    }
    while (mtu.host_reads && mtu.ep_in_n && mtu.ep_in_n <= sizeof mtu.host_in - mtu.host_in_n) {
        memcpy(mtu.host_in + mtu.host_in_n, mtu.ep_in, mtu.ep_in_n);
        mtu.host_in_n += mtu.ep_in_n;
        mtu.ep_in_n = 0u;
        (void)tud_cdc_n_write_flush(0u);      /* completion submits the next queued packet */
    }
}

bool tud_msc_set_sense(uint8_t lun, uint8_t sense_key, uint8_t add_sense_code, uint8_t add_sense_qualifier)
{
    (void)lun;
    mtu.sense_key = sense_key;
    mtu.asc = add_sense_code;
    mtu.ascq = add_sense_qualifier;
    return true;
}

bool tud_cdc_n_connected(uint8_t itf) { (void)itf; return mtu.mounted && !mtu.suspended && mtu.dtr; }
uint8_t tud_cdc_n_get_line_state(uint8_t itf) { (void)itf; return mtu.dtr ? 1u : 0u; }
uint32_t tud_cdc_n_available(uint8_t itf) { (void)itf; return mtu.rx_head - mtu.rx_tail; }
void tud_cdc_n_read_flush(uint8_t itf) { (void)itf; mtu.rx_tail = mtu.rx_head; }
uint32_t tud_cdc_n_read(uint8_t itf, void *buffer, uint32_t bufsize)
{
    (void)itf;
    uint8_t *b = (uint8_t *)buffer;
    uint32_t n = 0u;
    while (n < bufsize && mtu.rx_tail != mtu.rx_head) b[n++] = mtu.rx[mtu.rx_tail++ % sizeof mtu.rx];
    return n;
}
uint32_t tud_cdc_n_write(uint8_t itf, void const *buffer, uint32_t bufsize)
{
    (void)itf;
    const uint32_t room = (uint32_t)sizeof mtu.tx - mtu.tx_n;
    const uint32_t n = bufsize < room ? bufsize : room;
    memcpy(mtu.tx + mtu.tx_n, buffer, n);
    mtu.tx_n += n;
    return n;
}
bool usbd_edpt_busy(uint8_t rhport, uint8_t ep_addr)
{
    return rhport == 0u && ep_addr == USB_EP_CDC_IN && mtu.ep_in_n != 0u;
}
uint32_t tud_cdc_n_write_flush(uint8_t itf)
{
    (void)itf;
    if (mtu.suspended || mtu.ep_in_n || !mtu.tx_n) return 0u;
    const uint32_t n = mtu.tx_n < sizeof mtu.ep_in ? mtu.tx_n : sizeof mtu.ep_in;
    memcpy(mtu.ep_in, mtu.tx, n);
    mtu.ep_in_n = n;
    mtu.tx_n -= n;
    memmove(mtu.tx, mtu.tx + n, mtu.tx_n);
    return n;
}
uint32_t tud_cdc_n_write_available(uint8_t itf) { (void)itf; return (uint32_t)sizeof mtu.tx - mtu.tx_n; }
bool tud_cdc_n_write_clear(uint8_t itf)
{
    (void)itf;
    mtu.tx_n = 0u;
    mtu.write_clears++;
    return true;
}
