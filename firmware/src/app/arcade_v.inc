/* Core0 only. A private marker in the mailbox distinguishes ACIO scans
 * from host PN532 commands. Never change the externally visible PN532 API. */
static __attribute__((noinline)) uint16_t arcade_v_scan(rf_pn532_job_t *j, const pn532_be_t *be, void *ctx)
{
    static const uint8_t inv[] = {0x26, 1, 0}; /* high rate, one slot, no mask */
    if (rf_dispatch_cur_aborted()) return 3;
    rf_status_t st = be->field(ctx, RF_RD_15693_ASK100, true);
    if (st != RF_OK) { pn532_field_failed(j->pn, st); return 3; }
    j->pn->field_proto = RF_RD_15693_ASK100;
    j->pn->field_on = true;
    uint8_t rx[12];
    rf_xfer_job_t job = {.proto = RF_RD_15693_ASK100, .flags = RF_XF_TX_CRC | RF_XF_RX_CRC,
                         .tx = inv, .tx_len = sizeof inv, .rx = rx, .rx_max = sizeof rx};
    rf_xfer_out_t out = {0};
    if (be->xfer(ctx, &job, &out) != RF_OK || out.rx_len != 10 || rx[0] ||
        rx[9] != 0xe0 || rx[8] != 4) return 3;
    j->out[2] = 1;
    j->out[3] = 0x56;
    for (unsigned i = 0; i < 8; ++i) j->out[4+i] = rx[9-i];
    return 12;
}
