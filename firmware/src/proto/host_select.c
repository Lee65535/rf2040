// SPDX-License-Identifier: MIT
/* Clean-room: host transport auto-detection, see host_select.h. */
#include "host_select.h"

rf_transport_t rf_host_classify_static(const rf_host_levels_t *lv)
{
    bool uart = lv->uart_rx;
    bool i2c = lv->i2c_sda && lv->i2c_scl;   // a bus has pull-ups on both
    bool spi = lv->spi_cs;
    int n = (int)uart + (int)i2c + (int)spi;
    if (n != 1) {
        return RF_TRANSPORT_NONE;   // nothing attached yet, or ambiguous
    }
    return uart ? RF_TRANSPORT_UART : i2c ? RF_TRANSPORT_I2C : RF_TRANSPORT_SPI;
}

rf_transport_t rf_host_classify_activity(const rf_host_edges_t *ed)
{
    bool i2c = ed->i2c_sda_edge && ed->i2c_scl_edge;   // START + clocks
    bool spi = ed->spi_cs_fall && ed->spi_sck_edge;    // select + clocks
    bool clocks = ed->i2c_scl_edge || ed->spi_sck_edge;
    bool uart = ed->uart_rx_fall && !clocks;           // start bits, no clock
    int n = (int)uart + (int)i2c + (int)spi;
    if (n != 1) {
        return RF_TRANSPORT_NONE;
    }
    return uart ? RF_TRANSPORT_UART : i2c ? RF_TRANSPORT_I2C : RF_TRANSPORT_SPI;
}

const char *rf_transport_str(rf_transport_t t)
{
    switch (t) {
    case RF_TRANSPORT_UART: return "UART";
    case RF_TRANSPORT_I2C: return "I2C";
    case RF_TRANSPORT_SPI: return "SPI";
    default: return "none";
    }
}
