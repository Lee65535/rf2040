// SPDX-License-Identifier: MIT
static const uint rf_status_pixel_program = 2;
static inline pio_sm_config rf_status_pixel_program_get_default_config(uint off)
{
    assert(off == 7);
    return (pio_sm_config){0};
}
