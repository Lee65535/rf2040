/* SPDX-License-Identifier: MIT
 * Host mock of "pico/flash.h" (docs/m3-design.md §12.2). Header-only.
 *   Default (fwtest_dispatch, fwtest_store, M3-S1b): flash_safe_execute calls the callback; "core1
 *   parked" is a flag that is true while it runs; mock_flash_enter_fail = n makes the next n calls fail
 *   before the callback (a lockout timeout, PICO_ERROR_TIMEOUT).
 *   MOCK_FLASH_HELPER (fwtest_flash_park, M3-S2): the SDK's own sequence over get_flash_safety_helper()
 *   (pico_flash/flash.c: enter_safe_zone_timeout_ms, the callback, exit_safe_zone_timeout_ms), so the
 *   rf2040 override (src/store/rf_flash_park.c) runs exactly as on the target. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifndef PICO_OK
#define PICO_OK 0
#endif
#ifndef PICO_ERROR_TIMEOUT
#define PICO_ERROR_TIMEOUT (-1)
#endif
#ifndef PICO_ERROR_NOT_PERMITTED
#define PICO_ERROR_NOT_PERMITTED (-4)
#endif

typedef struct {
    bool (*core_init_deinit)(bool init);
    int (*enter_safe_zone_timeout_ms)(uint32_t timeout_ms);
    int (*exit_safe_zone_timeout_ms)(uint32_t timeout_ms);
} flash_safety_helper_t;
flash_safety_helper_t *get_flash_safety_helper(void);

/* weak definitions: one object per program, shared by every translation unit that includes this mock
 * (the firmware file calling flash_safe_execute and the test reading the counters) */
__attribute__((weak)) volatile bool mock_flash_parked;     /* true while a flash_safe_execute callback runs */
__attribute__((weak)) unsigned mock_flash_safe_calls;
__attribute__((weak)) unsigned mock_flash_enter_fail;      /* the next n calls fail before the callback */
__attribute__((weak)) bool mock_flash_core_init_done;

#if defined(MOCK_FLASH_HELPER)
static inline bool flash_safe_execute_core_init(void)
{
    flash_safety_helper_t *h = get_flash_safety_helper();
    mock_flash_core_init_done = true;
    return h ? h->core_init_deinit(true) : false;
}

static inline int flash_safe_execute(void (*func)(void *), void *param, uint32_t enter_exit_timeout_ms)
{
    flash_safety_helper_t *h = get_flash_safety_helper();
    mock_flash_safe_calls++;
    if (!h) return PICO_ERROR_NOT_PERMITTED;
    int rc = h->enter_safe_zone_timeout_ms(enter_exit_timeout_ms);
    if (!rc) {
        mock_flash_parked = true;
        func(param);
        mock_flash_parked = false;
        rc = h->exit_safe_zone_timeout_ms(enter_exit_timeout_ms);
    }
    return rc;
}
#else
static inline bool flash_safe_execute_core_init(void)
{
    mock_flash_core_init_done = true;
    return true;
}

static inline int flash_safe_execute(void (*func)(void *), void *param, uint32_t enter_exit_timeout_ms)
{
    (void)enter_exit_timeout_ms;
    mock_flash_safe_calls++;
    if (mock_flash_enter_fail != 0u) {
        mock_flash_enter_fail--;
        return PICO_ERROR_TIMEOUT;
    }
    mock_flash_parked = true;
    func(param);
    mock_flash_parked = false;
    return PICO_OK;
}
#endif
