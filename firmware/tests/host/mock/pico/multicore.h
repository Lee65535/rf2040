/* SPDX-License-Identifier: MIT
 * Host mock of "pico/multicore.h" (docs/m3-design.md §12.2, M3-S1b; fwtest_dispatch): launching core1
 * starts its entry as a pthread; multicore_reset_core1 joins it (the entry must return: the host core1
 * loop ends on its stop flag). Header-only, for the one test that includes it. */
#pragma once
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static pthread_t mock_core1_thread_;
static bool mock_core1_running_;
static void (*mock_core1_entry_)(void);

static void *mock_core1_main_(void *arg)
{
    (void)arg;
    mock_core1_entry_();
    return NULL;
}

static inline void multicore_launch_core1(void (*entry)(void))
{
    mock_core1_entry_ = entry;
    mock_core1_running_ = pthread_create(&mock_core1_thread_, NULL, mock_core1_main_, NULL) == 0;
}

static inline void multicore_launch_core1_with_stack(void (*entry)(void), uint32_t *stack_bottom,
                                                     size_t stack_size_bytes)
{
    (void)stack_bottom;
    (void)stack_size_bytes;
    multicore_launch_core1(entry);
}

static inline void multicore_reset_core1(void)
{
    if (mock_core1_running_) {
        (void)pthread_join(mock_core1_thread_, NULL);
        mock_core1_running_ = false;
    }
}
