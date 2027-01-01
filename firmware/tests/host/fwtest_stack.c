// SPDX-License-Identifier: MIT
/* Host test of src/app/rf_stack.c (docs/m3-design.md §12.3 "Stacks", O-10; M3-S7b, §15.16 D-S7b.3): the
 * paint / high-water readout logic the app runs on both cores, on host memory.
 *  1. region bounds: lo = align32(bottom) + 32 (the SDK MPU guard rounded up), top rounded down to a word,
 *     size, painted bytes, for aligned and unaligned bottoms;
 *  2. the guard is never touched: the 32 guard bytes (and the alignment pad below them) lie on a PROT_NONE
 *     page, so a read or write of them by the painter or the scan kills the test (SIGSEGV);
 *  3. readout: untouched = 0; one changed word at any offset = top - its address; a changed word at lo =
 *     size (the guard reached); pattern-valued words ABOVE a changed word still count as used (the scan
 *     runs up from lo: a top-down scan would stop at the first pattern word and read too low);
 *  4. `limit` inside the region (core0 paints below its live SP): only [lo, limit) painted, the rest reads
 *     as used; limit above top clamps; empty region and core >= 2 record nothing;
 *  5. rf_stack_stats keeps the two cores apart, a never-painted core reads all zero;
 *  6. a real stack: code run on a painted region through ucontext (makecontext / swapcontext) with a frame
 *     of N bytes; the readout is >= N and <= N + 4 KB of call overhead, the high-water stays at the deepest
 *     run after a shallower one, and grows after a deeper one.
 * No sanitizer (ucontext stack switches confuse ASan); plain fwtest flags. */
#define _GNU_SOURCE
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <ucontext.h>
#include <unistd.h>

#include "rf_stack.h"

static int g_fail, g_checks;
#define CHECK(c, ...)                                                    \
    do {                                                                 \
        g_checks++;                                                      \
        if (!(c)) {                                                      \
            g_fail++;                                                    \
            if (g_fail <= 40) {                                          \
                printf("  FAIL %s:%d: ", __FILE__, __LINE__);            \
                printf(__VA_ARGS__);                                     \
                printf("\n");                                            \
            }                                                            \
        }                                                                \
    } while (0)

static long g_page;

/* Two pages: the first PROT_NONE, the second read/write. Returns the start of the second page. */
static uint8_t *guarded_pages(size_t rw_bytes)
{
    size_t rw = (rw_bytes + (size_t)g_page - 1u) / (size_t)g_page * (size_t)g_page;
    uint8_t *m = mmap(NULL, (size_t)g_page + rw, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (m == MAP_FAILED) {
        perror("mmap");
        _exit(2);
    }
    if (mprotect(m, (size_t)g_page, PROT_NONE) != 0) {
        perror("mprotect");
        _exit(2);
    }
    return m + g_page;
}

static void test_bounds_and_guard(void)
{
    /* bottom 32-aligned: the guard is [bottom, bottom + 32) */
    uint8_t *rw = guarded_pages(8192);
    uintptr_t bottom = (uintptr_t)rw - 32u;              /* guard = the last 32 B of the PROT_NONE page */
    uintptr_t top = (uintptr_t)rw + 4096u;
    uint32_t n = rf_stack_paint_core(0u, bottom, top, top);
    CHECK(n == 4096u, "aligned: painted %u, want 4096", n);
    rf_stack_stats_t st;
    rf_stack_stats(&st);
    CHECK(st.core[0].lo == (uintptr_t)rw && st.core[0].top == top,
          "aligned: lo/top 0x%lx/0x%lx", (unsigned long)st.core[0].lo, (unsigned long)st.core[0].top);
    CHECK(st.core[0].size == 4096u && st.core[0].painted == 4096u && st.core[0].used == 0u,
          "aligned: size %u painted %u used %u", st.core[0].size, st.core[0].painted, st.core[0].used);
    for (uint32_t i = 0; i < 4096u; i += 4u) {
        uint32_t w;
        memcpy(&w, rw + i, 4);
        if (w != RF_STACK_PAINT_WORD) {
            CHECK(0, "aligned: word at +%u not painted (0x%08x)", i, w);
            break;
        }
    }

    /* bottom unaligned (the SDK rounds the guard UP): bottom = rw - 32 - 27 -> align32 = rw - 32 */
    uintptr_t b2 = (uintptr_t)rw - 32u - 27u;
    n = rf_stack_paint_core(1u, b2, top, top);
    rf_stack_stats(&st);
    CHECK(n == 4096u && st.core[1].lo == (uintptr_t)rw, "unaligned: painted %u lo 0x%lx (want 0x%lx)",
          n, (unsigned long)st.core[1].lo, (unsigned long)(uintptr_t)rw);
    /* bottom = rw - 31: align32 rounds up to rw, guard [rw, rw+32), lo = rw + 32 */
    uintptr_t b3 = (uintptr_t)rw - 31u;
    n = rf_stack_paint_core(1u, b3, top, top);
    rf_stack_stats(&st);
    CHECK(n == 4096u - 32u && st.core[1].lo == (uintptr_t)rw + 32u && st.core[1].size == 4064u,
          "bottom-31: painted %u lo 0x%lx size %u", n, (unsigned long)st.core[1].lo, st.core[1].size);
    /* top not word-aligned: rounded down */
    n = rf_stack_paint_core(1u, bottom, top + 3u, top + 3u);
    rf_stack_stats(&st);
    CHECK(n == 4096u && st.core[1].top == top, "top+3: painted %u top 0x%lx", n, (unsigned long)st.core[1].top);
}

static void test_readout(void)
{
    uint8_t *rw = guarded_pages(8192);
    uintptr_t bottom = (uintptr_t)rw - 32u, top = (uintptr_t)rw + 8192u;
    rf_stack_stats_t st;
    (void)rf_stack_paint_core(1u, bottom, top, top);
    rf_stack_stats(&st);
    CHECK(st.core[1].used == 0u, "untouched: used %u", st.core[1].used);
    /* one changed word, several depths: used = top - address */
    const uint32_t offs[] = { 4u, 8u, 100u, 1024u, 4096u, 8188u };
    for (unsigned k = 0; k < sizeof offs / sizeof offs[0]; k++) {
        (void)rf_stack_paint_core(1u, bottom, top, top);
        uint32_t *w = (uint32_t *)(top - (offs[k] & ~3u));
        *w = 0u;
        rf_stack_stats(&st);
        CHECK(st.core[1].used == (offs[k] & ~3u), "depth %u: used %u", offs[k], st.core[1].used);
    }
    /* the word at lo changed: the whole region used (the guard was reached) */
    (void)rf_stack_paint_core(1u, bottom, top, top);
    *(uint32_t *)(uintptr_t)rw = 1u;
    rf_stack_stats(&st);
    CHECK(st.core[1].used == st.core[1].size && st.core[1].size == 8192u, "full: used %u size %u",
          st.core[1].used, st.core[1].size);
    /* a deep word changed, pattern-valued words between it and the top: still used */
    (void)rf_stack_paint_core(1u, bottom, top, top);
    *(uint32_t *)(top - 3000u) = 0x12345678u;            /* the deepest write */
    rf_stack_stats(&st);
    CHECK(st.core[1].used == 3000u, "deep word below pattern words: used %u (want 3000)", st.core[1].used);
    CHECK(rf_stack_used_bytes(top - 3000u, top) == 3000u && rf_stack_used_bytes(top - 2996u, top) == 0u,
          "rf_stack_used_bytes direct");
    /* a byte change (sub-word store) counts */
    (void)rf_stack_paint_core(1u, bottom, top, top);
    *(volatile uint8_t *)(top - 501u) = 0u;              /* in the word at top - 504 */
    rf_stack_stats(&st);
    CHECK(st.core[1].used == 504u, "byte store: used %u (want 504)", st.core[1].used);
}

static void test_limit_and_empty(void)
{
    uint8_t *rw = guarded_pages(4096);
    uintptr_t bottom = (uintptr_t)rw - 32u, top = (uintptr_t)rw + 4096u;
    rf_stack_stats_t st;
    memset(rw, 0xEE, 4096);
    uint32_t n = rf_stack_paint_core(0u, bottom, top, top - 1000u + 3u);   /* limit rounded down: top - 1000 */
    rf_stack_stats(&st);
    CHECK(n == 3096u && st.core[0].painted == 3096u, "limit: painted %u", n);
    CHECK(st.core[0].used == 1000u, "limit: the unpainted top reads as used: %u (want 1000)", st.core[0].used);
    CHECK(*(uint32_t *)(top - 1000u) == 0xEEEEEEEEu, "limit: word at the limit not written");
    n = rf_stack_paint_core(0u, bottom, top, top + 4096u);                 /* limit above top: clamped */
    CHECK(n == 4096u && *(uint32_t *)(top - 4u) == RF_STACK_PAINT_WORD, "limit above top: painted %u", n);
    /* limit below lo: nothing painted, everything reads as used */
    memset(rw, 0xEE, 4096);
    n = rf_stack_paint_core(0u, bottom, top, (uintptr_t)rw - 64u);
    rf_stack_stats(&st);
    CHECK(n == 0u && st.core[0].used == 4096u, "limit below lo: painted %u used %u", n, st.core[0].used);
    /* empty region (top <= lo) and an out-of-range core: nothing recorded, previous record kept */
    n = rf_stack_paint_core(0u, bottom, (uintptr_t)rw, (uintptr_t)rw);
    rf_stack_stats(&st);
    CHECK(n == 0u && st.core[0].size == 4096u, "empty region: painted %u, record size %u", n, st.core[0].size);
    n = rf_stack_paint_core(2u, bottom, top, top);
    CHECK(n == 0u, "core 2: painted %u", n);
}

/* ---- 6. a real stack (ucontext) ---- */
static ucontext_t g_main_uc, g_run_uc;
static volatile uint32_t g_depth_bytes;
static volatile uint32_t g_sink;

static void __attribute__((noinline)) use_frame(void)
{
    volatile uint8_t buf[g_depth_bytes];                /* VLA: the frame is the requested size */
    for (uint32_t i = 0; i < g_depth_bytes; i += 16u) {
        buf[i] = (uint8_t)i;
    }
    buf[g_depth_bytes - 1u] = 1u;
    g_sink += buf[0];
}

static void run_entry(void)
{
    use_frame();
}

static uint32_t run_on(uintptr_t lo_pages, size_t bytes, uint32_t depth)
{
    g_depth_bytes = depth;
    getcontext(&g_run_uc);
    g_run_uc.uc_stack.ss_sp = (void *)lo_pages;
    g_run_uc.uc_stack.ss_size = bytes;
    g_run_uc.uc_link = &g_main_uc;
    makecontext(&g_run_uc, run_entry, 0);
    swapcontext(&g_main_uc, &g_run_uc);
    rf_stack_stats_t st;
    rf_stack_stats(&st);
    return st.core[1].used;
}

static void test_real_stack(void)
{
    const size_t bytes = 64u * 1024u;
    uint8_t *rw = guarded_pages(bytes);
    uintptr_t bottom = (uintptr_t)rw - 32u, top = (uintptr_t)rw + bytes;
    (void)rf_stack_paint_core(1u, bottom, top, top);
    uint32_t u1 = run_on((uintptr_t)rw, bytes, 3000u);
    CHECK(u1 >= 3000u && u1 <= 3000u + 4096u, "real stack 3000 B: high-water %u", u1);
    uint32_t u2 = run_on((uintptr_t)rw, bytes, 1000u);
    CHECK(u2 == u1, "shallower run keeps the high-water: %u (was %u)", u2, u1);
    uint32_t u3 = run_on((uintptr_t)rw, bytes, 20000u);
    CHECK(u3 >= 20000u && u3 <= 20000u + 4096u && u3 > u1, "deeper run: high-water %u", u3);
    (void)rf_stack_paint_core(1u, bottom, top, top);    /* repaint: back to the new run only */
    uint32_t u4 = run_on((uintptr_t)rw, bytes, 1000u);
    CHECK(u4 >= 1000u && u4 < u1, "after a repaint: high-water %u", u4);
    printf("  real stack: 3000 B frame -> %u, 20000 B -> %u, 1000 B (repainted) -> %u\n", u1, u3, u4);
}

static void test_cores_apart(void)
{
    uint8_t *a = guarded_pages(4096), *b = guarded_pages(8192);
    rf_stack_stats_t st;
    (void)rf_stack_paint_core(0u, (uintptr_t)a - 32u, (uintptr_t)a + 4096u, (uintptr_t)a + 4096u);
    (void)rf_stack_paint_core(1u, (uintptr_t)b - 32u, (uintptr_t)b + 8192u, (uintptr_t)b + 8192u);
    *(uint32_t *)(a + 4096u - 200u) = 0u;
    *(uint32_t *)(b + 8192u - 1600u) = 0u;
    rf_stack_stats(&st);
    CHECK(st.core[0].used == 200u && st.core[0].size == 4096u, "core0: used %u size %u", st.core[0].used,
          st.core[0].size);
    CHECK(st.core[1].used == 1600u && st.core[1].size == 8192u, "core1: used %u size %u", st.core[1].used,
          st.core[1].size);
}

int main(void)
{
    g_page = sysconf(_SC_PAGESIZE);
    if (g_page < 4096) {
        g_page = 4096;
    }
    rf_stack_stats_t st;
    rf_stack_stats(&st);                                 /* before any paint: all zero */
    CHECK(st.core[0].size == 0u && st.core[0].used == 0u && st.core[1].size == 0u && st.core[1].used == 0u,
          "never painted: not all zero");
    test_bounds_and_guard();
    test_readout();
    test_limit_and_empty();
    test_cores_apart();
    test_real_stack();
    printf("fwtest_stack: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
