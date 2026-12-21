/* Tiện ích chung cho test chạy trên máy tính (gcc, không cần STM32). */
#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static int g_fail, g_checks;

#define CHECK(cond) do { g_checks++; if (!(cond)) { g_fail++; \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { g_checks++; long long _a = (long long)(a), _b = (long long)(b); if (_a != _b) { g_fail++; \
    fprintf(stderr, "FAIL %s:%d: %s = %lld, cần %lld\n", __FILE__, __LINE__, #a, _a, _b); } } while (0)

/* xorshift32: ngẫu nhiên lặp lại được */
static uint32_t g_rng = 0x12345678u;
static inline uint32_t rnd(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5; return g_rng; }
static inline uint32_t rnd_n(uint32_t n) { return n ? rnd() % n : 0u; }

static inline int test_done(const char *name)
{
    printf("%s: %d kiểm tra, %d lỗi\n", name, g_checks, g_fail);
    return g_fail ? 1 : 0;
}

#endif
