#pragma once
#include <cstdio>

static int g_fails = 0;
#define CHECK(cond, ...)                                                   \
  do {                                                                     \
    const bool ok_ = (cond);                                               \
    std::printf("  [%s] ", ok_ ? "ok" : "FAIL");                           \
    std::printf(__VA_ARGS__);                                              \
    std::printf("\n");                                                     \
    if (!ok_) ++g_fails;                                                   \
  } while (0)
#define CHECK_DONE() (std::printf(g_fails ? "%d check(s) failed\n" : "all checks passed\n", g_fails), g_fails ? 1 : 0)
