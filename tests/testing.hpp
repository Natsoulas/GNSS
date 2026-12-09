#pragma once
// Minimal dependency-free test harness.

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace testing {

struct Test {
  const char* name;
  std::function<void()> fn;
};

inline std::vector<Test>& registry() {
  static std::vector<Test> r;
  return r;
}
inline int& failures() {
  static int f = 0;
  return f;
}

struct Registrar {
  Registrar(const char* name, std::function<void()> fn) { registry().push_back({name, fn}); }
};

}  // namespace testing

#define TEST(name)                                                   \
  static void test_##name();                                         \
  static testing::Registrar registrar_##name(#name, test_##name);    \
  static void test_##name()

#define CHECK(cond)                                                                  \
  do {                                                                               \
    if (!(cond)) {                                                                   \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                 \
      ++testing::failures();                                                         \
    }                                                                                \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                        \
  do {                                                                               \
    const double va_ = (a), vb_ = (b);                                               \
    if (!(std::fabs(va_ - vb_) <= (tol))) {                                          \
      std::printf("  FAIL %s:%d: %s = %.12g vs %s = %.12g (tol %g)\n", __FILE__,     \
                  __LINE__, #a, va_, #b, vb_, static_cast<double>(tol));             \
      ++testing::failures();                                                         \
    }                                                                                \
  } while (0)
