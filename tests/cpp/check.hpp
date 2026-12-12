#pragma once
// A very small test harness: TEST registers a function, CHECK records failures.

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace check {
struct Case {
    std::string name;
    std::function<void()> fn;
};
inline std::vector<Case>& registry() {
    static std::vector<Case> r;
    return r;
}
inline int& failures() {
    static int f = 0;
    return f;
}
struct Register {
    Register(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};
}  // namespace check

#define CHECK_CAT2(a, b) a##b
#define CHECK_CAT(a, b) CHECK_CAT2(a, b)
#define TEST(name)                                                    \
    static void name();                                               \
    static check::Register CHECK_CAT(reg_, name)(#name, name);       \
    static void name()
#define CHECK(cond)                                                                        \
    do {                                                                                   \
        if (!(cond)) {                                                                     \
            ++check::failures();                                                           \
            std::cerr << "  " << __FILE__ << ":" << __LINE__ << ": CHECK(" #cond ") failed\n"; \
        }                                                                                  \
    } while (0)
#define CHECK_NEAR(a, b, tol)                                                                               \
    do {                                                                                                    \
        const double va_ = (a), vb_ = (b);                                                                  \
        if (!(std::abs(va_ - vb_) <= (tol))) {                                                              \
            ++check::failures();                                                                            \
            std::cerr << "  " << __FILE__ << ":" << __LINE__ << ": " #a " = " << va_ << ", " #b " = " << vb_ \
                      << "\n";                                                                              \
        }                                                                                                   \
    } while (0)
