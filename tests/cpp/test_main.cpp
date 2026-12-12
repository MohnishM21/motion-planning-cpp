#include <chrono>

#include "check.hpp"

int main() {
    int failed_cases = 0;
    for (const auto& c : check::registry()) {
        const int before = check::failures();
        const auto t0 = std::chrono::steady_clock::now();
        c.fn();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const bool ok = check::failures() == before;
        failed_cases += !ok;
        std::cout << (ok ? "[pass] " : "[FAIL] ") << c.name << " (" << static_cast<int>(ms) << " ms)\n";
    }
    std::cout << check::registry().size() - failed_cases << "/" << check::registry().size() << " tests passed\n";
    return failed_cases == 0 ? 0 : 1;
}
