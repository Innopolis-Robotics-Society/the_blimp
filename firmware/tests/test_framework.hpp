#pragma once

// Минимальный тест-фреймворк (без внешних зависимостей).
// Использование:
//   TEST(name) { CHECK(cond); CHECK_NEAR(a, b, eps); }
//   int main() { return testfw::run_all(); }

#include <cmath>
#include <cstdio>
#include <vector>

namespace testfw {

struct Case {
    const char *name;
    void (*fn)();
};

inline std::vector<Case> &registry()
{
    static std::vector<Case> r;
    return r;
}

inline int &failures()
{
    static int f = 0;
    return f;
}

struct Registrar {
    Registrar(const char *name, void (*fn)()) { registry().push_back({name, fn}); }
};

inline int run_all()
{
    for (const auto &c : registry()) {
        std::printf("[ RUN  ] %s\n", c.name);
        const int before = failures();
        c.fn();
        std::printf("[%s] %s\n", failures() == before ? "  OK  " : " FAIL ", c.name);
    }
    std::printf("failed checks: %d\n", failures());
    return failures() == 0 ? 0 : 1;
}

}  // namespace testfw

#define TEST(name)                                             \
    static void test_##name();                                 \
    static ::testfw::Registrar reg_##name{#name, &test_##name}; \
    static void test_##name()

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
            ++::testfw::failures();                                              \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                                     \
    do {                                                                          \
        const double _a = (a), _b = (b);                                          \
        if (std::fabs(_a - _b) > (eps)) {                                         \
            std::printf("  FAIL %s:%d: %s (%f) != %s (%f)\n", __FILE__, __LINE__, \
                        #a, _a, #b, _b);                                          \
            ++::testfw::failures();                                               \
        }                                                                         \
    } while (0)
