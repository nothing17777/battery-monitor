#pragma once
#include <cstdio>

// A test is a function registered by TEST(name); CHECK records failures and carries on.
namespace test {

struct Case {
    const char* name;
    void (*body)();
    Case* next;
};
inline Case*& head() {
    static Case* first = nullptr;
    return first;
}
inline int failures = 0;

struct Register {
    Register(Case* c) {
        c->next = head();
        head() = c;
    }
};

inline int runAll() {
    int count = 0;
    for (Case* c = head(); c; c = c->next, ++count) {
        const int before = failures;
        c->body();
        std::printf("%s %s\n", failures == before ? "ok  " : "FAIL", c->name);
    }
    std::printf("%d tests, %d failed checks\n", count, failures);
    return failures == 0 && count > 0 ? 0 : 1;
}

}  // namespace test

#define TEST(name)                                                  \
    static void name();                                             \
    static test::Case name##_case{#name, name, nullptr};            \
    static const test::Register name##_register{&name##_case};      \
    static void name()

#define CHECK(condition)                                                        \
    do {                                                                        \
        if (!(condition)) {                                                     \
            std::printf("  %s:%d: CHECK(%s)\n", __FILE__, __LINE__, #condition); \
            ++test::failures;                                                   \
        }                                                                       \
    } while (0)
