// Replaces the global allocation functions, then checks the BMS never calls them
// while running. Direct calls to malloc() would not be seen by this test.
#include <cstdio>
#include <cstdlib>
#include <new>

#include "../src/core/bms.hpp"
#include "../src/sim/load.hpp"
#include "../src/sim/sim.hpp"
#include "test.hpp"

static long gAllocations = 0;

static void* countedAlloc(std::size_t size, std::size_t align) {
    ++gAllocations;
    void* p = nullptr;
    if (align < sizeof(void*)) align = sizeof(void*);
    if (posix_memalign(&p, align, size ? size : 1) != 0) std::abort();
    return p;
}
void* operator new(std::size_t n) { return countedAlloc(n, alignof(std::max_align_t)); }
void* operator new[](std::size_t n) { return countedAlloc(n, alignof(std::max_align_t)); }
void* operator new(std::size_t n, std::align_val_t a) { return countedAlloc(n, std::size_t(a)); }
void* operator new[](std::size_t n, std::align_val_t a) { return countedAlloc(n, std::size_t(a)); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }

using namespace bm;

TEST(the_counter_sees_allocations) {
    const long before = gAllocations;
    // Calling the function directly stops the compiler removing an unused new/delete pair.
    ::operator delete(::operator new(8));
    CHECK(gAllocations == before + 1);
}

TEST(running_the_bms_allocates_nothing) {
    static Dbc dbc;
    CHECK(loadDbc("config/pack.dbc", dbc));
    for (int k = 0; k < kScenarioCount; ++k) {  // healthy paths and every fault path
        SimConfig config;
        config.scenario = static_cast<Scenario>(k);
        Simulator sim(dbc, config);
        static Bms bms[kScenarioCount];
        CHECK(bms[k].init(dbc, 0.7, EkfTuning{}));

        const long before = gAllocations;
        for (int n = 0; n < 6000; ++n) {
            sim.step(bms[k].safety().contactorsClosed());
            const FrameBatch batch = sim.sense();
            for (int i = 0; i < batch.count; ++i) bms[k].onFrame(batch.frames[i]);
            bms[k].step();
        }
        for (int n = 0; n < 200; ++n) bms[k].onFrame(CanFrame{});  // overflow path
        bms[k].step();
        bms[k].resetFaults();
        CHECK(gAllocations == before);
        CHECK(bms[k].overflows() > 0);
    }
}

int main() { return test::runAll(); }
