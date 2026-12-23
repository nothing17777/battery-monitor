// Built with ThreadSanitizer: a real producer thread and a real consumer thread.
#include <thread>

#include "../src/core/bms.hpp"
#include "../src/sim/load.hpp"
#include "../src/sim/sim.hpp"
#include "test.hpp"

using namespace bm;

TEST(ring_keeps_order_and_reports_full) {
    SpscRing<int, 4> ring;
    int out = 0;
    CHECK(!ring.pop(out));
    for (int i = 0; i < 4; ++i) CHECK(ring.push(i));
    CHECK(!ring.push(99));
    for (int i = 0; i < 4; ++i) CHECK(ring.pop(out) && out == i);
    CHECK(!ring.pop(out));
}

TEST(two_threads_lose_and_reorder_nothing) {
    struct Item {
        long sequence, check;
    };
    static SpscRing<Item, 64> ring;
    constexpr long total = 500000;
    std::thread producer([] {
        for (long i = 0; i < total;)
            if (ring.push({i, ~i})) ++i;
            else std::this_thread::yield();
    });
    long expected = 0, bad = 0;
    while (expected < total) {
        Item item;
        if (!ring.pop(item)) {
            std::this_thread::yield();
            continue;
        }
        if (item.sequence != expected || item.check != ~expected) ++bad;
        ++expected;
    }
    producer.join();
    CHECK(bad == 0);
}

TEST(bms_accepts_frames_while_stepping) {
    static Dbc dbc;
    CHECK(loadDbc("config/pack.dbc", dbc));
    static Bms bms;
    CHECK(bms.init(dbc, 0.7, EkfTuning{}));
    std::atomic<bool> done{false};
    std::thread receiver([&] {
        Simulator sim(dbc, SimConfig{});
        for (int n = 0; n < 5000; ++n) {
            sim.step(true);
            const FrameBatch batch = sim.sense();
            for (int i = 0; i < batch.count; ++i)
                while (!bms.onFrame(batch.frames[i])) std::this_thread::yield();
        }
        done = true;
    });
    while (!done) bms.step();
    for (int i = 0; i < 4; ++i) bms.step();
    receiver.join();
    // Every frame arrived intact and in order, however the threads interleaved.
    CHECK(bms.link().accepted == 5000u * kTxMessages);
    CHECK(bms.link().crcErrors == 0 && bms.link().lost == 0);
}

int main() { return test::runAll(); }
