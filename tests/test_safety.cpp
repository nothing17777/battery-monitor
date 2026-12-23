#include "../src/core/safety.hpp"
#include "../src/sim/load.hpp"
#include "../src/sim/run.hpp"
#include "test.hpp"

using namespace bm;

static Measurements healthy(int sample) {
    Measurements m;
    for (int i = 0; i < kCells; ++i) {
        m.volts[i] = 3.7 + 0.0001 * (sample % 2);  // a live sensor never repeats for long
        m.temps[i] = 25.0;
        m.voltsFresh[i] = m.voltsValid[i] = m.tempsValid[i] = true;
    }
    m.allSeen = true;
    return m;
}

static void feed(SafetyMonitor& s, Measurements (*make)(int), int steps) {
    for (int n = 0; n < steps; ++n) s.step(make(n));
}

static Measurements driving(int n) {
    Measurements m = healthy(n);
    m.request = Request::Drive;
    return m;
}
static Measurements charging(int n) {
    Measurements m = healthy(n);
    m.request = Request::Charge;
    return m;
}
static Measurements overVolt(int n) {
    Measurements m = driving(n);
    m.volts[3] = 4.30 + 0.0001 * (n % 2);
    return m;
}

TEST(states_follow_the_request_through_standby) {
    SafetyMonitor s;
    CHECK(s.state() == State::Init && !s.contactorsClosed());
    feed(s, healthy, 1);
    CHECK(s.state() == State::Standby && !s.contactorsClosed());
    feed(s, driving, 1);
    CHECK(s.state() == State::Drive && s.contactorsClosed());
    feed(s, charging, 1);
    CHECK(s.state() == State::Standby);  // never straight from drive to charge
    feed(s, charging, 1);
    CHECK(s.state() == State::Charge && s.contactorsClosed());
}

TEST(a_fault_needs_to_persist_then_latches) {
    SafetyMonitor s;
    feed(s, driving, 3);
    feed(s, overVolt, s.limits().overVoltsSteps - 1);
    feed(s, driving, 1);  // the condition cleared one step early
    CHECK(s.faults() == 0);
    feed(s, overVolt, s.limits().overVoltsSteps);
    CHECK(s.faults() == faultBit(Fault::OverVoltage));
    CHECK(s.state() == State::Fault && !s.contactorsClosed());
    CHECK(!s.reset());  // still over voltage
    feed(s, driving, 50);
    CHECK(s.state() == State::Fault);  // latched
    CHECK(s.reset());
    CHECK(s.state() == State::Init && s.faults() == 0);
}

TEST(silence_after_startup_is_a_comm_fault) {
    SafetyMonitor s;
    Measurements nothing;
    for (int n = 0; n < s.limits().startupSteps - 1; ++n) s.step(nothing);
    CHECK(s.faults() == 0 && s.state() == State::Init);
    s.step(nothing);
    CHECK(s.faults() == faultBit(Fault::CommTimeout));
}

TEST(each_injected_fault_is_detected) {
    Dbc dbc;
    CHECK(loadDbc("config/pack.dbc", dbc));
    for (int k = 0; k < kScenarioCount; ++k) {
        RunConfig c;
        c.sim.scenario = static_cast<Scenario>(k);
        Fault expected{};
        if (!expectedFault(c.sim.scenario, expected)) continue;
        c.sim.seed = 3;
        const RunResult r = run(dbc, c);
        CHECK(r.faults & faultBit(expected));
    }
}

TEST(a_lossy_link_alone_raises_nothing) {
    Dbc dbc;
    CHECK(loadDbc("config/pack.dbc", dbc));
    RunConfig c;
    c.sim.scenario = Scenario::NoisyLink;
    c.seconds = 1800;
    const RunResult r = run(dbc, c);
    CHECK(r.faults == 0);
    CHECK(r.corrupted > 100 && r.link.crcErrors == static_cast<unsigned>(r.corrupted));
    CHECK(r.link.lost <= static_cast<unsigned>(r.dropped + r.corrupted));
    CHECK(r.link.lost + 10 >= static_cast<unsigned>(r.dropped + r.corrupted));
}
