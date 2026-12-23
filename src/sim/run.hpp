#pragma once
#include <array>
#include <cmath>

#include "../core/bms.hpp"
#include "sim.hpp"

// Closes the loop between the simulator and the BMS, and scores the result
// against ground truth.
namespace bm {

struct RunConfig {
    SimConfig sim;
    double seconds = 900.0;
    double guessError = 0.0;  // added to the true initial SoC handed to the estimators
    EkfTuning tuning;
};

// Running sum of squared errors.
struct ErrorStat {
    double sumSquares = 0.0;
    double worst = 0.0;
    long count = 0;
    void add(double e) {
        sumSquares += e * e;
        if (std::fabs(e) > worst) worst = std::fabs(e);
        ++count;
    }
    void merge(const ErrorStat& o) {
        sumSquares += o.sumSquares;
        if (o.worst > worst) worst = o.worst;
        count += o.count;
    }
    double rmse() const { return count ? std::sqrt(sumSquares / static_cast<double>(count)) : 0.0; }
};

struct RunResult {
    ErrorStat ekf, coulomb;          // all cells, every step
    ErrorStat ekfLate, coulombLate;  // after the first 5 minutes
    std::array<double, kFaultCount> raisedAt{};  // seconds, negative if never
    double onset = -1.0;                         // when the fault became true
    double limitCrossedAt = -1.0;  // first time any cell truly broke a voltage or heat limit
    LinkStats link;
    int dropped = 0;
    int corrupted = 0;
    unsigned faults = 0;
};

// The one fault each scenario is meant to raise; false for fault-free scenarios.
inline bool expectedFault(Scenario s, Fault& fault) {
    switch (s) {
        case Scenario::OverVoltage: fault = Fault::OverVoltage; return true;
        case Scenario::UnderVoltage: fault = Fault::UnderVoltage; return true;
        case Scenario::OverTemp: fault = Fault::OverTemp; return true;
        case Scenario::StuckSensor: fault = Fault::StuckSensor; return true;
        case Scenario::InternalShort: fault = Fault::LowCell; return true;
        case Scenario::LostMessage:
        case Scenario::CorruptMessage: fault = Fault::CommTimeout; return true;
        default: return false;
    }
}

// onStep is called after every control step with (simulator, bms).
template <typename OnStep>
RunResult run(const Dbc& dbc, const RunConfig& config, OnStep&& onStep) {
    RunResult result;
    result.raisedAt.fill(-1.0);
    Simulator sim(dbc, config.sim);
    Bms bms;
    if (!bms.init(dbc, sim.initialSocMean() + config.guessError, config.tuning)) return result;

    const Limits limits = bms.safety().limits();
    const long steps = std::lround(config.seconds / kDt);
    for (long n = 0; n < steps; ++n) {
        sim.step(bms.safety().contactorsClosed());
        const FrameBatch batch = sim.sense();
        for (int i = 0; i < batch.count; ++i) bms.onFrame(batch.frames[i]);
        bms.step();

        for (int f = 0; f < kFaultCount; ++f)
            if (result.raisedAt[f] < 0.0 && (bms.safety().faults() & (1u << f)))
                result.raisedAt[f] = sim.time();

        for (int i = 0; i < kCells; ++i) {
            const Cell& c = sim.cell(i);
            if (result.limitCrossedAt < 0.0 &&
                (c.volts > limits.overVolts || c.volts < limits.underVolts ||
                 c.temp > limits.overTempC))
                result.limitCrossedAt = sim.time();
            const double ekfError = bms.ekfSoc(i) - c.soc;
            const double ccError = bms.coulombSoc(i) - c.soc;
            result.ekf.add(ekfError);
            result.coulomb.add(ccError);
            if (sim.time() > 300.0) {
                result.ekfLate.add(ekfError);
                result.coulombLate.add(ccError);
            }
        }

        // Onset from ground truth; for sensor and link faults, the injection time.
        if (result.onset < 0.0) {
            const Cell& c = sim.cell(sim.faultCell());
            bool now = false;
            switch (config.sim.scenario) {
                case Scenario::OverVoltage: now = c.volts > limits.overVolts; break;
                case Scenario::UnderVoltage: now = c.volts < limits.underVolts; break;
                case Scenario::OverTemp: now = c.temp > limits.overTempC; break;
                case Scenario::Nominal:
                case Scenario::NoisyLink: break;
                default: now = sim.injected(); break;
            }
            if (now) result.onset = sim.time();
        }
        onStep(sim, bms);
    }
    result.link = bms.link();
    result.dropped = sim.framesDropped();
    result.corrupted = sim.framesCorrupted();
    result.faults = bms.safety().faults();
    return result;
}

inline RunResult run(const Dbc& dbc, const RunConfig& config) {
    return run(dbc, config, [](const Simulator&, const Bms&) {});
}

}  // namespace bm
