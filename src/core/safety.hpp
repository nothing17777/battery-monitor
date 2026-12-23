#pragma once
#include <array>

#include "params.hpp"

namespace bm {

// Fault thresholds. "Steps" are control periods of 0.1 s.
struct Limits {
    double overVolts = 4.25;
    int overVoltsSteps = 5;       // 0.5 s
    double underVolts = 2.80;
    int underVoltsSteps = 10;     // 1 s, to ride through short load spikes
    double overTempC = 60.0;
    int overTempSteps = 20;       // 2 s
    int stuckSamples = 30;        // identical voltage readings in a row (3 s of samples)
    double lowCellVolts = 0.040;  // filtered gap below the median cell
    double lowCellTauS = 20.0;    // low-pass time constant, hides resistance spread
    int lowCellSteps = 50;        // 5 s
    double lowCellMinMedian = 3.50;  // below this the OCV curve is too steep to compare cells
    int timeoutSteps = 5;         // message older than 0.5 s
    int startupSteps = 20;        // 2 s for every message to appear
};

enum class State { Init, Standby, Drive, Charge, Fault };

enum class Fault { OverVoltage, UnderVoltage, OverTemp, StuckSensor, LowCell, CommTimeout };
constexpr int kFaultCount = 6;
constexpr unsigned faultBit(Fault f) { return 1u << static_cast<int>(f); }
const char* faultName(Fault f);
const char* stateName(State s);

enum class Request { None = 0, Drive = 1, Charge = 2 };

// What the monitor sees each step, after the CAN layer has filtered bad frames.
struct Measurements {
    std::array<double, kCells> volts{};
    std::array<double, kCells> temps{};
    std::array<bool, kCells> voltsFresh{};  // a new sample arrived this step
    std::array<bool, kCells> voltsValid{};  // received, and not timed out
    std::array<bool, kCells> tempsValid{};
    bool allSeen = false;   // every message has arrived at least once
    int oldestAge = 0;      // steps since the most overdue message
    Request request = Request::None;
};

// Debounced fault detection with latching, and the pack state machine.
class SafetyMonitor {
public:
    void step(const Measurements& m);
    // Clears latched faults only if nothing is wrong on the latest inputs.
    bool reset();

    State state() const { return state_; }
    unsigned faults() const { return latched_; }
    bool contactorsClosed() const { return state_ == State::Drive || state_ == State::Charge; }
    const Limits& limits() const { return limits_; }

private:
    // True once a condition has held for `needed` consecutive calls.
    struct Debounce {
        int count = 0;
        bool update(bool condition, int needed) {
            count = condition ? (count < needed ? count + 1 : needed) : 0;
            return count == needed;
        }
    };
    struct CellChecks {
        Debounce over, under, hot, low;
        double lastVolts = -1.0;
        int sameCount = 0;
        double gap = 0.0;  // low-passed (cell - median) voltage
    };

    Limits limits_;
    std::array<CellChecks, kCells> cells_{};
    State state_ = State::Init;
    unsigned latched_ = 0;
    unsigned active_ = 0;  // conditions true on the latest step
    int stepsSinceStart_ = 0;
};

}  // namespace bm
