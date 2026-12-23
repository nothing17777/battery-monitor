#pragma once
#include <array>
#include <cstdint>

#include "../core/can.hpp"
#include "../core/dbc.hpp"
#include "../core/params.hpp"
#include "../core/safety.hpp"

// The simulated world: cells, drive cycle, sensors, CAN link and injected faults.
// All parameters are synthetic.
namespace bm {

// Our own generator, so a seed means the same run with any standard library.
class Rng {
public:
    explicit Rng(std::uint64_t seed) : state_(seed) {}
    double uniform(double lo, double hi);
    double normal(double sigma);
    bool chance(double p) { return uniform(0.0, 1.0) < p; }

private:
    std::uint64_t next();
    std::uint64_t state_;
};

enum class Scenario {
    Nominal,
    NoisyLink,
    OverVoltage,
    UnderVoltage,
    OverTemp,
    StuckSensor,
    InternalShort,
    LostMessage,
    CorruptMessage,
};
constexpr int kScenarioCount = 9;
const char* scenarioName(Scenario s);

struct SimConfig {
    Scenario scenario = Scenario::Nominal;
    std::uint64_t seed = 1;
    bool mismatch = false;    // make the cells disagree with the estimator's model
    double startSoc = -1.0;   // negative: pick from the seed
    double shortOhms = 0.2;   // internal short resistance
};

struct Cell {
    double capacityAh, r0, r1, c1;
    double soc, v1 = 0.0, hysteresis = 0.0;
    double temp = 25.0;
    double volts = 0.0;
};

constexpr int kTxMessages = 7;

struct FrameBatch {
    std::array<CanFrame, kTxMessages> frames{};
    int count = 0;
};

class Simulator {
public:
    // dbc must outlive the simulator.
    Simulator(const Dbc& dbc, const SimConfig& config);

    // Advance one control period. No current flows with the contactors open.
    void step(bool contactorsClosed);
    // Sensor readings of the current state, as the CAN frames that survive the link.
    FrameBatch sense();

    double time() const { return time_; }
    double current() const { return current_; }
    const Cell& cell(int i) const { return cells_[i]; }
    double initialSocMean() const { return initialSocMean_; }
    int faultCell() const { return faultCell_; }
    double injectTime() const { return injectTime_; }
    bool injected() const { return time_ >= injectTime_; }
    int framesDropped() const { return dropped_; }
    int framesCorrupted() const { return corrupted_; }

private:
    double demandCurrent();
    bool active(Scenario s) const { return config_.scenario == s && injected(); }

    const Dbc& dbc_;
    SimConfig config_;
    Rng rng_;
    std::array<Cell, kCells> cells_{};
    double time_ = 0.0;
    double current_ = 0.0;
    double currentBias_ = 0.0;
    double initialSocMean_ = 0.0;
    double segmentEnd_ = 0.0;
    double segmentAmps_ = 0.0;
    double demand_ = 0.0;
    double injectTime_ = 0.0;
    double stuckVolts_ = 0.0;
    bool stuckCaptured_ = false;
    int faultCell_ = 0;
    int faultMessage_ = 0;
    int dropped_ = 0;
    int corrupted_ = 0;
    std::array<unsigned, kTxMessages> counters_{};
};

}  // namespace bm
