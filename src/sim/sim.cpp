#include "sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace bm {
namespace {

constexpr double kAmbientC = 25.0;
constexpr double kHeatCapacity = 900.0;  // J/K per cell
constexpr double kThermalOhm = 1.5;      // K/W from cell to ambient
constexpr double kVoltNoise = 0.002;     // V, standard deviation
constexpr double kTempNoise = 0.3;       // degC
constexpr double kCurrentNoise = 0.5;    // A
constexpr double kMaxBias = 1.0;         // A, constant per run, unknown to the BMS
constexpr double kHeaterWatts = 120.0;   // over-temperature fault

}  // namespace

std::uint64_t Rng::next() {  // SplitMix64
    std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

double Rng::uniform(double lo, double hi) {
    return lo + (hi - lo) * (static_cast<double>(next() >> 11) * 0x1.0p-53);
}

double Rng::normal(double sigma) {  // Box-Muller
    const double u = 1.0 - uniform(0.0, 1.0);
    const double v = uniform(0.0, 1.0);
    return sigma * std::sqrt(-2.0 * std::log(u)) * std::cos(6.283185307179586 * v);
}

const char* scenarioName(Scenario s) {
    constexpr const char* names[kScenarioCount] = {
        "nominal",      "noisy_link",     "over_voltage", "under_voltage",  "over_temperature",
        "stuck_sensor", "internal_short", "lost_message", "corrupt_message"};
    return names[static_cast<int>(s)];
}

Simulator::Simulator(const Dbc& dbc, const SimConfig& config)
    : dbc_(dbc), config_(config), rng_(config.seed) {
    const bool charging = config.scenario == Scenario::OverVoltage;
    const bool emptying = config.scenario == Scenario::UnderVoltage;
    double start = rng_.uniform(0.55, 0.90);
    if (charging) start = 0.90;
    if (emptying) start = 0.09;
    if (config.startSoc >= 0.0) start = config.startSoc;

    faultCell_ = static_cast<int>(rng_.uniform(0.0, kCells));
    faultMessage_ = static_cast<int>(rng_.uniform(0.0, kTxMessages));
    injectTime_ = rng_.uniform(120.0, 180.0);
    currentBias_ = rng_.uniform(-kMaxBias, kMaxBias);

    for (int i = 0; i < kCells; ++i) {
        Cell& c = cells_[i];
        c.capacityAh = kCapacityAh * rng_.uniform(0.97, 1.03);
        c.r0 = kR0 * rng_.uniform(0.90, 1.10);
        c.r1 = kR1 * rng_.uniform(0.90, 1.10);
        c.c1 = kC1 * rng_.uniform(0.90, 1.10);
        c.soc = start + rng_.uniform(-0.01, 0.01);
        if (config.mismatch) {  // an aged pack the estimator was never told about
            c.capacityAh *= 0.90;
            c.r0 *= 1.4;
            c.r1 *= 1.5;
            c.c1 *= 0.6;
        }
        // One cell starts ahead or behind, so it reaches the limit first.
        if (i == faultCell_ && charging) c.soc += 0.07;
        if (i == faultCell_ && emptying) c.soc -= 0.06;
        initialSocMean_ += c.soc / kCells;
        c.volts = ocv(c.soc);
    }
}

double Simulator::demandCurrent() {
    if (config_.scenario == Scenario::OverVoltage) return -25.0;  // charger that will not stop
    if (time_ >= segmentEnd_) {  // synthetic drive cycle: random segments
        segmentEnd_ = time_ + rng_.uniform(5.0, 40.0);
        const double pick = rng_.uniform(0.0, 1.0);
        if (pick < 0.15) segmentAmps_ = 1.0;                                  // stopped
        else if (pick < 0.55) segmentAmps_ = rng_.uniform(15.0, 50.0);        // cruise
        else if (pick < 0.80) segmentAmps_ = rng_.uniform(60.0, 150.0);       // accelerate
        else segmentAmps_ = rng_.uniform(-60.0, -15.0);                       // regenerate
    }
    // No regeneration into a nearly full pack.
    double highest = 0.0;
    for (const Cell& c : cells_) highest = std::max(highest, c.soc);
    return highest > 0.85 ? std::max(segmentAmps_, 0.0) : segmentAmps_;
}

void Simulator::step(bool contactorsClosed) {
    time_ += kDt;
    const double demand = demandCurrent();
    demand_ += (kDt / 0.5) * (demand - demand_);  // current cannot jump instantly
    current_ = contactorsClosed ? demand_ : 0.0;

    for (int i = 0; i < kCells; ++i) {
        Cell& c = cells_[i];
        const bool shorted = i == faultCell_ && active(Scenario::InternalShort);
        const double leak = shorted ? c.volts / config_.shortOhms : 0.0;
        const double amps = current_ + leak;  // the cell also feeds its own short

        const double charge = amps * kDt / (3600.0 * c.capacityAh);
        c.soc -= charge;
        const double a = std::exp(-kDt / (c.r1 * c.c1));
        c.v1 = a * c.v1 + c.r1 * (1.0 - a) * amps;
        if (config_.mismatch && amps != 0.0) {  // hysteresis, absent from the estimator
            const double target = amps > 0.0 ? -0.015 : 0.015;
            c.hysteresis += std::min(1.0, std::fabs(charge) / 0.02) * (target - c.hysteresis);
        }
        c.volts = ocv(c.soc) + c.hysteresis - c.v1 - c.r0 * amps;

        double watts = amps * amps * c.r0 + c.v1 * c.v1 / c.r1 + leak * c.volts;
        if (i == faultCell_ && active(Scenario::OverTemp)) watts += kHeaterWatts;
        c.temp += kDt * (watts - (c.temp - kAmbientC) / kThermalOhm) / kHeatCapacity;
    }
}

FrameBatch Simulator::sense() {
    std::array<double, kCells> volts{};
    for (int i = 0; i < kCells; ++i) volts[i] = cells_[i].volts + rng_.normal(kVoltNoise);
    if (active(Scenario::StuckSensor)) {
        if (!stuckCaptured_) stuckVolts_ = volts[faultCell_];
        stuckCaptured_ = true;
        volts[faultCell_] = stuckVolts_;
    }

    FrameBatch batch;
    for (int m = 0; m < kTxMessages; ++m) {
        char name[kNameSize];
        if (m == 0) std::snprintf(name, sizeof name, "PackStatus");
        else if (m <= 4) std::snprintf(name, sizeof name, "CellVolt%d", m);
        else std::snprintf(name, sizeof name, "CellTemp%d", m - 4);
        const Message* message = dbc_.find(name);
        if (!message) continue;

        CanFrame frame;
        frame.id = message->id;
        for (int s = 0; s < message->signalCount; ++s) {
            const Signal& signal = message->signals[s];
            double value = 0.0;
            if (m == 0) {
                if (signal.name[0] == 'C')
                    value = current_ + currentBias_ + rng_.normal(kCurrentNoise);
                else
                    value = config_.scenario == Scenario::OverVoltage ? 2.0 : 1.0;
            } else if (m <= 4) {
                value = volts[(m - 1) * 3 + s];
            } else {
                value = cells_[(m - 5) * 6 + s].temp + rng_.normal(kTempNoise);
            }
            encode(frame, signal, value);
        }
        seal(frame, counters_[m]++);

        const bool noisy = config_.scenario == Scenario::NoisyLink;
        const bool target = m == faultMessage_;
        if ((noisy && rng_.chance(0.01)) || (target && active(Scenario::LostMessage))) {
            ++dropped_;
            continue;
        }
        if ((noisy && rng_.chance(0.01)) || (target && active(Scenario::CorruptMessage))) {
            const int bit = static_cast<int>(rng_.uniform(0.0, 64.0));
            frame.data[bit / 8] ^= static_cast<std::uint8_t>(1u << (bit % 8));
            ++corrupted_;
        }
        batch.frames[batch.count++] = frame;
    }
    return batch;
}

}  // namespace bm
