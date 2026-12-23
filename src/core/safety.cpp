#include "safety.hpp"

#include <algorithm>

namespace bm {

const char* faultName(Fault f) {
    constexpr const char* names[kFaultCount] = {"over_voltage", "under_voltage", "over_temperature",
                                                "stuck_sensor", "low_cell",      "comm_timeout"};
    return names[static_cast<int>(f)];
}

const char* stateName(State s) {
    constexpr const char* names[] = {"init", "standby", "drive", "charge", "fault"};
    return names[static_cast<int>(s)];
}

void SafetyMonitor::step(const Measurements& m) {
    if (stepsSinceStart_ < limits_.startupSteps) ++stepsSinceStart_;
    active_ = 0;

    // Median of the cells, the reference for spotting one that is sagging.
    bool allVoltsValid = true;
    for (bool valid : m.voltsValid) allVoltsValid = allVoltsValid && valid;
    double median = 0.0;
    if (allVoltsValid) {
        std::array<double, kCells> sorted = m.volts;
        std::sort(sorted.begin(), sorted.end());
        median = 0.5 * (sorted[kCells / 2 - 1] + sorted[kCells / 2]);
    }

    for (int i = 0; i < kCells; ++i) {
        CellChecks& c = cells_[i];
        const double v = m.volts[i];
        const bool vOk = m.voltsValid[i];
        if (c.over.update(vOk && v > limits_.overVolts, limits_.overVoltsSteps))
            active_ |= faultBit(Fault::OverVoltage);
        if (c.under.update(vOk && v < limits_.underVolts, limits_.underVoltsSteps))
            active_ |= faultBit(Fault::UnderVoltage);
        if (c.hot.update(m.tempsValid[i] && m.temps[i] > limits_.overTempC, limits_.overTempSteps))
            active_ |= faultBit(Fault::OverTemp);

        // Only new samples count, so a lost frame cannot look like a stuck sensor.
        if (m.voltsFresh[i]) {
            c.sameCount = v == c.lastVolts ? std::min(c.sameCount + 1, limits_.stuckSamples) : 1;
            c.lastVolts = v;
        }
        if (c.sameCount >= limits_.stuckSamples) active_ |= faultBit(Fault::StuckSensor);

        const bool comparable = allVoltsValid && median >= limits_.lowCellMinMedian;
        c.gap = comparable ? c.gap + (kDt / limits_.lowCellTauS) * ((v - median) - c.gap) : 0.0;
        if (c.low.update(c.gap < -limits_.lowCellVolts, limits_.lowCellSteps))
            active_ |= faultBit(Fault::LowCell);
    }

    const bool startupFailed = !m.allSeen && stepsSinceStart_ >= limits_.startupSteps;
    if (startupFailed || m.oldestAge > limits_.timeoutSteps)
        active_ |= faultBit(Fault::CommTimeout);

    latched_ |= active_;

    if (latched_ != 0) {
        state_ = State::Fault;  // left only through reset()
        return;
    }
    switch (state_) {
        case State::Init:
            if (m.allSeen) state_ = State::Standby;
            break;
        case State::Standby:
            if (m.request == Request::Drive) state_ = State::Drive;
            if (m.request == Request::Charge) state_ = State::Charge;
            break;
        case State::Drive:
            // Changing between drive and charge always goes through standby.
            if (m.request != Request::Drive) state_ = State::Standby;
            break;
        case State::Charge:
            if (m.request != Request::Charge) state_ = State::Standby;
            break;
        case State::Fault:
            break;
    }
}

bool SafetyMonitor::reset() {
    if (active_ != 0) return false;
    latched_ = 0;
    state_ = State::Init;  // prove the data is good again before closing anything
    return true;
}

}  // namespace bm
