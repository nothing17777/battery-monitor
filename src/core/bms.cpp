#include "bms.hpp"

#include <algorithm>
#include <cstdio>

namespace bm {

bool Bms::bind(const Message* message, int slot, const char* name, Target target, int cell) {
    const Signal* signal = message ? message->find(name) : nullptr;
    if (!signal) return false;
    RxMessage& rx = rx_[slot];
    rx.id = message->id;
    rx.bindings[rx.bindingCount++] = {*signal, target, cell};
    return true;
}

bool Bms::init(const Dbc& dbc, double initialSoc, const EkfTuning& tuning) {
    for (RxMessage& rx : rx_) rx = RxMessage{};
    const Message* status = dbc.find("PackStatus");
    bool ok = bind(status, 0, "Current", Target::Current, 0) &&
              bind(status, 0, "ModeRequest", Target::Request, 0);
    for (int cell = 0; ok && cell < kCells; ++cell) {
        char message[kNameSize], signal[kNameSize];
        std::snprintf(message, sizeof message, "CellVolt%d", cell / 3 + 1);
        std::snprintf(signal, sizeof signal, "V%02d", cell + 1);
        ok = bind(dbc.find(message), 1 + cell / 3, signal, Target::Volts, cell);
        std::snprintf(message, sizeof message, "CellTemp%d", cell / 6 + 1);
        std::snprintf(signal, sizeof signal, "T%02d", cell + 1);
        ok = ok && bind(dbc.find(message), 5 + cell / 6, signal, Target::Temp, cell);
    }
    for (int cell = 0; cell < kCells; ++cell) {
        ekf_[cell].reset(initialSoc, tuning);
        coulomb_[cell].reset(initialSoc);
    }
    return ok;
}

bool Bms::onFrame(const CanFrame& frame) {
    if (queue_.push(frame)) return true;
    overflows_.fetch_add(1, std::memory_order_relaxed);
    return false;
}

void Bms::receive(const CanFrame& frame) {
    auto rx = std::find_if(rx_.begin(), rx_.end(),
                           [&](const RxMessage& r) { return r.id == frame.id; });
    if (rx == rx_.end()) {
        ++link_.unknownId;
        return;
    }
    if (!crcOk(frame)) {
        ++link_.crcErrors;
        return;
    }
    const unsigned counter = counterOf(frame);
    if (rx->seen) {
        const unsigned step = (counter - rx->counter) & 0x0F;
        if (step == 0) {
            ++link_.repeated;
            return;
        }
        link_.lost += step - 1;  // 16 or more lost in a row alias; the timeout covers that
    }
    rx->counter = counter;
    rx->seen = rx->fresh = true;
    ++link_.accepted;

    for (int i = 0; i < rx->bindingCount; ++i) {
        const Binding& b = rx->bindings[i];
        const double value = decode(frame, b.signal);
        switch (b.target) {
            case Target::Current: current_ = value; break;
            case Target::Request:
                meas_.request = value == 1.0   ? Request::Drive
                                : value == 2.0 ? Request::Charge
                                               : Request::None;
                break;
            case Target::Volts:
                meas_.volts[b.cell] = value;
                meas_.voltsFresh[b.cell] = true;
                break;
            case Target::Temp: meas_.temps[b.cell] = value; break;
        }
    }
}

void Bms::step() {
    for (RxMessage& rx : rx_) rx.fresh = false;
    meas_.voltsFresh.fill(false);

    // Bounded, so a flood of frames cannot stretch the control period.
    CanFrame frame;
    for (int n = 0; n < 64 && queue_.pop(frame); ++n) receive(frame);

    meas_.allSeen = true;
    meas_.oldestAge = 0;
    for (RxMessage& rx : rx_) {
        rx.age = rx.fresh ? 0 : std::min(rx.age + 1, 1000000);
        meas_.allSeen = meas_.allSeen && rx.seen;
        if (rx.seen) meas_.oldestAge = std::max(meas_.oldestAge, rx.age);
        const bool valid = rx.seen && rx.age <= safety_.limits().timeoutSteps;
        for (int i = 0; i < rx.bindingCount; ++i) {
            const Binding& b = rx.bindings[i];
            if (b.target == Target::Volts) meas_.voltsValid[b.cell] = valid;
            if (b.target == Target::Temp) meas_.tempsValid[b.cell] = valid;
        }
    }

    safety_.step(meas_);

    // Hold the last current through a short dropout; correct only on new voltages.
    for (int cell = 0; cell < kCells; ++cell) {
        coulomb_[cell].step(current_);
        ekf_[cell].predict(current_);
        if (meas_.voltsFresh[cell]) ekf_[cell].update(meas_.volts[cell], current_);
    }
}

}  // namespace bm
