#pragma once
#include <array>
#include <atomic>

#include "can.hpp"
#include "dbc.hpp"
#include "ekf.hpp"
#include "ring.hpp"
#include "safety.hpp"

// The embedded core. All storage is inside the object: nothing here allocates
// or throws once init() has returned.
namespace bm {

constexpr int kRxMessages = 7;  // PackStatus, 4 voltage frames, 2 temperature frames

struct LinkStats {
    unsigned accepted = 0;
    unsigned crcErrors = 0;
    unsigned lost = 0;        // gaps seen in the rolling counter
    unsigned repeated = 0;    // same counter twice
    unsigned unknownId = 0;
};

class Bms {
public:
    // Looks up every signal by name. False if the DBC lacks one.
    bool init(const Dbc& dbc, double initialSoc, const EkfTuning& tuning);

    // Receive side (an interrupt handler on real hardware). Only touches the queue.
    bool onFrame(const CanFrame& frame);

    // Control side, called every kDt seconds.
    void step();

    const SafetyMonitor& safety() const { return safety_; }
    const Measurements& measurements() const { return meas_; }
    double current() const { return current_; }
    double ekfSoc(int cell) const { return ekf_[cell].soc(); }
    double coulombSoc(int cell) const { return coulomb_[cell].soc(); }
    const LinkStats& link() const { return link_; }
    unsigned overflows() const { return overflows_.load(std::memory_order_relaxed); }
    bool resetFaults() { return safety_.reset(); }

private:
    enum class Target { Current, Request, Volts, Temp };
    struct Binding {
        Signal signal;
        Target target = Target::Current;
        int cell = 0;
    };
    struct RxMessage {
        std::uint16_t id = 0;
        std::array<Binding, kMaxSignals> bindings{};
        int bindingCount = 0;
        bool seen = false;
        bool fresh = false;
        unsigned counter = 0;
        int age = 0;
    };

    bool bind(const Message* message, int slot, const char* signal, Target target, int cell);
    void receive(const CanFrame& frame);

    SpscRing<CanFrame, 64> queue_;
    std::atomic<unsigned> overflows_{0};
    std::array<RxMessage, kRxMessages> rx_{};
    Measurements meas_;
    double current_ = 0.0;
    std::array<Ekf, kCells> ekf_{};
    std::array<CoulombCounter, kCells> coulomb_{};
    SafetyMonitor safety_;
    LinkStats link_;
};

}  // namespace bm
