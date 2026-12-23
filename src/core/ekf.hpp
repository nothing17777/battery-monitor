#pragma once
#include <cmath>

#include "params.hpp"

// State of charge estimators. Current is positive when the pack is discharging.
namespace bm {

struct EkfTuning {
    double qSoc = 1e-10;   // process noise added to SoC variance each step
    double qV1 = 1e-7;     // process noise on the RC voltage
    double r = 1e-2;       // measurement noise variance, V^2 (covers model error too)
    double p0Soc = 0.04;   // initial SoC variance: standard deviation 0.2
};

// Extended Kalman filter with state x = [soc, v1] and measurement
// V = ocv(soc) - v1 - R0 * I. The 2x2 matrix algebra is written out by hand.
class Ekf {
public:
    void reset(double soc, const EkfTuning& tuning) {
        t_ = tuning;
        soc_ = soc;
        v1_ = 0.0;
        p00_ = t_.p0Soc;
        p01_ = 0.0;
        p11_ = 1e-4;
    }

    void predict(double current) {
        const double a = std::exp(-kDt / (kR1 * kC1));
        soc_ -= current * kDt / (3600.0 * kCapacityAh);
        v1_ = a * v1_ + kR1 * (1.0 - a) * current;
        // P = F P F' + Q with F = diag(1, a)
        p00_ += t_.qSoc;
        p01_ *= a;
        p11_ = a * a * p11_ + t_.qV1;
    }

    void update(double volts, double current) {
        const double h = ocvSlope(soc_);  // Jacobian H = [h, -1]
        const double error = volts - (ocv(soc_) - v1_ - kR0 * current);
        const double ph0 = p00_ * h - p01_;  // P H'
        const double ph1 = p01_ * h - p11_;
        const double s = h * ph0 - ph1 + t_.r;
        const double k0 = ph0 / s;
        const double k1 = ph1 / s;
        soc_ += k0 * error;
        v1_ += k1 * error;
        p00_ -= k0 * ph0;  // P = P - K (P H')'
        p01_ -= k0 * ph1;
        p11_ -= k1 * ph1;
    }

    double soc() const { return soc_; }
    double socVariance() const { return p00_; }

private:
    EkfTuning t_;
    double soc_ = 0.0, v1_ = 0.0;
    double p00_ = 0.0, p01_ = 0.0, p11_ = 0.0;
};

// The baseline: integrate the measured current and never look at the voltage.
class CoulombCounter {
public:
    void reset(double soc) { soc_ = soc; }
    void step(double current) { soc_ -= current * kDt / (3600.0 * kCapacityAh); }
    double soc() const { return soc_; }

private:
    double soc_ = 0.0;
};

}  // namespace bm
