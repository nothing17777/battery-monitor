#pragma once
#include <array>
#include <cstddef>

// Every number here is synthetic: chosen to look plausible, not measured from a cell.
namespace bm {

constexpr int kCells = 12;
constexpr double kDt = 0.1;  // control period in seconds (10 Hz)

// Nominal cell, as the estimator believes it to be.
constexpr double kCapacityAh = 50.0;
constexpr double kR0 = 0.0015;   // series resistance, ohm
constexpr double kR1 = 0.0010;   // RC pair resistance, ohm
constexpr double kC1 = 20000.0;  // RC pair capacitance, farad (time constant 20 s)

// Open-circuit voltage against state of charge (0..1).
struct OcvPoint {
    double soc, volts;
};
constexpr std::array<OcvPoint, 12> kOcv{{{0.00, 3.00}, {0.05, 3.35}, {0.10, 3.48}, {0.20, 3.56},
                                         {0.30, 3.62}, {0.40, 3.67}, {0.50, 3.72}, {0.60, 3.79},
                                         {0.70, 3.88}, {0.80, 3.98}, {0.90, 4.08}, {1.00, 4.20}}};

// Index of the segment holding soc; the end segments also extrapolate past 0 and 1.
inline std::size_t ocvSegment(double soc) {
    std::size_t i = 0;
    while (i + 2 < kOcv.size() && soc > kOcv[i + 1].soc) ++i;
    return i;
}

inline double ocvSlope(double soc) {
    const std::size_t i = ocvSegment(soc);
    return (kOcv[i + 1].volts - kOcv[i].volts) / (kOcv[i + 1].soc - kOcv[i].soc);
}

inline double ocv(double soc) {
    const std::size_t i = ocvSegment(soc);
    return kOcv[i].volts + ocvSlope(soc) * (soc - kOcv[i].soc);
}

}  // namespace bm
