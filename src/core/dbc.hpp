#pragma once
#include <array>
#include <cstdint>

#include "can.hpp"

// A small subset of the DBC format. Only two line types are read:
//   BO_ <id> <name>: <dlc> <sender>
//   SG_ <name> : <start>|<length>@<order><sign> (<scale>,<offset>) ...
// order 1 = little endian (start is the LSB), 0 = big endian (start is the MSB).
// sign + = unsigned, - = two's complement. Other lines are ignored.
// Limits: standard 11-bit IDs, 8-byte frames, signals of 1..32 bits, no multiplexing.
namespace bm {

constexpr int kMaxMessages = 16;
constexpr int kMaxSignals = 8;
constexpr int kNameSize = 24;

struct Signal {
    char name[kNameSize] = {};
    int start = 0;
    int length = 0;
    bool bigEndian = false;
    bool isSigned = false;
    double scale = 1.0;
    double offset = 0.0;
};

struct Message {
    std::uint16_t id = 0;
    char name[kNameSize] = {};
    std::array<Signal, kMaxSignals> signals{};
    int signalCount = 0;

    const Signal* find(const char* signalName) const;
};

struct Dbc {
    std::array<Message, kMaxMessages> messages{};
    int messageCount = 0;

    // Returns 0 on success, otherwise the 1-based number of the first bad line.
    int parse(const char* text);
    const Message* find(const char* messageName) const;
};

// Physical value to bits and back. encode() saturates at the signal's raw range.
void encode(CanFrame& frame, const Signal& signal, double value);
double decode(const CanFrame& frame, const Signal& signal);

}  // namespace bm
