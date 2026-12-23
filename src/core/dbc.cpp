#include "dbc.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace bm {
namespace {

// Position of the next bit, walking from a signal's start bit.
int nextBit(int pos, bool bigEndian) {
    if (!bigEndian) return pos + 1;                // LSB first, straight up
    return pos % 8 == 0 ? pos + 15 : pos - 1;      // MSB first, then on to the next byte
}

bool fitsInFrame(const Signal& s) {
    if (s.length < 1 || s.length > 32 || s.start < 0 || s.start > 63) return false;
    int pos = s.start;
    for (int i = 1; i < s.length; ++i) pos = nextBit(pos, s.bigEndian);
    return pos >= 0 && pos < 64;
}

}  // namespace

const Signal* Message::find(const char* signalName) const {
    for (int i = 0; i < signalCount; ++i)
        if (std::strcmp(signals[i].name, signalName) == 0) return &signals[i];
    return nullptr;
}

const Message* Dbc::find(const char* messageName) const {
    for (int i = 0; i < messageCount; ++i)
        if (std::strcmp(messages[i].name, messageName) == 0) return &messages[i];
    return nullptr;
}

int Dbc::parse(const char* text) {
    messageCount = 0;
    int lineNumber = 0;
    while (*text != '\0') {
        ++lineNumber;
        const char* end = std::strchr(text, '\n');
        const std::size_t length = end ? static_cast<std::size_t>(end - text) : std::strlen(text);
        char line[256];
        if (length >= sizeof line) return lineNumber;
        std::memcpy(line, text, length);
        line[length] = '\0';
        text += length + (end ? 1 : 0);

        const char* body = line + std::strspn(line, " \t");
        if (std::strncmp(body, "BO_ ", 4) == 0) {
            unsigned id = 0;
            int dlc = 0;
            Message m;
            if (std::sscanf(body, "BO_ %u %23[^: ] : %d", &id, m.name, &dlc) != 3 || id > 0x7FF ||
                dlc != 8 || messageCount == kMaxMessages)
                return lineNumber;
            for (int i = 0; i < messageCount; ++i)
                if (messages[i].id == id) return lineNumber;
            m.id = static_cast<std::uint16_t>(id);
            messages[messageCount++] = m;
        } else if (std::strncmp(body, "SG_ ", 4) == 0) {
            Signal s;
            char order = 0, sign = 0;
            const int fields = std::sscanf(body, "SG_ %23s : %d|%d@%c%c (%lf,%lf)", s.name, &s.start,
                                           &s.length, &order, &sign, &s.scale, &s.offset);
            if (fields != 7 || (order != '0' && order != '1') || (sign != '+' && sign != '-') ||
                s.scale == 0.0 || messageCount == 0)
                return lineNumber;
            s.bigEndian = order == '0';
            s.isSigned = sign == '-';
            Message& m = messages[messageCount - 1];
            if (!fitsInFrame(s) || m.signalCount == kMaxSignals) return lineNumber;
            m.signals[m.signalCount++] = s;
        }
    }
    return 0;
}

void encode(CanFrame& frame, const Signal& s, double value) {
    const long long span = 1LL << s.length;
    const long long lowest = s.isSigned ? -span / 2 : 0;
    const long long highest = s.isSigned ? span / 2 - 1 : span - 1;
    double scaled = std::round((value - s.offset) / s.scale);
    if (!(scaled > static_cast<double>(lowest))) scaled = static_cast<double>(lowest);  // and NaN
    if (scaled > static_cast<double>(highest)) scaled = static_cast<double>(highest);
    const auto raw = static_cast<std::uint64_t>(static_cast<long long>(scaled));

    int pos = s.start;
    for (int i = 0; i < s.length; ++i) {
        const int rawBit = s.bigEndian ? s.length - 1 - i : i;
        const auto mask = static_cast<std::uint8_t>(1u << (pos % 8));
        if ((raw >> rawBit) & 1u)
            frame.data[pos / 8] |= mask;
        else
            frame.data[pos / 8] &= static_cast<std::uint8_t>(~mask);
        pos = nextBit(pos, s.bigEndian);
    }
}

double decode(const CanFrame& frame, const Signal& s) {
    std::uint64_t raw = 0;
    int pos = s.start;
    for (int i = 0; i < s.length; ++i) {
        const int rawBit = s.bigEndian ? s.length - 1 - i : i;
        raw |= static_cast<std::uint64_t>((frame.data[pos / 8] >> (pos % 8)) & 1u) << rawBit;
        pos = nextBit(pos, s.bigEndian);
    }
    long long number = static_cast<long long>(raw);
    if (s.isSigned && ((raw >> (s.length - 1)) & 1u)) number -= 1LL << s.length;  // sign extend
    return static_cast<double>(number) * s.scale + s.offset;
}

}  // namespace bm
