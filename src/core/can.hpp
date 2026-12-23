#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace bm {

struct CanFrame {
    std::uint16_t id = 0;
    std::array<std::uint8_t, 8> data{};
};

// CRC-8/SAE-J1850: polynomial 0x1D, start value 0xFF, final XOR 0xFF.
inline std::uint8_t crc8(const std::uint8_t* bytes, std::size_t n) {
    std::uint8_t crc = 0xFF;
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = static_cast<std::uint8_t>((crc & 0x80) ? (crc << 1) ^ 0x1D : crc << 1);
    }
    return static_cast<std::uint8_t>(crc ^ 0xFF);
}

// The ID is part of the CRC, so a payload that arrives under the wrong ID is rejected too.
inline std::uint8_t frameCrc(const CanFrame& f) {
    const std::array<std::uint8_t, 9> covered{
        static_cast<std::uint8_t>(f.id & 0xFF), static_cast<std::uint8_t>(f.id >> 8),
        f.data[1], f.data[2], f.data[3], f.data[4], f.data[5], f.data[6], f.data[7]};
    return crc8(covered.data(), covered.size());
}

// Sender side: write the rolling counter, then the CRC that protects it.
inline void seal(CanFrame& f, unsigned counter) {
    f.data[1] = static_cast<std::uint8_t>((f.data[1] & 0xF0) | (counter & 0x0F));
    f.data[0] = frameCrc(f);
}

inline bool crcOk(const CanFrame& f) { return f.data[0] == frameCrc(f); }
inline unsigned counterOf(const CanFrame& f) { return f.data[1] & 0x0F; }

}  // namespace bm
