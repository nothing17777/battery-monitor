#include <cmath>
#include <cstring>

#include "../src/core/dbc.hpp"
#include "../src/sim/load.hpp"
#include "test.hpp"

using namespace bm;

static Signal signal(int start, int length, bool bigEndian, bool isSigned, double scale = 1.0,
                     double offset = 0.0) {
    Signal s;
    s.start = start;
    s.length = length;
    s.bigEndian = bigEndian;
    s.isSigned = isSigned;
    s.scale = scale;
    s.offset = offset;
    return s;
}

TEST(crc8_matches_the_published_check_value) {
    const char* text = "123456789";
    CHECK(crc8(reinterpret_cast<const std::uint8_t*>(text), 9) == 0x4B);
}

TEST(little_endian_bytes_are_where_the_format_says) {
    CanFrame f;
    encode(f, signal(16, 16, false, false), 0x1234);
    CHECK(f.data[2] == 0x34 && f.data[3] == 0x12);
    // 12 bits from bit 4: low nibble in the top of byte 0, the rest in byte 1.
    CanFrame g;
    encode(g, signal(4, 12, false, false), 0xABC);
    CHECK(g.data[0] == 0xC0 && g.data[1] == 0xAB);
}

TEST(big_endian_bytes_are_where_the_format_says) {
    CanFrame f;
    encode(f, signal(23, 16, true, false), 0x1234);  // MSB is bit 7 of byte 2
    CHECK(f.data[2] == 0x12 && f.data[3] == 0x34);
    CanFrame g;
    encode(g, signal(3, 12, true, false), 0xABC);  // starts in the middle of byte 0
    CHECK(g.data[0] == 0x0A && g.data[1] == 0xBC);
    CHECK(decode(g, signal(3, 12, true, false)) == 0xABC);
}

TEST(signed_scaled_offset_values_round_trip_and_saturate) {
    for (bool bigEndian : {false, true}) {
        const Signal s = signal(bigEndian ? 23 : 16, 16, bigEndian, true, 0.01, 5.0);
        for (double value : {-300.0, -0.01, 0.0, 5.0, 123.45, 300.0}) {
            CanFrame f;
            encode(f, s, value);
            CHECK(std::fabs(decode(f, s) - value) < 0.005);
        }
        CanFrame f;
        encode(f, s, 1e9);
        CHECK(std::fabs(decode(f, s) - (32767 * 0.01 + 5.0)) < 1e-9);
        encode(f, s, -1e9);
        CHECK(std::fabs(decode(f, s) - (-32768 * 0.01 + 5.0)) < 1e-9);
    }
}

TEST(writing_one_signal_leaves_its_neighbours_alone) {
    CanFrame f;
    f.data.fill(0xFF);
    encode(f, signal(12, 8, false, false), 0);
    CHECK(f.data[0] == 0xFF && f.data[1] == 0x0F && f.data[2] == 0xF0 && f.data[3] == 0xFF);
}

TEST(every_single_bit_flip_is_rejected) {
    CanFrame f;
    f.id = 0x110;
    for (int i = 2; i < 8; ++i) f.data[i] = static_cast<std::uint8_t>(31 * i);
    seal(f, 7);
    CHECK(crcOk(f) && counterOf(f) == 7);
    for (int bit = 0; bit < 64; ++bit) {
        CanFrame damaged = f;
        damaged.data[bit / 8] ^= static_cast<std::uint8_t>(1u << (bit % 8));
        CHECK(!crcOk(damaged));
    }
    CanFrame wrongId = f;
    wrongId.id = 0x111;
    CHECK(!crcOk(wrongId));
}

TEST(project_dbc_parses) {
    Dbc dbc;
    CHECK(loadDbc("config/pack.dbc", dbc));
    CHECK(dbc.messageCount == 7);
    const Message* status = dbc.find("PackStatus");
    CHECK(status && status->id == 256 && status->signalCount == 2);
    const Signal* current = status->find("Current");
    CHECK(current && current->bigEndian && current->isSigned && current->scale == 0.01);
    // No signal may overlap the CRC byte or the counter nibble.
    for (int m = 0; m < dbc.messageCount; ++m) {
        CanFrame f;
        const Message& message = dbc.messages[m];
        for (int s = 0; s < message.signalCount; ++s) encode(f, message.signals[s], -1e9);
        for (int s = 0; s < message.signalCount; ++s) encode(f, message.signals[s], 1e9);
        CHECK(f.data[0] == 0 && (f.data[1] & 0x0F) == 0);
    }
}

TEST(parser_names_the_bad_line) {
    Dbc dbc;
    CHECK(dbc.parse("BO_ 1 A: 8 X\n SG_ s : 0|8@1+ (1,0)\n") == 0);
    CHECK(dbc.parse("BO_ 1 A: 8 X\n SG_ s : 60|8@1+ (1,0)\n") == 2);   // past the frame
    CHECK(dbc.parse("BO_ 1 A: 8 X\n SG_ s : 0|8@2+ (1,0)\n") == 2);    // no such byte order
    CHECK(dbc.parse("BO_ 1 A: 8 X\n SG_ s : 0|8@1+ (0,0)\n") == 2);    // zero scale
    CHECK(dbc.parse(" SG_ s : 0|8@1+ (1,0)\n") == 1);                  // no message yet
    CHECK(dbc.parse("BO_ 1 A: 8 X\nBO_ 1 B: 8 X\n") == 2);             // duplicate ID
    CHECK(dbc.parse("BO_ 4000 A: 8 X\n") == 1);                        // not an 11-bit ID
}
