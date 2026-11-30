#include "../firmware/cobs.hpp"
#include "../firmware/crc16.hpp"
#include "../firmware/ring_buffer.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>

namespace {

void test_crc16_vectors() {
    const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const uint16_t bit = wire::crc16_bitwise(vec, sizeof(vec));
    const uint16_t lut = wire::crc16_ccitt(vec, sizeof(vec));
    assert(bit == 0x29B1u);
    assert(lut == 0x29B1u);

    // Cross-check bitwise vs LUT across varied patterns
    std::array<uint8_t, 73> pattern{};
    for (size_t i = 0u; i < pattern.size(); ++i) {
        pattern[i] = static_cast<uint8_t>((i * 37u) ^ 0xA5u);
    }
    assert(wire::crc16_bitwise(pattern.data(), pattern.size()) ==
           wire::crc16_ccitt(pattern.data(), pattern.size()));
    std::printf("[PASS] CRC-16/CCITT-FALSE canonical 0x29B1 & LUT/bitwise parity\n");
}

void verify_cobs_roundtrip(const uint8_t* raw, size_t len) {
    std::array<uint8_t, 512> encoded{};
    const size_t enc_len = wire::cobs_encode(raw, len, encoded.data(), encoded.size());
    assert(enc_len > 0u);
    assert(enc_len <= wire::cobs_max_encoded_size(len));
    for (size_t i = 0u; i < enc_len; ++i) {
        assert(encoded[i] != 0x00u);
    }

    wire::CobsStreamDecoder<300> dec;
    const uint8_t* out_ptr = nullptr;
    size_t out_len = 0u;
    for (size_t i = 0u; i < enc_len; ++i) {
        assert(dec.feed(encoded[i], out_ptr, out_len) == wire::CobsStatus::Incomplete);
    }
    assert(dec.feed(wire::COBS_DELIMITER, out_ptr, out_len) == wire::CobsStatus::FrameReady);
    assert(out_len == len);
    if (len > 0u) {
        assert(std::memcmp(out_ptr, raw, len) == 0);
    }
}

void test_cobs_roundtrips() {
    // 1. Empty payload
    verify_cobs_roundtrip(nullptr, 0u);

    // 2. Embedded zeros and all-zero buffers
    const uint8_t zeros[] = {0x00u, 0x00u, 0x00u, 0x00u};
    verify_cobs_roundtrip(zeros, sizeof(zeros));

    const uint8_t mixed[] = {0x11u, 0x22u, 0x00u, 0x33u, 0x00u, 0x00u, 0x44u};
    verify_cobs_roundtrip(mixed, sizeof(mixed));

    // 3. Exact 254 non-zero block boundary & 255/260-byte payloads
    std::array<uint8_t, 260> long_buf{};
    for (size_t i = 0u; i < long_buf.size(); ++i) {
        long_buf[i] = static_cast<uint8_t>((i % 255u) + 1u);
    }
    verify_cobs_roundtrip(long_buf.data(), 254u);
    long_buf[254] = 0x00u;
    verify_cobs_roundtrip(long_buf.data(), 255u);
    long_buf[254] = 0x7Fu;
    verify_cobs_roundtrip(long_buf.data(), 260u);

    // 4. Truncated frame resynchronization
    wire::CobsStreamDecoder<128> dec;
    const uint8_t* out_ptr = nullptr;
    size_t out_len = 0u;
    assert(dec.feed(0x05u, out_ptr, out_len) == wire::CobsStatus::Incomplete);
    assert(dec.feed(0xAAu, out_ptr, out_len) == wire::CobsStatus::Incomplete);
    assert(dec.feed(0x00u, out_ptr, out_len) == wire::CobsStatus::FrameError);

    // Subsequent valid frame must decode cleanly
    const uint8_t valid[] = {0xDEu, 0x00u, 0xADu};
    std::array<uint8_t, 16> enc{};
    const size_t n = wire::cobs_encode(valid, sizeof(valid), enc.data(), enc.size());
    for (size_t i = 0u; i < n; ++i) {
        assert(dec.feed(enc[i], out_ptr, out_len) == wire::CobsStatus::Incomplete);
    }
    assert(dec.feed(0x00u, out_ptr, out_len) == wire::CobsStatus::FrameReady);
    assert(out_len == sizeof(valid));
    assert(std::memcmp(out_ptr, valid, sizeof(valid)) == 0);

    std::printf("[PASS] COBS encode/decode round-trips, 254B boundary, and truncation resync\n");
}

void test_ring_buffer() {
    wire::RingBuffer<uint8_t, 512> rb;
    assert(rb.empty());
    static_assert(wire::RingBuffer<uint8_t, 512>::CAPACITY == 512u);

    for (size_t i = 0u; i < 512u; ++i) {
        assert(rb.push(static_cast<uint8_t>(i & 0xFFu)));
    }
    assert(rb.full());
    assert(rb.occupancy_percent() == 100u);
    assert(!rb.push(0x99u));
    assert(rb.overflow_count() == 1u);

    for (size_t i = 0u; i < 256u; ++i) {
        uint8_t val = 0u;
        assert(rb.pop(val));
        assert(val == static_cast<uint8_t>(i & 0xFFu));
    }
    assert(rb.occupancy_percent() == 50u);

    // Wraparound push/pop
    for (size_t i = 0u; i < 256u; ++i) {
        assert(rb.push(static_cast<uint8_t>((i + 42u) & 0xFFu)));
    }
    assert(rb.full());
    for (size_t i = 0u; i < 256u; ++i) {
        uint8_t val = 0u;
        assert(rb.pop(val));
        assert(val == static_cast<uint8_t>((i + 256u) & 0xFFu));
    }
    for (size_t i = 0u; i < 256u; ++i) {
        uint8_t val = 0u;
        assert(rb.pop(val));
        assert(val == static_cast<uint8_t>((i + 42u) & 0xFFu));
    }
    assert(rb.empty());
    std::printf("[PASS] SPSC RingBuffer 512B fill, overflow drop, and wraparound\n");
}

} // namespace

int main() {
    test_crc16_vectors();
    test_cobs_roundtrips();
    test_ring_buffer();
    return 0;
}
