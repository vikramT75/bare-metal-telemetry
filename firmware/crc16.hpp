#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#ifndef TELEMETRY_CRC16_BITWISE
#define TELEMETRY_CRC16_BITWISE 0
#endif

namespace wire {

inline constexpr uint16_t CRC16_POLY = 0x1021u;
inline constexpr uint16_t CRC16_INIT = 0xFFFFu;

constexpr uint16_t crc16_bitwise_update(uint16_t crc, uint8_t byte) noexcept {
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(byte) << 8));
    for (int bit = 0; bit < 8; ++bit) {
        if ((crc & 0x8000u) != 0u) {
            crc = static_cast<uint16_t>((crc << 1) ^ CRC16_POLY);
        } else {
            crc = static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

constexpr uint16_t crc16_bitwise(const uint8_t* data, size_t len,
                                 uint16_t init = CRC16_INIT) noexcept {
    uint16_t crc = init;
    for (size_t i = 0u; i < len; ++i) {
        crc = crc16_bitwise_update(crc, data[i]);
    }
    return crc;
}

namespace detail {

constexpr std::array<uint16_t, 256> make_crc16_lut() noexcept {
    std::array<uint16_t, 256> table{};
    for (size_t i = 0u; i < 256u; ++i) {
        table[i] = crc16_bitwise_update(0u, static_cast<uint8_t>(i));
    }
    return table;
}

#if !TELEMETRY_CRC16_BITWISE
inline constexpr std::array<uint16_t, 256> CRC16_LUT = make_crc16_lut();
#endif

} // namespace detail

#if !TELEMETRY_CRC16_BITWISE
constexpr uint16_t crc16_lut(const uint8_t* data, size_t len,
                             uint16_t init = CRC16_INIT) noexcept {
    uint16_t crc = init;
    for (size_t i = 0u; i < len; ++i) {
        const uint8_t idx = static_cast<uint8_t>((crc >> 8) ^ data[i]);
        crc = static_cast<uint16_t>((crc << 8) ^ detail::CRC16_LUT[idx]);
    }
    return crc;
}
#endif

constexpr uint16_t crc16_ccitt(const uint8_t* data, size_t len,
                               uint16_t init = CRC16_INIT) noexcept {
#if TELEMETRY_CRC16_BITWISE
    return crc16_bitwise(data, len, init);
#else
    return crc16_lut(data, len, init);
#endif
}

namespace detail {
inline constexpr uint8_t CRC_CHECK_VEC[9] = {
    '1', '2', '3', '4', '5', '6', '7', '8', '9'
};
} // namespace detail

static_assert(crc16_bitwise(detail::CRC_CHECK_VEC, 9u) == 0x29B1u,
              "CRC-16/CCITT-FALSE bitwise test vector mismatch");
#if !TELEMETRY_CRC16_BITWISE
static_assert(crc16_lut(detail::CRC_CHECK_VEC, 9u) == 0x29B1u,
              "CRC-16/CCITT-FALSE LUT test vector mismatch");
#endif

} // namespace wire
