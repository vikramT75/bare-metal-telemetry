#pragma once

#include "cobs.hpp"
#include "crc16.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace protocol {

inline constexpr size_t HEADER_LEN = 3u;
inline constexpr size_t CRC_LEN = 2u;
inline constexpr size_t MAX_PAYLOAD_LEN = 64u;
inline constexpr size_t MAX_RAW_FRAME_LEN = HEADER_LEN + MAX_PAYLOAD_LEN + CRC_LEN;
inline constexpr size_t MAX_WIRE_FRAME_LEN =
    wire::cobs_max_encoded_size(MAX_RAW_FRAME_LEN) + 1u;

enum class PacketType : uint8_t {
    SensorTelemetry = 0x01,
    Heartbeat       = 0x02,
    StatusAck       = 0x03,
    FaultAlert      = 0x04,
};

struct __attribute__((packed)) SensorTelemetryPayload {
    int16_t accel_xyz[3];
    int16_t gyro_xyz[3];
    int16_t temp_c;
    uint16_t rail_mv;
};
static_assert(sizeof(SensorTelemetryPayload) == 16u, "Unexpected SensorTelemetryPayload size");

struct __attribute__((packed)) HeartbeatPayload {
    uint32_t host_timestamp_ms;
};
static_assert(sizeof(HeartbeatPayload) == 4u, "Unexpected HeartbeatPayload size");

struct __attribute__((packed)) StatusAckPayload {
    uint8_t state;
    uint8_t fault_reason;
    uint8_t acked_seq;
    uint8_t consec_crc_errors;
    uint32_t uptime_ms;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint16_t seq_drops;
    uint16_t ring_overflows;
};
static_assert(sizeof(StatusAckPayload) == 20u, "Unexpected StatusAckPayload size");

struct __attribute__((packed)) FaultAlertPayload {
    uint8_t new_state;
    uint8_t prev_state;
    uint8_t fault_reason;
    uint8_t last_seq;
    uint32_t uptime_ms;
    uint16_t rail_mv;
    uint16_t crc_errors;
};
static_assert(sizeof(FaultAlertPayload) == 12u, "Unexpected FaultAlertPayload size");

enum class ParseResult : uint8_t {
    Ok = 0,
    TooShort,
    InvalidLength,
    CrcMismatch,
    UnknownType,
};

struct RawFrameView {
    uint8_t seq{0u};
    PacketType type{PacketType::SensorTelemetry};
    uint8_t len{0u};
    const uint8_t* payload{nullptr};
    uint16_t crc16{0u};
};

inline bool is_known_packet_type(uint8_t raw_type, uint8_t payload_len) noexcept {
    switch (static_cast<PacketType>(raw_type)) {
    case PacketType::SensorTelemetry:
        return payload_len == sizeof(SensorTelemetryPayload);
    case PacketType::Heartbeat:
        return payload_len == sizeof(HeartbeatPayload);
    case PacketType::StatusAck:
        return payload_len == sizeof(StatusAckPayload);
    case PacketType::FaultAlert:
        return payload_len == sizeof(FaultAlertPayload);
    default:
        return false;
    }
}

inline ParseResult parse_raw_frame(const uint8_t* raw, size_t raw_len,
                                   RawFrameView& out) noexcept {
    if (raw == nullptr || raw_len < HEADER_LEN + CRC_LEN) {
        return ParseResult::TooShort;
    }
    const uint8_t seq = raw[0];
    const uint8_t raw_type = raw[1];
    const uint8_t len = raw[2];
    if (len > MAX_PAYLOAD_LEN || raw_len != HEADER_LEN + static_cast<size_t>(len) + CRC_LEN) {
        return ParseResult::InvalidLength;
    }

    const size_t crc_offset = HEADER_LEN + static_cast<size_t>(len);
    const uint16_t expected_crc = static_cast<uint16_t>(
        static_cast<uint16_t>(raw[crc_offset]) |
        (static_cast<uint16_t>(raw[crc_offset + 1u]) << 8));
    const uint16_t actual_crc = wire::crc16_ccitt(raw, crc_offset);
    if (actual_crc != expected_crc) {
        return ParseResult::CrcMismatch;
    }

    if (!is_known_packet_type(raw_type, len)) {
        return ParseResult::UnknownType;
    }

    out.seq = seq;
    out.type = static_cast<PacketType>(raw_type);
    out.len = len;
    out.payload = (len > 0u) ? (raw + HEADER_LEN) : nullptr;
    out.crc16 = actual_crc;
    return ParseResult::Ok;
}

template <typename PayloadT>
inline bool extract_payload(const RawFrameView& view, PayloadT& out) noexcept {
    if (view.len != sizeof(PayloadT) || view.payload == nullptr) {
        return false;
    }
    std::memcpy(&out, view.payload, sizeof(PayloadT));
    return true;
}

inline size_t build_wire_frame(uint8_t seq, PacketType type,
                               const uint8_t* payload, uint8_t len,
                               uint8_t* wire_out, size_t wire_cap) noexcept {
    if (len > MAX_PAYLOAD_LEN || wire_out == nullptr || wire_cap < 2u) {
        return 0u;
    }
    std::array<uint8_t, MAX_RAW_FRAME_LEN> raw{};
    raw[0] = seq;
    raw[1] = static_cast<uint8_t>(type);
    raw[2] = len;
    if (len > 0u) {
        if (payload == nullptr) {
            return 0u;
        }
        std::memcpy(raw.data() + HEADER_LEN, payload, len);
    }

    const size_t crc_offset = HEADER_LEN + static_cast<size_t>(len);
    const uint16_t crc = wire::crc16_ccitt(raw.data(), crc_offset);
    raw[crc_offset] = static_cast<uint8_t>(crc & 0xFFu);
    raw[crc_offset + 1u] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

    const size_t raw_total = crc_offset + CRC_LEN;
    const size_t enc_len = wire::cobs_encode(raw.data(), raw_total, wire_out, wire_cap - 1u);
    if (enc_len == 0u || enc_len >= wire_cap) {
        return 0u;
    }
    wire_out[enc_len] = wire::COBS_DELIMITER;
    return enc_len + 1u;
}

template <typename PayloadT>
inline size_t build_struct_frame(uint8_t seq, PacketType type, const PayloadT& msg,
                                 uint8_t* wire_out, size_t wire_cap) noexcept {
    static_assert(sizeof(PayloadT) <= MAX_PAYLOAD_LEN, "Payload exceeds protocol max");
    return build_wire_frame(seq, type, reinterpret_cast<const uint8_t*>(&msg),
                            static_cast<uint8_t>(sizeof(PayloadT)), wire_out, wire_cap);
}

} // namespace protocol
