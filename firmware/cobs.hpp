#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace wire {

inline constexpr uint8_t COBS_DELIMITER = 0x00u;

constexpr size_t cobs_max_encoded_size(size_t raw_len) noexcept {
    return raw_len + (raw_len / 254u) + 1u;
}

// Encodes `input[0..len)` into `output[0..out_cap)` without the trailing 0x00 delimiter.
// Returns encoded byte count, or 0 if `out_cap` is insufficient.
inline size_t cobs_encode(const uint8_t* input, size_t len,
                          uint8_t* output, size_t out_cap) noexcept {
    if (out_cap == 0u || (len > 0u && input == nullptr) || output == nullptr) {
        return 0u;
    }

    size_t write_idx = 1u;
    size_t code_idx = 0u;
    uint8_t code = 1u;

    for (size_t i = 0u; i < len; ++i) {
        const uint8_t byte = input[i];
        if (byte == 0u) {
            output[code_idx] = code;
            code_idx = write_idx++;
            code = 1u;
            if (code_idx >= out_cap) {
                return 0u;
            }
        } else {
            if (write_idx >= out_cap) {
                return 0u;
            }
            output[write_idx++] = byte;
            ++code;
            if (code == 0xFFu) {
                output[code_idx] = code;
                code = 1u;
                if (i + 1u < len) {
                    code_idx = write_idx++;
                    if (code_idx >= out_cap) {
                        return 0u;
                    }
                } else {
                    return write_idx;
                }
            }
        }
    }

    output[code_idx] = code;
    return write_idx;
}

enum class CobsStatus : uint8_t {
    Incomplete = 0,
    FrameReady = 1,
    EmptyDelimiter = 2,
    FrameError = 3,
};

// Streaming byte-by-byte COBS decoder with zero dynamic allocation.
// Resynchronizes automatically on every 0x00 delimiter byte.
template <size_t MaxRawSize>
class CobsStreamDecoder {
public:
    constexpr CobsStreamDecoder() noexcept = default;

    void reset() noexcept {
        len_ = 0u;
        code_ = 0u;
        block_is_full_ = false;
        corrupted_ = false;
    }

    CobsStatus feed(uint8_t byte, const uint8_t*& out_frame, size_t& out_len) noexcept {
        if (byte == COBS_DELIMITER) {
            if (len_ == 0u && code_ == 0u && !corrupted_) {
                return CobsStatus::EmptyDelimiter;
            }
            if (!corrupted_ && code_ == 1u) {
                out_frame = buffer_.data();
                out_len = len_;
                reset();
                return CobsStatus::FrameReady;
            }
            reset();
            return CobsStatus::FrameError;
        }

        if (corrupted_) {
            return CobsStatus::Incomplete;
        }

        if (code_ == 0u) {
            code_ = byte;
            block_is_full_ = (byte == 0xFFu);
            return CobsStatus::Incomplete;
        }

        if (code_ == 1u) {
            if (!block_is_full_) {
                if (len_ >= MaxRawSize) {
                    corrupted_ = true;
                    return CobsStatus::Incomplete;
                }
                buffer_[len_++] = 0x00u;
            }
            code_ = byte;
            block_is_full_ = (byte == 0xFFu);
            return CobsStatus::Incomplete;
        }

        if (len_ >= MaxRawSize) {
            corrupted_ = true;
            return CobsStatus::Incomplete;
        }
        buffer_[len_++] = byte;
        --code_;
        return CobsStatus::Incomplete;
    }

private:
    std::array<uint8_t, MaxRawSize> buffer_{};
    size_t len_{0u};
    uint8_t code_{0u};
    bool block_is_full_{false};
    bool corrupted_{false};
};

} // namespace wire
