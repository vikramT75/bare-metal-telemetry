#pragma once

#include <cstddef>
#include <cstdint>

namespace failsafe {

enum class FsmState : uint8_t {
    Boot     = 0,
    Nominal  = 1,
    Degraded = 2,
    Failsafe = 3,
    Recovery = 4,
};

enum class FaultReason : uint8_t {
    None                 = 0,
    LinkTimeout          = 1,
    ConsecutiveCrcErrors = 2,
    BrownOut             = 3,
    RingOverflow         = 4,
    SequenceGap          = 5,
    CrcWarning           = 6,
};

struct FailsafeConfig {
    static constexpr uint32_t LINK_TIMEOUT_MS         = 50u;
    static constexpr uint8_t  DEGRADED_CRC_THRESHOLD  = 2u;
    static constexpr uint8_t  FAILSAFE_CRC_THRESHOLD  = 5u;
    static constexpr uint16_t MIN_NOMINAL_RAIL_MV     = 3000u;
    static constexpr uint8_t  RECOVERY_GOOD_FRAMES    = 5u;
    static constexpr uint8_t  DEGRADED_CLEAR_FRAMES   = 3u;
    static constexpr size_t   DEGRADED_RING_PCT       = 75u;
    static constexpr uint8_t  DEGRADED_SEQ_GAP        = 3u;
};

struct TransitionEvent {
    bool changed{false};
    FsmState prev_state{FsmState::Boot};
    FsmState new_state{FsmState::Boot};
    FaultReason reason{FaultReason::None};
};

class FailsafeFsm {
public:
    constexpr FailsafeFsm() noexcept = default;

    TransitionEvent on_valid_frame(uint32_t now_ms, uint8_t seq, bool has_rail,
                                   uint16_t rail_mv, size_t ring_occ_pct) noexcept {
        ++valid_frames_;
        consec_crc_errors_ = 0u;

        bool seq_spike = false;
        if (has_rx_seq_) {
            const uint8_t expected = static_cast<uint8_t>(last_seq_ + 1u);
            if (seq != expected) {
                const uint8_t gap = static_cast<uint8_t>(seq - expected);
                if (gap > 0u && gap < 128u) {
                    seq_drops_ = static_cast<uint16_t>(seq_drops_ + gap);
                    seq_spike = (gap >= FailsafeConfig::DEGRADED_SEQ_GAP);
                }
            }
        }
        last_seq_ = seq;
        has_rx_seq_ = true;
        last_valid_rx_ms_ = now_ms;

        if (has_rail) {
            last_rail_mv_ = rail_mv;
            rail_nominal_ = (rail_mv >= FailsafeConfig::MIN_NOMINAL_RAIL_MV);
        }

        const bool healthy_rail = has_rail ? (rail_mv >= FailsafeConfig::MIN_NOMINAL_RAIL_MV)
                                           : rail_nominal_;
        const bool ring_high = (ring_occ_pct > FailsafeConfig::DEGRADED_RING_PCT);

        if (!healthy_rail) {
            recovery_streak_ = 0u;
            degraded_clear_streak_ = 0u;
            return transition(FsmState::Failsafe, FaultReason::BrownOut);
        }

        switch (state_) {
        case FsmState::Boot:
            return transition(FsmState::Nominal, FaultReason::None);

        case FsmState::Nominal:
            if (seq_spike) {
                return transition(FsmState::Degraded, FaultReason::SequenceGap);
            }
            if (ring_high) {
                return transition(FsmState::Degraded, FaultReason::RingOverflow);
            }
            return {};

        case FsmState::Degraded:
            if (seq_spike || ring_high) {
                degraded_clear_streak_ = 0u;
                return {};
            }
            ++degraded_clear_streak_;
            if (degraded_clear_streak_ >= FailsafeConfig::DEGRADED_CLEAR_FRAMES) {
                degraded_clear_streak_ = 0u;
                return transition(FsmState::Nominal, FaultReason::None);
            }
            return {};

        case FsmState::Failsafe:
            // Require N=5 consecutive healthy frames with nominal rail before RECOVERY.
            // On the first valid frame after a fault outage, re-sync the sequence baseline.
            if (ring_high) {
                recovery_streak_ = 0u;
            } else if (recovery_streak_ == 0u || !seq_spike) {
                ++recovery_streak_;
                if (recovery_streak_ >= FailsafeConfig::RECOVERY_GOOD_FRAMES) {
                    recovery_streak_ = 0u;
                    return transition(FsmState::Recovery, FaultReason::None);
                }
            } else {
                recovery_streak_ = 1u;
            }
            return {};

        case FsmState::Recovery:
            if (seq_spike) {
                return transition(FsmState::Degraded, FaultReason::SequenceGap);
            }
            if (ring_high) {
                return transition(FsmState::Degraded, FaultReason::RingOverflow);
            }
            return transition(FsmState::Nominal, FaultReason::None);
        }
        return {};
    }

    TransitionEvent on_rx_error(uint32_t /*now_ms*/) noexcept {
        ++crc_errors_;
        if (consec_crc_errors_ < 0xFFu) {
            ++consec_crc_errors_;
        }
        degraded_clear_streak_ = 0u;
        recovery_streak_ = 0u;

        if (consec_crc_errors_ >= FailsafeConfig::FAILSAFE_CRC_THRESHOLD) {
            return transition(FsmState::Failsafe, FaultReason::ConsecutiveCrcErrors);
        }
        if (state_ == FsmState::Nominal &&
            consec_crc_errors_ >= FailsafeConfig::DEGRADED_CRC_THRESHOLD) {
            return transition(FsmState::Degraded, FaultReason::CrcWarning);
        }
        if (state_ == FsmState::Recovery) {
            return transition(FsmState::Failsafe, FaultReason::ConsecutiveCrcErrors);
        }
        return {};
    }

    TransitionEvent on_tick(uint32_t now_ms, size_t ring_occ_pct) noexcept {
        if (state_ == FsmState::Boot) {
            return {};
        }

        if ((now_ms - last_valid_rx_ms_) >= FailsafeConfig::LINK_TIMEOUT_MS) {
            recovery_streak_ = 0u;
            degraded_clear_streak_ = 0u;
            if (state_ != FsmState::Failsafe) {
                return transition(FsmState::Failsafe, FaultReason::LinkTimeout);
            }
            return {};
        }

        if (state_ == FsmState::Nominal &&
            ring_occ_pct > FailsafeConfig::DEGRADED_RING_PCT) {
            return transition(FsmState::Degraded, FaultReason::RingOverflow);
        }
        return {};
    }

    TransitionEvent on_ring_overflow() noexcept {
        degraded_clear_streak_ = 0u;
        recovery_streak_ = 0u;
        if (state_ == FsmState::Nominal || state_ == FsmState::Recovery) {
            return transition(FsmState::Degraded, FaultReason::RingOverflow);
        }
        return {};
    }

    FsmState state() const noexcept { return state_; }
    FaultReason fault_reason() const noexcept { return fault_reason_; }
    bool safe_outputs_latched() const noexcept {
        return state_ == FsmState::Failsafe || state_ == FsmState::Recovery;
    }
    uint8_t last_seq() const noexcept { return last_seq_; }
    uint8_t consec_crc_errors() const noexcept { return consec_crc_errors_; }
    uint32_t valid_frames() const noexcept { return valid_frames_; }
    uint32_t crc_errors() const noexcept { return crc_errors_; }
    uint16_t seq_drops() const noexcept { return seq_drops_; }
    uint16_t last_rail_mv() const noexcept { return last_rail_mv_; }

private:
    TransitionEvent transition(FsmState target, FaultReason reason) noexcept {
        TransitionEvent ev{};
        if (state_ != target) {
            ev.changed = true;
            ev.prev_state = state_;
            ev.new_state = target;
            ev.reason = reason;
            state_ = target;
            fault_reason_ = reason;
        } else if (reason != FaultReason::None) {
            fault_reason_ = reason;
        }
        return ev;
    }

    FsmState state_{FsmState::Boot};
    FaultReason fault_reason_{FaultReason::None};
    uint8_t last_seq_{0u};
    bool has_rx_seq_{false};
    bool rail_nominal_{true};
    uint8_t consec_crc_errors_{0u};
    uint8_t recovery_streak_{0u};
    uint8_t degraded_clear_streak_{0u};
    uint32_t last_valid_rx_ms_{0u};
    uint32_t valid_frames_{0u};
    uint32_t crc_errors_{0u};
    uint16_t seq_drops_{0u};
    uint16_t last_rail_mv_{3300u};
};

} // namespace failsafe
