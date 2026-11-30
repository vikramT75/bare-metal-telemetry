#include "../firmware/cobs.hpp"
#include "../firmware/crc16.hpp"
#include "../firmware/failsafe_fsm.hpp"
#include "../firmware/protocol.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <numeric>
#include <poll.h>
#include <random>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

const char* state_name(uint8_t s) noexcept {
    switch (static_cast<failsafe::FsmState>(s)) {
    case failsafe::FsmState::Boot:     return "BOOT";
    case failsafe::FsmState::Nominal:  return "NOMINAL";
    case failsafe::FsmState::Degraded: return "DEGRADED";
    case failsafe::FsmState::Failsafe: return "FAILSAFE";
    case failsafe::FsmState::Recovery: return "RECOVERY";
    default:                           return "UNKNOWN";
    }
}

struct RxFrame {
    Clock::time_point rx_time{};
    protocol::PacketType type{protocol::PacketType::StatusAck};
    protocol::StatusAckPayload ack{};
    protocol::FaultAlertPayload alert{};
};

class QemuUartLink {
public:
    QemuUartLink() = default;
    ~QemuUartLink() { stop(); }

    QemuUartLink(const QemuUartLink&) = delete;
    QemuUartLink& operator=(const QemuUartLink&) = delete;

    bool start(const char* elf_path) noexcept {
        int to_qemu[2]{-1, -1};
        int from_qemu[2]{-1, -1};
        if (pipe(to_qemu) != 0 || pipe(from_qemu) != 0) {
            std::perror("pipe");
            return false;
        }

        const pid_t pid = fork();
        if (pid < 0) {
            std::perror("fork");
            close(to_qemu[0]); close(to_qemu[1]);
            close(from_qemu[0]); close(from_qemu[1]);
            return false;
        }
        if (pid == 0) {
            dup2(to_qemu[0], STDIN_FILENO);
            dup2(from_qemu[1], STDOUT_FILENO);
            close(to_qemu[0]); close(to_qemu[1]);
            close(from_qemu[0]); close(from_qemu[1]);
            execlp("qemu-system-arm", "qemu-system-arm",
                   "-M", "lm3s6965evb",
                   "-kernel", elf_path,
                   "-nographic",
                   "-monitor", "none",
                   "-serial", "stdio",
                   nullptr);
            _exit(127);
        }

        close(to_qemu[0]);
        close(from_qemu[1]);
        tx_fd_ = to_qemu[1];
        rx_fd_ = from_qemu[0];
        child_pid_ = pid;
        fcntl(rx_fd_, F_SETFL, O_NONBLOCK);
        decoder_.reset();
        rx_pos_ = 0u;
        rx_end_ = 0u;
        return true;
    }

    void stop() noexcept {
        if (child_pid_ > 0) {
            kill(child_pid_, SIGTERM);
            waitpid(child_pid_, nullptr, 0);
            child_pid_ = -1;
        }
        if (tx_fd_ >= 0) {
            close(tx_fd_);
            tx_fd_ = -1;
        }
        if (rx_fd_ >= 0) {
            close(rx_fd_);
            rx_fd_ = -1;
        }
    }

    int rx_fd() const noexcept { return rx_fd_; }

    bool write_bytes(const uint8_t* data, size_t len) noexcept {
        size_t sent = 0u;
        while (sent < len) {
            const ssize_t n = write(tx_fd_, data + sent, len - sent);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                return false;
            }
            sent += static_cast<size_t>(n);
        }
        return true;
    }

    bool poll_one_frame(RxFrame& out, int timeout_ms) noexcept {
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        while (true) {
            if (drain_buffered_frame(out)) {
                return true;
            }
            const auto now = Clock::now();
            if (now >= deadline) {
                return false;
            }
            const int rem_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
            struct pollfd pfd{rx_fd_, POLLIN, 0};
            const int pr = poll(&pfd, 1, std::max(1, rem_ms));
            if (pr < 0) {
                if (errno == EINTR) {
                    continue;
                }
                return false;
            }
            if (pr == 0) {
                continue;
            }
            const ssize_t n = read(rx_fd_, rx_buf_.data(), rx_buf_.size());
            if (n > 0) {
                rx_pos_ = 0u;
                rx_end_ = static_cast<size_t>(n);
            } else if (n == 0) {
                return false;
            }
        }
    }

    bool wait_for_boot(int timeout_ms = 2000) noexcept {
        RxFrame f{};
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        while (Clock::now() < deadline) {
            const int rem = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count());
            if (rem <= 0 || !poll_one_frame(f, rem)) {
                break;
            }
            if (f.type == protocol::PacketType::StatusAck &&
                f.ack.state == static_cast<uint8_t>(failsafe::FsmState::Boot)) {
                return true;
            }
        }
        return false;
    }

private:
    bool drain_buffered_frame(RxFrame& out) noexcept {
        while (rx_pos_ < rx_end_) {
            const uint8_t b = rx_buf_[rx_pos_++];
            const uint8_t* raw = nullptr;
            size_t raw_len = 0u;
            if (decoder_.feed(b, raw, raw_len) != wire::CobsStatus::FrameReady) {
                continue;
            }
            protocol::RawFrameView view{};
            if (protocol::parse_raw_frame(raw, raw_len, view) != protocol::ParseResult::Ok) {
                continue;
            }
            out.rx_time = Clock::now();
            out.type = view.type;
            if (view.type == protocol::PacketType::StatusAck &&
                protocol::extract_payload(view, out.ack)) {
                return true;
            }
            if (view.type == protocol::PacketType::FaultAlert &&
                protocol::extract_payload(view, out.alert)) {
                return true;
            }
        }
        return false;
    }

    int tx_fd_{-1};
    int rx_fd_{-1};
    pid_t child_pid_{-1};
    wire::CobsStreamDecoder<protocol::MAX_RAW_FRAME_LEN + 8u> decoder_{};
    std::array<uint8_t, 512> rx_buf_{};
    size_t rx_pos_{0u};
    size_t rx_end_{0u};
};

class HarnessRunner {
public:
    explicit HarnessRunner(QemuUartLink& link) noexcept : link_(link) {}

    bool send_telemetry(uint16_t rail_mv, uint8_t* out_seq = nullptr) noexcept {
        const uint8_t seq = seq_++;
        if (out_seq != nullptr) {
            *out_seq = seq;
        }
        protocol::SensorTelemetryPayload p{{12, -34, 1000}, {5, -2, 1}, 265, rail_mv};
        std::array<uint8_t, protocol::MAX_WIRE_FRAME_LEN> wire{};
        const size_t n = protocol::build_struct_frame(
            seq, protocol::PacketType::SensorTelemetry, p, wire.data(), wire.size());
        return n > 0u && link_.write_bytes(wire.data(), n);
    }

    bool send_and_wait_ack(uint16_t rail_mv, protocol::StatusAckPayload& ack_out,
                           std::vector<protocol::FaultAlertPayload>* alerts = nullptr,
                           int timeout_ms = 250) noexcept {
        uint8_t seq = 0u;
        if (!send_telemetry(rail_mv, &seq)) {
            return false;
        }
        return wait_ack_for_seq(seq, ack_out, alerts, timeout_ms);
    }

    bool wait_ack_for_seq(uint8_t seq, protocol::StatusAckPayload& ack_out,
                          std::vector<protocol::FaultAlertPayload>* alerts = nullptr,
                          int timeout_ms = 250) noexcept {
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        RxFrame f{};
        while (Clock::now() < deadline) {
            const int rem = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count());
            if (rem <= 0 || !link_.poll_one_frame(f, rem)) {
                break;
            }
            if (f.type == protocol::PacketType::FaultAlert && alerts != nullptr) {
                alerts->push_back(f.alert);
            } else if (f.type == protocol::PacketType::StatusAck && f.ack.acked_seq == seq) {
                ack_out = f.ack;
                return true;
            }
        }
        return false;
    }

    bool recover_to_nominal() noexcept {
        protocol::StatusAckPayload ack{};
        for (int i = 0; i < 10; ++i) {
            if (!send_and_wait_ack(3300u, ack)) {
                return false;
            }
            if (ack.state == static_cast<uint8_t>(failsafe::FsmState::Nominal)) {
                return true;
            }
            usleep(4000);
        }
        return ack.state == static_cast<uint8_t>(failsafe::FsmState::Nominal);
    }

    uint8_t next_seq() noexcept { return seq_++; }

private:
    QemuUartLink& link_;
    uint8_t seq_{0u};
};

bool run_scenario_1_nominal(HarnessRunner& runner, QemuUartLink& link) {
    constexpr size_t FRAME_COUNT = 1000u;
    constexpr auto PERIOD = std::chrono::milliseconds(10); // 100 Hz

    if (!runner.recover_to_nominal()) {
        std::printf("[FAIL] Scenario 1: could not enter NOMINAL\n");
        return false;
    }

    protocol::StatusAckPayload baseline{};
    if (!runner.send_and_wait_ack(3300u, baseline)) {
        return false;
    }
    const uint32_t valid_start = baseline.valid_frames;
    const uint32_t err_start = baseline.crc_errors;

    std::array<Clock::time_point, 256> tx_times{};
    std::array<bool, 256> inflight{};
    std::vector<double> rtt_us;
    rtt_us.reserve(FRAME_COUNT);

    size_t acked = 0u;
    uint8_t last_seq = 0u;
    auto next_tx = Clock::now();
    for (size_t i = 0u; i < FRAME_COUNT; ++i) {
        const auto send_time = Clock::now();
        uint8_t seq = 0u;
        if (!runner.send_telemetry(3300u, &seq)) {
            return false;
        }
        tx_times[seq] = send_time;
        inflight[seq] = true;
        last_seq = seq;
        next_tx += PERIOD;

        while (true) {
            const auto now = Clock::now();
            if (now >= next_tx) {
                break;
            }
            const int wait_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(next_tx - now).count());
            RxFrame f{};
            if (!link.poll_one_frame(f, std::max(1, wait_ms))) {
                break;
            }
            if (f.type == protocol::PacketType::StatusAck && inflight[f.ack.acked_seq]) {
                inflight[f.ack.acked_seq] = false;
                const double us = static_cast<double>(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        f.rx_time - tx_times[f.ack.acked_seq]).count());
                rtt_us.push_back(us);
                ++acked;
            }
        }
    }

    // Drain final in-flight ACK(s)
    const auto drain_end = Clock::now() + std::chrono::milliseconds(100);
    while (acked < FRAME_COUNT && Clock::now() < drain_end) {
        RxFrame f{};
        if (link.poll_one_frame(f, 20) &&
            f.type == protocol::PacketType::StatusAck && inflight[f.ack.acked_seq]) {
            inflight[f.ack.acked_seq] = false;
            const double us = static_cast<double>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    f.rx_time - tx_times[f.ack.acked_seq]).count());
            rtt_us.push_back(us);
            ++acked;
            if (f.ack.acked_seq == last_seq && acked == FRAME_COUNT) {
                baseline = f.ack;
            }
        }
    }

    protocol::StatusAckPayload final_ack{};
    if (!runner.send_and_wait_ack(3300u, final_ack)) {
        return false;
    }

    std::sort(rtt_us.begin(), rtt_us.end());
    const double mean_us = std::accumulate(rtt_us.begin(), rtt_us.end(), 0.0) /
                           static_cast<double>(rtt_us.size());
    const double p95_us = rtt_us[(rtt_us.size() * 95u) / 100u];
    const double max_us = rtt_us.back();

    const uint32_t valid_delta = final_ack.valid_frames - valid_start - 1u;
    const uint32_t crc_delta = final_ack.crc_errors - err_start;
    const bool pass = (acked == FRAME_COUNT && valid_delta == FRAME_COUNT &&
                       crc_delta == 0u && final_ack.seq_drops == 0u &&
                       final_ack.ring_overflows == 0u &&
                       final_ack.state == static_cast<uint8_t>(failsafe::FsmState::Nominal));

    std::printf("[%s] Scenario 1 (Nominal 100Hz): %zu/%zu ACKed, drops=%u, crc_err=%u, "
                "RTT mean=%.0fus p95=%.0fus max=%.0fus\n",
                pass ? "PASS" : "FAIL", acked, FRAME_COUNT,
                final_ack.seq_drops, crc_delta, mean_us, p95_us, max_us);
    return pass;
}

bool run_scenario_2_bitflips(HarnessRunner& runner, QemuUartLink& link) {
    constexpr size_t TRIALS = 100u;
    if (!runner.recover_to_nominal()) {
        return false;
    }

    protocol::StatusAckPayload pre{};
    if (!runner.send_and_wait_ack(3300u, pre)) {
        return false;
    }

    std::mt19937 rng(0x5EED1234u);
    std::uniform_int_distribution<size_t> pos_dist(0u, 20u);
    std::uniform_int_distribution<int> bits_dist(1, 3);

    bool saw_degraded = false;
    bool saw_failsafe = false;

    for (size_t i = 0u; i < TRIALS; ++i) {
        protocol::SensorTelemetryPayload p{{10, 20, 1000}, {0, 0, 0}, 250, 3300u};
        std::array<uint8_t, protocol::MAX_RAW_FRAME_LEN> raw{};
        raw[0] = runner.next_seq();
        raw[1] = static_cast<uint8_t>(protocol::PacketType::SensorTelemetry);
        raw[2] = static_cast<uint8_t>(sizeof(p));
        std::memcpy(raw.data() + 3u, &p, sizeof(p));
        const size_t crc_off = 3u + sizeof(p);
        const uint16_t crc = wire::crc16_ccitt(raw.data(), crc_off);
        raw[crc_off] = static_cast<uint8_t>(crc & 0xFFu);
        raw[crc_off + 1u] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

        // Corrupt 1..3 bit patterns outside the length byte to hit CRC-16 directly.
        const int flips = bits_dist(rng);
        uint8_t mask = 0u;
        for (int b = 0; b < flips; ++b) {
            mask = static_cast<uint8_t>(mask | (1u << (rng() % 8u)));
        }
        size_t pos = pos_dist(rng);
        if (pos == 2u) {
            pos = 4u;
        }
        raw[pos] ^= (mask == 0u ? 0x01u : mask);

        std::array<uint8_t, protocol::MAX_WIRE_FRAME_LEN> wire{};
        const size_t enc = wire::cobs_encode(raw.data(), crc_off + 2u, wire.data(), wire.size() - 1u);
        wire[enc] = wire::COBS_DELIMITER;
        if (!link.write_bytes(wire.data(), enc + 1u)) {
            return false;
        }

        RxFrame f{};
        while (link.poll_one_frame(f, 3)) {
            if (f.type == protocol::PacketType::FaultAlert) {
                if (f.alert.new_state == static_cast<uint8_t>(failsafe::FsmState::Degraded)) {
                    saw_degraded = true;
                } else if (f.alert.new_state == static_cast<uint8_t>(failsafe::FsmState::Failsafe)) {
                    saw_failsafe = true;
                }
            }
        }
    }

    // Verify zero parser hangs: recover with 6 healthy frames.
    if (!runner.recover_to_nominal()) {
        std::printf("[FAIL] Scenario 2: parser failed to recover after bit-flips\n");
        return false;
    }

    protocol::StatusAckPayload post{};
    if (!runner.send_and_wait_ack(3300u, post)) {
        return false;
    }

    const uint32_t err_delta = post.crc_errors - pre.crc_errors;
    // Only the 6 recovery frames + 1 post check frame should be counted valid.
    const uint32_t valid_delta = post.valid_frames - pre.valid_frames;
    const bool pass = (err_delta == TRIALS && valid_delta == 7u && saw_degraded && saw_failsafe);
    std::printf("[%s] Scenario 2 (Bit-Flips): %u/%zu rejected (100%% CRC-16 catch), "
                "valid_post=%u, degraded=%d failsafe=%d\n",
                pass ? "PASS" : "FAIL", err_delta, TRIALS, valid_delta,
                saw_degraded ? 1 : 0, saw_failsafe ? 1 : 0);
    return pass;
}

bool run_scenario_3_truncation(HarnessRunner& runner, QemuUartLink& link) {
    constexpr size_t TRIALS = 40u;
    if (!runner.recover_to_nominal()) {
        return false;
    }

    size_t resync_ok = 0u;
    for (size_t i = 0u; i < TRIALS; ++i) {
        // Part A: truncated COBS frame followed by 0x00 delimiter
        protocol::SensorTelemetryPayload p{{1, 2, 3}, {4, 5, 6}, 250, 3300u};
        std::array<uint8_t, protocol::MAX_WIRE_FRAME_LEN> wire{};
        const size_t n = protocol::build_struct_frame(
            runner.next_seq(), protocol::PacketType::SensorTelemetry, p, wire.data(), wire.size());
        const size_t cut = 3u + (i % (n - 5u));
        if (!link.write_bytes(wire.data(), cut)) {
            return false;
        }
        const uint8_t delim = wire::COBS_DELIMITER;
        if (!link.write_bytes(&delim, 1u)) {
            return false;
        }

        // Next valid frame must resynchronize cleanly and be ACKed!
        protocol::StatusAckPayload ack{};
        if (runner.send_and_wait_ack(3300u, ack)) {
            ++resync_ok;
        }
        usleep(3000);
        if (ack.state != static_cast<uint8_t>(failsafe::FsmState::Nominal)) {
            (void)runner.recover_to_nominal();
        }
    }

    // Part B: missing delimiter between frame A and frame B, followed by valid frame C
    size_t missing_delim_ok = 0u;
    for (size_t i = 0u; i < 10u; ++i) {
        protocol::SensorTelemetryPayload p{{1, 2, 3}, {4, 5, 6}, 250, 3300u};
        std::array<uint8_t, protocol::MAX_WIRE_FRAME_LEN> wA{}, wB{};
        const size_t nA = protocol::build_struct_frame(
            runner.next_seq(), protocol::PacketType::SensorTelemetry, p, wA.data(), wA.size());
        const size_t nB = protocol::build_struct_frame(
            runner.next_seq(), protocol::PacketType::SensorTelemetry, p, wB.data(), wB.size());

        // Omit trailing 0x00 of frame A, immediately append frame B (with 0x00)
        if (!link.write_bytes(wA.data(), nA - 1u) || !link.write_bytes(wB.data(), nB)) {
            return false;
        }
        usleep(3000);
        protocol::StatusAckPayload ackC{};
        if (runner.send_and_wait_ack(3300u, ackC)) {
            ++missing_delim_ok;
        }
        if (ackC.state != static_cast<uint8_t>(failsafe::FsmState::Nominal)) {
            (void)runner.recover_to_nominal();
        }
    }

    const bool pass = (resync_ok == TRIALS && missing_delim_ok == 10u);
    std::printf("[%s] Scenario 3 (Truncation/Missing Delimiter): truncated_resync=%zu/%zu, "
                "missing_delim_resync=%zu/10\n",
                pass ? "PASS" : "FAIL", resync_ok, TRIALS, missing_delim_ok);
    return pass;
}

bool run_scenario_4_stall(HarnessRunner& runner, QemuUartLink& link) {
    constexpr size_t TRIALS = 5u;
    std::vector<uint32_t> fw_latencies_ms;
    std::vector<double> host_latencies_ms;

    for (size_t t = 0u; t < TRIALS; ++t) {
        if (!runner.recover_to_nominal()) {
            return false;
        }
        protocol::StatusAckPayload ack{};
        if (!runner.send_and_wait_ack(3300u, ack)) {
            return false;
        }
        const auto host_t0 = Clock::now();
        const uint32_t fw_t0 = ack.uptime_ms;

        // Halt transmission and wait for deterministic LINK_TIMEOUT_MS=50ms FAILSAFE trip
        bool tripped = false;
        RxFrame f{};
        const auto deadline = Clock::now() + std::chrono::milliseconds(250);
        while (Clock::now() < deadline) {
            if (link.poll_one_frame(f, 150) &&
                f.type == protocol::PacketType::FaultAlert &&
                f.alert.new_state == static_cast<uint8_t>(failsafe::FsmState::Failsafe) &&
                f.alert.fault_reason == static_cast<uint8_t>(failsafe::FaultReason::LinkTimeout)) {
                const uint32_t fw_dt = f.alert.uptime_ms - fw_t0;
                const double host_dt = static_cast<double>(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        f.rx_time - host_t0).count()) / 1000.0;
                fw_latencies_ms.push_back(fw_dt);
                host_latencies_ms.push_back(host_dt);
                tripped = true;
                break;
            }
        }
        if (!tripped) {
            std::printf("[FAIL] Scenario 4: link timeout did not trip FAILSAFE\n");
            return false;
        }
    }

    const uint32_t fw_max = *std::max_element(fw_latencies_ms.begin(), fw_latencies_ms.end());
    const uint32_t fw_min = *std::min_element(fw_latencies_ms.begin(), fw_latencies_ms.end());
    const double host_max = *std::max_element(host_latencies_ms.begin(), host_latencies_ms.end());
    const double host_avg = std::accumulate(host_latencies_ms.begin(), host_latencies_ms.end(), 0.0) /
                            static_cast<double>(host_latencies_ms.size());

    const bool pass = (fw_min >= 50u && fw_max <= 51u && host_max <= 55.0);
    std::printf("[%s] Scenario 4 (Link Stall 50ms): fw_trip=[%u..%u]ms, "
                "host_trip avg=%.2fms max=%.2fms\n",
                pass ? "PASS" : "FAIL", fw_min, fw_max, host_avg, host_max);
    return pass;
}

bool run_scenario_5_brownout(HarnessRunner& runner, QemuUartLink& link) {
    if (!runner.recover_to_nominal()) {
        return false;
    }

    // 1. Inject brown-out telemetry (2850 mV < 3000 mV)
    std::vector<protocol::FaultAlertPayload> alerts;
    protocol::StatusAckPayload ack{};
    if (!runner.send_and_wait_ack(2850u, ack, &alerts)) {
        return false;
    }

    const bool immediate_trip =
        !alerts.empty() &&
        alerts.back().new_state == static_cast<uint8_t>(failsafe::FsmState::Failsafe) &&
        alerts.back().fault_reason == static_cast<uint8_t>(failsafe::FaultReason::BrownOut) &&
        ack.state == static_cast<uint8_t>(failsafe::FsmState::Failsafe);

    // 2. Verify hysteresis: 4 healthy frames remain FAILSAFE, 5th enters RECOVERY, 6th NOMINAL
    bool hysteresis_ok = true;
    for (int i = 1; i <= 4; ++i) {
        usleep(4000);
        if (!runner.send_and_wait_ack(3300u, ack) ||
            ack.state != static_cast<uint8_t>(failsafe::FsmState::Failsafe)) {
            hysteresis_ok = false;
        }
    }
    usleep(4000);
    alerts.clear();
    if (!runner.send_and_wait_ack(3300u, ack, &alerts) ||
        ack.state != static_cast<uint8_t>(failsafe::FsmState::Recovery) ||
        alerts.empty() || alerts.back().new_state != static_cast<uint8_t>(failsafe::FsmState::Recovery)) {
        hysteresis_ok = false;
    }
    usleep(4000);
    if (!runner.send_and_wait_ack(3300u, ack) ||
        ack.state != static_cast<uint8_t>(failsafe::FsmState::Nominal)) {
        hysteresis_ok = false;
    }

    // 3. Verify hysteresis resets if interrupted mid-recovery by a bad CRC frame
    alerts.clear();
    if (!runner.send_and_wait_ack(2850u, ack, &alerts) ||
        ack.state != static_cast<uint8_t>(failsafe::FsmState::Failsafe)) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        usleep(4000);
        if (!runner.send_and_wait_ack(3300u, ack) ||
            ack.state != static_cast<uint8_t>(failsafe::FsmState::Failsafe)) {
            hysteresis_ok = false;
        }
    }
    // Inject one corrupted frame to reset recovery streak back to 0
    const uint8_t bad_raw[5] = {runner.next_seq(), 0x02u, 0x00u, 0x00u, 0x00u};
    std::array<uint8_t, 16> bad_wire{};
    const size_t blen = wire::cobs_encode(bad_raw, sizeof(bad_raw), bad_wire.data(), bad_wire.size() - 1u);
    bad_wire[blen] = wire::COBS_DELIMITER;
    if (!link.write_bytes(bad_wire.data(), blen + 1u)) {
        return false;
    }
    usleep(4000);
    for (int i = 1; i <= 4; ++i) {
        if (!runner.send_and_wait_ack(3300u, ack) ||
            ack.state != static_cast<uint8_t>(failsafe::FsmState::Failsafe)) {
            hysteresis_ok = false;
        }
        usleep(4000);
    }
    if (!runner.send_and_wait_ack(3300u, ack) ||
        ack.state != static_cast<uint8_t>(failsafe::FsmState::Recovery)) {
        hysteresis_ok = false;
    }
    usleep(4000);
    if (!runner.send_and_wait_ack(3300u, ack) ||
        ack.state != static_cast<uint8_t>(failsafe::FsmState::Nominal)) {
        hysteresis_ok = false;
    }

    const bool pass = immediate_trip && hysteresis_ok;
    std::printf("[%s] Scenario 5 (Brown-Out 2850mV & N=5 Hysteresis): immediate_trip=%d, "
                "hysteresis_reset_verified=%d, final=%s\n",
                pass ? "PASS" : "FAIL", immediate_trip ? 1 : 0, hysteresis_ok ? 1 : 0,
                state_name(ack.state));
    return pass;
}

} // namespace

int main(int argc, char** argv) {
    const char* elf_path = (argc > 1) ? argv[1] : "build/telemetry_fw.elf";

    QemuUartLink link;
    if (!link.start(elf_path)) {
        std::fprintf(stderr, "Failed to launch qemu-system-arm for %s\n", elf_path);
        return 1;
    }
    if (!link.wait_for_boot(2000)) {
        std::fprintf(stderr, "Timed out waiting for firmware BOOT frame\n");
        return 1;
    }
    std::printf("[INFO] Connected to QEMU LM3S6965 virtual UART (%s)\n", elf_path);

    HarnessRunner runner(link);
    bool all_ok = true;
    all_ok &= run_scenario_1_nominal(runner, link);
    all_ok &= run_scenario_2_bitflips(runner, link);
    all_ok &= run_scenario_3_truncation(runner, link);
    all_ok &= run_scenario_4_stall(runner, link);
    all_ok &= run_scenario_5_brownout(runner, link);

    std::printf("\n=== HARNESS SUMMARY: %s ===\n", all_ok ? "ALL 5 SCENARIOS PASSED" : "FAILED");
    return all_ok ? 0 : 1;
}
