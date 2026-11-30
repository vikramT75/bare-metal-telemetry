#include "cobs.hpp"
#include "crc16.hpp"
#include "failsafe_fsm.hpp"
#include "hal_lm3s6965.hpp"
#include "protocol.hpp"
#include "ring_buffer.hpp"

#include <array>
#include <atomic>
#include <cstdint>

namespace {

wire::RingBuffer<uint8_t, 512> g_rx_ring;
wire::CobsStreamDecoder<protocol::MAX_RAW_FRAME_LEN + 8u> g_decoder;
failsafe::FailsafeFsm g_fsm;
std::atomic<uint32_t> g_uptime_ms{0u};
uint8_t g_tx_seq = 0u;

void send_status_ack(uint32_t now_ms, uint8_t acked_seq) noexcept {
    protocol::StatusAckPayload ack{};
    ack.state = static_cast<uint8_t>(g_fsm.state());
    ack.fault_reason = static_cast<uint8_t>(g_fsm.fault_reason());
    ack.acked_seq = acked_seq;
    ack.consec_crc_errors = g_fsm.consec_crc_errors();
    ack.uptime_ms = now_ms;
    ack.valid_frames = g_fsm.valid_frames();
    ack.crc_errors = g_fsm.crc_errors();
    ack.seq_drops = g_fsm.seq_drops();
    const uint32_t ovf = g_rx_ring.overflow_count();
    ack.ring_overflows = static_cast<uint16_t>(ovf > 0xFFFFu ? 0xFFFFu : ovf);

    std::array<uint8_t, protocol::MAX_WIRE_FRAME_LEN> wire_buf{};
    const size_t n = protocol::build_struct_frame(
        g_tx_seq++, protocol::PacketType::StatusAck, ack, wire_buf.data(), wire_buf.size());
    if (n > 0u) {
        hal::uart0_write(wire_buf.data(), n);
    }
}

void send_fault_alert(uint32_t now_ms, const failsafe::TransitionEvent& ev) noexcept {
    if (!ev.changed) {
        return;
    }
    protocol::FaultAlertPayload alert{};
    alert.new_state = static_cast<uint8_t>(ev.new_state);
    alert.prev_state = static_cast<uint8_t>(ev.prev_state);
    alert.fault_reason = static_cast<uint8_t>(ev.reason);
    alert.last_seq = g_fsm.last_seq();
    alert.uptime_ms = now_ms;
    alert.rail_mv = g_fsm.last_rail_mv();
    const uint32_t errs = g_fsm.crc_errors();
    alert.crc_errors = static_cast<uint16_t>(errs > 0xFFFFu ? 0xFFFFu : errs);

    std::array<uint8_t, protocol::MAX_WIRE_FRAME_LEN> wire_buf{};
    const size_t n = protocol::build_struct_frame(
        g_tx_seq++, protocol::PacketType::FaultAlert, alert, wire_buf.data(), wire_buf.size());
    if (n > 0u) {
        hal::uart0_write(wire_buf.data(), n);
    }
}

void handle_decoded_frame(uint32_t now_ms, const uint8_t* raw, size_t raw_len,
                          size_t ring_occ_pct) noexcept {
    protocol::RawFrameView view{};
    if (protocol::parse_raw_frame(raw, raw_len, view) != protocol::ParseResult::Ok) {
        const auto ev = g_fsm.on_rx_error(now_ms);
        send_fault_alert(now_ms, ev);
        return;
    }

    failsafe::TransitionEvent ev{};
    if (view.type == protocol::PacketType::SensorTelemetry) {
        protocol::SensorTelemetryPayload telem{};
        if (!protocol::extract_payload(view, telem)) {
            send_fault_alert(now_ms, g_fsm.on_rx_error(now_ms));
            return;
        }
        ev = g_fsm.on_valid_frame(now_ms, view.seq, true, telem.rail_mv, ring_occ_pct);
    } else if (view.type == protocol::PacketType::Heartbeat) {
        protocol::HeartbeatPayload hb{};
        if (!protocol::extract_payload(view, hb)) {
            send_fault_alert(now_ms, g_fsm.on_rx_error(now_ms));
            return;
        }
        ev = g_fsm.on_valid_frame(now_ms, view.seq, false, 0u, ring_occ_pct);
    } else {
        return;
    }

    send_fault_alert(now_ms, ev);
    send_status_ack(g_uptime_ms.load(std::memory_order_relaxed), view.seq);
}

} // namespace

extern "C" void SysTick_Handler() {
    const uint32_t ticks = g_uptime_ms.load(std::memory_order_relaxed);
    g_uptime_ms.store(ticks + 1u, std::memory_order_relaxed);
}

extern "C" void UART0_IRQHandler() {
    while (!hal::uart0_rx_empty()) {
        (void)g_rx_ring.push(hal::uart0_getc_raw());
    }
    hal::reg32(hal::UART0_ICR) = hal::UARTIM_RXIM | hal::UARTIM_RTIM;
}

int main() {
    hal::uart0_init(hal::SYSCLK_HZ, 115200u);
    hal::systick_init(hal::SYSCLK_HZ / 1000u);
    hal::enable_irq();

    // Emit initial BOOT status frame so host knows UART0 and SysTick are active.
    send_status_ack(g_uptime_ms.load(std::memory_order_relaxed), 0u);

    uint32_t last_tick_seen = g_uptime_ms.load(std::memory_order_relaxed);
    uint32_t last_overflow_count = 0u;
    while (true) {
        const uint32_t now_ms = g_uptime_ms.load(std::memory_order_relaxed);
        const size_t ring_occ_pct = g_rx_ring.occupancy_percent();
        const uint32_t ovf_now = g_rx_ring.overflow_count();
        if (ovf_now != last_overflow_count) {
            last_overflow_count = ovf_now;
            send_fault_alert(now_ms, g_fsm.on_ring_overflow());
        }

        uint8_t byte = 0u;
        while (g_rx_ring.pop(byte)) {
            const uint8_t* raw_frame = nullptr;
            size_t raw_len = 0u;
            const wire::CobsStatus status = g_decoder.feed(byte, raw_frame, raw_len);
            if (status == wire::CobsStatus::FrameError) {
                const uint32_t err_ms = g_uptime_ms.load(std::memory_order_relaxed);
                send_fault_alert(err_ms, g_fsm.on_rx_error(err_ms));
            } else if (status == wire::CobsStatus::FrameReady) {
                const uint32_t rx_ms = g_uptime_ms.load(std::memory_order_relaxed);
                handle_decoded_frame(rx_ms, raw_frame, raw_len, ring_occ_pct);
            }
        }

        if (now_ms != last_tick_seen) {
            last_tick_seen = now_ms;
            const auto ev = g_fsm.on_tick(now_ms, g_rx_ring.occupancy_percent());
            send_fault_alert(now_ms, ev);
        }

        if (g_rx_ring.empty() &&
            g_uptime_ms.load(std::memory_order_relaxed) == last_tick_seen) {
            hal::wfi();
        }
    }
}
