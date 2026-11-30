#include "cobs.hpp"
#include "crc16.hpp"
#include "hal_lm3s6965.hpp"
#include "ring_buffer.hpp"

#include <array>
#include <atomic>
#include <cstdint>

namespace {

wire::RingBuffer<uint8_t, 512> g_rx_ring;
wire::CobsStreamDecoder<80> g_decoder;
std::atomic<uint32_t> g_uptime_ms{0u};

bool run_boot_selftest() noexcept {
    const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    if (wire::crc16_ccitt(check, sizeof(check)) != 0x29B1u) {
        return false;
    }
    const uint8_t sample[] = {0x01u, 0x00u, 0x2Au, 0x00u, 0xFFu};
    std::array<uint8_t, 16> enc{};
    const size_t enc_len = wire::cobs_encode(sample, sizeof(sample), enc.data(), enc.size());
    if (enc_len == 0u) {
        return false;
    }
    wire::CobsStreamDecoder<16> dec;
    const uint8_t* frame = nullptr;
    size_t frame_len = 0u;
    for (size_t i = 0u; i < enc_len; ++i) {
        if (dec.feed(enc[i], frame, frame_len) != wire::CobsStatus::Incomplete) {
            return false;
        }
    }
    if (dec.feed(wire::COBS_DELIMITER, frame, frame_len) != wire::CobsStatus::FrameReady) {
        return false;
    }
    if (frame_len != sizeof(sample)) {
        return false;
    }
    for (size_t i = 0u; i < frame_len; ++i) {
        if (frame[i] != sample[i]) {
            return false;
        }
    }
    return true;
}

} // namespace

extern "C" void SysTick_Handler() {
    g_uptime_ms.fetch_add(1u, std::memory_order_relaxed);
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

    if (!run_boot_selftest()) {
        hal::uart0_puts("SELFTEST:FAIL\n");
        while (true) {
            hal::wfi();
        }
    }

    hal::enable_irq();
    hal::uart0_puts("SELFTEST:OK\n");

    while (true) {
        uint8_t byte = 0u;
        while (g_rx_ring.pop(byte)) {
            const uint8_t* frame = nullptr;
            size_t len = 0u;
            if (g_decoder.feed(byte, frame, len) == wire::CobsStatus::FrameReady) {
                std::array<uint8_t, 96> out{};
                const size_t enc_len = wire::cobs_encode(frame, len, out.data(), out.size());
                if (enc_len > 0u) {
                    hal::uart0_write(out.data(), enc_len);
                    hal::uart0_putc(wire::COBS_DELIMITER);
                }
            }
        }
        hal::wfi();
    }
}
