#include "hal_lm3s6965.hpp"

#include <atomic>
#include <cstdint>

namespace {

std::atomic<uint32_t> g_uptime_ms{0u};
std::atomic<uint32_t> g_rx_count{0u};
std::atomic<uint8_t> g_last_rx_byte{0u};
std::atomic<bool> g_rx_ready{false};

void write_u32_dec(uint32_t val) noexcept {
    char buf[10];
    size_t idx = 0u;
    if (val == 0u) {
        hal::uart0_putc('0');
        return;
    }
    while (val > 0u) {
        buf[idx++] = static_cast<char>('0' + (val % 10u));
        val /= 10u;
    }
    while (idx > 0u) {
        hal::uart0_putc(static_cast<uint8_t>(buf[--idx]));
    }
}

} // namespace

extern "C" void SysTick_Handler() {
    g_uptime_ms.fetch_add(1u, std::memory_order_relaxed);
}

extern "C" void UART0_IRQHandler() {
    while (!hal::uart0_rx_empty()) {
        const uint8_t b = hal::uart0_getc_raw();
        g_last_rx_byte.store(b, std::memory_order_relaxed);
        g_rx_ready.store(true, std::memory_order_release);
        g_rx_count.fetch_add(1u, std::memory_order_relaxed);
    }
    hal::reg32(hal::UART0_ICR) = hal::UARTIM_RXIM | hal::UARTIM_RTIM;
}

int main() {
    hal::uart0_init(hal::SYSCLK_HZ, 115200u);
    hal::systick_init(hal::SYSCLK_HZ / 1000u);
    hal::enable_irq();

    hal::uart0_puts("BOOT:LM3S6965:OK\n");

    uint32_t next_tick_ms = 250u;
    while (true) {
        if (g_rx_ready.exchange(false, std::memory_order_acquire)) {
            const uint8_t b = g_last_rx_byte.load(std::memory_order_relaxed);
            hal::uart0_puts("RX:");
            hal::uart0_putc(b);
            hal::uart0_puts("\n");
        }

        const uint32_t now = g_uptime_ms.load(std::memory_order_relaxed);
        if (static_cast<int32_t>(now - next_tick_ms) >= 0) {
            hal::uart0_puts("TICK:");
            write_u32_dec(now);
            hal::uart0_puts("\n");
            next_tick_ms = now + 250u;
        }
        hal::wfi();
    }
}
