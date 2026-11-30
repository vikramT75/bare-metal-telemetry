#pragma once

#include <cstddef>
#include <cstdint>

namespace hal {

inline volatile uint32_t& reg32(uint32_t addr) noexcept {
    return *reinterpret_cast<volatile uint32_t*>(addr);
}

// --- System Control (SYSCTL) ---
inline constexpr uint32_t SYSCTL_BASE  = 0x400FE000u;
inline constexpr uint32_t SYSCTL_RCC   = SYSCTL_BASE + 0x060u;
inline constexpr uint32_t SYSCTL_RCGC1 = SYSCTL_BASE + 0x104u;
inline constexpr uint32_t RCGC1_UART0  = (1u << 0);

// --- Cortex-M3 SysTick & NVIC ---
inline constexpr uint32_t SYST_CSR   = 0xE000E010u;
inline constexpr uint32_t SYST_RVR   = 0xE000E014u;
inline constexpr uint32_t SYST_CVR   = 0xE000E018u;
inline constexpr uint32_t NVIC_ISER0 = 0xE000E100u;
inline constexpr uint32_t NVIC_ICPR0 = 0xE000E280u;

inline constexpr uint32_t SYST_CSR_ENABLE    = (1u << 0);
inline constexpr uint32_t SYST_CSR_TICKINT   = (1u << 1);
inline constexpr uint32_t SYST_CSR_CLKSOURCE = (1u << 2);

inline constexpr uint32_t IRQ_UART0 = 5u;

// --- LM3S6965 UART0 (PL011-compatible) ---
inline constexpr uint32_t UART0_BASE = 0x4000C000u;
inline constexpr uint32_t UART0_DR   = UART0_BASE + 0x000u;
inline constexpr uint32_t UART0_RSR  = UART0_BASE + 0x004u;
inline constexpr uint32_t UART0_FR   = UART0_BASE + 0x018u;
inline constexpr uint32_t UART0_IBRD = UART0_BASE + 0x024u;
inline constexpr uint32_t UART0_FBRD = UART0_BASE + 0x028u;
inline constexpr uint32_t UART0_LCRH = UART0_BASE + 0x02Cu;
inline constexpr uint32_t UART0_CTL  = UART0_BASE + 0x030u;
inline constexpr uint32_t UART0_IFLS = UART0_BASE + 0x034u;
inline constexpr uint32_t UART0_IM   = UART0_BASE + 0x038u;
inline constexpr uint32_t UART0_MIS  = UART0_BASE + 0x040u;
inline constexpr uint32_t UART0_ICR  = UART0_BASE + 0x044u;

inline constexpr uint32_t UARTFR_RXFE   = (1u << 4);
inline constexpr uint32_t UARTFR_TXFF   = (1u << 5);
inline constexpr uint32_t UARTLCRH_FEN  = (1u << 4);
inline constexpr uint32_t UARTLCRH_WLEN8 = (3u << 5);
inline constexpr uint32_t UARTCTL_EN    = (1u << 0);
inline constexpr uint32_t UARTCTL_TXE   = (1u << 8);
inline constexpr uint32_t UARTCTL_RXE   = (1u << 9);
inline constexpr uint32_t UARTIM_RXIM   = (1u << 4);
inline constexpr uint32_t UARTIM_RTIM   = (1u << 6);

inline constexpr uint32_t SYSCLK_HZ = 12000000u;

inline void systick_init(uint32_t ticks_per_irq) noexcept {
    reg32(SYST_CSR) = 0u;
    reg32(SYST_RVR) = (ticks_per_irq - 1u) & 0x00FFFFFFu;
    reg32(SYST_CVR) = 0u;
    reg32(SYST_CSR) = SYST_CSR_ENABLE | SYST_CSR_TICKINT | SYST_CSR_CLKSOURCE;
}

inline void uart0_init(uint32_t sysclk_hz, uint32_t baud) noexcept {
    reg32(SYSCTL_RCGC1) |= RCGC1_UART0;
    reg32(UART0_CTL) = 0u;

    const uint32_t div_x64 = (sysclk_hz * 4u) / baud;
    reg32(UART0_IBRD) = div_x64 / 64u;
    reg32(UART0_FBRD) = div_x64 % 64u;

    // 8N1, FIFO disabled for single-byte zero-latency RX interrupts
    reg32(UART0_LCRH) = UARTLCRH_WLEN8;
    reg32(UART0_ICR) = 0x7FFu;
    reg32(UART0_IM) = UARTIM_RXIM | UARTIM_RTIM;
    reg32(UART0_CTL) = UARTCTL_EN | UARTCTL_TXE | UARTCTL_RXE;

    reg32(NVIC_ICPR0) = (1u << IRQ_UART0);
    reg32(NVIC_ISER0) = (1u << IRQ_UART0);
}

inline bool uart0_rx_empty() noexcept {
    return (reg32(UART0_FR) & UARTFR_RXFE) != 0u;
}

inline uint8_t uart0_getc_raw() noexcept {
    return static_cast<uint8_t>(reg32(UART0_DR) & 0xFFu);
}

inline void uart0_putc(uint8_t byte) noexcept {
    while ((reg32(UART0_FR) & UARTFR_TXFF) != 0u) {
    }
    reg32(UART0_DR) = static_cast<uint32_t>(byte);
}

inline void uart0_write(const uint8_t* data, size_t len) noexcept {
    for (size_t i = 0; i < len; ++i) {
        uart0_putc(data[i]);
    }
}

inline void uart0_puts(const char* str) noexcept {
    while (*str != '\0') {
        uart0_putc(static_cast<uint8_t>(*str++));
    }
}

inline void enable_irq() noexcept { __asm__ volatile("cpsie i" ::: "memory"); }
inline void disable_irq() noexcept { __asm__ volatile("cpsid i" ::: "memory"); }
inline void wfi() noexcept { __asm__ volatile("wfi" ::: "memory"); }

} // namespace hal
