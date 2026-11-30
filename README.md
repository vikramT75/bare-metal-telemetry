# Bare-Metal Telemetry & Fault-Tolerant Firmware Engine

Zero-heap, freestanding C++17 telemetry framing and failsafe state machine targeting an **ARM Cortex-M3** (`TI Stellaris LM3S6965`, 256 KB Flash / 64 KB SRAM), paired with a C++20 POSIX host fault-injection harness running end-to-end over QEMU virtual UART.

## Architecture

```text
+-----------------------------------+       UART0 (115200 baud)       +----------------------------------------+
|       C++20 Host Harness          | ==============================> |      ARM Cortex-M3 (LM3S6965)          |
|  - Sensor & Heartbeat Generator   |                                 |  - UART0_IRQHandler -> SPSC Ring (512B)|
|  - Fault Injector (Bit-flips,     | <============================== |  - COBS Stream Decoder + CRC-16/CCITT  |
|    Truncations, Stalls, Brownout) |      StatusAck / FaultAlert     |  - 1 kHz SysTick + Failsafe FSM        |
+-----------------------------------+                                 +----------------------------------------+
```

### Key Design Choices
* **Zero Dynamic Allocation:** Compiled with `-ffreestanding -nostdlib -fno-exceptions -fno-rtti`. All buffers, packet views, and state machines use static storage (`std::array`) with zero `new`/`malloc` calls.
* **Lock-Free ISR Ingestion:** `wire::RingBuffer<uint8_t, 512>` bridges `UART0_IRQHandler` (producer) and the main loop (consumer) using `std::atomic` acquire/release memory ordering and power-of-two bitmask indexing, with single-writer `load`/`store` counters avoiding `LDREX`/`STREX` loops in ISR context.
* **Self-Synchronizing Wire Protocol:** Consistent Overhead Byte Stuffing (**COBS**, `0x00` delimiter) wraps `[seq:1B][type:1B][len:1B][payload:0..64B][crc16:2B LE]` frames protected by **CRC-16/CCITT-FALSE** (`poly=0x1021`, `init=0xFFFF`, compile-time verified against `"123456789" -> 0x29B1`), shared directly between firmware and host harness.
* **Deterministic Failsafe FSM:** Driven by a 1 ms `SysTick` timebase (`Boot -> Nominal -> Degraded -> Failsafe -> Recovery`) with configurable hysteresis (`N=3` frames to clear `Degraded`, `N=5` consecutive healthy frames to exit `Failsafe`).

## Memory Footprint (`arm-none-eabi-size`)

| Build Configuration | `.isr_vector` | `.text` | `.rodata` | `.data` | `.bss` | Total Flash (`text+data`) | Total SRAM (`data+bss`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **LUT CRC-16** (`CRC_BITWISE=0`) | 192 B | 2,044 B | 512 B | 24 B | 620 B | **2,772 B** (1.06%) | **644 B** (0.98%) |
| **Bitwise CRC-16** (`CRC_BITWISE=1`) | 192 B | 2,048 B | 0 B | 24 B | 620 B | **2,264 B** (0.86%) | **644 B** (0.98%) |

*Switching from the 256-entry lookup table to bitwise CRC-16 saves **508 bytes of Flash** (`512 B` `.rodata` removed, `+4 B` `.text`) at the cost of higher per-byte CPU cycles.*

## Fault-Injection & Verification Results (`QEMU lm3s6965evb`)

| Scenario | Fault Injected | Measured Result | Status |
| :--- | :--- | :--- | :---: |
| **1. Nominal 100 Hz Stream** | 1,000 telemetry frames at 100 Hz | `1000/1000` ACKed, `0` drops, RTT mean `1223 µs` (`p95 2102 µs`, `max 3633 µs`) | PASS |
| **2. Random Bit-Flips** | 100 corrupted frames (1–3 bit flips) | `100/100` rejected (100% CRC-16 catch rate), deterministic `Degraded -> Failsafe` escalation | PASS |
| **3. Frame Truncation & Framing Loss** | 40 truncated + 10 missing-delimiter frames | `40/40` & `10/10` immediate COBS resynchronization on next `0x00` delimiter | PASS |
| **4. Link Stall (Watchdog Timeout)** | Silent link > `50 ms` (5 trials) | Firmware `LinkTimeout` trip in **`50 ms`** (`[50..50] ms`), host-observed avg `47.76 ms` (`max 48.01 ms`) | PASS |
| **5. Rail Brown-Out & Hysteresis** | Voltage drop to `2850 mV` (`< 3000 mV`) | Immediate single-frame `Failsafe` trip; `N=5` consecutive nominal frames required for recovery (reset verified on mid-recovery CRC fault) | PASS |

## Repository Layout

```text
├── Makefile                    # Cross-compilation, size reporting, unit/harness & QEMU targets
├── linker.ld                   # Cortex-M3 256K Flash / 64K SRAM memory map (no heap)
├── firmware/
│   ├── startup.cpp             # Vector table, Reset_Handler (.data/.bss/.init_array), freestanding libc mem*
│   ├── hal_lm3s6965.hpp        # Memory-mapped SYSCTL, SysTick, NVIC, and UART0 register HAL
│   ├── ring_buffer.hpp         # Lock-free static SPSC ring buffer template
│   ├── cobs.hpp                # Zero-allocation COBS encoder & streaming decoder
│   ├── crc16.hpp               # CRC-16/CCITT-FALSE (constexpr 512B LUT + bitwise toggle)
│   ├── protocol.hpp            # Shared packed wire structs, serializer, and CRC validator
│   ├── failsafe_fsm.hpp        # Deterministic state machine & fault counters
│   └── main.cpp                # UART0/SysTick ISRs + deterministic control superloop
└── host/
    ├── unit_tests.cpp          # Native C++20 unit tests (CRC-16, COBS, RingBuffer, FSM)
    └── fault_harness.cpp       # C++20 POSIX pipe/fork/execlp QEMU driver & fault-injection suite
```

## Build & Run

Requires `gcc-arm-none-eabi`, `qemu-system-arm`, `g++` (C++20), and `make`.

```bash
# Build firmware ELF/BIN, host fault-injection harness, and print memory usage
make all

# Run host unit tests and end-to-end QEMU UART fault-injection suite
make test

# Build with bitwise CRC-16 instead of the 512B lookup table
make clean && make size CRC_BITWISE=1

# Boot firmware directly in QEMU with raw binary UART0 attached to stdio
make qemu
```
