#include <cstdint>

extern "C" {
extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

using InitFn = void (*)();
extern InitFn _sinit_array[];
extern InitFn _einit_array[];

int main();
void Reset_Handler();
void Default_Handler();
}

#define WEAK_ALIAS(name) \
    void name() __attribute__((weak, alias("Default_Handler")))

extern "C" {
WEAK_ALIAS(NMI_Handler);
WEAK_ALIAS(HardFault_Handler);
WEAK_ALIAS(MemManage_Handler);
WEAK_ALIAS(BusFault_Handler);
WEAK_ALIAS(UsageFault_Handler);
WEAK_ALIAS(SVCall_Handler);
WEAK_ALIAS(DebugMon_Handler);
WEAK_ALIAS(PendSV_Handler);
WEAK_ALIAS(SysTick_Handler);
WEAK_ALIAS(UART0_IRQHandler);
}

extern "C" void Default_Handler() {
    while (true) {
        __asm__ volatile("wfi");
    }
}

extern "C" void Reset_Handler() {
    const uint32_t* src = &_sidata;
    uint32_t* dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    uint32_t* bss = &_sbss;
    while (bss < &_ebss) {
        *bss++ = 0u;
    }

    for (InitFn* fn = _sinit_array; fn < _einit_array; ++fn) {
        (*fn)();
    }

    (void)main();
    while (true) {
        __asm__ volatile("wfi");
    }
}

using IsrEntry = void (*)();

struct VectorTable {
    uint32_t* initial_sp;
    IsrEntry handlers[47];
};

__attribute__((section(".isr_vector"), used))
const VectorTable g_vector_table = {
    &_estack,
    {
        Reset_Handler,      // 1: Reset
        NMI_Handler,        // 2: NMI
        HardFault_Handler,  // 3: HardFault
        MemManage_Handler,  // 4: MemManage
        BusFault_Handler,   // 5: BusFault
        UsageFault_Handler, // 6: UsageFault
        nullptr,            // 7: Reserved
        nullptr,            // 8: Reserved
        nullptr,            // 9: Reserved
        nullptr,            // 10: Reserved
        SVCall_Handler,     // 11: SVCall
        DebugMon_Handler,   // 12: DebugMon
        nullptr,            // 13: Reserved
        PendSV_Handler,     // 14: PendSV
        SysTick_Handler,    // 15: SysTick
        Default_Handler,    // IRQ 0: GPIO Port A
        Default_Handler,    // IRQ 1: GPIO Port B
        Default_Handler,    // IRQ 2: GPIO Port C
        Default_Handler,    // IRQ 3: GPIO Port D
        Default_Handler,    // IRQ 4: GPIO Port E
        UART0_IRQHandler,   // IRQ 5: UART0
    }
};
