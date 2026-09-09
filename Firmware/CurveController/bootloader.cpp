#include <Arduino.h>
#include "bootloader.h"

#if !defined(STM32G4xx)
#error "bootloader.cpp assumes the STM32G4 system memory map"
#endif

/*
 * RM0440 memory map: system memory - the ROM bootloader - is 28 kB at
 * 0x1FFF0000. Cortex-M4 has VTOR, so the loader can be pointed at directly and
 * there is no SYSCFG memory remap to arrange first.
 */
static const uint32_t kSystemMemoryBase = 0x1FFF0000UL;

void bootloaderJump(void)
{
    Serial.end();                   // release D+, let the host see the detach
    delay(50);

    __disable_irq();                // quiet while the application is torn down

    HAL_RCC_DeInit();               // clocks back to the reset default
    HAL_DeInit();                   // and every peripheral, USB included

    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;

    /*
     * Mask and clear every peripheral interrupt. A leftover pending IRQ would
     * otherwise fire into the loader's vector table before it is ready for it.
     * G4 tops out around 102 interrupts, so eight registers covers it, and
     * CMSIS sizes both arrays at 16 so this stays in bounds.
     */
    for (uint8_t i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }

    /*
     * Interrupts back ON before the jump, and this line is the whole trick.
     * A jump is not a reset, so PRIMASK stays exactly as we left it - and the
     * ROM loader services USB from an interrupt. Leave it masked and the device
     * attaches, asserts D+ in hardware, then never answers a setup packet: the
     * host reports "Device Descriptor Request Failed" and the board looks dead.
     */
    __enable_irq();

    SCB->VTOR = kSystemMemoryBase;
    const uint32_t sp = *(volatile uint32_t *)kSystemMemoryBase;
    const uint32_t pc = *(volatile uint32_t *)(kSystemMemoryBase + 4U);
    __set_MSP(sp);
    ((void (*)(void))pc)();

    while (1) { }                   // unreachable, but noreturn has to hold
}
