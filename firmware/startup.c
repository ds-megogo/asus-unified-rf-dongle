#include "nrf52820.h"

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

extern int main(void);
void Reset_Handler(void);
void Default_Handler(void);
void HardFault_Handler(void);
void RADIO_IRQHandler(void)  __attribute__((weak, alias("Default_Handler")));
void TIMER0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIMER1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIMER2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIMER3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void WDT_IRQHandler(void)    __attribute__((weak, alias("Default_Handler")));
void USBD_IRQHandler(void)   __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[64] = {
    [0]  = (uint32_t)&_estack,
    [1]  = (uint32_t)Reset_Handler,
    [2]  = (uint32_t)Default_Handler,
    [3]  = (uint32_t)HardFault_Handler,
    [4]  = (uint32_t)HardFault_Handler,
    [5]  = (uint32_t)HardFault_Handler,
    [6]  = (uint32_t)HardFault_Handler,
    [11] = (uint32_t)Default_Handler,
    [14] = (uint32_t)Default_Handler,
    [15] = (uint32_t)Default_Handler,
    /* External IRQs (index = 16 + IRQ) */
    [16 + IRQ_RADIO]  = (uint32_t)RADIO_IRQHandler,
    [16 + IRQ_TIMER0] = (uint32_t)TIMER0_IRQHandler,
    [16 + IRQ_TIMER1] = (uint32_t)TIMER1_IRQHandler,
    [16 + IRQ_TIMER2] = (uint32_t)TIMER2_IRQHandler,
    [16 + IRQ_WDT]    = (uint32_t)WDT_IRQHandler,
    [16 + IRQ_TIMER3] = (uint32_t)TIMER3_IRQHandler,
    [16 + IRQ_USBD]   = (uint32_t)USBD_IRQHandler,
};

void reboot_to_bootloader(void) {
    __disable_irq();
    USBD_USBPULLUP = 0;
    USBD_ENABLE = 0;
    REG32(OMNI_BOOT_MAGIC_ADDR) = OMNI_BOOT_MAGIC_VAL;
    __dsb();
    SCB_AIRCR = 0x05FA0004UL;
    while (1) {}
}

void HardFault_Handler(void) {
    reboot_to_bootloader();
}

void Default_Handler(void) {
    while (1) { __wfi(); }
}

void *my_memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) *d++ = *s++;
    return dst;
}

void *my_memset(void *dst, int c, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    while (n--) *d++ = (uint8_t)c;
    return dst;
}

uint32_t micros(void) {
    TMR_CAPTURE(TIMER2_BASE, 0) = 1;
    return TMR_CC(TIMER2_BASE, 0);
}

void wdt_feed(void) {
    WDT_RR0 = WDT_RR_RELOAD;
}

void Reset_Handler(void) {
    SCB_VTOR = (uint32_t)vector_table;

    /* Copy .data and zero .bss */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;

    /* Start 64 MHz HFXO crystal */
    CLOCK_EVENTS_HFCLKSTARTED = 0;
    CLOCK_TASKS_HFCLKSTART = 1;
    while (!CLOCK_EVENTS_HFCLKSTARTED) {}

    /* Start 32 kHz LFCLK (internal RC) for WDT */
    CLOCK_LFCLKSRC = 0;
    CLOCK_EVENTS_LFCLKSTARTED = 0;
    CLOCK_TASKS_LFCLKSTART = 1;
    while (!CLOCK_EVENTS_LFCLKSTARTED) {}

    /* Start 60s hardware watchdog (if not already running) */
    if (!WDT_RUNSTATUS) {
        WDT_CONFIG = 0x01; /* Run during sleep */
        WDT_CRV = 32768UL * 60UL;
        WDT_RREN = 1;
        WDT_TASKS_START = 1;
    }
    wdt_feed();

    /* Start TIMER2 as free-running 1 MHz 32-bit microsecond clock */
    TMR_STOP(TIMER2_BASE) = 1;
    TMR_MODE(TIMER2_BASE) = 0;      /* Timer */
    TMR_BITMODE(TIMER2_BASE) = 3;   /* 32-bit */
    TMR_PRESCALER(TIMER2_BASE) = 4; /* 16 MHz / 2^4 = 1 MHz */
    TMR_CLEAR(TIMER2_BASE) = 1;
    TMR_START(TIMER2_BASE) = 1;

    main();
    reboot_to_bootloader();
}
