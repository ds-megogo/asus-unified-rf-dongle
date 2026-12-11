#ifndef NRF52820_H
#define NRF52820_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))
#define BIT(n)      (1UL << (n))

/* Bootloader escape hatch magic at 0x20000000 */
#define OMNI_BOOT_MAGIC_ADDR 0x20000000UL
#define OMNI_BOOT_MAGIC_VAL  0xDEADBEEFUL

/* Cortex-M4 SCS / NVIC */
#define SCB_VTOR       REG32(0xE000ED08UL)
#define SCB_AIRCR      REG32(0xE000ED0CUL)
#define NVIC_ISER0     REG32(0xE000E100UL)
#define NVIC_ISER1     REG32(0xE000E104UL)
#define NVIC_ICER0     REG32(0xE000E180UL)
#define NVIC_ICER1     REG32(0xE000E184UL)
#define NVIC_ICPR0     REG32(0xE000E280UL)
#define NVIC_ICPR1     REG32(0xE000E284UL)
#define NVIC_IPR(irq)  REG8(0xE000E400UL + (irq))

static inline void nvic_enable_irq(uint32_t irq, uint8_t prio) {
    NVIC_IPR(irq) = (uint8_t)(prio << 5);
    if (irq < 32) { NVIC_ICPR0 = BIT(irq); NVIC_ISER0 = BIT(irq); }
    else          { NVIC_ICPR1 = BIT(irq - 32); NVIC_ISER1 = BIT(irq - 32); }
}

static inline void __dmb(void) { __asm__ volatile ("dmb" ::: "memory"); }
static inline void __dsb(void) { __asm__ volatile ("dsb" ::: "memory"); }
static inline void __wfi(void) { __asm__ volatile ("wfi"); }
static inline void __disable_irq(void) { __asm__ volatile ("cpsid i" ::: "memory"); }
static inline void __enable_irq(void)  { __asm__ volatile ("cpsie i" ::: "memory"); }

/* IRQ numbers (nRF52820) */
#define IRQ_POWER_CLOCK 0
#define IRQ_RADIO       1
#define IRQ_TIMER0      8
#define IRQ_TIMER1      9
#define IRQ_TIMER2      10
#define IRQ_RTC0        11
#define IRQ_CCM_AAR     15
#define IRQ_WDT         16
#define IRQ_TIMER3      26
#define IRQ_USBD        39

/* CLOCK / POWER (0x40000000) */
#define CLOCK_BASE              0x40000000UL
#define CLOCK_TASKS_HFCLKSTART  REG32(CLOCK_BASE + 0x000)
#define CLOCK_TASKS_HFCLKSTOP   REG32(CLOCK_BASE + 0x004)
#define CLOCK_TASKS_LFCLKSTART  REG32(CLOCK_BASE + 0x008)
#define CLOCK_EVENTS_HFCLKSTARTED REG32(CLOCK_BASE + 0x100)
#define CLOCK_EVENTS_LFCLKSTARTED REG32(CLOCK_BASE + 0x104)
#define CLOCK_HFCLKSTAT         REG32(CLOCK_BASE + 0x40C)
#define CLOCK_LFCLKSRC          REG32(CLOCK_BASE + 0x518)

#define POWER_EVENTS_USBDETECTED REG32(CLOCK_BASE + 0x11C)
#define POWER_EVENTS_USBREMOVED  REG32(CLOCK_BASE + 0x120)
#define POWER_EVENTS_USBPWRRDY   REG32(CLOCK_BASE + 0x124)
#define POWER_USBREGSTATUS       REG32(CLOCK_BASE + 0x438)
#define POWER_RESETREAS          REG32(CLOCK_BASE + 0x400)

/* WDT (0x40010000) */
#define WDT_BASE        0x40010000UL
#define WDT_TASKS_START REG32(WDT_BASE + 0x000)
#define WDT_RUNSTATUS   REG32(WDT_BASE + 0x400)
#define WDT_CRV         REG32(WDT_BASE + 0x504)
#define WDT_RREN        REG32(WDT_BASE + 0x508)
#define WDT_CONFIG      REG32(WDT_BASE + 0x50C)
#define WDT_RR0         REG32(WDT_BASE + 0x600)
#define WDT_RR_RELOAD   0x6E524635UL

/* TIMER0 / TIMER1 / TIMER2 / TIMER3 */
#define TIMER0_BASE 0x40008000UL
#define TIMER1_BASE 0x40009000UL
#define TIMER2_BASE 0x4000A000UL
#define TIMER3_BASE 0x4001A000UL

/* PPI (0x4001F000) */
#define PPI_BASE       0x4001F000UL
#define PPI_CHEN       REG32(PPI_BASE + 0x500)
#define PPI_CHENSET    REG32(PPI_BASE + 0x504)
#define PPI_CHENCLR    REG32(PPI_BASE + 0x508)
#define PPI_CH_EEP(n)  REG32(PPI_BASE + 0x510 + 8*(n))
#define PPI_CH_TEP(n)  REG32(PPI_BASE + 0x514 + 8*(n))
#define TMR_START(b)     REG32((b) + 0x000)
#define TMR_STOP(b)      REG32((b) + 0x004)
#define TMR_CLEAR(b)     REG32((b) + 0x00C)
#define TMR_CAPTURE(b,n) REG32((b) + 0x040 + 4*(n))
#define TMR_EV_CMP(b,n)  REG32((b) + 0x140 + 4*(n))
#define TMR_SHORTS(b)    REG32((b) + 0x200)
#define TMR_INTENSET(b)  REG32((b) + 0x304)
#define TMR_INTENCLR(b)  REG32((b) + 0x308)
#define TMR_MODE(b)      REG32((b) + 0x504)
#define TMR_BITMODE(b)   REG32((b) + 0x508)
#define TMR_PRESCALER(b) REG32((b) + 0x510)
#define TMR_CC(b,n)      REG32((b) + 0x540 + 4*(n))

/* RADIO (0x40001000) */
#define RADIO_BASE 0x40001000UL
#define RADIO_TASKS_TXEN        REG32(RADIO_BASE + 0x000)
#define RADIO_TASKS_RXEN        REG32(RADIO_BASE + 0x004)
#define RADIO_TASKS_START       REG32(RADIO_BASE + 0x008)
#define RADIO_TASKS_STOP        REG32(RADIO_BASE + 0x00C)
#define RADIO_TASKS_DISABLE     REG32(RADIO_BASE + 0x010)
#define RADIO_TASKS_RSSISTART   REG32(RADIO_BASE + 0x014)
#define RADIO_EVENTS_READY      REG32(RADIO_BASE + 0x100)
#define RADIO_EVENTS_ADDRESS    REG32(RADIO_BASE + 0x104)
#define RADIO_EVENTS_PAYLOAD    REG32(RADIO_BASE + 0x108)
#define RADIO_EVENTS_END        REG32(RADIO_BASE + 0x10C)
#define RADIO_EVENTS_DISABLED   REG32(RADIO_BASE + 0x110)
#define RADIO_EVENTS_CRCOK      REG32(RADIO_BASE + 0x130)
#define RADIO_EVENTS_CRCERROR   REG32(RADIO_BASE + 0x134)
#define RADIO_SHORTS            REG32(RADIO_BASE + 0x200)
#define RADIO_INTENSET          REG32(RADIO_BASE + 0x304)
#define RADIO_INTENCLR          REG32(RADIO_BASE + 0x308)
#define RADIO_CRCSTATUS         REG32(RADIO_BASE + 0x400)
#define RADIO_RXMATCH           REG32(RADIO_BASE + 0x408)
#define RADIO_RXCRC             REG32(RADIO_BASE + 0x40C)
#define RADIO_RSSISAMPLE        REG32(RADIO_BASE + 0x548)
#define RADIO_STATE             REG32(RADIO_BASE + 0x550)
#define RADIO_PACKETPTR         REG32(RADIO_BASE + 0x504)
#define RADIO_FREQUENCY         REG32(RADIO_BASE + 0x508)
#define RADIO_TXPOWER           REG32(RADIO_BASE + 0x50C)
#define RADIO_MODE              REG32(RADIO_BASE + 0x510)
#define RADIO_PCNF0             REG32(RADIO_BASE + 0x514)
#define RADIO_PCNF1             REG32(RADIO_BASE + 0x518)
#define RADIO_BASE0             REG32(RADIO_BASE + 0x51C)
#define RADIO_BASE1             REG32(RADIO_BASE + 0x520)
#define RADIO_PREFIX0           REG32(RADIO_BASE + 0x524)
#define RADIO_PREFIX1           REG32(RADIO_BASE + 0x528)
#define RADIO_TXADDRESS         REG32(RADIO_BASE + 0x52C)
#define RADIO_RXADDRESSES       REG32(RADIO_BASE + 0x530)
#define RADIO_CRCCNF            REG32(RADIO_BASE + 0x534)
#define RADIO_CRCPOLY           REG32(RADIO_BASE + 0x538)
#define RADIO_CRCINIT           REG32(RADIO_BASE + 0x53C)
#define RADIO_TIFS              REG32(RADIO_BASE + 0x544)
#define RADIO_DATAWHITEIV       REG32(RADIO_BASE + 0x554)
#define RADIO_MODECNF0          REG32(RADIO_BASE + 0x650)
#define RADIO_POWER             REG32(RADIO_BASE + 0xFFC)

/* RADIO_SHORTS bits */
#define RADIO_SHORTS_READY_START       BIT(0)
#define RADIO_SHORTS_END_DISABLE       BIT(1)
#define RADIO_SHORTS_DISABLED_TXEN     BIT(2)
#define RADIO_SHORTS_DISABLED_RXEN     BIT(3)
#define RADIO_SHORTS_ADDRESS_RSSISTART BIT(4)
#define RADIO_SHORTS_END_START         BIT(5)
#define RADIO_SHORTS_PHYEND_DISABLE    BIT(21)

/* USBD (0x40027000) */
#define USBD_BASE 0x40027000UL
#define USBD_TASKS_STARTEPIN(n)   REG32(USBD_BASE + 0x004 + 4*(n))
#define USBD_TASKS_STARTEPOUT(n)  REG32(USBD_BASE + 0x028 + 4*(n))
#define USBD_TASKS_EP0RCVOUT      REG32(USBD_BASE + 0x04C)
#define USBD_TASKS_EP0STATUS      REG32(USBD_BASE + 0x050)
#define USBD_TASKS_EP0STALL       REG32(USBD_BASE + 0x054)
#define USBD_EVENTS_USBRESET      REG32(USBD_BASE + 0x100)
#define USBD_EVENTS_STARTED       REG32(USBD_BASE + 0x104)
#define USBD_EVENTS_ENDEPIN(n)    REG32(USBD_BASE + 0x108 + 4*(n))
#define USBD_EVENTS_EP0DATADONE   REG32(USBD_BASE + 0x128)
#define USBD_EVENTS_ENDEPOUT(n)   REG32(USBD_BASE + 0x130 + 4*(n))
#define USBD_EVENTS_SOF           REG32(USBD_BASE + 0x154)
#define USBD_EVENTS_USBEVENT      REG32(USBD_BASE + 0x158)
#define USBD_EVENTS_EP0SETUP      REG32(USBD_BASE + 0x15C)
#define USBD_EVENTS_EPDATA        REG32(USBD_BASE + 0x160)
#define USBD_SHORTS               REG32(USBD_BASE + 0x200)
#define USBD_INTEN                REG32(USBD_BASE + 0x300)
#define USBD_INTENSET             REG32(USBD_BASE + 0x304)
#define USBD_INTENCLR             REG32(USBD_BASE + 0x308)
#define USBD_EVENTCAUSE           REG32(USBD_BASE + 0x400)
#define USBD_HALTED_EPIN(n)       REG32(USBD_BASE + 0x420 + 4*(n))
#define USBD_EPSTATUS             REG32(USBD_BASE + 0x468)
#define USBD_EPDATASTATUS         REG32(USBD_BASE + 0x46C)
#define USBD_USBADDR              REG32(USBD_BASE + 0x470)
#define USBD_BMREQUESTTYPE        REG32(USBD_BASE + 0x480)
#define USBD_BREQUEST             REG32(USBD_BASE + 0x484)
#define USBD_WVALUEL              REG32(USBD_BASE + 0x488)
#define USBD_WVALUEH              REG32(USBD_BASE + 0x48C)
#define USBD_WINDEXL              REG32(USBD_BASE + 0x490)
#define USBD_WINDEXH              REG32(USBD_BASE + 0x494)
#define USBD_WLENGTHL             REG32(USBD_BASE + 0x498)
#define USBD_WLENGTHH             REG32(USBD_BASE + 0x49C)
#define USBD_SIZE_EPOUT(n)        REG32(USBD_BASE + 0x4A0 + 4*(n))
#define USBD_ENABLE               REG32(USBD_BASE + 0x500)
#define USBD_USBPULLUP            REG32(USBD_BASE + 0x504)
#define USBD_EPINEN               REG32(USBD_BASE + 0x510)
#define USBD_EPOUTEN              REG32(USBD_BASE + 0x514)
#define USBD_EPSTALL              REG32(USBD_BASE + 0x518)
#define USBD_DTOGGLE              REG32(USBD_BASE + 0x520)
#define USBD_EPIN_PTR(n)          REG32(USBD_BASE + 0x600 + 0x14*(n))
#define USBD_EPIN_MAXCNT(n)       REG32(USBD_BASE + 0x604 + 0x14*(n))
#define USBD_EPIN_AMOUNT(n)       REG32(USBD_BASE + 0x608 + 0x14*(n))
#define USBD_EPOUT_PTR(n)         REG32(USBD_BASE + 0x700 + 0x14*(n))
#define USBD_EPOUT_MAXCNT(n)      REG32(USBD_BASE + 0x704 + 0x14*(n))
#define USBD_EPOUT_AMOUNT(n)      REG32(USBD_BASE + 0x708 + 0x14*(n))

/* NVMC (0x4001E000) */
#define NVMC_READY      REG32(0x4001E400UL)
#define NVMC_CONFIG     REG32(0x4001E504UL)
#define NVMC_ERASEPAGE  REG32(0x4001E508UL)

/* FICR */
#define FICR_DEVICEID0  REG32(0x10000060UL)
#define FICR_DEVICEID1  REG32(0x10000064UL)

/* Tiny freestanding memory helpers */
void *my_memcpy(void *dst, const void *src, size_t n);
void *my_memset(void *dst, int c, size_t n);
void reboot_to_bootloader(void);
uint32_t micros(void);
void wdt_feed(void);

#endif
