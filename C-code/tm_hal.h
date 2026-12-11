/* Platform layer: the only file that should need editing for your subsystem. */
#ifndef TM_HAL_H
#define TM_HAL_H

#include <stdint.h>
#include <stdio.h>
#include "CMSDK_CM0.h"      /* your device header (CMSIS) */
#include "uart_stdout.h"    /* CMSDK printf-over-UART   */

/* ---- EDIT THESE FOR YOUR SUBSYSTEM ------------------------------------- */
#ifndef TM_BASE
#define TM_BASE     0x3000000UL      /* PLACEHOLDER: wrapper base address  */
#endif
#ifndef USE_IRQ
#define USE_IRQ     0                 /* 0 = poll STATUS[0], 1 = NVIC IRQ   */
#endif
#if USE_IRQ
#define TM_IRQn          ((IRQn_Type)0)        /* PLACEHOLDER: irq_result line */
#define TM_IRQ_HANDLER   Interrupt0_Handler    /* name from your startup file  */
#endif
/* ------------------------------------------------------------------------ */

/* One 32-bit AHB-Lite write / read. The CPU generates the address and data
 * phases and honours HREADY, replacing the testbench BFM tasks. */
static inline void mcu_ahb_write(uint32_t addr, uint32_t data)
{
    *(volatile uint32_t *)(TM_BASE + addr) = data;
}

static inline uint32_t mcu_ahb_read(uint32_t addr)
{
    return *(volatile uint32_t *)(TM_BASE + addr);
}

static inline void bus_sync(void) { __DSB(); }

/* Free-running 24-bit down counter, used in place of cycle_counter */
static inline void cycle_counter_init(void)
{
    SysTick->LOAD = 0x00FFFFFFUL;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}
static inline uint32_t cycle_now(void)               { return SysTick->VAL; }
static inline uint32_t cycles_since(uint32_t start)  { return (start - SysTick->VAL) & 0x00FFFFFFUL; }

static inline void platform_init(void) { UartStdOutInit(); }
static inline void platform_exit(void) { UartEndSimulation(); }

#endif
