/**
 * startup_stm32g431.c — minimal C startup for STM32G431 (no ST templates needed)
 * Vector table, .data/.bss init, default handlers. IRQ positions per RM0440.
 */
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);

uint32_t SystemCoreClock = 16000000UL;   /* updated by clock_init() */

void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0U;
    main();
    for (;;) { }
}

void Default_Handler(void) { for (;;) { } }

#define WEAK_DEFAULT __attribute__((weak, alias("Default_Handler")))
void NMI_Handler(void)        WEAK_DEFAULT;
void HardFault_Handler(void)  WEAK_DEFAULT;
void MemManage_Handler(void)  WEAK_DEFAULT;
void BusFault_Handler(void)   WEAK_DEFAULT;
void UsageFault_Handler(void) WEAK_DEFAULT;
void SVC_Handler(void)        WEAK_DEFAULT;
void DebugMon_Handler(void)   WEAK_DEFAULT;
void PendSV_Handler(void)     WEAK_DEFAULT;
void SysTick_Handler(void)    WEAK_DEFAULT;
void ADC1_2_IRQHandler(void)  WEAK_DEFAULT;   /* FOC ISR, IRQn = 18 */

typedef void (*vect_t)(void);

__attribute__((section(".isr_vector"), used))
static const vect_t vectors[16 + 102] = {
    (vect_t)&_estack,
    Reset_Handler,
    NMI_Handler,
    HardFault_Handler,
    MemManage_Handler,
    BusFault_Handler,
    UsageFault_Handler,
    0, 0, 0, 0,
    SVC_Handler,
    DebugMon_Handler,
    0,
    PendSV_Handler,
    SysTick_Handler,
    /* external interrupts: all Default_Handler except ADC1_2 (position 18) */
    [16 + 0 ... 16 + 17]  = Default_Handler,
    [16 + 18]             = ADC1_2_IRQHandler,
    [16 + 19 ... 16 + 101] = Default_Handler,
};
