/**
 * main.c — MOCO_SC1 bring-up sequence per MC-01 §11 (safety-ordered)
 */
#include "stm32g4xx.h"
#include "board_moco_sc1.h"
#include "periph.h"
#include "ma702.h"
#include "foc_core.h"
#include "cli.h"

static volatile uint32_t g_ms;
void SysTick_Handler(void) { g_ms++; foc_slow_loop(); }

static void delay_ms(uint32_t ms)
{
    uint32_t t = g_ms + ms;
    while ((int32_t)(g_ms - t) < 0) { __WFI(); }
}

int main(void)
{
    clock_init();
    gpio_init();
    opamp_init();
    i2c2_init();
    spi1_init();
    usart1_init();
    cordic_init();
    foc_init();
    tim1_init();          /* PWM running, MOE off — no gate activity yet */
    adc_init();           /* injected conversions + FOC ISR live         */
    systick_init();

    usart1_puts("\r\nMOCO_SC1 FOC (MC-01 rev B pinout)\r\n");

    /* [§11.1-2] driver: verify READY, program VCC = 12 V */
    if (drv_init() != 0) {
        usart1_puts("DRV init FAIL\r\n");
        g_foc.fault_code = FOC_FLT_DRIVER;
        foc_request(FOC_FAULT);
    }

    /* [§11.3] current offset calibration, MOE off */
    if (g_foc.state == FOC_IDLE) {
        foc_request(FOC_OFFSET_CAL);
        while (g_foc.state == FOC_OFFSET_CAL) { __WFI(); }
        usart1_puts(g_foc.state == FOC_FAULT ? "OFFSET FAIL\r\n" : "OFFSET ok\r\n");
    }

    /* [§11.7] sensor alignment — uncomment for first commissioning runs.
     * Motor must be free to rotate, NO propeller/load:
     * foc_request(FOC_ALIGN);
     * while (g_foc.state == FOC_ALIGN) { __WFI(); }
     */

    usart1_puts("> ");

    /* main superloop: CLI + driver fault polling + LED heartbeat */
    uint32_t next_poll = 0;
    for (;;) {
        cli_poll(g_ms);
        if (g_ms >= next_poll) {
            next_poll = g_ms + 100U;
            if (!g_foc.pwm_off && drv_fault()) {
                g_foc.fault_code = FOC_FLT_DRIVER;
                foc_request(FOC_FAULT);
                usart1_puts("DRV FAULT\r\n");
            }
            if ((g_ms / 500U) & 1U) LED_PORT->BSRR = (1UL << LED_PIN);
            else                    LED_PORT->BRR  = (1UL << LED_PIN);
        }
    }
}
