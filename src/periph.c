/**
 * periph.c — register-level peripheral bring-up for MOCO_SC1  [MC-01 §4, §5, §9, App. A]
 * No HAL. RM0440 references in comments. All TBV pins flagged in board_moco_sc1.h.
 */
#include "stm32g4xx.h"
#include "board_moco_sc1.h"
#include "periph.h"

/* ------------------------------------------------------------------ *
 * 170 MHz from HSE 16 MHz: PLL M=4, N=85, R=2  [MC-01 §9]
 * ------------------------------------------------------------------ */
void clock_init(void)
{
    /* FPU on (CP10/CP11 full access) */
    SCB->CPACR |= (0xFUL << 20);

    /* Range 1 boost mode for 170 MHz (RM0440 6.1.5) */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    PWR->CR5 &= ~PWR_CR5_R1MODE;

    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_4WS
               | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY)) { }

    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE
                 | ((4U - 1U) << RCC_PLLCFGR_PLLM_Pos)      /* /4  -> 4 MHz   */
                 | (85U << RCC_PLLCFGR_PLLN_Pos)            /* x85 -> 340 MHz */
                 | (0U << RCC_PLLCFGR_PLLR_Pos)             /* /2  -> 170 MHz */
                 | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) { }

    /* transition via AHB/2 for boost-mode switch (RM0440 7.2.7) */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | RCC_CFGR_HPRE_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
    for (volatile uint32_t i = 0; i < 200; i++) { }         /* > 1 µs */
    RCC->CFGR &= ~RCC_CFGR_HPRE;                            /* AHB /1 */

    SystemCoreClock = BRD_SYSCLK_HZ;

    /* DWT cycle counter for ISR budget enforcement [MC-01 §9] */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ------------------------------------------------------------------ *
 * GPIO  [MC-01 App. A Table 3]
 * ------------------------------------------------------------------ */
static void gpio_af(GPIO_TypeDef *p, uint32_t pin, uint32_t af)
{
    p->MODER = (p->MODER & ~(3UL << (2 * pin))) | (2UL << (2 * pin));
    p->OSPEEDR |= (3UL << (2 * pin));
    p->AFR[pin >> 3] = (p->AFR[pin >> 3] & ~(0xFUL << (4 * (pin & 7))))
                     | (af << (4 * (pin & 7)));
}

static void gpio_analog(GPIO_TypeDef *p, uint32_t pin)
{
    p->MODER |= (3UL << (2 * pin));                          /* analog */
}

static void gpio_out(GPIO_TypeDef *p, uint32_t pin)
{
    p->MODER = (p->MODER & ~(3UL << (2 * pin))) | (1UL << (2 * pin));
}

void gpio_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN
                  | RCC_AHB2ENR_GPIOCEN;

    /* --- current sense analog (netlist-confirmed) --- */
    gpio_analog(GPIOA, 1);  gpio_analog(GPIOA, 3);  gpio_analog(GPIOA, 2); /* OPAMP1 */
    gpio_analog(GPIOA, 7);  gpio_analog(GPIOC, 5);  gpio_analog(GPIOA, 6); /* OPAMP2 */
    gpio_analog(GPIOB, 0);  gpio_analog(GPIOB, 2);  gpio_analog(GPIOB, 1); /* OPAMP3 */
    gpio_analog(VBUS_GPIO_PORT, VBUS_GPIO_PIN);              /* PA4 = ADC2_IN17   */

    /* --- MA702 SPI1 AF5: SCK PB3, MISO PB4, MOSI PB5; ~CS PB6 GPIO --- */
    gpio_af(GPIOB, 3, 5);
    gpio_af(GPIOB, 4, 5);
    gpio_af(GPIOB, 5, 5);
    gpio_out(ENC_CS_PORT, ENC_CS_PIN);
    ENC_CS_PORT->BSRR = (1UL << ENC_CS_PIN);                 /* CS idle high */

    /* --- STSPIN32G4 driver I2C2 AF4, open-drain: SDA PA8, SCL PC4 --- */
    gpio_af(GPIOA, 8, 4);  GPIOA->OTYPER |= (1UL << 8);
    gpio_af(GPIOC, 4, 4);  GPIOC->OTYPER |= (1UL << 4);

    /* --- USART1 AF7 debug: TX PA9, RX PA10 --- */
    gpio_af(GPIOA, 9, 7);
    gpio_af(GPIOA, 10, 7);

    /* --- FDCAN1 AF9: RX PA11, TX PA12 (init of FDCAN itself: TODO) --- */
    gpio_af(GPIOA, 11, 9);
    gpio_af(GPIOA, 12, 9);

    gpio_out(LED_PORT, LED_PIN);                             /* USER_LED = PA0 */

    /* HALLA/B/C = PC13/14/15: inputs (external Hall option, EXTI-capable) */
    GPIOC->MODER &= ~((3UL<<26)|(3UL<<28)|(3UL<<30));

    /* NOTE [MC-01 App. A]: NO alternate function is configured for motor PWM.
     * TIM1 CH1..3/CH1N..3N drive the gate driver through internal bonding;
     * PA8..PA10 stay available (PA8/PA9 used here as I2C2). */
}

/* ------------------------------------------------------------------ *
 * OPAMP1/2/3, standalone (external gain network per AN5397) [MC-01 §4.1]
 * ------------------------------------------------------------------ */
void opamp_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

    /* VP_SEL = 00 (VINP0), VM_SEL = 00/01 (external VINM pin), output to pin.
     * OPAMP1: VINP0=PA1, VINM0=PA3.  OPAMP2: VINP0=PA7, VINM0=PA5 / VINM1=PC5.
     * OPAMP3: VINP0=PB0, VINM0=PB2.  High-speed mode for 25 kHz sampling edges. */
    OPAMP1->CSR = OPAMP_CSR_HIGHSPEEDEN | OPAMP_CSR_OPAMPxEN;     /* VINP0=PA1, VINM0=PA3 */
    OPAMP2->CSR = OPAMP_CSR_HIGHSPEEDEN | OPAMP_CSR_VMSEL_0 
                | OPAMP_CSR_OPAMPxEN;                         /* VINP0=PA7, VINM1=PC5 */
    OPAMP3->CSR = OPAMP_CSR_HIGHSPEEDEN | OPAMP_CSR_OPAMPxEN;     /* VINP0=PB0, VINM0=PB2 */
}

/* ------------------------------------------------------------------ *
 * TIM1 — center-aligned PWM + dead-time + ADC trigger  [MC-01 §4.2, Fig. 2]
 * ------------------------------------------------------------------ */
void tim1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    TIM1->PSC = 0;
    TIM1->ARR = BRD_TIM1_ARR;
    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_CMS_1 | TIM_CR1_ARPE; /* center mode 3 */

    /* CH1..3: PWM mode 1 (active while CNT<CCR -> low-side window centered on
     * the crest, sampling per Fig. 2), preload on. CH4: trigger generator. */
    TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE
                | (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE
                | (6U << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;

    TIM1->CCR1 = BRD_TIM1_ARR / 2;
    TIM1->CCR2 = BRD_TIM1_ARR / 2;
    TIM1->CCR3 = BRD_TIM1_ARR / 2;
    TIM1->CCR4 = BRD_TIM1_ARR - 2;   /* OC4REF rising edge just after crest */

    /* TRGO2 = OC4REF (CR2.MMS2 = 0b0111, RM0440 28.4.2) -> ADC JEXT */
    TIM1->CR2 = (7UL << TIM_CR2_MMS2_Pos);

    /* main + complementary outputs enabled; driver taps these internally */
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE
               | TIM_CCER_CC2E | TIM_CCER_CC2NE
               | TIM_CCER_CC3E | TIM_CCER_CC3NE
               | TIM_CCER_CC4E;

    /* dead-time 300 ns [MC-01 §4.2 / HWREF §3]; OSSR/OSSI: safe idle states.
     * MOE stays 0 here — set only by foc_arm() after driver init + offset cal. */
    TIM1->BDTR = BRD_DTG | TIM_BDTR_OSSR | TIM_BDTR_OSSI;

    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
}

/* ------------------------------------------------------------------ *
 * ADC1/ADC2 — injected, simultaneous phase currents  [MC-01 §4.2]
 *   ADC1 J: rank1 IN3 (i_a, PA2), rank2 IN12 (i_c, PB1)
 *   ADC2 J: rank1 IN3 (i_b, PA6)
 *   ADC1 regular: VBUS (ch TBV), software-triggered from slow loop
 * ------------------------------------------------------------------ */
void adc_init(void)
{
    RCC->AHB2ENR  |= RCC_AHB2ENR_ADC12EN;
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_ADC12SEL) | RCC_CCIPR_ADC12SEL_1; /* sysclk */
    ADC12_COMMON->CCR = (3UL << ADC_CCR_CKMODE_Pos);         /* HCLK/4 = 42.5 MHz */

    ADC_TypeDef *adcs[2] = { ADC1, ADC2 };
    for (int k = 0; k < 2; k++) {
        ADC_TypeDef *a = adcs[k];
        a->CR &= ~ADC_CR_DEEPPWD;
        a->CR |= ADC_CR_ADVREGEN;
        for (volatile uint32_t i = 0; i < 4000; i++) { }     /* t_ADCVREG > 20 µs */
        a->CR |= ADC_CR_ADCAL;                               /* single-ended cal  */
        while (a->CR & ADC_CR_ADCAL) { }
        a->ISR = ADC_ISR_ADRDY;
        a->CR |= ADC_CR_ADEN;
        while (!(a->ISR & ADC_ISR_ADRDY)) { }
    }

    /* sample time 12.5 cycles on all used channels (SMP=2) */
    ADC1->SMPR1 = (2UL << ADC_SMPR1_SMP3_Pos);
    ADC1->SMPR2 = (2UL << ADC_SMPR2_SMP12_Pos);
    ADC2->SMPR1 = (2UL << ADC_SMPR1_SMP3_Pos);
    ADC2->SMPR2 = (2UL << ADC_SMPR2_SMP17_Pos);

    /* JEXTSEL = TIM1_TRGO2 (value 8 for ADC12, RM0440 21.4.19 — verify),
     * rising edge, JL encodes (#conv - 1). */
    ADC1->JSQR = (1UL << ADC_JSQR_JL_Pos)
               | (8UL << ADC_JSQR_JEXTSEL_Pos) | (1UL << ADC_JSQR_JEXTEN_Pos)
               | (ADC1_CH_IA << ADC_JSQR_JSQ1_Pos)
               | (ADC1_CH_IC << ADC_JSQR_JSQ2_Pos);
    ADC2->JSQR = (0UL << ADC_JSQR_JL_Pos)
               | (8UL << ADC_JSQR_JEXTSEL_Pos) | (1UL << ADC_JSQR_JEXTEN_Pos)
               | (ADC2_CH_IB << ADC_JSQR_JSQ1_Pos);

    /* VBUS on ADC2 regular (IN17 = PA4), 1 conversion, software trigger */
    ADC2->SQR1 = (VBUS_ADC_CH << ADC_SQR1_SQ1_Pos);

    ADC1->IER = ADC_IER_JEOSIE;              /* FOC ISR on injected sequence end */
    NVIC_SetPriority(ADC1_2_IRQn, 0);        /* highest [MC-01 §9]               */
    NVIC_EnableIRQ(ADC1_2_IRQn);

    ADC1->CR |= ADC_CR_JADSTART;
    ADC2->CR |= ADC_CR_JADSTART;
}

/* ------------------------------------------------------------------ *
 * CORDIC — sine+cosine, q1.31  [MC-01 §3]
 * ------------------------------------------------------------------ */
void cordic_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN;
    /* FUNC=1 sine (secondary result = cosine), NRES=2, NARGS=1,
     * PRECISION=6 (24 iterations), q1.31 in/out */
    CORDIC->CSR = (1UL << CORDIC_CSR_FUNC_Pos)
                | (6UL << CORDIC_CSR_PRECISION_Pos)
                | CORDIC_CSR_NRES;
}

void cordic_sincos(float theta, float *s, float *c)
{
    /* map [-pi,pi) -> q31 of theta/pi */
    float a = theta * (1.0f / FOC_PI_F);
    int32_t q = (int32_t)(a * 2147483648.0f);
    CORDIC->WDATA = (uint32_t)q;
    int32_t rs = (int32_t)CORDIC->RDATA;      /* sin (blocks until ready) */
    int32_t rc = (int32_t)CORDIC->RDATA;      /* cos                      */
    *s = (float)rs * (1.0f / 2147483648.0f);
    *c = (float)rc * (1.0f / 2147483648.0f);
}

/* ------------------------------------------------------------------ *
 * SPI1 — MA702 (SCK PB3, MISO PB4, MOSI PB5), 16-bit mode 0, 10.6 MHz
 * ------------------------------------------------------------------ */
void spi1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI
              | (3UL << SPI_CR1_BR_Pos);                     /* 170/16 = 10.6 MHz */
    SPI1->CR2 = (15UL << SPI_CR2_DS_Pos);                    /* 16-bit frame      */
    SPI1->CR1 |= SPI_CR1_SPE;
}

/* ------------------------------------------------------------------ *
 * I2C2 — STSPIN32G4 driver registers; kernel clock = HSI16  [HWREF §2]
 * ------------------------------------------------------------------ */
void i2c2_init(void)
{
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) { }
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_I2C2SEL) | RCC_CCIPR_I2C2SEL_1; /* HSI16 */
    RCC->APB1ENR1 |= RCC_APB1ENR1_I2C2EN;
    I2C2->TIMINGR = 0x00303D5BUL;            /* 100 kHz @ 16 MHz kernel clock */
    I2C2->CR1 = I2C_CR1_PE;
}

/* 1 kHz SysTick for the slow loop [MC-01 §8] */
void systick_init(void)
{
    SysTick_Config(BRD_SYSCLK_HZ / BRD_F_SLOW_HZ);
    NVIC_SetPriority(SysTick_IRQn, 3);       /* below the FOC ISR */
}

/* ------------------------------------------------------------------ *
 * USART1 — debug console, TX PA9 / RX PA10, 115200-8N1  (netlist)
 * ------------------------------------------------------------------ */
void usart1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    USART1->BRR = BRD_SYSCLK_HZ / 115200UL;      /* PCLK2 = 170 MHz */
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void usart1_putc(char ch)
{
    while (!(USART1->ISR & USART_ISR_TXE)) { }
    USART1->TDR = (uint8_t)ch;
}

void usart1_puts(const char *s)
{
    while (*s) usart1_putc(*s++);
}
