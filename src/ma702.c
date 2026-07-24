#include "stm32g4xx.h"
#include "board_moco_sc1.h"
#include "foc_math.h"
#include "ma702.h"

static inline void cs_low(void)  { ENC_CS_PORT->BRR  = (1UL << ENC_CS_PIN); }
static inline void cs_high(void) { ENC_CS_PORT->BSRR = (1UL << ENC_CS_PIN); }

uint16_t ma702_read_raw(void)
{
    cs_low();
    *(volatile uint16_t *)&SPI1->DR = 0x0000U;
    while (!(SPI1->SR & SPI_SR_RXNE)) { }
    uint16_t raw = *(volatile uint16_t *)&SPI1->DR;
    cs_high();
    return raw;
}

float ma702_read_angle(void)
{
    return (float)ma702_read_raw() * (FOC_2PI / 65536.0f);
}
