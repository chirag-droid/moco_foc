/**
 * ma702.c — MagAlpha MA702 absolute angle over SPI1  [MC-01 §5]
 * 16-bit frame, MSB first, mode 0, angle left-aligned in the word.
 * drv_stspin32g4.c-style register access for the gate driver lives below.
 */
#include "stm32g4xx.h"
#include "board_moco_sc1.h"
#include "foc_math.h"
#include "ma702.h"

static inline void cs_low(void)  { ENC_CS_PORT->BRR  = (1UL << ENC_CS_PIN); }
static inline void cs_high(void) { ENC_CS_PORT->BSRR = (1UL << ENC_CS_PIN); }

/* Blocking 16-bit angle read: ~1.6 µs at 10.6 MHz — called once per FOC ISR.
 * MOSI = 0x0000 clocks out the current angle register. */
uint16_t ma702_read_raw(void)
{
    cs_low();
    *(volatile uint16_t *)&SPI1->DR = 0x0000U;
    while (!(SPI1->SR & SPI_SR_RXNE)) { }
    uint16_t raw = *(volatile uint16_t *)&SPI1->DR;
    cs_high();
    return raw;
}

/* Mechanical angle in rad, [0, 2π) [MC-01 eq. (9)] */
float ma702_read_angle(void)
{
    return (float)ma702_read_raw() * (FOC_2PI / 65536.0f);
}

/* ------------------------------------------------------------------ *
 * STSPIN32G4 gate-driver register interface (I2C2, addr 0x47)
 * Register map per DS13711 — re-verify values against the datasheet rev.
 * ------------------------------------------------------------------ */
static int i2c2_wait(uint32_t flag)
{
    uint32_t t = 1000000U;
    while (!(I2C2->ISR & flag)) {
        if (I2C2->ISR & (I2C_ISR_NACKF | I2C_ISR_BERR) || --t == 0U)
            return -1;
    }
    return 0;
}

int drv_write_reg(uint8_t reg, uint8_t val)
{
    I2C2->ICR = I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_STOPCF;
    I2C2->CR2 = (DRV_I2C_ADDR7 << 1) | (2UL << I2C_CR2_NBYTES_Pos)
              | I2C_CR2_AUTOEND | I2C_CR2_START;
    if (i2c2_wait(I2C_ISR_TXIS)) return -1;
    I2C2->TXDR = reg;
    if (i2c2_wait(I2C_ISR_TXIS)) return -1;
    I2C2->TXDR = val;
    if (i2c2_wait(I2C_ISR_STOPF)) return -1;
    I2C2->ICR = I2C_ICR_STOPCF;
    return 0;
}

int drv_read_reg(uint8_t reg, uint8_t *val)
{
    I2C2->ICR = I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_STOPCF;
    I2C2->CR2 = (DRV_I2C_ADDR7 << 1) | (1UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;
    if (i2c2_wait(I2C_ISR_TXIS)) return -1;
    I2C2->TXDR = reg;
    if (i2c2_wait(I2C_ISR_TC)) return -1;
    I2C2->CR2 = (DRV_I2C_ADDR7 << 1) | I2C_CR2_RD_WRN
              | (1UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    if (i2c2_wait(I2C_ISR_RXNE)) return -1;
    *val = (uint8_t)I2C2->RXDR;
    if (i2c2_wait(I2C_ISR_STOPF)) return -1;
    I2C2->ICR = I2C_ICR_STOPCF;
    return 0;
}

/* Driver init sequence [HWREF §2]: READY → VCC=12 V → interlock → clear faults.
 * Returns 0 on success; caller must NOT arm PWM (MOE) on failure. */
int drv_init(void)
{
    uint8_t v = 0;
    if (drv_read_reg(DRV_REG_READY, &v)) return -1;

    if (drv_write_reg(DRV_REG_POWMNG, DRV_POWMNG_VCC_12V)) return -2;
    for (volatile uint32_t i = 0; i < 2000000U; i++) { }   /* VCC buck settle */

    if (drv_write_reg(DRV_REG_LOGIC, 0x01U)) return -3;    /* ILOCK interlocking */
    if (drv_write_reg(DRV_REG_CLEAR, 0xFFU)) return -4;

    if (drv_read_reg(DRV_REG_NFAULT, &v)) return -5;
    return (v == 0xFFU || v == 0x00U) ? 0 : -6;            /* polarity: see DS13711 */
}

/* Poll from the slow loop; nonzero return = fault latched in driver */
int drv_fault(void)
{
    uint8_t v = 0xFFU;
    if (drv_read_reg(DRV_REG_NFAULT, &v)) return 1;
    return (v != 0x00U && v != 0xFFU);                     /* verify polarity */
}
