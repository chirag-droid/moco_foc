#include "stm32g4xx.h"
#include "board_moco_sc1.h"
#include "stspin32g4.h"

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

int drv_init(void)
{
    uint8_t v = 0;
    if (drv_read_reg(DRV_REG_READY, &v)) return -1;

    /* POWMNG/LOGIC are write-protected; writes are silently dropped (chip
     * stays at its POR default, VCC=10V) unless unlocked here first. */
    if (drv_write_reg(DRV_REG_LOCK, DRV_LOCK_UNLOCK)) return -2;

    if (drv_write_reg(DRV_REG_POWMNG, DRV_POWMNG_VCC_12V)) return -3;
    for (volatile uint32_t i = 0; i < 2000000U; i++) { }   /* VCC buck settle */

    if (drv_write_reg(DRV_REG_LOGIC, 0x01U)) return -4;    /* ILOCK interlocking */
    if (drv_write_reg(DRV_REG_CLEAR, 0xFFU)) return -5;

    if (drv_write_reg(DRV_REG_LOCK, DRV_LOCK_LOCK)) return -6;

    if (drv_read_reg(DRV_REG_NFAULT, &v)) return -7;
    return (v == 0xFFU || v == 0x00U) ? 0 : -8;            /* polarity: see DS13711 */
}

int drv_fault(void)
{
    uint8_t v = 0xFFU;
    if (drv_read_reg(DRV_REG_NFAULT, &v)) return 1;
    return (v != 0x00U && v != 0xFFU);                     /* verify polarity */
}
