#ifndef PERIPH_H
#define PERIPH_H
#include <stdint.h>
#define FOC_PI_F 3.14159265359f
void clock_init(void);
void gpio_init(void);
void opamp_init(void);
void tim1_init(void);
void adc_init(void);
void cordic_init(void);
void cordic_sincos(float theta, float *s, float *c);
void spi1_init(void);
void i2c2_init(void);
void systick_init(void);
void usart1_init(void);
void usart1_putc(char ch);
void usart1_puts(const char *s);
#endif
