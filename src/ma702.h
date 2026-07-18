#ifndef MA702_H
#define MA702_H
#include <stdint.h>
uint16_t ma702_read_raw(void);
float    ma702_read_angle(void);
int drv_write_reg(uint8_t reg, uint8_t val);
int drv_read_reg(uint8_t reg, uint8_t *val);
int drv_init(void);
int drv_fault(void);
#endif
