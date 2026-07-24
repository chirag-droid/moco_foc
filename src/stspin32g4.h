#ifndef STSPIN32G4_H
#define STSPIN32G4_H
#include <stdint.h>

int drv_write_reg(uint8_t reg, uint8_t val);
int drv_read_reg(uint8_t reg, uint8_t *val);
int drv_init(void);
int drv_fault(void);

#endif
