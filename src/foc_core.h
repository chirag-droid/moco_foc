#ifndef FOC_CORE_H
#define FOC_CORE_H
#include <stdint.h>
#include "foc_math.h"

typedef enum {
    FOC_IDLE = 0, FOC_OFFSET_CAL, FOC_ALIGN, FOC_RUN, FOC_FAULT
} foc_state_t;

typedef enum {
    FOC_FLT_NONE = 0, FOC_FLT_OFFSET, FOC_FLT_VBUS, FOC_FLT_TIMING,
    FOC_FLT_DRIVER
} foc_fault_t;

typedef struct {
    volatile foc_state_t state;
    volatile foc_fault_t fault_code;
    /* calibration */
    float i_offset[3];
    float cal_acc[3];
    uint32_t cal_n;
    /* alignment */
    uint32_t align_t;
    float theta0;
    /* measurements */
    float theta_m, theta_m_prev, theta_e;
    float id, iq, vbus_v;
    float omega_m, omega_e;
    /* references */
    volatile float id_ref, iq_ref, omega_ref;
    volatile uint8_t spd_loop_en;
    /* regulators */
    pi_t pi_d, pi_q, pi_spd;
    /* housekeeping */
    volatile uint8_t pwm_off;
    uint32_t vbus_bad_ms;
    uint32_t isr_cycles_max;
} foc_t;

extern foc_t g_foc;

void foc_init(void);
void foc_request(foc_state_t s);
void foc_slow_loop(void);
#endif
