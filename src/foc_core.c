/**
 * foc_core.c — the 25 kHz FOC ISR and state machine  [MC-01 §7, §9, §10, §11]
 *
 * Runs entirely in the ADC1_2 injected-EOS interrupt, triggered by TIM1 TRGO2
 * at the counter crest (center of the low-side conduction window, Fig. 2).
 * States: IDLE → OFFSET_CAL → ALIGN → RUN, FAULT from anywhere.
 */
#include "stm32g4xx.h"
#include "board_moco_sc1.h"
#include "foc_math.h"
#include "periph.h"
#include "ma702.h"
#include "foc_core.h"

foc_t g_foc;   /* single global instance; telemetry reads it read-only */

/* ------------------------------------------------------------------ */
void foc_init(void)
{
    foc_t *f = &g_foc;
    for (int i = 0; i < 3; i++) f->i_offset[i] = 2048.0f;
    pi_init(&f->pi_d, CTRL_KP_CUR, CTRL_KI_CUR, BRD_TS_S, -1.0f, 1.0f);
    pi_init(&f->pi_q, CTRL_KP_CUR, CTRL_KI_CUR, BRD_TS_S, -1.0f, 1.0f);
    pi_init(&f->pi_spd, CTRL_KP_SPD, CTRL_KI_SPD, 1.0f / BRD_F_SLOW_HZ,
            -MOT_I_MAX_A, MOT_I_MAX_A);
    f->state = FOC_IDLE;
    f->theta0 = 0.0f;
    f->vbus_v = 0.0f;
    f->pwm_off = 1;
}

/* Arm/disarm the power stage: MOE is the single gate [MC-01 §11 step 5] */
static inline void pwm_arm(void)    { TIM1->BDTR |= TIM_BDTR_MOE;  g_foc.pwm_off = 0; }
static inline void pwm_disarm(void) { TIM1->BDTR &= ~TIM_BDTR_MOE; g_foc.pwm_off = 1; }

void foc_request(foc_state_t s)     /* called from main/slow loop */
{
    foc_t *f = &g_foc;
    switch (s) {
    case FOC_OFFSET_CAL:
        if (f->state == FOC_IDLE) {
            f->cal_acc[0] = f->cal_acc[1] = f->cal_acc[2] = 0.0f;
            f->cal_n = 0;
            f->state = FOC_OFFSET_CAL;          /* MOE stays off — bias only */
        }
        break;
    case FOC_ALIGN:
        if (f->state == FOC_IDLE) {
            f->align_t = 0;
            f->id_ref = 0.0f; f->iq_ref = 0.0f;
            pi_init(&f->pi_d, CTRL_KP_CUR, CTRL_KI_CUR, BRD_TS_S, -1.0f, 1.0f);
            pi_init(&f->pi_q, CTRL_KP_CUR, CTRL_KI_CUR, BRD_TS_S, -1.0f, 1.0f);
            pwm_arm();
            f->state = FOC_ALIGN;
        }
        break;
    case FOC_RUN:
        if (f->state == FOC_IDLE) { pwm_arm(); f->state = FOC_RUN; }
        break;
    case FOC_FAULT:
        pwm_disarm(); f->state = FOC_FAULT;
        break;
    default:
        pwm_disarm(); f->state = FOC_IDLE;
        break;
    }
}

/* ------------------------------------------------------------------ *
 * The FOC ISR  [MC-01 §9 pipeline]
 * ------------------------------------------------------------------ */
void ADC1_2_IRQHandler(void)
{
    uint32_t t0 = DWT->CYCCNT;
    foc_t *f = &g_foc;
    ADC1->ISR = ADC_ISR_JEOS;               /* ack */

    /* 1 — raw currents (simultaneous i_a/i_b; i_c for redundancy check) */
    float raw_a = (float)ADC1->JDR1;
    float raw_c = (float)ADC1->JDR2;
    float raw_b = (float)ADC2->JDR1;

    if (f->state == FOC_OFFSET_CAL) {       /* [MC-01 §4.1] MOE off, bias only */
        f->cal_acc[0] += raw_a; f->cal_acc[1] += raw_b; f->cal_acc[2] += raw_c;
        if (++f->cal_n >= 1024U) {
            for (int i = 0; i < 3; i++) {
                f->i_offset[i] = f->cal_acc[i] * (1.0f / 1024.0f);
                /* reject if offset off mid-scale by >5% [MC-01 §4.1] */
                if (f->i_offset[i] < 2048.0f * 0.95f ||
                    f->i_offset[i] > 2048.0f * 1.05f) {
                    f->fault_code = FOC_FLT_OFFSET;
                    f->state = FOC_FAULT;
                    return;
                }
            }
            f->state = FOC_IDLE;
        }
        return;
    }

    /* 2 — scale [MC-01 eq. (8)]; reconstruct nothing yet (all 3 valid at
     *     moderate duty; sector-based reselection: see foc_pick_phases TODO) */
    float ia = (raw_a - f->i_offset[0]) * BRD_AMP_PER_LSB;
    float ib = (raw_b - f->i_offset[1]) * BRD_AMP_PER_LSB;

    /* 3 — angle: MA702 blocking read (~1.6 µs) [MC-01 §5.1] */
    float theta_m = ma702_read_angle();
    float theta_e = wrap_pi((float)MOT_POLE_PAIRS * theta_m - f->theta0);
    f->theta_m = theta_m;
    f->theta_e = theta_e;

    if (f->state == FOC_ALIGN) {            /* [MC-01 §5.2] lock rotor to d-axis */
        theta_e = 0.0f;
        f->align_t++;
        float ramp = (float)f->align_t * (1.0f / (0.25f * (float)BRD_F_PWM_HZ));
        f->id_ref = (ramp < 1.0f ? ramp : 1.0f) * MOT_I_ALIGN_A;
        f->iq_ref = 0.0f;
        if (f->align_t >= (uint32_t)(0.75f * (float)BRD_F_PWM_HZ)) {  /* 0.75 s */
            f->theta0 = wrap_pi((float)MOT_POLE_PAIRS * theta_m);
            f->id_ref = 0.0f;
            pwm_disarm();
            f->state = FOC_IDLE;
            return;
        }
    } else if (f->state != FOC_RUN) {
        pwm_disarm();
        uint32_t dt = DWT->CYCCNT - t0;
        if (dt > f->isr_cycles_max) f->isr_cycles_max = dt;
        return;
    }

    /* 4 — transforms [MC-01 §3], CORDIC sin/cos */
    float s, c;
    cordic_sincos(theta_e, &s, &c);
    dq_t i_dq = park(clarke(ia, ib), s, c);
    f->id = i_dq.d; f->iq = i_dq.q;

    /* 5 — PI + decoupling feedforward [MC-01 §7.2, eq. (14)] */
    float we = f->omega_e;                  /* updated by slow loop */
    float vmax = f->vbus_v * FOC_1_SQRT3;
    pi_set_limits(&f->pi_d, -vmax, vmax);
    pi_set_limits(&f->pi_q, -vmax, vmax);
    dq_t v;
    v.d = pi_update(&f->pi_d, f->id_ref - i_dq.d, -we * MOT_L_H * i_dq.q);
    v.q = pi_update(&f->pi_q, f->iq_ref - i_dq.q,
                     we * (MOT_L_H * i_dq.d + MOT_LAMBDA_WB));
    v = v_limit_circle(v, vmax);            /* q-priority [MC-01 §6] */

    /* 6 — inverse Park with 1.5·Ts delay compensation [MC-01 eq. (10)] */
    float sc2, cc2;
    cordic_sincos(wrap_pi(theta_e + 1.5f * we * BRD_TS_S), &sc2, &cc2);
    ab_t v_ab = ipark(v, sc2, cc2);

    /* 7/8 — SVPWM, scaled by measured Vbus [MC-01 eq. (11)], write CCRs */
    float inv_vbus = (f->vbus_v > 5.0f) ? (1.0f / f->vbus_v) : 0.0f;
    abc_t d = svpwm_minmax(v_ab, inv_vbus);
    TIM1->CCR1 = (uint32_t)(d.a * (float)BRD_TIM1_ARR);
    TIM1->CCR2 = (uint32_t)(d.b * (float)BRD_TIM1_ARR);
    TIM1->CCR3 = (uint32_t)(d.c * (float)BRD_TIM1_ARR);

    /* 9 — budget check [MC-01 §9]: fault if ISR exceeds 10 µs */
    uint32_t dt = DWT->CYCCNT - t0;
    if (dt > f->isr_cycles_max) f->isr_cycles_max = dt;
    if (dt > BRD_ISR_BUDGET_CYCLES) {
        f->fault_code = FOC_FLT_TIMING;
        pwm_disarm(); f->state = FOC_FAULT;
    }
}

/* ------------------------------------------------------------------ *
 * Slow loop, 1 kHz [MC-01 §8]: speed estimate + PI, Vbus, protections
 * ------------------------------------------------------------------ */
void foc_slow_loop(void)
{
    foc_t *f = &g_foc;

    /* Vbus: software-triggered regular conversion on ADC2 (PA4/IN17) */
    ADC2->CR |= ADC_CR_ADSTART;
    while (!(ADC2->ISR & ADC_ISR_EOC)) { }
    f->vbus_v = (float)ADC2->DR * BRD_VOLT_PER_LSB;

    if (f->vbus_v < BRD_VBUS_UV_V || f->vbus_v > BRD_VBUS_OV_V) {
        if (++f->vbus_bad_ms > 1U) {        /* 1 ms qualification [MC-01 §4.3] */
            f->fault_code = FOC_FLT_VBUS;
            foc_request(FOC_FAULT);
        }
    } else {
        f->vbus_bad_ms = 0;
    }

    /* speed: unwrap + differentiate + LPF [MC-01 §8] */
    float th = f->theta_m;
    float dth = wrap_pi(th - f->theta_m_prev);
    f->theta_m_prev = th;
    float w_raw = dth * (float)BRD_F_SLOW_HZ;
    float a = FOC_2PI * CTRL_SPD_LPF_HZ / (float)BRD_F_SLOW_HZ;
    if (a > 1.0f) a = 1.0f;
    f->omega_m += a * (w_raw - f->omega_m);
    f->omega_e = f->omega_m * (float)MOT_POLE_PAIRS;

    /* speed PI -> iq_ref when enabled */
    if (f->state == FOC_RUN && f->spd_loop_en)
        f->iq_ref = pi_update(&f->pi_spd, f->omega_ref - f->omega_m, 0.0f);
}
