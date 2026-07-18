/**
 * foc_math.h — transforms, regulators, modulator  [MC-01 §3, §6, §7]
 * Amplitude-invariant convention throughout (torque carries the 3/2). Do not mix.
 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <stdint.h>
#include <math.h>

#define FOC_2PI      (6.28318530718f)
#define FOC_PI       (3.14159265359f)
#define FOC_1_SQRT3  (0.57735026919f)

typedef struct { float alpha, beta; } ab_t;
typedef struct { float d, q; }       dq_t;
typedef struct { float a, b, c; }    abc_t;

/* PI regulator with clamping anti-windup  [MC-01 §7.2] */
typedef struct {
    float kp, ki_ts;      /* ki_ts = Ki * Ts (precomputed)     */
    float integ;
    float out_min, out_max;
} pi_t;

static inline void pi_init(pi_t *r, float kp, float ki, float ts,
                           float omin, float omax)
{
    r->kp = kp; r->ki_ts = ki * ts; r->integ = 0.0f;
    r->out_min = omin; r->out_max = omax;
}

static inline void pi_set_limits(pi_t *r, float omin, float omax)
{
    r->out_min = omin; r->out_max = omax;
    if (r->integ > omax) r->integ = omax;      /* keep state consistent */
    if (r->integ < omin) r->integ = omin;
}

/* Backward-Euler PI, conditional integration [MC-01 §7.2 listing] */
static inline float pi_update(pi_t *r, float err, float ff)
{
    float u_unsat = r->kp * err + r->integ + ff;
    float u = u_unsat;
    if (u > r->out_max) u = r->out_max;
    else if (u < r->out_min) u = r->out_min;
    /* integrate only if not saturated, or if error drives out of saturation */
    if ((u == u_unsat) || (err * u_unsat < 0.0f))
        r->integ += r->ki_ts * err;
    return u;
}

/* Clarke, i_a + i_b + i_c = 0   [MC-01 eq. (6)] */
static inline ab_t clarke(float ia, float ib)
{
    ab_t o;
    o.alpha = ia;
    o.beta  = (ia + 2.0f * ib) * FOC_1_SQRT3;
    return o;
}

/* Park / inverse Park  [MC-01 eq. (7)]; sin/cos supplied by CORDIC */
static inline dq_t park(ab_t i, float s, float c)
{
    dq_t o;
    o.d =  i.alpha * c + i.beta * s;
    o.q = -i.alpha * s + i.beta * c;
    return o;
}

static inline ab_t ipark(dq_t v, float s, float c)
{
    ab_t o;
    o.alpha = v.d * c - v.q * s;
    o.beta  = v.d * s + v.q * c;
    return o;
}

/* Two-axis voltage limit, q-priority, Vmax = Vbus/sqrt(3) [MC-01 §6, §7.2] */
static inline dq_t v_limit_circle(dq_t v, float vmax)
{
    if (v.d >  vmax) v.d =  vmax;
    if (v.d < -vmax) v.d = -vmax;
    float q_head = sqrtf(vmax * vmax - v.d * v.d);
    if (v.q >  q_head) v.q =  q_head;
    if (v.q < -q_head) v.q = -q_head;
    return v;
}

/* Min-max (SVPWM-equivalent) modulator [MC-01 eq. (11)].
 * inv_vbus = 1/Vbus precomputed once per cycle (no division in hot path).
 * Returns duties in [0,1]. */
static inline abc_t svpwm_minmax(ab_t v, float inv_vbus)
{
    abc_t d;
    float va = v.alpha;
    float vb = -0.5f * v.alpha + 0.8660254038f * v.beta;
    float vc = -0.5f * v.alpha - 0.8660254038f * v.beta;

    float vmax = va, vmin = va;
    if (vb > vmax) vmax = vb;
    if (vc > vmax) vmax = vc;
    if (vb < vmin) vmin = vb;
    if (vc < vmin) vmin = vc;
    float vcm = 0.5f * (vmax + vmin);

    d.a = 0.5f + (va - vcm) * inv_vbus;
    d.b = 0.5f + (vb - vcm) * inv_vbus;
    d.c = 0.5f + (vc - vcm) * inv_vbus;

    /* numerical safety clamp — the circle limiter should make this a no-op */
    if (d.a < 0.0f) d.a = 0.0f; else if (d.a > 1.0f) d.a = 1.0f;
    if (d.b < 0.0f) d.b = 0.0f; else if (d.b > 1.0f) d.b = 1.0f;
    if (d.c < 0.0f) d.c = 0.0f; else if (d.c > 1.0f) d.c = 1.0f;
    return d;
}

/* wrap to [-pi, pi) */
static inline float wrap_pi(float a)
{
    while (a >=  FOC_PI) a -= FOC_2PI;
    while (a <  -FOC_PI) a += FOC_2PI;
    return a;
}

#endif /* FOC_MATH_H */
