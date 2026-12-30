/*
 * control.c - Active fan cooling: control core (no HAL, also compiles on the PC)
 */
#include "control.h"
#include <math.h>

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* ------------------------------------------------------------------ */
/* NTC: Beta equation                                                  */
/* ------------------------------------------------------------------ */
float ntc_celsius(uint16_t adc, float r_top, float r25, float beta)
{
    if (adc < 5 || adc > 4090) return -273.15f;           /* open or shorted */
    float r = r_top * (float)adc / (4095.0f - (float)adc);
    float inv_t = 1.0f / 298.15f + logf(r / r25) / beta;
    return 1.0f / inv_t - 273.15f;
}

/* ------------------------------------------------------------------ */
/* PI: conditional integration (anti-windup)                           */
/* ------------------------------------------------------------------ */
float pi_step(pi_t *p, float e, float ff, float dt, int freeze)
{
    float u = ff + p->kp * e + p->i;
    float u_sat = clampf(u, p->lo, p->hi);
    /* while saturated, do not integrate in the direction that grows the error */
    int windup = (u > p->hi && e > 0.0f) || (u < p->lo && e < 0.0f);
    if (!freeze && !windup) p->i += p->ki * e * dt;
    return u_sat;
}

/* ------------------------------------------------------------------ */
/* Feedforward: at steady state P = G(n)*(sp - Ta), G = g_nat + k_fan*n^0.8 */
/* ------------------------------------------------------------------ */
float ff_fan_speed(const ctrl_t *c, float p_heat, float t_amb, float sp)
{
    float dT = sp - t_amb;
    if (dT < 0.5f) return 1.0f;                       /* target too close to ambient */
    float g_need = p_heat / dT;
    float x = (g_need - c->g_nat) / c->k_fan;
    if (x <= 0.0f) return 0.0f;
    return clampf(powf(x, 1.0f / 0.8f), 0.0f, 1.0f);
}

void ctrl_init(ctrl_t *c)
{
    c->dt           = 0.1f;
    c->sp_offset    = 16.0f;   /* to be updated after the first measurement */
    c->sp_fixed     = 0.0f;
    c->t_safe       = 55.0f;   /* thermostat at 60 °C, the software acts before it */
    c->t_safe_hyst  = 2.0f;    /* alarm clears below 53 °C (no chatter at the limit) */
    c->onoff_hyst   = 0.5f;
    c->n_min        = 0.15f;   /* measured 2026-12-20: 0 % PWM -> 666 rpm */
    c->rpm_max      = 4328.0f; /* measured 2026-12-20 */
    c->g_nat        = 0.16f;   /* estimate, to be measured with test 3 */
    c->k_fan        = 0.30f;
    c->split_enable = 1;
    c->burst_period = 10.0f;
    c->burst_min_on = 2.5f;
    c->stall_time   = 3.0f;

    /* Outer loop: SIMC (K ~13 °C, tau ~230 s, theta ~5.5 s) -> Kc ~1.6 1/°C, Ti ~44 s */
    c->outer.kp = 1.6f;  c->outer.ki = 1.6f / 44.0f;  c->outer.i = 0.0f;
    c->outer.lo = 0.0f;  c->outer.hi = 1.0f;
    /* Inner loop: fan speed (normalized) -> duty, static inverse model + PI correction */
    c->inner.kp = 0.5f;  c->inner.ki = 0.8f;          c->inner.i = 0.0f;
    c->inner.lo = 0.0f;  c->inner.hi = 1.0f;

    c->mode = MODE_MANUAL;
    c->manual_fan = 1.0f;
    c->burst = 0; c->burst_t = 0.0f; c->onoff_on = 1; c->stall_t = 0.0f; c->ot_latched = 0;
    c->burst_f = 0.0f; c->burst_per = c->burst_period; c->burst_acc = 0.0f; c->burst_cnt = 0;
    c->n_ref_last = 0.5f; c->bumpless = 1;
    c->n_filt = 1.0f;
}

void ctrl_set_mode(ctrl_t *c, ctrl_mode_t m)
{
    if (m == c->mode) return;
    c->mode = m;
    c->bumpless = 1;     /* the outer integral is set at the first PI step so that the last n_ref carries on */
    c->inner.i = 0.0f;
    c->burst = 0; c->burst_t = 0.0f;
}

/* Inner loop: wanted normalized speed -> fan PWM duty */
static float inner_loop(ctrl_t *c, float n_ref, float rpm, int freeze)
{
    float n_meas = rpm / c->rpm_max;
    /* approximate inverse of the fan PWM -> speed curve, n = n_min + (1-n_min)*duty */
    float duty_ff = clampf((n_ref - c->n_min) / (1.0f - c->n_min), 0.0f, 1.0f);
    return pi_step(&c->inner, n_ref - n_meas, duty_ff, c->dt, freeze);
}

void ctrl_step(ctrl_t *c, const ctrl_in_t *in, ctrl_out_t *out)
{
    float sp = (c->sp_fixed > 0.0f) ? c->sp_fixed : in->t_amb + c->sp_offset;
    out->sp = sp;
    out->alarm = ALARM_NONE;
    out->heater_allow = 1;

    /* ---------------- safety ---------------- */
    if (!in->sensor_ok) {
        out->alarm = ALARM_SENSOR;
    } else {
        /* latch with hysteresis, set at t_safe, cleared below t_safe - t_safe_hyst */
        if (in->t_blk > c->t_safe) c->ot_latched = 1;
        else if (in->t_blk < c->t_safe - c->t_safe_hyst) c->ot_latched = 0;
        if (c->ot_latched) out->alarm = ALARM_OVERTEMP;
    }
    if (out->alarm != ALARM_NONE) {
        out->heater_allow = 0;
        out->fan_power = 1; out->fan_duty = 1.0f; out->n_ref = 1.0f;
        return;
    }

    float n_ref = 1.0f;
    float fan_duty = 1.0f;
    int   fan_power = 1;

    switch (c->mode) {
    case MODE_MANUAL:
        if (c->manual_fan < 0.0f) { fan_power = 0; fan_duty = 0.0f; }
        else                      { fan_duty = clampf(c->manual_fan, 0.0f, 1.0f); }
        n_ref = fan_duty;
        break;

    case MODE_ONOFF:
        if (in->t_blk > sp + c->onoff_hyst)      c->onoff_on = 1;
        else if (in->t_blk < sp - c->onoff_hyst) c->onoff_on = 0;
        n_ref = c->onoff_on ? 1.0f : 0.0f;
        fan_duty = c->onoff_on ? 1.0f : 0.0f;          /* when off, minimum speed */
        fan_power = c->onoff_on || !c->split_enable;   /* with split range it stops completely */
        break;

    case MODE_PI:
    case MODE_PI_FF: {
        float ff = (c->mode == MODE_PI_FF) ? ff_fan_speed(c, in->p_heat, in->t_amb, sp) : 0.0f;
        c->outer.lo = c->split_enable ? 0.0f : c->n_min;
        if (c->bumpless) {
            /* Bumpless transfer: integral that keeps the output at the last n_ref, using the feedforward of the NEW mode */
            c->outer.i = c->n_ref_last - ff - c->outer.kp * (in->t_blk - sp);
            c->bumpless = 0;
        }
        n_ref = pi_step(&c->outer, in->t_blk - sp, ff, c->dt, 0);   /* hot -> positive error -> more fan */

        /* ---------- split-range ---------- */
        /* Decide on the filtered n_ref (tau = 5 s) so that noise does not toggle between the regions */
        c->n_filt += c->dt / 5.0f * (n_ref - c->n_filt);
        if (c->split_enable) {
            if (!c->burst && c->n_filt < 0.75f * c->n_min) {
                c->burst = 1; c->burst_t = 0.0f; c->burst_acc = 0.0f; c->burst_cnt = 0;
                c->burst_per = c->burst_period;
                c->burst_f = clampf(c->n_filt / c->n_min, 0.0f, 1.0f);  /* smooth transition */
            }
            else if (c->burst && c->n_filt > 1.25f * c->n_min) { c->burst = 0; c->inner.i = 0.0f; }
        } else {
            c->burst = 0;
        }

        if (c->burst) {
            /* Time proportional: the fraction is locked at the START of each period (the mean
             * of the previous period), so sensor noise does not chatter the fan like a relay. */
            c->burst_acc += clampf(n_ref / c->n_min, 0.0f, 1.0f);
            c->burst_cnt++;
            c->burst_t += c->dt;
            if (c->burst_t >= c->burst_per) {
                float f = c->burst_acc / (float)c->burst_cnt;
                c->burst_acc = 0.0f; c->burst_cnt = 0; c->burst_t = 0.0f;
                c->burst_per = c->burst_period;
                if (f > 0.01f && f * c->burst_period < c->burst_min_on) {  /* let the fan spin up */
                    c->burst_per = c->burst_min_on / f;
                    if (c->burst_per > 120.0f) c->burst_per = 120.0f;
                }
                c->burst_f = f;
            }
            fan_power = (c->burst_f > 0.01f) && (c->burst_t < c->burst_f * c->burst_per);
            fan_duty = 0.0f;                                     /* minimum speed while on */
            (void)inner_loop(c, c->n_min, in->rpm, 1);           /* inner loop frozen */
        } else {
            fan_power = 1;
            fan_duty = inner_loop(c, n_ref < c->n_min ? c->n_min : n_ref, in->rpm, 0);
        }
        break;
    }
    }

    /* ---------------- fan stall detection ---------------- */
    if (fan_power && in->rpm < 100.0f) {
        c->stall_t += c->dt;
        if (c->stall_t > c->stall_time) out->alarm = ALARM_FAN_STALL;
    } else {
        c->stall_t = 0.0f;
    }
    if (out->alarm == ALARM_FAN_STALL) out->heater_allow = 0;   /* no heating if the fan does not turn */

    c->n_ref_last = n_ref;
    out->n_ref = n_ref;
    out->fan_duty = fan_duty;
    out->fan_power = fan_power;
}
