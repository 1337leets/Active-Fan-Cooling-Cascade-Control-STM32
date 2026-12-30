/*
 * sil_test.c - Software-in-the-loop (SIL) test
 * The control.c that goes to the STM32 is connected, UNCHANGED, to a thermal model on the PC.
 * The model parameters are estimates, to be updated after measurement.
 *
 * Build: gcc -O2 -I../Core/Inc sil_test.c ../Core/Src/control.c -lm -o sil_test
 * Run:   ./sil_test   -> files sil_A_*.csv and sil_B_*.csv
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "control.h"

/* ---- the "real" plant (with small differences the controller does not know) ---- */
#define C_TH      78.0f    /* J/K */
#define G_NAT     0.18f    /* W/K (the controller assumes 0.16, +12 % model error) */
#define K_FAN     0.26f    /* the controller assumes 0.30, -13 % model error */
#define N_MIN_T   0.154f   /* measured fan (2026-12-20) */
#define RPM_MAX_T 4328.0f  /* measured fan */
#define TAU_UP    1.5f     /* fan spin-up [s] */
#define TAU_COAST 3.0f     /* coast-down when the fan supply is cut [s] */
#define DEAD      2.0f     /* time for the heat to reach the NTC [s] */
#define TAU_NTC   3.0f
#define NOISE     0.05f
#define V_BUS     12.0f
#define R_HEAT    22.0f

static float randn(void) {            /* Box-Muller */
    float u1 = (rand() + 1.0f) / (RAND_MAX + 2.0f), u2 = (rand() + 1.0f) / (RAND_MAX + 2.0f);
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

typedef float (*profile_fn)(float t);
static float stepA(float t) { return t < 200.0f ? 0.7f : 1.0f; }
static float stepB(float t) { return t < 200.0f ? 1.0f : 0.6f; }

static void run(const char *fname, ctrl_mode_t mode, int split, profile_fn duty_of_t,
                float t_end, float sp_off, float T0, float n0)
{
    srand(3);
    ctrl_t c; ctrl_init(&c);
    c.split_enable = split; c.sp_offset = sp_off;
    ctrl_set_mode(&c, mode);
    const float Ta = 20.0f, dt = c.dt;

    /* start at steady state, set the outer integral to the initial speed */
    float ff0 = (mode == MODE_PI_FF) ? ff_fan_speed(&c, V_BUS*V_BUS/R_HEAT*duty_of_t(0), Ta, Ta+sp_off) : 0.0f;
    c.outer.i = n0 - ff0;

    float T = T0, Ts = T0, n = n0;
    int nd = (int)(DEAD / dt), head = 0;
    float buf[64]; for (int k = 0; k < nd; k++) buf[k] = T0;

    FILE *f = fopen(fname, "w");
    fprintf(f, "t,T,sp,n,fan_power,P,n_ref\n");
    ctrl_out_t o = {0};
    for (int i = 0; i < (int)(t_end / dt); i++) {
        float t = i * dt;
        float P = V_BUS * V_BUS / R_HEAT * duty_of_t(t);

        ctrl_in_t in;
        in.t_blk = Ts + NOISE * randn();
        in.t_amb = Ta + NOISE * randn();
        in.p_heat = P;                                  /* on the STM32: Vbus^2/R*duty */
        in.rpm = o.fan_power ? n * RPM_MAX_T : 0.0f;    /* no tach while the fan is off */
        in.sensor_ok = 1;
        ctrl_step(&c, &in, &o);
        if (!o.heater_allow) P = 0.0f;

        /* fan dynamics */
        float n_t = o.fan_power ? N_MIN_T + (1.0f - N_MIN_T) * powf(o.fan_duty, 1.2f) /* %50 -> 2258 rpm */ : 0.0f;
        float tau = o.fan_power ? TAU_UP : TAU_COAST;
        n += dt / tau * (n_t - n);

        /* thermal model */
        T += dt / C_TH * (P - (G_NAT + K_FAN * powf(n > 0 ? n : 0, 0.8f)) * (T - Ta));
        float delayed = buf[head]; buf[head] = T; head = (head + 1) % nd;
        Ts += dt / TAU_NTC * (delayed - Ts);

        if (i % 5 == 0)
            fprintf(f, "%.1f,%.3f,%.3f,%.3f,%d,%.2f,%.3f\n", t, T, o.sp, n, o.fan_power, P, o.n_ref);
    }
    fclose(f);
    printf("%-28s done\n", fname);
}

int main(void)
{
    /* A: heater 70 % -> 100 %, setpoint ambient + 16.4 °C, split range off */
    float spA = 16.4f, TA = 20.0f + spA;
    float nA = powf((0.7f*V_BUS*V_BUS/R_HEAT / spA - G_NAT) / K_FAN, 1.0f/0.8f);
    run("sil_A_onoff.csv", MODE_ONOFF, 0, stepA, 800, spA, TA, nA);
    run("sil_A_pi.csv",    MODE_PI,    0, stepA, 800, spA, TA, nA);
    run("sil_A_piff.csv",  MODE_PI_FF, 0, stepA, 800, spA, TA, nA);

    /* B: heater 100 % -> 60 %, setpoint ambient + 20 °C, split range off/on */
    float spB = 20.0f, TB = 20.0f + spB;
    float nB = powf((V_BUS*V_BUS/R_HEAT / spB - G_NAT) / K_FAN, 1.0f/0.8f);
    run("sil_B_nosplit.csv", MODE_PI_FF, 0, stepB, 1500, spB, TB, nB);
    run("sil_B_split.csv",   MODE_PI_FF, 1, stepB, 1500, spB, TB, nB);
    return 0;
}
