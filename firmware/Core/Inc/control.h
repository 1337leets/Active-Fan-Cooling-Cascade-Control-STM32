/*
 * control.h - Active fan cooling: hardware independent control core
 *
 * This module does not touch the HAL. The same code is compiled on the STM32 (app.c)
 * and on the PC for the software-in-the-loop (SIL) test (sil/sil_test.c).
 *
 * Structure:
 *   outer loop : temperature PI (+ feedforward from the heater power)  -> n_ref (wanted fan speed, 0..1)
 *   split range: n_ref >= n_min  -> fan always powered, the PWM wire sets its speed (inner loop)
 *                n_ref <  n_min  -> fan supply switched on and off, time proportional (10 s period)
 *   inner loop : fan speed PI (tach) -> fan PWM duty
 */
#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>

typedef enum {
    MODE_MANUAL = 0,   /* open loop, fan duty set by hand (tests 1-3)          */
    MODE_ONOFF  = 1,   /* classic thermostat, fan full / minimum               */
    MODE_PI     = 2,   /* cascade PI (outer temperature, inner fan speed)      */
    MODE_PI_FF  = 3    /* cascade PI + feedforward from the heater power       */
} ctrl_mode_t;

typedef enum { ALARM_NONE = 0, ALARM_OVERTEMP = 1, ALARM_SENSOR = 2, ALARM_FAN_STALL = 3 } ctrl_alarm_t;

typedef struct {
    float kp, ki;      /* kp output/error, ki output/(error*s)                 */
    float i;           /* integral state                                       */
    float lo, hi;      /* output limits                                        */
} pi_t;

typedef struct {
    /* --- settings --- */
    float dt;           /* sample period [s]                                   */
    float sp_offset;    /* setpoint = T_ambient + sp_offset [°C]               */
    float sp_fixed;     /* if > 0, fixed setpoint [°C] (sp_offset is ignored)  */
    float t_safe;       /* software safety limit [°C]                          */
    float t_safe_hyst;  /* alarm clears below t_safe - t_safe_hyst [°C]        */
    float onoff_hyst;   /* on/off hysteresis [°C]                              */
    float n_min;        /* fan speed at 0 % PWM / maximum speed                */
    float rpm_max;      /* fan speed at 100 % PWM [rpm]                        */
    float g_nat, k_fan; /* feedforward model G = g_nat + k_fan*n^0.8 [W/K]     */
    int   split_enable; /* 1: switch the fan supply on and off below minimum   */
    float burst_period; /* time proportional period [s]                        */
    float burst_min_on; /* shortest on time that lets the fan spin up [s]      */
    float stall_time;   /* alarm if no tach pulse for this long with fan on [s]*/

    /* --- run state --- */
    ctrl_mode_t mode;
    float manual_fan;   /* fan duty 0..1 in MODE_MANUAL, < 0 means fan off     */
    pi_t  outer, inner;
    int   burst;        /* 1: we are in the on/off region of the split range   */
    float burst_t;      /* time inside the period [s]                          */
    float burst_f;      /* on fraction locked for this period 0..1             */
    float burst_per;    /* length of this period [s]                           */
    float burst_acc;    /* sum of n_ref/n_min over the period (for the mean)   */
    int   burst_cnt;
    float n_filt;       /* filtered n_ref (for the split range decision)       */
    int   ot_latched;   /* over-temperature alarm latch                        */
    float n_ref_last;   /* last applied n_ref (for bumpless mode change)       */
    int   bumpless;     /* 1: set the integral from it at the next PI step     */
    int   onoff_on;     /* state of the on/off mode                            */
    float stall_t;      /* time without tach [s]                               */
} ctrl_t;

typedef struct {
    float t_blk;        /* block (plate) temperature [°C]                      */
    float t_amb;        /* ambient temperature [°C]                            */
    float p_heat;       /* heater power [W] = V^2/R * duty                     */
    float rpm;          /* measured fan speed [rpm], 0 if the fan is off       */
    int   sensor_ok;    /* NTC readings are plausible                          */
} ctrl_in_t;

typedef struct {
    float fan_duty;     /* PWM duty sent to the fan 0..1 (as the fan sees it)  */
    int   fan_power;    /* 1: the fan 12 V supply is on                        */
    int   heater_allow; /* 0: cut the heater (safety)                          */
    float sp;           /* setpoint in use [°C]                                */
    float n_ref;        /* fan speed wanted by the outer loop 0..1             */
    ctrl_alarm_t alarm;
} ctrl_out_t;

void  ctrl_init(ctrl_t *c);
void  ctrl_step(ctrl_t *c, const ctrl_in_t *in, ctrl_out_t *out);
void  ctrl_set_mode(ctrl_t *c, ctrl_mode_t m);
float pi_step(pi_t *p, float e, float ff, float dt, int freeze);

/* NTC: 3.3 V - R_top - node - NTC - GND divider, 12 bit ADC */
float ntc_celsius(uint16_t adc, float r_top, float r25, float beta);
/* Feedforward: fan speed 0..1 needed to hold the setpoint at this power */
float ff_fan_speed(const ctrl_t *c, float p_heat, float t_amb, float sp);

#endif
