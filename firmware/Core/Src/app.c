/*
 * app.c - STM32G431 (NUCLEO-G431RB) hardware layer
 *
 * Only two lines are added to the main.c that CubeMX generates:
 *     USER CODE BEGIN 2   ->  app_init();
 *     inside while(1)     ->  app_loop();
 *
 * Pins (Arduino connector):
 *   D5  PB4  TIM3_CH1   fan PWM, 25 kHz  -> R5 1k -> Q2 2N2222 (open collector, INVERTED logic)
 *   D10 PB6  TIM4_CH1   heater PWM, 1 kHz -> R1 100R -> Q1 IRLZ44N gate
 *   D6  PB10 TIM2_CH3   fan tach (input capture), pulled up to 3.3 V by R7 10k
 *   D7  PA8  GPIO out   FAN_ON -> R9 1k -> Q4 2N2222 -> Q3 IRF9Z24N (fan 12 V supply)
 *   A1  PA1  ADC1_IN2   block NTC
 *   A3  PB0  ADC1_IN15  ambient NTC
 *   A4  PC1  ADC1_IN7   potentiometer (heater power)
 *   A5  PC0  ADC1_IN6   Vbus (47k/10k divider) -- default NOT FITTED, see USE_VBUS_ADC
 *   PA2/PA3  LPUART1    ST-Link virtual COM port, 115200 8N1
 *   PC13     B1 (blue button) changes the mode
 *   PA5      LD2 (green user LED, same pin as D13) status light:
 *            normal -> short blink once a second (firmware running)
 *            ALARM  -> fast blink at 5 Hz (over-temperature, sensor fault, fan stalled)
 *            A 330 ohm + external red LED (to GND) on D13 blinks the same way.
 */
#include "main.h"
#include "control.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

extern TIM_HandleTypeDef htim2, htim3, htim4, htim6;
extern ADC_HandleTypeDef hadc1;
extern UART_HandleTypeDef hlpuart1;

/* ---- Heater power (the feedforward uses it) --------------------------------
 * USE_VBUS_ADC 0 (default, SAFE): the Vbus divider (47k/10k) is NOT fitted and PC0 stays free.
 *   If the lower resistor of the divider loses contact on the breadboard, 12 V reaches the ADC
 *   pin through 47k. The TT/FT pins of the STM32G4 have no clamp diode to VDD and can be damaged.
 *   Instead the adapter voltage is measured once with a multimeter and written to VBUS_FIXED.
 * USE_VBUS_ADC 1: if the divider is fitted, it is read by the ADC (rank 4 = IN6, PC0).
 *
 * R_HEATER_EFF: the value that gives the REAL power reaching the heater when the crocodile
 *   clips and contacts lose some of it. Measure the current I with the heater at 100 %:
 *   R_HEATER_EFF = VBUS^2 / (I^2 * 22)
 *   Example: 12.0 V, 0.46 A -> 144 / (0.2116 * 22) = 30.9 ohm.  22.0 in a lossless circuit.
 */
/* ---- NTC divider: 3.3 V -- NTC_R_TOP -- (ADC) -- NTC -- GND --------------------------
 * NTC_TYPE 0: 10 kΩ temperature sensing NTC (MF52 103, B3950). Top resistor 10 kΩ.
 * NTC_TYPE 1: the "10D-5" parts we had = 10 Ω POWER NTC (MF72 inrush limiter, B ~2800 K,
 *             R25 tolerance ±20 %). With a 10 kΩ top resistor the output is ~4 mV, unusable.
 *             The top resistor becomes 100 Ω: ~30 mA per sensor, ~7 mV/°C (~9 ADC steps/°C),
 *             self-heating ~1-2 °C in air. The R25 values are calibrated at room temperature
 *             (tools/fit_model.py ntc).
 */
#define NTC_TYPE       1
#if NTC_TYPE == 0
  #define NTC_R_TOP    10000.0f
  #define NTC_R25_BLK  10000.0f
  #define NTC_R25_AMB  10000.0f
  #define NTC_BETA     3950.0f
#else
  #define NTC_R_TOP    98.5f       /* measured with a multimeter (2026-12-20) */
  #define NTC_R25_BLK  10.0f       /* update after calibration */
  #define NTC_R25_AMB  10.0f       /* update after calibration */
  #define NTC_BETA     2800.0f
#endif

#define USE_VBUS_ADC   0
#define VBUS_FIXED     12.23f   /* measured under load (2026-12-20) */
#define R_HEATER_EFF   29.5f    /* 12.23 V, 0.48 A: V^2/(I^2*22) */
#define VBUS_GAIN  (3.3f / 4095.0f * 5.7f)     /* (47k+10k)/10k */
#define TACH_PPR   2.0f                        /* 2 pulses per revolution */

static volatile uint16_t adc_buf[4];           /* DMA: [block, ambient, pot, vbus] */
static volatile uint8_t  tick_10hz;
static volatile uint32_t tach_last, tach_period_us, tach_edges;
static volatile char     rx_ch;
static char              cmd[24];
static uint8_t           cmd_len;
static volatile uint8_t  cmd_ready;

static ctrl_t c;
static float heater_cmd = -1.0f;               /* <0: read the pot, 0..1: from UART */
static uint32_t step_n;
static GPIO_PinState btn_idle, btn_prev;

/* ---------------- outputs ---------------- */
static void fan_pwm_set(float duty)            /* duty as the fan sees it, 0..1 */
{
    /* The 2N2222 pulls the fan PWM wire to GND, STM high -> fan low. Hence inverted. */
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)((1.0f - duty) * (float)(arr + 1)));
}
static void heater_set(float duty)
{
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim4);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (uint32_t)(duty * (float)(arr + 1)));
}
static void status_led(ctrl_alarm_t alarm, uint32_t step)
{
    GPIO_PinState on;
    if (alarm != ALARM_NONE) on = (step & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET;   /* 100 ms on / 100 ms off */
    else                     on = (step % 10u == 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET; /* 100 ms every second */
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, on);
}
static void fan_power_set(int on)
{
    HAL_GPIO_WritePin(FAN_ON_GPIO_Port, FAN_ON_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ---------------- interrupts ---------------- */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) tick_10hz = 1;
}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
        uint32_t now = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);   /* 1 µs */
        uint32_t p = now - tach_last;                                      /* safe across 32-bit overflow */
        if (p > 1500u) {                       /* < 1.5 ms = above 20000 rpm: noise, drop it */
            tach_period_us = p; tach_last = now; tach_edges++;
        }
    }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == LPUART1) {
        char ch = rx_ch;
        if (!cmd_ready) {
            if (ch == '\n' || ch == '\r') { if (cmd_len) { cmd[cmd_len] = 0; cmd_ready = 1; } }
            else if (cmd_len < sizeof(cmd) - 1) cmd[cmd_len++] = ch;
        }
        HAL_UART_Receive_IT(&hlpuart1, (uint8_t *)&rx_ch, 1);
    }
}

/* ---------------- helpers ---------------- */
static void uart_print(const char *s) { HAL_UART_Transmit(&hlpuart1, (uint8_t *)s, strlen(s), 50); }

static float tach_rpm(void)
{
    static uint32_t edges_prev, quiet_ms;
    uint32_t e = tach_edges;
    if (e == edges_prev) quiet_ms += 100; else quiet_ms = 0;
    edges_prev = e;
    if (quiet_ms >= 500 || tach_period_us == 0) return 0.0f;    /* no pulse for 0.5 s: stopped */
    return 60.0e6f / ((float)tach_period_us * TACH_PPR);
}

/* Commands: M0..M3 mode | F<0-100> manual fan (-1: fan off) | H<0-100> heater (-1: pot)
 *           S<°C> fixed setpoint (0: ambient+offset) | O<°C> offset | P0/P1 split range */
static void handle_cmd(void)
{
    float v = strtof(&cmd[1], NULL);
    switch (cmd[0]) {
    case 'M': case 'm': ctrl_set_mode(&c, (ctrl_mode_t)((int)v & 3)); break;
    case 'F': case 'f': c.manual_fan = v < 0 ? -1.0f : v / 100.0f;    break;
    case 'H': case 'h': heater_cmd   = v < 0 ? -1.0f : v / 100.0f;    break;
    case 'S': case 's': c.sp_fixed   = v;                             break;
    case 'O': case 'o': c.sp_offset  = v;                             break;
    case 'P': case 'p': c.split_enable = (v != 0);                    break;
    default: uart_print("# ? command\r\n");
    }
    cmd_len = 0; cmd_ready = 0;
}

/* ---------------- main functions ---------------- */
void app_init(void)
{
    ctrl_init(&c);
    fan_power_set(1);                          /* safe start: fan on, heater off */
    fan_pwm_set(1.0f);
    heater_set(0.0f);

    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, 4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_3);
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_UART_Receive_IT(&hlpuart1, (uint8_t *)&rx_ch, 1);

    btn_idle = btn_prev = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);   /* learn the released level */
    uart_print("t,mode,T_blk,T_amb,sp,heater,P,rpm,n_ref,fan_duty,fan_on,alarm\r\n");
}

void app_loop(void)
{
    if (cmd_ready) handle_cmd();
    if (!tick_10hz) return;
    tick_10hz = 0;
    step_n++;

    /* button: reading it every 100 ms already debounces it */
    GPIO_PinState b = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
    if (b != btn_idle && btn_prev == btn_idle) ctrl_set_mode(&c, (ctrl_mode_t)((c.mode + 1) & 3));
    btn_prev = b;

    /* measurements */
    ctrl_in_t in;
    in.t_blk = ntc_celsius(adc_buf[0], NTC_R_TOP, NTC_R25_BLK, NTC_BETA);
    in.t_amb = ntc_celsius(adc_buf[1], NTC_R_TOP, NTC_R25_AMB, NTC_BETA);
    in.sensor_ok = (in.t_blk > -20.0f && in.t_blk < 100.0f && in.t_amb > -20.0f && in.t_amb < 60.0f);
#if USE_VBUS_ADC
    float vbus = adc_buf[3] * VBUS_GAIN;
#else
    float vbus = VBUS_FIXED;
#endif
    float h = (heater_cmd >= 0.0f) ? heater_cmd : adc_buf[2] / 4095.0f;
    if (h < 0.03f) h = 0.0f;                       /* no jitter at the ends of the pot */
    in.p_heat = vbus * vbus / R_HEATER_EFF * h;    /* the feedforward uses this value */
    in.rpm = tach_rpm();

    /* control */
    ctrl_out_t o;
    ctrl_step(&c, &in, &o);

    /* outputs */
    heater_set(o.heater_allow ? h : 0.0f);
    fan_power_set(o.fan_power);
    fan_pwm_set(o.fan_duty);
    status_led(o.alarm, step_n);

    /* 1 Hz CSV log (CubeIDE: Project > Properties > MCU Settings > "Use float with printf") */
    if (step_n % 10 == 0) {
        char s[128];
        snprintf(s, sizeof s, "%lu,%d,%.2f,%.2f,%.2f,%.0f,%.2f,%.0f,%.3f,%.3f,%d,%d\r\n",
                 (unsigned long)(step_n / 10), c.mode, in.t_blk, in.t_amb, o.sp, h * 100.0f,
                 in.p_heat, in.rpm, o.n_ref, o.fan_duty, o.fan_power, o.alarm);
        uart_print(s);
    }
}
