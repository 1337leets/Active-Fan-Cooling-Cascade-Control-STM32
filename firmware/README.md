# Firmware (STM32G431, NUCLEO-G431RB)

## Files

| File | What it does |
|---|---|
| `Core/Inc/control.h`, `Core/Src/control.c` | Control core. NTC conversion, PI with anti-windup, feedforward, cascade, split range and safety. It does not use HAL, so it also compiles on a PC |
| `Core/Src/app.c`, `Core/Inc/app.h` | Hardware layer. PWM, tach, ADC with DMA, LPUART1 log and commands, button |
| `sil/sil_test.c` | Software-in-the-loop test. `control.c` is connected to a thermal model without any change |
| `../openplc/fan_control.st` | The same algorithm in IEC 61131-3 Structured Text for OpenPLC |

## CubeMX settings (NUCLEO-G431RB, 170 MHz)

| Peripheral | Pin | Setting |
|---|---|---|
| TIM3 CH1 PWM | PB4 (D5) | PSC 0, ARR 6799, 25 kHz (fan) |
| TIM4 CH1 PWM | PB6 (D10) | PSC 169, ARR 999, 1 kHz (heater) |
| TIM2 CH3 input capture | PB10 (D6) | PSC 169 for 1 µs ticks, rising edge, filter 8, TIM2 interrupt on |
| TIM6 | none | PSC 16999, ARR 999, 10 Hz, interrupt on |
| ADC1 | PA1 IN2, PB0 IN15, PC1 IN7, PC0 IN6 | Scan, continuous, circular DMA (half-word), 247.5 cycle sampling, 16x oversampling with shift 4. The rank order is fixed. 1 = IN2 (block NTC), 2 = IN15 (ambient NTC), 3 = IN7 (pot), 4 = IN6 (Vbus). `adc_buf[0..3]` assumes this order |
| LPUART1 | PA2/PA3 | 115200 8N1, interrupt on (ST-Link virtual COM port) |
| GPIO output | PA8 (D7) | User label `FAN_ON` |
| GPIO input | PC13 | B1 (board default) |
| GPIO output | PA5 (D13) | LD2 (board default), status and alarm light |

By default the firmware is built with `USE_VBUS_ADC 0`. The 47k/10k divider is not fitted and PC0 stays free. ADC rank 4 can stay configured, its value is simply not used. The adapter voltage goes in `VBUS_FIXED` and the effective heater resistance with contact losses goes in `R_HEATER_EFF` (see the formula at the top of `app.c`).

In `main.c` the only additions are `#include "app.h"`, `app_init();` under `USER CODE BEGIN 2` and `app_loop();` inside `while(1)`. For float output in printf, turn on Project > Properties > C/C++ Build > Settings > MCU Settings > "Use float with printf".

## Serial commands (end each line with \n)

| Command | Meaning |
|---|---|
| `M0` `M1` `M2` `M3` | Manual, on/off, cascade PI, PI + feedforward |
| `F50` | Manual fan at 50 % (`F-1` turns the fan off) |
| `H70` | Heater at 70 % (`H-1` reads the pot again) |
| `S42` | Fixed setpoint of 42 °C (`S0` goes back to ambient + offset) |
| `O16` | Setpoint offset above ambient |
| `P1` / `P0` | Split range on / off |

The board prints one CSV line per second with the columns `t,mode,T_blk,T_amb,sp,heater,P,rpm,n_ref,fan_duty,fan_on,alarm`. Lines that start with `#` are messages.

## SIL test

```
cd sil
gcc -O2 -I../Core/Inc sil_test.c ../Core/Src/control.c -lm -o sil_test
./sil_test
```

## Checklist when checking the .ioc

- Clock is the board default (not HSE) with SYSCLK at 170 MHz. The timer PSC and ARR values assume this.
- User labels are PA8 = `FAN_ON`, PA5 = `LD2`, PC13 = `B1`. `app.c` uses these names.
- Interrupts on for TIM2, TIM6, LPUART1 and the ADC1 DMA channel.
- The virtual COM port is LPUART1 (PA2/PA3), not USART2.
- The handle names `htim2/3/4/6`, `hadc1` and `hlpuart1` must stay the same.
- "Use float with printf" is on in CubeIDE.
