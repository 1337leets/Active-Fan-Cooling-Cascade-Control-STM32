# Active Fan Cooling with Cascade Control on STM32

This is our team project for the MKT4403 mechatronics course. An aluminium plate is heated by a 22 Ω power resistor, and a 4-wire PC fan has to hold the plate at a setpoint above ambient while the heater power changes. The heater is the disturbance. It is set by hand with a potentiometer, so the controller never knows in advance what is coming.

The controller runs on a NUCLEO-G431RB. It is a cascade loop with feedforward from the heater power, plus a split range stage for the region where the fan cannot spin slowly enough. The same algorithm is also written as an OpenPLC ladder program, and the C control code is tested on a PC against a thermal model before it goes to the board.

![Live run in mode M3](docs/images/demo_M3_S30.png)

*Live run on the real rig in mode M3. The setpoint drops from 38 °C to 30 °C while the heater is moved between 0, 50 and 100 % with the pot. Over the last 300 s the plate stays within 0.8 °C of the setpoint (mean error -0.09 °C, standard deviation 0.18 °C). The grey bands are periods where the fan supply is switched off by the split range stage.*

## How it works

![Control structure](docs/images/control_block_diagram.png)

The outer loop runs at 10 Hz. It compares the plate temperature with the setpoint and asks for a fan speed. The inner loop reads the real fan speed from the tach wire and adjusts the PWM duty until the fan reaches it. A static inverse of the fan curve gives the inner PI a good starting point, so it only has to correct the error.

The feedforward term uses a simple steady state model of the plate. The heat it loses is P = G(n)·(T - T_amb), with G(n) = g_nat + k_fan·n^0.8, where n is the fan speed as a fraction of the maximum. When the heater power changes, the controller solves this for the fan speed that would hold the setpoint and adds it to the output of the outer PI. The fan starts to react as soon as the pot moves, before the plate has warmed up.

The setpoint is ambient + offset by default (16 °C above the ambient NTC), or a fixed value set over the serial port.

There are four modes, selected with the blue button or over serial.

| Mode | Name | What it does |
|---|---|---|
| M0 | Manual | Fan duty and heater are set by hand |
| M1 | On/off | Thermostat with 0.5 °C hysteresis, fan fully on or fully off |
| M2 | Cascade PI | Outer temperature PI and inner speed PI |
| M3 | PI + feedforward | M2 plus the heater power feedforward |

### Split range

![Split range characteristic](docs/images/split_range_characteristic.png)

This fan does not stop at 0 % PWM. It still turns at 666 rpm, which is about 15 % of its 4328 rpm maximum. At low heater power even that is too much cooling, and the plate settles below the setpoint no matter what the PI does. So below n_min the controller switches the fan supply itself, through a high-side P-MOSFET. It uses time-proportional control with a 10 s period and at least 2.5 s of on-time, so the fan has time to spin up. The inner PI is frozen while the fan is off, because the tach reads nothing then. There is hysteresis between the two regions (0.75 to 1.25 times n_min), so the stage does not chatter at the boundary.

![SIL test of the split range](docs/images/sil_split_range.png)

*SIL run of the firmware control code. The heater drops from 100 % to 60 % at t = 0. Without split range the plate ends up 3.4 °C below the setpoint. With split range the fan supply is pulsed and the plate stays within 0.35 °C.*

### Safety

The software trips an alarm above 55 °C, on an NTC reading that makes no sense (open or shorted sensor), or when the fan is powered but the tach reads under 100 rpm for 3 s. Over-temperature and sensor faults turn the heater off and run the fan at full speed. A fan stall turns the heater off. The over-temperature alarm only clears below 53 °C. A KSD301 60 °C thermostat in series with the heater is the hardware backup, and the bias resistors keep the rig safe while the board is in reset. R2 pulls the heater MOSFET gate low, R6 keeps Q2 off so the fan PWM wire stays high (full speed), and R10 pulls the base of Q4 up to 3.3 V so the fan supply stays on. LD2 blinks once a second in normal operation and fast during an alarm.

[SAFETY_CHECKLIST.md](SAFETY_CHECKLIST.md) is the list we went through before connecting anything to the NUCLEO. The STM32G4 pins have no clamp diode to VDD, so a single 12 V wire in the wrong place kills a pin.

## Hardware

![Circuit schematic](docs/images/circuit_schematic.png)

| Part | Use |
|---|---|
| NUCLEO-G431RB | Controller, 170 MHz, powered from USB |
| Delta AUB0812VH | 80 mm 4-wire fan, PWM in and tach out |
| 22 Ω 25 W resistor | Heater, about 5 W at 12.23 V with the clip and contact losses |
| IRLZ44N | Low-side heater switch, 1 kHz PWM |
| 2N2222 (Q2) | Drives the fan PWM wire at 25 kHz (inverted) |
| IRF9Z24N + 2N2222 (Q3, Q4) | High-side switch for the fan supply (split range) |
| 2x 10D-5 NTC | Plate and ambient temperature, 100 Ω top resistors |
| KSD301 60 °C | Normally closed thermostat on the plate |
| 10k pot | Heater power (the disturbance) |
| 12 V 1.5 A adapter | Supply, with a 1.1 A PTC fuse |

The NTCs are power NTCs (10 Ω at 25 °C), because that is what we had. With a 10k top resistor their output would be a few mV, so the dividers use 100 Ω and draw about 30 mA each. Their R25 values are calibrated at room temperature with `tools/fit_model.py ntc`. The Vbus divider in the original design is not fitted, for the safety reason above. The adapter voltage was measured once and is a constant in the firmware.

![Mechanical design](docs/images/mechanical_design.png)

## Repository layout

| Folder | Contents |
|---|---|
| `firmware/` | STM32CubeIDE project. `control.c` is the control core with no HAL calls, `app.c` is the hardware layer. See [firmware/README.md](firmware/README.md) |
| `firmware/sil/` | Software-in-the-loop test that links the unchanged `control.c` to a thermal model |
| `openplc/` | Ladder version for the OpenPLC Editor (`plc.xml`) and a Structured Text version (`fan_control.st`) |
| `openplc/verification/` | Generator and headless tests for the ladder program |
| `tools/` | Serial logger, live plot with command buttons, model fitting, figure script |
| `measurements/` | Raw logs from the rig |
| `docs/` | Figures and OpenPLC screenshots |

## Building and running

Open `firmware/` in STM32CubeIDE and let CubeMX generate the `Drivers/` folder from `Fan_G431.ioc` (it is not in the repo). The project builds with no warnings. "Use float with printf" has to be on for the CSV log. The pin and peripheral settings are listed in [firmware/README.md](firmware/README.md).

The board talks over the ST-Link virtual COM port at 115200 baud. It prints one CSV line per second and takes short commands such as `M3`, `S30` or `H50`.

```
pip install -r tools/requirements.txt
python tools/live_plot.py --port COM11
python tools/live_plot.py --replay measurements/live_20261221_201002.csv --speed 20
python tools/serial_logger.py --port COM11 --out step.csv --script tools/scripts/step_test.txt
```

The live plot shows plate, ambient and setpoint, fan speed and heater power, with buttons for the modes and common commands. When the window closes it turns the heater off and sets the fan to 100 %.

To run the SIL test, any C99 compiler works (we used the MinGW gcc that comes with the OpenPLC Editor).

```
cd firmware/sil
gcc -std=gnu99 -O2 -I../Core/Inc sil_test.c ../Core/Src/control.c -lm -o sil_test
./sil_test
python ../../tools/plot_results.py sil .
```

## Identification and tuning

`tools/fit_model.py` turns logs into parameters. The fan characterization in `measurements/fan.csv` gives rpm_max = 4328 and n_min = 0.15, which are the values in the firmware. `ntc_rest.csv` is the NTC calibration log.

The step test was supposed to give a first order plus dead time model for the outer loop and two steady states for the feedforward model. We tried it twice, and neither run is clean. In `step_flat_contact_lost.csv` the heater lost thermal contact with the plate during the test, and `step_glued_partial.csv` (heater glued on) ended after about 590 s with a fan stall alarm, when the tach signal dropped out. So the outer PI gains (Kc = 1.6 1/°C, Ti = 44 s) come from SIMC rules on estimated values (K ≈ 13 °C, τ ≈ 230 s, θ ≈ 5.5 s), and g_nat and k_fan are still estimates. The live run above shows that this is good enough to hold the setpoint, but a proper step test would be the next thing to do.

The other logs are smaller checks. `pot_wiggle.csv` tests the pot reading, `usb_check.csv` the serial link, `split_heatup.csv` a heat-up with the fan supply off, and `live_20261221_*.csv` are the demo runs.

## OpenPLC version

The same controller is also built as a ladder program in the classic OpenPLC Editor, using only the editor's library blocks (PID, HYSTERESIS, TON and the arithmetic, compare and select functions). A small thermal model in ST runs inside the PLC when `SIM = TRUE`, so the program can be shown without hardware. With `SIM = FALSE` it reads and writes located variables, for example with the STM32 as a Modbus slave.

![Outer PID with anti-windup](docs/openplc/ladder_R14a-R19_outer_pid.png)

Writing about 50 rungs by hand in the editor was slow and easy to get wrong, so `openplc/verification/ldgen2.py` generates the `plc.xml` from a rung list in `design_lib.py`. `check_build.py` compiles it with the editor's own toolchain (LD to ST, then matiec to C), and `harness.c` runs the generated C code faster than real time with scripted scenarios. The results are in `t1.csv` to `t7.csv` and `analyze.py` summarizes them.

| Test | Result |
|---|---|
| T3, M2 heater step | Peak error 0.22 °C, back within 0.05 °C after 91 s |
| T4, M1 on/off | Plate swings -0.54 / +0.50 °C around the setpoint, 88 s period |
| T5, heater 100 → 60 %, split range on | Plate within -0.25 / +0.07 °C |
| T6, same step, split range off | Plate settles 4.4 °C below the setpoint |

The `plc.xml` in `openplc/` is the final project. It has two rungs that were added after these runs (R14a, the bumpless mode change, and R49, a first scan flag), so it is not byte for byte what the generator in this folder gives.

More screenshots of the ladder and of the editor's debugger are in [docs/openplc](docs/openplc).

## Team

I did the design and the electronics, all of the code (firmware, OpenPLC version, SIL test and Python tools) and most of the presentation. Buğra Sarıkaya, Esin Selvi and Eylül Gürel bought the parts, helped me assemble the rig and helped with the presentation.

## License

MIT, see [LICENSE](LICENSE).
