# STM32 safety checklist before connecting the NUCLEO

No wire from the external circuit goes to any NUCLEO pin until this list is done. Go through it step by step, write down every measurement, and stop at the first one that does not match what is expected.

## Why it matters

The FT (5 V tolerant) and TT (3.6 V tolerant) pins of the STM32G4 have no clamp diode to VDD. The ST datasheet gives 0 mA of allowed positive injection current for these pins. So the usual idea of "add a series resistor and let the diode take the rest" does not work here. A pin must never see more than 3.3 V, and the checks below are there to make sure of that.

## Protection already in the schematic

| Pin | Connection | Why it is safe |
|---|---|---|
| PB6 heater PWM | R1 to the IRLZ44N gate, R2 10k pull-down | The pin only sees the gate. R2 keeps the heater off during reset |
| PB4 fan PWM | R5 1k to the base of Q2, R6 10k pull-down | The fan PWM wire is driven through a transistor, the pin never sees the fan |
| PA8 FAN_ON | R9 1k to the base of Q4 | The 12 V on the collector of Q4 is limited by R8 (10k), and the base-emitter diode holds the pin near 0.7 V |
| PB10 tach | R7 10k pull-up to 3.3 V | The fan FG output is open collector, so the pin never goes above the pull-up voltage |
| PA1, PB0 NTC | 100 Ω top resistor + NTC, fed from 3.3 V | The divider cannot exceed 3.3 V |
| PC1 pot | Between 3.3 V and GND | Cannot exceed 3.3 V |
| PC0 Vbus | Not fitted (firmware `USE_VBUS_ADC 0`) | If the 10k of the 47k/10k divider lost contact on the breadboard, 12 V would reach the pin. Leaving it out removes the risk completely |

An optional improvement is to make R1 470 Ω to 1 kΩ instead of 100 Ω. The peak current PB6 draws while charging the gate drops from about 33 mA to a few mA, and if the MOSFET ever fails with a gate-drain short the current into the pin is limited. At 1 kHz PWM the switching edges get a few µs longer, which does not matter at this power.

## A. Check the fan wires

The usual colours on Delta fans are red (+12 V), black (GND), blue (FG/tach) and yellow (PWM). Check the label on the fan. Delta's own note says the FG wire must not touch the + or - wire.

- [ ] With the fan on 12 V and spinning, and the NUCLEO not connected, measure between the blue wire and GND. Expect about 0 V or an unstable floating reading (open collector). If you see 5 V or 12 V, stop. The fan then has an internal pull-up and the wire cannot go straight to PB10, it needs a divider.

## B. Aluminium tape and plate insulation (the tape conducts)

With the multimeter in continuity mode:

- [ ] Plate to both terminals of the thermostat gives no beep
- [ ] Plate to both legs of the NTC gives no beep (the legs must be sleeved or taped)
- [ ] Plate to both ends of the heater resistor gives no beep

## C. Breadboard layout

- [ ] 12 V and 3.3 V are on separate rails, if possible on opposite edges of the breadboard
- [ ] Colours are red for 12 V, orange or yellow for 3.3 V, black for GND
- [ ] The NUCLEO is powered from USB only. Nothing is connected to VIN, E5V or 5V
- [ ] The NUCLEO 3.3 V only goes to the pull-ups, the NTC dividers and the pot
- [ ] The Vbus divider (47k/10k) is not fitted

## D. Measure with 12 V on and the NUCLEO disconnected

Measure every wire that will go to the NUCLEO (the PB6, PB4, PA8, PB10, PA1, PB0 and PC1 lines) against GND.

- [ ] None of them is above 3.3 V (with the NUCLEO disconnected most of them read 0 V, which is normal)
- [ ] In particular there is no 12 V on the tach line (PB10) or on the two NTC lines

## E. Connection order

- Connect in this order: GND, signal wires, USB, 12 V
- Disconnect in this order: 12 V, USB, signal wires, GND
- [ ] The NUCLEO GND to power GND link is in a WAGO connector, not a crocodile clip (a loose GND is the classic way to kill pins)

## F. Safe start-up test

With the NUCLEO connected and 12 V on, hold the black RESET button on the board.

- [ ] The fan runs at full speed (R10 keeps the fan supply on, Q2 is off so the fan PWM wire is high)
- [ ] No current flows through the heater (R2 keeps the MOSFET off)

This shows that the system stays at "heater off, fan on" even if the board hangs or the code crashes.

## G. First heater run

- [ ] Start with `H20`, watch the temperature log, then raise it step by step
- [ ] The software alarm trips at 55 °C (LD2 blinks fast) and the thermostat cuts at 60 °C
- [ ] Do not leave the rig while the heater is on
