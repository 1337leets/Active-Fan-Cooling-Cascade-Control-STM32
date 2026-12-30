"""
design_lib.py - Active fan cooling, Ladder version built from the editor's own library blocks
(PID, HYSTERESIS, TON, arithmetic/compare/select). Only THERMAL_PLANT is ST.
The rung order R1..R48 is also the execution order.
"""
from ldgen2 import B, Rung, POU

R, BO, I, T = 'REAL', 'BOOL', 'INT', 'TIME'


def c(*names):
    return [(n.lstrip('!'), n.startswith('!')) for n in names]


PLANT_ST = """(* Lumped thermal model: C dT/dt = P - (G_NAT + K_FAN*n^0.8)(T - T_AMB); first-order fan.
   G_NAT/K_FAN deliberately differ from the controller's model (0.16/0.30). *)
IF FAN_POWER THEN
  N := N + TS / 1.5 * (N_MIN + (1.0 - N_MIN) * FAN_DUTY - N);
ELSE
  N := N + TS / 3.0 * (0.0 - N);
END_IF;
IF N > 0.001 THEN
  G := G_NAT + K_FAN * EXPT(N, 0.8);
ELSE
  G := G_NAT;
END_IF;
T_PLATE := T_PLATE + TS / C_TH * (P - G * (T_PLATE - T_AMB));
IF FAN_POWER THEN RPM := N * RPM_MAX; ELSE RPM := 0.0; END_IF;"""

THERMAL_PLANT = POU('THERMAL_PLANT', 'functionBlock',
    inputs=[('P', R), ('FAN_DUTY', R), ('FAN_POWER', BO), ('T_AMB', R, '20.0'), ('TS', R, '0.1')],
    outputs=[('T_PLATE', R, '36.4'), ('RPM', R)],
    locals_=[('N', R, '0.7'), ('G', R), ('C_TH', R, '78.0'), ('G_NAT', R, '0.18'),
             ('K_FAN', R, '0.26'), ('N_MIN', R, '0.2'), ('RPM_MAX', R, '4400.0')],
    st=PLANT_ST)


def reals(*names):
    return [(n, R) for n in names]


def bools(*names):
    return [(n, BO) for n in names]


VARS = [
    ('MODE', I, '3', None, '0 manual, 1 on/off, 2 cascade PI, 3 PI + feedforward'),
    ('SPLIT_EN', BO, 'TRUE', None, 'split range on'),
    ('SP_OFFSET', R, '16.4', None, 'setpoint = ambient + offset'),
    ('HEATER_PCT', R, '70.0', None, 'heater duty %'),
    ('MANUAL_FAN', R, '100.0', None, 'manual fan % (<0 = fan off)'),
    ('T_SAFE', R, '55.0', None, 'safety limit'),
    ('VBUS', R, '12.0'), ('R_HEAT', R, '22.0'),
    ('N_MIN', R, '0.2', None, 'fan min speed (fraction)'), ('RPM_MAX', R, '4400.0'),
    ('G_NAT', R, '0.16', None, 'feedforward model'), ('K_FAN', R, '0.3', None, 'feedforward model'),
    ('KP_T', R, '1.6', None, 'outer PID (SIMC)'), ('TR_T', R, '44.0', None, 'outer PID (SIMC)'),
    ('KP_N', R, '-0.5', None, 'inner PID: negative KP, error is PV-SP'), ('TR_N', R, '0.625'),
    ('PERIOD', R, '10.0', None, 'time-proportional period (s)'), ('MIN_ON', R, '2.5', None, 'min on-time (s)'),
    ('T_BLK', R), ('T_AMB', R, '20.0'), ('SP', R), ('P_RAW', R), ('P_HEAT', R), ('RPM', R), ('T_ALM_C', R),
] + reals('DT_SP', 'G_NEED', 'G_FAN', 'X_FF', 'X_POS', 'N_FF_RAW', 'N_FF',
          'PID_T', 'N_LO', 'N_REF_RAW', 'N_REF', 'X0_T', 'D_TRK',
          'DN', 'DNF') + [('N_FILT', R, '1.0')] + reals('F_RAW', 'F', 'F_SAFE', 'ON_RAW', 'PER_RAW', 'PER', 'ON_T') + [
    ('PER_L', R, '10.0'), ('ON_L', R), ('T_IN', R), ('PT_L', T, 'T#10s'),
] + reals('N_CMD_C', 'N_CMD', 'N_MEAS', 'DN_CMD', 'DUTY_RAW', 'DUTY_FF', 'PID_N', 'PI_RAW', 'PI_DUTY',
          'MAN_DUTY', 'FAN_DUTY', 'P_APPLIED', 'T_PLANT', 'D_TRK_N', 'X0_N') + [
    ('MODE_PREV', I, '-1'),
] + bools('M_MAN', 'M_ONOFF', 'M_CASC', 'M_FF', 'MODE_CHG', 'ALARM', 'HEATER_ON', 'ONOFF_Q', 'SAT', 'OUT_AUTO',
          'CONT', 'BURST', 'BURST_PREV', 'NEW_PER', 'SHORT', 'F_POS', 'CYC_DONE', 'IN_ON', 'SR_POWER',
          'IN_AUTO', 'MAN_ON', 'FAN_ON', 'SAT_N') + [
    ('OUTER', 'PID'), ('INNER', 'PID'), ('ONOFF', 'HYSTERESIS'), ('REGION', 'HYSTERESIS'), ('ALM', 'HYSTERESIS'),
    ('CYC', 'TON'), ('PLANT', 'THERMAL_PLANT'),
]

RUNGS = [
    # ---- Measurements
    Rung('R1 Heater power: P = VBUS^2 * HEATER_PCT/100 / R_HEAT',
         blocks=[B('MUL', ['VBUS', 'VBUS', 'HEATER_PCT', '0.01'], out='P_RAW'),
                 B('DIV', ['P_RAW', 'R_HEAT'], out='P_HEAT')]),
    Rung('R2 Simulated sensors (from the plant model, previous scan)',
         blocks=[B('MOVE', ['PLANT.T_PLATE'], out='T_BLK'), B('MOVE', ['PLANT.RPM'], out='RPM')]),
    Rung('R3 Setpoint: SP = T_AMB + SP_OFFSET',
         blocks=[B('ADD', ['T_AMB', 'SP_OFFSET'], out='SP')]),
    # ---- Mode and safety
    Rung('R4 Mode changed?', blocks=[B('NE', ['MODE', 'MODE_PREV'])], coil=('MODE_CHG', None)),
    Rung('R5 Store mode', blocks=[B('MOVE', ['MODE'], out='MODE_PREV')]),
    Rung('R6a Mode 0: manual', blocks=[B('EQ', ['MODE', '0'])], coil=('M_MAN', None)),
    Rung('R6b Mode 1: on/off thermostat', blocks=[B('EQ', ['MODE', '1'])], coil=('M_ONOFF', None)),
    Rung('R6c Mode 2-3: cascade PI', blocks=[B('GE', ['MODE', '2'])], coil=('M_CASC', None)),
    Rung('R6d Mode 3: feedforward on', blocks=[B('EQ', ['MODE', '3'])], coil=('M_FF', None)),
    Rung('R7 Safety (latched with hysteresis): ALARM on at T_SAFE, off below T_SAFE - 2',
         blocks=[B('SUB', ['T_SAFE', '1.0'], out='T_ALM_C'),
                 B('HYSTERESIS', ['T_BLK', 'T_ALM_C', '1.0'], inst='ALM', outs=[('Q', 'ALARM')])]),
    Rung('R8 Heater enabled unless ALARM', cond=[c('!ALARM')], coil=('HEATER_ON', None)),
    # ---- On/off thermostat
    Rung('R9 On/off thermostat (mode 1): HYSTERESIS around SP, band +/-0.5 C',
         blocks=[B('HYSTERESIS', ['T_BLK', 'SP', '0.5'], inst='ONOFF', outs=[('Q', 'ONOFF_Q')])]),
    # ---- Feedforward
    Rung('R10 Feedforward 1/3: required conductance G_NEED = P_HEAT / MAX(SP - T_AMB, 0.5)',
         cond=[c('M_FF')],
         blocks=[B('SUB', ['SP', 'T_AMB'], out='DT_SP'), B('MAX', ['DT_SP', '0.5'], out='DT_SP'),
                 B('DIV', ['P_HEAT', 'DT_SP'], out='G_NEED')]),
    Rung('R11 Feedforward 2/3: fan share X = MAX((G_NEED - G_NAT) / K_FAN, 0)',
         cond=[c('M_FF')],
         blocks=[B('SUB', ['G_NEED', 'G_NAT'], out='G_FAN'), B('DIV', ['G_FAN', 'K_FAN'], out='X_FF'),
                 B('MAX', ['X_FF', '0.0'], out='X_POS')]),
    Rung('R12 Feedforward 3/3: invert n^0.8 -> N_FF = LIMIT(0, X^1.25, 1)',
         cond=[c('M_FF')],
         blocks=[B('EXPT', ['X_POS', '1.25'], out='N_FF_RAW'), B('LIMIT', ['0.0', 'N_FF_RAW', '1.0'], out='N_FF')]),
    Rung('R13 Feedforward off outside mode 3', cond=[c('!M_FF')], blocks=[B('MOVE', ['0.0'], out='N_FF')]),
    # ---- Outer loop
    Rung('R14 Outer PID in AUTO unless saturated (last scan) or mode just changed -> tracking',
         cond=[c('M_CASC', '!SAT', '!MODE_CHG')], coil=('OUT_AUTO', None)),
    Rung('R15 Outer loop: temperature PID (error = T - SP, hot -> more fan)',
         cond=[c('M_CASC')],
         blocks=[B('PID', ['OUT_AUTO', 'T_BLK', 'SP', 'X0_T', 'KP_T', 'TR_T', '0.0', 'T#100ms'],
                   inst='OUTER', outs=[('XOUT', 'PID_T')])]),
    Rung('R16 Lower limit: N_MIN without split range, 0 with split range',
         blocks=[B('SEL', ['SPLIT_EN', 'N_MIN', '0.0'], out='N_LO')]),
    Rung('R17 Speed reference N_REF = LIMIT(N_LO, PID_T + N_FF, 1)',
         blocks=[B('ADD', ['PID_T', 'N_FF'], out='N_REF_RAW'), B('LIMIT', ['N_LO', 'N_REF_RAW', '1.0'], out='N_REF')]),
    Rung('R18 Saturated?', blocks=[B('NE', ['N_REF', 'N_REF_RAW'])], coil=('SAT', None)),
    Rung('R19 Anti-windup tracking value: X0_T = (N_REF - N_FF) / KP_T, so KP*X0 holds the limit',
         blocks=[B('SUB', ['N_REF', 'N_FF'], out='D_TRK'), B('DIV', ['D_TRK', 'KP_T'], out='X0_T')]),
    # ---- Split range
    Rung('R20 Decision filter (tau = 5 s): N_FILT += 0.02 * (N_REF - N_FILT)',
         blocks=[B('SUB', ['N_REF', 'N_FILT'], out='DN'), B('MUL', ['DN', '0.02'], out='DNF'),
                 B('ADD', ['N_FILT', 'DNF'], out='N_FILT')]),
    Rung('R21 Region: continuous above 1.25*N_MIN, burst below 0.75*N_MIN (HYSTERESIS)',
         blocks=[B('HYSTERESIS', ['N_FILT', 'N_MIN', '0.05'], inst='REGION', outs=[('Q', 'CONT')])]),
    Rung('R22 Burst region active', cond=[c('SPLIT_EN', '!CONT')], coil=('BURST', None)),
    Rung('R23 Duty fraction F = LIMIT(0, N_FILT / N_MIN, 1)',
         blocks=[B('DIV', ['N_FILT', 'N_MIN'], out='F_RAW'), B('LIMIT', ['0.0', 'F_RAW', '1.0'], out='F')]),
    Rung('R24 F > 0.01?', blocks=[B('GT', ['F', '0.01'])], coil=('F_POS', None)),
    Rung('R25 On-time F*PERIOD shorter than MIN_ON?',
         blocks=[B('MUL', ['F', 'PERIOD'], out='ON_RAW'), B('LT', ['ON_RAW', 'MIN_ON'])], coil=('SHORT', None)),
    Rung('R26a Stretched period for short on-times: PER_RAW = MIN(MIN_ON / MAX(F, 0.02), 120 s)',
         blocks=[B('MAX', ['F', '0.02'], out='F_SAFE'), B('DIV', ['MIN_ON', 'F_SAFE'], out='PER_RAW'),
                 B('MIN', ['PER_RAW', '120.0'], out='PER_RAW')]),
    Rung('R26b If SHORT: PER = PER_RAW, ON_T = MIN_ON; else PER = PERIOD, ON_T = ON_RAW',
         blocks=[B('SEL', ['SHORT', 'PERIOD', 'PER_RAW'], out='PER'),
                 B('SEL', ['SHORT', 'ON_RAW', 'MIN_ON'], out='ON_T')]),
    Rung('R27 New period: cycle done or burst just started',
         cond=[c('CYC_DONE'), c('BURST', '!BURST_PREV')], coil=('NEW_PER', None)),
    Rung('R28 Latch period and on-time at period start',
         cond=[c('NEW_PER')],
         blocks=[B('MOVE', ['PER'], out='PER_L'), B('MOVE', ['ON_T'], out='ON_L'),
                 B('REAL_TO_TIME', ['PER_L'], out='PT_L')]),
    Rung('R29 Period timer: TON restarts itself one scan after Q',
         cond=[c('BURST', '!CYC_DONE')],
         blocks=[B('TON', [None, 'PT_L'], inst='CYC', noen=True)], coil=('CYC_DONE', None), coil_pin='Q'),
    Rung('R30 In the on-part of the period? T_IN < ON_L',
         blocks=[B('TIME_TO_REAL', ['CYC.ET'], out='T_IN'), B('LT', ['T_IN', 'ON_L'])], coil=('IN_ON', None)),
    Rung('R31 Fan supply: always on in continuous region, pulsed in burst region',
         cond=[c('!BURST'), c('BURST', 'F_POS', 'IN_ON')], coil=('SR_POWER', None)),
    Rung('R32 Store burst state (BURST_PREV is not read after this rung)',
         cond=[c('BURST')], coil=('BURST_PREV', None)),
    # ---- Inner loop
    Rung('R33 Speed command: MAX(N_REF, N_MIN), N_MIN in burst region',
         blocks=[B('MAX', ['N_REF', 'N_MIN'], out='N_CMD_C'), B('SEL', ['BURST', 'N_CMD_C', 'N_MIN'], out='N_CMD')]),
    Rung('R34 Measured speed N_MEAS = RPM / RPM_MAX', blocks=[B('DIV', ['RPM', 'RPM_MAX'], out='N_MEAS')]),
    Rung('R35 Inverse fan curve: DUTY_FF = LIMIT(0, (N_CMD - N_MIN)/0.8, 1)',
         blocks=[B('SUB', ['N_CMD', 'N_MIN'], out='DN_CMD'), B('DIV', ['DN_CMD', '0.8'], out='DUTY_RAW'),
                 B('LIMIT', ['0.0', 'DUTY_RAW', '1.0'], out='DUTY_FF')]),
    Rung('R36 Inner PID in AUTO; otherwise it tracks the applied duty (burst, ALARM, saturation, mode change)',
         cond=[c('M_CASC', '!BURST', '!ALARM', '!SAT_N', '!MODE_CHG')], coil=('IN_AUTO', None)),
    Rung('R37 Inner loop: fan speed PID (KP_N < 0 because error = PV - SP)',
         cond=[c('M_CASC')],
         blocks=[B('PID', ['IN_AUTO', 'N_MEAS', 'N_CMD', 'X0_N', 'KP_N', 'TR_N', '0.0', 'T#100ms'],
                   inst='INNER', outs=[('XOUT', 'PID_N')])]),
    Rung('R38 PWM duty PI_DUTY = LIMIT(0, PID_N + DUTY_FF, 1)',
         blocks=[B('ADD', ['PID_N', 'DUTY_FF'], out='PI_RAW'), B('LIMIT', ['0.0', 'PI_RAW', '1.0'], out='PI_DUTY')]),
    Rung('R38b Inner loop saturated?', blocks=[B('NE', ['PI_DUTY', 'PI_RAW'])], coil=('SAT_N', None)),
    # ---- Output selection
    Rung('R39 Manual: FAN_DUTY = MANUAL_FAN / 100',
         cond=[c('M_MAN')],
         blocks=[B('DIV', ['MANUAL_FAN', '100.0'], out='MAN_DUTY'), B('LIMIT', ['0.0', 'MAN_DUTY', '1.0'], out='FAN_DUTY')]),
    Rung('R40 Manual: fan on unless MANUAL_FAN < 0', blocks=[B('GE', ['MANUAL_FAN', '0.0'])], coil=('MAN_ON', None)),
    Rung('R41 On/off: FAN_DUTY = 1 or 0', cond=[c('M_ONOFF')],
         blocks=[B('SEL', ['ONOFF_Q', '0.0', '1.0'], out='FAN_DUTY')]),
    Rung('R42 Cascade, continuous region: FAN_DUTY = inner PID', cond=[c('M_CASC', '!BURST')],
         blocks=[B('MOVE', ['PI_DUTY'], out='FAN_DUTY')]),
    Rung('R43 Cascade, burst region: fan on = minimum speed (PWM 0)', cond=[c('M_CASC', 'BURST')],
         blocks=[B('MOVE', ['0.0'], out='FAN_DUTY')]),
    Rung('R44 ALARM: fan full speed', cond=[c('ALARM')], blocks=[B('MOVE', ['1.0'], out='FAN_DUTY')]),
    Rung('R45 FAN_ON: fan 12 V supply',
         cond=[c('ALARM'), c('M_MAN', 'MAN_ON'), c('M_ONOFF', 'ONOFF_Q'), c('M_ONOFF', '!SPLIT_EN'),
               c('M_CASC', 'SR_POWER')], coil=('FAN_ON', None)),
    # ---- Simulation
    Rung('R46 Inner-loop tracking value: X0_N = (FAN_DUTY - DUTY_FF) / KP_N, used next scan when IN_AUTO = FALSE',
         blocks=[B('SUB', ['FAN_DUTY', 'DUTY_FF'], out='D_TRK_N'), B('DIV', ['D_TRK_N', 'KP_N'], out='X0_N')]),
    Rung('R47 Applied heater power (0 on ALARM)',
         blocks=[B('SEL', ['HEATER_ON', '0.0', 'P_HEAT'], out='P_APPLIED')]),
    Rung('R48 Simulation: plate model (ST function block)',
         blocks=[B('THERMAL_PLANT', ['P_APPLIED', 'FAN_DUTY', 'FAN_ON', 'T_AMB', '0.1'], inst='PLANT',
                   outs=[('T_PLATE', 'T_PLANT')])]),
]

FanCooling = POU('FanCooling', 'program', locals_=VARS, rungs=RUNGS)
POUS = [THERMAL_PLANT, FanCooling]
PROGRAM = 'FanCooling'
