(* =====================================================================
   Active Fan Cooling - Cascade PI + Feedforward + Split-Range
   IEC 61131-3 Structured Text (OpenPLC)

   Same algorithm as the STM32 firmware (control.c).
   SIM = TRUE  : a thermal model of the plate runs inside the PLC, so the
                 controller can be demonstrated without hardware.
   SIM = FALSE : sensors/actuators come from located variables
                 (e.g. STM32 as a Modbus slave -> %IW100.., %QW100..).
   Task cycle: 100 ms.
   ===================================================================== *)

FUNCTION_BLOCK PI_AW
  VAR_INPUT
    ERR      : REAL;          (* error *)
    FF     : REAL;          (* feedforward term *)
    KP     : REAL;
    KI     : REAL;          (* 1/s *)
    LO     : REAL;
    HI     : REAL;
    TS     : REAL;          (* s *)
    FREEZE : BOOL;
    RESET  : BOOL;
    I_INIT : REAL;
  END_VAR
  VAR_OUTPUT
    U : REAL;
  END_VAR
  VAR
    I      : REAL;
    U_RAW  : REAL;
    WINDUP : BOOL;
  END_VAR

  IF RESET THEN
    I := I_INIT;
  END_IF;
  U_RAW := FF + KP * ERR + I;
  U := LIMIT(LO, U_RAW, HI);
  (* conditional integration: no integration while saturated in the same direction *)
  WINDUP := (U_RAW > HI AND ERR > 0.0) OR (U_RAW < LO AND ERR < 0.0);
  IF NOT FREEZE AND NOT WINDUP THEN
    I := I + KI * ERR * TS;
  END_IF;
END_FUNCTION_BLOCK


FUNCTION_BLOCK SPLIT_RANGE
  (* Above n_min: fan powered continuously, speed via PWM wire.
     Below n_min: time-proportional on/off of the fan 12 V supply.  *)
  VAR_INPUT
    N_REF     : REAL;       (* requested speed 0..1 from outer loop *)
    N_MIN     : REAL;       (* fan speed at 0 % PWM, normalised *)
    ENABLE    : BOOL;
    TS        : REAL;
    PERIOD    : REAL := 10.0;
    MIN_ON    : REAL := 2.5;
  END_VAR
  VAR_OUTPUT
    FAN_POWER : BOOL;       (* 12 V to the fan *)
    BURST     : BOOL;       (* TRUE = on/off region *)
    N_CMD     : REAL;       (* speed command for the inner loop *)
  END_VAR
  VAR
    N_FILT : REAL := 1.0;
    T_PER      : REAL;
    PER    : REAL := 10.0;
    F      : REAL;
    ACC    : REAL;
    CNT    : INT;
  END_VAR

  N_FILT := N_FILT + TS / 5.0 * (N_REF - N_FILT);      (* 5 s filter for the decision *)

  IF NOT ENABLE THEN
    BURST := FALSE;
  ELSIF NOT BURST AND N_FILT < 0.75 * N_MIN THEN
    BURST := TRUE; T_PER := 0.0; ACC := 0.0; CNT := 0; PER := PERIOD;
    F := LIMIT(0.0, N_FILT / N_MIN, 1.0);
  ELSIF BURST AND N_FILT > 1.25 * N_MIN THEN
    BURST := FALSE;
  END_IF;

  IF BURST THEN
    ACC := ACC + LIMIT(0.0, N_REF / N_MIN, 1.0);
    CNT := CNT + 1;
    T_PER := T_PER + TS;
    IF T_PER >= PER THEN                                    (* latch ratio once per period *)
      F := ACC / INT_TO_REAL(CNT);
      ACC := 0.0; CNT := 0; T_PER := 0.0; PER := PERIOD;
      IF F > 0.01 AND F * PERIOD < MIN_ON THEN          (* fan needs time to spin up *)
        PER := MIN(MIN_ON / F, 120.0);
      END_IF;
    END_IF;
    FAN_POWER := (F > 0.01) AND (T_PER < F * PER);
    N_CMD := N_MIN;
  ELSE
    FAN_POWER := TRUE;
    N_CMD := MAX(N_REF, N_MIN);
  END_IF;
END_FUNCTION_BLOCK


FUNCTION_BLOCK THERMAL_PLANT
  (* C dT/dt = P - (G_NAT + K_FAN * n^0.8) (TEMP - T_AMB), first-order fan *)
  VAR_INPUT
    P         : REAL;       (* W *)
    FAN_DUTY  : REAL;       (* 0..1 *)
    FAN_POWER : BOOL;
    T_AMB     : REAL;
    TS        : REAL;
  END_VAR
  VAR_OUTPUT
    TEMP   : REAL := 36.4;
    RPM : REAL;
  END_VAR
  VAR
    N      : REAL := 0.7;
    N_TGT   : REAL;
    G      : REAL;
  END_VAR
  VAR CONSTANT
    C_TH    : REAL := 78.0;
    G_NAT   : REAL := 0.16;
    K_FAN   : REAL := 0.30;
    N_MIN   : REAL := 0.20;
    RPM_MAX : REAL := 4400.0;
  END_VAR

  IF FAN_POWER THEN
    N_TGT:= N_MIN + (1.0 - N_MIN) * FAN_DUTY;
    N := N + TS / 1.5 * (N_TGT- N);
  ELSE
    N := N + TS / 3.0 * (0.0 - N);
  END_IF;
  IF N > 0.001 THEN
    G := G_NAT + K_FAN * EXP(0.8 * LN(N));
  ELSE
    G := G_NAT;
  END_IF;
  TEMP := TEMP + TS / C_TH * (P - G * (TEMP - T_AMB));
  IF FAN_POWER THEN RPM := N * RPM_MAX; ELSE RPM := 0.0; END_IF;
END_FUNCTION_BLOCK


PROGRAM FanCooling
  VAR
    (* ---- operator settings (change live from the OpenPLC monitor) ---- *)
    SIM          : BOOL := TRUE;
    MODE         : INT  := 3;      (* 0 manual, 1 on/off, 2 cascade PI, 3 PI + FF *)
    SPLIT_EN     : BOOL := TRUE;
    SP_OFFSET    : REAL := 16.4;   (* setpoint = ambient + offset *)
    HEATER_PCT   : REAL := 70.0;
    MANUAL_FAN   : REAL := 100.0;
    T_SAFE       : REAL := 55.0;

    (* ---- signals (watch these in the trend view) ---- *)
    T_BLK, T_AMB, SP, P_HEAT, RPM : REAL;
    N_REF, FAN_DUTY              : REAL;
    FAN_ON, HEATER_ON, ALARM     : BOOL;
    ONOFF_STATE                  : BOOL := TRUE;
    N_FF, N_MEAS, DUTY_FF        : REAL;
    MODE_PREV                    : INT := -1;
    G_NEED, X                    : REAL;

    OUTER, INNER : PI_AW;
    SPLIT        : SPLIT_RANGE;
    PLANT        : THERMAL_PLANT;
  END_VAR
  VAR CONSTANT
    TS      : REAL := 0.1;
    VBUS    : REAL := 12.0;
    R_HEAT  : REAL := 22.0;
    N_MIN   : REAL := 0.20;
    RPM_MAX : REAL := 4400.0;
    G_NAT   : REAL := 0.16;
    K_FAN   : REAL := 0.30;
  END_VAR
  VAR
    (* ---- hardware I/O (used when SIM = FALSE) ---- *)
    AI_T_BLK  AT %IW100 : INT;     (* 0.01 degC *)
    AI_T_AMB  AT %IW101 : INT;     (* 0.01 degC *)
    AI_RPM    AT %IW102 : INT;     (* rpm *)
    AO_FAN    AT %QW100 : INT;     (* fan duty 0..1000 *)
    AO_HEATER AT %QW101 : INT;     (* heater duty 0..1000 *)
    DO_FANPWR AT %QX100.0 : BOOL;  (* fan 12 V switch *)
  END_VAR

  (* ----------------------- measurements ----------------------- *)
  P_HEAT := VBUS * VBUS / R_HEAT * HEATER_PCT / 100.0;
  IF SIM THEN
    T_AMB := 20.0;
    T_BLK := PLANT.TEMP;
    RPM   := PLANT.RPM;
  ELSE
    T_AMB := INT_TO_REAL(AI_T_AMB) / 100.0;
    T_BLK := INT_TO_REAL(AI_T_BLK) / 100.0;
    RPM   := INT_TO_REAL(AI_RPM);
  END_IF;
  SP := T_AMB + SP_OFFSET;

  (* bumpless-ish mode change: restart integrators from mid speed *)
  OUTER(RESET := MODE <> MODE_PREV, I_INIT := 0.5, ERR := 0.0, FF := 0.0, KP := 0.0, KI := 0.0,
        LO := 0.0, HI := 1.0, TS := TS, FREEZE := TRUE);
  INNER(RESET := MODE <> MODE_PREV, I_INIT := 0.0, ERR := 0.0, FF := 0.0, KP := 0.0, KI := 0.0,
        LO := 0.0, HI := 1.0, TS := TS, FREEZE := TRUE);
  MODE_PREV := MODE;

  HEATER_ON := TRUE;
  ALARM := T_BLK > T_SAFE;

  (* ----------------------- control ----------------------- *)
  IF ALARM THEN
    HEATER_ON := FALSE; FAN_ON := TRUE; FAN_DUTY := 1.0; N_REF := 1.0;

  ELSIF MODE = 0 THEN                                   (* manual / open loop *)
    FAN_ON := MANUAL_FAN >= 0.0;
    FAN_DUTY := LIMIT(0.0, MANUAL_FAN / 100.0, 1.0);
    N_REF := FAN_DUTY;

  ELSIF MODE = 1 THEN                                   (* on/off thermostat, 0.5 degC hysteresis *)
    IF T_BLK > SP + 0.5 THEN ONOFF_STATE := TRUE;
    ELSIF T_BLK < SP - 0.5 THEN ONOFF_STATE := FALSE; END_IF;
    FAN_ON := ONOFF_STATE OR NOT SPLIT_EN;
    IF ONOFF_STATE THEN FAN_DUTY := 1.0; ELSE FAN_DUTY := 0.0; END_IF;
    N_REF := FAN_DUTY;

  ELSE                                                  (* cascade PI (+ feedforward) *)
    N_FF := 0.0;
    IF MODE = 3 AND SP - T_AMB > 0.5 THEN               (* steady state: P = G(n)(SP - Ta) *)
      G_NEED := P_HEAT / (SP - T_AMB);
      X := (G_NEED - G_NAT) / K_FAN;
      IF X > 0.0 THEN N_FF := LIMIT(0.0, EXP(LN(X) / 0.8), 1.0); END_IF;
    END_IF;

    (* outer loop: temperature -> requested fan speed *)
    OUTER(ERR := T_BLK - SP, FF := N_FF, KP := 1.6, KI := 1.6 / 44.0,
          LO := SEL(SPLIT_EN, N_MIN, 0.0), HI := 1.0, TS := TS, FREEZE := FALSE, RESET := FALSE);
    N_REF := OUTER.U;

    (* split-range *)
    SPLIT(N_REF := N_REF, N_MIN := N_MIN, ENABLE := SPLIT_EN, TS := TS);
    FAN_ON := SPLIT.FAN_POWER;

    (* inner loop: fan speed -> PWM duty (frozen while in the on/off region) *)
    N_MEAS := RPM / RPM_MAX;
    DUTY_FF := LIMIT(0.0, (SPLIT.N_CMD - N_MIN) / (1.0 - N_MIN), 1.0);
    INNER(ERR := SPLIT.N_CMD - N_MEAS, FF := DUTY_FF, KP := 0.5, KI := 0.8,
          LO := 0.0, HI := 1.0, TS := TS, FREEZE := SPLIT.BURST, RESET := FALSE);
    IF SPLIT.BURST THEN FAN_DUTY := 0.0; ELSE FAN_DUTY := INNER.U; END_IF;
  END_IF;

  (* ----------------------- outputs ----------------------- *)
  IF SIM THEN
    PLANT(P := SEL(HEATER_ON, 0.0, P_HEAT), FAN_DUTY := FAN_DUTY, FAN_POWER := FAN_ON,
          T_AMB := T_AMB, TS := TS);
  ELSE
    AO_FAN    := REAL_TO_INT(FAN_DUTY * 1000.0);
    AO_HEATER := SEL(HEATER_ON, 0, REAL_TO_INT(HEATER_PCT * 10.0));
    DO_FANPWR := FAN_ON;
  END_IF;
END_PROGRAM


CONFIGURATION Config0
  RESOURCE Res0 ON PLC
    TASK task0(INTERVAL := T#100ms, PRIORITY := 0);
    PROGRAM instance0 WITH task0 : FanCooling;
  END_RESOURCE
END_CONFIGURATION
