#!/usr/bin/env python3
"""
fit_model.py - finds the model and controller parameters from serial_logger.py logs.

Install:  pip install numpy pandas scipy matplotlib

1) Fan characterization (log taken with scripts/fan_char.txt):
     python fit_model.py fan fan.csv
   -> rpm_max, n_min  (control.c: c->rpm_max, c->n_min)

0) NTC calibration (room temperature, heater off, 2-3 min log + thermometer):
     python fit_model.py ntc rest.csv --t-ref 21.5 --r25-blk 10 --r25-amb 10
   -> NTC_R25_BLK, NTC_R25_AMB (app.c)

2) Step test (log taken with scripts/step_test.txt):
     python fit_model.py step step.csv --rpm-max 4400
   -> FOPDT:  T(s)/n(s) = K e^{-theta s} / (tau s + 1)
   -> SIMC PI (outer loop):  Kc = tau / (|K| (tau_c + theta)),  Ti = min(tau, 4 (tau_c + theta))
   -> feedforward model: G(n) = g_nat + k_fan n^0.8, from two steady states
   -> step_fit.png: measurement and model overlaid

At the end it prints the values for control.c as ready-made lines.
"""
import argparse
import sys

import numpy as np
import pandas as pd


def load(path):
    df = pd.read_csv(path, comment="#")
    df = df.apply(pd.to_numeric, errors="coerce").dropna(subset=["t", "T_blk", "rpm", "fan_duty"])
    return df.reset_index(drop=True)


def plateau(df, col, t_from, t_to):
    m = (df.t >= t_from) & (df.t <= t_to)
    return float(df.loc[m, col].mean())


def cmd_fan(a):
    df = load(a.csv)
    df = df[df["mode"] == 0]
    # the fan_duty column is the command as the fan sees it (0..1). Mean of the last 10 s of each plateau.
    duty = df.fan_duty.round(2)
    seg = (duty != duty.shift()).cumsum()
    rows = []
    for _, g in df.groupby(seg):
        if g.t.iloc[-1] - g.t.iloc[0] < 15:
            continue
        tail = g[g.t >= g.t.iloc[-1] - 10]
        rows.append((float(g.fan_duty.iloc[0]), float(tail.rpm.mean()), float(tail.rpm.std())))
    if not rows:
        sys.exit("No plateau found. The log must be in mode 0 (manual) and each step >= 15 s.")
    print("duty   rpm(mean) rpm(std)")
    for d, r, s in rows:
        print(f"{d:4.2f}  {r:8.0f}  {s:8.0f}")
    hi = [r for d, r, _ in rows if d >= 0.99]
    lo = [r for d, r, _ in rows if d <= 0.01]
    if not hi:
        sys.exit("No plateau at 100 %.")
    rpm_max = float(np.mean(hi))
    print(f"\nrpm_max = {rpm_max:.0f}")
    if lo:
        n_min = float(np.mean(lo)) / rpm_max
        print(f"n_min   = {n_min:.3f}   ({np.mean(lo):.0f} rpm at 0 % PWM)")
    print("\ncontrol.c, ctrl_init():")
    print(f"    c->rpm_max = {rpm_max:.0f}.0f;")
    if lo:
        print(f"    c->n_min   = {n_min:.2f}f;")


def fopdt(t, K, tau, theta, y0, du):
    tt = np.clip(t - theta, 0, None)
    return y0 + K * du * (1 - np.exp(-tt / tau))


def cmd_step(a):
    from scipy.optimize import least_squares

    df = load(a.csv)
    df = df[df["mode"] == 0].reset_index(drop=True)
    n = df.rpm / a.rpm_max

    # step time: the largest jump in the commanded fan_duty
    jump = df.fan_duty.diff().abs()
    k0 = int(jump.idxmax())
    t_step = float(df.t[k0])
    t_end = float(df.t.iloc[-1])
    pre = (t_step - a.window, t_step - 1)
    post = (t_end - a.window, t_end)

    n1, n2 = plateau(df.assign(n=n), "n", *pre), plateau(df.assign(n=n), "n", *post)
    T1, T2 = plateau(df, "T_blk", *pre), plateau(df, "T_blk", *post)
    Ta1, Ta2 = plateau(df, "T_amb", *pre), plateau(df, "T_amb", *post)
    P1, P2 = plateau(df, "P", *pre), plateau(df, "P", *post)
    du = n2 - n1
    print(f"Step at t = {t_step:.0f} s:  n {n1:.3f} -> {n2:.3f} (dn = {du:+.3f})")
    print(f"Steady state 1: T = {T1:.2f} °C, Ta = {Ta1:.2f} °C, P = {P1:.2f} W")
    print(f"Steady state 2: T = {T2:.2f} °C, Ta = {Ta2:.2f} °C, P = {P2:.2f} W")

    # has steady state 1 really settled?
    m = (df.t >= t_step - 120) & (df.t < t_step)
    if m.sum() > 10:
        slope = np.polyfit(df.t[m], df.T_blk[m], 1)[0] * 120
        if abs(slope) > 0.2:
            print(f"WARNING: T changed by {slope:+.2f} °C in the 2 min before the step, steady state 1 had not settled "
                  "and the results are approximate. Make the first period longer next time.")

    w = df.t >= t_step - 30
    t, y = df.t[w].to_numpy() - t_step, df.T_blk[w].to_numpy()
    K0 = (T2 - T1) / du
    x0 = [K0, max(30.0, (t_end - t_step) / 4), 5.0]

    def res(p):
        return fopdt(t, p[0], p[1], p[2], T1, du) - y

    r = least_squares(res, x0, bounds=([-500, 5, 0], [500, 5000, 120]))
    K, tau, theta = r.x
    rmse = float(np.sqrt(np.mean(r.fun ** 2)))
    print(f"\nFOPDT:  K = {K:.2f} °C/(unit speed),  tau = {tau:.0f} s,  theta = {theta:.1f} s,  RMSE = {rmse:.3f} °C")
    if (t_end - t_step) < 3 * tau:
        print(f"WARNING: only {t_end - t_step:.0f} s logged after the step, 3*tau = {3 * tau:.0f} s. "
              "Tau and K may be unreliable, log for longer.")
    if K > 0:
        print("WARNING: K came out positive (the plate warmed up when the fan sped up?). Check the wiring and sign.")

    theta_eff = max(theta, 1.0)          # half period of the 10 Hz sampling + filter margin
    for tc_mult, label in ((1.0, "SIMC tight (tau_c = theta)"), (2.0, "softer (tau_c = 2 theta)")):
        tc = tc_mult * theta_eff
        Kc = tau / (abs(K) * (tc + theta_eff))
        Ti = min(tau, 4 * (tc + theta_eff))
        print(f"{label:32s}:  Kc = {Kc:.2f} 1/°C,  Ti = {Ti:.0f} s")
    tc = theta_eff
    Kc = tau / (abs(K) * (tc + theta_eff))
    Ti = min(tau, 4 * (tc + theta_eff))

    # feedforward: G = P / (T - Ta) at two steady states, exponent fixed at 0.8
    G1, G2 = P1 / (T1 - Ta1), P2 / (T2 - Ta2)
    x1, x2 = n1 ** 0.8, n2 ** 0.8
    k_fan = (G2 - G1) / (x2 - x1)
    g_nat = G1 - k_fan * x1
    print(f"\nFeedforward model: G1 = {G1:.3f} W/K, G2 = {G2:.3f} W/K  ->  "
          f"g_nat = {g_nat:.3f} W/K, k_fan = {k_fan:.3f} W/K")
    if g_nat < 0 or k_fan <= 0:
        print("WARNING: g_nat < 0 or k_fan <= 0 is not physical. The steady states may not have settled, "
              "keep the old values (0.16 / 0.30).")

    print(f"Thermal capacity estimate: C_TH ~ tau * G2 = {tau * G2:.0f} J/K  (for sil_test.c)")

    print("\ncontrol.c, ctrl_init():")
    print(f"    c->outer.kp = {Kc:.2f}f;  c->outer.ki = {Kc:.2f}f / {Ti:.0f}.0f;")
    if g_nat > 0 and k_fan > 0:
        print(f"    c->g_nat    = {g_nat:.3f}f;")
        print(f"    c->k_fan    = {k_fan:.3f}f;")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
        ax[0].plot(df.t - t_step, df.T_blk, lw=0.8, color="0.5", label="measured")
        tf = np.linspace(-30, t_end - t_step, 800)
        ax[0].plot(tf, fopdt(tf, K, tau, theta, T1, du), "k", lw=1.6,
                   label=f"FOPDT  K={K:.1f}, τ={tau:.0f} s, θ={theta:.1f} s")
        ax[0].set_ylabel("T_blk (°C)")
        ax[0].legend(frameon=False)
        ax[1].plot(df.t - t_step, n, color="k", lw=0.8)
        ax[1].set_ylabel("n = rpm / rpm_max")
        ax[1].set_xlabel("time after the step (s)")
        for x in ax:
            x.spines[["top", "right"]].set_visible(False)
        fig.tight_layout()
        fig.savefig(a.png, dpi=150)
        print(f"\nPlot: {a.png}")
    except Exception as e:
        print(f"(could not draw the plot: {e})")


def cmd_ntc(a):
    """NTC R25 calibration from a log of the rig at room temperature, heater off, after at least
    10 min of rest. The true temperature comes from a thermometer (--t-ref). The T values in the log
    were computed with the old R25 in the firmware, so we map the same NTC resistance to T_ref with a new R25:
        R25_new = R25_old * exp(B * (1/T_log - 1/T_ref))   (Kelvin)"""
    df = load(a.csv)
    tail = df[df.t >= df.t.iloc[-1] - a.window]
    Tref = a.t_ref + 273.15
    print(f"Mean of the last {a.window:.0f} s, reference {a.t_ref:.2f} °C:")
    for col, name, r25 in (("T_blk", "NTC_R25_BLK", a.r25_blk), ("T_amb", "NTC_R25_AMB", a.r25_amb)):
        Tl = float(tail[col].mean()) + 273.15
        sd = float(tail[col].std())
        r25_new = r25 * np.exp(a.beta * (1.0 / Tl - 1.0 / Tref))
        print(f"  {col}: log {Tl - 273.15:6.2f} °C (std {sd:.2f})  ->  #define {name}  {r25_new:.3f}f")
    if a.t_ref < 15 or a.t_ref > 35:
        print("WARNING: unusual reference room temperature, check the thermometer reading.")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fan"); f.add_argument("csv")
    s = sub.add_parser("step"); s.add_argument("csv")
    s.add_argument("--rpm-max", type=float, default=4400.0)
    s.add_argument("--window", type=float, default=60.0, help="last X seconds used for the steady state mean")
    s.add_argument("--png", default="step_fit.png")
    c = sub.add_parser("ntc"); c.add_argument("csv")
    c.add_argument("--t-ref", type=float, required=True, help="room temperature measured with a thermometer (°C)")
    c.add_argument("--r25-blk", type=float, default=10.0, help="current NTC_R25_BLK in the firmware")
    c.add_argument("--r25-amb", type=float, default=10.0, help="current NTC_R25_AMB in the firmware")
    c.add_argument("--beta", type=float, default=2800.0)
    c.add_argument("--window", type=float, default=60.0)
    a = ap.parse_args()
    {"fan": cmd_fan, "step": cmd_step, "ntc": cmd_ntc}[a.cmd](a)


if __name__ == "__main__":
    main()
