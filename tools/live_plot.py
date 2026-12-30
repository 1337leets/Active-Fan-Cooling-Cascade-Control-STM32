#!/usr/bin/env python3
"""
live_plot.py - plots the NUCLEO log in real time and sends commands with buttons.

Usage:
  python live_plot.py --port COM11                                  # live (logged to measurements/live_*.csv)
  python live_plot.py --replay ../measurements/fan.csv --speed 10   # replay a saved log (no board needed)

Panels: plate/ambient temperature + setpoint | fan speed + reference | heater power.
Grey band: the fan supply is cut (split range).
Shortcut: 't' switches between the last 10 min and the whole log.
When the window closes (live mode) the heater is turned off (H0) and the fan is set to 100 % (F100).
"""
import argparse
import csv
import os
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, TextBox

COLS = ["t", "mode", "T_blk", "T_amb", "sp", "heater", "P", "rpm", "n_ref", "fan_duty", "fan_on", "alarm"]
MODES = {0: "M0  Manual", 1: "M1  On/off", 2: "M2  Cascade PI", 3: "M3  PI + feedforward"}
ALARMS = {0: "none", 1: "OVER-TEMPERATURE", 2: "SENSOR FAULT", 3: "FAN STALLED"}
RPM_MAX = 4328.0                     # same as control.c (fan characterization, 2026-12-20)

INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
C_BLK, C_AMB = "#257de0", "#f47230"  # categorical order: 1 blue, 2 orange

data = deque(maxlen=20000)
lock = threading.Lock()
state = {"ser": None, "last_cmd": "", "split": "on (default)", "show_all": False, "out": None}


def parse(line):
    p = line.strip().split(",")
    if len(p) == len(COLS) + 1:       # serial_logger.py adds the PC time in front
        p = p[1:]
    if len(p) != len(COLS) or not p[0][:1].isdigit():
        return None
    try:
        return [float(x) for x in p]
    except ValueError:
        return None


# ---------------- data sources ----------------
def serial_reader(port):
    import serial
    state["running"] = True
    while state.get("running"):
        try:
            ser = serial.Serial(port, 115200, timeout=0.2)
        except Exception:
            time.sleep(1.0)            # try again if USB dropped out
            continue
        state["ser"] = ser
        print("port open:", port, flush=True)
        time.sleep(0.2)
        ser.write(b"\n")              # clear a leftover byte in the buffer
        while state.get("running"):
            try:
                line = ser.readline().decode(errors="replace")
            except Exception:
                print("connection lost, reconnecting...", flush=True)
                break
            r = parse(line)
            if r:
                with lock:
                    data.append(r)
                if state["out"]:
                    state["out"].write(line.strip() + "\n")
                    state["out"].flush()
            elif line.startswith("#"):
                print(line.strip(), flush=True)
        state["ser"] = None
        try:
            ser.close()
        except Exception:
            pass
        time.sleep(1.0)


def replay_reader(path, speed):
    with open(path, newline="") as f:
        rows = [r for r in (parse(",".join(x)) for x in csv.reader(f)) if r]
    for r in rows:
        with lock:
            data.append(r)
        time.sleep(1.0 / speed)


def send(cmd):
    state["last_cmd"] = cmd
    if cmd.upper().startswith("P"):
        state["split"] = "on" if cmd[1:].strip() not in ("0", "") else "off"
    ser = state["ser"]
    if ser is None:
        print(f"(replay) >> {cmd}")
        return
    ser.write(b"\n")
    time.sleep(0.05)
    ser.write((cmd + "\n").encode())
    print(f">> {cmd}")


# ---------------- drawing ----------------
def style(ax, ylabel):
    ax.set_ylabel(ylabel, color=INK2)
    ax.grid(True, color=GRID, linewidth=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bdbdbd")
    ax.tick_params(colors=INK2, labelsize=9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM11")
    ap.add_argument("--replay", help="replay a saved CSV (no board needed)")
    ap.add_argument("--speed", type=float, default=10.0, help="replay speed (rows/s)")
    a = ap.parse_args()

    if a.replay:
        threading.Thread(target=replay_reader, args=(a.replay, a.speed), daemon=True).start()
    else:
        here = os.path.dirname(os.path.abspath(__file__))
        odir = os.path.join(here, "..", "measurements")
        os.makedirs(odir, exist_ok=True)
        fn = os.path.join(odir, time.strftime("live_%Y%m%d_%H%M%S.csv"))
        state["out"] = open(fn, "w")
        state["out"].write(",".join(COLS) + "\n")
        print("logging to:", fn)
        threading.Thread(target=serial_reader, args=(a.port,), daemon=True).start()

    plt.rcParams.update({"font.size": 10, "axes.titlesize": 11})
    fig = plt.figure(figsize=(13, 8.5))
    fig.canvas.manager.set_window_title("Active fan cooling - live view")
    gs = fig.add_gridspec(3, 1, left=0.07, right=0.86, top=0.84, bottom=0.17,
                          height_ratios=[2.2, 1.4, 1.0], hspace=0.22)
    axT = fig.add_subplot(gs[0])
    axN = fig.add_subplot(gs[1], sharex=axT)
    axH = fig.add_subplot(gs[2], sharex=axT)
    style(axT, "Temperature (°C)")
    style(axN, "Fan speed (rpm)")
    style(axH, "Heater (%)")
    axH.set_xlabel("Time (s)", color=INK2)
    plt.setp(axT.get_xticklabels(), visible=False)
    plt.setp(axN.get_xticklabels(), visible=False)

    lT, = axT.plot([], [], color=C_BLK, lw=2, label="Plate (T_blk)")
    lS, = axT.plot([], [], color=INK2, lw=1.5, ls="--", label="Setpoint")
    lA, = axT.plot([], [], color=C_AMB, lw=1.5, label="Ambient (T_amb)")
    lN, = axN.plot([], [], color=C_BLK, lw=2, label="Measured")
    lR, = axN.plot([], [], color=INK2, lw=1.5, ls="--", label="Reference")
    lH, = axH.plot([], [], color=C_AMB, lw=2)
    from matplotlib.patches import Patch
    axT.legend(loc="lower left", bbox_to_anchor=(0, 1.0), frameon=False, ncol=3, fontsize=9, borderaxespad=0.2)
    axN.legend(handles=[lN, lR, Patch(color="#ececec", label="Fan supply cut")],
               loc="lower left", bbox_to_anchor=(0, 1.0), frameon=False, ncol=3, fontsize=9, borderaxespad=0.2)
    labT = axT.text(1.01, 0, "", transform=axT.get_yaxis_transform(), color=INK, fontsize=10, va="center")
    labA = axT.text(1.01, 0, "", transform=axT.get_yaxis_transform(), color=INK2, fontsize=9, va="center")
    labN = axN.text(1.01, 0, "", transform=axN.get_yaxis_transform(), color=INK, fontsize=10, va="center")
    labH = axH.text(1.01, 0, "", transform=axH.get_yaxis_transform(), color=INK, fontsize=10, va="center")
    bands = []

    t_mode = fig.text(0.07, 0.94, "", fontsize=17, weight="bold", color=INK)
    t_info = fig.text(0.07, 0.905, "", fontsize=10.5, color=INK2)
    t_alarm = fig.text(0.86, 0.94, "", fontsize=13, weight="bold", ha="right")

    # buttons
    specs = [("M0 Manual", "M0"), ("M1 On/off", "M1"), ("M2 Cascade", "M2"), ("M3 PI+FF", "M3"),
             ("Split on", "P1"), ("Split off", "P0"), ("Heater: pot", "H-1"),
             ("Heater 0", "H0"), ("Heater 50", "H50"), ("Heater 100", "H100"),
             ("Set 30", "S30"), ("Set 35", "S35")]
    btns = []
    w, h, x0, gap = 0.066, 0.042, 0.07, 0.0055
    for i, (lab, cmd) in enumerate(specs):
        bax = fig.add_axes([x0 + i * (w + gap), 0.07, w, h])
        b = Button(bax, lab, color="#f2f2f2", hovercolor="#dcdcdc")
        b.label.set_fontsize(8.5)
        b.on_clicked(lambda _e, c=cmd: send(c))
        btns.append(b)
    tax = fig.add_axes([0.07 + 0.09, 0.015, 0.2, 0.038])
    tb = TextBox(tax, "Command: ", initial="")
    def on_submit(txt):
        if txt.strip():
            send(txt.strip())
            tb.set_val("")
    tb.on_submit(on_submit)
    fig.text(0.40, 0.027, "e.g. S32, F50, F-1, O16  ·  't': last 10 min / all  ·  "
             "the blue button (B1) changes the mode on the board", fontsize=9, color=INK2)

    def on_key(ev):
        if ev.key == "t":
            state["show_all"] = not state["show_all"]
    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        with lock:
            rows = list(data)
        if not rows:
            t_mode.set_text("Waiting for data..." if not a.replay else "Replaying...")
            return
        cols = list(zip(*rows))
        t = cols[0]
        if not state["show_all"]:
            k = max(0, len(t) - 600)
            cols = [c[k:] for c in cols]
            t = cols[0]
        T, Ta, sp, heat, rpm, nref, fon = cols[2], cols[3], cols[4], cols[5], cols[7], cols[8], cols[10]
        lT.set_data(t, T); lS.set_data(t, sp); lA.set_data(t, Ta)
        lN.set_data(t, rpm); lR.set_data(t, [n * RPM_MAX for n in nref])
        lH.set_data(t, heat)

        # grey bands where the fan is off
        for bnd in bands:
            bnd.remove()
        bands.clear()
        start = None
        for ti, f in zip(t, fon):
            if f < 0.5 and start is None:
                start = ti
            elif f >= 0.5 and start is not None:
                bands.append(axN.axvspan(start, ti, color="#ececec", lw=0))
                start = None
        if start is not None:
            bands.append(axN.axvspan(start, t[-1] + 1, color="#ececec", lw=0))

        x1 = t[-1] + 2
        axT.set_xlim(t[0], max(x1, t[0] + 60))
        lo = min(min(T), min(Ta), min(sp)); hi = max(max(T), max(Ta), max(sp))
        axT.set_ylim(lo - 1, hi + 1)
        axN.set_ylim(0, max(4600, max(rpm) * 1.05))
        axH.set_ylim(0, 105)

        r = rows[-1]
        labT.set_position((1.01, r[2])); labT.set_text(f"{r[2]:.1f} °C plate")
        labA.set_position((1.01, r[3])); labA.set_text(f"{r[3]:.1f} °C ambient")
        labN.set_position((1.01, r[7])); labN.set_text(f"{r[7]:.0f} rpm")
        labH.set_position((1.01, r[5])); labH.set_text(f"{r[5]:.0f} %  ({r[6]:.1f} W)")

        mode = int(r[1])
        t_mode.set_text(MODES.get(mode, f"M{mode}"))
        fan = "ON" if r[10] >= 0.5 else "OFF (split range)"
        t_info.set_text(f"Set: {r[4]:.1f} °C   ·   Error: {r[2] - r[4]:+.1f} °C   ·   Fan supply: {fan}   ·   "
                        f"Split range: {state['split']}   ·   Last command: {state['last_cmd'] or '-'}")
        al = int(r[11])
        t_alarm.set_text(("⚠ " if al else "") + "Alarm: " + ALARMS.get(al, str(al)))
        t_alarm.set_color("#d03b3b" if al else INK2)

    anim = FuncAnimation(fig, update, interval=500, cache_frame_data=False)

    def on_close(_):
        if state["ser"] is not None:
            try:
                send("H0"); time.sleep(0.15); send("F100"); time.sleep(0.15)
            except Exception:
                pass
            state["running"] = False
            ser, state["ser"] = state["ser"], None
            ser.close()
        if state["out"]:
            state["out"].close()
    fig.canvas.mpl_connect("close_event", on_close)
    plt.show()


if __name__ == "__main__":
    main()
