#!/usr/bin/env python3
"""
plot_results.py - draws the figures in docs/images from the logs in this repo.

  python plot_results.py demo  ../measurements/live_20261221_201002.csv
  python plot_results.py sil   <folder with the sil_*.csv files from firmware/sil/sil_test>
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "docs", "images")
INK, INK2, GRID, BAND = "#1f1f1f", "#6b6b6b", "#e6e6e6", "#ececec"
C1, C2 = "#257de0", "#f47230"


def style(ax, ylabel):
    ax.set_ylabel(ylabel, color=INK2)
    ax.grid(True, color=GRID, linewidth=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bdbdbd")
    ax.tick_params(colors=INK2, labelsize=9)


def bands(ax, t, on):
    start = None
    for ti, f in zip(t, on):
        if f < 0.5 and start is None:
            start = ti
        elif f >= 0.5 and start is not None:
            ax.axvspan(start, ti, color=BAND, lw=0)
            start = None
    if start is not None:
        ax.axvspan(start, t.iloc[-1], color=BAND, lw=0)


def demo(csv, t0=834.0):
    d = pd.read_csv(csv, comment="#")
    d = d[d.t >= t0].copy()
    d["ts"] = d.t - t0
    fig, ax = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True,
                           gridspec_kw={"height_ratios": [2.2, 1.6, 1.0], "hspace": 0.15})
    style(ax[0], "Temperature (°C)")
    style(ax[1], "Fan speed (rpm)")
    style(ax[2], "Heater (%)")
    ax[0].plot(d.ts, d.T_blk, color=C1, lw=1.8, label="Plate")
    ax[0].plot(d.ts, d.sp, color=INK2, lw=1.4, ls="--", label="Setpoint")
    ax[0].legend(frameon=False, fontsize=9, loc="upper right")
    bands(ax[1], d.ts, d.fan_on)
    ax[1].plot(d.ts, d.rpm, color=C1, lw=1.4)
    ax[1].set_ylim(0, 4800)
    ax[1].text(0.995, 0.97, "grey: fan supply cut (split range). One tach glitch near 355 s is clipped",
               transform=ax[1].transAxes, ha="right", va="top", fontsize=9, color=INK2)
    ax[2].plot(d.ts, d.heater, color=C2, lw=1.8)
    ax[2].set_xlabel("Time (s)", color=INK2)
    ax[0].set_title("M3 (cascade PI + feedforward), setpoint 30 °C, live measurement on 2026-12-21",
                    loc="left", fontsize=11, color=INK)
    fig.savefig(os.path.join(OUT, "demo_M3_S30.png"), dpi=130, bbox_inches="tight")
    last = d[d.ts >= d.ts.iloc[-1] - 300]
    e = last.T_blk - last.sp
    print(f"demo: last 300 s, error mean {e.mean():+.2f} °C, std {e.std():.2f} °C, "
          f"max |e| {e.abs().max():.2f} °C, fan supply on {100 * last.fan_on.mean():.0f} % of the time")


def sil(folder):
    a = pd.read_csv(os.path.join(folder, "sil_B_nosplit.csv"))
    b = pd.read_csv(os.path.join(folder, "sil_B_split.csv"))
    for d in (a, b):
        d["ts"] = d.t - 200.0
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True,
                           gridspec_kw={"height_ratios": [2.4, 1.0], "hspace": 0.12})
    style(ax[0], "Plate temperature (°C)")
    style(ax[1], "Fan 12 V")
    # the setpoint follows the noisy ambient reading, so draw its 10 s mean
    ax[0].plot(a.ts, a.sp.rolling(20, center=True, min_periods=1).mean(), color=INK2, lw=1.2, ls="--",
               label="Setpoint")
    ax[0].plot(a.ts, a["T"], color=C1, lw=1.8, label="Split range off")
    ax[0].plot(b.ts, b["T"], color=C2, lw=1.8, label="Split range on")
    ax[0].axvline(0, color="#bdbdbd", lw=1)
    ax[0].text(5, ax[0].get_ylim()[0] + 0.3, "heater 100 % -> 60 %", fontsize=9, color=INK2)
    ax[0].legend(frameon=False, fontsize=9, loc="lower left", bbox_to_anchor=(0, 1.0), ncol=3)
    ax[1].fill_between(b.ts, 0, b.fan_power, step="post", color=C2, lw=0)
    ax[1].set_yticks([0, 1]); ax[1].set_yticklabels(["off", "on"])
    ax[1].set_xlabel("Time after the heater step (s)", color=INK2)
    fig.suptitle("SIL test: firmware control.c against the thermal model, heater 100 % -> 60 %",
                 x=0.07, y=1.0, ha="left", fontsize=11, color=INK)
    fig.savefig(os.path.join(OUT, "sil_split_range.png"), dpi=130, bbox_inches="tight")
    for name, d in (("off", a), ("on", b)):
        last = d[d.ts >= d.ts.iloc[-1] - 300]
        e = last["T"] - last.sp
        print(f"sil split {name}: last 300 s, error mean {e.mean():+.2f} °C, max |e| {e.abs().max():.2f} °C")


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    {"demo": demo, "sil": sil}[sys.argv[1]](sys.argv[2])
