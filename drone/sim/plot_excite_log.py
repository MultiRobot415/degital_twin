#!/usr/bin/env python3
"""excite_random の記録（実機でもツインでも）から，指令と実際の速度・位置を描く（2026-12-03）。

  上 2 段：機体の x・y について，スティック（灰色の階段）と実際の速度 [m/s]（mocap / ツインの pose の
           生の位置に前後 0.05 s の直線をあてはめた傾き．開始時のヨーで機体の軸に回す）
  下段左：上から見た軌跡（中央 = 開始位置．囲い・計画の箱）
  下段右：電池・温度（実機のみ．ツインでは -1）
  python plot_excite_log.py LOG.npz --out fig.png
"""
import argparse
import ast

import numpy as np


def velocity(pt, P, half=0.05):
    v = np.full((len(pt), 2), np.nan)
    j0 = j1 = 0
    for i, t in enumerate(pt):
        while pt[j0] < t - half:
            j0 += 1
        while j1 < len(pt) - 1 and pt[j1 + 1] <= t + half:
            j1 += 1
        if j1 - j0 >= 3:
            tt = pt[j0:j1 + 1] - t
            c, *_ = np.linalg.lstsq(np.c_[tt, np.ones_like(tt)], P[j0:j1 + 1, :2], rcond=None)
            v[i] = c[0]
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--out", default="excite_log.png")
    a = ap.parse_args()
    z = np.load(a.log, allow_pickle=True)
    pt, P = z["pose_t"], z["pose"]
    t, cmd = z["t_pub"], z["cmd"]
    c0, y0 = z["center"], float(z["yaw0"])
    R = np.array([[np.cos(y0), -np.sin(y0)], [np.sin(y0), np.cos(y0)]])
    m = (pt >= t[0] - 0.5) & (pt <= t[-1] + 0.5)
    pt, P = pt[m], P[m]
    Vb = velocity(pt, P) @ R                     # world -> body（開始時のヨー）
    Qb = (P[:, :2] - c0) @ R
    prm = ast.literal_eval(str(z["params"]))
    T0 = t[0]
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    INK, INK2, GRID, CX, CY = "#1a1a1a", "#6b6b6b", "#e6e6e6", "#257de0", "#f47230"
    fig = plt.figure(figsize=(10, 7.6))
    gs = fig.add_gridspec(3, 2, height_ratios=[1, 1, 1.25])
    for i, (nm, col) in enumerate((("x", CX), ("y", CY))):
        ax = fig.add_subplot(gs[i, :])
        ax.step(t - T0, cmd[:, i], where="post", color=INK2, lw=1.2, label=f"stick {nm} (command)")
        ax.plot(pt - T0, Vb[:, i], color=col, lw=1.5, label=f"actual velocity {nm} [m/s]")
        ax.axhline(0, color=INK2, lw=0.6)
        ax.set_xlim(0, t[-1] - T0)
        ax.set_ylabel(f"{nm}", fontsize=9)
        ax.legend(fontsize=7.5, frameon=False, loc="upper left", ncol=2)
        ax.grid(True, color=GRID, lw=0.6)
        if i == 1:
            ax.set_xlabel("time since start [s]", fontsize=8.5)
    ax = fig.add_subplot(gs[2, 0])
    ax.plot(Qb[:, 0], Qb[:, 1], color=INK, lw=0.8)
    th = np.linspace(0, 2 * np.pi, 200)
    f, b = prm.get("fence", 0.85), prm.get("box", 0.5)
    ax.plot(f * np.cos(th), f * np.sin(th), "--", color="#d03b3b", lw=1, label="fence")
    ax.plot([-b, b, b, -b, -b], [-b, -b, b, b, -b], ":", color=INK2, label="planning box")
    ax.set_aspect("equal")
    ax.set_xlabel("body x from start [m]", fontsize=8)
    ax.set_ylabel("body y [m]", fontsize=8)
    ax.legend(fontsize=7, frameon=False)
    ax.grid(True, color=GRID, lw=0.6)
    ax = fig.add_subplot(gs[2, 1])
    bat, temp = z["bat"], z["temph"]
    if np.all(bat < 0):
        ax.text(0.5, 0.5, "no /flight_data (twin)", ha="center", va="center", color=INK2)
        ax.set_axis_off()
    else:
        ax.plot(t - T0, bat, color=INK, label="battery [%]")
        ax.plot(t - T0, temp, color="#d03b3b", label="temp high [C]")
        ax.legend(fontsize=7, frameon=False)
        ax.grid(True, color=GRID, lw=0.6)
    sw = z["sw"]
    fig.suptitle(f"{a.log.split('/')[-1]}  end: {z['end_reason']}  steps {len(t)}  switches {len(sw)}  "
                 f"max |pos| {np.abs(Qb).max():.2f} m", fontsize=9, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(a.out, dpi=150)
    print("fig", a.out, " max |pos|", round(float(np.abs(Qb).max()), 2), " end", z["end_reason"])


if __name__ == "__main__":
    main()
