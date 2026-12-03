#!/usr/bin/env python3
"""学習データ用の指令の列をあらかじめ作る（2026-12-03）。excite_random --sequence で実機・ツインに流す。

12/03 の実機（excite_random のその場でランダム）では，指令の大きさの平均が 0.05 しかなく「ほとんど動かない」，
しかも位置が片側へずれて 72 s で囲いの外に出た．そこで列を先に作り，同定した Tello のモデル
（plant_models.TelloARX，12/02 の実機）で先の位置を予測して，囲いに収まる区間だけを採用する．

各軸（機体の x・y）で独立に区間を並べる：
  大きさ  確率 p_zero で 0，確率 p_small で |c| ∈ [0.02, 0.06]，残りで |c| ∈ [0.06, amp_max]，向きは ±
  長さ    [t_min, t_max] の対数一様
  採用    その区間を流してから指令 0 で 3 s たつまでの予測の位置が ±box に収まる候補だけ（最大 80 回引く）．
          前の値との差が amp_max を超える切り替えは前の区間が rev_hold 秒以上のときだけ．
          どれもだめなら 0 を流す
  python make_excite_sequence.py --seed 1 --duration 170 --out sequences/excite_seq_s1.npz --fig seq_s1.png
出力 npz：cmd (N,2)（20 Hz のスティック，機体の x・y），pred_pos (N,2)，pred_vel (N,2)，seg（区間の表），params
"""
import argparse
import copy
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from plant_models import TelloARX  # noqa: E402

DT = 0.05


class Axis:
    """1 軸ぶんの ARX（TelloARX の x 成分だけを使う）と位置．"""

    def __init__(self):
        self.m = TelloARX()
        self.q = 0.0
        self.v = 0.0

    def step(self, c):
        v1 = float(self.m.step(np.array([c, 0.0]))[0])
        self.q += DT * 0.5 * (self.v + v1)
        self.v = v1
        return self.q, self.v


def draw(rng, a):
    r = rng.random()
    if r < a.p_zero:
        c = 0.0
    elif r < a.p_zero + a.p_small:
        c = float(rng.uniform(0.02, 0.06)) * rng.choice([-1, 1])
    else:
        c = float(rng.uniform(0.06, a.amp_max)) * rng.choice([-1, 1])
    T = float(np.exp(rng.uniform(np.log(a.t_min), np.log(a.t_max))))
    return c, max(DT, round(T / DT) * DT)


def build_axis(rng, a, n):
    ax = Axis()
    cmd = np.zeros(n)
    pos = np.zeros(n)
    vel = np.zeros(n)
    segs = []
    k = 0
    c_prev, T_prev = 0.0, 1e9
    while k < n:
        ok = None
        for _ in range(80):
            c, T = draw(rng, a)
            if abs(c - c_prev) > a.amp_max and T_prev < a.rev_hold:
                continue
            trial = copy.deepcopy(ax)
            nT = int(round(T / DT))
            worst = 0.0
            for j in range(nT + int(3.0 / DT)):
                q, _ = trial.step(c if j < nT else 0.0)
                worst = max(worst, abs(q))
            if worst <= a.box:
                ok = (c, T)
                break
        if ok is None:
            ok = (0.0, 1.0)
        c, T = ok
        nT = min(int(round(T / DT)), n - k)
        for j in range(nT):
            cmd[k + j] = c
            pos[k + j], vel[k + j] = ax.step(c)
        segs.append((k * DT, c, nT * DT))
        k += nT
        c_prev, T_prev = c, T
    return cmd, pos, vel, segs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--duration", type=float, default=170.0, help="[s]（電池 1 本で約 4 分）")
    ap.add_argument("--amp-max", type=float, default=0.15)
    ap.add_argument("--p-zero", type=float, default=0.15)
    ap.add_argument("--p-small", type=float, default=0.15)
    ap.add_argument("--t-min", type=float, default=0.4)
    ap.add_argument("--t-max", type=float, default=5.0)
    ap.add_argument("--rev-hold", type=float, default=1.0)
    ap.add_argument("--box", type=float, default=0.4, help="予測の位置を収める範囲（各軸，中央から）[m]")
    ap.add_argument("--out", default="")
    ap.add_argument("--fig", default="")
    a = ap.parse_args()
    n = int(round(a.duration / DT))
    rng = np.random.default_rng(a.seed)
    C, Pp, Vp, S = [], [], [], []
    for i in range(2):
        c, p, v, s = build_axis(rng, a, n)
        C.append(c); Pp.append(p); Vp.append(v); S += [(i,) + x for x in s]
    cmd, pos, vel = np.c_[C[0], C[1]], np.c_[Pp[0], Pp[1]], np.c_[Vp[0], Vp[1]]
    seg = np.array(S)
    nz = np.abs(cmd) > 0
    print(f"seed {a.seed}: {a.duration:.0f} s, segments x {np.sum(seg[:, 0] == 0)} y {np.sum(seg[:, 0] == 1)}, "
          f"mean |cmd| x {np.abs(cmd[:, 0]).mean():.3f} y {np.abs(cmd[:, 1]).mean():.3f}, "
          f"zero share {1 - nz.mean():.2f}, predicted max |pos| {np.abs(pos).max():.2f} m, "
          f"max |vel| {np.abs(vel).max():.3f} m/s")
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        np.savez(a.out, cmd=cmd, pred_pos=pos, pred_vel=vel, seg=seg, dt=DT, params=str(vars(a)))
        print("saved", a.out)
    if a.fig:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        t = np.arange(n) * DT
        fig, axs = plt.subplots(3, 1, figsize=(10, 7), gridspec_kw=dict(height_ratios=[1, 1, 1.2]))
        for i, (nm, col) in enumerate((("x", "#257de0"), ("y", "#f47230"))):
            axs[i].step(t, cmd[:, i], where="post", color="#6b6b6b", lw=1, label=f"stick {nm}")
            axs[i].plot(t, vel[:, i], color=col, lw=1.3, label=f"predicted velocity {nm} (Tello ARX)")
            axs[i].plot(t, pos[:, i], color=col, lw=0.9, ls=":", label=f"predicted position {nm} [m]")
            axs[i].axhline(a.box, color="#d03b3b", lw=0.8, ls="--")
            axs[i].axhline(-a.box, color="#d03b3b", lw=0.8, ls="--")
            axs[i].legend(fontsize=7, frameon=False, ncol=3, loc="upper left")
            axs[i].grid(True, color="#e6e6e6", lw=0.6)
        axs[1].set_xlabel("time [s]")
        axs[2].plot(pos[:, 0], pos[:, 1], color="#1a1a1a", lw=0.7)
        b = a.box
        axs[2].plot([-b, b, b, -b, -b], [-b, -b, b, b, -b], "--", color="#d03b3b", lw=0.8)
        axs[2].set_aspect("equal")
        axs[2].set_title("predicted trajectory (body axes, from start)", fontsize=8, loc="left")
        fig.tight_layout()
        fig.savefig(a.fig, dpi=130)
        print("fig", a.fig)


if __name__ == "__main__":
    main()
