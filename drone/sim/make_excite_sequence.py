#!/usr/bin/env python3
"""学習データ用の指令の列をあらかじめ作る（2026-12-03）。excite_random --sequence で実機・ツインに流す。

12/03 の実機（excite_random のその場でランダム）では，指令の大きさの平均が 0.05 しかなく「ほとんど動かない」，
しかも位置が片側へずれて 72 s で囲いの外に出た．そこで列を先に作り，同定した Tello のモデル
（plant_models.TelloARX，12/02 の実機）で先の位置を予測して，囲いに収まるものだけを採用する．

12/03 午後（宇坪）：細かいランダムだけでなく，障害物をよけるときの動き（まっすぐ進む → 横へよける → また進む，
減速，急停止，斜め，横に一歩）を意図的に入れる．列は「ブロック」をつないで作る：
  random   x・y を独立に，ランダムな区間（大きさ：確率 p_zero で 0，p_small で |c|∈[0.02,0.06]，
           残りで |c|∈[0.06,amp_max]．長さ [t_min,t_max] の対数一様）を block_len 秒ぶん
  maneuver 次の型のどれか（「前」は ±x・±y のどれか，「横」はそれと直交する向き．v, w ∈ [0.08, amp_max]）
    avoid     前 v を 1.5〜3 s → 前 0.02〜0.06・横 ±w を 1〜2 s → 前 v を 1〜2 s → 0 を 1 s
    brake     前 v を 1.5〜3 s → 0.6v → 0.3v（各 0.3〜0.6 s）→ 0 を 1.5 s
    stop      前 v を 1.5〜3 s → 0 を 2 s
    diagonal  前 v・横 ±w を 1.5〜3 s → 0 を 1 s
    sidestep  横 ±w を 0.6〜1.2 s → 0 を 1.5 s
    ramp      前 v を 1.5〜3 s → v から 0 へ 0.5〜2 s で毎ステップ少しずつ下げる → 0 を 1.5 s（QP の減速の形）
    curve     前 v を 1〜2 s → 前 v のまま横を 0 から ±w へ 1〜2 s で少しずつ上げる → そのまま 0.5〜1 s → 0 を 1 s
  12/03 夕（宇坪と決定）：区間の長さは 0.05 s（制御の周期．フィルタは毎ステップ入力を変えうる）〜 5 s（整定時間
  約 2 s より長い）の対数一様（0.1〜10 Hz の各桁に同じくらい）．0.4 s より短い区間は前の値から ±small_step 以内の
  変化にする（QP の出力は状態に対して連続なので，毎ステップの変化は小さい．小刻みな全反転も避ける）
  ブロックの種類は確率 p_maneuver で maneuver．どのブロックも，流してから指令 0 で 3 s たつまでの予測の位置が
  各軸 ±box に収まる候補だけを採用する（最大 60 回引く．だめなら 0 を 1 s）．
  python make_excite_sequence.py --seed 1 --duration 170 --out sequences/excite_seq_s1.npz --fig seq_s1.png
出力 npz：cmd (N,2)（20 Hz のスティック，機体の x・y），pred_pos，pred_vel，blocks（[開始 s, 種類, 長さ s]），params
  種類：0 random, 1 avoid, 2 brake, 3 stop, 4 diagonal, 5 sidestep, 6 ramp, 7 curve, 9 zero（採用できず 0）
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
KINDS = {"random": 0, "avoid": 1, "brake": 2, "stop": 3, "diagonal": 4, "sidestep": 5, "ramp": 6, "curve": 7,
         "zero": 9}


class Plant:
    """機体の x・y（同定した ARX は軸ごとに独立なので，そのまま 2 軸で回す）と位置の予測．"""

    def __init__(self):
        self.m = TelloARX()
        self.q = np.zeros(2)
        self.v = np.zeros(2)

    def step(self, c):
        v1 = self.m.step(np.asarray(c, float))
        self.q = self.q + DT * 0.5 * (self.v + v1)
        self.v = v1
        return self.q.copy(), self.v.copy()


def n_of(T):
    return max(1, int(round(T / DT)))


def rows(c, T):
    return [np.asarray(c, float)] * n_of(T)


def random_block(rng, a, last):
    out = []
    for ax in range(2):
        seq, t = [], 0.0
        c_prev = float(last[ax])
        while t < a.block_len:
            T = float(np.exp(rng.uniform(np.log(a.t_min), np.log(a.t_max))))
            r = rng.random()
            if T < a.short_hold:
                # 短い区間は前の値から少しだけ変える（QP の出力のように毎ステップ少しずつ）
                c = float(np.clip(c_prev + rng.uniform(-a.small_step, a.small_step), -a.amp_max, a.amp_max))
            elif r < a.p_zero:
                c = 0.0
            elif r < a.p_zero + a.p_small:
                c = float(rng.uniform(0.02, 0.06)) * rng.choice([-1, 1])
            else:
                c = float(rng.uniform(0.06, a.amp_max)) * rng.choice([-1, 1])
            c_prev = c
            seq += [c] * n_of(T)
            t += n_of(T) * DT
        out.append(seq)
    n = min(len(out[0]), len(out[1]), n_of(a.block_len))
    return [np.array([out[0][k], out[1][k]]) for k in range(n)]


def maneuver_block(rng, a, kind):
    f = int(rng.integers(2))                   # 前の軸
    sf = float(rng.choice([-1, 1]))            # 前の向き
    sl = float(rng.choice([-1, 1]))            # 横の向き
    v = float(rng.uniform(0.08, a.amp_max))
    w = float(rng.uniform(0.08, a.amp_max))

    def c(front, lateral):
        x = np.zeros(2)
        x[f] = sf * front
        x[1 - f] = sl * lateral
        return x
    U = lambda lo, hi: float(rng.uniform(lo, hi))  # noqa: E731
    if kind == "avoid":
        return (rows(c(v, 0), U(1.5, 3)) + rows(c(U(0.02, 0.06), w), U(1, 2)) + rows(c(v, 0), U(1, 2))
                + rows(c(0, 0), 1.0))
    if kind == "brake":
        return (rows(c(v, 0), U(1.5, 3)) + rows(c(0.6 * v, 0), U(0.3, 0.6)) + rows(c(0.3 * v, 0), U(0.3, 0.6))
                + rows(c(0, 0), 1.5))
    if kind == "stop":
        return rows(c(v, 0), U(1.5, 3)) + rows(c(0, 0), 2.0)
    if kind == "diagonal":
        return rows(c(v, w), U(1.5, 3)) + rows(c(0, 0), 1.0)
    if kind == "sidestep":
        return rows(c(0, w), U(0.6, 1.2)) + rows(c(0, 0), 1.5)
    if kind == "ramp":
        nr = n_of(U(0.5, 2.0))
        return (rows(c(v, 0), U(1.5, 3)) + [c(v * (1 - (j + 1) / nr), 0) for j in range(nr)]
                + rows(c(0, 0), 1.5))
    if kind == "curve":
        nr = n_of(U(1.0, 2.0))
        return (rows(c(v, 0), U(1, 2)) + [c(v, w * (j + 1) / nr) for j in range(nr)]
                + rows(c(v, w), U(0.5, 1)) + rows(c(0, 0), 1.0))
    raise ValueError(kind)


def fits(plant, block, a):
    p = copy.deepcopy(plant)
    worst = 0.0
    for r in block + [np.zeros(2)] * n_of(3.0):
        q, _ = p.step(r)
        worst = max(worst, float(np.max(np.abs(q))))
    return worst <= a.box


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--duration", type=float, default=170.0, help="[s]（電池 1 本で約 4 分）")
    ap.add_argument("--amp-max", type=float, default=0.15)
    ap.add_argument("--p-zero", type=float, default=0.15)
    ap.add_argument("--p-small", type=float, default=0.15)
    ap.add_argument("--t-min", type=float, default=0.05, help="区間の最短 [s]（制御の周期）")
    ap.add_argument("--short-hold", type=float, default=0.4, help="これより短い区間は前の値から小さく変える [s]")
    ap.add_argument("--small-step", type=float, default=0.03, help="短い区間の変化の上限（スティック）")
    ap.add_argument("--t-max", type=float, default=5.0)
    ap.add_argument("--block-len", type=float, default=6.0, help="ランダムなブロックの長さ [s]")
    ap.add_argument("--p-maneuver", type=float, default=0.5, help="ブロックが動作の型になる確率")
    ap.add_argument("--box", type=float, default=0.4, help="予測の位置を収める範囲（各軸，中央から）[m]")
    ap.add_argument("--out", default="")
    ap.add_argument("--fig", default="")
    a = ap.parse_args()
    N = int(round(a.duration / DT))
    rng = np.random.default_rng(a.seed)
    plant = Plant()
    cmd, pos, vel, blocks = [], [], [], []
    names = ["avoid", "brake", "stop", "diagonal", "sidestep", "ramp", "curve"]
    while len(cmd) < N:
        chosen = None
        for _ in range(60):
            kind = names[int(rng.integers(len(names)))] if rng.random() < a.p_maneuver else "random"
            last = cmd[-1] if cmd else np.zeros(2)
            blk = random_block(rng, a, last) if kind == "random" else maneuver_block(rng, a, kind)
            if fits(plant, blk, a):
                chosen = (kind, blk)
                break
        if chosen is None:
            chosen = ("zero", rows(np.zeros(2), 1.0))
        kind, blk = chosen
        blk = blk[:N - len(cmd)]
        blocks.append((len(cmd) * DT, KINDS[kind], len(blk) * DT))
        for r in blk:
            q, v = plant.step(r)
            cmd.append(r); pos.append(q); vel.append(v)
    cmd, pos, vel, blocks = np.array(cmd), np.array(pos), np.array(vel), np.array(blocks)
    share = {k: round(float(blocks[blocks[:, 1] == v_, 2].sum() / a.duration), 2) for k, v_ in KINDS.items()}
    print(f"seed {a.seed}: {a.duration:.0f} s, blocks {len(blocks)}, time share {share}, "
          f"mean |cmd| x {np.abs(cmd[:, 0]).mean():.3f} y {np.abs(cmd[:, 1]).mean():.3f}, "
          f"predicted max |pos| {np.abs(pos).max():.2f} m, max |vel| {np.abs(vel).max():.3f} m/s")
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        np.savez(a.out, cmd=cmd, pred_pos=pos, pred_vel=vel, blocks=blocks, dt=DT, params=str(vars(a)))
        print("saved", a.out)
    if a.fig:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        t = np.arange(len(cmd)) * DT
        shade = {1: "#fde2c8", 2: "#e3d7f5", 3: "#f9d0d0", 4: "#d4ecd9", 5: "#d6e6f7", 6: "#f3e3b5", 7: "#e0e0e0"}
        fig, axs = plt.subplots(3, 1, figsize=(11, 7.4), gridspec_kw=dict(height_ratios=[1, 1, 1.2]))
        for i, (nm, col) in enumerate((("x", "#257de0"), ("y", "#f47230"))):
            for t0, k, L in blocks:
                if int(k) in shade:
                    axs[i].axvspan(t0, t0 + L, color=shade[int(k)], lw=0)
            axs[i].step(t, cmd[:, i], where="post", color="#6b6b6b", lw=1, label=f"stick {nm}")
            axs[i].plot(t, vel[:, i], color=col, lw=1.3, label=f"predicted velocity {nm} (Tello ARX)")
            axs[i].plot(t, pos[:, i], color=col, lw=0.9, ls=":", label=f"predicted position {nm} [m]")
            for s_ in (1, -1):
                axs[i].axhline(s_ * a.box, color="#d03b3b", lw=0.8, ls="--")
            axs[i].legend(fontsize=7, frameon=False, ncol=3, loc="upper left")
            axs[i].grid(True, color="#e6e6e6", lw=0.6)
            axs[i].set_xlim(0, t[-1])
        axs[1].set_xlabel("time [s]   (shading: orange avoid, purple brake, red stop, green diagonal, "
                          "blue sidestep, yellow ramp, gray curve, none random)", fontsize=8)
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
