#!/usr/bin/env python3
"""Tello の速度応答を実機ログから同定する（2026-12-03）。step_response.py のログ（12/02）を使う。

モデル（機体の軸ごと．x と y で同じ係数，軸の間の干渉は入れない）：
    v_{k+1} = sum_{i<na} a_i v_{k-i} + sum_{j<nb} b_j u_{k-j}        （20 Hz，dt = 0.05 s）
  u はスティック（正規化），v は mocap の速度 [m/s]（前後 0.05 s の生の位置の直線の傾き）．
  スティック 0 のときは Tello の位置保持が効いて止まり方が違うので，係数を2組持つ：
    「m ステップ前の指令 u_{k-m} が 0」なら 0 用の係数，それ以外は通常の係数．
  一次遅れのような形は決め打ちしない．na・nb・m はデータで選ぶ：
    学習に使わないログ（--val）を，初めの速度だけ与えて自由に回したとき（モデルの出力を次の入力に戻す）の
    速度の誤差（RMSE）が最小になる組を選ぶ．
使うのはスティック --amp の区間（加速・反転・往復）と，その後の指令 0，その前の戻る区間の終わり 1 s．

  python identify_tello_arx.py --train a.npz b.npz c.npz --val d.npz --out tello_arx_20261202.json --fig arx_val.png
"""
import argparse
import json

import numpy as np

GOTO, STEP, ZERO, REV, SWEEP = 0, 1, 2, 3, 4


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


def sequences(path, amp, z_min=0.5):
    """連続した (u, v) の列（機体の軸ごと）のリスト．"""
    z = np.load(path, allow_pickle=True)
    pt, P = z["pose_t"], z["pose"]
    V = velocity(pt, P)
    y0 = float(z["yaw0"])
    R = np.array([[np.cos(y0), -np.sin(y0)], [np.sin(y0), np.cos(y0)]])
    tp, seg, ST, cmd = z["t_pub"], z["seg"], z["seg_table"], z["cmd"]
    Vb = np.c_[np.interp(tp, pt, V[:, 0]), np.interp(tp, pt, V[:, 1])] @ R      # world -> body
    Zt = np.interp(tp, pt, P[:, 2])
    out = []
    segs = list(np.unique(seg))
    for s in segs:
        k = ST[s]
        kind, ax, A = int(k[0]), int(k[1]), round(float(k[3]), 2)
        if kind not in (STEP, SWEEP) or A != amp:
            continue
        if kind == STEP and (s == 0 or int(ST[s - 1][0]) != GOTO):
            continue                      # 静止から始まるものだけ（反転は後ろにつながる）
        e = s
        while e + 1 in segs and int(ST[e + 1][0]) in (REV, ZERO, SWEEP) and \
                round(float(ST[e + 1][3]), 2) in (amp, 0.0):
            e += 1
            if int(ST[e][0]) == ZERO:
                break
        idx = np.where((seg >= s) & (seg <= e))[0]
        pre = np.where((seg == s - 1) & (tp >= tp[idx[0]] - 1.0))[0]
        idx = np.r_[pre, idx]
        if Zt[idx].min() < z_min or np.isnan(Vb[idx, ax]).any():
            continue
        out.append(dict(u=cmd[idx, ax].astype(float), v=Vb[idx, ax], name=f"{path.split('/')[-1]}:{s}"))
    return out


def regress(seqs, na, nb, m):
    X, Y, Z = [], [], []
    p = max(na, nb, m + 1)
    for q in seqs:
        u, v = q["u"], q["v"]
        for k in range(p - 1, len(u) - 1):
            X.append(np.r_[v[k - np.arange(na)], u[k - np.arange(nb)]])
            Y.append(v[k + 1])
            Z.append(abs(u[k - m]) < 1e-6)
    return np.array(X), np.array(Y), np.array(Z)


def fit(seqs, na, nb, m, lam=1e-6):
    X, Y, Z = regress(seqs, na, nb, m)
    th = {}
    for key, msk in (("move", ~Z), ("zero", Z)):
        A = X[msk]
        th[key] = np.linalg.solve(A.T @ A + lam * np.eye(A.shape[1]), A.T @ Y[msk])
    return th


def simulate(th, na, nb, m, u, v0):
    """初めの p 個の速度だけ実測を与えて自由に回す．"""
    p = max(na, nb, m + 1)
    v = np.zeros(len(u))
    v[:p] = v0[:p]
    for k in range(p - 1, len(u) - 1):
        c = th["zero"] if abs(u[k - m]) < 1e-6 else th["move"]
        v[k + 1] = c @ np.r_[v[k - np.arange(na)], u[k - np.arange(nb)]]
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--train", nargs="+", required=True)
    ap.add_argument("--val", nargs="+", required=True)
    ap.add_argument("--amp", type=float, default=0.15)
    ap.add_argument("--out", default="tello_arx_20261202.json")
    ap.add_argument("--fig", default="")
    ap.add_argument("--na-max", type=int, default=6)
    ap.add_argument("--nb-max", type=int, default=24)
    a = ap.parse_args()
    tr = sum((sequences(p, a.amp) for p in a.train), [])
    va = sum((sequences(p, a.amp) for p in a.val), [])
    print(f"sequences: train {len(tr)} ({sum(len(q['u']) for q in tr)} steps), "
          f"val {len(va)} ({sum(len(q['u']) for q in va)} steps)")
    best = None
    table = []
    for na in range(1, a.na_max + 1):
        for nb in range(1, a.nb_max + 1):
            for m in (0, 2, 4, 6):
                th = fit(tr, na, nb, m)
                stable = all(np.all(np.abs(np.roots(np.r_[1, -th[k][:na]])) < 1) for k in th)
                if not stable:
                    continue
                err = np.concatenate([simulate(th, na, nb, m, q["u"], q["v"]) - q["v"] for q in va])
                rmse = float(np.sqrt(np.mean(err ** 2)))
                table.append((rmse, na, nb, m))
                if best is None or rmse < best[0]:
                    best = (rmse, na, nb, m, th)
    table.sort()
    print("best 8 (val free-run RMSE [m/s], na, nb, m):")
    for r in table[:8]:
        print(f"  {r[0]:.4f}  na={r[1]} nb={r[2]} m={r[3]}")
    rmse, na, nb, m, th = best
    # 選んだ次数で学習＋検証の全部を使って最終の係数
    th = fit(tr + va, na, nb, m)
    err_tr = np.concatenate([simulate(th, na, nb, m, q["u"], q["v"]) - q["v"] for q in tr])
    for key in th:
        c = th[key]
        dc = c[na:].sum() / (1 - c[:na].sum())
        print(f"{key}: a={np.round(c[:na], 4).tolist()} b={np.round(c[na:], 4).tolist()}  "
              f"DC gain (v/u at rest) {dc:.3f}  poles {np.round(np.abs(np.roots(np.r_[1, -c[:na]])), 3).tolist()}")
    res = dict(dt=0.05, na=na, nb=nb, m=m, amp=a.amp, theta={k: th[k].tolist() for k in th},
               val_rmse=round(rmse, 4), fit_rmse_all=round(float(np.sqrt(np.mean(err_tr ** 2))), 4),
               train=[p.split('/')[-1].split('\\')[-1] for p in a.train],
               val=[p.split('/')[-1].split('\\')[-1] for p in a.val],
               note="v_{k+1} = a . [v_k..v_{k-na+1}] + b . [u_k..u_{k-nb+1}]; 'zero' if u_{k-m} == 0. "
                    "Identified from stick 0.15 only; per body axis, no x-y coupling.")
    json.dump(res, open(a.out, "w"), indent=1)
    print("saved", a.out, " val RMSE", round(rmse, 4))
    if a.fig:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        n = min(len(va), 8)
        fig, axs = plt.subplots(n, 1, figsize=(7, 1.5 * n), sharex=False)
        th_tr = fit(tr, na, nb, m)
        for axk, q in zip(np.atleast_1d(axs), va[:n]):
            t = np.arange(len(q["u"])) * 0.05
            axk.step(t, q["u"], where="post", color="#6b6b6b", lw=1, label="stick")
            axk.plot(t, q["v"], color="#1a1a1a", lw=1.4, label="measured v")
            axk.plot(t, simulate(th_tr, na, nb, m, q["u"], q["v"]), color="#257de0", lw=1.4, ls="--",
                     label="model (free run, not trained on this log)")
            axk.set_title(q["name"], fontsize=7, loc="left")
            axk.tick_params(labelsize=7)
            axk.grid(True, color="#e6e6e6", lw=0.6)
        np.atleast_1d(axs)[0].legend(fontsize=6.5, frameon=False, ncol=3, loc="upper right")
        np.atleast_1d(axs)[-1].set_xlabel("time [s]", fontsize=8)
        fig.tight_layout()
        fig.savefig(a.fig, dpi=150)
        print("fig", a.fig)


if __name__ == "__main__":
    main()
