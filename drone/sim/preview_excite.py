#!/usr/bin/env python3
"""excite_random.py（学習データ用のランダムなステップ列）を機体モデルに入れて，動画にする（2026-12-03）。

ROS も Isaac Sim も使わない．入力の決め方は excite_random.Schedule をそのまま使う（囲いに収める
処理も同じ）．機体は plant_models.py から --model で選ぶ：
  tello_arx    12/02 の Tello の実機ログから同定したモデル
  crazyflie    Crazyflie 2.x の物理＋標準ファームの速度 PID（スティックを速度の目標として入れる）
  first_order  tello_sim のプリセット iseita_2026_12（むだ時間 + 一次遅れ）

  python preview_excite.py --model tello_arx --seconds 10 --out preview_tello_arx.mp4
  python preview_excite.py --model crazyflie --seconds 10 --out preview_crazyflie.mp4
左：上から見た位置（灰色の矢印 = スティック，色の矢印 = 実際の速度．長さは同じ縮尺），
右：x・y それぞれのスティックと速度．
"""
import argparse
import importlib.util
import os
import sys
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from plant_models import MODELS  # noqa: E402


def load_excite_random():
    """ROS が無くても excite_random を読めるようにスタブを入れる．"""
    for name in ("rclpy", "rclpy.node", "geometry_msgs", "geometry_msgs.msg"):
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules["rclpy.node"].Node = object
    sys.modules["geometry_msgs.msg"].Twist = object
    sys.modules["geometry_msgs.msg"].PoseStamped = object
    p = os.path.join(HERE, "..", "ros2_ws", "src", "tello_experiments", "tello_experiments", "excite_random.py")
    spec = importlib.util.spec_from_file_location("excite_random", p)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def run(model, seconds, seed, er_args, dt=0.05):
    er = load_excite_random()
    a = er.build_parser().parse_args(er_args)
    a.seed = seed
    sched = [er.Schedule(a, seed * 2 + i) for i in range(2)]
    plant = MODELS[model](dt=dt)
    n = int(round(seconds / dt))
    T = np.arange(n + 1) * dt
    P = np.zeros((n + 1, 2)); V = np.zeros((n + 1, 2)); U = np.zeros((n + 1, 2))
    t0 = [-1e9, -1e9]
    for k in range(n):
        for i, s in enumerate(sched):
            if T[k] - t0[i] >= s.T - 1e-9:
                s.next_segment(float(P[k, i]), float(V[k, i]))
                t0[i] = T[k]
        U[k] = [s.c for s in sched]
        V[k + 1] = plant.step(U[k])
        P[k + 1] = P[k] + dt * 0.5 * (V[k] + V[k + 1])
    U[n] = U[n - 1]
    return dict(T=T, P=P, V=V, U=U, name=plant.name, fence=a.fence, box=a.box)


def render(r, out, fps=20, title_model=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, PillowWriter
    INK, INK2, GRID, CX, CY, CV = "#1a1a1a", "#6b6b6b", "#e6e6e6", "#257de0", "#f47230", "#2a9d5b"
    T, P, V, U = r["T"], r["P"], r["V"], r["U"]
    fig = plt.figure(figsize=(11, 5.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.35])
    axm = fig.add_subplot(gs[:, 0])
    axs = [fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])]
    fig.suptitle(r["name"], fontsize=10, color=INK, x=0.02, ha="left")
    for ax in [axm] + axs:
        ax.grid(True, color=GRID, lw=0.6)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.tick_params(labelsize=8, colors=INK2)
    th = np.linspace(0, 2 * np.pi, 200)
    axm.plot(r["fence"] * np.cos(th), r["fence"] * np.sin(th), "--", color="#d03b3b", lw=1, label="fence")
    b = r["box"]
    axm.plot([-b, b, b, -b, -b], [-b, -b, b, b, -b], ":", color=INK2, lw=1, label="planning box")
    lim = r["fence"] + 0.08
    axm.set_xlim(-lim, lim); axm.set_ylim(-lim, lim); axm.set_aspect("equal")
    axm.set_xlabel("x [m]", fontsize=8); axm.set_ylabel("y [m]", fontsize=8)
    trail, = axm.plot([], [], color=INK, lw=0.8, alpha=0.6)
    arm = 0.045
    body = [axm.plot([], [], color=INK, lw=2)[0] for _ in range(2)]
    rotors = [plt.Circle((0, 0), 0.022, fc="white", ec=INK, lw=1.2) for _ in range(4)]
    for c in rotors:
        axm.add_patch(c)
    SC = 2.5                                         # 矢印の縮尺 [m per (m/s or stick)]
    q_cmd = axm.quiver([0], [0], [0], [0], color=INK2, angles="xy", scale_units="xy", scale=1 / SC,
                       width=0.008, label="stick (x2.5)")
    q_vel = axm.quiver([0], [0], [0], [0], color=CV, angles="xy", scale_units="xy", scale=1 / SC,
                       width=0.008, label="velocity (x2.5)")
    axm.legend(fontsize=7, frameon=False, loc="upper left")
    tt = axm.text(0.98, 0.02, "", transform=axm.transAxes, ha="right", fontsize=9, color=INK)
    cursors = []
    for ax, i, c, nm in ((axs[0], 0, CX, "x"), (axs[1], 1, CY, "y")):
        ax.step(T, U[:, i], where="post", color=INK2, lw=1.2, label=f"stick {nm}")
        ax.plot(T, V[:, i], color=c, lw=1.8, label=f"velocity {nm} [m/s]")
        ax.set_xlim(T[0], T[-1])
        m = max(0.2, np.abs(np.r_[U[:, i], V[:, i]]).max() * 1.15)
        ax.set_ylim(-m, m)
        ax.legend(fontsize=7, frameon=False, loc="upper left", ncol=2)
        cursors.append(ax.axvline(0, color=INK, lw=1))
    axs[1].set_xlabel("time [s]", fontsize=8)
    fig.tight_layout()

    def draw(k):
        x, y = P[k]
        trail.set_data(P[:k + 1, 0], P[:k + 1, 1])
        d = arm / np.sqrt(2)
        pts = [((x - d, x + d), (y - d, y + d)), ((x - d, x + d), (y + d, y - d))]
        for ln, (xs, ys) in zip(body, pts):
            ln.set_data(xs, ys)
        for c, (sx, sy) in zip(rotors, ((1, 1), (1, -1), (-1, 1), (-1, -1))):
            c.center = (x + sx * d, y + sy * d)
        q_cmd.set_offsets([[x, y]]); q_cmd.set_UVC([U[k, 0]], [U[k, 1]])
        q_vel.set_offsets([[x, y]]); q_vel.set_UVC([V[k, 0]], [V[k, 1]])
        tt.set_text(f"t = {T[k]:4.1f} s")
        for cu in cursors:
            cu.set_xdata([T[k], T[k]])

    step = max(1, int(round(1 / (fps * (T[1] - T[0])))))
    try:
        writer = FFMpegWriter(fps=fps, bitrate=2400)
        ext_ok = out.endswith(".mp4")
    except Exception:            # noqa: BLE001
        ext_ok = False
    if not ext_ok:
        writer = PillowWriter(fps=fps)
    with writer.saving(fig, out, dpi=110):
        for k in range(0, len(T), step):
            draw(k)
            writer.grab_frame()
    plt.close(fig)
    print("video", os.path.abspath(out))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", choices=list(MODELS), default="tello_arx")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="")
    ap.add_argument("--fps", type=int, default=20)
    a, rest = ap.parse_known_args()        # 残りは excite_random の引数（例 --gentle は使えない．--amp-max など）
    r = run(a.model, a.seconds, a.seed, rest)
    print(f"{a.model}: max |p| {np.abs(r['P']).max():.2f} m, max |v| {np.abs(r['V']).max():.3f} m/s")
    render(r, a.out or f"preview_{a.model}.mp4", fps=a.fps)


if __name__ == "__main__":
    main()
