# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""実機トラッキング検証：同一指令 u(t) を「nominal」と「CVAE補正」で流して実測比較。

オフラインの pred_vs_correction 図（緑 u+E[d] / オレンジ u-E[d] は“計算値”）を、
**実機の実測値**で置き換えるための実験ノード。狙いは次の対比:

    Run A (nominal)  : /cmd_vel に u(t) をそのまま流す
                       → 実測 meas_A = u + d_A         （指令からズレる）
    Run B (corrected): /cmd_vel に u(t) - E[d] を流す（CVAEをライブ推論）
                       → 実測 meas_B = (u - E[d]) + d_B ≈ u   （desired に乗る）

2回とも **まったく同じ指令列 u(t)** を流すのが肝。人間操縦は再現不能なので、
**中心復帰型のステップ列をスクリプト生成**して開ループ再生する（各軸 +A→-A で
正味変位≈0、エリア内に留まりやすい）。yaw は 2D モデルに合わせ常に 0。

────────────────────────────────────────────────────────────────────────────
安全（実機直行なので必須）
  ■ Space / x キー … 即時 e-stop（/cmd_vel をゼロ＋ land 送信＋記録停止＆保存）
  ■ Ctrl-C          … 同上（安全停止して保存）
  ■ ジオフェンス     … |px|,|py| が --bound[m] を超えたら自動 e-stop
  ■ 開始前に離陸済み・人が着陸フォロー可能な状態で回すこと。

I/O（tello_state / shield_filter_node と同規約）
  sub : /tello/pose (geometry_msgs/PoseStamped)  world, Z-up, m/rad
  pub : /cmd_vel     (geometry_msgs/Twist)        body 正規化 [-1,1]
  srv : /tello_action (tello_msgs/TelloAction)    e-stop 時に "land"

使い方
  1) インフラ + 離陸（別端末）:
       ros2 launch tello_bringup bringup_real.launch.py rigid_body_id:=1 drone_ip:=...
       ros2 run tello_teleop keyboard_teleop      # T で離陸させておく
  2) nominal ラン:
       ros2 run tello_experiments replay_experiment --mode nominal
  3) corrected ラン（同じ指令列を CVAE 補正して再送）:
       ros2 run tello_experiments replay_experiment --mode corrected
  4) 2つを重ねて作図:
       python drone/analysis/plot_replay_compare.py \\
            --nominal <A>.npz --corrected <B>.npz

出力 .npz（片ラン分）のキー
  t        (N,)   ラン内経過時間[s]（pose stamp 実測）
  u_des    (N,2)  desired world 速度 [vx,vy]（両ランで同一の指令）
  u_sent   (N,2)  実際に送った world 速度（nominal は u_des, corrected は u_des-E[d]）
  meas     (N,2)  実測 world 速度 Δx/Δt
  Ed       (N,2)  そのステップで使った E[d]（nominal は 0）
  pos      (N,2)  記録時の位置
  mode     str    "nominal" / "corrected"
"""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import termios
import threading
import time
import tty
from collections import deque
from datetime import datetime

import numpy as np


def yaw_from_quat(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


# =============================================================================
# 指令列の生成：中心復帰型ステップ（各軸 +A→-A で正味変位≈0）
# =============================================================================
def build_step_commands(rate_hz: float, amp: float = 0.25,
                        t_on: float = 2.0, t_rest: float = 1.0):
    """body 正規化指令列 (M,2)=[vx,vy] を返す。各セグメントは (vx,vy,duration)。

    +A→-A の対で正味変位を打ち消し、エリア内に留まる。振幅 amp は正規化スティック
    （full=1.0）。amp=0.25, max_vxy=1.0 なら 0.25 m/s 相当で学習データ域に一致。
    """
    segs = [
        (0.0, 0.0, t_rest),
        (+amp, 0.0, t_on), (-amp, 0.0, t_on), (0.0, 0.0, t_rest),   # x 往復
        (0.0, +amp, t_on), (0.0, -amp, t_on), (0.0, 0.0, t_rest),   # y 往復
        (+amp, +amp, t_on), (-amp, -amp, t_on), (0.0, 0.0, t_rest), # 斜め往復
        (+amp, -amp, t_on), (-amp, +amp, t_on), (0.0, 0.0, t_rest), # 逆斜め
    ]
    dt = 1.0 / rate_hz
    cmds = []
    for vx, vy, dur in segs:
        for _ in range(max(1, int(round(dur / dt)))):
            cmds.append((vx, vy))
    return np.array(cmds, dtype=float)


# =============================================================================
# 非ブロッキングのキー入力（e-stop 用）
# =============================================================================
class KeyPoller:
    """端末を raw にして 1 文字ずつ拾う。background thread から self.key を更新。"""

    def __init__(self):
        self._fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(self._fd)
        self.key = ""
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        tty.setraw(self._fd)
        self._t.start()

    def _loop(self):
        while self._run:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r:
                self.key = sys.stdin.read(1)

    def pop(self) -> str:
        k, self.key = self.key, ""
        return k

    def stop(self):
        self._run = False
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)


# =============================================================================
# 実験ノード
# =============================================================================
class ReplayExperiment:
    def __init__(self, args):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from geometry_msgs.msg import PoseStamped, Twist

        self._rclpy = rclpy
        self.args = args
        self.rate_hz = args.rate
        self.dt = 1.0 / args.rate
        self.max_vxy = args.max_vxy
        self.bound = args.bound
        self.mode = args.mode
        self.context_len = args.context_len

        self._lock = threading.Lock()
        self._pose = None  # (stamp, px, py, yaw)

        rclpy.init()
        self.node = rclpy.create_node("replay_experiment")
        self.cmd_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.node.create_subscription(PoseStamped, "/tello/pose", self._on_pose, 10)
        self._Twist = Twist

        # 離着陸サービス（e-stop 時 land）。無ければ land 無効でゼロ指令のみ。
        self.action_client = None
        try:
            from tello_msgs.srv import TelloAction
            self.action_client = self.node.create_client(TelloAction, "/tello_action")
            self._TelloAction = TelloAction
        except Exception:
            self.node.get_logger().warn("tello_msgs 無し：e-stop は /cmd_vel ゼロのみ（land 不可）")

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()

        # CVAE（corrected のときだけロード）
        self.cvae = None
        if self.mode == "corrected":
            self._load_cvae(args)

        # 文脈バッファ（直近 context_len の (pos, u_des_world)）
        self.ctx_x = deque([np.zeros(2)] * self.context_len, maxlen=self.context_len)
        self.ctx_u = deque([np.zeros(2)] * self.context_len, maxlen=self.context_len)

        # 記録
        self.rec_t, self.rec_udes, self.rec_usent = [], [], []
        self.rec_meas, self.rec_Ed, self.rec_pos = [], [], []
        self.estopped = False

    # ---- CVAE ----
    def _load_cvae(self, args):
        import torch
        shield_path = os.path.expanduser(args.shield_path)
        if shield_path not in sys.path:
            sys.path.insert(0, shield_path)
        from shield.cvae import CVAE
        self._torch = torch
        self.cvae = CVAE(d_dim=2, state_dim=2, action_dim=2,
                         context_len=self.context_len, latent_dim=3, hidden=64)
        self.cvae.load_state_dict(torch.load(
            os.path.expanduser(args.cvae_path), map_location="cpu"))
        self.cvae.eval()
        self.n_samples = args.n_samples

    def _predict_Ed(self):
        xs = np.array(self.ctx_x, dtype=np.float32)
        us = np.array(self.ctx_u, dtype=np.float32)
        mean, _ = self.cvae.predict(xs, us, n_samples=self.n_samples)
        return np.asarray(mean, dtype=float)

    # ---- ROS callbacks / helpers ----
    def _on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._lock:
            self._pose = (stamp, p.x, p.y, yaw)

    def get_pose(self):
        with self._lock:
            return None if self._pose is None else tuple(self._pose)

    def _body_to_world(self, bvx_n, bvy_n, yaw):
        bvx, bvy = bvx_n * self.max_vxy, bvy_n * self.max_vxy
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([c * bvx - s * bvy, s * bvx + c * bvy])

    def _world_to_body(self, ux, uy, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        bvx = c * ux + s * uy
        bvy = -s * ux + c * uy
        return (float(np.clip(bvx / self.max_vxy, -1.0, 1.0)),
                float(np.clip(bvy / self.max_vxy, -1.0, 1.0)))

    def _publish_body(self, bvx, bvy):
        out = self._Twist()
        out.linear.x, out.linear.y = float(bvx), float(bvy)
        out.angular.z = 0.0
        self.cmd_pub.publish(out)

    def _send_land(self):
        if self.action_client is None:
            return
        if not self.action_client.service_is_ready():
            self.node.get_logger().warn("/tello_action 未準備：land を送れない")
            return
        req = self._TelloAction.Request()
        req.cmd = "land"
        self.action_client.call_async(req)

    def estop(self, reason: str):
        if self.estopped:
            return
        self.estopped = True
        self._publish_body(0.0, 0.0)   # 即ホバリング
        self.node.get_logger().warn(f"[E-STOP] {reason} → cmd=0 + land")
        self._send_land()
        for _ in range(5):             # ゼロを数回念押し
            self._publish_body(0.0, 0.0)
            time.sleep(0.02)

    # ---- 本体ループ ----
    def run(self):
        cmds = build_step_commands(self.rate_hz, amp=self.args.amp,
                                  t_on=self.args.t_on, t_rest=self.args.t_rest)
        M = len(cmds)
        print(f"[replay] mode={self.mode}  指令列 {M} step ≈ {M*self.dt:.1f}s  "
              f"rate={self.rate_hz}Hz amp={self.args.amp} bound=±{self.bound}m")
        print("[replay] Space/x=緊急停止  Ctrl-C=停止。pose 待機中…")

        # pose 待ち
        t0 = time.perf_counter()
        while self.get_pose() is None and time.perf_counter() - t0 < 10.0:
            time.sleep(0.05)
        if self.get_pose() is None:
            print("[replay] pose 未受信で中止（mocap/pose_bridge は動いてる？）")
            return

        keys = KeyPoller()
        keys.start()
        prev = None  # (stamp, px, py)
        t_start = None
        next_t = time.perf_counter()
        try:
            for k in range(M):
                key = keys.pop().lower()
                if key in (" ", "x"):
                    self.estop("キー入力"); break

                pose = self.get_pose()
                stamp, px, py, yaw = pose

                # ジオフェンス
                if abs(px) > self.bound or abs(py) > self.bound:
                    self.estop(f"ジオフェンス外 (px={px:+.2f}, py={py:+.2f})"); break

                # desired world 速度（両ラン共通）
                u_des = self._body_to_world(cmds[k, 0], cmds[k, 1], yaw)

                # 送る指令：corrected は u - E[d]
                Ed = np.zeros(2)
                if self.mode == "corrected":
                    Ed = self._predict_Ed()
                u_sent = u_des - Ed
                bvx, bvy = self._world_to_body(u_sent[0], u_sent[1], yaw)
                self._publish_body(bvx, bvy)

                # 実測速度（pose 差分）。新 pose のときだけ記録
                if prev is not None and stamp > prev[0]:
                    dts = stamp - prev[0]
                    meas = np.array([(px - prev[1]) / dts, (py - prev[2]) / dts])
                    if t_start is None:
                        t_start = prev[0]
                    self.rec_t.append(stamp - t_start)
                    self.rec_udes.append(u_des.copy())
                    self.rec_usent.append(u_sent.copy())
                    self.rec_meas.append(meas)
                    self.rec_Ed.append(Ed.copy())
                    self.rec_pos.append(np.array([px, py]))
                prev = (stamp, px, py)

                # 文脈更新（★desired の生指令 world を保存：学習と整合）
                self.ctx_x.append(np.array([px, py]))
                self.ctx_u.append(u_des.copy())

                next_t += self.dt
                sl = next_t - time.perf_counter()
                if sl > 0:
                    time.sleep(sl)
            else:
                # 指令列を撃ち切ったら安全にホバリング→着陸
                self._publish_body(0.0, 0.0)
                print("[replay] 指令列 完了 → land")
                self._send_land()
        except KeyboardInterrupt:
            self.estop("Ctrl-C")
        finally:
            keys.stop()

    def save(self):
        if not self.rec_t:
            print("[replay] 記録 0 件。保存しない。")
            return None
        out = self.args.out
        if out is None:
            now = datetime.now()
            d = os.path.join(self.args.log_dir, now.strftime("%Y-%m-%d"))
            os.makedirs(d, exist_ok=True)
            out = os.path.join(d, f"{now.strftime('%H%M%S')}_replay_{self.mode}.npz")
        else:
            os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
        np.savez(
            out,
            t=np.array(self.rec_t),
            u_des=np.array(self.rec_udes),
            u_sent=np.array(self.rec_usent),
            meas=np.array(self.rec_meas),
            Ed=np.array(self.rec_Ed),
            pos=np.array(self.rec_pos),
            mode=self.mode,
        )
        err = np.abs(np.array(self.rec_meas) - np.array(self.rec_udes)).mean()
        print(f"[replay] 保存: {out}  (N={len(self.rec_t)})  "
              f"mean|meas-u_des|={err:.4f} m/s")
        return out

    def shutdown(self):
        try:
            self._publish_body(0.0, 0.0)
        except Exception:
            pass
        self._executor.shutdown()
        self.node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="実機トラッキング検証（nominal / corrected 再生）")
    p.add_argument("--mode", choices=["nominal", "corrected"], required=True)
    p.add_argument("--out", default=None, help="出力 .npz（未指定なら log 配下に自動命名）")
    p.add_argument("--log-dir", default="log/replay")
    p.add_argument("--rate", type=float, default=20.0)
    p.add_argument("--max-vxy", type=float, default=1.0, help="full stick の m/s（正規化解除）")
    p.add_argument("--amp", type=float, default=0.25, help="ステップ振幅（正規化スティック）")
    p.add_argument("--t-on", type=float, default=2.0, help="各ステップの保持秒")
    p.add_argument("--t-rest", type=float, default=1.0, help="ステップ間の静止秒")
    p.add_argument("--bound", type=float, default=1.0, help="ジオフェンス半辺[m]（|px|,|py|上限）")
    p.add_argument("--context-len", type=int, default=4)
    p.add_argument("--n-samples", type=int, default=200)
    p.add_argument("--shield-path", default="~/202605_SHIELD/shield_reproduction")
    p.add_argument("--cvae-path",
                   default="~/202605_SHIELD/shield_reproduction/models/cvae_real.pth")
    args = p.parse_args(argv)

    exp = ReplayExperiment(args)
    try:
        exp.run()
    finally:
        exp.save()
        exp.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
