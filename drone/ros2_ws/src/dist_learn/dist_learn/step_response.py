# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""速度指令（rc のスティック）のステップ応答を測る計測スクリプト（単機，2026-12-02）。

目的：(1) むだ時間・時定数・ゲイン（スティック → 定常の速度）を，加速・停止・反転のそれぞれで測る．
(2) CVAE を学習し直すデータにする（ブレーキ・切り替えの場面を含む）．
指令は**スティックの値そのもの**（/cmd_vel の正規化値，rc = 100 × 値）を流す．m/s への換算はしない．

離着陸と高さは keyboard_teleop（/cmd_vel_nom にリマップ）で行い，この端末で Enter を押すと
決まった順番の動きを自動で流す．その間の指令（送った時刻つき）と mocap の生の位置（全フレーム）を記録する．

    keyboard_teleop ──/cmd_vel_nom──▶ step_response ──/cmd_vel──▶ tello_driver（または tello_sim）
                       /tello/pose ──────┘

■ 自動で流す動き（既定）
  スティック A = 0.15, 0.30, 0.45（rc = 15, 30, 45）× 機体座標の x, y × 向き +, − × --reps 回．1回は
    [戻る]   開始点（中央から −向きに --offset m）へ位置制御で戻り，止まるまで待つ
    [加速]   +A を T_on 秒
    [停止]   0 を --t-stop 秒（位置の保持はしない．指令 0 で機体がどう止まるか）
    [戻る]
    [加速]   +A を T_on 秒
    [反転]   −A を T_on 秒（0 を挟まずに切り替える）
    [停止]   0 を --t-stop 秒
  T_on は移動が --budget m に収まるよう  T_on = budget / (g_plan A max_vxy) − tau_plan  とし，
  [--t-min, --t-max] に収める．g_plan = 1.5（10/15 の大きいほうのゲイン）で見積もるので安全側．
  既定では A = 0.15: 3.0 s（上限）, 0.30: 1.5 s, 0.45: 0.8 s（下限）．時定数 0.7 s・むだ時間 0.2 s なら，
  加速の終わりに定常の速度の 98 %・85 %・58 % に届く見込み．**A = 0.45 は定常に届かない**．
  ゲイン（定常の速度）は主に A = 0.15・0.30 から読む．模擬（一次遅れ，g = 1.0〜1.5）では，開始点
  （中央から −0.35 m）から進んで中央の先 0.09〜0.33 m まで．フェンス 0.85 m には届かない．
  全体でおよそ 5〜6 分（--reps 2）．電池に注意（--amps・--axes で分けて流せる）．

■ 安全
  - 計測中に teleop の前後・左右・旋回が 0 でなくなったら中断（その場で 0）．Space で 0 に戻せる
  - この端末で a + Enter でも中断．中央から --fence m 以上離れたら中断
  - pose が 0.2 s 以上来なければ水平の指令を 0 にして中断

■ 起動（実機）
    ros2 launch drone_control bringup_real.launch.py rigid_body_id:=1 drone_ip:=192.168.11.50
    ros2 run dist_learn step_response            # numpy だけで動く
    ros2 run drone_control keyboard_teleop --ros-args -r /cmd_vel:=/cmd_vel_nom
  T で離陸 → R/F で高さを合わせて Space → この端末で Enter → 終わったら L で着陸 → q + Enter．
  会場の中央で始めること．デジタルツイン（tello_sim.py）でも同じトピックで動く．

■ 記録（log/step_response/<日付>/<時刻>[_label].npz）
  pose_t, pose (N,4) = [x, y, z, yaw]   mocap の全フレーム（受信時刻）
  t, t_pub, seg, kind, cmd (4), x, yaw, v_est   20 Hz の制御ごと（t_pub は publish 直後の時刻）
      kind: 0 = 戻る（位置制御）, 1 = 加速, 2 = 停止（指令 0）, 3 = 反転
  seg_table (M,6) = [kind, axis(0=x,1=y), sign, A, T, rep]，center, yaw0, params
  解析：速度は前後 0.05 s の生の位置に直線をあてはめた傾きで作る（隣どうしの差分は使わない．
  di_excite.py の注意と同じ）．CVAE 用の位置の残差は 20 Hz の x と cmd から作る．
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time
from datetime import datetime

import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist

GOTO, STEP, ZERO, REV = 0, 1, 2, 3


def yaw_from_quat(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def t_on_of(A, a):
    v = a.g_plan * A * a.max_vxy
    return float(np.clip(a.budget / v - a.tau_plan, a.t_min, a.t_max))


def build_program(a):
    """[(kind, axis, sign, A, T, rep)]  GOTO の T は最短の待ち時間．"""
    prog = []
    for A in a.amps:
        T = t_on_of(A, a)
        for ax in a.axes:
            for sg in (1.0, -1.0):
                for rep in range(a.reps):
                    prog += [(GOTO, ax, sg, 0.0, 1.0, rep), (STEP, ax, sg, A, T, rep),
                             (ZERO, ax, sg, 0.0, a.t_stop, rep),
                             (GOTO, ax, sg, 0.0, 1.0, rep), (STEP, ax, sg, A, T, rep),
                             (REV, ax, sg, A, T, rep), (ZERO, ax, sg, 0.0, a.t_stop, rep)]
    return prog


class StepResponse(Node):
    def __init__(self, args):
        super().__init__("step_response")
        self.a = args
        self.dt = 1.0 / args.rate
        self.program = build_program(args)
        self.poses = []
        self.nom = np.zeros(4)
        self.running = False
        self.quit = False
        self.lock = threading.Lock()
        self.create_subscription(PoseStamped, "/tello/pose", self._on_pose, 50)
        self.create_subscription(Twist, "/cmd_vel_nom", self._on_nom, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(self.dt, self._tick)
        self._t0 = time.perf_counter()
        est = sum(p[4] for p in self.program) + 3.0 * sum(p[0] == GOTO for p in self.program)
        tons = ", ".join(f"A={A:.2f}: {t_on_of(A, args):.2f} s" for A in args.amps)
        self.get_logger().info(
            f"step_response up. {len(self.program)} 区間・約 {est / 60:.0f} 分（戻る時間は概算）．"
            f"T_on: {tons}．離陸して高さを合わせ Space → Enter で開始（a+Enter 中断, q+Enter 終了）")

    def _on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        with self.lock:
            self.poses.append((time.perf_counter() - self._t0, p.x, p.y, p.z,
                               yaw_from_quat(q.x, q.y, q.z, q.w)))

    def _on_nom(self, msg):
        self.nom = np.array([msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z])

    def _state(self):
        """最新の位置・ヨーと，直近 window 秒の生の位置の直線の傾き（速度, world）．"""
        with self.lock:
            if not self.poses:
                return None
            arr = np.array(self.poses[-40:])
        if time.perf_counter() - self._t0 - arr[-1, 0] > 0.2:
            return None
        sel = arr[arr[:, 0] >= arr[-1, 0] - self.a.window]
        if len(sel) >= 3:
            tt = sel[:, 0] - sel[:, 0].mean()
            v = np.array([np.polyfit(tt, sel[:, i], 1)[0] for i in (1, 2)])
        else:
            v = np.zeros(2)
        return arr[-1, 1:3], arr[-1, 4], v

    @staticmethod
    def _rot(yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s], [s, c]])            # body -> world

    def _start_point(self, ax, sg):
        """開始点：中央から，これから進む向きと逆へ offset（機体座標の軸を yaw0 で world へ）．"""
        e = np.zeros(2)
        e[ax] = sg
        return self.center - self.a.offset * (self._rot(self.yaw0) @ e)

    def start(self):
        st = self._state()
        if st is None:
            self.get_logger().warn("pose が来ていない．開始しない")
            return
        if np.any(np.abs(self.nom[[0, 1, 3]]) > 1e-6):
            self.get_logger().warn("teleop の前後・左右・旋回が 0 でない．Space を押してから")
            return
        self.center, self.yaw0 = st[0].copy(), st[1]
        self.seg, self.t_seg = 0, time.perf_counter()
        self.rec = {k: [] for k in ("t", "t_pub", "seg", "kind", "cmd", "x", "yaw", "v_est")}
        with self.lock:
            self.pose_mark = len(self.poses)
        self.running = True
        self.get_logger().info("計測開始")

    def stop(self, why):
        if not self.running:
            return
        self.running = False
        self.pub.publish(Twist())
        self.get_logger().info(f"計測終了（{why}）")
        self.save(why)

    def _seg_done(self, now, x, v):
        kind, ax, sg, A, T, _ = self.program[self.seg]
        el = now - self.t_seg
        if kind != GOTO:
            return el >= T
        if el >= self.a.goto_max:
            return True
        return (el >= T and np.linalg.norm(x - self._start_point(ax, sg)) < self.a.hold_tol
                and np.linalg.norm(v) < self.a.hold_vtol)

    def _tick(self):
        out = Twist()
        out.linear.z = float(self.nom[2])
        if not self.running:
            out.linear.x, out.linear.y, out.angular.z = (float(self.nom[0]), float(self.nom[1]),
                                                         float(self.nom[3]))
            self.pub.publish(out)
            return
        st = self._state()
        if st is None:
            self.pub.publish(out)
            return self.stop("pose が途切れた")
        x, yaw, v = st
        if np.any(np.abs(self.nom[[0, 1, 3]]) > 1e-6):
            return self.stop("teleop が操作された")
        if np.linalg.norm(x - self.center) > self.a.fence:
            return self.stop("フェンスの外")
        now = time.perf_counter()
        prev = self.seg
        while self.seg < len(self.program) and self._seg_done(now, x, v):
            self.seg += 1
            self.t_seg = now
        if self.seg >= len(self.program):
            return self.stop("完了")
        if self.seg != prev and self.program[self.seg][0] == STEP:
            k = self.program[self.seg]
            self.get_logger().info(f"区間 {self.seg}/{len(self.program)}: "
                                   f"A={k[3]:.2f} 軸={'xy'[k[1]]} 向き={'+' if k[2] > 0 else '-'} rep={k[5]}")
        kind, ax, sg, A, _, _ = self.program[self.seg]
        Rb = self._rot(yaw)
        wz = self.a.kp_yaw * math.atan2(math.sin(self.yaw0 - yaw), math.cos(self.yaw0 - yaw))
        cb = np.zeros(2)                               # 機体座標のスティック（正規化）
        if kind == GOTO:
            vw = self.a.kp_hold * (self._start_point(ax, sg) - x)
            cb = np.clip((Rb.T @ vw) / self.a.max_vxy, -self.a.goto_max_cmd, self.a.goto_max_cmd)
        elif kind == STEP:
            cb[ax] = sg * A
        elif kind == REV:
            cb[ax] = -sg * A
        # ZERO: cb = 0
        out.linear.x, out.linear.y = float(cb[0]), float(cb[1])
        out.angular.z = float(np.clip(wz, -1, 1))
        self.pub.publish(out)
        t_pub = time.perf_counter() - self._t0
        r = self.rec
        r["t"].append(now - self._t0); r["t_pub"].append(t_pub)
        r["seg"].append(self.seg); r["kind"].append(kind)
        r["cmd"].append([out.linear.x, out.linear.y, out.linear.z, out.angular.z])
        r["x"].append(x); r["yaw"].append(yaw); r["v_est"].append(v)

    def save(self, why):
        now = datetime.now()
        d = os.path.join(self.a.log_root, "step_response", now.strftime("%Y-%m-%d"))
        os.makedirs(d, exist_ok=True)
        tag = ("_" + self.a.label) if self.a.label else ""
        path = os.path.join(d, now.strftime("%H%M%S") + tag + ".npz")
        with self.lock:
            P = np.array(self.poses[max(self.pose_mark - 240, 0):])
        np.savez(path, pose_t=P[:, 0], pose=P[:, 1:],
                 **{k: np.array(v) for k, v in self.rec.items()},
                 seg_table=np.array(self.program, dtype=float), center=self.center,
                 yaw0=self.yaw0, dt=self.dt, max_vxy=self.a.max_vxy, end_reason=why,
                 label=self.a.label, params=str(vars(self.a)))
        rate = (len(P) - 1) / max(P[-1, 0] - P[0, 0], 1e-9) if len(P) > 1 else 0
        self.get_logger().info(f"記録保存: {path}（制御 {len(self.rec['t'])} 回, "
                               f"mocap {len(P)} フレーム ≈ {rate:.0f} Hz）")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--amps", type=float, nargs="+", default=[0.15, 0.30, 0.45],
                    help="スティックの値（正規化．rc = 100 × 値）")
    ap.add_argument("--axes", type=int, nargs="+", default=[0, 1], help="0 = 機体の x, 1 = y")
    ap.add_argument("--reps", type=int, default=2)
    ap.add_argument("--t-stop", type=float, default=2.0, help="停止（指令 0）の時間 [s]")
    ap.add_argument("--offset", type=float, default=0.35, help="開始点の中央からのずれ [m]")
    ap.add_argument("--budget", type=float, default=1.0, help="1回の加速で進んでよい距離の目安 [m]")
    ap.add_argument("--g-plan", type=float, default=1.5, help="T_on の見積もりに使うゲイン（大きめ＝安全側）")
    ap.add_argument("--tau-plan", type=float, default=0.7, help="T_on の見積もりに使う時定数 [s]")
    ap.add_argument("--t-min", type=float, default=0.8)
    ap.add_argument("--t-max", type=float, default=3.0)
    ap.add_argument("--max-vxy", type=float, default=1.0, help="tello_driver の正規化（全開 = この m/s とみなす）")
    ap.add_argument("--kp-hold", type=float, default=0.8)
    ap.add_argument("--kp-yaw", type=float, default=1.0)
    ap.add_argument("--goto-max-cmd", type=float, default=0.3, help="戻るときのスティックの上限")
    ap.add_argument("--goto-max", type=float, default=8.0, help="戻る区間の最長 [s]")
    ap.add_argument("--hold-tol", type=float, default=0.05)
    ap.add_argument("--hold-vtol", type=float, default=0.05)
    ap.add_argument("--window", type=float, default=0.05)
    ap.add_argument("--fence", type=float, default=0.85, help="中央からこれ以上離れたら中断 [m]")
    ap.add_argument("--label", default="")
    ap.add_argument("--log-root", default=os.path.expanduser("~/research/drone/ros2_ws/log"))
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = StepResponse(args)

    def keys():
        for line in sys.stdin:
            c = line.strip().lower()
            if c == "":
                node.start()
            elif c == "a":
                node.stop("手動で中断")
            elif c == "q":
                node.quit = True
                return

    threading.Thread(target=keys, daemon=True).start()
    try:
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop("終了")
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
