# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""CVAE の学習データを集める計測スクリプト：ランダムなステップ列（単機，2026-12-03）。

目的：「この状態でこの入力を入れたら次の位置はどうなったか」の飛行データを，いろいろな大きさ・
長さ・向き（斜めも）について集める．外乱は位置で d_k = x_{k+1} - x_k - dt u_k（u は m/s に換算した指令）．
指令は**スティックの値そのもの**（/cmd_vel の正規化値，rc = 100 × 値）．

    keyboard_teleop ──/cmd_vel_nom──▶ excite_random ──/cmd_vel──▶ tello_driver（または tello_sim）
                       /tello/pose ──────┘   /flight_data（電池・温度．実機のみ）

■ 入力の作り方（機体の x・y を**別々に**．切り替えの時刻も軸ごとに独立 → 斜めの場面も入る）
  各軸で，いまの区間が終わるたびに次の区間を決める：
    大きさ  確率 --p-zero で 0（スティック 0 は止まり方が違う：位置保持が働くらしい）．
            それ以外は [-amp_max, amp_max] から一様（小さい値も入る）
    長さ    [t_min, t_max] から対数一様（短い区間が多め．短い＝過渡期の途中でまた切り替わる，
            長い＝定常に届く．12/02 の実測で 0.15 は約 2 s で落ち着く，0.10 は 3 s でまだ上昇中）
  ・全反転の制限：前の値との差が amp_max を超える切り替え（例 +0.12 → -0.10）は，前の区間が
    --rev-hold 秒以上続いたときだけ許す（小刻みな全反転＝いちばん激しい入力を防ぐ）．
    許さないときは向きを前と同じにする
  ・囲いに収める：切り替える瞬間だけ位置を見る（区間の途中は指令一定のまま．位置で常に戻すと
    入力が位置に引っ張られるので，しない）．予測の終点
        q + v (dead_plan + tau_plan) + g_plan c T
    が ±box を出るなら，まず T を縮める（t_min まで）→ だめなら向きを中央へ → だめなら 0
  t_min = 0.4 s はむだ時間（約 0.2 s）の約 2 倍：どの指令も効き始めてから切り替わる．

■ 2026-12-03 午後：あらかじめ作った列を流す --sequence（宇坪の案）
  その場でランダムに決める方式では，実機で指令の大きさの平均が 0.05 しかなく「ほとんど動かない」，位置が
  片側へずれて 72 s で囲いの外に出た．そこで drone/sim/make_excite_sequence.py で列を作り（同定した Tello の
  モデルで先の位置を予測して ±0.4 m に収まる区間だけ採用），ツインで確かめてから実機に流す：
    ros2 run tello_experiments excite_random --sequence ~/research/drone/sim/sequences/excite_seq_s1.npz --label seq1
  実機でのずれは，中央から --recenter-box（0.55 m）離れたら列を止めて中央へ戻し，続きから再開して吸収する．
  記録の seq_idx（列の何行目か．戻っている間は -1），recenter（戻っている間 True）．sw は [t, -1, cx, cy]．

■ 段階（12/03 宇坪と決定）
  まず --gentle（下限 0.6 s・最大 0.10・30 s）で1本，揺れ・温度・電池の減りを見る → 本番（既定）
    ros2 run tello_experiments excite_random --gentle --label gentle
    ros2 run tello_experiments excite_random --label rand1          # 既定 180 s（電池 1 本で約 4 分）

■ 安全
  - 計測中に teleop の前後・左右・旋回が 0 でなくなったら中断（その場で 0）．Space で 0 に戻せる
  - この端末で a + Enter でも中断．中央から --fence m 以上離れたら中断し，--brake-time 秒だけ中央へ戻して止める
  - pose が 0.2 s 以上来なければ水平の指令を 0 にして中断
  - /flight_data（実機）で温度の最高が --temp-max ℃ 以上，または電池が --bat-min % 以下になったら中断
    （tello_msgs が無い環境＝シミュレータでは見ない）

■ 記録（log/excite_random/<日付>/<時刻>[_label].npz．中断・Ctrl-C でも先に保存，--autosave 秒ごとに上書き）
  pose_t, pose (N,4) = [x, y, z, yaw]   mocap の全フレーム（受信時刻）
  t, t_pub, cmd (4), x, yaw, v_est, bat, temph   20 Hz の制御ごと（cmd は機体座標のスティック）
  sw (M,4) = [t_pub, axis, c, T]   切り替えの記録（T は予定の長さ）
  center, yaw0, dt, max_vxy, params, end_reason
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

try:
    from tello_msgs.msg import FlightData
except ImportError:          # シミュレータだけの環境
    FlightData = None


def yaw_from_quat(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])            # body -> world


class Schedule:
    """軸ごとのランダムなステップ列．next_segment(q, v) で次の (c, T) を決める．"""

    def __init__(self, a, seed):
        self.a = a
        self.rng = np.random.default_rng(seed)
        self.c = 0.0
        self.T = 0.0
        self.t0 = -1e9

    def _draw(self):
        a = self.a
        c = 0.0 if self.rng.random() < a.p_zero else float(self.rng.uniform(-a.amp_max, a.amp_max))
        T = float(np.exp(self.rng.uniform(np.log(a.t_min), np.log(a.t_max))))
        return c, T

    def next_segment(self, q, v):
        """q, v: この軸の位置（中央から）と速度（機体の軸の向き）．"""
        a = self.a
        c, T = self._draw()
        if abs(c - self.c) > a.amp_max and self.T < a.rev_hold:
            c = math.copysign(abs(c), self.c) if self.c != 0.0 else c
        q_free = q + v * (a.dead_plan + a.tau_plan)        # 指令を変えても進んでしまう分
        def end(cc, TT):
            return q_free + a.g_plan * cc * TT
        if abs(end(c, T)) > a.box and c != 0.0:
            # T を縮める
            room = (math.copysign(a.box, c) - q_free) / (a.g_plan * c)
            if room >= a.t_min:
                T = min(T, room)
            else:
                c2 = -c if abs(end(-c, T)) <= a.box or abs(end(-c, a.t_min)) <= a.box else 0.0
                if c2 != 0.0 and abs(c2 - self.c) > a.amp_max and self.T < a.rev_hold:
                    c2 = 0.0
                c = c2
                if c != 0.0 and abs(end(c, T)) > a.box:
                    room = (math.copysign(a.box, c) - q_free) / (a.g_plan * c)
                    T = max(min(T, room), a.t_min)
        self.c, self.T = c, T
        return c, T


class ExciteRandom(Node):
    def __init__(self, args):
        super().__init__("excite_random")
        self.a = args
        self.seq = None
        if args.sequence:
            self.seq = np.load(os.path.expanduser(args.sequence))["cmd"].astype(float)
            print(f"sequence {args.sequence}: {len(self.seq)} rows = {len(self.seq) / args.rate:.0f} s, "
                  f"mean |cmd| {np.abs(self.seq).mean(0).round(3)}", flush=True)
        self.dt = 1.0 / args.rate
        self.poses = []
        self.nom = np.zeros(4)
        self.bat, self.temph = -1, -1
        self.running = False
        self.quit = False
        self.lock = threading.Lock()
        self.create_subscription(PoseStamped, "/tello/pose", self._on_pose, 50)
        self.create_subscription(Twist, "/cmd_vel_nom", self._on_nom, 10)
        if FlightData is not None:
            self.create_subscription(FlightData, "/flight_data", self._on_fd, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(self.dt, self._tick)
        self._t0 = time.perf_counter()
        self.get_logger().info(
            f"excite_random up. {args.duration:.0f} s, |c| <= {args.amp_max:.2f}, T in "
            f"[{args.t_min:.1f}, {args.t_max:.1f}] s, p_zero {args.p_zero:.2f}. "
            "Take off, set height, Space, then Enter here (a+Enter abort, q+Enter quit)")

    def _on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        with self.lock:
            self.poses.append((time.perf_counter() - self._t0, p.x, p.y, p.z,
                               yaw_from_quat(q.x, q.y, q.z, q.w)))

    def _on_nom(self, msg):
        self.nom = np.array([msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z])

    def _on_fd(self, m):
        self.bat, self.temph = int(m.bat), int(m.temph)

    def _state(self):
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

    def start(self):
        st = self._state()
        if st is None:
            self.get_logger().warn("no pose. not starting")
            return
        if np.any(np.abs(self.nom[[0, 1, 3]]) > 1e-6):
            self.get_logger().warn("teleop xy/yaw not zero. press Space first")
            return
        self.center, self.yaw0 = st[0].copy(), st[1]
        self.t_start = datetime.now()
        self.sched = [Schedule(self.a, self.a.seed * 2 + i) for i in range(2)]
        self.t_begin = time.perf_counter()
        self._t_autosave = self.t_begin
        self.rec = {k: [] for k in ("t", "t_pub", "cmd", "x", "yaw", "v_est", "bat", "temph",
                                    "seq_idx", "recenter")}
        self.seq_k, self.recentering = 0, False
        # 向きの確認（12/03 実機：mocap の向きと Tello の機首が最大 95° ずれていた）．最初に機体の +x へ
        # スティック heading_cmd を heading_time 秒出し，後半の移動の向きを指令の向き（mocap のヨーで回したもの）と比べる
        self.hc_done = not self.a.heading_check
        self.hc_x0 = None
        self.sw = []
        with self.lock:
            self.pose_mark = len(self.poses)
        self.running = True
        self.get_logger().info("started")

    def stop(self, why):
        if not self.running:
            return
        self.running = False
        try:                        # 先に保存（Ctrl-C で ROS が先に止まっても残すため）
            self.save(why)
        except Exception as e:      # noqa: BLE001
            print(f"save failed: {e}", flush=True)
        try:
            self.pub.publish(Twist())
        except Exception:           # noqa: BLE001
            pass
        if why in ("fence", "manual abort") and getattr(self, "hc_ok", True):
            self.brake_until = time.perf_counter() + self.a.brake_time
        print(f"stopped ({why})", flush=True)

    def _pd_center(self, x, v, yaw):
        vw = self.a.kp_hold * (self.center - x) - self.a.kd_hold * v
        cb = (rot(yaw).T @ vw) / self.a.max_vxy
        return np.clip(cb, -self.a.amp_max, self.a.amp_max)

    def _tick(self):
        out = Twist()
        out.linear.z = float(self.nom[2])
        if not self.running:
            out.linear.x, out.linear.y, out.angular.z = (float(self.nom[0]), float(self.nom[1]),
                                                         float(self.nom[3]))
            if time.perf_counter() < getattr(self, "brake_until", 0.0):
                st = self._state()
                if st is None or np.any(np.abs(self.nom[[0, 1, 3]]) > 1e-6):
                    self.brake_until = 0.0
                else:
                    cb = self._pd_center(st[0], st[2], st[1])
                    out.linear.x, out.linear.y = float(cb[0]), float(cb[1])
            self.pub.publish(out)
            return
        st = self._state()
        if st is None:
            self.pub.publish(out)
            return self.stop("pose lost")
        x, yaw, v = st
        if np.any(np.abs(self.nom[[0, 1, 3]]) > 1e-6):
            return self.stop("teleop touched")
        if np.linalg.norm(x - self.center) > self.a.fence:
            return self.stop("fence")
        if self.temph >= self.a.temp_max:
            return self.stop(f"temperature {self.temph} C")
        if 0 <= self.bat <= self.a.bat_min:
            return self.stop(f"battery {self.bat} %")
        now = time.perf_counter()
        if self.seq is None and now - self.t_begin >= self.a.duration:
            return self.stop("done")
        if self.seq is not None and self.seq_k >= len(self.seq):
            return self.stop("done")
        t_pub_now = now - self._t0
        # 機体の軸での位置・速度（開始時のヨー yaw0 の向き）
        R0 = rot(self.yaw0)
        q = R0.T @ (x - self.center)
        vb = R0.T @ v
        if not self.hc_done:
            el = now - self.t_begin
            if self.hc_x0 is None and el >= self.a.heading_time * 0.4:
                self.hc_x0 = x.copy()
            if el >= self.a.heading_time:
                d = x - self.hc_x0
                e = rot(yaw) @ np.array([1.0, 0.0])
                ang = math.degrees(math.atan2(e[0] * d[1] - e[1] * d[0], float(e @ d)))
                self.hc_angle = ang
                self.hc_done = True
                self.hc_ok = np.linalg.norm(d) > 0.03 and abs(ang) <= self.a.heading_tol
                self.get_logger().info(f"heading check: moved {np.linalg.norm(d):.2f} m, "
                                       f"angle to commanded {ang:+.0f} deg")
                if not self.hc_ok:
                    print(f"*** HEADING MISMATCH: mocap yaw vs Tello nose differ by {ang:+.0f} deg "
                          f"(or no motion). Stopped with zero command. Check the Motive rigid body "
                          f"(markers / orientation) before flying again. ***", flush=True)
                    return self.stop(f"heading mismatch {ang:+.0f} deg")
                self.t_begin = now          # 列は確認のあとから数える
            cb = np.array([self.a.heading_cmd, 0.0])
        elif self.seq is not None:
            # あらかじめ作った列を 1 制御ステップに 1 行流す．中央から --recenter-box 以上離れたら
            # 列を止めて中央へ戻し（PD），止まったら続きから再開する
            if not self.recentering and np.max(np.abs(q)) > self.a.recenter_box:
                self.recentering = True
                self.t_rc0 = now
                self.rc_int = np.zeros(2)
                self.get_logger().info(f"recenter at row {self.seq_k} (|q| = {np.max(np.abs(q)):.2f} m)")
            if self.recentering and (np.linalg.norm(q) < self.a.recenter_tol
                                     or (now - self.t_rc0 > self.a.recenter_max
                                         and np.max(np.abs(q)) < self.a.recenter_resume_box)):
                self.recentering = False
                self.get_logger().info(f"resume at row {self.seq_k} after {now - self.t_rc0:.1f} s "
                                       f"(|q| = {np.linalg.norm(q):.2f} m)")
            if self.recentering:
                # PD に積分を足す（12/03 実機：一定の向きに押されて P だけでは 0.15 m 手前で止まり，抜けられなかった）
                self.rc_int = np.clip(self.rc_int + (self.center - x) * self.dt, -0.5, 0.5)
                vw = self.a.kp_hold * (self.center - x) - self.a.kd_hold * v + self.a.ki_hold * self.rc_int
                cb = np.clip((rot(yaw).T @ vw) / self.a.max_vxy, -self.a.recenter_cmd_max, self.a.recenter_cmd_max)
            else:
                cb = np.array(self.seq[self.seq_k], dtype=float)
                if self.seq_k == 0 or np.any(self.seq[self.seq_k] != self.seq[self.seq_k - 1]):
                    self.sw.append([t_pub_now, -1, cb[0], cb[1]])
                self.seq_k += 1
        else:
            for i, s in enumerate(self.sched):
                if now - s.t0 >= s.T:
                    c, T = s.next_segment(float(q[i]), float(vb[i]))
                    s.t0 = now
                    self.sw.append([t_pub_now, i, c, T])
            cb = np.array([s.c for s in self.sched])
        wz = self.a.kp_yaw * math.atan2(math.sin(self.yaw0 - yaw), math.cos(self.yaw0 - yaw))
        out.linear.x, out.linear.y = float(cb[0]), float(cb[1])
        out.angular.z = float(np.clip(wz, -1, 1))
        self.pub.publish(out)
        r = self.rec
        r["t"].append(now - self._t0); r["t_pub"].append(time.perf_counter() - self._t0)
        r["cmd"].append([out.linear.x, out.linear.y, out.linear.z, out.angular.z])
        r["x"].append(x); r["yaw"].append(yaw); r["v_est"].append(v)
        r["bat"].append(self.bat); r["temph"].append(self.temph)
        r["seq_idx"].append(self.seq_k - 1 if (self.seq is not None and not self.recentering) else -1)
        r["recenter"].append(bool(self.recentering))
        if now - self._t_autosave >= self.a.autosave:
            try:
                self.save("autosave", partial=True)
            except Exception as e:  # noqa: BLE001
                print(f"autosave failed: {e}", flush=True)
            self._t_autosave = now

    def save(self, why, partial=False):
        d = os.path.join(self.a.log_root, "excite_random", self.t_start.strftime("%Y-%m-%d"))
        os.makedirs(d, exist_ok=True)
        tag = ("_" + self.a.label) if self.a.label else ""
        path = os.path.join(d, self.t_start.strftime("%H%M%S") + tag + ".npz")
        with self.lock:
            P = np.array(self.poses[max(self.pose_mark - 240, 0):])
        np.savez(path, pose_t=P[:, 0], pose=P[:, 1:],
                 **{k: np.array(v) for k, v in self.rec.items()},
                 sw=np.array(self.sw, dtype=float).reshape(-1, 4), center=self.center,
                 yaw0=self.yaw0, dt=self.dt, max_vxy=self.a.max_vxy, end_reason=why,
                 label=self.a.label, params=str(vars(self.a)),
                 heading_angle=float(getattr(self, "hc_angle", float("nan"))))
        if not partial:
            print(f"saved: {path} ({len(self.rec['t'])} steps, {len(self.sw)} switches)", flush=True)


def build_parser():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--duration", type=float, default=180.0, help="計測の長さ [s]")
    ap.add_argument("--amp-max", type=float, default=0.15, help="スティックの最大（正規化）")
    ap.add_argument("--t-min", type=float, default=0.4, help="区間の最短 [s]（むだ時間の約 2 倍）")
    ap.add_argument("--t-max", type=float, default=5.0, help="区間の最長 [s]")
    ap.add_argument("--p-zero", type=float, default=0.15, help="区間の指令を 0 にする確率")
    ap.add_argument("--rev-hold", type=float, default=1.0,
                    help="差が amp_max を超える切り替えは，前の区間がこの秒数以上のときだけ [s]")
    ap.add_argument("--gentle", action="store_true",
                    help="最初の1本：t_min 0.6・amp_max 0.10・30 s（揺れ・温度・電池を見る）")
    ap.add_argument("--box", type=float, default=0.5, help="各軸で予測の終点を収める範囲（中央から）[m]")
    ap.add_argument("--g-plan", type=float, default=1.2, help="予測に使うゲイン（大きめ＝安全側）")
    ap.add_argument("--dead-plan", type=float, default=0.2)
    ap.add_argument("--tau-plan", type=float, default=0.8, help="予測で指令を変えても進む分の時間 [s]")
    ap.add_argument("--seed", type=int, default=0, help="乱数（本番は1本ごとに変える）")
    ap.add_argument("--sequence", default="",
                    help="make_excite_sequence.py で作った列（npz の cmd を 20 Hz で流す）．指定するとランダムは使わない")
    ap.add_argument("--recenter-box", type=float, default=0.55,
                    help="--sequence のとき，中央からこれ以上（各軸）離れたら列を止めて中央へ戻す [m]")
    ap.add_argument("--no-heading-check", dest="heading_check", action="store_false",
                    help="最初の向きの確認をしない（既定はする）")
    ap.add_argument("--heading-cmd", type=float, default=0.10, help="向きの確認で機体の +x へ出すスティック")
    ap.add_argument("--heading-time", type=float, default=2.5, help="向きの確認の長さ [s]（後半 60 % の移動で判定）")
    ap.add_argument("--heading-tol", type=float, default=20.0, help="許すずれ [deg]．超えたら指令 0 で止める")
    ap.add_argument("--recenter-tol", type=float, default=0.2, help="戻ったとみなす距離 [m]")
    ap.add_argument("--recenter-max", type=float, default=8.0,
                    help="戻す動作の目安の長さ [s]．過ぎたら，--recenter-resume-box の中にいれば戻りきらなくても再開")
    ap.add_argument("--recenter-resume-box", type=float, default=0.45, help="[m]（各軸）")
    ap.add_argument("--recenter-cmd-max", type=float, default=0.15,
                    help="戻す動作のスティックの上限（既定は列の上限と同じ 0.15．学習データの範囲 |u| <= 0.15 を超えないため）")
    ap.add_argument("--ki-hold", type=float, default=0.6, help="戻す動作の積分ゲイン")
    ap.add_argument("--max-vxy", type=float, default=1.0)
    ap.add_argument("--kp-hold", type=float, default=0.8)
    ap.add_argument("--kd-hold", type=float, default=0.6)
    ap.add_argument("--brake-time", type=float, default=4.0)
    ap.add_argument("--kp-yaw", type=float, default=1.0)
    ap.add_argument("--window", type=float, default=0.05)
    ap.add_argument("--fence", type=float, default=0.85)
    ap.add_argument("--temp-max", type=int, default=80)
    ap.add_argument("--bat-min", type=int, default=20)
    ap.add_argument("--label", default="")
    ap.add_argument("--autosave", type=float, default=30.0)
    ap.add_argument("--log-root", default=os.environ.get("DRONE_LOG_ROOT", os.path.expanduser("~/research/drone/ros2_ws/log")))
    return ap


def main():
    args, ros_args = build_parser().parse_known_args()
    if args.gentle:
        args.t_min, args.amp_max, args.duration = 0.6, 0.10, 30.0
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = ExciteRandom(args)

    def keys():
        for line in sys.stdin:
            c = line.strip().lower()
            if c == "":
                node.start()
            elif c == "a":
                node.stop("manual abort")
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
        node.stop("exit")
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
