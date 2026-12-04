# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""速度指令（rc のスティック）のステップ応答を測る計測スクリプト（単機，2026-12-02．12-03 に alt を追加）。

■ 2026-12-03 からの既定：[alt]（交互のステップ）だけを流す
  目的は学習データを設計する指針（不感帯・整定時間・大きさで形が変わるか）を得ること．
  1つの軸について，大きさ A = 0.03・0.05・0.10・0.15（--alt-amps）の順に
    [戻る] 開始点（中央から −向きに A × T_alt / 2）へ戻り，速度 --hold-vtol 以下が --hold-dwell 秒続くまで待つ
    [+A]  を --alt-t 秒（静止からのステップ）→ [−A] を --alt-t 秒（0 を挟まない反転）→ [0] を --t-stop 秒（停止）
  を1回とし，--reps 回くり返す．開始点を大きさごとに変えるので，行って戻る動きが中央をはさんで収まる．
  宇坪の案（0.03 → −0.03 → 0.05 → … を続けて流す）との違い：−A のあと次の +A へ直接つながず，
  [0] と [戻る] を挟む．理由は (1) 向きの癖（x+ と x− で速さが違う）で位置がずれていき，囲いを出るおそれ，
  (2) どの +A も静止から始まるので，静止からのステップとしてそろう．
  電池 1 本（約 4 分で 10 %）に収まるよう，1回の起動は 1 軸 × 2 回まで（約 2.2 分）を勧める：
    ros2 run tello_experiments step_response --axes 0 --reps 2 --label alt_x
  古い部分（hover / tiny / steps / sweep）は --parts で選べば今までどおり流せる．

目的：(1) むだ時間・時定数・ゲイン（スティック → 定常の速度）を，加速・停止・反転のそれぞれで測る．
(2) CVAE を学習し直すデータにする（ブレーキ・切り替えの場面を含む）．
指令は**スティックの値そのもの**（/cmd_vel の正規化値，rc = 100 × 値）を流す．m/s への換算はしない．

離着陸と高さは keyboard_teleop（/cmd_vel_nom にリマップ）で行い，この端末で Enter を押すと
決まった順番の動きを自動で流す．その間の指令（送った時刻つき）と mocap の生の位置（全フレーム）を記録する．

    keyboard_teleop ──/cmd_vel_nom──▶ step_response ──/cmd_vel──▶ tello_driver（または tello_sim）
                       /tello/pose ──────┘

■ 自動で流す動き（既定．--parts で部分ごとに流せる）
  [hover] 中央で指令 0 のまま 10 秒（静止のときの流れ・ふらつき）
  [tiny]  小さいスティック 0.05・0.10（rc = 5・10）を 3 秒 → 0 を 2 秒．x・y × +・−（不感帯・流れ癖）
  [steps] スティック A = 0.15・0.30・0.45（rc = 15・30・45）× x・y × +・− × --reps 回．1回は
    [戻る]   開始点（中央から −向きに --offset m）へ戻り，止まるまで待つ（位置と速度の PD）
    [加速]   +A を T_on 秒 → [停止] 0 を --t-stop 秒（位置の保持はしない．指令 0 でどう止まるか）
    [戻る]   → [加速] +A を T_on 秒 → [反転] 0 を挟まずに −A を T_on 秒 → [停止]
    T_on は移動が --budget m に収まるよう  T_on = budget / (g_plan A max_vxy) − tau_plan
    （[--t-min, --t-max] に収める．g_plan = 1.5 で安全側）．A = 0.15: 3.0 s, 0.30: 1.5 s, 0.45: 0.8 s．
    時定数 0.7 s・むだ時間 0.2 s なら定常の 98 %・85 %・58 % まで届く（**0.45 は定常に届かない**）
  [sweep] 端から端までの往復．スティック 0.15・0.30 × x・y × --sweep-reps 回．
    中央から −0.6 m の端へ戻る → +A で反対の端へ（一定速度で流す）→ いまの位置 + いまの速さ ×
    (むだ時間 0.2 + 減速の時定数 1.0) s が端に届いたら 0 にして 2 秒 → −A で元の端へ → 0 を 2 秒．
    定常の速度（ゲイン）・一定速度で飛んでいるときのふらつき・定常の速度から止まるときの減衰を見る
  全部で約 10 分（模擬）．**電池が持たないので2回に分ける**：1回目 --axes 0（前後），2回目 --axes 1（左右）．
  模擬（一次遅れ，ゲイン 1.0〜1.5，時定数 0.7〜0.9 s，減速だけ 1.5 s の場合も）では中央から最大 0.68 m．

■ 安全
  - 計測中に teleop の前後・左右・旋回が 0 でなくなったら中断（その場で 0）．Space で 0 に戻せる
  - この端末で a + Enter でも中断．中央から --fence m 以上離れたら中断
  - フェンス・手動で中断したときは，指令 0 で流れていかないよう --brake-time 秒だけ中央へ戻して止める
    （teleop を触ればすぐ手動に戻る）
  - pose が 0.2 s 以上来なければ水平の指令を 0 にして中断

■ 起動（実機）
    ros2 launch tello_bringup bringup_real.launch.py rigid_body_id:=1 drone_ip:=192.168.11.50
    ros2 run tello_experiments step_response            # numpy だけで動く
    ros2 run tello_teleop keyboard_teleop --ros-args -r /cmd_vel:=/cmd_vel_nom
  T で離陸 → R/F で高さを合わせて Space → この端末で Enter → 終わったら L で着陸 → q + Enter．
  会場の中央で始めること．デジタルツイン（tello_sim.py）でも同じトピックで動く．

■ 記録（log/step_response/<日付>/<時刻>[_label].npz）
  pose_t, pose (N,4) = [x, y, z, yaw]   mocap の全フレーム（受信時刻）
  t, t_pub, seg, kind, cmd (4), x, yaw, v_est   20 Hz の制御ごと（t_pub は publish 直後の時刻）
      kind: 0 = 戻る（位置制御）, 1 = 加速, 2 = 停止（指令 0）, 3 = 反転, 4 = 往復の片道,
            5 = 交互（sign の向きに A．+ は静止から，− は +A からの反転）
  seg_table (M,7) = [kind, axis(0=x,1=y), sign, A, T, rep, off]（off: 開始点・往復の端の中央からの距離），center, yaw0, params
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

GOTO, STEP, ZERO, REV, SWEEP, ALT = 0, 1, 2, 3, 4, 5


def yaw_from_quat(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def t_on_of(A, a):
    v = a.g_plan * A * a.max_vxy
    return float(np.clip(a.budget / v - a.tau_plan, a.t_min, a.t_max))


def build_program(a):
    """[(kind, axis, sign, A, T, rep, off)]
    GOTO: T = 最短の待ち時間, off = 開始点の中央からのずれ（0 なら中央）．
    SWEEP: T = 最長の時間, off = 端の位置（中央から）．止まるのに要る距離を見込んで端の手前で終わる．"""
    prog = []
    o = a.offset
    if "alt" in a.parts:
        for ax in a.axes:
            for rep in range(a.reps):
                for A in a.alt_amps:
                    oa = min(0.5 * A * a.alt_t * a.alt_gain_plan, a.offset_max)
                    prog += [(GOTO, ax, 1.0, 0.0, 1.0, rep, oa), (ALT, ax, 1.0, A, a.alt_t, rep, oa),
                             (ALT, ax, -1.0, A, a.alt_t, rep, oa), (ZERO, ax, -1.0, 0.0, a.t_stop, rep, oa)]
    if "hover" in a.parts:
        prog += [(GOTO, 0, 1.0, 0.0, 1.0, 0, 0.0), (ZERO, 0, 1.0, 0.0, a.hover_time, 0, 0.0)]
    if "tiny" in a.parts:
        for A in a.tiny_amps:
            for ax in a.axes:
                for sg in (1.0, -1.0):
                    prog += [(GOTO, ax, sg, 0.0, 1.0, 0, o), (STEP, ax, sg, A, a.tiny_t, 0, o),
                             (ZERO, ax, sg, 0.0, a.t_stop, 0, o)]
    if "steps" in a.parts:
        for A in a.amps:
            T = t_on_of(A, a)
            for ax in a.axes:
                for sg in (1.0, -1.0):
                    for rep in range(a.reps):
                        prog += [(GOTO, ax, sg, 0.0, 1.0, rep, o), (STEP, ax, sg, A, T, rep, o),
                                 (ZERO, ax, sg, 0.0, a.t_stop, rep, o),
                                 (GOTO, ax, sg, 0.0, 1.0, rep, o), (STEP, ax, sg, A, T, rep, o),
                                 (REV, ax, sg, A, T, rep, o), (ZERO, ax, sg, 0.0, a.t_stop, rep, o)]
    if "sweep" in a.parts:
        e = a.sweep_end
        for A in a.sweep_amps:
            for ax in a.axes:
                for rep in range(a.sweep_reps):
                    prog += [(GOTO, ax, 1.0, 0.0, 1.0, rep, e),
                             (SWEEP, ax, 1.0, A, a.sweep_tmax, rep, e),
                             (ZERO, ax, 1.0, 0.0, a.t_stop, rep, e),
                             (SWEEP, ax, -1.0, A, a.sweep_tmax, rep, e),
                             (ZERO, ax, -1.0, 0.0, a.t_stop, rep, e)]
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
        est = sum(p[4] if p[0] != SWEEP else 5.0 for p in self.program)             + 3.0 * sum(p[0] == GOTO for p in self.program)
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

    def _v_rest(self):
        """止まったかの判定用の速度（直近 --rest-window 秒の生の位置の直線の傾き．ノイズを抑えるため長め）．"""
        with self.lock:
            arr = np.array(self.poses[-200:])
        sel = arr[arr[:, 0] >= arr[-1, 0] - self.a.rest_window]
        if len(sel) < 3:
            return np.full(2, np.inf)
        tt = sel[:, 0] - sel[:, 0].mean()
        return np.array([np.polyfit(tt, sel[:, i], 1)[0] for i in (1, 2)])

    @staticmethod
    def _rot(yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s], [s, c]])            # body -> world

    def _dir(self, ax, sg):
        """機体座標の軸 ax の向き sg を，開始時のヨー yaw0 で world に回した単位ベクトル．"""
        e = np.zeros(2)
        e[ax] = sg
        return self._rot(self.yaw0) @ e

    def _start_point(self, ax, sg, off):
        """開始点：中央から，これから進む向きと逆へ off．"""
        return self.center - off * self._dir(ax, sg)

    def start(self):
        st = self._state()
        if st is None:
            self.get_logger().warn("pose が来ていない．開始しない")
            return
        if np.any(np.abs(self.nom[[0, 1, 3]]) > 1e-6):
            self.get_logger().warn("teleop の前後・左右・旋回が 0 でない．Space を押してから")
            return
        self.center, self.yaw0 = st[0].copy(), st[1]
        self.t_start = datetime.now()
        if hasattr(self, "_t_autosave"):
            del self._t_autosave
        self.seg, self.t_seg = 0, time.perf_counter()
        self.rec = {k: [] for k in ("t", "t_pub", "seg", "kind", "cmd", "x", "yaw", "v_est")}
        with self.lock:
            self.pose_mark = len(self.poses)
        self.running = True
        self.get_logger().info("計測開始")

    def _pd_to(self, target, x, v, yaw):
        """位置 target へ戻る指令（機体座標のスティック）．速度の項で遅れによる行き過ぎを抑える．"""
        vw = self.a.kp_hold * (target - x) - self.a.kd_hold * v
        cb = (self._rot(yaw).T @ vw) / self.a.max_vxy
        return np.clip(cb, -self.a.goto_max_cmd, self.a.goto_max_cmd)

    def stop(self, why):
        if not self.running:
            return
        self.running = False
        # 先に保存する（Ctrl-C で ROS が先に止まると publish が例外になり，保存まで届かないため）
        try:
            self.save(why)
        except Exception as e:      # noqa: BLE001
            print(f"save failed: {e}", flush=True)
        try:
            self.pub.publish(Twist())
        except Exception:           # noqa: BLE001
            pass
        # 中断（フェンス・手動）のときは，指令 0 で流れていかないよう中央へ能動的に戻して止める
        # （teleop を触るか pose が途切れたらすぐやめる）．完了・終了のときはしない．
        if why in ("フェンスの外", "手動で中断"):
            self.brake_until = time.perf_counter() + self.a.brake_time
        print(f"計測終了（{why}）", flush=True)

    def _seg_done(self, now, x, v):
        kind, ax, sg, A, T, _, off = self.program[self.seg]
        el = now - self.t_seg
        if kind == SWEEP:
            # 端の手前で止める：いまの位置 + いまの速さ × (むだ時間 + 減速の時定数) が端 off に届いたら終わり
            d = self._dir(ax, sg)
            pos = float((x - self.center) @ d)
            vel = max(float(v @ d), 0.0)
            return el >= T or pos + vel * (self.a.dead_plan + self.a.tau_stop_plan) >= off
        if kind != GOTO:
            return el >= T
        if el >= self.a.goto_max:
            self.get_logger().warn(f"区間 {self.seg}: 開始点で止まりきらないまま進む（{self.a.goto_max:.0f} s）")
            return True
        ok = (np.linalg.norm(x - self._start_point(ax, sg, off)) < self.a.hold_tol
              and np.linalg.norm(self._v_rest()) < self.a.hold_vtol)
        if not ok or getattr(self, "_ok_seg", None) != self.seg:
            self._ok_seg, self._ok_since = (self.seg, now) if ok else (None, None)
        return el >= T and ok and now - self._ok_since >= self.a.hold_dwell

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
                    cb = self._pd_to(self.center, st[0], st[2], st[1])
                    out.linear.x, out.linear.y = float(cb[0]), float(cb[1])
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
        if self.seg != prev and self.program[self.seg][0] in (STEP, SWEEP, ALT):
            k = self.program[self.seg]
            name = {SWEEP: "往復", STEP: "ステップ", ALT: "交互"}[k[0]]
            self.get_logger().info(f"区間 {self.seg}/{len(self.program)} {name}: "
                                   f"A={k[3]:.2f} 軸={'xy'[k[1]]} 向き={'+' if k[2] > 0 else '-'} rep={k[5]}")
        kind, ax, sg, A, _, _, off = self.program[self.seg]
        Rb = self._rot(yaw)
        wz = self.a.kp_yaw * math.atan2(math.sin(self.yaw0 - yaw), math.cos(self.yaw0 - yaw))
        cb = np.zeros(2)                               # 機体座標のスティック（正規化）
        if kind == GOTO:
            cb = self._pd_to(self._start_point(ax, sg, off), x, v, yaw)
        elif kind in (STEP, SWEEP, ALT):
            cb[ax] = sg * A
        elif kind == REV:
            cb[ax] = -sg * A
        # ZERO: cb = 0
        out.linear.x, out.linear.y = float(cb[0]), float(cb[1])
        out.angular.z = float(np.clip(wz, -1, 1))
        self.pub.publish(out)
        t_pub = time.perf_counter() - self._t0
        r = self.rec
        if now - getattr(self, "_t_autosave", now) >= self.a.autosave:
            try:
                self.save("途中保存", partial=True)
            except Exception as e:  # noqa: BLE001
                print(f"autosave failed: {e}", flush=True)
            self._t_autosave = now
        elif not hasattr(self, "_t_autosave"):
            self._t_autosave = now
        r["t"].append(now - self._t0); r["t_pub"].append(t_pub)
        r["seg"].append(self.seg); r["kind"].append(kind)
        r["cmd"].append([out.linear.x, out.linear.y, out.linear.z, out.angular.z])
        r["x"].append(x); r["yaw"].append(yaw); r["v_est"].append(v)

    def save(self, why, partial=False):
        """計測の開始時刻の名前で保存する（途中保存も同じファイルに上書き．最後の保存で完成）．"""
        d = os.path.join(self.a.log_root, "step_response", self.t_start.strftime("%Y-%m-%d"))
        os.makedirs(d, exist_ok=True)
        tag = ("_" + self.a.label) if self.a.label else ""
        path = os.path.join(d, self.t_start.strftime("%H%M%S") + tag + ".npz")
        with self.lock:
            P = np.array(self.poses[max(self.pose_mark - 240, 0):])
        np.savez(path, pose_t=P[:, 0], pose=P[:, 1:],
                 **{k: np.array(v) for k, v in self.rec.items()},
                 seg_table=np.array(self.program, dtype=float), center=self.center,
                 yaw0=self.yaw0, dt=self.dt, max_vxy=self.a.max_vxy, end_reason=why,
                 label=self.a.label, params=str(vars(self.a)))
        rate = (len(P) - 1) / max(P[-1, 0] - P[0, 0], 1e-9) if len(P) > 1 else 0
        if not partial:
            print(f"記録保存: {path}（制御 {len(self.rec['t'])} 回, mocap {len(P)} フレーム 約 {rate:.0f} Hz）",
                  flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--amps", type=float, nargs="+", default=[0.15, 0.30, 0.45],
                    help="スティックの値（正規化．rc = 100 × 値）")
    ap.add_argument("--axes", type=int, nargs="+", default=[0, 1], help="0 = 機体の x, 1 = y")
    ap.add_argument("--reps", type=int, default=2, help="くり返しの回数（alt・steps）")
    ap.add_argument("--parts", nargs="+", default=["alt"],
                    choices=["alt", "hover", "tiny", "steps", "sweep"],
                    help="流す部分（電池が持たなければ分けて流す．例: --parts hover tiny steps / --parts sweep）")
    ap.add_argument("--alt-amps", type=float, nargs="+", default=[0.03, 0.05, 0.10, 0.15],
                    help="交互のステップの大きさ（小さい順に流す）")
    ap.add_argument("--alt-t", type=float, default=5.0, help="交互のステップで各向きを保つ時間 [s]")
    ap.add_argument("--alt-gain-plan", type=float, default=1.0,
                    help="開始点の見積もりのゲイン（12/02 の実測で 0.15 は約 0.93）")
    ap.add_argument("--offset-max", type=float, default=0.45, help="開始点の中央からのずれの上限 [m]")
    ap.add_argument("--rest-window", type=float, default=0.3,
                    help="止まったかの判定に使う速度を作る区間 [s]（mocap のノイズを抑える）")
    ap.add_argument("--hold-dwell", type=float, default=1.0,
                    help="戻ったあと，止まった状態がこの秒数続いたら次へ [s]")
    ap.add_argument("--hover-time", type=float, default=10.0, help="最初に中央で指令 0 のまま待つ時間 [s]")
    ap.add_argument("--tiny-amps", type=float, nargs="+", default=[0.05, 0.10],
                    help="小さいスティック（不感帯・流れ癖を見る）")
    ap.add_argument("--tiny-t", type=float, default=3.0, help="小さいスティックを保つ時間 [s]")
    ap.add_argument("--sweep-amps", type=float, nargs="+", default=[0.15, 0.30])
    ap.add_argument("--sweep-reps", type=int, default=2)
    ap.add_argument("--sweep-end", type=float, default=0.6, help="往復の端（中央から）[m]")
    ap.add_argument("--sweep-tmax", type=float, default=8.0, help="往復の片道の最長 [s]")
    ap.add_argument("--dead-plan", type=float, default=0.2, help="往復で止まる距離の見積もりに使うむだ時間 [s]")
    ap.add_argument("--tau-stop-plan", type=float, default=1.0,
                    help="往復で止まる距離の見積もりに使う減速の時定数 [s]（未計測なので加速の 0.7 より大きめ）")
    ap.add_argument("--t-stop", type=float, default=2.5, help="停止（指令 0）の時間 [s]")
    ap.add_argument("--offset", type=float, default=0.35, help="開始点の中央からのずれ [m]")
    ap.add_argument("--budget", type=float, default=1.0, help="1回の加速で進んでよい距離の目安 [m]")
    ap.add_argument("--g-plan", type=float, default=1.5, help="T_on の見積もりに使うゲイン（大きめ＝安全側）")
    ap.add_argument("--tau-plan", type=float, default=0.7, help="T_on の見積もりに使う時定数 [s]")
    ap.add_argument("--t-min", type=float, default=0.8)
    ap.add_argument("--t-max", type=float, default=3.0)
    ap.add_argument("--max-vxy", type=float, default=1.0, help="tello_driver の正規化（全開 = この m/s とみなす）")
    ap.add_argument("--kp-hold", type=float, default=0.8)
    ap.add_argument("--kd-hold", type=float, default=0.6, help="戻るときの速度の項（遅れによる行き過ぎを抑える）")
    ap.add_argument("--brake-time", type=float, default=4.0, help="中断のあと中央へ戻して止める時間 [s]")
    ap.add_argument("--kp-yaw", type=float, default=1.0)
    ap.add_argument("--goto-max-cmd", type=float, default=0.3, help="戻るときのスティックの上限")
    ap.add_argument("--goto-max", type=float, default=8.0, help="戻る区間の最長 [s]")
    ap.add_argument("--hold-tol", type=float, default=0.05)
    ap.add_argument("--hold-vtol", type=float, default=0.02, help="止まったとみなす速さ [m/s]")
    ap.add_argument("--window", type=float, default=0.05)
    ap.add_argument("--fence", type=float, default=0.85, help="中央からこれ以上離れたら中断 [m]")
    ap.add_argument("--label", default="")
    ap.add_argument("--autosave", type=float, default=30.0, help="計測中に途中保存する間隔 [s]")
    ap.add_argument("--log-root", default=os.environ.get("DRONE_LOG_ROOT", os.path.expanduser("~/research/drone/ros2_ws/log")))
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
