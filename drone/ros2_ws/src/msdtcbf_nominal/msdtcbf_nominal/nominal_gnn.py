#!/usr/bin/env python3
"""ノミナルの指令：GNN の方策（模倣学習，h2_base）で目標へ向かう（/cmd_vel_nom，機体座標の正規化値．2026-12-03）。

nominal_goal.py（P 制御）の代わりに使う．方策は ~/202605_SHIELD/shield_reproduction（ブランチ gnn）の
gnn.train.load_policy / gnn.graph.build_graph をそのまま呼ぶ（読む・実行するだけで，あちらは書き換えない）．
方策は u_max = 0.5 m/s で学習してあるので，出力を SCALE 倍（既定 0.15/0.5 = 0.3）してから送る
（ツインと CVAE の学習の範囲 |u| <= 0.15 に合わせるため．学習し直してはいない＝案 (a)）．
学習の条件：機体半径 0.15 m，見える範囲 1.2 m，20 Hz，ゴールの 0.15 m 以内で止まる（freeze-on-arrival）．

  python nominal_gnn.py GOAL_X GOAL_Y T_MAX OBS ["x,y,r;x,y,r"] [SCALE=0.3] [TOPIC=/cmd_vel_nom]
"""
import math
import os
import sys

import numpy as np
import rclpy
import torch
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node

SHIELD = os.path.expanduser(os.environ.get("GNN_SHIELD", "~/202605_SHIELD/shield_reproduction"))
sys.path.insert(0, SHIELD)
from gnn.graph import build_graph  # noqa: E402
from gnn.train import load_policy  # noqa: E402

GOAL = np.array([float(sys.argv[1]), float(sys.argv[2])])
T_MAX = float(sys.argv[3])
OBS = np.array([[float(v) for v in o.split(",")] for o in sys.argv[4].split(";")])
SCALE = float(sys.argv[5]) if len(sys.argv) > 5 else 0.3
TOPIC = sys.argv[6] if len(sys.argv) > 6 else "/cmd_vel_nom"
MODEL = os.environ.get("GNN_MODEL", os.path.join(SHIELD, "models/h2_base.pt"))
R_AGENT, R_SENSE, GOAL_TOL = 0.15, 1.2, 0.15
LOG = os.environ.get("GNN_LOG", "")   # 位置と指令の記録（npz．空なら記録しない）


class C(Node):
    def __init__(s):
        super().__init__("nominal_gnn")
        s.pol = load_policy(MODEL, device="cpu")
        s.p, s.yaw, s.t0, s.done = None, 0.0, None, False
        s.rec = {"t": [], "x": [], "u": []}
        s.create_subscription(PoseStamped, "/tello/pose", s.cb, 10)
        s.pub = s.create_publisher(Twist, TOPIC, 10)
        s.create_timer(0.05, s.tick)
        s.get_logger().info(f"GNN policy {MODEL} (u_max {s.pol.u_max if hasattr(s.pol, 'u_max') else '?'}) "
                            f"scale {SCALE} -> {TOPIC}; goal {GOAL}, obstacles {OBS.tolist()}")

    def cb(s, m):
        q = m.pose.orientation
        s.p = np.array([m.pose.position.x, m.pose.position.y])
        s.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def tick(s):
        if s.p is None:
            return
        now = s.get_clock().now().nanoseconds * 1e-9
        if s.t0 is None:
            s.t0 = now
        s.done |= bool(np.linalg.norm(GOAL - s.p) <= GOAL_TOL)
        if s.done or now - s.t0 > T_MAX:
            u = np.zeros(2)
        else:
            g = build_graph(agent_pos=s.p[None, :], agent_radius=np.array([R_AGENT]), goal_pos=GOAL[None, :],
                            obs_pos=OBS[:, :2], obs_radius=OBS[:, 2], r_sense=R_SENSE)
            with torch.no_grad():
                u, _, _ = s.pol(g)
            u = SCALE * u.detach().cpu().numpy().astype(float)[0]
        c, sn = math.cos(s.yaw), math.sin(s.yaw)
        m = Twist()
        m.linear.x = float(c * u[0] + sn * u[1])
        m.linear.y = float(-sn * u[0] + c * u[1])
        s.pub.publish(m)
        if LOG:
            s.rec["t"].append(now - s.t0); s.rec["x"].append(s.p.copy()); s.rec["u"].append(u.copy())
            if len(s.rec["t"]) % 20 == 0:
                np.savez(LOG, obstacles=OBS, goal=GOAL, scale=SCALE, **{k: np.array(v) for k, v in s.rec.items()})


rclpy.init()
rclpy.spin(C())
