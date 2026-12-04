#!/usr/bin/env python3
"""ノミナルの指令：目標の位置へ P 制御で向かう（/cmd_vel_nom，機体座標の正規化値．2026-12-03）。

安全フィルタ（shield_filter_node）の手前で使う．~/iseita_twin/nominal_cmd.py（12/02）に最大速度を足したもの．
  python nominal_goal.py GOAL_X GOAL_Y T_MAX [VMAX=0.15] [KP=0.8]
VMAX は CVAE の学習の範囲（|u| <= 0.15）に合わせる．
"""
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node

GOAL = np.array([float(sys.argv[1]), float(sys.argv[2])])
T_MAX = float(sys.argv[3])
VMAX = float(sys.argv[4]) if len(sys.argv) > 4 else 0.15
KP = float(sys.argv[5]) if len(sys.argv) > 5 else 0.8


class C(Node):
    def __init__(s):
        super().__init__("nominal_goal")
        s.p, s.yaw, s.t0 = None, 0.0, None
        s.create_subscription(PoseStamped, "/tello/pose", s.cb, 10)
        s.pub = s.create_publisher(Twist, "/cmd_vel_nom", 10)
        s.create_timer(0.05, s.tick)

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
        e = GOAL - s.p
        u = KP * e
        n = np.linalg.norm(u)
        if n > VMAX:
            u *= VMAX / n
        if np.linalg.norm(e) < 0.05 or now - s.t0 > T_MAX:
            u = np.zeros(2)
        c, sn = math.cos(s.yaw), math.sin(s.yaw)
        m = Twist()
        m.linear.x = float(c * u[0] + sn * u[1])
        m.linear.y = float(-sn * u[0] + c * u[1])
        s.pub.publish(m)


rclpy.init()
rclpy.spin(C())
