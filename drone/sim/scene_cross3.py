# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""3機クロス実験の Isaac Sim 版（Tello×3 + 筒状の静止障害物×2）。

実機の mocap(OptiTrack) と tello_driver の“代役”をこのスクリプト1本で務める:
    出す : /rigid_bodies (mocap4r2_msgs/RigidBodies, 生Motive座標=Y-up)
           ID "1","2","3"=Tello1〜3 / "4","5"=静止障害物（multiagent.launch.py の既定IDと同じ）
    受ける: /telloN/cmd_vel (Twist, body正規化 -1〜1。tello_sim と同じ規約で 1.0 = 1 m/s)
→ multiagent.launch.py sim:=true で pose_bridge / obstacle_bridge / shield_filter /
  position_controller が実機と全く同じ構成で動く。ROS 側が何も動いていなければただの静止シーン。

機体は物理を使わず運動学で動かす（速度指令を一次遅れでなめらかにして積分）。
外乱なしだと CBF-QP が対称な釣り合い点で全機ゼロ入力のまま固まる（実機は揺れで抜ける）
ので、既定で実機程度のゆっくりした速度外乱（OU過程, σ=0.05 m/s, τ=0.8 s）を XY に足す。

実行方法:
    source /home/utsubo/env_isaaclab/bin/activate
    source /opt/ros/humble/setup.bash
    python ~/research/drone/sim/scene_cross3.py

    # 別端末: 実機と同じスタックを sim モードで（mocap/tello_driver を起動しない）
    cd ~/research/drone/ros2_ws && source install/setup.bash
    ros2 launch drone_control multiagent.launch.py sim:=true hold_on_start:=false
"""

import argparse

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="3-drone cross scene (Isaac Sim stand-in for mocap + Tello)")
parser.add_argument("--headless", action="store_true", help="GUIを出さない")
parser.add_argument("--noise", type=float, default=0.05,
                    help="外乱(世界座標の速度, OU過程)の定常σ[m/s]。0で外乱なし")
parser.add_argument("--noise-tau", type=float, default=0.8, help="外乱の相関時間[s]")
parser.add_argument("--seed", type=int, default=0)
args_cli = parser.parse_args()

simulation_app = SimulationApp({"headless": args_cli.headless})

import math
import os
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import Twist
from mocap4r2_msgs.msg import RigidBodies, RigidBody

from pxr import Gf, UsdGeom, UsdPhysics, UsdShade, Sdf

from isaacsim.core.utils.stage import open_stage, add_reference_to_stage, get_current_stage

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
ARENA_USD = os.path.abspath(os.path.join(THIS_DIR, "..", "usd", "env", "drone_arena.usd"))
TELLO_USD = os.path.abspath(os.path.join(THIS_DIR, "..", "usd", "robots", "tello.usd"))

FLIGHT_HEIGHT = 0.9  # multiagent.launch.py の flight_height 既定
# スタートS（multiagent.launch.py / multiagent_teleop の home_* と同じ）。キーは Motive ID
DRONES = {
    "1": (-0.7, 0.7),
    "2": (-0.7, -0.7),
    "3": (0.7, 0.0),
}
# Tello（白/灰）と同化しないよう床を暗くする
FLOOR_COLOR = (0.10, 0.32, 0.14)  # 濃い緑
GROUND_COLOR = (0.08, 0.08, 0.09)  # エリア外の地面（アリーナより暗く）
# 2026-08-31 143101 の実機ログの静止障害物 (x, y, r)。見栄え用に原点から OBSTACLE_SPREAD 倍離す
OBSTACLES = {"4": (0.141, 0.359, 0.10), "5": (-0.014, -0.399, 0.10)}
OBSTACLE_SPREAD = 1.5
OBSTACLE_HEIGHT = 2.0
OBSTACLE_COLOR = (0.86, 0.08, 0.24)  # crimson（plot_cross3 の OBS_BODY と同じ）

# --- 動きのパラメータ（tello_sim.py と同じ規約）----------------------------
MAX_VXY = 1.0
MAX_VZ = 0.6
MAX_WZ = 3.0
TAU = 0.15            # 速度指令への一次遅れ[s]（実機の慣性っぽさ）
CMD_TIMEOUT = 0.5     # これより古い cmd_vel はゼロ扱い（ノードが落ちたら止まる）
Z_MIN, Z_MAX = 0.1, 2.0


def make_material(stage, path, rgb):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def ros_to_motive_pose(pose, x, y, z, yaw):
    """ROS(Z-up) → 生Motive(Y-up)。pose_bridge の convert_y_up=True の逆変換。

    pose_bridge: (x,y,z)->(x,-z,y), quat (qx,qy,qz)->(qx,-qz,qy)
    よってここでは (x,y,z)->(x,z,-y), quat (qx,qy,qz)->(qx,qz,-qy)。
    """
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)  # ヨーのみ（qx=qy=0）
    pose.position.x, pose.position.y, pose.position.z = float(x), float(z), float(-y)
    pose.orientation.x, pose.orientation.y = 0.0, float(qz)
    pose.orientation.z, pose.orientation.w = 0.0, float(qw)


class Drone:
    """運動学 Tello 1機。/telloN/cmd_vel を受けて自分の Xform を動かす。"""

    def __init__(self, node, stage, mid, x, y, rng):
        self.mid = mid
        self.rng = rng
        self.dist = np.zeros(2)  # XY 速度外乱（世界座標）
        self.pos = np.array([x, y, FLIGHT_HEIGHT])
        self.yaw = 0.0
        self.vel = np.zeros(3)   # 機体座標
        self.wz = 0.0
        self.cmd = np.zeros(4)
        self.cmd_t = -1e9

        prim_path = f"/World/Tello{mid}"
        xf = UsdGeom.Xform.Define(stage, prim_path)
        self.translate_op = xf.AddTranslateOp()
        self.rotate_op = xf.AddRotateZOp()
        add_reference_to_stage(usd_path=TELLO_USD, prim_path=f"{prim_path}/body")
        # 親Xformで動かすので剛体は無効化（Play しても落ちたり置き去りにならないように）
        for p in stage.GetPrimAtPath(prim_path).GetAllChildren():
            for q in [p] + list(p.GetAllChildren()):
                if q.HasAPI(UsdPhysics.RigidBodyAPI):
                    UsdPhysics.RigidBodyAPI(q).CreateRigidBodyEnabledAttr(False)
        self._write_xform()

        node.create_subscription(Twist, f"/tello{mid}/cmd_vel", self._on_cmd, 10)

    def _on_cmd(self, msg: Twist):
        self.cmd = np.array([msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z])
        self.cmd_t = time.monotonic()

    def step(self, dt):
        n = np.clip(self.cmd, -1.0, 1.0) if time.monotonic() - self.cmd_t < CMD_TIMEOUT else np.zeros(4)
        target_v = np.array([n[0] * MAX_VXY, n[1] * MAX_VXY, n[2] * MAX_VZ])
        a = 1.0 - math.exp(-dt / TAU)
        self.vel += (target_v - self.vel) * a
        self.wz += (n[3] * MAX_WZ - self.wz) * a

        c, s = math.cos(self.yaw), math.sin(self.yaw)
        world_v = np.array([c * self.vel[0] - s * self.vel[1], s * self.vel[0] + c * self.vel[1], self.vel[2]])
        if args_cli.noise > 0:
            tau = args_cli.noise_tau
            self.dist += (-self.dist / tau) * dt \
                + args_cli.noise * math.sqrt(2.0 * dt / tau) * self.rng.standard_normal(2)
            world_v[:2] += self.dist
        self.pos += world_v * dt
        self.pos[2] = np.clip(self.pos[2], Z_MIN, Z_MAX)
        self.yaw = math.atan2(math.sin(self.yaw + self.wz * dt), math.cos(self.yaw + self.wz * dt))
        self._write_xform()

    def _write_xform(self):
        self.translate_op.Set(Gf.Vec3d(*self.pos.tolist()))
        self.rotate_op.Set(math.degrees(self.yaw))


def main():
    open_stage(ARENA_USD)
    stage = get_current_stage()

    floor_mat = make_material(stage, "/World/Looks/FloorDark", FLOOR_COLOR)
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/World/Arena/floor")).Bind(floor_mat)
    ground_mat = make_material(stage, "/World/Looks/GroundDark", GROUND_COLOR)
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/World/GroundPlane/CollisionMesh")).Bind(ground_mat)

    mat = make_material(stage, "/World/Looks/Obstacle", OBSTACLE_COLOR)
    obstacles_xy = {}
    for mid, (x, y, r) in OBSTACLES.items():
        x, y = x * OBSTACLE_SPREAD, y * OBSTACLE_SPREAD
        obstacles_xy[mid] = (x, y)
        cyl = UsdGeom.Cylinder.Define(stage, f"/World/Obstacle{mid}")
        cyl.CreateRadiusAttr(r)
        cyl.CreateHeightAttr(OBSTACLE_HEIGHT)
        cyl.CreateAxisAttr("Z")
        cyl.AddTranslateOp().Set(Gf.Vec3d(x, y, OBSTACLE_HEIGHT / 2))
        UsdShade.MaterialBindingAPI.Apply(cyl.GetPrim()).Bind(mat)

    rclpy.init()
    node = Node("isaac_cross3_sim")
    rng = np.random.default_rng(args_cli.seed)
    drones = [Drone(node, stage, mid, x, y, rng) for mid, (x, y) in DRONES.items()]
    # mocap4r2 ドライバと同じ best_effort（pose_bridge/obstacle_bridge 側と合わせる）
    qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=10)
    rb_pub = node.create_publisher(RigidBodies, "/rigid_bodies", qos)

    print("[INFO] scene ready: 3 drones + 2 obstacles "
          f"(pub /rigid_bodies [Y-up], sub /tello{{1,2,3}}/cmd_vel, noise σ={args_cli.noise} m/s)", flush=True)
    frame = 0
    last = time.monotonic()
    while simulation_app.is_running():
        now = time.monotonic()
        dt = min(now - last, 0.05)   # 描画が詰まっても一気に飛ばない
        last = now

        for _ in range(10):   # spin_once は1コールバックずつなので3機ぶん溜まった分をはく
            rclpy.spin_once(node, timeout_sec=0.0)
        for d in drones:
            d.step(dt)

        msg = RigidBodies()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.frame_number = frame
        for d in drones:
            rb = RigidBody(rigid_body_name=d.mid)
            ros_to_motive_pose(rb.pose, *d.pos, d.yaw)
            msg.rigidbodies.append(rb)
        for mid, (x, y) in obstacles_xy.items():
            rb = RigidBody(rigid_body_name=mid)
            ros_to_motive_pose(rb.pose, x, y, OBSTACLE_HEIGHT, 0.0)
            msg.rigidbodies.append(rb)
        rb_pub.publish(msg)
        frame += 1

        simulation_app.update()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
    simulation_app.close()
