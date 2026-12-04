# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""Tello との接続の合図と，電池・温度の監視（bringup_real から起動．2026-12-02）。

映像を切ると（enable_video:=false）「映像が来たらつながった」と分からなくなるので，その代わり。
tello_driver の /flight_data（Tello の状態．購読者がいるときだけ流れる）を見て，

  - 最初に届いたら   CONNECTED - battery 87%  temp 45-48C  - Ready to fly!
  - 途切れたら       LINK LOST: no state for 2.0 s
  - 戻ったら         link back
  - 電池が 5 % 減るごと・温度の最高が 5 C 上がるごとに 1 行
  - 電池 20 % 以下・温度 85 C 以上で警告（Tello は電池切れ・高温で自分で着陸する）

を出す．あわせて 1 秒ごとの電池・温度・高さを log/flight_data/<日付>/<時刻>.csv に残す
（計測の途中で着陸したときに，電池か温度か通信かを後で切り分けるため）．
"""

import os
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from tello_msgs.msg import FlightData

GREEN, YELLOW, RED, RESET = "\033[92m", "\033[93m", "\033[91m", "\033[0m"


class LinkMonitor(Node):
    def __init__(self):
        super().__init__("link_monitor")
        self.declare_parameter("lost_after", 2.0)
        self.declare_parameter("log_root", os.environ.get("DRONE_LOG_ROOT", os.path.expanduser("~/research/drone/ros2_ws/log")))
        self.lost_after = float(self.get_parameter("lost_after").value)
        self.create_subscription(FlightData, "/flight_data", self._on_data, 10)
        self.create_timer(0.5, self._check)
        self.last = None            # 最後に受けた時刻
        self.lost = False
        self.bat_shown = None
        self.temph_shown = None
        self.t_csv = 0.0
        d = os.path.join(str(self.get_parameter("log_root").value), "flight_data",
                         datetime.now().strftime("%Y-%m-%d"))
        os.makedirs(d, exist_ok=True)
        self.csv_path = os.path.join(d, datetime.now().strftime("%H%M%S") + ".csv")
        self.csv = open(self.csv_path, "w", buffering=1)
        self.csv.write("unix_time,bat,templ,temph,h_cm,motor_time_s\n")
        self._say(YELLOW, "Waiting for Tello ...")

    def _say(self, color, text):
        self.get_logger().info(f"{color}{text}{RESET}")

    def _on_data(self, m):
        now = time.time()
        if self.last is None:
            self._say(GREEN, f"CONNECTED - battery {m.bat}%  temp {m.templ}-{m.temph}C  - Ready to fly!")
            self.bat_shown, self.temph_shown = m.bat, m.temph
        elif self.lost:
            self._say(GREEN, f"link back - battery {m.bat}%")
        self.last, self.lost = now, False
        if m.bat <= self.bat_shown - 5 or m.temph >= self.temph_shown + 5:
            color = RED if (m.bat <= 20 or m.temph >= 85) else GREEN
            self._say(color, f"battery {m.bat}%  temp {m.templ}-{m.temph}C")
            self.bat_shown, self.temph_shown = m.bat, m.temph
        if now - self.t_csv >= 1.0:
            self.csv.write(f"{now:.2f},{m.bat},{m.templ},{m.temph},{m.h},{m.time}\n")
            self.t_csv = now

    def _check(self):
        if self.last is None or self.lost:
            return
        if time.time() - self.last > self.lost_after:
            self.lost = True
            self._say(RED, f"LINK LOST: no state for {self.lost_after:.1f} s")
            self.csv.write(f"{time.time():.2f},LOST,,,,\n")


def main():
    rclpy.init()
    node = LinkMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.csv.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
