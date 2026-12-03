"""水平の速度応答の機体モデル（numpy だけ．2026-12-03）。入力はスティック（正規化，機体の x・y），出力は速度 [m/s]。

  TelloARX     12/02 の Tello の実機ログ（スティック 0.15）から同定した2モードの ARX（identify_tello_arx.py）．
               軸ごと・x と y で同じ係数・軸の間の干渉なし．スティック 0 では別の係数（位置保持の止まり方）．
               0.15 以外の大きさでは確かめていない（線形として外挿する）
  Crazyflie    Crazyflie 2.x の物理（質量・空気抵抗は gym-pybullet-drones の cf2x.urdf の値）に，
               Crazyflie の標準ファームの速度 PID（kp 25 deg/(m/s), ki 1 deg/(m s), 傾きの上限 20 deg）をのせ，
               スティックを「速度の目標（1.0 = 1 m/s）」として入れる（Tello だと思って速度指令を入れる）．
               姿勢のループは二次遅れ（固有角周波数 20 rad/s，減衰 0.8）で置き換えた簡略化．
               小さい傾きの近似で軸ごとに独立：  a = g tan(theta) - (k_drag / m) v
  FirstOrder   tello_sim.py の VelocityModel と同じ（むだ時間 + 一次遅れ，プリセット iseita_2026_12）
"""
import json
import math
import os
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


class TelloARX:
    name = "Tello (identified from hardware logs, 2026-12-02)"

    def __init__(self, path=os.path.join(HERE, "tello_arx_20261202.json"), dt=0.05):
        p = json.load(open(path))
        assert abs(p["dt"] - dt) < 1e-9, "ARX は dt = 0.05 s で同定してある"
        self.dt, self.na, self.nb, self.m = dt, p["na"], p["nb"], p["m"]
        self.th = {k: np.array(v) for k, v in p["theta"].items()}
        L = max(self.na, self.nb, self.m + 1)
        self.vh = [deque([0.0] * L, maxlen=L) for _ in range(2)]     # 新しい順
        self.uh = [deque([0.0] * L, maxlen=L) for _ in range(2)]

    def step(self, u):
        v = np.zeros(2)
        for i in range(2):
            self.uh[i].appendleft(float(u[i]))
            c = self.th["zero"] if abs(self.uh[i][self.m]) < 1e-6 else self.th["move"]
            x = np.r_[list(self.vh[i])[:self.na], list(self.uh[i])[:self.nb]]
            v[i] = float(c @ x)
            self.vh[i].appendleft(v[i])
        return v


class Crazyflie:
    name = "Crazyflie 2.x physics + firmware velocity PID (stick = velocity target)"
    M, G = 0.027, 9.81
    KF, DRAG = 3.16e-10, 9.1785e-7          # cf2x.urdf（推力係数・回転数あたりの空気抵抗）

    def __init__(self, dt=0.05, sub=50, kp=25.0, ki=1.0, lim_deg=20.0, wn=20.0, zeta=0.8, max_vxy=1.0):
        self.dt, self.h = dt, dt / sub
        self.sub = sub
        rpm_hover = math.sqrt(self.M * self.G / (4 * self.KF))
        self.kd = 4 * self.DRAG * rpm_hover                 # [N/(m/s)]
        self.kp, self.ki = math.radians(kp), math.radians(ki)
        self.lim = math.radians(lim_deg)
        self.wn, self.zeta, self.max_vxy = wn, zeta, max_vxy
        self.v = np.zeros(2)
        self.th = np.zeros(2)
        self.om = np.zeros(2)
        self.I = np.zeros(2)

    def step(self, u):
        vref = np.asarray(u, float) * self.max_vxy
        for _ in range(self.sub):
            e = vref - self.v
            self.I = np.clip(self.I + e * self.h, -self.lim / max(self.ki, 1e-9), self.lim / max(self.ki, 1e-9))
            th_ref = np.clip(self.kp * e + self.ki * self.I, -self.lim, self.lim)
            al = self.wn ** 2 * (th_ref - self.th) - 2 * self.zeta * self.wn * self.om
            self.om += al * self.h
            self.th += self.om * self.h
            a = self.G * np.tan(self.th) - self.kd / self.M * self.v
            self.v = self.v + a * self.h
        return self.v.copy()


class FirstOrder:
    name = "first order + dead time (tello_sim preset iseita_2026_12)"

    def __init__(self, dt=0.05, tau=(0.65, 0.74), dead=0.2, gain=(1.0, 1.0)):
        self.a = np.exp(-dt / np.array(tau))
        self.g = np.array(gain)
        n = int(round(dead / dt))
        self.buf = deque([np.zeros(2)] * (n + 1), maxlen=n + 1)
        self.v = np.zeros(2)

    def step(self, u):
        self.buf.append(np.asarray(u, float).copy())
        self.v = self.a * self.v + (1 - self.a) * self.g * self.buf[0]
        return self.v.copy()


MODELS = {"tello_arx": TelloARX, "crazyflie": Crazyflie, "first_order": FirstOrder}
