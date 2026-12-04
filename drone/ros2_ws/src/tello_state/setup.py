import os
from glob import glob

from setuptools import setup

package_name = "tello_state"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="taisei",
    maintainer_email="taisei040428@gmail.com",
    description="Tello＋OptiTrack の入口：mocap の剛体を自機の位置（/tello/pose）と障害物に直し，機体の状態（電池・温度）を見張る",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "pose_bridge = tello_state.pose_bridge:main",
            "obstacle_bridge = tello_state.obstacle_bridge:main",
            "link_monitor = tello_state.link_monitor:main",
        ],
    },
)
