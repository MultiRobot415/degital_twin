import os
from glob import glob

from setuptools import setup

package_name = "msdtcbf_nominal"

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
    description="ノミナルの制御（機体に依存しない）：目標へ向かう速度指令を /cmd_vel_nom に出す（P 制御・GNN 方策）",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "position_controller = msdtcbf_nominal.position_controller:main",
        ],
    },
)
