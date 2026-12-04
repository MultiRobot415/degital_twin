import os
from glob import glob

from setuptools import setup

package_name = "msdtcbf_safety"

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
    description="安全フィルタ（機体に依存しない）：ノミナルの指令 /cmd_vel_nom を確率的な離散時間 CBF で安全な /cmd_vel に直す。torch 入りの python で起動する",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "di_filter_node = msdtcbf_safety.di_filter_node:main",
        ],
    },
)
