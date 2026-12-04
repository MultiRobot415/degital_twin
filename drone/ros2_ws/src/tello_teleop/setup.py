import os
from glob import glob

from setuptools import setup

package_name = "tello_teleop"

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
    description="Tello の操縦：キーボードで速度指令と離着陸（単機・複数機）",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "keyboard_teleop = tello_teleop.keyboard_teleop:main",
            "multiagent_teleop = tello_teleop.multiagent_teleop:main",
        ],
    },
)
