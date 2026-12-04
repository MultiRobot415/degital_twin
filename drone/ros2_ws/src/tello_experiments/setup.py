import os
from glob import glob

from setuptools import setup

package_name = "tello_experiments"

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
    description="Tello の計測：入力の特性（ステップ応答・ランダム励起）と学習データ（x, u, d）を集める",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "excite_random = tello_experiments.excite_random:main",
            "step_response = tello_experiments.step_response:main",
            "di_excite = tello_experiments.di_excite:main",
            "replay_experiment = tello_experiments.replay_experiment:main",
            "collect_real_rollouts = tello_experiments.collect_real_rollouts:main",
            "plot_rollouts = tello_experiments.plot_rollouts:main",
        ],
    },
)
