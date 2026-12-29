from setuptools import setup
import os
from glob import glob

package_name = "twsbr_bringup"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ME6615 Group",
    maintainer_email="me6615@hust.edu.vn",
    description="ROS 2 closed-loop controllers (PID, LQR, MPC, RL+Shield) for TWSBR.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "controller_node = twsbr_bringup.controller_node:main",
        ],
    },
)
