from glob import glob
import os
from setuptools import find_packages, setup

package_name = "changle_fsm_py"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="ROBOCON Team",
    maintainer_email="robocon@team.edu",
    description="Python YASMIN 6.1.4 FSM framework for ROBOCON 2026 Changle Weiyang (长乐未秧)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "changle_fsm_node = changle_fsm_py.fsm_node:main",
            "mock_robot_sim = changle_fsm_py.mock_robot_sim:main",
        ],
    },
)
