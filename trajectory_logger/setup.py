from glob import glob
import os

from setuptools import find_packages, setup


package_name = "trajectory_logger"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Project Maintainers",
    maintainer_email="ros@example.com",
    description="Timestamped Gazebo ground-truth frame conversion and raw observation logging.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "trajectory_logger = trajectory_logger.trajectory_logger:main",
            "trajectory_evaluator = trajectory_logger.trajectory_evaluator:main",
        ],
    },
)
