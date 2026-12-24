from setuptools import find_packages, setup
from glob import glob
import os

package_name = "simtofly_precision_landing"

setup(
    name=package_name,
    version="0.3.7",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="SIMTOFLY",
    maintainer_email="maintainer@example.com",
    description="Timestamp-paired precision landing tracking and MAVROS bridge.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "precision_landing_node = simtofly_precision_landing.precision_landing_node:main",
        "joint_state_adapter = simtofly_precision_landing.joint_state_adapter:main",
        "landing_target_bridge = simtofly_precision_landing.landing_target_bridge:main",
    ]},
)
