from setuptools import find_packages, setup
package_name = "simtofly_thermal_diagnosis"
setup(
    name=package_name, version="1.0.0",
    packages=find_packages(exclude=["test", "tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools", "numpy", "opencv-python", "matplotlib"],
    zip_safe=True, maintainer="SIMTOFLY",
    maintainer_email="maintainer@example.com",
    description="Modular thermal analysis and power-line diagnosis pipeline.",
    license="MIT",
    entry_points={"console_scripts": [
        "thermal-diagnosis = simtofly_thermal_diagnosis.cli:main",
        "tc001-live-test = simtofly_thermal_diagnosis.live_test:main",
    ]},
)