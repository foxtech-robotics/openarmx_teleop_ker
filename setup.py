from pathlib import Path

from setuptools import find_packages, setup

package_name = "openarmx_teleop_ker"
config_files = sorted(
    str(path)
    for pattern in ("*.yaml", "*.yml")
    for path in Path("config").glob(pattern)
)

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        # Install every YAML configuration found under config/. New config
        # files are picked up automatically on the next colcon build.
        (f"share/{package_name}/config", config_files),
        (f"share/{package_name}/launch", ["launch/teleop_ker.launch.py"]),
    ],
    install_requires=[
        "setuptools",
        "numpy",
        "pyusb",
        "PyYAML",
    ],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "openarmx_teleop_ker = openarmx_teleop_ker.node:main",
        ],
    },
)
