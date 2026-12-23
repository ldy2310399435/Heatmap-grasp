from glob import glob
import os

from setuptools import find_packages, setup


package_name = "estun_handeye_calibration"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "handeye_node = estun_handeye_calibration.handeye_node:main",
            "generate_charuco_board = estun_handeye_calibration.generate_charuco_board:main",
        ],
    },
)
