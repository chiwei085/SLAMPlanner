from glob import glob
import os

from setuptools import find_packages, setup


package_name = "yahboom_r2_calibration"

setup(
    name=package_name,
    version="1.0.2",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "boards"), glob("boards/*")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="Chi Wei, Yeh",
    maintainer_email="yehchiwei.work@gmail.com",
    description="On-site camera calibration checks for the Yahboom R2.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "floor_calib = yahboom_r2_calibration.floor_calib:main",
            "apply = yahboom_r2_calibration.apply:main",
        ],
    },
)
