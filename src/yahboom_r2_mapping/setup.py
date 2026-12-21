from glob import glob
import os

from setuptools import find_packages, setup


package_name = "yahboom_r2_mapping"

setup(
    name=package_name,
    version="1.0.2",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.*")),
        (os.path.join("share", package_name, "params"), glob("params/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="Chi Wei, Yeh",
    maintainer_email="yehchiwei.work@gmail.com",
    description="RTAB-Map, camera and EKF setup shared by Yahboom R2 exploration and teleop mapping.",
    license="Apache-2.0",
)
