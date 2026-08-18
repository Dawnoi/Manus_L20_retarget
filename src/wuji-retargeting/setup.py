from glob import glob
import os

from setuptools import find_packages, setup


package_name = "wuji_retargeting"

setup(
    name=package_name,
    version="2026.8.3",
    packages=find_packages(),
    package_data={
        "wuji_retargeting": [
            "wuji-description/CHANGELOG.md",
            "wuji-description/LICENSE",
            "wuji-description/README.md",
            "wuji-description/hand/body/CMakeLists.txt",
            "wuji-description/hand/body/package.xml",
            "wuji-description/hand/body/launch/*",
            "wuji-description/hand/body/mjcf/*.xml",
            "wuji-description/hand/body/meshes/*/*.STL",
            "wuji-description/hand/body/rviz/*",
            "wuji-description/hand/body/urdf/*.urdf",
        ],
    },
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Wuji Robotics",
    maintainer_email="dev@wuji.com",
    description=(
        "Vendored Wuji hand retargeting and analytical IK optimizer "
        "for the MANUS L20 teleoperation stack"
    ),
    license="MIT",
)
