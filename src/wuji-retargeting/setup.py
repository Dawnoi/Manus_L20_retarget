from setuptools import setup


package_name = "wuji_retargeting"

setup(
    name=package_name,
    version="2026.8.3",
    # Keep description/URDF directories as package data. Some of them contain
    # __init__.py files upstream, but names such as ``wuji-description`` are
    # not importable Python package names and confuse colcon's setup.py parser.
    packages=[
        "wuji_retargeting",
        "wuji_retargeting.opt",
        "wuji_retargeting.viz",
    ],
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
    install_requires=[
        "setuptools",
        "numpy>=1.21.0",
        "nlopt",
        "pin>=3.8.0",
        "pyyaml",
        "scipy>=1.11.0",
        "wuji-sdk>=0.10.0",
    ],
    extras_require={
        "video": ["mediapipe", "opencv-python"],
        "realsense": ["mediapipe", "opencv-python", "pyrealsense2"],
        "zed": ["mediapipe", "opencv-python", "pyzed"],
        "tuning": ["mujoco>=3.6"],
    },
    python_requires=">=3.10",
    zip_safe=True,
    maintainer="Wuji Robotics",
    maintainer_email="dev@wuji.com",
    description=(
        "Vendored Wuji hand retargeting and analytical IK optimizer "
        "for the MANUS L20 teleoperation stack"
    ),
    license="MIT",
)
