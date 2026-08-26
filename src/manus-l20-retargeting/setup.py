from setuptools import setup


package_name = "manus_l20_retargeting"

setup(
    name=package_name,
    version="2026.8.3",
    packages=[
        "manus_l20_retargeting",
        "manus_l20_retargeting.opt",
        "manus_l20_retargeting.viz",
    ],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=[
        "setuptools",
        "numpy>=1.24.0",
        "nlopt",
        "pin>=4.0.0",
        "pyyaml",
        "scipy>=1.11.0",
    ],
    python_requires=">=3.10",
    zip_safe=True,
    maintainer="Wuji Robotics",
    maintainer_email="dev@wuji.com",
    description="Analytical MANUS-to-L20 retargeting and IK optimizer",
    license="MIT",
)
