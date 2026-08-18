from glob import glob
import os

from setuptools import setup, find_packages

package_name = 'controller'
config_files = glob('config/**/*.yaml', recursive=True)

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + [
        (
            os.path.join('share', package_name, os.path.dirname(config_path)),
            [config_path],
        )
        for config_path in config_files
    ],
    install_requires=[
        'setuptools',
        'numpy>=1.24.0',
    ],
    zip_safe=True,
    maintainer='Wuji Robotics',
    maintainer_email='dev@wuji.com',
    description='Unified controller nodes — state machines supporting mode switching',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tianji_arm_controller = controller.tianji_arm_node:main',
            'wujihand_controller = controller.wujihand_node:main',
            'manus_l20_wuji_controller = controller.manus_l20_wuji_node:main',
            'manus_l20_hybrid_controller = controller.manus_l20_wuji_node:main',
            'manus_l20_mujoco_sim = controller.manus_l20_mujoco_sim:main',
            'manus_l20_thumb_zero_calibration = controller.manus_l20_thumb_zero_calibration:main',
            'l20_sdk_command_adapter = controller.l20_sdk_command_adapter:main',
        ],
    },
)
