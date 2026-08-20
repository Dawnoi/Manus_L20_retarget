"""Launch MANUS -> Wuji Retargeter -> L20 MuJoCo simulation, with no CAN driver."""
from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    controller_share = FindPackageShare("controller")
    l20_description_share = FindPackageShare("l20_description")
    project_root = EnvironmentVariable(
        "WUJI_L20_ROOT", default_value="/home/huangzizhe/work/wuji-l20-retarget"
    )
    manus_calibration_root = EnvironmentVariable(
        "MANUS_CALIBRATION_DIR",
        default_value=PathJoinSubstitution(
            [project_root, "src", "input_devices", "manus_input", "manus_ros2", "calibration"]
        ),
    )
    left_urdf_default = EnvironmentVariable(
        "L20_LEFT_URDF",
        default_value=PathJoinSubstitution(
            [l20_description_share, "urdf", "linkerhand_L20v10.1_left_wuji_compatible.urdf"]
        ),
    )
    left_calibration_default = EnvironmentVariable(
        "MANUS_LEFT_CALIBRATION",
        default_value=PathJoinSubstitution([manus_calibration_root, "Calibration_left.mcal"]),
    )
    return LaunchDescription([
        DeclareLaunchArgument("start_manus_publisher", default_value="true"),
        DeclareLaunchArgument("frame", default_value="body"),
        DeclareLaunchArgument(
            "manus_layout",
            default_value="l20_root_mcp",
            choices=("landmark", "metaglove_pro", "l20_root_mcp", "l20_cmc_mcp", "l20_native_25"),
        ),
        DeclareLaunchArgument("filter_alpha", default_value="1.0"),
        DeclareLaunchArgument("l20_left_urdf", default_value=left_urdf_default),
        DeclareLaunchArgument(
            "left_calibration_path",
            default_value=left_calibration_default,
        ),
        DeclareLaunchArgument(
            "retarget_config",
            default_value=PathJoinSubstitution(
                [controller_share, "config", "retarget_manus_l20_left.yaml"]
            ),
        ),
        DeclareLaunchArgument(
            "mujoco_pythonpath",
            default_value=EnvironmentVariable(
                "MUJOCO_PYTHONPATH",
                default_value="/home/huangzizhe/.conda/envs/xr/lib/python3.10/site-packages",
            ),
        ),
        DeclareLaunchArgument(
            "wuji_pythonpath",
            default_value=EnvironmentVariable(
                "WUJI_RETARGETING_PYTHONPATH",
                default_value="",
            ),
        ),
        DeclareLaunchArgument(
            "pin_cmeel_prefix",
            default_value=EnvironmentVariable(
                "PIN_CMEEL_PREFIX",
                default_value=(
                    "/home/huangzizhe/.conda/envs/xr/"
                    "lib/python3.10/site-packages/cmeel.prefix"
                ),
            ),
        ),
        DeclareLaunchArgument(
            "conda_retarget_site",
            default_value=EnvironmentVariable(
                "CONDA_RETARGET_SITE",
                default_value=(
                    "/home/huangzizhe/.conda/envs/xr/"
                    "lib/python3.10/site-packages"
                ),
            ),
        ),
        Node(
            package="manus_ros2",
            executable="manus_data_publisher",
            name="manus_data_publisher",
            output="screen",
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration("start_manus_publisher")),
            parameters=[
                {"load_calibration": True},
                {
                    "left_calibration_path": LaunchConfiguration("left_calibration_path"),
                },
            ],
        ),
        Node(
            package="controller",
            executable="manus_l20_mujoco_sim",
            name="manus_l20_mujoco_left",
            output="screen",
            emulate_tty=True,
            additional_env={
                "L20_LEFT_URDF": LaunchConfiguration("l20_left_urdf"),
                "PYTHONPATH": PythonExpression([
                    "'", LaunchConfiguration("mujoco_pythonpath"), ":",
                    LaunchConfiguration("pin_cmeel_prefix"), "/lib/python3.10/site-packages:",
                    LaunchConfiguration("conda_retarget_site"), ":",
                    LaunchConfiguration("wuji_pythonpath"), ":",
                    EnvironmentVariable("PYTHONPATH", default_value=""), "'",
                ]),
                "LD_LIBRARY_PATH": PythonExpression([
                    "'", LaunchConfiguration("pin_cmeel_prefix"), "/lib:",
                    EnvironmentVariable("LD_LIBRARY_PATH", default_value=""), "'",
                ]),
            },
            arguments=[
                "--side", "left",
                "--retarget-config", LaunchConfiguration("retarget_config"),
                "--urdf", LaunchConfiguration("l20_left_urdf"),
                "--landmarks-topic", "/manus/left/mediapipe_landmarks",
                "--frame", LaunchConfiguration("frame"),
                "--manus-layout", LaunchConfiguration("manus_layout"),
                "--filter-alpha", LaunchConfiguration("filter_alpha"),
            ],
        ),
    ])
