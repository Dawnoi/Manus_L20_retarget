"""Launch the hybrid MANUS L20 command path in MuJoCo, without a CAN driver."""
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
    left_calibration_default = EnvironmentVariable(
        "MANUS_LEFT_CALIBRATION",
        default_value=PathJoinSubstitution([manus_calibration_root, "Calibration_left.mcal"]),
    )
    ergonomics_root = EnvironmentVariable(
        "MANUS_L20_ERGONOMICS_ROOT",
        default_value=PathJoinSubstitution([controller_share, "config", "ergonomics"]),
    )
    local_left_urdf = PathJoinSubstitution(
        [l20_description_share, "urdf", "linkerhand_L20v10.1_left_wuji_compatible.urdf"]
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
        DeclareLaunchArgument("root_gamma", default_value="1.0"),
        DeclareLaunchArgument("tip_gamma", default_value="1.0"),
        DeclareLaunchArgument("ergonomics_fingers", default_value=""),
        DeclareLaunchArgument("thumb_sim_mode", default_value="angles"),
        DeclareLaunchArgument("ergonomics_calibration_root", default_value=ergonomics_root),
        DeclareLaunchArgument("l20_left_urdf", default_value=EnvironmentVariable("L20_LEFT_URDF", default_value=local_left_urdf)),
        DeclareLaunchArgument("left_calibration_path", default_value=left_calibration_default),
        DeclareLaunchArgument("mujoco_pythonpath", default_value=EnvironmentVariable("MUJOCO_PYTHONPATH", default_value="/home/huangzizhe/.conda/envs/xr/lib/python3.10/site-packages")),
        DeclareLaunchArgument("wuji_pythonpath", default_value=EnvironmentVariable("WUJI_RETARGETING_PYTHONPATH", default_value="")),
        DeclareLaunchArgument("pin_cmeel_prefix", default_value=EnvironmentVariable("PIN_CMEEL_PREFIX", default_value="/home/huangzizhe/.conda/envs/xr/lib/python3.10/site-packages/cmeel.prefix")),
        DeclareLaunchArgument("conda_retarget_site", default_value=EnvironmentVariable("CONDA_RETARGET_SITE", default_value="/home/huangzizhe/.conda/envs/xr/lib/python3.10/site-packages")),
        Node(
            package="manus_ros2", executable="manus_data_publisher", name="manus_data_publisher",
            output="screen", emulate_tty=True,
            condition=IfCondition(LaunchConfiguration("start_manus_publisher")),
            parameters=[{"load_calibration": True}, {"left_calibration_path": LaunchConfiguration("left_calibration_path")}],
        ),
        Node(
            package="controller", executable="manus_l20_mujoco_sim", name="manus_l20_hybrid_mujoco_left",
            output="screen", emulate_tty=True,
            additional_env={
                "L20_LEFT_URDF": LaunchConfiguration("l20_left_urdf"),
                "PYTHONPATH": PythonExpression(["'", LaunchConfiguration("mujoco_pythonpath"), ":", LaunchConfiguration("pin_cmeel_prefix"), "/lib/python3.10/site-packages:", LaunchConfiguration("conda_retarget_site"), ":", LaunchConfiguration("wuji_pythonpath"), ":", EnvironmentVariable("PYTHONPATH", default_value=""), "'"]),
                "LD_LIBRARY_PATH": PythonExpression(["'", LaunchConfiguration("pin_cmeel_prefix"), "/lib:", EnvironmentVariable("LD_LIBRARY_PATH", default_value=""), "'"]),
            },
            arguments=[
                "--side", "left",
                "--retarget-config", PathJoinSubstitution([controller_share, "config", "retarget_manus_l20_left.yaml"]),
                "--command-config", PathJoinSubstitution([controller_share, "config", "l20_command_left.yaml"]),
                "--urdf", LaunchConfiguration("l20_left_urdf"),
                "--landmarks-topic", "/manus/left/mediapipe_landmarks",
                "--sim-command-topic", "/l20/left/sim_command",
                "--frame", LaunchConfiguration("frame"),
                "--manus-layout", LaunchConfiguration("manus_layout"),
                "--filter-alpha", LaunchConfiguration("filter_alpha"),
                "--finger-flexion-calibration", PathJoinSubstitution([LaunchConfiguration("ergonomics_calibration_root"), "finger_flexion_ergonomics_left_calibration.yaml"]),
                "--finger-yaw-calibration", PathJoinSubstitution([LaunchConfiguration("ergonomics_calibration_root"), "finger_yaw_ergonomics_left_calibration.yaml"]),
                "--root-gamma", LaunchConfiguration("root_gamma"),
                "--tip-gamma", LaunchConfiguration("tip_gamma"),
                "--ergonomics-fingers", LaunchConfiguration("ergonomics_fingers"),
                "--thumb-sim-mode", LaunchConfiguration("thumb_sim_mode"),
            ],
        ),
    ])
