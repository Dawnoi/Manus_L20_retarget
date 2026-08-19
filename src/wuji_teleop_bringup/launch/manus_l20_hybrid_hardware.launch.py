"""Launch hybrid MANUS L20 control with the L20 CAN driver."""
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
    local_sdk_root = PathJoinSubstitution([project_root, "vendor", "l20_sdk"])
    return LaunchDescription([
        DeclareLaunchArgument("start_manus_publisher", default_value="true"),
        DeclareLaunchArgument("start_controller", default_value="true"),
        DeclareLaunchArgument("start_l20_driver", default_value="true"),
        # Hardware stays opt-in even though this launch includes the driver.
        DeclareLaunchArgument("enable_l20_hardware", default_value="false"),
        DeclareLaunchArgument("l20_can", default_value="can0"),
        DeclareLaunchArgument("control_rate", default_value="60.0"),
        DeclareLaunchArgument(
            "manus_layout",
            default_value="l20_root_mcp",
            choices=("landmark", "metaglove_pro", "l20_root_mcp", "l20_cmc_mcp", "l20_native_25"),
        ),
        DeclareLaunchArgument("root_gamma", default_value="1.0"),
        DeclareLaunchArgument("tip_gamma", default_value="1.0"),
        DeclareLaunchArgument("ergonomics_fingers", default_value=""),
        DeclareLaunchArgument("debug_thumb_command", default_value="false"),
        DeclareLaunchArgument("thumb_zero_calibration", default_value=""),
        DeclareLaunchArgument("ergonomics_calibration_root", default_value=ergonomics_root),
        DeclareLaunchArgument("l20_sdk_root", default_value=EnvironmentVariable("L20_SDK_ROOT", default_value=local_sdk_root)),
        DeclareLaunchArgument("l20_left_urdf", default_value=EnvironmentVariable("L20_LEFT_URDF", default_value=local_left_urdf)),
        DeclareLaunchArgument("left_calibration_path", default_value=left_calibration_default),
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
            package="controller", executable="manus_l20_hybrid_controller", name="manus_l20_hybrid_left",
            output="screen", emulate_tty=True,
            condition=IfCondition(LaunchConfiguration("start_controller")),
            additional_env={
                "L20_LEFT_URDF": LaunchConfiguration("l20_left_urdf"),
                "PYTHONPATH": PythonExpression(["'", LaunchConfiguration("pin_cmeel_prefix"), "/lib/python3.10/site-packages:", LaunchConfiguration("conda_retarget_site"), ":", LaunchConfiguration("wuji_pythonpath"), ":", EnvironmentVariable("PYTHONPATH", default_value=""), "'"]),
                "LD_LIBRARY_PATH": PythonExpression(["'", LaunchConfiguration("pin_cmeel_prefix"), "/lib:", EnvironmentVariable("LD_LIBRARY_PATH", default_value=""), "'"]),
            },
            arguments=[
                "--side", "left",
                "--retarget-config", PathJoinSubstitution([controller_share, "config", "retarget_manus_l20_left.yaml"]),
                "--command-config", PathJoinSubstitution([controller_share, "config", "l20_command_left.yaml"]),
                "--command-topic", "/l20/left/command",
                "--manus-layout", LaunchConfiguration("manus_layout"),
                "--control-rate", LaunchConfiguration("control_rate"),
                "--finger-flexion-calibration", PathJoinSubstitution([LaunchConfiguration("ergonomics_calibration_root"), "finger_flexion_ergonomics_left_calibration.yaml"]),
                "--finger-yaw-calibration", PathJoinSubstitution([LaunchConfiguration("ergonomics_calibration_root"), "finger_yaw_ergonomics_left_calibration.yaml"]),
                "--root-gamma", LaunchConfiguration("root_gamma"),
                "--tip-gamma", LaunchConfiguration("tip_gamma"),
                "--ergonomics-fingers", LaunchConfiguration("ergonomics_fingers"),
                "--thumb-zero-calibration", LaunchConfiguration("thumb_zero_calibration"),
                "--debug-thumb-command", LaunchConfiguration("debug_thumb_command"),
                "--disable-command-limiter",
            ],
        ),
        Node(
            package="controller", executable="l20_sdk_command_adapter", name="l20_sdk_command_adapter_left",
            output="screen", emulate_tty=True,
            arguments=[
                "--input-topic", "/l20/left/command",
                "--output-topic", "/l20/left/sdk_command",
                "--debug-thumb-command", LaunchConfiguration("debug_thumb_command"),
            ],
        ),
        Node(
            package="l20_driver", executable="driver_node", name="l20_driver_left",
            output="screen", emulate_tty=True,
            condition=IfCondition(LaunchConfiguration("start_l20_driver")),
            parameters=[{
                "command_topic": "/l20/left/sdk_command",
                "joint_states_topic": "/l20/left/joint_states",
                "hand_side": "left",
                "hand_joint": "L20",
                "can": LaunchConfiguration("l20_can"),
                "sdk_root": LaunchConfiguration("l20_sdk_root"),
                "enable_hardware": LaunchConfiguration("enable_l20_hardware"),
                # The driver's e-stop bypasses the command adapter, so its
                # local safe pose uses the SDK's swapped thumb layout.
                "safe_command": [0, 255, 255, 255, 255, 255, 163, 129, 86, 62, 128, 255, 255, 255, 255, 255, 255, 255, 255, 255],
            }],
        ),
    ])
