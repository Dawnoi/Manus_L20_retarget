"""Launch MANUS -> Wuji Retargeter -> LinkerHand L20, including CAN driver."""
from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    controller_share = FindPackageShare("controller")
    project_root = EnvironmentVariable(
        "WUJI_L20_ROOT", default_value="/home/huangzizhe/work/wuji-l20-retarget"
    )
    left_retarget_default = PathJoinSubstitution(
        [controller_share, "config", "retarget_manus_l20_left.yaml"]
    )
    right_retarget_default = PathJoinSubstitution(
        [controller_share, "config", "retarget_manus_l20_right.yaml"]
    )
    left_command_default = PathJoinSubstitution(
        [controller_share, "config", "l20_command_left.yaml"]
    )
    right_command_default = PathJoinSubstitution(
        [controller_share, "config", "l20_command_right.yaml"]
    )

    arguments = [
        DeclareLaunchArgument("start_manus_publisher", default_value="true"),
        # Local hardware topology: MANUS left glove -> left L20 on can0.
        DeclareLaunchArgument("left_enabled", default_value="true"),
        DeclareLaunchArgument("right_enabled", default_value="false"),
        DeclareLaunchArgument("start_left_l20_driver", default_value="true"),
        DeclareLaunchArgument("start_right_l20_driver", default_value="true"),
        # The driver always starts with a dry-run hand. Explicitly opt in to
        # CAN output only after the physical hand, topic, and safe pose check.
        DeclareLaunchArgument("enable_l20_hardware", default_value="false"),
        DeclareLaunchArgument(
            "l20_sdk_root",
            default_value=EnvironmentVariable(
                "L20_SDK_ROOT",
                default_value=(
                    "/home/huangzizhe/ManusSDK_v3.1.1/l20_thumb_ik/"
                    "third_party/linkerhand-python-sdk"
                ),
            ),
        ),
        # Select the vendor SDK's L20 CAN protocol. G20 is a different
        # 20-channel hand and must never be the default for an L20 launch.
        DeclareLaunchArgument("l20_hand_joint", default_value="L20"),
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
                    "/home/huangzizhe/.conda/envs/dex-retargeting/"
                    "lib/python3.10/site-packages/cmeel.prefix"
                ),
            ),
        ),
        DeclareLaunchArgument(
            "conda_retarget_site",
            default_value=EnvironmentVariable(
                "CONDA_RETARGET_SITE",
                default_value=(
                    "/home/huangzizhe/.conda/envs/dex-retargeting/"
                    "lib/python3.10/site-packages"
                ),
            ),
        ),
        DeclareLaunchArgument("l20_can", default_value="can0"),
        DeclareLaunchArgument(
            "l20_left_urdf",
            default_value=EnvironmentVariable(
                "L20_LEFT_URDF",
                default_value=(
                    "/home/huangzizhe/下载/linkerhand_L20_V10.1--URDF_1785310008741/"
                    "linkerhand_L20_V10.1_left.urdf/urdf/"
                    "linkerhand_L20v10.1_left_wuji_compatible.urdf"
                ),
            ),
        ),
        DeclareLaunchArgument(
            "l20_right_urdf",
            default_value=EnvironmentVariable(
                "L20_RIGHT_URDF",
                default_value=(
                    "/home/huangzizhe/下载/linkerhand_L20_V10.1--URDF_1785310008741/"
                    "linkerhand_L20_V10.1_right.urdf/urdf/"
                    "linkerhand_L20v10.1_right.urdf"
                ),
            ),
        ),
        DeclareLaunchArgument("left_retarget_config", default_value=left_retarget_default),
        DeclareLaunchArgument("right_retarget_config", default_value=right_retarget_default),
        DeclareLaunchArgument("left_command_config", default_value=left_command_default),
        DeclareLaunchArgument("right_command_config", default_value=right_command_default),
        DeclareLaunchArgument("left_command_topic", default_value="/l20/left/command"),
        DeclareLaunchArgument("right_command_topic", default_value="/l20/command"),
        DeclareLaunchArgument("left_landmarks_topic", default_value="/manus/left/mediapipe_landmarks"),
        DeclareLaunchArgument("right_landmarks_topic", default_value="/manus/right/mediapipe_landmarks"),
        DeclareLaunchArgument("estop_topic", default_value="/l20/estop"),
        DeclareLaunchArgument("control_rate", default_value="60.0"),
        DeclareLaunchArgument("watchdog_timeout", default_value="0.30"),
        DeclareLaunchArgument("manus_layout", default_value="metaglove_pro"),
    ]

    manus_publisher = Node(
        package="manus_ros2",
        executable="manus_data_publisher",
        name="manus_data_publisher",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration("start_manus_publisher")),
    )

    def controller_node(
        side: str,
        enabled_arg: str,
        retarget_arg: str,
        command_arg: str,
        topic_arg: str,
        landmarks_topic_arg: str,
    ):
        return Node(
            package="controller",
            executable="manus_l20_wuji_controller",
            name=f"manus_l20_wuji_{side}",
            output="screen",
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration(enabled_arg)),
            additional_env={
                "L20_LEFT_URDF": LaunchConfiguration("l20_left_urdf"),
                "L20_RIGHT_URDF": LaunchConfiguration("l20_right_urdf"),
                "PYTHONPATH": PythonExpression([
                    "'", LaunchConfiguration("pin_cmeel_prefix"), "/lib/python3.10/site-packages:",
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
                "--side", side,
                "--retarget-config", LaunchConfiguration(retarget_arg),
                "--command-config", LaunchConfiguration(command_arg),
                "--command-topic", LaunchConfiguration(topic_arg),
                "--landmarks-topic", LaunchConfiguration(landmarks_topic_arg),
                "--estop-topic", LaunchConfiguration("estop_topic"),
                "--control-rate", LaunchConfiguration("control_rate"),
                "--watchdog-timeout", LaunchConfiguration("watchdog_timeout"),
                "--manus-layout", LaunchConfiguration("manus_layout"),
            ],
        )

    def l20_driver_node(side: str, hand_enabled_arg: str, driver_enabled_arg: str, topic_arg: str):
        return Node(
            package="l20_driver",
            executable="driver_node",
            name=f"l20_driver_{side}",
            output="screen",
            emulate_tty=True,
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration(hand_enabled_arg), "' == 'true' and '",
                LaunchConfiguration(driver_enabled_arg), "' == 'true'",
            ])),
            parameters=[{
                "command_topic": LaunchConfiguration(topic_arg),
                "joint_states_topic": f"/l20/{side}/joint_states",
                "hand_side": side,
                "hand_joint": LaunchConfiguration("l20_hand_joint"),
                "can": LaunchConfiguration("l20_can"),
                "sdk_root": LaunchConfiguration("l20_sdk_root"),
                "enable_hardware": LaunchConfiguration("enable_l20_hardware"),
            }],
        )

    return LaunchDescription(arguments + [
        manus_publisher,
        controller_node(
            "left", "left_enabled", "left_retarget_config", "left_command_config", "left_command_topic",
            "left_landmarks_topic",
        ),
        controller_node(
            "right", "right_enabled", "right_retarget_config", "right_command_config", "right_command_topic",
            "right_landmarks_topic",
        ),
        l20_driver_node(
            "left", "left_enabled", "start_left_l20_driver", "left_command_topic"
        ),
        l20_driver_node(
            "right", "right_enabled", "start_right_l20_driver", "right_command_topic"
        ),
    ])
