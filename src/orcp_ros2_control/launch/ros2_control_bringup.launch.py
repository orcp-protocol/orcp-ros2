"""Bring up the ORCP ros2_control stack.

Starts controller_manager with the ORCP hardware interface, then spawns
joint_state_broadcaster and diff_drive_controller.

⚠️ Do not run this alongside orcp_ros2's sim_bringup.launch.py or
robot_bringup.launch.py. Both stacks command the same controller and both
publish /odom and the odom->base_link transform, so running them together gives
the device two writers and the TF tree two sources for one edge.

Drive it with:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard \\
        --ros-args -r /cmd_vel:=/diff_drive_controller/cmd_vel
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    port = LaunchConfiguration("port")
    preset = LaunchConfiguration("preset")
    counts_per_rev = LaunchConfiguration("counts_per_rev")
    stream_rate = LaunchConfiguration("stream_rate")
    wheel_radius = LaunchConfiguration("wheel_radius")
    wheel_separation = LaunchConfiguration("wheel_separation")
    controllers = LaunchConfiguration("controllers")

    pkg = FindPackageShare("orcp_ros2_control")

    robot_description = Command([
        "xacro ",
        PathJoinSubstitution([pkg, "urdf", "orcp_bot_ros2_control.urdf.xacro"]),
        " port:=", port,
        " preset:=", preset,
        " counts_per_rev:=", counts_per_rev,
        " stream_rate:=", stream_rate,
        " wheel_radius:=", wheel_radius,
        " wheel_separation:=", wheel_separation,
    ])

    # ⚠️ ParameterValue with value_type=str, not the bare Command. Without it
    # launch tries to guess the parameter's type and a URDF beginning with "<"
    # is not reliably guessed as a string.
    from launch_ros.parameter_descriptions import ParameterValue
    robot_description_param = {
        "robot_description": ParameterValue(robot_description, value_type=str)
    }

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description_param, controllers],
        output="both",
    )

    # Publishes the robot's shape and the base_link->wheel transforms. The
    # wheel joint angles come from joint_state_broadcaster, which is why the
    # wheels actually turn in RViz/Foxglove with this stack and do not with the
    # fixed-joint visualisation URDF.
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description_param],
        output="both",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller"],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "port",
            default_value="/tmp/orcp",
            description="Device path, or socket://host:port for a network bridge.",
        ),
        DeclareLaunchArgument(
            "preset",
            default_value="NORMAL",
            description="ORCP preset. NORMAL is heartbeat-gated; the plugin starts "
                        "the heartbeat itself when this is NORMAL.",
        ),
        DeclareLaunchArgument(
            "counts_per_rev",
            default_value="0",
            description="Override the controller's kin.counts_per_rev. 0 means ask "
                        "the controller.",
        ),
        DeclareLaunchArgument(
            "stream_rate",
            default_value="50",
            description="Telemetry rate in Hz. Keep at or above the "
                        "controller_manager update_rate.",
        ),
        # ⚠️ Geometry is passed to the plugin ONLY so it can check it against
        # kin.wheel_radius and kin.track_width on the device and refuse to start
        # when they disagree. diff_drive_controller is what actually uses these
        # numbers, and it reads them from the controllers file — so overriding
        # them here WITHOUT also overriding that file gets you a plugin that
        # passes its check while the controller still scales odometry wrongly.
        DeclareLaunchArgument(
            "wheel_radius",
            default_value="0.05",
            description="Wheel radius in metres. Must match kin.wheel_radius on "
                        "the device AND the controllers file.",
        ),
        DeclareLaunchArgument(
            "wheel_separation",
            default_value="0.17655",
            description="Wheel separation in metres. Must match kin.track_width "
                        "on the device AND the controllers file. Override for a "
                        "device that rounds its stored config, such as the "
                        "reference simulator (0.177).",
        ),
        DeclareLaunchArgument(
            "controllers",
            default_value=PathJoinSubstitution([pkg, "config", "controllers.yaml"]),
            description="Controller configuration file.",
        ),
        control_node,
        robot_state_publisher,
        # Sequenced rather than parallel: diff_drive_controller is spawned only
        # once joint_state_broadcaster is up, so a failure to claim interfaces
        # is reported against one controller at a time instead of as two
        # simultaneous errors.
        joint_state_broadcaster_spawner,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[diff_drive_spawner],
            )
        ),
    ])
