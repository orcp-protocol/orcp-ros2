"""Bring up the driver against REAL hardware — no simulator.

    ros2 launch orcp_ros2 robot_bringup.launch.py

This is the counterpart to sim_bringup.launch.py: same driver, but pointed at a
physical controller and with the ROS-layer watchdog ON by default.

Starts:
  - orcp_driver             connected to `port` (default /dev/ttyACM0)
  - robot_state_publisher   only if state_publisher:=true
  - foxglove_bridge         only if foxglove:=true

Then drive it from another terminal:
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

Arguments:
    port              controller device              (default /dev/ttyACM0)
    preset            SLOW | NORMAL                   (default SLOW)
    cmd_timeout       ROS-layer dead-man, seconds     (default 0.5, 0 disables)
    publish_rate      odometry publish rate, Hz       (default 20.0)
    status_rate       STATUS poll rate, Hz            (default 4.0)
    odom_frame        odometry frame id               (default odom)
    base_frame        robot base frame id             (default base_link)
    state_publisher   publish the URDF + wheel frames (default false)
    foxglove          start the websocket bridge      (default false)
    foxglove_port     bridge port                     (default 8765)

Both optional nodes default to FALSE so that the base case fits a small SBC —
a 512 MB board such as a Pi Zero 2 W cannot host the bridge and a gamepad at
once. Turn them on where there is room:

    ros2 launch orcp_ros2 robot_bringup.launch.py \\
        state_publisher:=true foxglove:=true

⚠️ /dev/ttyACM0 is a convenience default, not a reliable one. ACM numbering is
assignment order, so it moves as soon as a second CDC device is present. On any
system with more than one, write a udev rule keyed on the controller's USB
VID/PID and pass the resulting symlink:

    ros2 launch orcp_ros2 robot_bringup.launch.py port:=/dev/my-controller

⚠️ cmd_timeout is 0.5 s here and 0.0 in the driver itself. The driver's default
suits the simulator; a robot on the floor is the case the watchdog exists for.
With a GAMEPAD this costs nothing, because teleop_twist_joy publishes
continuously. With KEYBOARD teleop it turns driving into "keep pressing to keep
moving", which is a real nuisance — pass cmd_timeout:=0.0 to switch it off, and
know that you have switched off the thing that stops the robot when the command
source goes quiet.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration("port")
    preset = LaunchConfiguration("preset")
    cmd_timeout = LaunchConfiguration("cmd_timeout")
    publish_rate = LaunchConfiguration("publish_rate")
    status_rate = LaunchConfiguration("status_rate")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    state_publisher = LaunchConfiguration("state_publisher")
    foxglove = LaunchConfiguration("foxglove")
    foxglove_port = LaunchConfiguration("foxglove_port")

    args = [
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("preset", default_value="SLOW"),
        DeclareLaunchArgument("cmd_timeout", default_value="0.5"),
        DeclareLaunchArgument("publish_rate", default_value="20.0"),
        DeclareLaunchArgument("status_rate", default_value="4.0"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("state_publisher", default_value="false"),
        DeclareLaunchArgument("foxglove", default_value="false"),
        DeclareLaunchArgument("foxglove_port", default_value="8765"),
    ]

    driver = Node(
        package="orcp_ros2",
        executable="orcp_driver",
        name="orcp_driver",
        output="screen",
        parameters=[{
            # Declared as doubles in the node, so the strings that arrive from
            # the command line have to be typed explicitly or rclpy rejects
            # them. ParameterValue is what does that; a bare substitution here
            # fails at runtime, not at launch, which is a slow way to find out.
            "port": ParameterValue(port, value_type=str),
            "preset": ParameterValue(preset, value_type=str),
            "odom_frame": ParameterValue(odom_frame, value_type=str),
            "base_frame": ParameterValue(base_frame, value_type=str),
            "publish_rate": ParameterValue(publish_rate, value_type=float),
            "status_rate": ParameterValue(status_rate, value_type=float),
            "cmd_timeout": ParameterValue(cmd_timeout, value_type=float),
        }],
    )

    # Read unconditionally — it is a few KB, and keeping the file read out of
    # the conditional keeps a missing URDF a launch-time error either way.
    pkg = get_package_share_directory("orcp_ros2")
    with open(os.path.join(pkg, "urdf", "orcp_bot.urdf")) as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
        condition=IfCondition(state_publisher),
    )

    foxglove_bridge = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        output="screen",
        parameters=[{"port": ParameterValue(foxglove_port, value_type=int)}],
        condition=IfCondition(foxglove),
    )

    # No TimerAction: there is no PTY to wait for. The driver opens a device
    # that either exists or does not, and failing immediately is the useful
    # behaviour — a 2.5 s delay here would only hide a missing udev rule.
    return LaunchDescription(args + [
        driver,
        robot_state_publisher,
        foxglove_bridge,
    ])
