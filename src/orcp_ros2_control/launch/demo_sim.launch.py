"""One-command demo: reference simulator + ros2_control stack, no hardware.

    ros2 launch orcp_ros2_control demo_sim.launch.py              # teleop-ready
    ros2 launch orcp_ros2_control demo_sim.launch.py demo:=square # self-running

This exists because bringing the stack up against the simulator used to take
three terminals and a hand-edited controllers file. The simulator reports a
track width of 0.175 where MC1 firmware reports 0.17655, and
diff_drive_controller takes geometry from a file rather than from the device —
so the override has to be made in two places at once or odometry is quietly
scaled wrong. config/sim_controllers.yaml is that second place, shipped.

What it starts:

  1. orcp-sim on a PTY at `port`, with the `mc1` profile so kin.wheel_radius
     reports 0.05 and the plugin's geometry check passes.
  2. A wait for the PTY symlink to appear. ⚠️ Not a fixed sleep: the plugin
     opens the port during on_init, and if the link is not there yet the
     hardware fails to initialise and no controller ever reaches active. The
     failure reads like a configuration problem and is really a race.
  3. The ordinary ros2_control_bringup.launch.py, pointed at the simulator.
  4. foxglove_bridge, so the robot can be watched at ws://localhost:8765.
  5. Optionally drive_square, which waits for odometry by itself.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler,
                            Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Poll for the simulator's PTY symlink. Written as a plain string with the path
# coming through the environment, rather than built out of substitutions, so
# there is no quoting to get wrong between Python, launch and bash.
WAIT_FOR_PORT = r"""
for _ in $(seq 1 200); do
    [ -e "$ORCP_PORT" ] && exit 0
    sleep 0.1
done
echo "demo_sim: $ORCP_PORT never appeared after 20s - did orcp-sim start?" >&2
exit 1
"""


def generate_launch_description():
    port = LaunchConfiguration("port")
    profile = LaunchConfiguration("profile")
    demo = LaunchConfiguration("demo")
    side = LaunchConfiguration("side")
    speed = LaunchConfiguration("speed")

    pkg = FindPackageShare("orcp_ros2_control")

    simulator = ExecuteProcess(
        cmd=["orcp-sim", "--profile", profile, "--link", port],
        output="both",
    )

    wait_for_port = ExecuteProcess(
        cmd=["bash", "-c", WAIT_FOR_PORT],
        additional_env={"ORCP_PORT": port},
        output="both",
    )

    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg, "launch", "ros2_control_bringup.launch.py"])),
        launch_arguments={
            "port": port,
            # ⚠️ Both halves of the geometry override. The launch argument
            # satisfies the plugin's check against the device; the controllers
            # file is what diff_drive_controller actually computes odometry
            # from. Setting only the first is the mistake this file prevents.
            "wheel_separation": "0.175",
            "wheel_radius": "0.05",
            "controllers": PathJoinSubstitution(
                [pkg, "config", "sim_controllers.yaml"]),
        }.items(),
    )

    foxglove = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        parameters=[{"port": 8765}],
        output="log",
    )

    # ⚠️ ParameterValue with an explicit value_type. A LaunchConfiguration is a
    # string, and a node that declared `side` as a double rejects "1.0" as the
    # wrong type — which surfaces as the node dying at startup, not as a
    # complaint about the launch argument.
    square = Node(
        package="orcp_ros2_control",
        executable="drive_square",
        output="both",
        parameters=[{
            "side": ParameterValue(side, value_type=float),
            "speed": ParameterValue(speed, value_type=float),
        }],
        condition=IfCondition(PythonExpression(["'", demo, "' == 'square'"])),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "port", default_value="/tmp/orcp",
            description="PTY symlink the simulator creates and the plugin opens."),
        DeclareLaunchArgument(
            "profile", default_value="mc1",
            description="orcp-sim device profile. mc1 reports wheel_radius=0.05, "
                        "which this package's default expects; the base profile "
                        "reports 0.049 and would need wheel_radius:=0.049 in both "
                        "the launch and the controllers file."),
        DeclareLaunchArgument(
            "demo", default_value="none",
            choices=["none", "square"],
            description="none leaves the stack idle for teleop. square runs the "
                        "closed-path odometry check and prints a closure error."),
        DeclareLaunchArgument(
            "side", default_value="1.0",
            description="Square side in metres, when demo:=square."),
        DeclareLaunchArgument(
            "speed", default_value="0.2",
            description="Forward speed in m/s, when demo:=square."),

        simulator,
        wait_for_port,
        foxglove,

        # Everything that talks to the device waits for the device to exist.
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=wait_for_port,
                on_exit=[stack, square],
            )
        ),

        # The simulator IS the device here. If it exits, the stack is talking to
        # a dead PTY and every later message is a symptom of that one fact, so
        # end the launch rather than fill the log with consequences.
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=simulator,
                on_exit=[Shutdown(reason="orcp-sim exited")],
            )
        ),
    ])
