# orcp-ros2

ROS 2 driver for [ORCP](https://github.com/orcp-protocol/orcp)-compliant motor
controllers. A `rclpy` node bridges ROS 2 to a controller using the
[`orcp`](https://github.com/orcp-protocol/orcp-python) Python client library.

It works against real hardware **or**, with no hardware at all, the
[ORCP simulator](https://github.com/orcp-protocol/orcp-sim) — so you can develop
and prove the whole stack on a laptop.

## Two stacks, one controller

This workspace holds two independent ways to drive an ORCP device. Pick one.

| | [`orcp_ros2`](src/orcp_ros2) | [`orcp_ros2_control`](src/orcp_ros2_control) |
|---|---|---|
| Interface | topics: `/cmd_vel`, `/wheel` | `ros2_control` interfaces |
| Odometry from | integrated **velocity** | integrated **wheel position** (`el`/`er`) |
| Needs encoders | no | yes, for position |
| Nav2 / controller stack | not usable | usable |
| Language | Python (`rclpy`) | C++ (`orcp-cpp` + ros2_control) |

> [!WARNING]
> **Never run both.** Both command the same controller and both publish `/odom`
> and the `odom`→`base_link` transform, so running them together gives the device
> two writers and the TF tree two sources for one edge. The symptom is a robot
> that drifts or stutters, not an error message.

The `rclpy` node below is the simpler on-ramp and is what the Frindo and
teaching material depend on. For `diff_drive_controller`, Nav2, or anything else
in the standard control stack, see
[`src/orcp_ros2_control`](src/orcp_ros2_control/README.md).

**To see the `ros2_control` stack work with no hardware and no setup**, build
the image and run one command:

```bash
docker build -t orcp-ros2:jazzy .
docker run --rm -it -v "$PWD":/work/orcp-ros2 orcp-ros2:jazzy bash -lc '
    colcon build && source install/setup.bash &&
    ros2 launch orcp_ros2_control demo_sim.launch.py demo:=square'
```

That starts the reference simulator, brings the stack up against it, drives a
closed 1 m square and prints how far from the start the robot thinks it ended
up. There are [three demos](src/orcp_ros2_control/README.md#demos), none of
which need a robot: the self-running square, keyboard teleop, and handing the
wheels between controllers at runtime.

## What the node does

`orcp_driver`:

| Interface | Kind | Type | Purpose |
|-----------|------|------|---------|
| `/cmd_vel` | subscribe | `geometry_msgs/Twist` | unicycle command → `CMD_VEL` |
| `/wheel` | subscribe | `std_msgs/Float64MultiArray` | `[left, right]` rad/s → `WHEEL` |
| `/odom` | publish | `nav_msgs/Odometry` | dead-reckoned pose + velocity |
| `/battery_state` | publish | `sensor_msgs/BatteryState` | battery voltage |
| `/diagnostics` | publish | `diagnostic_msgs/DiagnosticArray` | full `STATUS` (fault, estop, mode, duties, …) |
| `odom → base_link` | publish | TF | robot pose transform |
| `~/stop` | service | `std_srvs/Trigger` | immediate `STOP` |
| `~/enable` | service | `std_srvs/SetBool` | `ENABLE ON`/`OFF` |

Parameters: `port` (controller location), `preset` (`SLOW`/`NORMAL` — settable at
runtime to switch presets; `NORMAL` auto-starts a heartbeat), `odom_frame`,
`base_frame`, `publish_rate`, `status_rate`, `cmd_timeout` (see below).

Runtime configuration (`GET`/`SET`/`SAVE`/`LOAD`/`DEFAULTS`) is intentionally not
exposed; use the controller's own config tooling for that.

### Command watchdog (`cmd_timeout`)

A **ROS-layer dead-man**, separate from the controller's own heartbeat. If
`cmd_timeout > 0`, the driver calls `STOP` when no `/cmd_vel` or `/wheel` message
has arrived within that many seconds. **Default `0.0` (disabled).**

```bash
ros2 param set /orcp_driver cmd_timeout 0.5      # stop if commands go silent > 0.5 s
# or at launch:  ros2 run orcp_ros2 orcp_driver --ros-args -p cmd_timeout:=0.5
```

Why it's separate from the heartbeat: in `NORMAL` the driver sends an ORCP
heartbeat (`HB`) every 100 ms so the controller knows the *host link* is alive —
but `HB` also resets the controller's command timeout, so the controller will
**hold the last commanded velocity** as long as the driver is running. The
`cmd_timeout` watchdog stops the robot when the *command source* (teleop, nav
stack, …) goes quiet, even though the link is still up. Recommended for `NORMAL`
/ autonomous use; with keyboard teleop it turns driving into "keep sending to
keep moving" (a tap-to-go feel), so leave it disabled if you don't want that.

Examples:

```bash
ros2 topic pub /wheel std_msgs/msg/Float64MultiArray "{data: [4.0, 4.0]}"   # drive straight
ros2 service call /orcp_driver/stop std_srvs/srv/Trigger "{}"               # stop
ros2 service call /orcp_driver/enable std_srvs/srv/SetBool "{data: true}"   # enable
ros2 param set /orcp_driver preset NORMAL                                    # switch preset
```

## Running on Linux (native ROS 2)

With ROS 2 Jazzy installed and `orcp` (+ optionally `orcp-sim`) on your Python path:

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch orcp_ros2 sim_bringup.launch.py          # sim + driver
# in another terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard  # drive with the keyboard
```

> [!NOTE]
> That build **skips `orcp_ros2_control`**, because its C++ client `orcp-cpp` is
> a sibling repo that a clone of this workspace does not bring with it. The build
> stays green and `orcp_ros2` is unaffected; you'll see one warning saying the
> package was skipped. Only building the ros2_control stack? See
> [its README](src/orcp_ros2_control/README.md#building).

## Running on macOS / Windows (containerised)

ROS 2 has no native macOS build, so run it in a Linux container. The included
`Dockerfile` builds an image with ROS 2 Jazzy, the teleop app, and our libraries'
dependencies.

```bash
# one-time: build the dev image (from this repo's root)
docker build -t orcp-ros2-dev .

# start a container with this repo mounted; -p publishes the Foxglove port (below)
docker run -dit --init --name orcp -p 8765:8765 -v /path/to/orcp:/work orcp-ros2-dev sleep infinity

# install the ORCP libraries into the container (from PyPI)
docker exec orcp pip install --break-system-packages "orcp>=0.2.0" "orcp-sim>=0.2.0"
#   …or, if you're developing the libraries themselves, install them editable
#   from source instead (mount their repos next to orcp-ros2 under /work first):
#   docker exec orcp pip install --break-system-packages --no-deps -e /work/orcp-python -e /work/orcp-sim

# build the ROS 2 package
docker exec orcp bash -lc 'source /opt/ros/jazzy/setup.bash && cd /work/orcp-ros2 && colcon build --symlink-install'
```

Then use it (each command in its own terminal; `-it` gives an interactive shell):

```bash
# Terminal 1 — simulator + driver
docker exec -it orcp bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /work/orcp-ros2/install/setup.bash; \
   ros2 launch orcp_ros2 sim_bringup.launch.py'

# Terminal 2 — keyboard teleop (publishes /cmd_vel)
docker exec -it orcp bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /work/orcp-ros2/install/setup.bash; \
   ros2 run teleop_twist_keyboard teleop_twist_keyboard'

# Terminal 3 (optional) — watch the robot move
docker exec -it orcp bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /work/orcp-ros2/install/setup.bash; \
   ros2 topic echo /odom --field pose.pose.position'
```

## Visualization (Foxglove)

To *see* the robot move in 3D, use [Foxglove](https://foxglove.dev) — it connects
to ROS 2 over a websocket, so it needs no X11/GUI forwarding (ideal on macOS).

Launch the sim + driver **plus** the robot model and a Foxglove bridge:

```bash
docker exec -it orcp bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /work/orcp-ros2/install/setup.bash; \
   ros2 launch orcp_ros2 viz.launch.py'
```

This also runs `foxglove_bridge` on port **8765** (published to your host by the
`docker run -p 8765:8765` above). Then in Foxglove (the web app at
https://app.foxglove.dev or the desktop app):

1. **Open connection** → choose the **"Foxglove WebSocket"** connection type.
   > ⚠️ Not "Rosbridge" — that's a different protocol/server. We run
   > `foxglove_bridge`, which is the *Foxglove WebSocket* type.
2. URL: **`ws://localhost:8765`** → **Open**.
3. Add a **3D** panel and set its **fixed frame** to **`odom`**. You'll see the
   robot — a blue box with two wheels.
4. Drive it with the keyboard teleop (a separate terminal) and watch it move:
   ```bash
   docker exec -it orcp bash -lc \
     'source /opt/ros/jazzy/setup.bash; source /work/orcp-ros2/install/setup.bash; \
      ros2 run teleop_twist_keyboard teleop_twist_keyboard'
   ```

> If the browser app refuses to connect to `ws://localhost` from an `https://`
> page (mixed-content blocking), use the **Foxglove desktop app** — same steps,
> no restriction.

## Targeting real hardware

Skip the simulator and point the driver at a real controller:

```bash
ros2 run orcp_ros2 orcp_driver --ros-args -p port:=/dev/ttyACM0
# or over WiFi/TCP:
ros2 run orcp_ros2 orcp_driver --ros-args -p port:=socket://192.168.4.1:3333
```

## License

MIT — see [LICENSE](src/orcp_ros2/LICENSE).
