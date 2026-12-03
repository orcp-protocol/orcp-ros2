# orcp_ros2 — Changelog

---

## Unreleased

### Fixed — first connect after a host restart, and shutdown

- ⚠️ **The driver now leaves the controller quiet on shutdown.** It used to
  send only `STOP` before closing the port, so the controller kept streaming
  telemetry to nobody and, with no heartbeat, faulted. `destroy_node()` now
  sends `STOP`, `STREAM OFF` and `ENABLE OFF`, each attempted even if an
  earlier one fails.
- **The first `PING` is retried** (up to 3 attempts, 0.2 s apart) if the
  controller rejects it. After a session that ended uncleanly (crash, killed
  process, power loss) and a host restart, Linux opens the USB serial port with
  echo on; the still-streaming controller's telemetry is echoed back into its
  own line buffer, our `PING` is appended to it, and the controller answers
  `ERR BAD_CMD`. Symptom: the first launch after every restart died with
  `CommandError: BAD_CMD: parse error`, the second always worked. Proven on a
  Pi Zero 2 W with Motion Core MC1: one warning, then a normal connect.
- **No traceback on Ctrl-C.** `main()` called `rclpy.shutdown()` after
  `ros2 launch` had already shut the context down, which raised `RCLError`.
  It now calls `rclpy.try_shutdown()`.

### Added — `robot_bringup.launch.py`

⚠️ **Until now there was no launch file for real hardware.** `sim_bringup` and
`viz` both start `orcp-sim`, so every guide that said *"launch the robot"* was
describing a file that did not exist; the README's workaround was to
`ros2 run` the driver bare, which loses the watchdog and the optional nodes.

```bash
ros2 launch orcp_ros2 robot_bringup.launch.py
ros2 launch orcp_ros2 robot_bringup.launch.py state_publisher:=true foxglove:=true
```

Two defaults differ deliberately from the simulator path:

- **`port` defaults to `/dev/ttyACM0`.** ⚠️ A convenience, not a reliable
  default: ACM numbering is assignment order, so it moves as soon as a second
  CDC device is present. ➡️ On any system with more than one, write a udev rule
  keyed on the controller's VID/PID and pass `port:=/dev/<your-symlink>`.
- ⚠️ **`cmd_timeout` defaults to `0.5`, where the node itself defaults to
  `0.0`.** The node's default suits the simulator; a robot on the floor is the
  case the watchdog exists for. 📋 **With a gamepad this is free**, because
  `teleop_twist_joy` publishes continuously. **With keyboard teleop it makes
  driving "keep pressing to keep moving"** — pass `cmd_timeout:=0.0` to disable
  it, knowing that is what you are disabling.

⭐ **`state_publisher` and `foxglove` default to `false`** so the base case fits
a small SBC; a 512 MB board cannot host the bridge and a gamepad at once. Turn
them on where there is room.

📋 **No `TimerAction`.** The sim launch files wait 2.5 s for a PTY to appear;
there is nothing to wait for here, and a delay would only hide a missing udev
rule behind a slower failure.

### Added — gamepad packages and Cyclone DDS in the `Dockerfile`

`ros-jazzy-joy` and `ros-jazzy-teleop-twist-joy` were documented as
requirements but never installed, so the gamepad path needed an `apt-get`
inside a running container.

`ros-jazzy-rmw-cyclonedds-cpp` is now installed and
**`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` is set in the image.** The reason is
memory — Cyclone's resident set is smaller than Jazzy's default Fast DDS, which
matters at 512 MB. ⚠️ **Both ends of a DDS conversation must agree**, so a
machine on the default Fast DDS will not see this container's topics; that is
survivable only because the dashboard arrives over `foxglove_bridge`, which is
plain TCP and not DDS.

### ⚠️ Not yet proven on hardware

`robot_bringup.launch.py` is syntax-checked and its imports are the standard
ones, but **it has not been run.**

---

## 0.2.1 — 2026-10-14

Packaging only — no code change to the node.

### Added — MIT `LICENSE`

`0.2.0` was tagged without a licence file, so anyone checking out that tag
received an unlicensed repository. `package.xml` had declared MIT all along;
the file itself was missing.

### Fixed — `setup.py` version had drifted

It still said `0.1.0`, never having been bumped for `0.2.0`, so `colcon build`
produced a Python package whose metadata disagreed with `package.xml`. Both now
say `0.2.1`.

### Fixed — URDF wheel radius `0.049` → `0.050`

The URDF disagreed with the firmware default, so anything deriving odometry or
visualisation geometry from the model was off by 2 % against the board's own
kinematics.

### Why a new tag rather than moving `v0.2.0`

`v0.2.0` was already pushed, and adding a licence changes what is being
distributed. The guide tells readers to clone the default branch, which has
carried both of these since September; this tag is so a reader can pin a known
revision instead of tracking a branch that may move under them mid-setup.

### ⚠️ Requires `orcp>=0.2.0` — a correctness floor, not a preference

Declared in `setup.py`, `package.xml`, the `Dockerfile` and the README, because
a pin in only one of them is not a pin.

`orcp` 0.1.x used `serial.readline()`, which returns a **partial line** when its
timeout expires — so a telemetry push split mid-line and its tail was handed to a
waiting command as that command's response. **This node streams continuously and
polls `STATUS` on a timer, so it runs permanently in the exact condition that
triggers it**, and the failure gets worse with latency: worst over WiFi, on a
real robot.

Previously the package declared no dependency on `orcp` at all, so an install
could silently pick up a broken client.

### Added

* **`~/coast`** (`std_srvs/Trigger`) — stop by coasting to rest, after which the
  controller parks itself. A controller without the extension degrades to a
  brake, which is safe.
* **`~/hold`** (`std_srvs/Trigger`) — stop and actively hold position.
  A refused hold returns `success=False` with `"stopped, but NOT holding:
  <reason>"`. ⚠️ **The wording is deliberate: the STOP happened.** Only the hold
  was refused, and a message implying the robot is still moving would be worse
  than useless.

  ⚠️ **Position hold is a convenience, not a safety function.** It needs power, a
  live controller and working encoders, and releases on any power-stage fault.
  Do not use it as a parking brake on a gradient.

* **`/diagnostics` reports `hold` and `coast`**, and raises **ERROR** with
  `"position hold RELEASED (fault or timeout)"` when `hold=2`. The controller
  *was* holding position and is not any more, so on a gradient the robot may now
  be moving. ERROR rather than WARN because a released hold is not a degraded
  state — it is the absence of the thing being relied on.

  ⚠️ Both fields appear **only when the controller reports them**. Publishing
  `hold: 0` for a controller that cannot hold would read as "not holding right
  now", which is a different claim.

* `dropped_lines` surfaced in diagnostics when non-zero, so a link quietly
  delivering garbage is visible before it becomes a mystery.
