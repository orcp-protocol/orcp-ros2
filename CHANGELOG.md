# orcp-ros2 — Changelog

⚠️ **This repository now ships TWO packages**, and each entry below says which
one it is about. [`orcp_ros2`](src/orcp_ros2) is the `rclpy` node with a topic
interface; [`orcp_ros2_control`](src/orcp_ros2_control) is a `ros2_control`
hardware interface in C++. **They are alternatives, not companions** — see the
first entry under Unreleased.

---

## Unreleased

### Added — `orcp_ros2_control`, a `ros2_control` hardware interface *(new package)*

⚠️ **This is a second, parallel stack — run one or the other, never both.** Both
command the same controller and both publish `/odom` and the `odom→base_link`
transform, so running them together gives the device two writers and the TF tree
two sources for one edge. The `rclpy` node remains the simpler on-ramp and is
what the printable-robot and teaching material use; this package is for hosts
that want `diff_drive_controller`, and through it Nav2.

A `pluginlib` `SystemInterface` built on **orcp-cpp**, a plain-CMake C++ ORCP
client with no ROS dependency.

- **Command interfaces:** `velocity` on both wheel joints → ORCP `WHEEL`, which
  already takes rad/s per side.
- **State interfaces:** `velocity` always; **`position` integrated from `el`/`er`**,
  the cumulative encoder counts ORCP v1.2 §4 standardised.

⭐ **Position is the point of the exercise.** `diff_drive_controller` with
`position_feedback` integrates measured wheel travel instead of commanded
velocity, so odometry stops accumulating the gap between what was asked for and
what the wheels did.

#### Three things the specification forces

- ⚠️ **The count origin is arbitrary and the counter MAY wrap.** Motion Core MC1
  prints its `int64` totals through a `(long)` cast and wraps at 2³¹; the
  reference simulator sends unbounded Python integers. Only differences are
  used and a 32-bit wrap is folded back, so one implementation serves both.
- ⚠️ **Counts are discontinuous across a feedback fault**, because a disconnected
  encoder input counts electrical noise. The origin is **re-based** rather than
  integrated across the gap: travel there is genuinely unknown, and reporting
  none of it beats teleporting the pose.
- ⚠️ **`ENABLE` is a discontinuity too** — on MC1 it calls `encoder_resync()`.

📋 The re-base is armed with a **timestamp, not a flag**, and `read()` waits for a
frame that arrived *after* it. A frame from before the discontinuity carries
old-series counts; re-basing onto one would adopt a stale origin and then
integrate the real step on the next frame.

#### Geometry is checked against the device, and a mismatch refuses to configure

⚠️ **Wrong wheel geometry is the one error class that produces plausible,
self-consistent, wrong odometry**, with nothing in the logs to say so. A
`ros2_control` component cannot own the wheel→body conversion — the controller
does, from `controllers.yaml` — so the component reads `kin.wheel_radius` and
`kin.track_width` off the controller and refuses to configure when they disagree
with the URDF:

```
GEOMETRY MISMATCH: the URDF declares wheel_radius=0.05 but the controller
reports kin.wheel_radius=0.049 — 2.04% out. [...] Measure the robot, then set
BOTH the xacro property and controllers.yaml to the true value; do not assume
the device is right either.
```

➡️ **Set both places.** Overriding the launch argument alone satisfies the
component while leaving `diff_drive_controller` scaling odometry by the
unoverridden value — the exact failure the check exists to prevent.

#### No encoders

A URDF asking for `position` against a controller reporting
`kin.counts_per_rev=0` **fails to configure with a message naming the cause**,
which is louder than letting `diff_drive_controller` report an interface it
cannot claim. ➡️ To run such a platform you need **both** steps: remove the
`position` state interfaces from the URDF **and** set `position_feedback: false`
in `controllers.yaml`. Doing only the first leaves the controller demanding
position and stopping with `Unable to activate controller 'diff_drive_controller'
since the state interface 'left_wheel_joint/position' is not available.`

#### Lifecycle and faults

- **Telemetry starts at CONFIGURE, not activate.** `ros2_control` defines
  INACTIVE as a state where states can still be read, and does call `read()`
  there, so a component streaming only while active reports its link dead every
  inactive cycle.
- ⚠️ **A fault latches.** `write()` refuses to command while one is held and says
  `Deactivate and activate the component to recover`. A robot should not
  re-enable itself after a feedback fault. ⚠️ **Deactivating a hardware component
  does not deactivate the controllers claiming it** (measured on Jazzy — they
  stay `active` with interfaces `[claimed]`), so re-activating the component is
  enough to resume.
- **The component parks the robot on every teardown path** — `STOP`, `ENABLE OFF`
  and heartbeat shutdown before `close()`, including a shutdown from INACTIVE, a
  failed `on_configure`, and an unwind through `on_error`. ⚠️ Previously the
  board's heartbeat watchdog did the stopping, which works but is a **Level 2
  feature a controller MAY be configured without** — a plugin that leans on it
  leans on something the protocol does not promise. Verified on MC1 over USB:
  `enabled=False fault=None`, where every run used to end `fault=HEARTBEAT`.
- ⚠️ **`PRESET` can arm the motors by itself**, so configure issues a `DISABLE`
  afterwards. MC1's SLOW branch sets `state.enabled = true` and calls
  `motor_enable_drivers(true)`, so `preset:=SLOW` otherwise left the board
  actuating from the moment it was configured — before any controller was
  active and while `ros2_control` reported the component INACTIVE. Nothing moved,
  because an untouched board holds a zero target, but *nothing moved* is not
  *nothing could*.

#### `write()` does not block the control loop

⚠️ **Waiting for the `WHEEL` acknowledgement cannot fit a control period.** At
115200 baud a ~120-character `! STREAM` frame holds the link for 10.4 ms, so a
command issued mid-frame waits out the remainder before its reply can begin.
Measured on MC1 at 50 Hz: `write()` took **21–23 ms against a 20 ms budget**,
with `read()` at 40–52 µs and `update()` at 77–907 µs, and the loop overran five
times in one run. The entire cost was that one wait.

`write()` now drains the previous cycle's reply, reports any rejection from it,
and sends with `wheel_async()`. 📋 A rejection therefore surfaces 20 ms late; the
alternative was not "rejections reported immediately" but "deadlines missed every
cycle", and a velocity command is a level rather than a delta, so a late or lost
reply costs nothing.

#### Deliberately absent

📋 **No `cmd_timeout` parameter.** `diff_drive_controller` already has
`cmd_vel_timeout`, and two watchdogs on one command path race — whichever fires
first makes the other's timeout meaningless. `stream_timeout` covers the
different question of whether the link is alive.

#### Requirements

- ⚠️ **`hardware_interface` 4.x.** Will not compile against 3.x.
- ⚠️ **orcp-cpp 0.2 or newer**, for `wheel_async()`. **orcp-cpp is not published**,
  so a plain `git clone` of this workspace cannot satisfy it. A miss **skips this
  package rather than failing the build** — `colcon build` stays green and warns
  on stderr, so anyone who only wants the `rclpy` node is unaffected. Build it
  with `scripts/install_orcp_cpp.sh /path/to/orcp-cpp`, and pass
  `-DORCP_REQUIRE_CPP=ON` to turn the skip into a hard error, as CI should.

📋 Parameters, URDF notes and bring-up are documented in
[the package README](src/orcp_ros2_control/README.md).

### Added — a one-command demo that needs no hardware *(`orcp_ros2_control`)*

```bash
ros2 launch orcp_ros2_control demo_sim.launch.py demo:=square
```

Starts the reference simulator, waits for its PTY, brings the stack up against
it, starts `foxglove_bridge`, drives a closed 1 m square and prints how far from
the start the robot believes it ended up.

**`config/sim_controllers.yaml`** — the simulator's track width as a shipped
file. ⚠️ This closes a trap the previous instructions walked straight into. The
simulator reports `track_width=0.175` where MC1 firmware reports `0.17655`, and
the override has to be made in **two** places: the launch argument, which the
plugin checks against the device, and the controllers file, which is what
`diff_drive_controller` actually computes odometry from. The README used to tell
you to `sed` the second one into `/tmp`; get only the first and the geometry
check passes while yaw stays scaled by 0.9 %, with nothing in any log to say so.

**`scripts/drive_square.py`** — closed-loop on odometry *position*, not on a
stopwatch. A timed profile measures the command path and nothing else: with a
wheel radius 5 % wrong it still "succeeds" and merely draws a smaller square.
Driving each leg until odometry says the leg is done, then closing back on the
origin, turns a geometry error into a closure error in millimetres.

⚠️ **Two bugs were found and fixed by running it, both of which made a correct
stack look broken:**

- `diff_drive_controller` limits deceleration as well as acceleration, so a leg
  that commands full speed and then stops dead coasts `v²/2a` past its target
  *after* the command reaches zero — at the default turn rate, **6° on every
  corner**. Each leg now tapers proportionally into its target.
- A leg stops as soon as it is *within* tolerance, so it stops **short by up to
  the tolerance** — the tolerance is a systematic undershoot, not a band. With
  per-corner targets that residual accumulates. Turn targets are now
  **cumulative** heading from the start of the profile, so a corner that falls
  short is corrected by the next one instead of carried.

Together those took the simulator's closure error from **28.4 mm / −2.22°** to
**3.5 mm / −0.16°**. The first set of numbers was measuring the demo's own
stopping rule and would have been read as odometry drift.

**`wheel_velocity_controller`** in both controllers files — a
`velocity_controllers/JointGroupVelocityController`, declared but not activated,
which passes rad/s straight through to the two wheels with no kinematics in the
way. Handing the interfaces between it and `diff_drive_controller` at runtime is
the thing the `rclpy` node structurally cannot do, and the refusal when you ask
for both at once is the framework making two-writers-on-one-device
unrepresentable rather than merely discouraged:

```
Unable to activate controller 'wheel_velocity_controller' since the command
interface 'left_wheel_joint/velocity' is currently claimed by another controller.
```

### Added — `scripts/bridge_hardware_test.sh`, staged hardware bring-up *(both packages)*

Six stages — `scan`, `link`, `stack`, `spin`, `floor`, `stall` — taking a board
from "is it on the network" to a calibration run and an encoder-fault recovery.

⚠️ **The motion stages refuse to run without a terminal to confirm at**, by
design, and refuse when something else already holds the board. A tty does not
refuse a second opener, so two clients share one board silently, each eating the
other's replies; the symptom is commands timing out at random while a bare `PING`
sometimes works, which reads like a flaky link rather than a second client.

📋 Each stage reports its own numbers rather than asking the operator to judge by
eye, and every helper either returns a reading or fails honestly — never a zero
it cannot justify.

### Added — `ros2_control`, controllers and orcp-cpp in the `Dockerfile`

`ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-xacro`,
`build-essential`, `cmake` and `git`.

**orcp-cpp is now built into the image**, cloned from
[`orcp-protocol/orcp-cpp`](https://github.com/orcp-protocol/orcp-cpp) and pinned
to a tag via `--build-arg ORCP_CPP_REF` (default `v0.2.0`). It was published on
2026-12-18; before that it had to be mounted from a sibling checkout, which is
why the demo above can be one command and the earlier instructions could not be.

⚠️ **Pinned to a tag, not a branch**, deliberately. `find_package(orcp 0.2)`
states a floor rather than a pin, so an image tracking `main` would silently
change what the plugin was compiled against with nothing in the `Dockerfile`
changing to say so.

`scripts/install_orcp_cpp.sh` stays, and is now the path for working *on*
orcp-cpp: mount your checkout and rebuild over the installed copy when you want
your edits rather than a release.

### ⚠️ Verification status for `orcp_ros2_control`

**Proven on Motion Core MC1 hardware:** link and `stack` bring-up at 50 Hz;
a floor calibration run measuring **+1.66 %** against a tape measure, inside the
±2 % band already used for the chassis, with **zero control-loop overruns**;
and an encoder-disconnect run in which the board faulted in 500 ms, the plugin
re-based **11 ms** later, and odometry was **bit-identical across both the
disconnect and the reconnect** — no step reported for travel that did not happen.

**Proven against the reference simulator:** the no-encoder degradation path in
all four of its configurations, and an odometry cross-check against the `rclpy`
node over an identical command profile — position-integration and
velocity-integration agree to **0.011 % on speed and 0.033 % on yaw rate**, which
is real evidence both are right, since the two paths share no code.

**The demo, end to end, 2026-12-24:** `demo_sim.launch.py demo:=square` from a
clean image build — simulator up, both controllers `active`, two `velocity`
command interfaces and two `velocity` + two `position` state interfaces
exported, square driven, **3.5 mm closure over 3.99 m travelled (0.087 %)**.
Controller handover verified in both directions, including the refusal when both
controllers are asked for at once, and per-wheel commanding confirmed on the
wire (`WHEEL commanded: left=2.0000 right=0.0000 rad/s`). A parameterised run
(`side:=0.5`) closed to **1.8 mm**.

`drive_square` also drives the `rclpy` node, over `/cmd_vel` as a bare `Twist`,
which makes the two stacks comparable on one profile: **2.2 mm closure** on the
same 0.5 m square. ⚠️ Run against that node **without** arming it first, every
leg times out — which is the `ENABLE` asymmetry recorded above, now reported as
a diagnostic naming the cause rather than as a robot that silently does nothing.

⚠️ **Two gaps remain:**

- The `spin` stage has not been re-run since the `PRESET` arming fix above
  changed the behaviour of the one preset `spin` uses. Needs someone at the
  robot.
- The square demo has only run against the simulator, which is **noiseless** —
  3.5 mm is the profile's own residual and a floor on what the demo can resolve,
  not a measurement of any real robot. On hardware the number will be larger,
  and the gap between it and a tape measure is the part that means something.

### Fixed — first connect after a host restart, and shutdown *(`orcp_ros2`)*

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

### Added — `robot_bringup.launch.py` *(`orcp_ros2`)*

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

### ⚠️ Not yet proven on hardware *(`orcp_ros2`)*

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
