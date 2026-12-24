# orcp_ros2_control

A `ros2_control` hardware interface for ORCP motor controllers, so
`diff_drive_controller` — and through it Nav2 and the rest of the standard
control stack — can drive an ORCP device.

**Want to see it work before reading any of this?** Everything below is
reference material; [the demos](#demos) need no hardware and one command.

## Which stack to run

This repository now contains **two independent ways** to drive the same
controller:

| | `orcp_ros2` (rclpy node) | `orcp_ros2_control` (this package) |
|---|---|---|
| Interface | topics: `/cmd_vel`, `/wheel` | `ros2_control` interfaces |
| Odometry | integrates **velocity**, in the node | integrates **wheel position**, in `diff_drive_controller` |
| Needs encoders | no | yes, for position |
| Nav2 / controller stack | not usable | usable |
| Dependencies | Python only | C++, `orcp-cpp`, ros2_control |

> [!WARNING]
> **They are mutually exclusive — never run both.** Both command the same
> controller and both publish `/odom` and the `odom`→`base_link` transform.
> Running them together gives the device two writers and the TF tree two sources
> for one edge, and the symptom is a robot that drifts or stutters rather than an
> error message.

The rclpy node remains the simpler on-ramp and is what the Frindo and teaching
material depend on. Use this package when you want the standard control stack.

## What it exports

Per wheel joint:

- **Command:** `velocity` (rad/s) → ORCP `WHEEL`
- **State:** `velocity` (rad/s) from the controller's own measurement
- **State:** `position` (rad), integrated from the cumulative encoder counts
  that ORCP v1.2 §4 standardised as `el`/`er`

`position` is what makes this worth having: `diff_drive_controller` with
`position_feedback: true` integrates measured wheel travel rather than commanded
velocity, so odometry no longer accumulates the error between what was asked for
and what the wheels did.

Measured against the reference simulator over a 20 s steady-state window at a
commanded 0.25 m/s, reported odometry was **0.2498 m/s** — 0.1% off. The device's
own telemetry was separately checked for self-consistency over the same kind of
run: distance from `el`/`er` counts and distance from integrating `vl`/`vr` agreed
to **0.02%** (1.3774 m against 1.3777 m), so the counts, the velocities and the
conversion here all tell the same story.

## Encoder counts

The plugin reads `kin.counts_per_rev` from the controller over the protocol, so
nothing is hardcoded, and converts counts to radians itself. Three details are
worth knowing because they are the difference between odometry that works and
odometry that looks plausible and is wrong:

**The origin is arbitrary and the counter may wrap.** v1.2 §4 says so
explicitly, and the two implementations this is verified against differ: MC1
prints its `int64_t` totals through a `(long)` cast and wraps at 2³¹, while the
reference simulator sends unbounded Python integers. The plugin uses only
differences and folds a 32-bit wrap back into a small delta, so one
implementation serves both. The known limit is that a single-sample jump larger
than 2³¹ counts is read as a wrap — at 1440 counts/rev that is about 1.5 million
wheel revolutions inside one frame, so it does not arise in practice.

**Position is discontinuous across a feedback fault.** After an `ENCODER_STALL`
the counts may have advanced arbitrarily, because a disconnected input counts
electrical noise. The plugin re-bases its origin instead of integrating across
the gap, which loses the travel that happened during the fault — that travel is
genuinely unknown, and reporting none of it is the honest answer. The
alternative is teleporting the pose estimate.

**`ENABLE` is also a discontinuity.** MC1's `ENABLE` calls `encoder_resync()`,
which discards the delta pending on the device. The plugin therefore re-bases on
every `ENABLE` it issues, not only on a fault.

## No encoders?

A controller configured with `kin.counts_per_rev=0` must not emit `el`/`er` at
all (v1.2 §4), because no count is defined. On such a platform:

- remove the `position` state interfaces from the `<ros2_control>` block, **and**
- set `position_feedback: false` in `controllers.yaml`.

> [!IMPORTANT]
> Both steps are needed. Removing the interfaces alone is not enough: this
> package ships `position_feedback: true`, so `diff_drive_controller` goes on
> demanding position and refuses to activate with
> `Unable to activate controller 'diff_drive_controller' since the state
> interface 'left_wheel_joint/position' is not available.` That is a correct,
> loud failure rather than a bug, but it looks like one if you have only done
> half the change. Verified against the reference simulator with
> `kin.counts_per_rev=0` on 2026-12-16: with both steps the stack comes up
> velocity-only; with only the first it stops exactly as quoted.

If the URDF asks for `position` and the controller reports no counts, the plugin
**fails to configure**, naming the cause, and `resource_manager` reports
`Failed to 'configure' hardware 'orcp'` with no controller reaching active.
That is deliberate: the alternative would be silently reporting a wheel
position nothing measured.

> [!NOTE]
> The capability check happens at **configure** time, not at export time. In
> `hardware_interface` 4.x the framework creates interface handles from the URDF
> before any hardware is configured, so a component cannot decide at export time
> whether its device has encoders — the link is not open yet. Checking the URDF
> declaration against the device at configure is both what the framework allows
> and the louder failure.

## Parameters

Set in the `<hardware>` block of the URDF.

| Parameter | Default | Meaning |
|---|---|---|
| `port` | *(required)* | Device path, or `socket://host:port` for a network bridge |
| `baudrate` | `115200` | Serial baud rate; ignored for a socket |
| `preset` | `NORMAL` | ORCP preset. Any name the controller accepts, including a vendor one |
| `heartbeat_interval` | `0.1` | Seconds between `HB`, when the preset needs one |
| `stream_rate` | `50` | Telemetry rate (Hz). Keep at or above `update_rate` |
| `stream_timeout` | `0.5` | How stale telemetry may get before `read()` reports the link dead |
| `timeout` | `2.0` | Command round-trip timeout |
| `counts_per_rev` | `0` | Override the controller's value; `0` means ask it |
| `left_wheel_joint` | *(order)* | Which joint is the left wheel |
| `right_wheel_joint` | *(order)* | Which joint is the right wheel |

Name the two joints explicitly. Getting the sides the wrong way round is silent:
the robot turns the wrong way and odometry disagrees with reality in a way that
reads like a calibration fault. Omit them and the plugin takes URDF declaration
order and logs which joint it took as which.

> [!NOTE]
> There is deliberately **no `cmd_timeout`** here, unlike the rclpy node.
> `diff_drive_controller` already has `cmd_vel_timeout`, and two watchdogs on one
> command path race — whichever fires first makes the other's timeout
> meaningless. `stream_timeout` covers the different question of whether the
> *link* is alive.

## Lifecycle notes

Telemetry starts at **configure**, not at activate. `ros2_control` defines
INACTIVE as a state in which states can still be read, and the framework does
call `read()` there — a component that streams only while active reports its link
dead on every inactive cycle and drives itself into `on_error`. `ENABLE` and the
heartbeat do belong to activate, and `STOP`/`DISABLE` to deactivate.

The encoder re-base is armed with a **timestamp**, not a flag, and `read()` waits
for a frame that arrived after it. A frame received before the discontinuity
carries counts from the old series; re-basing onto it would adopt a stale origin
and then integrate the real step on the following frame — precisely the jump the
re-base exists to suppress.

## The heartbeat is not inferred from the preset name

The plugin asks the controller. ORCP §9 makes heartbeat monitoring an
independent safety feature that a preset *may* require, declared per preset in
the `PRESET` response — not implied by the preset being the "full" one. On the
reference simulator:

```
OK PRESET name=SLOW   timeout_ms=0   enable_required=0 hb_required=0 duty_limit=0.300
OK PRESET name=NORMAL timeout_ms=250 enable_required=1 hb_required=1 duty_limit=0.900
```

Guessing from the name is wrong in both directions. A Level 1 full preset
reports `hb_required=0` and needs none, so a host that assumes otherwise sends
traffic the controller ignores. The direction that hurts is the other one: a
vendor preset under any name may require a heartbeat, and a host that sends none
has its motors cut part way through a drive.

If the controller does not declare the field at all, the plugin sends a
heartbeat anyway and says so in the log. An unnecessary heartbeat costs a few
bytes per interval; a missing required one stops the robot.

## Behaviour on a fault

A `! FAULT` push is authoritative: §6.3 means the motors have already stopped.
The plugin latches the fault, logs it as an error, and stops sending `WHEEL` —
the controller would reject every command until it is re-enabled, so sending
them would only produce one `ERR` per cycle. State keeps flowing so the stack
stays up. Recovery is a deactivate/activate cycle of the hardware component,
which re-issues `ENABLE`.

## Control rate and the blocking write

`write()` sends `WHEEL` and waits for the response, inside the control cycle.
Measured against the reference simulator over a PTY, with telemetry streaming at
50 Hz and the heartbeat running, that round trip costs:

| | ms |
|---|---|
| median | 0.28 |
| p95 | 0.42 |
| p99 | 0.51 |
| max | 1.36 |

So the wait is not what limits `update_rate` — 50 Hz leaves a 20 ms budget and
the call uses under 1 ms of it.

> [!WARNING]
> Those are **simulator numbers over a pseudo-terminal, and they are a floor, not
> a prediction for hardware.** A real 115200-baud serial link needs roughly 6 ms
> just to shift the bytes of a command and its reply, before the controller has
> done anything, and a TCP bridge over WiFi adds a variable amount more. Measure
> on the actual link before raising `update_rate`, and treat an "Overrun
> detected!" warning from the controller_manager as the signal that the cycle no
> longer fits.

> [!NOTE]
> A container without `CAP_SYS_NICE` cannot get FIFO real-time scheduling —
> `controller_manager` says so at startup — so occasional overruns there are
> scheduling noise rather than evidence about this code.

## The URDF is not the visualisation URDF

`urdf/orcp_bot_ros2_control.urdf.xacro` is a different model from
`orcp_ros2/urdf/orcp_bot.urdf`, and the difference is not cosmetic: that one
declares both wheel joints `type="fixed"`, because it exists only to give
`robot_state_publisher` a shape to draw. A fixed joint has no degree of freedom,
so `ros2_control` cannot attach interfaces to it and `joint_state_broadcaster`
has nothing to publish. The wheels here are `continuous` with an explicit
`<axis>`.

## Building

Needs [`orcp-cpp`](https://github.com/orcp-protocol/orcp-cpp) installed where
`find_package(orcp)` can see it. It is a sibling repo rather than a package in
this workspace: plain CMake, deliberately free of any ROS dependency so a
non-ROS host can use the same client. **The `Dockerfile` builds it into the
image**, pinned to a tag, so this repo alone is enough:

```bash
docker build -t orcp-ros2:jazzy .

docker run --rm -it -v "$PWD":/work/orcp-ros2 orcp-ros2:jazzy bash

# inside the container:
cd /work/orcp-ros2 && colcon build --packages-select orcp_ros2_control
source install/setup.bash
```

To work *on* `orcp-cpp` rather than against a release, mount your checkout and
rebuild it over the installed copy:

```bash
docker run --rm -it \
    -v "$PWD":/work/orcp-ros2 \
    -v "$PWD/../orcp-cpp":/work/orcp-cpp \
    orcp-ros2:jazzy bash -lc '/work/orcp-ros2/scripts/install_orcp_cpp.sh && colcon build'
```

> [!IMPORTANT]
> **Without `orcp-cpp`, this package is skipped rather than failed.** `colcon
> build` finishes cleanly and the Python node in [`orcp_ros2`](../orcp_ros2)
> builds as normal — but nothing here is built or installed, so the hardware
> interface is simply not there. The only sign is a warning in the build output,
> which colcon summarises as `1 package had stderr output`.
>
> That is deliberate: `orcp-cpp` is not a ROS package and is not on rosdep, so
> `git clone && colcon build` cannot satisfy it unaided, and a hard failure
> would break the build for people who only want the Python node. In CI, or any
> time a silent skip would hide a real break, turn it back into an error:
>
> ```bash
> colcon build --cmake-args -DORCP_REQUIRE_CPP=ON
> ```

> [!IMPORTANT]
> Built against the **`hardware_interface` 4.x** API, where the framework creates
> interface handles from the URDF and a component reaches them by name through
> `set_state()`/`get_command()`. The older API — overriding
> `export_state_interfaces()` to return a vector the component owns — is
> deprecated there and is not used here. On an older Jazzy sync with
> `hardware_interface` 3.x this package will not compile.

## Demos

Three, none of which need a robot. All of them assume you are in the container
with the workspace built and `install/setup.bash` sourced — see
[Building](#building).

| Demo | Command | What it shows |
|---|---|---|
| [**Self-running square**](#self-running-square) | `ros2 launch orcp_ros2_control demo_sim.launch.py demo:=square` | The whole chain, end to end, ending in a closure error in millimetres. Start here. |
| [**Teleop**](#teleop) | `ros2 launch orcp_ros2_control demo_sim.launch.py` | The same stack left idle so you can drive it yourself and watch it in Foxglove. |
| [**Controller switching**](#driving-one-wheel-at-a-time) | `ros2 control switch_controllers …` | Handing the wheels between `diff_drive_controller` and per-wheel velocity control at runtime — the thing the rclpy node structurally cannot do. |

Each runs against `orcp-sim`. To point any of them at real hardware, see
[Real hardware](#real-hardware) — the launch file is the same, with `port:=`
changed and the geometry overrides dropped.

### Self-running square

```bash
ros2 launch orcp_ros2_control demo_sim.launch.py demo:=square
```

That starts the reference simulator, waits for its PTY to appear, brings up the
stack against it, starts `foxglove_bridge` on `ws://localhost:8765`, and drives
a closed 1 m square — then prints how far from the start the robot believes it
ended up:

```
================================================================
  drive_square — 1 lap(s), 1.000 m nominal side
================================================================
  start      x=+0.0000  y=+0.0000  yaw=  +0.000 deg
  finish     x=+0.0006  y=+0.0034  yaw=  -0.160 deg

  sides      0.9982, 0.9982, 0.9980, 0.9985  m
  turns      +89.87, +90.01, +90.05, +90.01  deg
  perimeter  3.9929 m travelled

  CLOSURE    3.5 mm from the start point
             0.087% of distance travelled
  HEADING    -0.16 deg from the start heading
================================================================
```

(Measured against `orcp-sim --profile mc1` in the container on 2026-12-24.
The simulator is noiseless, so this number is the *profile's* own residual and
a floor on what the demo can resolve — on hardware it will be larger, and the
difference is the real odometry error.)

> [!IMPORTANT]
> **The closure error is the robot's own estimate closing on itself.** A small
> number says the odometry is *self-consistent* — the same counts integrated
> twice agree. It does **not** say the robot is where it claims. On hardware,
> run the same demo and measure the real gap with a tape: the difference
> between the two numbers is the part that matters, and it is the only way to
> catch a wheel radius that is wrong in the same direction on both wheels.

`drive_square` takes the profile as parameters, so the same demo doubles as a
calibration run — a longer side exercises the straights, more laps accumulate
the turns:

```bash
ros2 run orcp_ros2_control drive_square --ros-args \
    -p side:=2.0 -p laps:=3 -p speed:=0.15
```

It can also drive the **rclpy node** for a side-by-side comparison, whose topics
and message type both differ. ⚠️ That node never issues `ENABLE` — it leaves
arming to the operator, and the `NORMAL` preset starts disarmed, so without the
service call the robot sits still and every leg times out:

```bash
ros2 service call /orcp_driver/enable std_srvs/srv/SetBool "{data: true}"
ros2 run orcp_ros2_control drive_square --ros-args \
    -p cmd_topic:=/cmd_vel -p odom_topic:=/odom -p use_stamped:=false
```

### Teleop

Drop `demo:=square` to leave the stack idle and drive it yourself:

```bash
# terminal 1
ros2 launch orcp_ros2_control demo_sim.launch.py

# terminal 2
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -r /cmd_vel:=/diff_drive_controller/cmd_vel
```

The launch starts `foxglove_bridge`, so point a Foxglove client at
`ws://localhost:8765` to watch the robot move. ⚠️ The wheels turn in the 3D view
with *this* stack and do not with the rclpy node's visualisation URDF, which
declares both wheel joints `fixed` — see
[The URDF is not the visualisation URDF](#the-urdf-is-not-the-visualisation-urdf).

Check what came up:

```bash
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo /diff_drive_controller/odom
```

With the stack healthy, `list_hardware_interfaces` is where the point of this
package is visible — **two** `velocity` command interfaces, and **four** state
interfaces because position comes from `el`/`er`:

```
command interfaces
	left_wheel_joint/velocity [available] [claimed]
	right_wheel_joint/velocity [available] [claimed]
state interfaces
	left_wheel_joint/position
	left_wheel_joint/velocity
	right_wheel_joint/position
	right_wheel_joint/velocity
```

If the two `position` rows are missing, the device is not streaming `el`/`er`
and `diff_drive_controller` will have refused to start — see
[No encoders?](#no-encoders).

### Driving one wheel at a time

`diff_drive_controller` is not the only thing that can claim these interfaces.
`config/controllers.yaml` also declares a `wheel_velocity_controller`
(`velocity_controllers/JointGroupVelocityController`), loaded but inactive,
which passes rad/s straight through to the two wheels with no kinematics in the
way. It is the quickest way to check a single wheel's direction and scale:

```bash
# load and configure it without activating
ros2 run controller_manager spawner wheel_velocity_controller --inactive

# hand the interfaces over
ros2 control switch_controllers \
    --deactivate diff_drive_controller \
    --activate wheel_velocity_controller

# left wheel only, 2 rad/s
ros2 topic pub -r 20 /wheel_velocity_controller/commands \
    std_msgs/msg/Float64MultiArray "{data: [2.0, 0.0]}"

# and back
ros2 control switch_controllers \
    --deactivate wheel_velocity_controller \
    --activate diff_drive_controller
```

> [!NOTE]
> Both controllers claim the **same** two velocity command interfaces, so
> `ros2_control` refuses to have both active at once. Try to activate the second
> without deactivating the first and the switch is rejected:
>
> ```
> Unable to activate controller 'wheel_velocity_controller' since the command
> interface 'left_wheel_joint/velocity' is currently claimed by another controller.
> ```
>
> That refusal is the framework doing the job the Python node has no way to do.
> Two writers on one port is the failure mode the warning at the top of this
> README is about; here the framework makes it unrepresentable rather than
> merely discouraged.

### Doing it by hand

The demo launch exists because this used to take three terminals and a
hand-written controllers file. The long way still works and is worth knowing,
because it is what a *real* robot's bring-up looks like:

```bash
# terminal 1 — the reference simulator.
# --profile mc1 so kin.wheel_radius is 0.05, matching this package's default.
orcp-sim --profile mc1 --link /tmp/orcp

# terminal 2 — the stack, with BOTH halves of the geometry override
ros2 launch orcp_ros2_control ros2_control_bringup.launch.py \
    port:=/tmp/orcp wheel_separation:=0.175 \
    controllers:=$(ros2 pkg prefix orcp_ros2_control)/share/orcp_ros2_control/config/sim_controllers.yaml
```

> [!IMPORTANT]
> **The simulator's geometry is not this package's defaults, so it needs
> overrides in two places.** The defaults here describe real MC1 hardware
> (`wheel_radius=0.05`, `wheel_separation=0.17655`). The simulator's `base`
> profile reports `0.049` and `0.175`, and its `mc1` profile `0.05` and
> `0.175`. The plugin checks both against the device and refuses to configure
> on a mismatch — which is the point of the check, but it means a bare
> `orcp-sim --link /tmp/orcp` with a bare launch brings up **nothing**:
> `GEOMETRY MISMATCH ... kin.wheel_radius=0.049 — 2.04% out`, then
> `Failed to 'configure' hardware 'orcp'`, with no controller reaching active.
>
> ⚠️ **And the launch argument is only half of it.** The plugin's check reads
> the URDF, but `diff_drive_controller` computes odometry from the *controllers
> file*. Override only the launch argument and the check passes while yaw stays
> scaled by `0.17655` — wrong by 0.9%, with nothing in any log to say so.
> `config/sim_controllers.yaml` is the matching half, which is why
> `demo_sim.launch.py` passes both.

## Real hardware

Same launch file, pointed at the device:

```bash
ros2 launch orcp_ros2_control ros2_control_bringup.launch.py \
    port:=/dev/ttyACM0

# or over WiFi/TCP:
ros2 launch orcp_ros2_control ros2_control_bringup.launch.py \
    port:=socket://192.168.1.50:3333
```

`config/controllers.yaml` carries `wheel_separation` and `wheel_radius`. These
must match `kin.*` on the device: the plugin reads `kin.counts_per_rev` itself,
but `diff_drive_controller` does its own wheel-to-body conversion from this file.
Set them wrong and odometry is wrong by exactly that ratio, with nothing in the
logs to say so.
