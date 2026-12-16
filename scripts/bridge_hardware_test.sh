#!/usr/bin/env bash
#
# Hardware bring-up for the ORCP ros2_control stack over a network bridge.
#
# This is the hardware half of the verification that the simulator cannot do:
# a real controller truncates its int64 encoder totals to 32 bits, really
# resyncs its encoders on ENABLE, really stalls when an encoder is unplugged,
# and sits at the far end of a link with real latency. None of that is
# reachable through a PTY.
#
# ⚠️ STAGED ON PURPOSE. Each stage is a separate invocation, and the stages
# that move the robot are separate from the stages that do not. A single script
# that connects and then drives is the wrong shape for hardware bring-up: by the
# time you find out the geometry is wrong, the robot has already moved.
#
#     scan    no motion.  Find the bridge after its DHCP lease has moved.
#     link    no motion.  Is the bridge there, is it the robot you think it is,
#                         does its geometry match our config, how fast is it?
#     stack   no motion.  Does the stack come up and claim the right interfaces?
#     spin    MOVES.      Wheels OFF THE GROUND. Direction, counts, odometry.
#     floor   MOVES.      Measured travel against /odom.
#     stall   MOVES.      Unplug an encoder; watch the plugin re-base.
#
# Run them in that order. Do not skip `link` — it is the stage that catches the
# wrong-geometry error that makes odometry silently wrong rather than visibly
# broken.
#
# NOTE: no `set -u`. ROS 2's setup.bash references unbound variables.
set -o pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PORT="${ORCP_PORT:-socket://192.168.4.1:3333}"
PRESET=""
RATE=""
DISTANCE=""
STAGE=""

usage() {
    sed -n '3,26p' "$0" | sed 's/^# \{0,1\}//'
    cat <<'USAGE'

Usage:
    bridge_hardware_test.sh <stage> [options]

Stages:
    scan | link | stack | spin | floor | stall

Options:
    --port URL       Controller URL. Default socket://192.168.4.1:3333
                     (or $ORCP_PORT). A device path works too.

                     The default suits a bridge in AP MODE, running its own
                     network. A bridge in STATION MODE has joined an existing
                     network and holds a DHCP lease instead, so set it once
                     per shell rather than passing it every time:
                         export ORCP_PORT=socket://192.168.1.15:3333
                     A lease can move when the bridge reboots; `scan` finds
                     it again, and a DHCP reservation on the router stops it
                     moving in the first place.
    --preset NAME    ORCP preset. Default: SLOW for `spin`, NORMAL otherwise.
    --rate HZ        controller_manager update rate override.
    --distance D     `floor` only: a tape distance known in advance, for a
                     repeatable rig. Metres, or with a unit: 2.05, 2050mm,
                     205cm. Normally leave it off -- the stage asks for the
                     measurement after the run, which is the only order in
                     which the figure can describe THAT run.

Examples:
    export ORCP_PORT=socket://192.168.1.15:3333    # station mode, set once
    ./bridge_hardware_test.sh scan                 # ...or find it again
    ./bridge_hardware_test.sh link
    ./bridge_hardware_test.sh stack
    ./bridge_hardware_test.sh spin
    ./bridge_hardware_test.sh floor --distance 2.015
    ./bridge_hardware_test.sh stall
USAGE
}

while [ $# -gt 0 ]; do
    case "$1" in
        link|stack|spin|floor|stall|scan) STAGE="$1"; shift ;;
        --port)     PORT="$2"; shift 2 ;;
        --preset)   PRESET="$2"; shift 2 ;;
        --rate)     RATE="$2"; shift 2 ;;
        --distance) DISTANCE="$2"; shift 2 ;;
        -h|--help)  usage; exit 0 ;;
        *) echo "unknown argument: $1" >&2; usage; exit 2 ;;
    esac
done
[ -n "$STAGE" ] || { usage; exit 2; }

# ---------------------------------------------------------------- safety ----
#
# Anything that can move the robot runs under this trap. A script that leaves
# motors running because it hit an error is worse than no script.
STACK_PID=""
PUB_PID=""

# PIDs with the tty open, ourselves excluded. Empty for socket://, where a TCP
# bridge has no descriptor we can see from this side.
#
# /proc, not fuser or lsof: both want root for another user's processes, and a
# process of our OWN user — the demo service runs as the same user we do — is
# visible here with no privileges at all.
port_holder_pids() {
    case "$PORT" in socket://*) return 0 ;; esac
    local dev; dev="$(readlink -f "$PORT" 2>/dev/null || echo "$PORT")"
    local fd pid
    for fd in /proc/[0-9]*/fd/*; do
        [ -L "$fd" ] || continue
        if [ "$(readlink -f "$fd" 2>/dev/null)" = "$dev" ]; then
            pid="${fd#/proc/}"; pid="${pid%%/*}"
            [ "$pid" = "$$" ] && continue
            printf '%s ' "$pid"
        fi
    done
}

panic_stop() {
    [ -n "$PUB_PID" ] && kill "$PUB_PID" 2>/dev/null

    # ── Stage 1: let the stack stop the robot itself ────────────────────────
    #
    # SIGINT first, and give it time. The plugin's own on_deactivate sends
    # STOP, stops the heartbeat and disables the motors while it still holds a
    # working connection — that is a far better safety path than anything we can
    # do from out here, because it does not have to re-acquire the link. So the
    # job of this function is mostly to let that happen and then check it did,
    # escalating only when it did not.
    #
    # ⚠️ Wait for the NODE, not just the launcher. ros2_control_node outlives
    # `ros2 launch` by a moment, and while it lives it still holds the port. On a
    # WiFi bridge (one client only) our connection below cannot be made at all;
    # on a PTY something worse happens — both processes can open it, and the node
    # eats the replies to our commands. That is what makes a reconnect look half
    # working, with some commands acknowledged and some silently unanswered.
    if [ -n "$STACK_PID" ]; then
        # ⚠️ INTERRUPT THE NODE FIRST, WHILE THE LAUNCHER IS STILL ALIVE.
        #
        # The order here was wrong and it cost a working safety path. It used to
        # kill the launcher first and only then go looking for whatever still
        # held the port, which produced a robot stopped by the board's HEARTBEAT
        # watchdog — a latched fault and a watchdog interval of delay — on every
        # single hardware run.
        #
        # SIGINT to ros2_control_node drives the component through deactivate and
        # then shutdown, and the plugin stops, disables and drops the heartbeat
        # over a link that is still up. Measured on hardware 2026-12-16: this
        # order leaves the board at `enabled=False fault=None vl=0 vr=0`, where
        # killing the launcher first left `fault=HEARTBEAT` every time.
        #
        # ⚠️ Killing the launcher first also breaks the diagnosis of all this:
        # the node's stdout is piped through the launcher, so `-9` on the
        # launcher silently discards everything the node logs while shutting
        # down. An earlier pass of this work read that silence as "on_deactivate
        # never runs" and went looking for a bug in the plugin that was not
        # there. Leave the launcher up until the node has gone.
        local held; held="$(port_holder_pids)"
        if [ -n "$held" ]; then
            echo "  [safety] interrupting the node (pid(s):$held) so it can park the robot"
            for _pid in $held; do kill -INT "$_pid" 2>/dev/null; done
        fi
        for _ in $(seq 1 40); do
            held="$(port_holder_pids)"
            [ -z "$held" ] && break
            sleep 0.25
        done

        # Only now the launcher. With the node already gone this is usually a
        # formality, and `ros2 launch` exits on its own once its nodes have.
        kill -INT "$STACK_PID" 2>/dev/null
        for _ in $(seq 1 40); do
            kill -0 "$STACK_PID" 2>/dev/null || break
            sleep 0.25
        done
        kill -9 "$STACK_PID" 2>/dev/null

        # Last resort. Reaching this means the clean shutdown did not happen and
        # the board's watchdog is what will stop the robot — which works, but
        # late and with a latched fault. The verification below reports which of
        # the two actually occurred, so the difference is never guesswork.
        #
        # ⚠️ By pid, never `pkill -f ros2_control_node` — that pattern would also
        # kill an unrelated controller_manager driving different hardware here.
        held="$(port_holder_pids)"
        if [ -n "$held" ]; then
            echo "  [safety] pid(s):$held still hold $PORT after SIGINT — forcing"
            for _pid in $held; do kill -9 "$_pid" 2>/dev/null; done
            sleep 1
        fi

        # On socket:// there is no descriptor to watch, so fall back to the
        # process — matched on the full command line, not the truncated name.
        case "$PORT" in socket://*)
            for _ in $(seq 1 40); do
                pgrep -f '[r]os2_control_node' > /dev/null 2>&1 || break
                sleep 0.25
            done ;;
        esac

        sleep 1          # let the OS reclaim the port
    fi

    # ── Stage 2: verify, and only then believe it ───────────────────────────
    #
    # ⚠️ READ THE STATE BACK. Do not trust an "OK" from stop().
    #
    # orcp-python's stop() is documented as never raising — "it is the thing you
    # call in a finally:" — and stream_off() swallows every exception too. A
    # script that prints "STOP: OK" off the back of those has printed nothing
    # more than "the bytes were written", and an earlier version of this function
    # did exactly that: it reported STREAM OFF and STOP succeeding while the link
    # was dead and the controller had heard none of it. For a safety path that is
    # the worst available lie.
    #
    # status() and disable() DO raise, so they are the only real evidence. This
    # claims the robot is stopped if and only if the controller says so.
    timeout 40 python3 - "$PORT" <<'PY'
import sys, time

try:
    from orcp import ORCP
except Exception as exc:
    print(f"  [safety] cannot import the ORCP client: {exc}")
    sys.exit(1)

url = sys.argv[1]

# Retry the whole connect-and-probe: the node may still be releasing the port.
probe = None
for attempt in range(6):
    try:
        r = ORCP(url, timeout=2.0)
        s = r.status()                 # raises if nothing answers — a real probe
        probe = (r, s)
        break
    except Exception as exc:
        last = exc
        try:
            r.close()
        except Exception:
            pass
        time.sleep(1.0)

if probe is None:
    print(f"  [safety] *** CANNOT REACH THE CONTROLLER: {last}")
    print("  [safety] *** The robot's state is UNKNOWN. USE THE E-STOP.")
    sys.exit(1)

r, s = probe
print(f"  [safety] reached the controller: enabled={s.enabled} fault={s.fault}")

r.stream_off()                         # cannot fail; quiets the link regardless
time.sleep(0.3)
r.stop()                               # cannot fail either — verified below
try:
    r.disable()
except Exception as exc:
    print(f"  [safety] ENABLE OFF was not acknowledged: {exc}")

ok = False
try:
    s2 = r.status()
    moving = max(abs(s2.vl or 0.0), abs(s2.vr or 0.0))
    print(f"  [safety] STATUS now: enabled={s2.enabled} fault={s2.fault} "
          f"|v| max {moving:.3f} rad/s")
    ok = (s2.enabled is False) or (moving < 0.05)
except Exception as exc:
    print(f"  [safety] *** could not confirm the final state: {exc}")

try:
    r.close()
except Exception:
    pass

if ok:
    print("  [safety] confirmed stopped.")
    sys.exit(0)

print("  [safety] *** THE CONTROLLER DOES NOT REPORT ITSELF STOPPED.")
print("  [safety] *** USE THE E-STOP.")
sys.exit(1)
PY
    rc=$?
    if [ "$rc" = "124" ]; then
        echo "  [safety] *** the controller did not answer within 40 s."
        echo "  [safety] *** USE THE E-STOP."
    fi
}

arm_safety_trap() { trap 'echo; echo "--- stopping ---"; panic_stop' EXIT INT TERM; }

confirm_motion() {
    cat <<EOF

┌──────────────────────────────────────────────────────────────────────┐
│  ⚠️  THE ROBOT IS ABOUT TO MOVE                                       │
│                                                                      │
│  $1
│                                                                      │
│  Before continuing, confirm:                                         │
│    · the e-stop is within reach and you have tested it               │
│    · the battery is charged (a sagging pack fakes encoder faults)    │
│    · nothing is in the robot's path                                  │
└──────────────────────────────────────────────────────────────────────┘

EOF
    # ⚠️ A motion stage requires a terminal, and that is a safety property, not
    # an inconvenience. Over `ssh host 'command'` there is no TTY, so the read
    # below would take EOF and abort — correct, but it looks like a bug rather
    # than a refusal. Worse, whoever is driving the session over SSH may not be
    # the person standing next to the robot, and the confirmation is meaningless
    # unless it comes from someone who can see it and reach the e-stop.
    #
    # There is deliberately NO flag to skip this.
    if [ ! -t 0 ]; then
        echo "REFUSED: no terminal on stdin, so nobody can confirm this."
        echo
        echo "  A stage that moves the robot has to be confirmed by someone who"
        echo "  can see it and reach the e-stop. Run it from an interactive shell"
        echo "  ON the robot's host:"
        echo "      ssh -t <host> 'cd <workspace> && scripts/bridge_hardware_test.sh $STAGE'"
        echo "  or log in and run it there."
        exit 1
    fi

    printf "Type GO to continue, anything else to abort: "
    read -r reply
    [ "$reply" = "GO" ] || { echo "aborted."; exit 1; }
}

need_ros() {
    source /opt/ros/jazzy/setup.bash
    # The repo root is itself a colcon workspace, but it is just as often
    # checked out INSIDE one — on the ROSCon demo Pi the tree is ~/orcp_ws with
    # this repo under it, so install/ is two levels up, not here. Try $COLCON_WS
    # first for anything stranger than either.
    for ws in "${COLCON_WS:+$COLCON_WS/install/setup.bash}" \
              "$REPO_ROOT/install/setup.bash" \
              "$REPO_ROOT/../../install/setup.bash" \
              "$HOME/orcp_ws/install/setup.bash" \
              /tmp/i/setup.bash; do
        [ -n "$ws" ] && [ -f "$ws" ] && { source "$ws"; break; }
    done

    # ⚠️ Check the PACKAGE, not the workspace. A stale install/ from an older
    # build sources perfectly happily and contains only orcp_ros2 — and the
    # symptom is "Package 'orcp_ros2_control' not found" arriving three steps
    # later, inside a launch file, long after the stage has started.
    if ! ros2 pkg prefix orcp_ros2_control > /dev/null 2>&1; then
        echo "error: orcp_ros2_control is not in the sourced workspace." >&2
        echo "       A stale install/ directory will do this: it sources fine" >&2
        echo "       but predates the package. Rebuild:" >&2
        echo "         scripts/install_orcp_cpp.sh /path/to/orcp-cpp" >&2
        echo "         colcon build" >&2
        echo "       If orcp-cpp is missing, the package is SKIPPED rather than" >&2
        echo "       failed — check the build output for the skip warning." >&2
        exit 1
    fi
}

launch_stack() {
    local preset="$1" extra=""
    need_ros

    # ⚠️ update_rate is NOT a launch argument — it lives under controller_manager
    # in controllers.yaml. `controllers:` IS a launch argument, so --rate works
    # by writing a copy of the config with the rate substituted. Doing it the
    # obvious way (update_rate:=N) fails: ros2 launch rejects the unknown
    # argument and the stage dies before it reaches the robot.
    if [ -n "$RATE" ]; then
        sed "s/^    update_rate: .*/    update_rate: $RATE/" \
            "$REPO_ROOT/src/orcp_ros2_control/config/controllers.yaml" \
            > /tmp/controllers_rate.yaml
        extra="controllers:=/tmp/controllers_rate.yaml"
        echo "update_rate overridden to $RATE Hz (/tmp/controllers_rate.yaml)"
    fi

    # shellcheck disable=SC2086
    ros2 launch orcp_ros2_control ros2_control_bringup.launch.py \
        port:="$PORT" preset:="$preset" $extra > /tmp/stack.log 2>&1 &
    STACK_PID=$!
    echo "waiting for diff_drive_controller to go active..."
    for _ in $(seq 1 60); do
        # ⚠️ `timeout`, not a bare call. When controller_manager is not up,
        # `ros2 control list_controllers` does not fail — it waits for a service
        # that will never appear, and waits forever. Without this the operator
        # gets a hung terminal instead of the diagnostic below, which is the
        # worst possible outcome with a robot on the bench.
        if timeout 5 ros2 control list_controllers 2>/dev/null \
            | grep -q "diff_drive_controller.*active"; then
            echo "  active."
            return 0
        fi
        # If the launch has already died there is nothing left to wait for.
        if ! kill -0 "$STACK_PID" 2>/dev/null; then
            echo "FAIL: the stack exited before any controller became active."
            break
        fi
        sleep 1
    done
    echo "FAIL: diff_drive_controller never activated."
    echo "--- last 40 lines of the stack log ---"
    tail -40 /tmp/stack.log
    return 1
}

# Every ROS query below goes through `timeout` for the reason above: with no
# publisher or no service, these block rather than fail.
ros2_q() { timeout "${1:-10}" "${@:2}" 2>/dev/null; }

# Publish a velocity command at 20 Hz in the background. diff_drive_controller
# on Jazzy takes TwistStamped by default; fall back to Twist if this build does
# not.
# Largest |wheel velocity| the controller reports. Prints a number, or returns
# non-zero having printed nothing.
#
# ⚠️ IT MUST NOT CONFUSE "STOPPED" WITH "COULD NOT TELL". `ros2 topic echo
# --field velocity` prints a Python array repr -- `array('d', [0.0, 0.0])` --
# not one value per line. A line-anchored match finds nothing in that, and the
# first version of this function then reported 0.0000 from an empty parse, which
# is indistinguishable from genuinely stationary wheels. Every motion leg would
# have concluded the robot never moved and skipped itself, which is the same
# failure as a stop() that cannot fail: a reading with no way to express doubt.
wheel_speed() {
    ros2_q 5 ros2 topic echo /joint_states --once --field velocity \
      | python3 -c 'import re, sys
t = sys.stdin.read()
v = [abs(float(x)) for x in re.findall(r"[-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?", t)]
if not v:
    sys.exit(1)
print("%.4f" % max(v))'
}

# Block until the wheels are actually turning. Returns non-zero if they never do.
#
# ⚠️ WITHOUT THIS A TIMED LEG IS NOT THE LENGTH IT CLAIMS. `ros2 topic pub`
# takes about 1.4 s to come up, and start_driving used to return the instant it
# was backgrounded, so the `sleep N` that followed was counting while the robot
# stood still. Measured on the first hardware spin: the 4 s forward leg
# delivered commands for 2.6 s, and the 3 s turn leg was killed before it
# delivered ANY -- the turn simply never happened, and the log showed no third
# command timeout because no command ever arrived. It also skewed the reading
# that mattered: 7.395 rad looked like 62% of the commanded speed over 4 s, and
# is 95% of it over the 2.6 s the wheels were actually being driven.
#
# ⚠️ This matters most in `floor`, where the dead time sits inside the window the
# speed is computed from, so it under-reports m/s without anything looking wrong.
wait_for_motion() {
    local limit="${1:-10}" t0 v readings=0
    t0=$(date +%s)
    while :; do
        if v="$(wheel_speed)"; then
            readings=$((readings + 1))
            awk -v v="$v" 'BEGIN { exit !(v > 0.05) }' && return 0
        fi
        if [ $(( $(date +%s) - t0 )) -ge "$limit" ]; then
            if [ "$readings" -eq 0 ]; then
                echo "  ⚠️ could not read /joint_states at all in ${limit}s — this is"
                echo "     NOT the same as the wheels being stopped, and says nothing"
                echo "     about whether the robot moved."
                return 2
            fi
            return 1
        fi
    done
}

# Wheel positions in radians as "left right", matched BY JOINT NAME. Prints
# nothing and returns non-zero when there is no reading, like wheel_speed.
#
# ⚠️ DO NOT GO BACK TO `--field position` AND TAKING THE FIRST TWO NUMBERS.
# That is what this did, and it was wrong twice over. joint_state_broadcaster
# does not promise the array is ordered left-then-right, so the left/right
# attribution was luck; and on the fourth hardware run the figures it returned
# (+1.0000 rad on both wheels) contradicted odometry from the same run by a
# factor of twelve, while odometry and the commanded velocities agreed with each
# other. +1.0000 cannot even be a real encoder delta: positions are whole counts
# times 2*pi/counts_per_rev, and no whole number of counts lands on 1.0000.
#
# Reading the whole message and matching on the name costs one parse and removes
# both faults. The raw message is kept so that the next disagreement can be
# looked at instead of reasoned about.
wheel_pos() {
    local raw
    raw="$(ros2_q 6 ros2 topic echo /joint_states --once)"
    [ -n "$raw" ] || return 1
    { date '+--- %H:%M:%S.%N'; printf '%s\n' "$raw"; } >> /tmp/joint_states_raw.yaml
    printf '%s\n' "$raw" | python3 -c 'import sys

# Minimal reader for the block sequences ros2 topic echo emits:
#   name:
#   - left_wheel_joint
#   - right_wheel_joint
#   position:
#   - 1.0
def blocks(text):
    out, key = {}, None
    for line in text.splitlines():
        if not line.startswith((" ", "-")) and line.rstrip().endswith(":"):
            key = line.rstrip()[:-1]
            out[key] = []
        elif key and line.startswith("- "):
            out[key].append(line[2:].strip())
        elif key and not line.startswith(("-", " ")):
            key = None
    return out

b = blocks(sys.stdin.read())
names, pos = b.get("name", []), b.get("position", [])
if len(names) != len(pos) or not names:
    sys.exit(1)
by = dict(zip(names, pos))
try:
    left = float(by["left_wheel_joint"])
    right = float(by["right_wheel_joint"])
except (KeyError, ValueError):
    sys.exit(1)
print("%.6f %.6f" % (left, right))'
}

start_driving() {
    local lin="$1" ang="$2" topic=/diff_drive_controller/cmd_vel
    local type; type=$(ros2_q 10 ros2 topic type $topic | head -1)
    if [ "$type" = "geometry_msgs/msg/TwistStamped" ]; then
        ros2 topic pub -r 20 $topic geometry_msgs/msg/TwistStamped \
          "{header: {frame_id: base_link}, twist: {linear: {x: $lin}, angular: {z: $ang}}}" \
          > /dev/null 2>&1 &
    else
        ros2 topic pub -r 20 $topic geometry_msgs/msg/Twist \
          "{linear: {x: $lin}, angular: {z: $ang}}" > /dev/null 2>&1 &
    fi
    PUB_PID=$!
}

stop_driving() { [ -n "$PUB_PID" ] && kill "$PUB_PID" 2>/dev/null; PUB_PID=""; sleep 1; }

odom_x() {
    # Print the NUMBER, or nothing and a non-zero status. Never a notice.
    #
    # ⚠️ `ros2 topic echo --field` writes its own remarks to the same stream as
    # the value — the first spin run on hardware returned the literal string
    # "A message was lost!!!" where a float was expected. That matters well
    # beyond a cosmetic blemish: `floor` computes its entire verdict from
    # x1 - x0, so a notice reaching that arithmetic either crashes the stage or,
    # if it ever parsed, would be reported as distance travelled.
    #
    # `--once` also waits for a message that may never come, hence the 10 s cap
    # and the retries: odometry can simply be missed once.
    local out n
    for _ in 1 2 3; do
        out="$(ros2_q 10 ros2 topic echo /diff_drive_controller/odom --once \
                  --field pose.pose.position.x)"
        n="$(printf '%s\n' "$out" \
             | grep -oE '^-?[0-9]+\.?[0-9]*([eE][-+]?[0-9]+)?$' | head -1)"
        if [ -n "$n" ]; then printf '%s' "$n"; return 0; fi
        sleep 0.5
    done
    return 1
}

# ============================================================== STAGE: scan ==
#
# Find the bridge again after its DHCP lease has moved. Sweeps this machine's
# own /24 for the ORCP port and asks each answering host to identify itself, so
# a device that merely listens on 3333 is not mistaken for the robot.
stage_scan() {
    local p="${PORT##*:}"
    case "$p" in ''|*[!0-9]*) p=3333 ;; esac
    echo "############ SCAN: looking for an ORCP controller on port $p ############"
    python3 - "$p" "$PORT" <<'PY'
import socket, sys, re
from concurrent.futures import ThreadPoolExecutor

port = int(sys.argv[1])
configured = sys.argv[2] if len(sys.argv) > 2 else ""

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.connect(("192.168.1.1", 9))       # any off-link address; picks our route
    mine = s.getsockname()[0]
finally:
    s.close()

# ⚠️ Sweep the subnet the BRIDGE was last known on, not ours.
#
# Inside a container our own address is on the Docker bridge network —
# 172.17.0.x — and sweeping that finds nothing but other containers, however
# well it is routed to the robot. The useful subnet is the one the last known
# address sits in, because that is where a DHCP lease moves within.
m = re.match(r"socket://(\d+\.\d+\.\d+)\.\d+:", configured or "")
if m:
    base = m.group(1)
    where = f"{base}.x, from the configured address"
else:
    base = mine.rsplit(".", 1)[0]
    where = f"{base}.x, this machine's own subnet"
print(f"  this machine is {mine}; sweeping {where}")
if base != mine.rsplit(".", 1)[0]:
    print("  (a different subnet from ours — fine if it is routed, but if every")
    print("   host answers or none do, run this from the Mac instead)")

def listening(n):
    addr = f"{base}.{n}"
    try:
        socket.create_connection((addr, port), timeout=0.6).close()
        return addr
    except Exception:
        return None

with ThreadPoolExecutor(max_workers=64) as pool:
    hits = [a for a in pool.map(listening, range(1, 255)) if a]

if not hits:
    print(f"  nothing is listening on port {port} anywhere on this subnet.")
    print("  The bridge is off, on another network, or its port differs.")
    sys.exit(1)

print(f"  {len(hits)} host(s) listening on {port}: {', '.join(hits)}")
print()

# Listening is not enough — ask each one who it is.
found = []
for addr in hits:
    url = f"socket://{addr}:{port}"
    try:
        from orcp import ORCP
        r = ORCP(url, timeout=2.0)
        ok = r.ping()
        i = r.info() if ok else None
        r.close()
        if ok and i:
            print(f"  ✓ {url}")
            print(f"      hw={i.hw} fw={i.fw} proto={i.proto} "
                  f"vendor={i.vendor} model={i.model}")
            found.append(url)
        else:
            print(f"  · {url} — listening, but did not answer PING (not ORCP)")
    except Exception as exc:
        print(f"  · {url} — listening, but not an ORCP controller ({exc})")

print()
if len(found) == 1:
    print("  Use it:")
    print(f"      export ORCP_PORT={found[0]}")
elif len(found) > 1:
    print("  ⚠️  MORE THAN ONE ORCP CONTROLLER ANSWERED. Pick deliberately —")
    print("      check the serial or model above against the robot in front of you.")
else:
    print("  Nothing on this subnet identified itself as an ORCP controller.")
    sys.exit(1)
PY
}

# ============================================================== STAGE: link ==
#
# No ROS at all. This stage exists to separate "the bridge is broken" from "the
# ROS stack is broken", which are otherwise very hard to tell apart — the
# symptom of both is a hardware component that will not configure.
# ⚠️ Is anything ELSE already talking to the board?
#
# A tty does not refuse a second opener. Two clients therefore share one board
# happily and silently, each eating the other's replies, and the symptom is
# commands timing out at random while a bare PING sometimes works — which reads
# like a flaky link or bad firmware, not like a second client.
#
# This is not hypothetical. On the ROSCon demo Pi, mc1-demo.service runs the
# rclpy node at boot with Restart=always; fixing the udev rule so /dev/mc1
# existed was enough to bring it to life, and it took the board. Everything
# after that looked like an intermittent USB fault.
check_port_free() {
    case "$PORT" in socket://*) return 0 ;; esac   # only a tty has this problem
    local dev; dev="$(readlink -f "$PORT" 2>/dev/null || echo "$PORT")"
    local holders; holders="$(port_holder_pids)"

    if [ -n "$holders" ]; then
        echo "REFUSED: something else already has $dev open."
        echo
        for pid in $holders; do
            echo "    pid $pid: $(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | cut -c1-90)"
        done
        echo
        echo "  Two clients on one tty eat each other's replies. Stop the other"
        echo "  one first. If it is the demo stack:"
        echo "      sudo systemctl stop mc1-demo.service     # Restart=always,"
        echo "                                               # so kill will not do"
        echo "  It is 'enabled', so it returns on the next boot by itself."
        return 1
    fi

    # Even with the port free, the board may still be mid-stream from an earlier
    # client that died without STREAM OFF. Say so rather than let it look like a
    # protocol fault.
    local noise
    noise=$(timeout 3 python3 - "$dev" <<'PY' 2>/dev/null
import serial, sys, time
s = serial.Serial(sys.argv[1], 115200, timeout=0.5)
time.sleep(0.4)
n = len(s.read(4000))
s.close()
print(n)
PY
)
    if [ -n "$noise" ] && [ "$noise" -gt 200 ]; then
        echo "  note: $noise unsolicited bytes in 0.4 s — the board is still"
        echo "        streaming from an earlier client. Harmless; the client"
        echo "        below sends STREAM OFF. Mentioned so it is not mistaken"
        echo "        for a fault."
    fi
    return 0
}

stage_link() {
    echo "############ LINK: $PORT ############"
    echo
    echo "### 0. Is the board free?"
    check_port_free || return 1
    echo "  nothing else holds it."
    echo
    echo "### 1. Is anything listening?"
    python3 - "$PORT" <<'PY' || exit 1
import socket, sys, re
url = sys.argv[1]
m = re.match(r"socket://([^:]+):(\d+)$", url)
if not m:
    print(f"  {url} is a device path, not a socket URL — skipping the TCP check.")
    sys.exit(0)
host, port = m.group(1), int(m.group(2))

# Which way is the bridge configured? The advice for a failure is completely
# different between the two, so work out which one this is before giving any.
#
#   AP mode      — the bridge runs its own network and is usually 192.168.4.1.
#                  You must JOIN that network, which means leaving your own.
#   station mode — the bridge joined an existing network and holds a DHCP
#                  lease like 192.168.1.15. Nothing to join; but the address
#                  is a lease, and a lease can move.
def own_address():
    """This machine's address on the route towards the bridge."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 9))      # no packet is sent; this just picks a route
        return s.getsockname()[0]
    except Exception:
        return None
    finally:
        s.close()

mine = own_address()
ap_mode = host.startswith("192.168.4.")

try:
    s = socket.create_connection((host, port), timeout=5)
    s.close()
    print(f"  TCP connect to {host}:{port} OK   (this machine is {mine})")
except Exception as exc:
    print(f"  FAIL: cannot reach {host}:{port} — {exc}")
    print(f"  This machine is {mine}")
    print()
    if ap_mode:
        print("  That looks like AP mode: the bridge runs its own network.")
        print("    1. Join the robot's WiFi network. In a container the HOST")
        print("       must join it — the container NATs out through the host.")
        print(f"    2. From the host:  nc -vz {host} {port}")
    else:
        print("  That looks like station mode: the bridge joined an existing")
        print("  network and holds a DHCP lease.")
        if mine and mine.rsplit(".", 1)[0] != host.rsplit(".", 1)[0]:
            print(f"    ⚠️  DIFFERENT SUBNET: you are on {mine.rsplit('.', 1)[0]}.x")
            print(f"        and the bridge is said to be on {host.rsplit('.', 1)[0]}.x.")
            print("        Either the address is stale or you are on another network.")
        print("    1. ⚠️  THE LEASE MAY HAVE MOVED. A bridge that reboots can come")
        print("       back on a different address, and nothing announces it.")
        print("       Find it again:   bridge_hardware_test.sh scan")
        print("       Then fix it for good with a DHCP reservation on the router,")
        print("       so this address stops being a moving target.")
        print(f"    2. Is it up at all?   ping -c2 {host}")
    print("    3. Is the bridge powered, and its LED showing a link?")
    print("    4. Is something else already holding the port? The bridge accepts")
    print("       ONE client — another terminal still attached, or a stack you")
    print("       left running, looks exactly like the robot being switched off.")
    sys.exit(1)
PY

    echo
    echo "### 2. Is it the controller you think it is?"
    python3 - "$PORT" <<'PY' || exit 1
import sys
from orcp import ORCP
r = ORCP(sys.argv[1], timeout=3.0)
if not r.ping():
    print("  FAIL: TCP connected but PING did not answer.")
    print("  Something is listening on that port that is not an ORCP controller,")
    print("  or the bridge is passing bytes to a serial port with nothing on it.")
    sys.exit(1)
print("  PING OK")
i = r.info()
print(f"  hw={i.hw}  fw={i.fw}  proto={i.proto}  vendor={i.vendor}  model={i.model}")
r.close()
PY

    echo
    echo "### 3. Geometry — does the device agree with our config?"
    echo "    ⚠️  This is the check that matters most. diff_drive_controller takes"
    echo "        wheel radius and separation from controllers.yaml, NOT from the"
    echo "        device, and has no way to notice they disagree. A 2% error here"
    echo "        is 2% of odometry error forever, with nothing in the logs."
    # No `|| exit 1`: the result is captured in $geom and reported at the end of
    # the stage, so a geometry mismatch does not hide the latency measurement.
    python3 - "$PORT" "$REPO_ROOT" <<'PY'
import sys, re, pathlib
from orcp import ORCP

r = ORCP(sys.argv[1], timeout=3.0)
dev = {k: float(r.get(f"kin.{k}")) for k in ("wheel_radius", "track_width", "counts_per_rev")}
r.close()
print(f"  device: wheel_radius={dev['wheel_radius']}  track_width={dev['track_width']}"
      f"  counts_per_rev={dev['counts_per_rev']:.0f}")

# Passed in, not derived from __file__: this script is fed to python on stdin,
# where __file__ does not exist at all.
root = pathlib.Path(sys.argv[2])
yaml = (root / "src/orcp_ros2_control/config/controllers.yaml").read_text()
xacro = (root / "src/orcp_ros2_control/urdf/orcp_bot_ros2_control.urdf.xacro").read_text()

def grab(text, pattern):
    m = re.search(pattern, text)
    return float(m.group(1)) if m else None

ours = {
    "controllers.yaml wheel_radius":     grab(yaml,  r"wheel_radius:\s*([\d.]+)"),
    "controllers.yaml wheel_separation": grab(yaml,  r"wheel_separation:\s*([\d.]+)"),
    # ⚠️ The xacro:arg DEFAULT, not the xacro:property value. The property now
    # reads "$(arg wheel_radius)", so a regex looking for a number in it finds
    # nothing and the check reports "could not parse" rather than a mismatch.
    "xacro wheel_radius":                grab(xacro, r'name="wheel_radius"\s+default="([\d.]+)"'),
    "xacro wheel_separation":            grab(xacro, r'name="wheel_separation"\s+default="([\d.]+)"'),
}
expect = {"wheel_radius": dev["wheel_radius"], "wheel_separation": dev["track_width"]}

bad = False
for name, val in ours.items():
    want = expect["wheel_radius"] if "radius" in name else expect["wheel_separation"]
    if val is None:
        print(f"  ?  {name}: could not parse"); bad = True
    elif abs(val - want) < 1e-9:
        print(f"  OK {name} = {val}")
    else:
        err = abs(val - want) / want * 100
        print(f"  ⚠️  {name} = {val}, device says {want} — {err:.2f}% WRONG")
        bad = True

if dev["counts_per_rev"] == 0:
    print("  ⚠️  counts_per_rev=0: this controller must not emit el/er, so there is")
    print("      no wheel position. The stack will refuse to configure, by design.")
    bad = True

sys.exit(1 if bad else 0)
PY
    geom=$?

    echo
    echo "### 4. Encoder counts: present, integral, and how near a wrap?"
    python3 - "$PORT" <<'PY'
import sys, time
from orcp import ORCP
r = ORCP(sys.argv[1], timeout=3.0)
frames = []
r.stream_on(rate=20, callback=frames.append)
time.sleep(2.0)
r.stream_off(); r.close()
print(f"  {len(frames)} frames in 2 s ({len(frames)/2.0:.1f} Hz)")
if not frames:
    print("  FAIL: the controller streamed nothing."); sys.exit(1)
f = frames[-1]

# ⚠️ Read el/er defensively, from either place they can live.
#
# orcp-python only grew typed el/er fields in 0.3.x. The version on PyPI, and
# therefore the one most hosts have, is older and keeps unrecognised keys in
# .extra instead — so f.el raises AttributeError rather than returning None.
# The plugin itself is unaffected (it uses orcp-cpp), but this check has to work
# against the client people actually have installed.
def count(side):
    v = getattr(f, side, None)
    if v is None:
        v = f.extra.get(side)
    return int(v) if v is not None else None

el, er = count("el"), count("er")
if el is None or er is None:
    print("  FAIL: no el/er in the stream. Wheel position is not available.")
    print("        A controller with kin.counts_per_rev>0 should emit both"
          " (ORCP v1.2 §4).")
    sys.exit(1)
print(f"  el={el}  er={er}"
      f"{'  (read from .extra; orcp-python <0.3 has no typed fields)' if getattr(f, 'el', None) is None else ''}")
f = type("F", (), {"el": el, "er": er})()
WRAP = 2**31
near = max(abs(f.el), abs(f.er)) / WRAP * 100
print(f"  {near:.1f}% of the way to a 32-bit wrap at the current origin.")
if near > 80:
    print("  ⚠️  A wrap is likely during testing — which is a GOOD thing to catch,")
    print("      but if odometry steps by a huge amount, that is the bug to look at.")
PY

    echo
    echo "### 5. Link latency — can this bridge sustain the control loop?"
    echo "    The plugin's write() does a blocking WHEEL round trip inside the"
    echo "    control loop, so this number IS the control rate ceiling."
    python3 - "$PORT" <<'PY'
import sys, time, statistics
from orcp import ORCP
r = ORCP(sys.argv[1], timeout=3.0)

# Zero velocity, and the motors are not enabled: this cannot move anything.
failures = 0
def once():
    """One round trip in ms, or None if it did not complete.

    ⚠️ The fallback is wrapped too. The first version let a failing ping()
    propagate, so one timeout aborted the whole stage with a traceback instead
    of reporting a slow or busy link.
    """
    global failures
    t0 = time.perf_counter()
    try:
        r.wheel(0.0, 0.0)
    except Exception:
        try:
            r.ping()
        except Exception:
            failures += 1
            return None
    return (time.perf_counter() - t0) * 1000.0

for _ in range(20):          # warm the link up before measuring
    once()
samples = sorted(x for x in (once() for _ in range(300)) if x is not None)
r.close()

if not samples:
    print("  FAIL: no round trip completed. The link is unusable for a control")
    print("        loop; check that nothing else holds the board.")
    sys.exit(1)
if failures:
    print(f"  ⚠️  {failures} of 320 round trips did not complete at all.")

def pct(p): return samples[min(int(len(samples) * p), len(samples) - 1)]
med, p95, p99, mx = statistics.median(samples), pct(0.95), pct(0.99), samples[-1]
print(f"  min {samples[0]:.2f}  median {med:.2f}  p95 {p95:.2f}  "
      f"p99 {p99:.2f}  max {mx:.2f}  ms   (n=300)")
print()
for hz in (50, 25, 20, 10):
    budget = 1000.0 / hz
    verdict = "OK" if p99 < budget * 0.5 else ("TIGHT" if p99 < budget else "TOO SLOW")
    print(f"  {hz:3d} Hz: budget {budget:5.1f} ms, p99 {p99:6.2f} ms  ->  {verdict}")
print()
print("  Pick the fastest rate marked OK and set it in BOTH places:")
print("    controller_manager update_rate: in config/controllers.yaml")
print("    stream_rate: launch argument (keep it >= update_rate)")
print()
print("  ⚠️  Measured through the PYTHON client, not the C++ one the plugin uses.")
print("      Over WiFi the link dominates and the difference is noise, but if this")
print("      says OK and the stack still overruns, that gap is worth a look.")
PY

    echo
    if [ "$geom" != "0" ]; then
        echo '############ LINK: GEOMETRY MISMATCH - fix it before the floor stage ############'
        return 1
    fi
    echo '############ LINK: OK - go on to the stack stage ############'
}

# ============================================================= STAGE: stack ==
stage_stack() {
    echo "############ STACK (no motion) ############"
    check_port_free || return 1
    arm_safety_trap
    launch_stack "${PRESET:-NORMAL}" || return 1

    echo
    echo "--- hardware component ---"
    ros2_q 10 ros2 control list_hardware_components | head -10
    echo
    echo "--- interfaces (expect 2 velocity commands, 2 velocity + 2 position states) ---"
    ros2_q 10 ros2 control list_hardware_interfaces | head -14
    echo
    echo "--- controllers ---"
    ros2_q 10 ros2 control list_controllers | head -6
    echo
    echo "--- what the plugin read off the device ---"
    grep -iE "counts/rev|Preset|Configured for" /tmp/stack.log | tail -5

    local pos
    pos=$(ros2_q 10 ros2 control list_hardware_interfaces | grep -c "wheel_joint/position")
    echo
    if [ "$pos" = "2" ]; then
        echo '############ STACK: OK - position states present. Go on to spin ############'
    else
        echo "############ STACK: ⚠️  expected 2 position state interfaces, found $pos ############"
        return 1
    fi
}

# ============================================================== STAGE: spin ==
stage_spin() {
    confirm_motion "WHEELS OFF THE GROUND. Put the robot on a block or box so
│  both wheels spin freely. It will drive forward, then turn."
    echo "############ SPIN (wheels off the ground) ############"
    check_port_free || return 1
    arm_safety_trap
    # SLOW by default: duty limit 0.3, so the first motion on real hardware is
    # gentle. It also reports hb_required=0, so this stage does NOT exercise the
    # heartbeat — `floor` runs NORMAL and does.
    launch_stack "${PRESET:-SLOW}" || return 1

    echo
    echo "--- forward, 4 s ---"
    local before after tm ts
    before="$(wheel_pos)" || before=""
    start_driving 0.15 0.0
    if wait_for_motion 10; then
        tm=$(date +%s.%N)
        sleep 4
    else
        echo "  ⚠️ the wheels never started turning — no command reached the"
        echo "     controller, or the controller refused it. Nothing below means"
        echo "     anything; check /tmp/stack.log before reading on."
        tm=""
    fi
    stop_driving
    ts=$(date +%s.%N)
    after="$(wheel_pos)" || after=""

    # ⚠️ JUDGE THE SPEED, NOT THE DISTANCE. How long the leg actually ran has
    # been wrong twice -- `ros2 topic pub` start-up latency sits between the
    # command to drive and the first command delivered, and waiting for motion
    # did not remove all of it. Dividing the travel by the window the wheels were
    # genuinely driven gives a figure that holds whatever the leg's length turned
    # out to be, and it is the figure that says whether the controller tracks.
    if [ -n "$before" ] && [ -n "$after" ] && [ -n "$tm" ]; then
        python3 - "$before" "$after" "$tm" "$ts" 0.15 <<'FWD'
import sys
bl, br = (float(x) for x in sys.argv[1].split())
al, ar = (float(x) for x in sys.argv[2].split())
tm, ts, lin = float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
dt = ts - tm
dl, dr = al - bl, ar - br
target = lin / 0.05                      # rad/s at the wheel, r = 0.05 m
print("  left  turned %+.4f rad, right turned %+.4f rad" % (dl, dr))
print("  driven for %.2f s (measured; the nominal leg is 4 s + a 1 s stop)" % dt)
if dt > 0.2:
    print("  achieved %.3f / %.3f rad/s against %.3f commanded  ->  %.0f%% / %.0f%%"
          % (dl / dt, dr / dt, target, dl / dt / target * 100, dr / dt / target * 100))
diff = abs(dl - dr)
print("  left/right difference: %.4f rad (%.2f%%) -- two real encoders should"
      % (diff, diff / max(abs(dl), 1e-9) * 100))
print("  differ a little; identical to every digit would mean one counter, not two")
FWD
        echo "  (read by joint name: before [$before] after [$after];"
        echo "   every raw /joint_states reading is kept in /tmp/joint_states_raw.yaml)"
    else
        echo "  ⚠️ could not read wheel positions; the lines above are all there is."
    fi
    after=$(ros2_q 10 ros2 topic echo /joint_states --once | grep -A2 position | tail -2)
    echo
    echo "  CHECK BY EYE:"
    echo "    · both wheels turned FORWARD (the robot would have gone forward)"
    echo "    · both angles INCREASED"
    local ox; ox="$(odom_x)" || ox="UNAVAILABLE"
    echo "    · odom x increased: $ox"
    echo
    echo "  ⚠️  If a wheel turns backwards, or one angle decreases, the sign"
    echo "      convention is wrong on that side — fix it on the DEVICE"
    echo "      (kin.invert_left / kin.invert_right), not in the URDF, so the"
    echo "      Python node and this stack agree."

    echo
    echo "--- turn in place, 3 s ---"
    local tb ta
    tb="$(wheel_pos)" || tb=""
    start_driving 0.0 0.8
    if wait_for_motion 10; then
        sleep 3
    else
        echo "  ⚠️ THE TURN NEVER HAPPENED — the wheels did not move at all."
        echo "     This leg used to be 3 s long, which was shorter than the time"
        echo '     ros2 topic pub needs to start, so it was killed before it'
        echo "     published anything. If you see this now, the cause is"
        echo "     something else and the log is the place to look."
    fi
    stop_driving
    ta="$(wheel_pos)" || ta=""
    # ⚠️ The turn is the leg that can prove el and er are two counters rather
    # than one value reported twice, because it drives the sides in OPPOSITE
    # directions. Leaving it to the eye alone cost a whole run: the leg silently
    # never happened and nothing in the output said so.
    if [ -n "$tb" ] && [ -n "$ta" ]; then
        python3 - "$tb" "$ta" <<'TURN'
import sys
bl, br = (float(x) for x in sys.argv[1].split())
al, ar = (float(x) for x in sys.argv[2].split())
dl, dr = al - bl, ar - br
print("  left turned %+.4f rad, right turned %+.4f rad" % (dl, dr))
if abs(dl) < 0.05 and abs(dr) < 0.05:
    print("  ⚠️ NEITHER WHEEL MOVED -- the turn did not happen.")
elif dl < 0 < dr:
    print("  OK: left backward, right forward -- counter-clockwise, as commanded.")
elif dr < 0 < dl:
    print("  ⚠️ REVERSED: left forward, right backward. The robot turned the")
    print("     WRONG WAY. Fix kin.invert_left / kin.invert_right ON THE DEVICE,")
    print("     so the Python node and this stack agree.")
else:
    print("  ⚠️ BOTH SIDES WENT THE SAME WAY on a turn-in-place command.")
    print("     Either one side is not being driven, or el and er are not")
    print("     independent after all.")
TURN
    fi
    echo "  (counter-clockwise seen from above; odom yaw should have increased)"

    echo
    echo "--- plugin log ---"
    echo "  what the plugin actually put on the wire:"
    grep -iE "WHEEL commanded" /tmp/stack.log | tail -8 | sed 's/^/    /'
    echo
    grep -iE "fault|warn|overrun|re-based|stale" /tmp/stack.log | tail -10
    echo
    echo '############ SPIN done - if the directions were right, go on to floor ############'
}

# ============================================================= STAGE: floor ==
# ⚠️ The tape figure is typed by hand at the robot, and the units are the easy
# thing to get wrong. A ~2 m run measured as "2164" is millimetres; taken as
# metres it yields an error of -99.9 % and a verdict blaming the wheel radius,
# which is a confident wrong answer -- the worst kind. So: accept an explicit
# unit, and refuse a bare number that cannot be metres on a 3 m run rather than
# computing a verdict from it.
#
# Prints "OK <metres>" or "ERR <reason>" on stdout, so the caller can tell the
# two apart without juggling stderr.
to_metres() {
    printf '%s' "$1" | python3 -c '
import re, sys
raw = sys.stdin.read().strip().lower().replace(" ", "")
mt = re.fullmatch(r"([-+]?[0-9]*\.?[0-9]+)(mm|cm|m)?", raw)
if not mt:
    print("ERR could not read %r as a distance" % raw); sys.exit(0)
v, unit = float(mt.group(1)), mt.group(2)
if v <= 0:
    print("ERR a distance must be positive"); sys.exit(0)
if unit:
    v *= {"mm": 0.001, "cm": 0.01, "m": 1.0}[unit]
elif v > 20:
    print("ERR %g cannot be metres -- this run is about 2 m. If you measured in "
          "millimetres type %smm; in centimetres, %scm."
          % (v, mt.group(1), mt.group(1)))
    sys.exit(0)
print("OK %.6f" % v)'
}

stage_floor() {
    confirm_motion "FLOOR RUN. Clear 3 m of flat floor. Mark the starting point
│  under a FIXED point on the chassis. The robot drives straight at
│  0.25 m/s for 8 s, roughly 2 m."
    echo "############ FLOOR RUN ############"
    check_port_free || return 1
    arm_safety_trap
    # NORMAL here, deliberately: it is the preset that declares hb_required=1,
    # so this is the stage that proves the plugin's heartbeat keeps a
    # heartbeat-gated controller alive through a sustained drive.
    launch_stack "${PRESET:-NORMAL}" || return 1
    grep -i "Preset" /tmp/stack.log | tail -1

    echo
    local x0 x1 t0 t1
    # ⚠️ Prove odometry is readable BEFORE driving. Without this the robot makes
    # its 2 m run and only then finds it has nothing to compare, which wastes the
    # one part of this test that needs a tape measure and a clear floor.
    if ! x0=$(odom_x); then
        echo "REFUSED: cannot read /diff_drive_controller/odom — nothing to"
        echo "  measure against, so the run would tell you nothing. Check the"
        echo "  controller is publishing:  ros2 topic hz /diff_drive_controller/odom"
        return 1
    fi
    start_driving 0.25 0.0
    if ! wait_for_motion 10; then
        echo "REFUSED: the wheels never started turning, so there is nothing to"
        echo "  measure. Check /tmp/stack.log."
        stop_driving
        return 1
    fi
    # ⚠️ t0 is taken HERE, once the robot is moving — not when the publisher was
    # launched. Timing from the launch puts the publisher's start-up inside the
    # window and under-reports m/s by roughly a fifth over an 8 s run.
    t0=$(date +%s.%N)
    sleep 8
    stop_driving
    x1=$(odom_x) || { echo "  ⚠️ odometry unreadable AFTER the run; distance unknown."; return 1; }
    t1=$(date +%s.%N)

    # ⚠️ ASK FOR THE TAPE FIGURE NOW, after the robot has stopped and before
    # anything else moves it. --distance cannot do this job on its own: it is
    # supplied BEFORE the run, so it can only ever be compared against a
    # different run's odometry than the one it was measured from. Used as
    # originally documented it meant driving twice and comparing mismatched
    # runs. It is still accepted, for a rig where the distance is known in
    # advance, but asking afterwards is the only order that describes THIS run.
    local measured="${DISTANCE:-}" metres="" verdict="" _try
    if [ -n "$measured" ]; then
        verdict="$(to_metres "$measured")"
        case "$verdict" in
            OK\ *) metres="${verdict#OK }" ;;
            *)     echo "  ⚠️ --distance $measured: ${verdict#ERR }"
                   echo "  No comparison made; the drive itself is still reported." ;;
        esac
    else
        echo
        echo "  Measure the distance travelled now, from the mark to the same"
        echo "  fixed point on the chassis."
        for _try in 1 2 3; do
            printf '  Distance -- metres, or with a unit (2.05, 2050mm, 205cm).'
            printf '\n  Press enter to skip: '
            read -r measured
            [ -z "$measured" ] && break
            verdict="$(to_metres "$measured")"
            case "$verdict" in
                OK\ *) metres="${verdict#OK }"; break ;;
                *)     echo "  ⚠️ ${verdict#ERR }" ;;
            esac
        done
        if [ -n "$measured" ] && [ -z "$metres" ]; then
            echo "  Giving up on the measurement. The drive itself is still"
            echo "  reported below, and the figure can be compared by hand."
        fi
    fi

    python3 - "$x0" "$x1" "$t0" "$t1" "$metres" <<'PY'
import sys
x0, x1, t0, t1 = (float(a) for a in sys.argv[1:5])
measured = sys.argv[5].strip()
d, dt = x1 - x0, t1 - t0
print(f"  /odom says: {d:.4f} m in {dt:.2f} s  ->  {d/dt:.4f} m/s")
if measured:
    # Already validated and normalised to metres by to_metres(); this guard
    # only catches a future caller that forgets to do that.
    try:
        m = float(measured)
    except ValueError:
        print(f"  (internal: '{measured}' is not a number of metres)")
        raise SystemExit(0)
    err = (d - m) / m * 100
    print(f"  tape says : {m:.4f} m")
    print(f"  error     : {err:+.2f} %")
    print()
    if abs(err) < 2:
        print("  PASS. Within the tolerance used for the chassis calibration.")
    else:
        print("  ⚠️  OUT OF TOLERANCE. In order of likelihood:")
        print("     1. wheel_radius / wheel_separation in controllers.yaml — the")
        print("        `link` stage checks these against the device; re-read it.")
        print("     2. wheel slip, which no amount of odometry maths will fix")
        print("     3. kin.counts_per_rev wrong ON THE DEVICE")
        print("     Note the SIGN: odom long means our radius is too big.")
else:
    print()
    print("  No tape figure given, so this run says only that the robot drove and")
    print("  what /odom made of it. The comparison IS the stage.")
PY

    echo
    echo "--- overruns and faults during the run ---"
    # ⚠️ NOT a bare count of lines matching "overrun". controller_manager
    # prints "Overruns handling is : enabled" at start-up on every run, so a
    # count matched that banner and reported 1 overrun on a clean run -- the
    # check said the loop missed a deadline when it had not. Exclude the
    # banner, and show what matched rather than only how many, because the
    # timing in an overrun line is the whole value of seeing it.
    local _ovr
    _ovr="$(grep -iE "overrun" /tmp/stack.log | grep -ivE "Overruns handling is")"
    if [ -z "$_ovr" ]; then
        echo "  overruns: 0"
    else
        echo "  overruns: $(printf '%s\n' "$_ovr" | wc -l | tr -d ' ')"
        printf '%s\n' "$_ovr" | tail -5 | sed 's/^/    /'
    fi
    grep -iE "fault|stale|re-based" /tmp/stack.log | tail -5
}

# Print the interesting lines added to the stack log since the last call.
#
# ⚠️ Replaces a `timeout 60 tail -f /tmp/stack.log | grep` that blocked the
# whole stage for a fixed minute whether or not anything happened, and made it
# impossible to ask the operator to do something and then report what that
# produced. Tracking a line offset instead attributes each line to the phase it
# happened in, which is the whole point of watching a fault unfold.
log_new() {
    local total
    # ⚠️ The `< file` redirection is the shell's, not wc's, so redirecting wc's
    # stderr does not silence a missing log -- test for the file instead. And
    # `wc -l` pads its count with spaces, which survives into STALL_MARK and
    # into every message that prints it.
    [ -f /tmp/stack.log ] || { STALL_MARK=0; return 0; }
    total="$(wc -l < /tmp/stack.log | tr -d '[:space:]')"
    total="${total:-0}"
    STALL_MARK="${STALL_MARK:-0}"
    if [ "$total" -gt "$STALL_MARK" ]; then
        sed -n "$((STALL_MARK + 1)),${total}p" /tmp/stack.log \
          | grep -iE "fault|stall|re-based|enable|error|recover|inactive|active" \
          | sed 's/^/    /'
    fi
    STALL_MARK="$total"
}

# ============================================================= STAGE: stall ==
#
# Plan item 6. This is the one check that only hardware can do: the simulator
# has no encoder to unplug.
#
# ⚠️ THE PLUGIN DOES NOT RECOVER BY ITSELF, and the first version of this stage
# told the operator that it did -- "plug it back in and the stack will
# re-ENABLE". It will not. write() refuses to command while a fault is latched
# and says so in as many words ("Deactivate and activate the component to
# recover"), so reconnecting the encoder produces nothing at all: no ENABLE, no
# resync, no re-base. Anyone following those instructions would have watched a
# silent 60 s window and concluded the re-base was broken, when in fact it had
# never been asked to run. Not auto-recovering is the right behaviour -- a
# robot should not re-enable itself after a feedback fault -- so the fix is for
# the stage to perform the documented recovery rather than for the plugin to
# stop latching. That cycle is now part of the stage.
#
# ⚠️ It also printed `odom x now` at the end with nothing to compare it
# against, which is the same fault as the old `--distance` flag: the entire
# check is "did odom step", and a single sample cannot answer it.
#
# The recovery cycle was proven against the real board on 2026-12-16, with no
# commands published and no encoder unplugged, to confirm the stage drives the
# mechanism it means to before anyone is asked to unplug anything:
#
#     set orcp inactive  -> "Inactive: motors disabled."
#     set orcp active    -> "Active: wheels commanded by velocity."
#                           "Encoder origin re-based; the motion across the
#                            discontinuity is not reported."
#
# So the re-base genuinely fires on the activate, and what the hardware run
# adds is the only part a bench cannot fake: whether it fires onto the RIGHT
# origin when the counts either side are from a broken encoder.
stage_stall() {
    confirm_motion "ENCODER FAULT TEST. The robot drives slowly while you UNPLUG
│  ONE ENCODER. Keep the wheels OFF THE GROUND for this — the
│  robot's behaviour during the fault is the thing under test."
    echo "############ ENCODER STALL ############"
    check_port_free || return 1
    arm_safety_trap
    launch_stack "${PRESET:-NORMAL}" || return 1

    STALL_MARK=0
    log_new > /dev/null   # swallow the start-up chatter

    echo
    echo "Driving slowly. The wheels must be off the ground."
    start_driving 0.10 0.0
    if wait_for_motion 15; then
        echo "  wheels turning."
    else
        echo "  ⚠️ the wheels never turned, so there is no live encoder series"
        echo "     to break. Aborting rather than reporting a fault test that"
        echo "     never had anything to fault."
        stop_driving
        return 1
    fi

    local x_drive
    x_drive="$(odom_x)" || {
        echo "  ⚠️ odometry unreadable while driving; the step figure would have"
        echo "     nothing to anchor to. Aborting."
        stop_driving
        return 1
    }
    echo "  odom x while driving: $x_drive m"

    cat <<'EOF'

  ──────────────────────────────────────────────────────────────────
   NOW UNPLUG ONE ENCODER.

   Expect:
     1. ! FAULT ENCODER_STALL from the controller
     2. the motors stop on their own -- the fault is authoritative
        (ORCP v1.2 §6.3), so they have already stopped before the
        host hears about it
     3. the plugin reports the fault and refuses further commands

   No key press needed -- the robot keeps driving and this watches
   the wheel positions until one side stops counting.
  ──────────────────────────────────────────────────────────────────
EOF

    # ⚠️ THE PRESS WAS THE BUG. The stage used to ask the operator to press
    # enter after unplugging and then stopped driving about 3.5 s later (a
    # sleep plus an odom_x round trip). Nothing tied the press to the physical
    # act: unplug a moment after pressing and the window of "driving with a
    # dead encoder" shrinks towards zero, the target falls to 0 as soon as the
    # publisher dies, |target| > motor.stall_vel stops holding, and the
    # debounce in App/Src/safety.c resets without ever reaching
    # motor.stall_ms. The board then never faults and the stage reports "no
    # ENCODER_STALL" as though the firmware were the problem.
    #
    # Proven over plain ORCP on 2026-12-16: driven continuously, the board
    # faults 0.5 s after the disconnect -- dead on motor.stall_ms -- and sets
    # encstall_r=1. The detector is sound. What this stage has to guarantee is
    # only that the robot is STILL BEING COMMANDED when the encoder goes, so it
    # keeps driving and watches the counts rather than asking, which takes the
    # operator out of the timing altogether.
    local saw_fault=1 saw_freeze=1 x_fault=""
    local wp p_l p_r l0="" r0="" d_l d_r still_l=0 still_r=0 i
    wp="$(wheel_pos)" && { l0="${wp%% *}"; r0="${wp##* }"; }
    echo "  watching the wheel positions (up to 30 s, no press needed)..."
    for i in $(seq 1 30); do
        sleep 1
        if grep -qi 'ENCODER_STALL' /tmp/stack.log; then
            echo "  ✔ ENCODER_STALL seen after ~${i}s."
            saw_fault=0
            break
        fi
        wp="$(wheel_pos)" || continue
        p_l="${wp%% *}"; p_r="${wp##* }"
        if [ -n "$l0" ]; then
            d_l="$(awk -v a="$p_l" -v b="$l0" 'BEGIN{d=a-b; print (d<0?-d:d)}')"
            d_r="$(awk -v a="$p_r" -v b="$r0" 'BEGIN{d=a-b; print (d<0?-d:d)}')"
            # 0.02 rad is ~7 counts at 2249/rev: well below any real rotation,
            # well above the quantisation of a position that is a whole
            # number of counts.
            if awk -v d="$d_l" 'BEGIN{exit !(d < 0.02)}'; then
                still_l=$((still_l + 1))
            else
                still_l=0
            fi
            if awk -v d="$d_r" 'BEGIN{exit !(d < 0.02)}'; then
                still_r=$((still_r + 1))
            else
                still_r=0
            fi
            # Announced once: the condition holds for every sample until the
            # fault arrives, and a line a second buries the log it is in.
            if [ "$saw_freeze" -ne 0 ]; then
                if [ "$still_l" -ge 2 ] && [ "$still_r" -eq 0 ]; then
                    echo "  ✔ LEFT wheel position has stopped advancing while the"
                    echo "    right keeps going -- the disconnection has landed."
                    echo "    Waiting for ENCODER_STALL; the robot is still driven."
                    saw_freeze=0
                elif [ "$still_r" -ge 2 ] && [ "$still_l" -eq 0 ]; then
                    echo "  ✔ RIGHT wheel position has stopped advancing while the"
                    echo "    left keeps going -- the disconnection has landed."
                    echo "    Waiting for ENCODER_STALL; the robot is still driven."
                    saw_freeze=0
                fi
            fi
        fi
        l0="$p_l"; r0="$p_r"
    done

    echo "  --- log since the drive started ---"
    log_new
    x_fault="$(odom_x)" || x_fault=""

    if [ "$saw_fault" -ne 0 ]; then
        if [ "$saw_freeze" -eq 0 ]; then
            echo "  ⚠️ A WHEEL FROZE AND NO ENCODER_STALL FOLLOWED, with the"
            echo "     robot commanded throughout. The board faults within"
            echo "     500 ms of the same disconnection over plain ORCP, so"
            echo "     this is a finding about the stack above it rather than"
            echo "     the firmware. Keep /tmp/stack.log."
        else
            echo "  ⚠️ NO FAULT AND NO FROZEN WHEEL in 30 s, so no encoder was"
            echo "     disconnected and the board was never given a stall to"
            echo "     detect. What follows is a dry run of the recovery"
            echo "     mechanism, not evidence about it."
        fi
    fi

    # ⚠️ Stop commanding BEFORE cycling the component. Publishing into a
    # component that is being deactivated gets the commands dropped and fills
    # the log with timeouts that look like part of the fault.
    stop_driving

    cat <<'EOF'

  ──────────────────────────────────────────────────────────────────
   NOW PLUG THE ENCODER BACK IN.

   Nothing will happen on its own -- the plugin latches the fault and
   waits for a human, which is what it should do. This stage then
   performs the documented recovery: a deactivate/activate cycle on
   the `orcp` component, which re-issues ENABLE and arms the re-base.

   This is the only press in the stage, and it is safe to be late:
   the robot is already stopped and nothing is being timed.

   Press enter once it is plugged back in.
  ──────────────────────────────────────────────────────────────────
EOF
    read -r _

    local x_before
    x_before="$(odom_x)" || {
        echo "  ⚠️ odometry unreadable before the recovery; no step can be"
        echo "     measured. Aborting."
        return 1
    }
    echo "  odom x before recovery: $x_before m"

    echo "  cycling the orcp component: active -> inactive -> active"
    ros2_q 30 ros2 control set_hardware_component_state orcp inactive | sed 's/^/    /'
    sleep 1
    ros2_q 30 ros2 control set_hardware_component_state orcp active | sed 's/^/    /'
    sleep 2
    log_new

    # Jazzy leaves the controllers alone across a hardware-component cycle.
    # Measured on hardware 2026-12-16: both stayed `active` and their command
    # interfaces stayed `[claimed]` right through active -> inactive -> active,
    # so this loop is normally a no-op and says so.
    #
    # ⚠️ It is kept because the failure it guards against is silent and
    # points the wrong way: if a controller ever did drop out, the resume drive
    # below would publish into a dead controller and the stage would report
    # "the wheels did not turn" as though the plugin had failed to recover.
    # Two service calls against an afternoon of hunting the wrong component.
    local c
    for c in joint_state_broadcaster diff_drive_controller; do
        if ros2_q 15 ros2 control list_controllers | grep -qE "^${c}[[:space:]].*active"; then
            echo "  $c is still active."
        else
            echo "  re-activating $c"
            ros2_q 30 ros2 control set_controller_state "$c" active | sed 's/^/    /'
        fi
    done

    if grep -qi 're-based' /tmp/stack.log; then
        echo "  ✔ 'Encoder origin re-based' seen."
    else
        echo "  ⚠️ no re-base line in the log. Either the component did not"
        echo "     activate or no resync was armed; the step figure below is"
        echo "     then not evidence about the re-base either way."
    fi

    local x_after
    x_after="$(odom_x)" || {
        echo "  ⚠️ odometry unreadable after the recovery; no step can be"
        echo "     measured. Aborting."
        return 1
    }
    echo "  odom x after recovery:  $x_after m"

    echo
    echo "  Resuming the drive, to confirm the stack commands the robot again."
    start_driving 0.10 0.0
    if wait_for_motion 15; then
        echo "  wheels turning again."
    else
        echo "  ⚠️ the wheels did NOT turn after the recovery. The fault"
        echo "     handling stopped the robot and nothing brought it back."
    fi
    sleep 3
    stop_driving
    local x_end
    x_end="$(odom_x)" || x_end=""

    echo
    echo "--- what odom did across the fault and the recovery ---"
    python3 - "$x_drive" "$x_fault" "$x_before" "$x_after" "$x_end" <<'PY'
import sys


def num(s):
    s = s.strip()
    return float(s) if s else None


drive, fault, before, after, end = (num(a) for a in sys.argv[1:6])


def shown(v):
    return "%.4f m" % v if v is not None else "unreadable"


# ⚠️ THE ONE DECISIVE NUMBER is after - before. Across that interval the robot
# is not commanded at all: the fault is latched, the component is deactivated,
# and it is activated again with its commands zeroed. Any travel reported there
# is travel that did not happen -- it is the plugin carrying the old count
# series onto the new one instead of re-basing.
#
# 0.05 m is one 2 Hz sample of this stage's own 0.10 m/s drive. A real re-base
# failure is not a near miss: a disconnected input counts electrical noise, so
# the phantom travel runs to metres and is orders of magnitude clear of this.
STEP_LIMIT = 0.05

print("  odom while driving   : %s" % shown(drive))
print("  odom at the fault    : %s" % shown(fault))
print("  odom before recovery : %s" % shown(before))
print("  odom after recovery  : %s" % shown(after))
print("  odom after resuming  : %s" % shown(end))
print()

step = abs(after - before)
print("  STEP ACROSS THE RECOVERY: %.4f m  (limit %.2f m)" % (step, STEP_LIMIT))
print()
if step <= STEP_LIMIT:
    print("  PASS. The motion during the fault is not reported. That is the")
    print("        honest answer rather than a missing feature -- a")
    print("        disconnected encoder counts noise, so the travel across the")
    print("        fault is genuinely unknown and no number would be true.")
else:
    print("  ⚠️  FAIL. odom advanced %.4f m while the robot was not commanded" % step)
    print("      to move and could not have travelled. The plugin integrated")
    print("      across the discontinuity instead of re-basing: see")
    print("      arm_resync() and CountUnwrapper::rebase() in orcp_system.cpp.")

if fault is not None and drive is not None:
    print()
    print("  travel from the start of the drive to the fault: %+.4f m" % (fault - drive))
    print("    (short by design -- the fault stops the motors)")
if end is not None:
    print("  travel after resuming: %+.4f m" % (end - after))
    print("    (non-zero is the point: the stack drives the robot again after")
    print("     a fault and a recovery)")
PY
}

case "$STAGE" in
    link)  stage_link  ;;
    scan)  stage_scan  ;;
    stack) stage_stack ;;
    spin)  stage_spin  ;;
    floor) stage_floor ;;
    stall) stage_stall ;;
esac
