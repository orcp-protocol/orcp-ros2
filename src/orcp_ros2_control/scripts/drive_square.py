#!/usr/bin/env python3
"""Drive a closed square and report how far from the start the robot thinks it is.

Why a square, and why closed-loop on odometry rather than on a stopwatch:

  * A timed profile measures the controller's command path and nothing else. If
    the wheel radius is wrong by 5%, a timed square still "succeeds" — it just
    draws a smaller square, and nothing in the output says so.
  * Driving each side until ODOMETRY says the side is done, then closing the
    loop back to the origin, turns a geometry error into a closure error you can
    read in millimetres. That is a measurement, not a demonstration.

⚠️ This reports the robot's OWN estimate of where it is. A small closure error
means the odometry is self-consistent, NOT that the robot is where it says it
is. Only a tape measure on a real floor can tell you that — which is exactly
what this script is for on hardware: drive it, then measure the gap between the
robot's reported closure error and the real one.

Against the ros2_control stack the robot arms itself, because the plugin issues
ENABLE in on_activate. ⚠️ Against the Python node in src/orcp_ros2 it does NOT:
that node leaves arming to the operator and the NORMAL preset starts disarmed,
so the robot sits still and every side times out. Call the service first:

    ros2 service call /orcp_driver/enable std_srvs/srv/SetBool "{data: true}"

Usage, with the stack already up:

    ros2 run orcp_ros2_control drive_square
    ros2 run orcp_ros2_control drive_square --ros-args -p side:=0.5 -p speed:=0.15

Against the Python node, whose topics and message type both differ:

    ros2 run orcp_ros2_control drive_square --ros-args \\
        -p cmd_topic:=/cmd_vel -p odom_topic:=/odom -p use_stamped:=false
"""

import math
import sys

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


def yaw_of(q):
    """Yaw from a quaternion. Roll and pitch are ignored: this is a ground robot."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    """Fold an angle into (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


class Segment:
    """One leg of the profile: drive a distance, or turn an angle, or hold still.

    ⚠️ A turn's `target` is CUMULATIVE heading from the start of the profile, not
    an increment. Corner n aims at n * 90 degrees from the origin heading, so a
    corner that stops a fraction short is made up by the next one instead of
    being added to a running total. With per-corner targets the residual
    accumulates: a stopping rule that halts 0.5 degrees early four times over
    leaves the robot 2 degrees off and ~28 mm from its start, which reads as
    odometry drift and is nothing of the kind.
    """

    def __init__(self, kind, target, label):
        self.kind = kind            # "drive" | "turn" | "settle"
        self.target = target        # metres, cumulative radians, or seconds
        self.label = label
        self.measured = None        # filled in when the segment completes


class DriveSquare(Node):

    def __init__(self):
        super().__init__("drive_square")

        self.declare_parameter("side", 1.0)
        self.declare_parameter("speed", 0.2)
        self.declare_parameter("turn_speed", 0.8)
        self.declare_parameter("laps", 1)

        # ⚠️ Each leg approaches its target proportionally rather than running at
        # full command and stopping dead. diff_drive_controller limits
        # deceleration as well as acceleration, so a bang-bang leg coasts past
        # the target by v^2 / 2a AFTER the command goes to zero: at the default
        # 0.8 rad/s against angular.z.max_acceleration 3.0 that is 0.107 rad, or
        # 6 degrees, on EVERY corner. Four corners of 96 degrees do not close
        # into a square, and the resulting closure error looks exactly like bad
        # odometry while actually being a bad profile.
        #
        # Tapering means the leg ends at walking pace, where the remaining
        # overshoot is under half a millimetre and a hundredth of a degree.
        self.declare_parameter("approach_gain_linear", 1.0)
        self.declare_parameter("approach_gain_angular", 2.0)
        self.declare_parameter("min_speed", 0.03)
        self.declare_parameter("min_turn_speed", 0.03)
        # ⚠️ A leg stops as soon as it is within tolerance, so it stops SHORT by
        # up to the tolerance — the tolerance is not a band around the target,
        # it is a systematic undershoot. Keep both small enough that the
        # residual is far below the odometry error being looked for, and keep
        # them above one tick of the minimum speed (min_turn_speed / control_rate
        # = 0.0006 rad) or the leg cannot satisfy its own exit condition.
        #
        # Four equal sides and four square corners close regardless of how long
        # the sides are, so distance_tolerance costs nothing in closure — it
        # only makes the square slightly smaller than asked. Heading is the one
        # that matters.
        self.declare_parameter("distance_tolerance", 0.002)
        self.declare_parameter("angle_tolerance", 0.003)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("settle_time", 1.0)
        self.declare_parameter("segment_timeout", 60.0)
        # Separate from segment_timeout, because waiting for the stack to come
        # up is a different failure from a segment stalling: this one fires when
        # no odometry EVER arrives, which means the controllers never reached
        # active, not that the robot would not move.
        self.declare_parameter("odom_timeout", 90.0)
        self.declare_parameter("cmd_topic", "/diff_drive_controller/cmd_vel")
        self.declare_parameter("odom_topic", "/diff_drive_controller/odom")
        # ⚠️ Jazzy's diff_drive_controller subscribes to TwistStamped. The
        # Python node in src/orcp_ros2 takes a bare Twist. Publishing the wrong
        # one is silent: the topic name matches, the types do not, and the robot
        # simply never moves.
        self.declare_parameter("use_stamped", True)

        g = self.get_parameter
        self.side = g("side").value
        self.speed = abs(g("speed").value)
        self.turn_speed = abs(g("turn_speed").value)
        self.laps = int(g("laps").value)
        self.rate = g("control_rate").value
        self.settle_time = g("settle_time").value
        self.segment_timeout = g("segment_timeout").value
        self.odom_timeout = g("odom_timeout").value
        self.k_lin = g("approach_gain_linear").value
        self.k_ang = g("approach_gain_angular").value
        self.min_speed = g("min_speed").value
        self.min_turn_speed = g("min_turn_speed").value
        self.dist_tol = g("distance_tolerance").value
        self.angle_tol = g("angle_tolerance").value
        self.use_stamped = g("use_stamped").value
        self.started_at = self.get_clock().now().nanoseconds / 1e9

        msg_type = TwistStamped if self.use_stamped else Twist
        self.pub = self.create_publisher(msg_type, g("cmd_topic").value, 10)

        # Odometry is published best-effort by some stacks and reliable by
        # others; asking for best-effort matches both, because a reliable
        # publisher satisfies a best-effort subscriber but not the reverse.
        self.sub = self.create_subscription(
            Odometry, g("odom_topic").value, self.on_odom,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

        self.pose = None            # (x, y, yaw) most recently received
        self.speed_now = 0.0
        self.origin = None          # pose when the first segment started
        self.seg_start = None       # pose when the current segment started
        self.seg_began_at = None    # clock time the current segment started
        # Unwrapped heading travelled since the profile began, accumulated on
        # EVERY tick and not only during turns — a straight that curves is
        # heading change too, and a turn target measured against a total that
        # ignored it would aim at the wrong place.
        self.total_turned = 0.0
        self.seg_turn_start = 0.0   # total_turned when the current turn began
        self.last_yaw = None

        self.segments = self.build_profile()
        self.index = 0
        self.finished = False
        self.failure = None

        self.timer = self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            f"drive_square: {self.laps} lap(s) of a {self.side:.3f} m square at "
            f"{self.speed:.3f} m/s, turning at {self.turn_speed:.3f} rad/s")
        self.get_logger().info(
            f"commanding {g('cmd_topic').value} "
            f"({'TwistStamped' if self.use_stamped else 'Twist'}), "
            f"reading {g('odom_topic').value}")

    def build_profile(self):
        segs = [Segment("settle", self.settle_time, "settle")]
        for lap in range(self.laps):
            for corner in range(4):
                n = lap * 4 + corner + 1
                segs.append(Segment("drive", self.side, f"side {n}"))
                segs.append(Segment("settle", self.settle_time, f"stop after side {n}"))
                # Cumulative, not per-corner — see Segment's docstring.
                segs.append(Segment("turn", n * math.pi / 2.0, f"turn {n}"))
                segs.append(Segment("settle", self.settle_time, f"stop after turn {n}"))
        return segs

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        v = msg.twist.twist.linear
        self.speed_now = math.hypot(v.x, v.y)

    def publish(self, lin, ang):
        if self.use_stamped:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.twist.linear.x = float(lin)
            m.twist.angular.z = float(ang)
        else:
            m = Twist()
            m.linear.x = float(lin)
            m.angular.z = float(ang)
        self.pub.publish(m)

    def tick(self):
        if self.finished:
            return

        if self.pose is None:
            # Nothing to steer by yet. Do not command motion before the first
            # odometry frame: the profile would start measuring from a pose it
            # never saw. Waiting here is normal and expected — this node can be
            # launched alongside the stack and will sit still until the
            # controllers reach active.
            self.publish(0.0, 0.0)
            waited = self.get_clock().now().nanoseconds / 1e9 - self.started_at
            if waited > self.odom_timeout:
                self.fail(
                    f"no odometry on {self.sub.topic_name} after "
                    f"{self.odom_timeout:.0f} s. The controllers never reached "
                    f"active — check `ros2 control list_controllers` and the "
                    f"hardware interface's log for GEOMETRY MISMATCH.")
            return

        now = self.get_clock().now().nanoseconds / 1e9

        # Accumulate heading before anything reads it. Shortest-angle steps
        # between successive samples, so a pass through +/-pi does not read as a
        # turn back the other way.
        if self.last_yaw is not None:
            self.total_turned += wrap(self.pose[2] - self.last_yaw)
        self.last_yaw = self.pose[2]

        if self.seg_start is None:
            self.origin = self.pose
            self.begin_segment(now)

        seg = self.segments[self.index]
        elapsed = now - self.seg_began_at

        if elapsed > self.segment_timeout:
            self.fail(f"{seg.label} did not finish within "
                      f"{self.segment_timeout:.0f} s — is the robot armed and "
                      f"is {self.pub.topic_name} the topic the controller reads?")
            return

        if seg.kind == "settle":
            self.publish(0.0, 0.0)
            # Hold zero for the full settle time AND require the robot to have
            # actually stopped. diff_drive_controller decelerates under its own
            # acceleration limit, so "commanded zero" and "stationary" are a
            # couple of hundred milliseconds apart.
            if elapsed >= seg.target and self.speed_now < 0.01:
                seg.measured = elapsed
                self.advance(now)

        elif seg.kind == "drive":
            moved = math.dist(self.pose[:2], self.seg_start[:2])
            remaining = seg.target - moved
            if remaining <= self.dist_tol:
                seg.measured = moved
                self.publish(0.0, 0.0)
                self.advance(now)
            else:
                # Taper into the target; see approach_gain_linear.
                v = min(self.speed, max(self.min_speed, self.k_lin * remaining))
                self.publish(v, 0.0)

        elif seg.kind == "turn":
            # seg.target is CUMULATIVE heading from the profile's start, so a
            # corner that fell short is corrected here rather than carried.
            remaining = seg.target - self.total_turned
            if remaining <= self.angle_tol:
                seg.measured = self.total_turned - self.seg_turn_start
                self.publish(0.0, 0.0)
                self.advance(now)
            else:
                w = min(self.turn_speed,
                        max(self.min_turn_speed, self.k_ang * remaining))
                self.publish(0.0, w)

    def begin_segment(self, now):
        self.seg_start = self.pose
        self.seg_began_at = now
        self.seg_turn_start = self.total_turned
        self.get_logger().info(f"-> {self.segments[self.index].label}")

    def advance(self, now):
        self.index += 1
        if self.index >= len(self.segments):
            self.report()
            self.finished = True
            return
        self.begin_segment(now)

    def fail(self, why):
        self.publish(0.0, 0.0)
        self.failure = why
        self.get_logger().error(why)
        self.finished = True

    def report(self):
        self.publish(0.0, 0.0)

        x0, y0, t0 = self.origin
        x1, y1, t1 = self.pose
        closure = math.hypot(x1 - x0, y1 - y0)
        heading = wrap(t1 - t0)

        sides = [s.measured for s in self.segments if s.kind == "drive"]
        turns = [s.measured for s in self.segments if s.kind == "turn"]
        perimeter = sum(sides)

        lines = [
            "",
            "=" * 64,
            f"  drive_square — {self.laps} lap(s), {self.side:.3f} m nominal side",
            "=" * 64,
            f"  start      x={x0:+.4f}  y={y0:+.4f}  yaw={math.degrees(t0):+8.3f} deg",
            f"  finish     x={x1:+.4f}  y={y1:+.4f}  yaw={math.degrees(t1):+8.3f} deg",
            "",
            f"  sides      {', '.join(f'{s:.4f}' for s in sides)}  m",
            f"  turns      {', '.join(f'{math.degrees(t):+.2f}' for t in turns)}  deg",
            f"  perimeter  {perimeter:.4f} m travelled",
            "",
            f"  CLOSURE    {closure * 1000:.1f} mm from the start point",
            f"             {closure / perimeter * 100:.3f}% of distance travelled"
            if perimeter > 0 else "",
            f"  HEADING    {math.degrees(heading):+.2f} deg from the start heading",
            "=" * 64,
            "",
            "  ⚠️ This is the robot's own estimate closing on itself. It says the",
            "     odometry is self-consistent. It does NOT say the robot is where",
            "     it claims — on hardware, measure the real gap with a tape and",
            "     compare the two numbers.",
            "",
        ]
        for line in lines:
            print(line, flush=True)


def main():
    rclpy.init()
    node = DriveSquare()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        # One last zero command, and time for it to leave the node, so the
        # robot is not left holding the final velocity if the stack outlives us.
        for _ in range(5):
            node.publish(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
    except KeyboardInterrupt:
        node.publish(0.0, 0.0)
        node.get_logger().warn("interrupted — commanding zero")
    finally:
        failed = node.failure is not None
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
