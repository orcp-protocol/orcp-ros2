#include "orcp_ros2_control/orcp_system.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

#include "orcp/exceptions.hpp"

namespace orcp_ros2_control {

namespace {

constexpr double kTwoPi = 6.283185307179586;

/// Half the span of a 32-bit counter. A single-sample jump larger than this is
/// read as a wrap rather than as motion.
///
/// 📋 The threshold is safe by a wide margin for a wheeled robot: at MC1's
/// default 1440 counts/rev a jump of 2^31 is about 1.5 million wheel turns,
/// which no real sample interval can contain. It is deliberately NOT derived
/// from counts_per_rev — the wrap is a property of the device's integer width,
/// not of its gearing.
constexpr std::int64_t kWrapHalf = 2147483648LL;   // 2^31
constexpr std::int64_t kWrapSpan = 4294967296LL;   // 2^32

std::string iface(const std::string& joint, const char* type) {
    return joint + "/" + type;
}

}  // namespace

// ── CountUnwrapper ───────────────────────────────────────────────────

std::int64_t CountUnwrapper::update(std::int64_t raw) {
    if (!primed_) {
        last_raw_ = raw;
        primed_ = true;
        return total_;
    }

    // ⚠️ Subtract through unsigned. Two int64 values far apart overflow signed
    // subtraction, which is undefined behaviour — and this code runs on counts
    // that a device is free to wrap, so "far apart" is the normal case rather
    // than the exotic one. Unsigned arithmetic is defined to wrap modulo 2^64,
    // and the cast back reproduces the two's-complement difference.
    std::int64_t delta = static_cast<std::int64_t>(
        static_cast<std::uint64_t>(raw) - static_cast<std::uint64_t>(last_raw_));

    // Fold a 32-bit wrap back into a small delta. An unbounded sender never
    // produces a jump this large, so this is inert for the simulator.
    if (delta > kWrapHalf) {
        delta -= kWrapSpan;
    } else if (delta < -kWrapHalf) {
        delta += kWrapSpan;
    }

    total_ += delta;
    last_raw_ = raw;
    return total_;
}

void CountUnwrapper::rebase(std::int64_t raw) {
    last_raw_ = raw;
    primed_ = true;
}

void CountUnwrapper::reset() {
    last_raw_ = 0;
    total_ = 0;
    primed_ = false;
}

// ── Parameter helpers ────────────────────────────────────────────────

std::string OrcpSystem::param(const std::string& name, const std::string& fallback) const {
    const auto it = info_.hardware_parameters.find(name);
    if (it == info_.hardware_parameters.end() || it->second.empty()) {
        return fallback;
    }
    return it->second;
}

double OrcpSystem::param_double(const std::string& name, double fallback) const {
    const auto it = info_.hardware_parameters.find(name);
    if (it == info_.hardware_parameters.end() || it->second.empty()) {
        return fallback;
    }
    try {
        return std::stod(it->second);
    } catch (const std::exception&) {
        RCLCPP_WARN(
            get_logger(), "Parameter '%s' is not a number ('%s'); using %g",
            name.c_str(), it->second.c_str(), fallback);
        return fallback;
    }
}

// ── Lifecycle ────────────────────────────────────────────────────────

hardware_interface::CallbackReturn OrcpSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // ── Joints ───────────────────────────────────────────────────────
    if (info_.joints.size() != 2) {
        RCLCPP_FATAL(
            get_logger(),
            "Expected exactly 2 wheel joints, got %zu. This interface drives a "
            "differential pair; a different geometry needs a different interface.",
            info_.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Naming the sides explicitly is optional, but getting them the wrong way
    // round is silent and nasty: the robot turns the wrong way and odometry
    // disagrees with reality in a way that looks like a calibration problem.
    // So either the URDF says which is which, or the log does.
    left_joint_ = param("left_wheel_joint", "");
    right_joint_ = param("right_wheel_joint", "");

    if (left_joint_.empty() != right_joint_.empty()) {
        RCLCPP_FATAL(
            get_logger(),
            "left_wheel_joint and right_wheel_joint must be given together or not at all.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (left_joint_.empty()) {
        left_joint_ = info_.joints[0].name;
        right_joint_ = info_.joints[1].name;
        RCLCPP_INFO(
            get_logger(),
            "Taking joint order from the URDF: left='%s', right='%s'. Set "
            "left_wheel_joint/right_wheel_joint to be explicit.",
            left_joint_.c_str(), right_joint_.c_str());
    }

    for (const auto& name : {left_joint_, right_joint_}) {
        const bool known = (name == info_.joints[0].name) || (name == info_.joints[1].name);
        if (!known) {
            RCLCPP_FATAL(
                get_logger(), "Joint '%s' is not one of this component's joints ('%s', '%s').",
                name.c_str(), info_.joints[0].name.c_str(), info_.joints[1].name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    if (left_joint_ == right_joint_) {
        RCLCPP_FATAL(get_logger(), "left_wheel_joint and right_wheel_joint name the same joint.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    // ── Declared interfaces ──────────────────────────────────────────
    // The framework builds handles from these; all this does is check the
    // declaration is one we can actually serve, and note whether position was
    // asked for so on_configure can confirm the device can supply it.
    for (const auto& joint : info_.joints) {
        if (joint.command_interfaces.size() != 1 ||
            joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY) {
            RCLCPP_FATAL(
                get_logger(),
                "Joint '%s' must declare exactly one command interface, '%s'. ORCP commands wheels "
                "by velocity; it has no position or effort command.",
                joint.name.c_str(), hardware_interface::HW_IF_VELOCITY);
            return hardware_interface::CallbackReturn::ERROR;
        }

        bool has_velocity = false;
        bool has_position = false;
        for (const auto& state : joint.state_interfaces) {
            if (state.name == hardware_interface::HW_IF_VELOCITY) {
                has_velocity = true;
            } else if (state.name == hardware_interface::HW_IF_POSITION) {
                has_position = true;
            } else {
                RCLCPP_FATAL(
                    get_logger(), "Joint '%s' declares unsupported state interface '%s'.",
                    joint.name.c_str(), state.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        if (!has_velocity) {
            RCLCPP_FATAL(
                get_logger(), "Joint '%s' must declare a '%s' state interface.",
                joint.name.c_str(), hardware_interface::HW_IF_VELOCITY);
            return hardware_interface::CallbackReturn::ERROR;
        }

        // ⚠️ Both wheels or neither. The device reports el and er together, and
        // read() writes both or neither, so a URDF that declares position on
        // one joint only would have read() write to a handle the framework
        // never created — which throws from inside the control loop.
        if (&joint == &info_.joints.front()) {
            position_requested_ = has_position;
        } else if (has_position != position_requested_) {
            RCLCPP_FATAL(
                get_logger(),
                "Only one of the two joints declares a 'position' state interface. ORCP reports "
                "el and er together, so declare position on both wheels or on neither.");
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    // ── Link parameters ──────────────────────────────────────────────
    port_ = param("port", "");
    if (port_.empty()) {
        RCLCPP_FATAL(
            get_logger(),
            "Parameter 'port' is required: a device path, or socket://host:port for a "
            "network bridge.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    preset_ = param("preset", "NORMAL");
    baudrate_ = static_cast<unsigned>(param_double("baudrate", 115200.0));
    heartbeat_interval_ = param_double("heartbeat_interval", 0.1);
    stream_rate_ = static_cast<int>(param_double("stream_rate", 50.0));
    stream_timeout_ = param_double("stream_timeout", 0.5);
    link_timeout_ = param_double("timeout", 2.0);

    const double cpr = param_double("counts_per_rev", 0.0);
    counts_per_rev_overridden_ = cpr > 0.0;
    counts_per_rev_ = cpr;

    if (stream_rate_ <= 0) {
        RCLCPP_FATAL(get_logger(), "stream_rate must be positive, got %d.", stream_rate_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(
        get_logger(), "Configured for %s at %u baud, preset %s, telemetry %d Hz%s",
        port_.c_str(), baudrate_, preset_.c_str(), stream_rate_,
        position_requested_ ? ", position from encoder counts" : ", velocity only");

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OrcpSystem::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    // ⚠️ configure -> cleanup -> configure is a legal transition, so this runs
    // more than once in a process. Release any previous link first.
    teardown();

    unwrap_left_.reset();
    unwrap_right_.reset();
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        frame_.reset();
    }
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_.reset();
    }
    warned_missing_counts_ = false;

    try {
        client_ = std::make_unique<orcp::Client>(port_, baudrate_, link_timeout_);
        client_->connect();

        const auto info = client_->info();
        RCLCPP_INFO(
            get_logger(), "Connected to %s: hw=%s fw=%s %s",
            port_.c_str(), info.hw.c_str(), info.fw.c_str(), info.proto.c_str());

        // ── Encoder capability ───────────────────────────────────────
        // ⚠️ The check has to happen HERE rather than at export time. In
        // hardware_interface 4.x the framework creates interface handles from
        // the URDF before any hardware is configured, so the component cannot
        // decide at export time whether the device has encoders — the link is
        // not open yet. Validating the declaration against the device at
        // configure is both what the framework allows and the louder failure:
        // a URDF asking for position on an encoderless controller fails here,
        // naming the cause, instead of leaving diff_drive_controller to report
        // an interface it cannot claim.
        if (!counts_per_rev_overridden_) {
            counts_per_rev_ = client_->get("kin.counts_per_rev");
        }

        if (position_requested_) {
            if (counts_per_rev_ <= 0.0) {
                RCLCPP_FATAL(
                    get_logger(),
                    "The URDF asks for position state interfaces, but this controller reports "
                    "kin.counts_per_rev=%g. ORCP v1.2 §4 requires a controller configured that way "
                    "to omit el/er entirely, so wheel position is not available. Either fit and "
                    "configure encoders, or remove the position state interfaces from the URDF and "
                    "use a velocity-only controller.",
                    counts_per_rev_);
                teardown();
                return hardware_interface::CallbackReturn::ERROR;
            }
            RCLCPP_INFO(
                get_logger(), "Wheel position from encoder counts at %g counts/rev%s",
                counts_per_rev_, counts_per_rev_overridden_ ? " (URDF override)" : "");
        } else if (counts_per_rev_ > 0.0) {
            RCLCPP_INFO(
                get_logger(),
                "Controller reports %g counts/rev, but the URDF declares no position state "
                "interface, so counts are not being used.",
                counts_per_rev_);
        }

        // ── Wheel geometry: check it, because nothing else can ───────
        //
        // ⚠️ This plugin does not USE wheel radius or separation — it converts
        // counts to radians and hands joint-space values up. diff_drive_controller
        // does the wheel→body conversion, and it takes those two numbers from
        // controllers.yaml. It has no connection to the device and therefore no
        // way to discover they disagree with the hardware.
        //
        // That makes a wrong radius the worst class of error available here: it
        // produces odometry that is plausible, self-consistent, and wrong by
        // exactly that ratio, with nothing in any log. It has already happened
        // once in this repo — the values shipped as 0.049/0.175, copied from the
        // reference simulator, against real firmware reporting 0.05/0.17655.
        //
        // 📋 The rclpy node in orcp_ros2 is immune: it reads these two keys off
        // the board at start-up and uses the live values. A ros2_control
        // component cannot do that, because the controller owns the conversion —
        // so the next best thing is to read them anyway and refuse to start when
        // they disagree with what the URDF declares.
        const double declared_radius = param_double("wheel_radius", 0.0);
        const double declared_sep = param_double("wheel_separation", 0.0);

        if (declared_radius > 0.0 || declared_sep > 0.0) {
            // Tolerance, not equality: these travel through a URDF as decimal
            // text and come back from the device through ORCP's %d.%06d
            // formatting, so exact comparison would fail on representation
            // alone. 0.1% is far tighter than any error that matters and far
            // looser than any rounding that does not.
            constexpr double kTol = 0.001;
            struct Check {
                const char* label;
                const char* key;
                double declared;
            };
            const Check checks[] = {
                {"wheel_radius", "kin.wheel_radius", declared_radius},
                {"wheel_separation", "kin.track_width", declared_sep},
            };

            bool mismatch = false;
            for (const Check& c : checks) {
                if (c.declared <= 0.0) {
                    continue;   // not declared; nothing to check against
                }
                double actual = 0.0;
                try {
                    actual = client_->get(c.key);
                } catch (const std::exception& exc) {
                    RCLCPP_WARN(
                        get_logger(),
                        "Could not read %s to check %s against the device: %s. Odometry scaling "
                        "is therefore UNVERIFIED.",
                        c.key, c.label, exc.what());
                    continue;
                }
                const double err = std::abs(c.declared - actual) / actual;
                if (actual > 0.0 && err > kTol) {
                    RCLCPP_FATAL(
                        get_logger(),
                        "GEOMETRY MISMATCH: the URDF declares %s=%g but the controller reports "
                        "%s=%g — %.2f%% out. diff_drive_controller would use the URDF value and "
                        "produce odometry wrong by that ratio, with nothing to indicate it. "
                        "Measure the robot, then set BOTH the xacro property and controllers.yaml "
                        "to the true value; do not assume the device is right either.",
                        c.label, c.declared, c.key, actual, err * 100.0);
                    mismatch = true;
                } else {
                    RCLCPP_INFO(
                        get_logger(), "Geometry check: %s=%g matches %s on the device.",
                        c.label, c.declared, c.key);
                }
            }

            if (mismatch) {
                teardown();
                return hardware_interface::CallbackReturn::ERROR;
            }
        } else {
            RCLCPP_WARN(
                get_logger(),
                "The URDF declares neither wheel_radius nor wheel_separation, so the geometry "
                "diff_drive_controller uses CANNOT be checked against the device. Odometry "
                "scaling is unverified; add both parameters to the <ros2_control> block.");
        }

        // ── Push handlers ────────────────────────────────────────────
        client_->on_stream([this](const orcp::StreamData& d) {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            frame_ = Frame{d, std::chrono::steady_clock::now()};
        });

        client_->on_fault([this](const orcp::FaultEvent& ev) {
            {
                std::lock_guard<std::mutex> lock(fault_mutex_);
                fault_ = ev.code;
            }
            // ⚠️ ENCODER_STALL breaks the count series: a disconnected input
            // counts electrical noise, so the totals either side of the fault
            // are not comparable. Re-base rather than integrate across it.
            if (ev.code == "ENCODER_STALL") {
                arm_resync();
            }
            RCLCPP_ERROR(
                get_logger(), "Controller FAULT: %s — motors have already stopped (ORCP §6.3)",
                ev.code.c_str());
        });

        client_->on_warn([this](const orcp::WarnEvent& ev) {
            RCLCPP_WARN(get_logger(), "Controller WARN: %s", ev.type.c_str());
        });

        // ⚠️ Ask the controller whether this preset needs a heartbeat rather
        // than inferring it from the name. §9 makes heartbeat monitoring an
        // independent safety feature that a preset MAY require, declared per
        // preset in the PRESET response. Guessing "NORMAL means heartbeat"
        // sends traffic a Level 1 controller ignores, and — the case that
        // actually hurts — sends NO heartbeat to a vendor preset that requires
        // one, which cuts the motors part way through a drive.
        const orcp::PresetResponse pr = client_->preset(preset_);
        heartbeat_required_ = pr.needs_heartbeat_or_unknown();
        // ⚠️ Materialise the string before taking c_str(): std::to_string
        // returns a temporary, and a temporary's c_str() inside the argument
        // list dangles by the time the logger formats it.
        const std::string limit =
            pr.duty_limit.has_value() ? std::to_string(*pr.duty_limit) : "undeclared";
        RCLCPP_INFO(
            get_logger(), "Preset %s: heartbeat %s%s, duty limit %s",
            preset_.c_str(),
            heartbeat_required_ ? "required" : "not required",
            pr.hb_required.has_value() ? "" : " (not declared — sending one anyway)",
            limit.c_str());

        // ⚠️ Telemetry starts HERE, not in on_activate. ros2_control defines
        // INACTIVE as "states can be read", and the framework does call read()
        // in that state — so a component that streams only while active reports
        // its link dead on every inactive cycle and is driven straight into
        // on_error by its own staleness check.
        stream_started_ = std::chrono::steady_clock::now();
        client_->stream_on(stream_rate_);
        streaming_ = true;

        // ⚠️ PRESET CAN ARM THE DRIVERS BY ITSELF, so configure must put
        // them back down. MC1's SLOW branch sets state.enabled = true and calls
        // motor_enable_drivers(true) (App/Src/safety.c), which means
        // `--preset SLOW` left the board actuating from the moment it was
        // CONFIGURED -- before any controller was active, before write() had
        // ever run, and while ros2_control itself considered the component
        // INACTIVE. Nothing moved, because an untouched board holds a zero
        // target, but "nothing moved" is not the same as "nothing could".
        // INACTIVE is supposed to mean configured and not actuating, and
        // on_activate enables deliberately a moment later, so the disable costs
        // one command and makes the lifecycle state mean what it says.
        client_->disable();
    } catch (const std::exception& exc) {
        RCLCPP_FATAL(get_logger(), "Failed to configure %s: %s", port_.c_str(), exc.what());
        teardown();
        return hardware_interface::CallbackReturn::ERROR;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OrcpSystem::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    teardown();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OrcpSystem::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!client_ || !client_->is_connected()) {
        RCLCPP_ERROR(get_logger(), "Cannot activate: not connected to %s", port_.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }

    try {
        // Zero the commands before enabling, so an activation cannot inherit a
        // stale velocity from a previous active period.
        set_command(iface(left_joint_, hardware_interface::HW_IF_VELOCITY), 0.0);
        set_command(iface(right_joint_, hardware_interface::HW_IF_VELOCITY), 0.0);

        {
            std::lock_guard<std::mutex> lock(fault_mutex_);
            fault_.reset();
        }

        // ⚠️ ENABLE calls encoder_resync() on MC1, which discards whatever
        // delta was pending on the device. The count series therefore has a
        // step at every ENABLE we issue, not only at a fault, so arm the
        // re-base here too. Armed AFTER the call returns, so the timestamp
        // cannot predate the resync it is marking.
        client_->enable();
        arm_resync();

        if (heartbeat_required_) {
            client_->start_heartbeat(heartbeat_interval_);
        }
    } catch (const std::exception& exc) {
        RCLCPP_ERROR(get_logger(), "Failed to activate: %s", exc.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_logger(), "Active: wheels commanded by velocity.");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OrcpSystem::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!client_) {
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    // Deactivation must leave the robot stopped even if part of this fails, so
    // each step is attempted independently rather than in one try block that a
    // single throw could abandon half way.
    try {
        client_->stop();
    } catch (const std::exception& exc) {
        RCLCPP_WARN(get_logger(), "STOP on deactivate failed: %s", exc.what());
    }
    // ⚠️ The stream deliberately stays ON. INACTIVE is a state in which
    // ros2_control expects states to remain readable, so telemetry has to keep
    // arriving; it is stopped at cleanup instead.
    try {
        client_->stop_heartbeat();
    } catch (const std::exception& exc) {
        RCLCPP_WARN(get_logger(), "stopping the heartbeat failed: %s", exc.what());
    }
    try {
        client_->disable();
    } catch (const std::exception& exc) {
        RCLCPP_WARN(get_logger(), "DISABLE on deactivate failed: %s", exc.what());
    }

    RCLCPP_INFO(get_logger(), "Inactive: motors disabled.");
    return hardware_interface::CallbackReturn::SUCCESS;
}

OrcpSystem::~OrcpSystem() {
    // Idempotent: teardown() returns immediately once client_ has been reset,
    // so this costs nothing on the paths that did shut down cleanly.
    teardown();
}

hardware_interface::CallbackReturn OrcpSystem::on_shutdown(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    teardown();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OrcpSystem::on_error(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    // Whatever went wrong, the one thing that matters is that the wheels are
    // not still being driven — which teardown() now guarantees on every path,
    // stopping and disabling before it closes the link.
    teardown();
    return hardware_interface::CallbackReturn::SUCCESS;
}

void OrcpSystem::arm_resync() {
    std::lock_guard<std::mutex> lock(resync_mutex_);
    resync_after_ = std::chrono::steady_clock::now();
}

void OrcpSystem::teardown() {
    streaming_ = false;
    if (!client_) {
        return;
    }

    // ⚠️ PARK THE ROBOT BEFORE CLOSING THE LINK, on every teardown path.
    //
    // This used to go straight to stream_off() and close(), which left the
    // controller ENABLED and holding the last commanded velocity. The board's
    // own heartbeat watchdog then stopped it — correctly, that is what
    // hb_required is for — but only after a watchdog interval, and only
    // because this platform happens to require a heartbeat at all. ORCP makes
    // the heartbeat a Level 2 feature a controller MAY be configured without,
    // so a plugin that relies on it to stop the robot is relying on something
    // the protocol does not promise.
    //
    // ⚠️ This covers the paths on_deactivate does not. A component can be shut
    // down from INACTIVE, torn down after a failed on_configure, or unwound
    // through on_error, and in none of those has on_deactivate run. On an
    // ordinary SIGINT the lifecycle does reach deactivate first (verified on
    // hardware 2026-12-16, which logged "Inactive: motors disabled." and then
    // this park), so the usual case is simply belt and braces.
    //
    // ⚠️ Order matters. The heartbeat is kept alive until AFTER the disable, so
    // the controller is never sitting enabled with nothing feeding its
    // watchdog; stopping it first would provoke exactly the fault this is
    // avoiding. It is stopped before close() because the heartbeat runs on its
    // own thread and would otherwise be writing to a descriptor we have shut.
    if (client_->is_connected()) {
        RCLCPP_INFO(get_logger(), "Parking: STOP then DISABLE before closing the link.");
        try {
            client_->stop();
        } catch (const std::exception& exc) {
            RCLCPP_WARN(get_logger(), "STOP on teardown failed: %s", exc.what());
        }
        try {
            client_->disable();
        } catch (const std::exception& exc) {
            RCLCPP_WARN(get_logger(), "DISABLE on teardown failed: %s", exc.what());
        }
        try {
            client_->stop_heartbeat();
        } catch (const std::exception&) {
            // Closing next; a heartbeat that will not stop cleanly changes nothing.
        }
        RCLCPP_INFO(get_logger(), "Parked: motors disabled, heartbeat stopped.");
    } else {
        RCLCPP_WARN(get_logger(),
                    "Tearing down with the link already down — the controller was "
                    "NOT parked from here; its own watchdog is what stops it.");
    }

    try {
        client_->stream_off();
    } catch (const std::exception&) {
        // Closing next anyway; a failure to stop the stream changes nothing.
    }
    try {
        client_->close();
    } catch (const std::exception& exc) {
        RCLCPP_WARN(get_logger(), "Error closing the link: %s", exc.what());
    }
    client_.reset();
}

// ── read / write ─────────────────────────────────────────────────────

hardware_interface::return_type OrcpSystem::read(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    if (!client_ || !client_->is_connected()) {
        RCLCPP_ERROR(get_logger(), "Link to %s is down.", port_.c_str());
        return hardware_interface::return_type::ERROR;
    }

    std::optional<Frame> frame;
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        frame = frame_;
    }

    const auto now = std::chrono::steady_clock::now();
    const auto age = [&now](std::chrono::steady_clock::time_point t) {
        return std::chrono::duration<double>(now - t).count();
    };

    if (!frame.has_value()) {
        // Nothing yet. Allow one timeout's worth of grace after STREAM ON, then
        // treat silence as a dead link rather than waiting forever.
        if (streaming_ && age(stream_started_) > stream_timeout_) {
            RCLCPP_ERROR(
                get_logger(), "No telemetry from %s within %.2gs of STREAM ON.",
                port_.c_str(), stream_timeout_);
            return hardware_interface::return_type::ERROR;
        }
        return hardware_interface::return_type::OK;
    }

    if (streaming_ && age(frame->arrived) > stream_timeout_) {
        RCLCPP_ERROR(
            get_logger(), "Telemetry from %s is %.2gs stale (limit %.2gs).",
            port_.c_str(), age(frame->arrived), stream_timeout_);
        return hardware_interface::return_type::ERROR;
    }

    const orcp::StreamData& d = frame->data;

    // ⚠️ Nothing may throw out of read(): it runs inside the control loop, and
    // set_state() throws if a handle is missing. A bad interface name is a bug
    // in this component, but one that should surface as a failed cycle rather
    // than as an exception crossing the controller_manager.
    try {
        set_state(iface(left_joint_, hardware_interface::HW_IF_VELOCITY), d.vl);
        set_state(iface(right_joint_, hardware_interface::HW_IF_VELOCITY), d.vr);

        if (!position_requested_) {
            return hardware_interface::return_type::OK;
        }

        // ⚠️ has_value(), not truthiness: a count of 0 is a real reading, and
        // absence means the controller reports no counts at all.
        if (!d.el.has_value() || !d.er.has_value()) {
            if (!warned_missing_counts_) {
                warned_missing_counts_ = true;
                RCLCPP_ERROR(
                    get_logger(),
                    "Telemetry carries no el/er although %g counts/rev was reported at configure "
                    "time. Wheel position cannot be updated.",
                    counts_per_rev_);
            }
            return hardware_interface::return_type::OK;
        }

        bool rebased = false;
        {
            std::lock_guard<std::mutex> lock(resync_mutex_);
            if (resync_after_.has_value()) {
                // 📋 Residual race, bounded and deliberately not engineered
                // away: a frame generated just before the resync but delivered
                // just after the timestamp would be treated as post-resync. The
                // window is one stream period plus transit, and MC1's
                // encoder_resync() discards only the PENDING DELTA rather than
                // zeroing the totals, so the worst case is one sample period of
                // travel — far smaller than the machinery needed to close it.
                if (frame->arrived < *resync_after_) {
                    // ⚠️ This frame predates the discontinuity, so its counts
                    // are from the old series. Re-basing onto it would adopt a
                    // stale origin and then integrate the real step on the next
                    // frame — exactly the jump being suppressed. Hold position
                    // until a frame from the new series arrives.
                    return hardware_interface::return_type::OK;
                }
                resync_after_.reset();
                rebased = true;
            }
        }

        if (rebased) {
            unwrap_left_.rebase(*d.el);
            unwrap_right_.rebase(*d.er);
            RCLCPP_INFO(
                get_logger(),
                "Encoder origin re-based; the motion across the discontinuity is not reported.");
        } else {
            unwrap_left_.update(*d.el);
            unwrap_right_.update(*d.er);
        }

        const double rad_per_count = kTwoPi / counts_per_rev_;
        set_state(
            iface(left_joint_, hardware_interface::HW_IF_POSITION),
            static_cast<double>(unwrap_left_.total()) * rad_per_count);
        set_state(
            iface(right_joint_, hardware_interface::HW_IF_POSITION),
            static_cast<double>(unwrap_right_.total()) * rad_per_count);
    } catch (const std::exception& exc) {
        RCLCPP_ERROR(get_logger(), "read() failed: %s", exc.what());
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type OrcpSystem::write(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    if (!client_ || !client_->is_connected()) {
        return hardware_interface::return_type::ERROR;
    }

    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (fault_.has_value()) {
            // The controller has latched a fault and will reject motion until
            // it is re-enabled, so sending WHEEL would only produce an ERR per
            // cycle. Report OK so state keeps flowing and the stack stays up;
            // recovery is a deactivate/activate cycle, which re-issues ENABLE.
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "Not commanding: controller is in fault '%s'. Deactivate and activate the "
                "hardware component to clear it.",
                fault_->c_str());
            return hardware_interface::return_type::OK;
        }
    }

    double left = 0.0;
    double right = 0.0;
    try {
        left = get_command(iface(left_joint_, hardware_interface::HW_IF_VELOCITY));
        right = get_command(iface(right_joint_, hardware_interface::HW_IF_VELOCITY));
    } catch (const std::exception& exc) {
        RCLCPP_ERROR(get_logger(), "Could not read the commanded velocities: %s", exc.what());
        return hardware_interface::return_type::ERROR;
    }

    // ros2_control starts command interfaces at NaN and a controller may not
    // have written yet. Sending NaN would put "nan" on the wire.
    if (!std::isfinite(left) || !std::isfinite(right)) {
        return hardware_interface::return_type::OK;
    }

    // What actually goes on the wire, once a second while something is being
    // commanded. Diagnosing the turn-in-place failure of 2026-12-16 was slow
    // precisely because the commanded values were never recorded anywhere: the
    // board was cleared by driving each wheel each way directly, and write()
    // was cleared by reading it, which left the commanded numbers as the only
    // unobserved link in the chain. One line per second while moving is a small
    // price for never being in that position again.
    if (left != 0.0 || right != 0.0) {
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "WHEEL commanded: left=%.4f right=%.4f rad/s", left, right);
    }

    // ⚠️ Collect the PREVIOUS cycle's acknowledgement before sending this one.
    // wheel_async() does not wait for a reply, so a rejection surfaces here one
    // cycle (20 ms) later instead of as a throw. The alternative was not
    // "rejections reported immediately" but "deadlines missed every cycle".
    {
        std::string err;
        if (client_->drain_async_replies(&err) > 0) {
            // The controller rejected the command but the link is intact — most
            // likely a limit or a state the command is not valid in. Worth
            // saying loudly, not worth tearing the stack down for.
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000, "WHEEL rejected: %s", err.c_str());
        }
    }

    // ⚠️ ASYNC, deliberately. The blocking form waits for the acknowledgement,
    // and that wait cannot fit a control period: at 115200 baud a ~120-character
    // `! STREAM` frame holds the link for 10.4 ms, so a command issued mid-frame
    // waits out the remainder before its reply can begin. Measured on hardware
    // at 50 Hz, write() took 21-23 ms against a 20 ms budget while read was
    // 40-52 us and update 77-907 us — the entire cost was this one wait. Under a
    // preset that requires a heartbeat it was worse still, because the heartbeat
    // blocks for a full round trip every beat while holding the command lock.
    //
    // A velocity command is a level, not a delta, so the cost of this trade is
    // small: a dropped or late reply loses nothing, because the next cycle sends
    // the current setpoint 20 ms later.
    try {
        client_->wheel_async(left, right);
    } catch (const std::exception& exc) {
        RCLCPP_ERROR(get_logger(), "WHEEL failed: %s", exc.what());
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

}  // namespace orcp_ros2_control

PLUGINLIB_EXPORT_CLASS(orcp_ros2_control::OrcpSystem, hardware_interface::SystemInterface)
