// ros2_control hardware interface for ORCP motor controllers.
//
// Exposes a two-wheel differential base to the standard control stack:
// velocity command interfaces on both wheel joints, velocity state from the
// controller's own measurement, and wheel position integrated from the
// cumulative encoder counts ORCP v1.2 standardised as `el`/`er`.
//
// ⚠️ This is an ALTERNATIVE to the rclpy node in src/orcp_ros2, never a
// companion. Both command the same device and both publish odometry and the
// odom->base_link transform. Run one.
//
// ⚠️ Built against the hardware_interface 4.x API, where the FRAMEWORK creates
// interface handles from the URDF and the component reaches them by name
// through set_state()/get_command(). The older API — overriding
// export_state_interfaces() to hand back a vector the component owns — is
// deprecated there and is not used here. See README for the version floor.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "orcp/client.hpp"
#include "orcp/models.hpp"

namespace orcp_ros2_control {

/// Turns a possibly-wrapping device counter into a wide monotonic total.
///
/// ⚠️ The two implementations this plugin is verified against disagree about
/// width, and the specification allows both. MC1 prints its `int64_t` totals
/// through a `(long)` cast, so the value on the wire wraps at 2^31; the
/// reference simulator sends unbounded Python integers that never wrap. ORCP
/// v1.2 §4 settles it by requiring a client to tolerate a wrap "at an
/// implementation-defined magnitude" and to use DIFFERENCES rather than the
/// absolute value — which is what this does, so one implementation serves both.
class CountUnwrapper {
public:
    /// Feed a raw count; returns the accumulated total.
    std::int64_t update(std::int64_t raw);

    /// Adopt `raw` as the new origin WITHOUT advancing the total.
    ///
    /// ⚠️ This is the discontinuity path, and discarding the delta is the whole
    /// point of it. After an `ENCODER_STALL` the counts may have advanced
    /// arbitrarily — a disconnected input counts electrical noise — and MC1's
    /// `ENABLE` calls `encoder_resync()`, which drops the pending delta on the
    /// device side. Feeding either step to a controller would teleport the
    /// estimated pose. The motion that actually happened across the gap is
    /// unknown, and reporting none of it is the honest answer.
    void rebase(std::int64_t raw);

    std::int64_t total() const { return total_; }
    bool primed() const { return primed_; }
    void reset();

private:
    std::int64_t last_raw_ = 0;
    std::int64_t total_ = 0;
    bool primed_ = false;
};

class OrcpSystem : public hardware_interface::SystemInterface {
public:
    // Belt and braces. On an ordinary SIGINT ros2_control_node DOES drive the
    // component through deactivate and then shutdown, so teardown() has
    // normally already run by the time this is reached and it returns
    // immediately. It exists for the paths the lifecycle does not reach — a
    // component destroyed from INACTIVE, or an exception unwinding out of
    // controller_manager before a transition completes — because the cost of a
    // redundant call is nothing and the cost of a missed one is a robot still
    // being driven.
    ~OrcpSystem() override;

    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareComponentInterfaceParams& params) override;

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_shutdown(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::return_type read(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

    hardware_interface::return_type write(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
    /// Latest telemetry, with the time WE received it.
    ///
    /// 📋 The arrival time is ours rather than the device's `t=` field on
    /// purpose: this exists to detect a dead link, and a dead link stops
    /// delivering the device's clock along with everything else.
    struct Frame {
        orcp::StreamData data;
        std::chrono::steady_clock::time_point arrived;
    };

    std::string param(const std::string& name, const std::string& fallback) const;
    double param_double(const std::string& name, double fallback) const;

    /// Close the link and release the client. Safe to call when not connected.
    void teardown();

    /// Arm a re-base: the count series is discontinuous as of now.
    void arm_resync();

    std::unique_ptr<orcp::Client> client_;

    // ── Configuration from the URDF ──────────────────────────────────
    std::string port_;
    std::string preset_ = "NORMAL";
    unsigned baudrate_ = 115200;
    double heartbeat_interval_ = 0.1;

    /// Whether the chosen preset needs a heartbeat, as the CONTROLLER declared
    /// it in the PRESET response — not as guessed from the preset's name.
    bool heartbeat_required_ = false;
    int stream_rate_ = 50;
    double stream_timeout_ = 0.5;
    double link_timeout_ = 2.0;
    double counts_per_rev_ = 0.0;
    bool counts_per_rev_overridden_ = false;

    /// Joint names, resolved in on_init. Interface handles are addressed as
    /// "<joint>/velocity" and "<joint>/position".
    std::string left_joint_;
    std::string right_joint_;

    /// True when the URDF asked for `position` state interfaces. The framework
    /// creates whatever the URDF declares, so this records the declaration in
    /// order to check it against the device at configure time.
    bool position_requested_ = false;

    CountUnwrapper unwrap_left_;
    CountUnwrapper unwrap_right_;

    /// When a discontinuity happened, if one is outstanding. Set by the fault
    /// callback and by every ENABLE we issue.
    ///
    /// ⚠️ A timestamp rather than a bare flag, because WHICH frame the re-base
    /// lands on matters. A frame that arrived BEFORE the discontinuity carries
    /// pre-resync counts, so re-basing onto it would adopt a stale origin and
    /// then integrate the real step on the following frame — the exact jump the
    /// re-base exists to suppress. read() therefore waits for a frame that
    /// arrived after this instant.
    mutable std::mutex resync_mutex_;
    std::optional<std::chrono::steady_clock::time_point> resync_after_;

    /// Latched fault, from the `! FAULT` push. §6.3 makes that push
    /// authoritative: the motors have already stopped when it arrives.
    mutable std::mutex fault_mutex_;
    std::optional<std::string> fault_;

    mutable std::mutex frame_mutex_;
    std::optional<Frame> frame_;

    /// When telemetry was asked to start, so read() can allow a grace period
    /// before calling a silent link dead.
    ///
    /// ⚠️ Streaming starts at CONFIGURE, not at activate. ros2_control states
    /// that in INACTIVE "states can be read", and the framework does call read()
    /// there — so a component that only streams while active reports its link
    /// dead for every inactive cycle.
    std::chrono::steady_clock::time_point stream_started_;
    bool streaming_ = false;

    bool warned_missing_counts_ = false;
};

}  // namespace orcp_ros2_control
