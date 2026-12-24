# Dev / runtime image for the ORCP ROS 2 driver.
#
# Base: official ROS 2 Jazzy (Ubuntu 24.04), which already includes rclpy,
# the standard message packages, colcon, and rosdep. We add the keyboard
# teleop app (used to prove the stack), pip, and the runtime dependencies of
# the ORCP Python library + simulator — so the editable installs done at
# container start need no network.
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joy \
        ros-jazzy-teleop-twist-joy \
        ros-jazzy-rmw-cyclonedds-cpp \
        python3-pip \
    && rm -rf /var/lib/apt/lists/*

# ros2_control, for the C++ hardware interface in src/orcp_ros2_control.
#
# ⚠️ This stack is an ALTERNATIVE to the Python node in src/orcp_ros2, not a
# companion to it. Both command the same controller and both publish /odom and
# the odom->base_link transform, so running the two at once gives the device two
# writers and the TF tree two sources for one edge. Bring up one or the other.
#
# ros2-controllers brings diff_drive_controller and joint_state_broadcaster;
# xacro is needed because the ros2_control URDF is a .xacro, unlike the plain
# .urdf the visualisation node uses.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros2-control \
        ros-jazzy-ros2-controllers \
        ros-jazzy-xacro \
        build-essential \
        cmake \
        git \
    && rm -rf /var/lib/apt/lists/*

# orcp-cpp, the C++ client the hardware interface links against.
#
# Public since 2026-12-18, so the image builds it itself and a user needs only
# this repo. Before that it had to be mounted from a sibling checkout, which is
# why scripts/install_orcp_cpp.sh still exists — it is the path for working on
# orcp-cpp itself, where you want your edits and not a tag.
#
# ⚠️ Pinned to a TAG, not a branch. The plugin's find_package(orcp 0.2) states a
# floor, not a pin, so an image tracking main would silently change what the
# plugin was compiled against with nothing in this file changing to say so.
# Override deliberately with --build-arg ORCP_CPP_REF=<ref>.
ARG ORCP_CPP_REF=v0.2.0
RUN git clone --depth 1 --branch "${ORCP_CPP_REF}" \
        https://github.com/orcp-protocol/orcp-cpp.git /tmp/orcp-cpp \
    && cmake -S /tmp/orcp-cpp -B /tmp/orcp-cpp-build \
        -DCMAKE_BUILD_TYPE=Release -DORCP_BUILD_TESTS=OFF \
    && cmake --build /tmp/orcp-cpp-build -j"$(nproc)" \
    && cmake --install /tmp/orcp-cpp-build \
    && rm -rf /tmp/orcp-cpp /tmp/orcp-cpp-build

# Cyclone DDS rather than Jazzy's default Fast DDS. The reason is memory: this
# image has to come up inside 512 MB on a Pi Zero 2 W, and Cyclone's resident
# set is the smaller of the two.
#
# ⚠️ Both ends of a DDS conversation must agree, so a machine running the
# default Fast DDS will not see this container's topics. That is survivable
# here ONLY because the dashboard reaches us through foxglove_bridge, which is
# plain TCP and not DDS at all. If you ever expect to see topics directly from
# another machine, set RMW_IMPLEMENTATION the same on both.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Ubuntu 24.04 marks its system Python as "externally managed" (PEP 668);
# inside a throwaway container it is safe to install into it directly.
RUN pip install --no-cache-dir --break-system-packages \
        "pyserial>=3.5" "websockets>=11"

# The ORCP client is pinned to a FLOOR, not merely "latest": 0.1.x returned
# partial lines from the serial layer, which corrupts command responses on a
# node that streams continuously. See src/orcp_ros2/setup.py.
RUN pip install --no-cache-dir --break-system-packages "orcp>=0.2.0"

# The reference simulator, so the whole stack can be proved with no hardware
# attached. 0.4.1 is a FLOOR for a reason: earlier versions emit el/er even when
# configured with kin.counts_per_rev=0, which ORCP v1.2 §4 forbids, and which
# would make the no-encoder degradation path untestable — the simulator would
# report wheel position for a platform that has none.
RUN pip install --no-cache-dir --break-system-packages "orcp-sim>=0.4.1"

# Source ROS 2 in every interactive shell.
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc

# orcp-cpp is installed above, so the workspace builds with this repo alone:
#
#   docker run --rm -it -v "$PWD":/work/orcp-ros2 orcp-ros2:jazzy \
#       bash -lc 'colcon build && source install/setup.bash && \
#                 ros2 launch orcp_ros2_control demo_sim.launch.py demo:=square'
#
# To work ON orcp-cpp rather than against a release, mount your checkout over
# the installed copy and rebuild it:
#
#   docker run --rm -it \
#       -v "$PWD":/work/orcp-ros2 \
#       -v "$PWD/../orcp-cpp":/work/orcp-cpp \
#       orcp-ros2:jazzy \
#       bash -lc '/work/orcp-ros2/scripts/install_orcp_cpp.sh && colcon build'
#
# The Python node in src/orcp_ros2 needs none of this — it uses the pip-installed
# client above. Only src/orcp_ros2_control does.

WORKDIR /work/orcp-ros2
