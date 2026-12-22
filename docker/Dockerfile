# syntax=docker/dockerfile:1
#
# K9 simulation CI image. The same Dockerfile builds the simulator on either
# ROS 2 Jazzy (Gazebo Harmonic) or Lyrical Luth (Gazebo Jetty):
#
#   docker build -f src/k9_gazebo_pkg/docker/Dockerfile \
#     --build-arg ROS_DISTRO=lyrical -t k9-sim:lyrical .
#
# The build context is a colcon workspace root containing:
#   src/k9_gazebo_pkg  - this repository (k9_description + k9_robot_bringup);
#                        the full robot description is under src/k9_robot
#   src/k9_driver_pkg  - provides urdf/k9_ros2_control.xacro, which the
#                        authoritative k9.urdf.xacro includes via
#                        $(find k9_drive_pkg) (not a package.xml dependency)
#   src/k9_ros2_nav    - installs the LD06 and OAK-D floor-filter launches
#                        included by k9_robot_gazebo.launch.py, plus the Nav2
#                        navigation launch and tuning configs. It must include
#                        the optional params_file/use_sim_time launch support
#                        for the tuning sweep.
#   src/k9_interfaces_pkg - ROS messages/actions used by the executive BT.
#   src/k9_bt_pkg      - K9 executive behaviour tree (py_trees_ros), built to
#                        check the same runtime used by the robot.
#
# See docker/README.md for local usage, the simulation matrix workflow in
# .github/workflows/sim-distro-matrix.yml and the Nav2 doorway sweep workflow
# in .github/workflows/nav-tuning.yml.

ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base

ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO}
ARG DEBIAN_FRONTEND=noninteractive

# Simulation stack + the exact runtime/build closure needed by the sim launch.
# Package names are identical across Jazzy and Lyrical; the Gazebo packages
# resolve to Harmonic on Jazzy and to the Jetty vendor packages on Lyrical.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-gz \
      ros-${ROS_DISTRO}-gz-ros2-control \
      ros-${ROS_DISTRO}-ros2-control \
      ros-${ROS_DISTRO}-ros2-controllers \
      ros-${ROS_DISTRO}-hardware-interface \
      ros-${ROS_DISTRO}-controller-manager \
      ros-${ROS_DISTRO}-ros2controlcli \
      ros-${ROS_DISTRO}-robot-state-publisher \
      ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-ament-cmake-python \
      ros-${ROS_DISTRO}-ament-cmake-gtest \
      ros-${ROS_DISTRO}-sensor-msgs \
      ros-${ROS_DISTRO}-sensor-msgs-py \
      ros-${ROS_DISTRO}-nav-msgs \
      ros-${ROS_DISTRO}-geometry-msgs \
      ros-${ROS_DISTRO}-diagnostic-msgs \
      ros-${ROS_DISTRO}-std-msgs \
      ros-${ROS_DISTRO}-std-srvs \
      ros-${ROS_DISTRO}-rclcpp-lifecycle \
      ros-${ROS_DISTRO}-pluginlib \
      ros-${ROS_DISTRO}-rclcpp \
      ros-${ROS_DISTRO}-navigation2 \
      ros-${ROS_DISTRO}-nav2-bringup \
      ros-${ROS_DISTRO}-nav2-msgs \
      ros-${ROS_DISTRO}-nav2-collision-monitor \
      ros-${ROS_DISTRO}-twist-mux \
      ros-${ROS_DISTRO}-lifecycle-msgs \
      ros-${ROS_DISTRO}-spatio-temporal-voxel-layer \
      ros-${ROS_DISTRO}-py-trees \
      ros-${ROS_DISTRO}-py-trees-ros \
      ros-${ROS_DISTRO}-py-trees-ros-interfaces \
      ros-${ROS_DISTRO}-ament-cmake-pytest \
      python3-colcon-common-extensions \
      python3-numpy \
      python3-scipy \
      python3-serial \
      python3-yaml \
      python3-pytest \
      xvfb \
      xauth \
      libgl1-mesa-dri \
      libegl1 \
      libgles2 \
      libglu1-mesa \
      mesa-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src /ws/src

# Build the simulation closure, nav-tuning tools and the executive BT.
# k9_robot_bringup's exec_depends pull in k9_ros2_nav and k9_description;
# k9_drive_pkg is named explicitly for its URDF macro. k9_bt_pkg pulls in
# k9_interfaces_pkg and the py_trees_ros runtime. Building the driver also
# verifies its C++ ros2_control plugin compiles against the target distro's
# hardware_interface. The same image serves both the simulation smoke test
# (default entrypoint) and the Nav2 doorway tuning sweep (override entrypoint
# to run_nav_tuning.sh).
RUN bash -c "source /opt/ros/${ROS_DISTRO}/setup.sh \
    && command -v gz \
    && colcon build --symlink-install \
         --packages-up-to k9_robot_bringup k9_drive_pkg k9_nav_tuning k9_bt_pkg k9_tracker_pkg" \
    && rm -rf /ws/log

ENTRYPOINT ["/ws/src/k9_gazebo_pkg/docker/run_sim_ci.sh"]
