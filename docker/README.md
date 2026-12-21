# Headless simulation validation (Jazzy + Lyrical)

Self-contained container check that the K9 Gazebo simulation builds and runs on
**ROS 2 Jazzy** (Gazebo Harmonic) and **ROS 2 Lyrical Luth** (Gazebo Jetty)
without changing source code.

## What it validates

1. Static model/SDF contract tests (`tests/`), including the in-container
   `gz sdf` URDF→SDF conversion.
2. A headless `k9_robot_bringup k9_robot_gazebo.launch.py` startup with
   `gui:=false rviz:=false`.
3. All three controllers reach `active`
   (`joint_state_broadcaster`, `diff_drive_controller`,
   `ears_position_controller`).
4. Simulation clock, `/odom`, `/joint_states`, `/k9/imu`, `/scan`,
   `/l_ear/scan`, `/r_ear/scan` and `/oak/points` carry messages.
5. A bounded forward command on `/cmd_vel_nav` moves the robot and zero/no
   command stops it (domain 19, isolated from the robot's domain 9).

The image also installs `ros-${ROS_DISTRO}-twist-mux` and
`ros-${ROS_DISTRO}-nav2-collision-monitor` so the follow and doorway
evaluations can exercise the full simulated command path
(`twist_mux → Collision Monitor → drive_safety_gate → diff drive`).

The run is headless under `xvfb-run` with software OpenGL
(`LIBGL_ALWAYS_SOFTWARE=1`) so the `gpu_lidar` / `rgbd_camera` sensors work on
a CI runner with no GPU.

## Nav2 doorway tuning

The same image installs Nav2 and `spatio_temporal_voxel_layer` and builds
`k9_ros2_nav` and `k9_nav_tuning`. Override the entrypoint to run an automated
doorway parameter sweep (see `src/k9_nav_tuning/README.md` for the spec format
and metrics):

```bash
docker run --rm \
  --entrypoint /ws/src/k9_gazebo_pkg/docker/run_nav_tuning.sh \
  -v "$PWD/nav_out:/out" \
  k9-sim:lyrical
```

This writes per-run results, logs and `summary.{md,json,csv}` to `./nav_out`.
Pass `--max-runs 2` after the image name for a quick check, or mount a custom
spec and set `NAV_SPEC` to its in-container path. Each run uses
`ROS_DOMAIN_ID=19` and an isolated Gazebo partition, then shuts down both
launches. `.github/workflows/nav-tuning.yml` runs the sweep on demand
(`workflow_dispatch`) for Lyrical or Jazzy and uploads the results artifact.

The tuning sweep's `k9_ros2_nav` checkout must be a branch that includes the
optional `params_file` / `use_sim_time` overlay support in
`launch/navigation.launch.py`.

## Behaviour-tree runtime

The same image also installs `ros-${ROS_DISTRO}-py-trees`,
`ros-${ROS_DISTRO}-py-trees-ros` and
`ros-${ROS_DISTRO}-py-trees-ros-interfaces`, and builds `k9_interfaces_pkg`
and `k9_bt_pkg` alongside the simulator. This gives the executive tree the
same Python BT runtime on Jazzy and Lyrical without adding another host-side
environment.

Inside the built image:

```bash
docker run --rm --entrypoint bash k9-sim:lyrical -lc '\
  source /opt/ros/lyrical/setup.bash && source /ws/install/setup.bash && \
  python3 -c "import py_trees, py_trees_ros, k9_bt_pkg.follow_logic"'
```

The BT execution stack is a runtime/tooling dependency only; it does not alter
navigation defaults or publish motion commands by itself.

## Build context

The Dockerfile is built from a colcon workspace root (`.`) that contains:

```text
src/k9_gazebo_pkg/      # this repo: k9_description + k9_robot_bringup
src/k9_driver_pkg/      # urdf/k9_ros2_control.xacro included by k9.urdf.xacro
src/k9_ros2_nav/        # installed LD06 + OAK-D floor-filter launches
src/k9_interfaces_pkg/  # messages/actions for the executive BT
src/k9_bt_pkg/          # K9 executive behaviour tree
```

The full robot description lives in this repo under
`src/k9_robot/src/description/` and is installed by `k9_description`.

## Run locally

```bash
# from the workspace root, with the three repos under src/
docker build \
  --file src/k9_gazebo_pkg/docker/Dockerfile \
  --build-arg ROS_DISTRO=lyrical \
  --tag k9-sim:lyrical .

docker run --rm k9-sim:lyrical
```

Repeat with `ROS_DISTRO=jazzy` for Harmonic.

## Automated matrix

`.github/workflows/sim-distro-matrix.yml` checks out this repo, clones
`hopkira/k9_driver_pkg` and `hopkira/k9_ros2_nav`, and runs the image for both
`jazzy` and `lyrical`. `workflow_dispatch` accepts `k9_driver_ref` and
`k9_ros2_nav_ref` to test partner branches.

## Files

- `Dockerfile` – distro-parameterised build of the sim + Nav2 tuning closure.
- `run_sim_ci.sh` – entrypoint: static tests, headless launch, smoke test,
  process-group cleanup and launch-log dump on failure. If the workspace's
  `k9_bt_pkg` contains `test/test_follow_logic.py`, it also runs the offline
  executive follow-me unit tests.
- `run_nav_tuning.sh` – entrypoint: static tools tests and Nav2 doorway sweep.
- `sim_smoke.py` – live assertions over ROS topics and controllers.
