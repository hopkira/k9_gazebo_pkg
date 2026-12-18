# K9 doorway navigation tuning

Generated doorway scenarios and automated Nav2 parameter sweeps for K9.

The package runs **unchanged** K9 simulation and navigation launch files with
temporary parameter overlays, so committed robot defaults are not edited by an
experiment. Target distro is ROS 2 Lyrical Luth (Gazebo Jetty); the same flow
also works on ROS 2 Jazzy (Gazebo Harmonic).

## Components

| Path | Purpose |
| --- | --- |
| `tools/doorway_world.py` | Generates a self-contained SDF world with a corridor, a doorway wall (width, lateral offset, approach angle, door distance) and a goal marker. |
| `tools/nav_geometry.py` | Oriented-box footprint / wall clearance geometry used for collision and clearance metrics. |
| `tools/nav_overlay.py` | Dotted-key YAML overlay merging helpers. |
| `tools/nav_eval.py` | Starts the headless simulation, waits for clock/odom, starts `k9_ros2_nav` with the overlay, sends one `NavigateToPose` goal, records metrics to `result.json`, and shuts both launches down. |
| `tools/nav_sweep.py` | Runs a grid of scenario axes × parameter tunings, one isolated process per run, and writes `summary.md`, `summary.json` and `summary.csv`. |
| `config/sweep_doorway.yaml` | Default sweep: door widths `0.70/0.80/0.90 m` × four tunings (baseline, tighter costmap, slower/short lookahead, combined). |
| `launch/sim_nav.launch.py` | Manual/interactive bring-up of the simulation plus Nav2 with an optional overlay. |

## Metrics (per run, `result.json` / `summary.csv`)

- `success`: goal status `SUCCEEDED`, no footprint/wall overlap, final XY error
  within `--success-tolerance` (default 0.35 m).
- `outcome`: `success`, `collision`, `goal_error`, `timeout`, `wall_timeout`,
  `aborted`, `canceled`, `rejected`, `sim_failed`, `nav_failed`, etc.
- `elapsed_sim_s`, `goal_error_m`, `goal_yaw_error_rad`.
- `min_clearance_m` and `min_clearance_box`: minimum signed clearance between
  the configured K9 footprint (`0.525 × 0.245` half-extents) and any wall box;
  negative means overlap. `collision` is set below `-0.01 m`.
- `plan_min_clearance_m`: minimum clearance of the planned `/plan` points.
- `trajectory`: sampled `[sim_t, x, y, yaw, clearance]`.

## Scenario geometry

The robot always starts at the origin facing +X. The goal is beyond the doorway
along the doorway normal. Sweep axes in the `scenario` block of a spec are
expanded as a grid; scalar entries stay fixed.

```bash
# Pure generation, no ROS required
python3 tools/doorway_world.py \
  --out /tmp/doorway.sdf --metadata-out /tmp/doorway.json \
  --door-width 0.75 --door-offset 0.15 --approach-angle-deg 10
```

## Running

### Inside the Docker image (recommended, matches CI)

Build from the workspace root with the sibling repos present (see
`docker/README.md`):

```bash
docker build --file src/k9_gazebo_pkg/docker/Dockerfile \
  --build-arg ROS_DISTRO=lyrical --tag k9-sim:lyrical .

docker run --rm \
  --entrypoint /ws/src/k9_gazebo_pkg/docker/run_nav_tuning.sh \
  -v "$PWD/nav_out:/out" \
  -e NAV_SPEC=/ws/src/k9_gazebo_pkg/src/k9_nav_tuning/config/sweep_doorway.yaml \
  k9-sim:lyrical --max-runs 2
```

Results land in `./nav_out`. Run the full sweep (12 runs) by dropping
`--max-runs 2`. Use `ROS_DISTRO=jazzy` / `k9-sim:jazzy` for Jazzy.

### On a sourced host workspace

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=19 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI
ros2 run k9_nav_tuning nav_sweep.py --spec \
  install/k9_nav_tuning/share/k9_nav_tuning/config/sweep_doorway.yaml \
  --out runs/doorway --max-runs 1
```

`nav_sweep.py --dry-run` prints the `nav_eval.py` commands without running
Gazebo.

### Manual interactive run

```bash
ros2 launch k9_nav_tuning sim_nav.launch.py \
  world:=/tmp/doorway.sdf overlay:=/tmp/overlay.yaml gui:=true
```

`gui` defaults to `false` so it also works headless under `xvfb-run`.

## Writing a sweep spec

```yaml
scenario:
  door_width: [0.70, 0.80, 0.90]   # lists are swept
  door_offset: 0.0                 # scalars are fixed
  approach_angle_deg: [0, 10]
  door_x: 2.0
  corridor_width: 1.8
  goal_depth: 1.4
tuning:
  - name: baseline
    overrides: {}
  - name: slow
    overrides:
      controller_server.ros__parameters.FollowPath.desired_linear_vel: 0.07
      velocity_smoother.ros__parameters.max_velocity: [0.08, 0.0, 0.20]
options:
  sim_timeout: 120
  wall_timeout: 600
```

`overrides` keys are dotted parameter paths deep-merged over the combined
configuration built by `k9_ros2_nav/launch/navigation.launch.py`. Top-level
`base_overlay` can point at a YAML file (relative to the spec) used as a base
for every tuning. Existing run folders are reused unless `--force` is given,
so interrupted sweeps resume cheaply.

## Safety and isolation

- All runs force `ROS_DOMAIN_ID=19`, never the real robot's domain 9.
- Each run receives a unique `GZ_PARTITION` and shuts down both launch process
  groups on exit, cancel, timeout or error.
- No committed navigation defaults are modified; overlays exist only in the
  run directory.
- Navigation changes remain validated in simulation before real-robot use.
