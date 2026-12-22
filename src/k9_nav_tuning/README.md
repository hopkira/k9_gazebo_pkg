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
| `tools/follow_scenario.py` | Pure open-room follow-me route, right-hand heel geometry, world-to-base transform and synthetic five-anchor UWB range maths. |
| `tools/follow_target_sim.py` | ROS 2 simulated moving target: publishes `/k9/follow/target_pose` in `odom` (50 Hz) and survey-calibrated `/k9/uwb/ranges` at 5 Hz using the real `uwb_*_link` TF positions. |
| `tools/uwb_sim_model.py` | `survey_006`-calibrated UWB model: right-pocket tag offset, per-responder bearing/radius bias field, correlated + white noise, 1 cm quantization, positive NLOS outliers and `NaN` dropouts. |
| `tools/follow_gt_eval.py` | End-to-end open-room follow evaluator; starts Gazebo plus the follow runtime, triggers the route and records final heel/yaw error, speed envelope and command-chain usage. Also runs `--turn-case stationary_left|stationary_right|follow_left|follow_right` checks. |
| `tools/follow_safety_eval.py` | Live safety-path checks for a cliff override trip/latch and a Collision Monitor wall stop. |
| `tools/sim_safety_inputs.py` | Publishes fresh CLEAR cliff states, accepts `/k9/sim_safety/cliff_override`, and republishes `/scan` as near-field-filtered `/k9/sim/safety_scan` for the simulator Collision Monitor config. |
| `tools/sim_spin_server.py` | Minimal Nav2-compatible `/spin` action server for the headless follow runtime (`/cmd_vel_nav` through twist_mux, Collision Monitor and drive_safety_gate); production uses Nav2 `behavior_server`. |
| `config/sweep_doorway.yaml` | Default sweep: door widths `0.70/0.80/0.90 m` × four tunings (recommended, compact costmap, slower/shorter lookahead, compact+slow). |
| `config/sim_scan_overlay.yaml` | Base overlay applied to every tuning: ignores LD06 returns below `0.35 m` so simulated/real head and control-panel self-returns do not poison the costmaps. |
| `launch/follow_ground_truth.launch.py` | Open-room follow runtime: `follow_controller → twist_mux → Collision Monitor → drive_safety_gate` plus simulated target, UWB and cliff inputs. |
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
- `plan_footprint_min_clearance_m`: clearance using the oriented footprint
  along every plan pose. `plans` stores a per-plan summary (start/end, length,
  extent and footprint clearance).
- `trajectory`: sampled `[sim_t, x, y, yaw, clearance]`.
- `pre_spin`: optional `--pre-spin-deg` rotation uses the Logo `profile_speed` acceleration/braking profile and fresh wheel odometry, then verifies the measured stop before navigation starts.
- `scan_forward_min_range_m` / `scan_forward_close_max`: diagnostics for
  near-field LD06 self-returns in the forward sector. The default sweep's
  `sim_scan_overlay.yaml` ignores those returns below `0.35 m`.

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
  world:=/tmp/doorway.sdf \
  overlay:=install/k9_nav_tuning/share/k9_nav_tuning/config/sim_scan_overlay.yaml \
  gui:=true
```

`gui` defaults to `false` so it also works headless under `xvfb-run`. The
simulated LD06 sees the robot's own head at ~0.27 m; `sim_scan_overlay.yaml`
sets `obstacle_layer.scan.obstacle_min_range: 0.35` in both costmaps so those
near-field self-returns (and the larger real head/control-panel shadow) do not
become phantom obstacles.

## Ground-truth follow-me simulation

The follow-me simulation now uses a physical person-sized Gazebo obstacle
(0.25 m radius torso, 1.45 m tall, plus a 0.18 m head sphere) instead of a
purely virtual target. `follow_target_sim.py` keeps the model on the scripted
route through Gazebo Transport `/world/<world>/set_pose`; service calls run on
a latest-pose background worker so a slow `set_pose` reply cannot stall the
target-pose stream. The calibrated UWB stream publishes at the survey rate of
5 Hz. `follow_ground_truth.launch.py` now runs the production sensor loop:
`follow_target_sim` publishes only `/k9/uwb/ranges` and moves the Gazebo
person; `uwb_position_node` solves the tag position, and
`follow_target_provider` fuses that with LD06 `/scan` and `/odom` to produce
`/k9/follow/target_pose`. `publish_target_pose:=false` is the launch default;
true Gazebo poses are used only by the evaluator metrics.

The UWB range stream is calibrated from `survey_006` (`uwb_sim_model.py`): the
tag is offset 0.20 m into the person's right pocket, the 16-point survey gives
per-responder bearing/radius mean-error fields, and each 5 Hz block includes
correlated drift, white noise, 1 cm quantisation, observed positive
multipath/NLOS outliers and occasional missing `NaN` values. The survey only
covered 1 m/2 m person-floor radii; closer radii reuse the 1 m field until
near-field captures are available. Set `uwb_model:='gaussian'` and
`range_sigma_m` to use the older independent Gaussian fallback.

The LD06 `/scan` uses the measured real forward occlusion wedge
(`-58.7°..+47.6°` in `base_laser`) on both robot and simulator; `/scan_raw`
retains raw returns. The simulator uses the same OAK-D RGB-D path as the real
robot (`/oak/points` -> `oak_floor_filter` -> `/oak/obstacles`), with the
headless Gazebo camera reduced to 160x120 at 15 Hz so software rendering
keeps the real ~5 Hz floor-filter obstacle rate. `sim_safety_inputs.py`
removes simulated robot self-returns and the co-following target from the OAK
cloud and republishes `/k9/sim/safety_oak_obstacles` for Collision Monitor;
the LD06 collision scan is likewise target-masked during follow and published
as `/k9/sim/safety_scan`.

`follow_scenario.py` defines a 35.3 s open-room route with smooth clothoid
ease-in/ease-out at every arc entry and exit. The person waits 4 s at
`(0.60, 0.55)` while K9 comes to heel on the right side, then walks with a
1.20 m/s speed cap and 0.20 m/s² ramps through four alternating 90° turns with
different radii: a straight to `x = 5.90`, a 90° right arc (R 1.4 m, limit
0.80 m/s), a south straight, a 90° left S-bend (R 1.0 m, limit 0.65 m/s), a
short east straight, a 90° right arc (R 1.2 m, limit 0.75 m/s), a south
straight, a 90° left arc (R 0.9 m, limit 0.65 m/s) and a 2.0 m final east straight
before stopping. The ground-truth heel geometry is 0.55 m to the person's
right and 0.056 m ahead along their heading, placing the person at
`(-0.056, +0.55)` m in K9 `base_link` between the origin and the LD06 at
`x = -0.112 m`. The simulator launch targets a 0.75 m right standoff so the
sensor-derived loop keeps clearance while UWB/LD06 estimates and heading lag;
evaluator heel error is still measured against the 0.55 m ground-truth heel.

Following is a relative-pose problem. `follow_gt_eval.py` computes the
person's true pose in K9 `base_link` from the true Gazebo poses using a
time-paired wheel-odom correction, and uses it only for evaluator metrics
(heel error, yaw error and person clearance); it is not fed into the runtime
target stream. The correction is lightly smoothed, avoiding sawtooth metrics
when Gazebo `pose/info` updates at a different rate than wheel odometry, and
wheel odometry drift is reported separately.

`follow_ground_truth.launch.py` runs the follow stack through the production
command path:

```text
follow_controller -> twist_mux -> Collision Monitor -> drive_safety_gate
                  -> /diff_drive_controller/cmd_vel -> diff drive
```

K9's BT ticks at its normal 5 Hz rate while `FollowMeManager` publishes heel
goals from a separate 50 Hz timer (`follow_me.heel_publish_rate_hz`). The
controller smooths goal velocity (`goal_velocity_window_s=0.15`,
`goal_velocity_tau_s=0.10`) and raises the person-avoidance margin while
turning (`turn_safety_margin_m=0.20`) in addition to the 0.12 m base margin
and 1.5 s⁻¹ gain. A clearance brake (`person_brake_clearance_m=0.25`) cuts
forward speed near the person. The controller leaves moving mode below
`stationary_speed_mps=0.30` so low-speed UWB/LD06 velocity noise does not
steer the heel approach. The speed governor starts `RESTRICTED` (0.20 m/s,
0.40 rad/s) and switches to `OPEN` (1.30 m/s, 1.25 rad/s) only after ≥2.20 m
LD06 clearance is held for 0.50 s; clearance below 1.60 m or a stale/missing
scan drops it back immediately.

Both production and simulator Collision Monitor configs use a 1.5 s
`FootprintApproach` prediction horizon plus a `FootprintStop` hard-stop
polygon (`x = -0.60..1.15 m`, `y = +/-0.33 m`). `collision_scan_filter` (started
by `command_path.launch.py`) removes the co-following person from the LD06
scan fed to Collision Monitor while a follow state is active; the raw `/scan`
still feeds the target provider, and outside follow the person remains a
normal collision obstacle. The simulator runs the same filter from
`/k9/sim/safety_scan`, and Collision Monitor consumes the OAK point cloud from
`/k9/sim/safety_oak_obstacles` built from the actual simulated OAK-D depth
path. Walls and other obstacles remain hard hazards for both sources.

`follow_ground_truth.launch.py` waits for `/k9/cliff/states` and the simulated
OAK obstacle stream to be live before starting the command path, and passes
`gate_startup_timeout_s:=10.0` so the simulated gate's startup grace covers DDS
discovery on a loaded container. The gate still outputs zero whenever cliff
input is missing; the production default remains 2.0 s. `nav_eval.py
--command-path` uses the same simulation grace.

The LD06 self-return cutoff is a single launch argument:

```bash
ros2 launch k9_system_pkg k9.launch.py self_return_range_m:=0.35
ros2 launch k9_robot_bringup k9_robot_gazebo.launch.py self_return_range_m:=0.35
```

`self_return_range_m` (default `0.20`) is forwarded through the LD06 filter and
the follow simulation stack (follow evaluation defaults to `0.35`); the filter
node parameter remains `minimum_range`. Widen it for the real head/panel shadow
without changing driver code.

Run the end-to-end open-room follow evaluation:

```bash
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_gt_eval.py \
  --outdir /out/follow_gt
```

Voice-turn command checks (`TURN_LEFT` / `TURN_RIGHT`):

```bash
# Stationary/not-following: ±90° in-place Spin through /cmd_vel_nav.
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_gt_eval.py \
  --turn-case stationary_left --outdir /out/turn_stationary_left
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_gt_eval.py \
  --turn-case stationary_right --outdir /out/turn_stationary_right

# Following at heel: forward left arc / reverse right arc around the target.
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_gt_eval.py \
  --turn-case follow_left --outdir /out/turn_follow_left
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_gt_eval.py \
  --turn-case follow_right --outdir /out/turn_follow_right
```

The follow routes `turn_left_standing` / `turn_right_standing` keep the target
in place for 6 s so K9 reaches heel, rotate the target yaw by ±90° over 0.4 s,
then wait. `--turn-case follow_*` selects the matching route and issues the
verbal command just before the target starts rotating; `stationary_*` places
the physical person clear of the spawn origin, leaves following idle and issues
the command directly. A stationary pivot uses Nav2 `/spin` (`sim_spin_server.py`
in the headless runtime) and checks the ±90° true-yaw change with near-zero
position drift; a following arc checks heel/yaw settle, target yaw, positive
person clearance and the full command chain. Arc speeds are capped by the
`OPEN`/`RESTRICTED` governor (`turn_arc_speed_mps` default 0.45 m/s; 0.20 m/s in
`RESTRICTED`), left arcs drive forward (`v > 0, ω > 0`) and right arcs reverse
(`v < 0, ω < 0`).

Run the safety-path checks (each starts its own simulation):

```bash
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_safety_eval.py \
  --case cliff --outdir /out/follow_safety_cliff
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_safety_eval.py \
  --case collision --outdir /out/follow_safety_collision
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_safety_eval.py \
  --case person_stop --outdir /out/follow_safety_person_stop
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/follow_safety_eval.py \
  --case oak_obstacle --outdir /out/follow_safety_oak_obstacle
```

`cliff` trips the front-left cliff code while following and checks that K9
stops and stays latched after the vector returns CLEAR. `collision` puts the
doorway wall ahead of the follow route and checks that Collision Monitor
reduces the muxed command before the wall with no footprint overlap.
`person_stop` follows at walking speed, abruptly stops the target, and reports
forward stop time, stopping distance, settle time and minimum person
clearance. `oak_obstacle` places a box inside the LD06 forward blind wedge in
front of the straight follow path so only the simulated OAK-D obstacle cloud
can see it; it asserts the `FootprintStop` action triggers and reports the
emergency stop time and minimum clearance. All scenarios include the physical
person target and run the production UWB + LD06 target provider so the safety
chain is exercised through the sensor-derived follow loop.

To run the doorway scenario through `twist_mux`, Collision Monitor and the
drive safety gate instead of the direct tuning input, add `--command-path` to
`nav_eval.py`:

```bash
python3 /ws/install/k9_nav_tuning/lib/k9_nav_tuning/nav_eval.py \
  --outdir /out/fullchain_doorway --command-path \
  --door-width 0.80 --door-offset 0.20 --approach-angle-deg 30 \
  --overlay /ws/install/k9_nav_tuning/share/k9_nav_tuning/config/sim_scan_overlay.yaml \
  --fail-on-unsuccessful
```

`--command-path` starts `command_path.launch.py` and `sim_safety_inputs.py`,
releases Watch mode, and records nonzero command counts and peak linear speed
for `/cmd_vel_nav`, `/k9/mux/cmd_vel`, `/k9/collision/cmd_vel` and
`/diff_drive_controller/cmd_vel`. The default `nav_eval.py` behavior remains
the direct `/cmd_vel_nav` tuning path.

The follow runtime publishes:

- `/k9/follow/target_pose` (`geometry_msgs/PoseStamped`, `odom`): relative
  ground-truth person pose encoded in odom; consumed by the follow executive.
- `/k9/follow/heel_goal` (`geometry_msgs/PoseStamped`, `odom`): 50 Hz heel
  setpoint from the follow-manager timer.
- `/k9/uwb/ranges` (`k9_interfaces_pkg/UwbRanges`): blocks compatible with
  `k9_tracker_pkg/uwb_position_node`; ranges use the actual `uwb_head_link`,
  `uwb_fr_link`, `uwb_fl_link`, `uwb_rr_link` and `uwb_rl_link` TF positions.

Narrow-door single-file behaviour, the LD06 leg tracker, OAK-D person
confirmation, target loss, noisy perception, and Gazebo cliff/floor sensors
that mirror the real robot are the next stages.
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
  groups on exit, cancel, timeout or error. Run sweeps serially: concurrent
  containers on the same DDS domain can discover each other's Nav2 nodes.
- No committed navigation defaults are modified; overlays exist only in the
  run directory.
- Navigation changes remain validated in simulation before real-robot use.
