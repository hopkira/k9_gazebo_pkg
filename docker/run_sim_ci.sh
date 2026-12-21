#!/usr/bin/env bash
# Headless live validation of the K9 Gazebo simulation.
# Works on ROS 2 Jazzy (Gazebo Harmonic) and Lyrical Luth (Gazebo Jetty).
# ROS_DISTRO is inherited from the ros:<distro>-ros-base image.
set -eo pipefail

: "${ROS_DISTRO:?ROS_DISTRO must be set by the base image}"
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /ws/install/setup.bash
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-19}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="k9_ci_${ROS_DISTRO}_$$"
unset CYCLONEDDS_URI
# Software rendering so gpu_lidar / rgbd_camera work without a host GPU.
export LIBGL_ALWAYS_SOFTWARE=1
export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe

echo "== ROS 2 ${ROS_DISTRO}: static model/SDF contract tests =="
(cd /ws/src/k9_gazebo_pkg && python3 -m unittest discover -s tests -v)

echo "== ROS 2 ${ROS_DISTRO}: behaviour-tree runtime =="
python3 - <<'PY'
import py_trees
import py_trees_ros
from k9_bt_pkg.k9_blackboard import K9Blackboard
print(f"py_trees={getattr(py_trees.version, '__version__', 'unknown')} "
      f"blackboard_keys={K9Blackboard().field_count}")
PY

if [ -f /ws/src/k9_bt_pkg/test/test_follow_logic.py ]; then
  echo "== ROS 2 ${ROS_DISTRO}: follow-me executive tests =="
  (cd /ws/src/k9_bt_pkg && python3 test/test_follow_logic.py)
fi

if [ -f /ws/src/k9_bt_pkg/k9_bt_pkg/follow_behaviours.py ]; then
  python3 - <<'PY'
import k9_bt_pkg.follow_behaviours  # noqa: F401
import k9_bt_pkg.k9_bt  # noqa: F401
print("behaviour-tree modules import OK")
PY
fi

LOG=/tmp/k9_sim_launch.log
: > "${LOG}"

echo "== ROS 2 ${ROS_DISTRO}: launching headless simulation =="
setsid xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch k9_robot_bringup k9_robot_gazebo.launch.py \
    gui:=false rviz:=false >"${LOG}" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  status=$?
  # Best-effort: terminate the whole launch process group.
  kill -INT -- "-${LAUNCH_PID}" 2>/dev/null || true
  for _ in 1 2 3 4 5; do
    kill -0 -- "-${LAUNCH_PID}" 2>/dev/null || break
    sleep 1
  done
  kill -TERM -- "-${LAUNCH_PID}" 2>/dev/null || true
  wait "${LAUNCH_PID}" 2>/dev/null || true
  if [ "${status}" -ne 0 ]; then
    echo "===== simulation launch log (last 250 lines) ====="
    tail -n 250 "${LOG}" || true
  fi
  exit "${status}"
}
trap cleanup EXIT INT TERM

python3 /ws/src/k9_gazebo_pkg/docker/sim_smoke.py

echo "== ROS 2 ${ROS_DISTRO}: simulation smoke test PASSED =="
