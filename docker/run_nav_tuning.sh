#!/usr/bin/env bash
# Headless doorway parameter sweep for K9 Nav2 tuning.
#
# Runs inside the k9_gazebo_pkg tuning image (ROS 2 Lyrical by default, Jazzy
# also supported) or on a sourced host workspace with Gazebo, Nav2 and STVL.
# Each run uses ROS_DOMAIN_ID=19 and an isolated Gazebo partition, so the real
# robot on domain 9 is never touched.
#
# Environment:
#   NAV_SPEC      sweep YAML path (default: installed sweep_doorway.yaml)
#   NAV_OUT_DIR   output directory (default: /out)
# Extra arguments are forwarded to nav_sweep.py (e.g. --force, --max-runs 2).
set -eo pipefail

if [ -z "${ROS_DISTRO:-}" ] || [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  echo "ROS_DISTRO must name an installed ROS 2 distribution" >&2
  exit 1
fi
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi
set -u

export ROS_DOMAIN_ID=19
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI
export LIBGL_ALWAYS_SOFTWARE=1
export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe

OUT_DIR="${NAV_OUT_DIR:-/out}"
mkdir -p "${OUT_DIR}"

if [ -f /ws/install/k9_nav_tuning/share/k9_nav_tuning/config/sweep_doorway.yaml ]; then
  DEFAULT_SPEC=/ws/install/k9_nav_tuning/share/k9_nav_tuning/config/sweep_doorway.yaml
  SWEEP=/ws/install/k9_nav_tuning/lib/k9_nav_tuning/nav_sweep.py
  TEST_DIR=/ws/src/k9_gazebo_pkg/src/k9_nav_tuning/test
else
  PKG_SHARE="$(ros2 pkg prefix --share k9_nav_tuning)"
  PKG_LIB="$(ros2 pkg prefix --prefix k9_nav_tuning)/lib/k9_nav_tuning"
  DEFAULT_SPEC="${PKG_SHARE}/config/sweep_doorway.yaml"
  SWEEP="${PKG_LIB}/nav_sweep.py"
  TEST_DIR="${PKG_SHARE}/test"
fi
SPEC="${NAV_SPEC:-${DEFAULT_SPEC}}"

if [ -d "${TEST_DIR}" ]; then
  echo "== ROS 2 ${ROS_DISTRO}: static nav_tuning tool tests =="
  python3 -m unittest discover -s "${TEST_DIR}" -v
fi

echo "== ROS 2 ${ROS_DISTRO}: doorway sweep =="
echo "spec: ${SPEC}"
echo "out:  ${OUT_DIR}"
python3 "${SWEEP}" --spec "${SPEC}" --out "${OUT_DIR}" "$@"
