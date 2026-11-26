#!/usr/bin/env bash
# Reproducible colcon build script for UPSSITECH SRI Usine 4.0 Collaborative workspace
# Builds upstream mfja_3rd_floor_gz packages (when present), all usine40_* packages,
# and the merged mfja_orchestrator package (ros2_ws/src/mfja_orchestrator) with --symlink-install.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"

if [[ ! -f "${ROS_SETUP}" ]]; then
  echo "[ERROR] ROS 2 setup not found at ${ROS_SETUP}. Install ROS 2 ${ROS_DISTRO} first." >&2
  exit 1
fi

# ROS 2 setup scripts read unset trace variables (e.g. AMENT_TRACE_SETUP_FILES)
set +u
# shellcheck disable=SC1090
source "${ROS_SETUP}"
set -u

cd "${WS_DIR}"

echo "======================================================================"
echo " Usine 4.0 Collaborative (MFJA Salle 315) — Colcon Workspace Build"
echo " Workspace : ${WS_DIR}"
echo " ROS 2     : ${ROS_DISTRO}"
echo "======================================================================"

export PATH="/usr/bin:${PATH}"

BASE_PATHS=("${WS_DIR}/src")
if [[ -d "${WS_DIR}/ros2_ws/src" ]]; then
  BASE_PATHS+=("${WS_DIR}/ros2_ws/src")
fi

if [[ $# -gt 0 ]]; then
  echo "[INFO] Running custom colcon build arguments: $*"
  colcon build --base-paths "${BASE_PATHS[@]}" --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 "$@"
else
  INTERFACE_TARGETS=("usine40_interfaces")
  TOP_TARGETS=("usine40_bringup")
  if [[ -d "${WS_DIR}/src/mfja_3rd_floor_gz" ]]; then
    INTERFACE_TARGETS=("mfja_rail_interfaces" "${INTERFACE_TARGETS[@]}")
    TOP_TARGETS=("mfja_3rd_floor_bringup" "${TOP_TARGETS[@]}")
  fi
  if [[ -d "${WS_DIR}/src/PGE/yaskawa" ]]; then
    TOP_TARGETS+=("mfja_yaskawa")
  fi
  if [[ -d "${WS_DIR}/src/third_party_motoros2/yaskawa-global/motoros2_interfaces" ]]; then
    INTERFACE_TARGETS+=("motoros2_interfaces" "industrial_msgs")
  fi
  if [[ -d "${WS_DIR}/ros2_ws/src/mfja_orchestrator" ]]; then
    TOP_TARGETS+=("mfja_orchestrator")
  fi

  # Build interface packages first to ensure clean message/action codegen,
  # then build the remaining upstream + usine40_* + Niel mfja_yaskawa + mfja_orchestrator packages.
  colcon build \
    --base-paths "${BASE_PATHS[@]}" \
    --symlink-install \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF \
    --packages-up-to "${INTERFACE_TARGETS[@]}"

  set +u
  # shellcheck disable=SC1091
  source "${WS_DIR}/install/setup.bash"
  set -u

  colcon build \
    --base-paths "${BASE_PATHS[@]}" \
    --symlink-install \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
    --packages-up-to "${TOP_TARGETS[@]}"
fi

echo ""
echo "[OK] Workspace build completed cleanly."
echo "Next step:"
echo "  source ${ROS_SETUP}"
echo "  source ${WS_DIR}/install/setup.bash"
