#!/usr/bin/env bash
# Reproducible colcon build script for UPSSITECH SRI Usine 4.0 Collaborative workspace
# Builds upstream mfja_3rd_floor_gz packages + all usine40_* packages with --symlink-install.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"

if [[ ! -f "${ROS_SETUP}" ]]; then
  echo "[ERROR] ROS 2 setup not found at ${ROS_SETUP}. Install ROS 2 ${ROS_DISTRO} first." >&2
  exit 1
fi

# shellcheck disable=SC1090
source "${ROS_SETUP}"

cd "${WS_DIR}"

echo "======================================================================"
echo " Usine 4.0 Collaborative (MFJA Salle 315) — Colcon Workspace Build"
echo " Workspace : ${WS_DIR}"
echo " ROS 2     : ${ROS_DISTRO}"
echo "======================================================================"

export PATH="/usr/bin:${PATH}"

if [[ $# -gt 0 ]]; then
  echo "[INFO] Running custom colcon build arguments: $*"
  colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 "$@"
else
  # Build interface packages first to ensure clean message/action codegen,
  # then build the remaining upstream + usine40_* packages.
  colcon build \
    --symlink-install \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
    --packages-up-to \
      mfja_rail_interfaces \
      usine40_interfaces

  # shellcheck disable=SC1091
  source "${WS_DIR}/install/setup.bash"

  colcon build \
    --symlink-install \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
    --packages-up-to \
      mfja_3rd_floor_bringup \
      usine40_bringup
fi

echo ""
echo "[OK] Workspace build completed cleanly."
echo "Next step:"
echo "  source ${ROS_SETUP}"
echo "  source ${WS_DIR}/install/setup.bash"
