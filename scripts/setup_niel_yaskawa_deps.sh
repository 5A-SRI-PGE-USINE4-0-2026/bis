#!/usr/bin/env bash
# Import pinned MotoROS2 message & real-robot dependencies from unmodified src/PGE/pge.repos
# into gitignored src/third_party_motoros2/ without altering src/PGE/.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PGE_DIR="${WS_DIR}/src/PGE"
DEPS_DIR="${WS_DIR}/src/third_party_motoros2"
WITH_REAL_HW=false

for arg in "$@"; do
  case "${arg}" in
    --with-real-hw)
      WITH_REAL_HW=true
      ;;
    -h|--help)
      echo "Usage: bash scripts/setup_niel_yaskawa_deps.sh [--with-real-hw]"
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown option: ${arg}" >&2
      exit 2
      ;;
  esac
done

if [[ ! -f "${PGE_DIR}/pge.repos" ]]; then
  echo "[ERROR] ${PGE_DIR}/pge.repos not found." >&2
  exit 1
fi

mkdir -p "${DEPS_DIR}"

clone_pinned() {
  local rel_dir="$1"
  local url="$2"
  local rev="$3"
  local target="${DEPS_DIR}/${rel_dir}"

  if [[ -d "${target}/.git" ]]; then
    echo "[SKIP] ${rel_dir} already present"
    return 0
  fi
  echo "[CLONE] ${rel_dir} (${url} @ ${rev})"
  rm -rf "${target}"
  git clone --no-checkout "${url}" "${target}"
  git -C "${target}" fetch --depth 1 origin "${rev}" || true
  git -C "${target}" checkout "${rev}"
}

clone_pinned \
  "motoros2_client_interface_dependencies" \
  "https://github.com/yaskawa-global/motoros2_client_interface_dependencies.git" \
  "873b5aa8286f90d09403bdc7ec6a4649b4df16eb"

clone_pinned \
  "yaskawa-global/motoros2_interfaces" \
  "https://github.com/yaskawa-global/motoros2_interfaces.git" \
  "0.2.0"

clone_pinned \
  "ros-industrial/industrial_core_ros2_msgs_only" \
  "https://github.com/ros-industrial/industrial_core.git" \
  "d547cdcfdaf3bc0d46325215b8219b0a190c8e6c"

if [[ "${WITH_REAL_HW}" == "true" ]]; then
  clone_pinned \
    "motoros2_hw_interfaces" \
    "https://github.com/b-robotized/motoros2_hw_interfaces.git" \
    "dd1827bb5b11c2efaca4894cce2fc1f10764ace9"

  PATCH_FILE="${PGE_DIR}/patches/motoros2_hw_interfaces/0001-declare-realtime-tools-and-trajectory-msgs-dependencies.patch"
  if [[ -f "${PATCH_FILE}" ]] && ! git -C "${DEPS_DIR}/motoros2_hw_interfaces" diff --quiet HEAD -- 2>/dev/null; then
    echo "[INFO] motoros2_hw_interfaces already modified locally"
  elif [[ -f "${PATCH_FILE}" ]]; then
    if git -C "${DEPS_DIR}/motoros2_hw_interfaces" apply --check "${PATCH_FILE}" 2>/dev/null; then
      echo "[PATCH] Applying Niel's motoros2_hw_interfaces build fix..."
      git -C "${DEPS_DIR}/motoros2_hw_interfaces" apply "${PATCH_FILE}"
    fi
  fi
fi

echo ""
echo "[OK] Pinned MotoROS2 dependencies ready in ${DEPS_DIR}."
echo "Next step: bash scripts/build_workspace.sh"
