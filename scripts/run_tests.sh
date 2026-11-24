#!/usr/bin/env bash
# Automated offline unit test runner across all Usine 4.0 packages + mfja_orchestrator (zero Gazebo required).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

EXTRA_PY_PATHS="${WS_DIR}/src/usine40_supervision:${WS_DIR}/ros2_ws/src/mfja_orchestrator"

# Detect best pytest runner across native Linux, Git Bash, and WSL-on-Windows
run_pkg_tests() {
  local pkg_dir="$1"
  local test_dir="$2"

  if command -v python3 >/dev/null 2>&1 && python3 -c "import pytest" >/dev/null 2>&1; then
    PYTHONPATH="${pkg_dir}:${EXTRA_PY_PATHS}:${PYTHONPATH:-}" python3 -m pytest -v "${test_dir}"
  elif command -v pytest >/dev/null 2>&1; then
    PYTHONPATH="${pkg_dir}:${EXTRA_PY_PATHS}:/usr/lib/python3/dist-packages:${PYTHONPATH:-}" pytest -v "${test_dir}"
  elif command -v python >/dev/null 2>&1 && python -c "import pytest" >/dev/null 2>&1; then
    PYTHONPATH="${pkg_dir}:${EXTRA_PY_PATHS}:${PYTHONPATH:-}" python -m pytest -v "${test_dir}"
  elif command -v python.exe >/dev/null 2>&1 && command -v wslpath >/dev/null 2>&1 && python.exe -c "import pytest" >/dev/null 2>&1; then
    local win_ws win_pkg win_sup win_mfja win_test
    win_ws="$(wslpath -w "${WS_DIR}")"
    win_pkg="$(wslpath -w "${pkg_dir}")"
    win_sup="$(wslpath -w "${WS_DIR}/src/usine40_supervision")"
    win_mfja="$(wslpath -w "${WS_DIR}/ros2_ws/src/mfja_orchestrator")"
    win_test="$(wslpath -w "${test_dir}")"
    python.exe -c "import sys, pytest; sys.path[:0] = [r'${win_pkg}', r'${win_sup}', r'${win_mfja}']; raise SystemExit(pytest.main(['--rootdir', r'${win_ws}', '-v', r'${win_test}']))"
  else
    PYTHONPATH="${pkg_dir}:${EXTRA_PY_PATHS}:${PYTHONPATH:-}" python3 -m unittest discover -v -s "${test_dir}" -p "test_*.py"
  fi
}

echo "======================================================================"
echo " Usine 4.0 Collaborative — Offline Unit Test Suite"
echo " Workspace : ${WS_DIR}"
echo "======================================================================"

declare -a PASSED_PKGS=()
declare -a FAILED_PKGS=()
TOTAL_SUITES=0

CANDIDATE_PKGS=("${WS_DIR}"/src/usine40_*)
if [[ -d "${WS_DIR}/ros2_ws/src/mfja_orchestrator" ]]; then
  CANDIDATE_PKGS+=("${WS_DIR}/ros2_ws/src/mfja_orchestrator")
fi

for pkg_path in "${CANDIDATE_PKGS[@]}"; do
  [[ -d "${pkg_path}" ]] || continue
  pkg_name="$(basename "${pkg_path}")"
  test_dir="${pkg_path}/test"

  if [[ ! -d "${test_dir}" ]] || ! compgen -G "${test_dir}/test_*.py" >/dev/null; then
    continue
  fi

  TOTAL_SUITES=$((TOTAL_SUITES + 1))
  echo ""
  echo "----------------------------------------------------------------------"
  echo " Testing package: ${pkg_name}"
  echo "----------------------------------------------------------------------"

  if run_pkg_tests "${pkg_path}" "${test_dir}"; then
    PASSED_PKGS+=("${pkg_name}")
  else
    FAILED_PKGS+=("${pkg_name}")
  fi
done

echo ""
echo "======================================================================"
echo " Test Summary (${TOTAL_SUITES} package suites discovered)"
echo "   PASSED (${#PASSED_PKGS[@]}): ${PASSED_PKGS[*]:-none}"
echo "   FAILED (${#FAILED_PKGS[@]}): ${FAILED_PKGS[*]:-none}"
echo "======================================================================"

if [[ ${#FAILED_PKGS[@]} -gt 0 || ${TOTAL_SUITES} -eq 0 ]]; then
  exit 1
fi
exit 0
