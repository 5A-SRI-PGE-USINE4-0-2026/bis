#!/usr/bin/env bash
# Automated offline unit test runner across all Usine 4.0 packages (zero Gazebo required).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

# Detect best pytest runner with access to system site-packages (PIL, numpy, cv2, yaml)
run_pkg_tests() {
  local pkg_dir="$1"
  local test_dir="$2"

  if python3 -c "import pytest" >/dev/null 2>&1; then
    PYTHONPATH="${pkg_dir}:${PYTHONPATH:-}" python3 -m pytest -v "${test_dir}"
  elif command -v pytest >/dev/null 2>&1; then
    PYTHONPATH="${pkg_dir}:/usr/lib/python3/dist-packages:${PYTHONPATH:-}" pytest -v "${test_dir}"
  else
    PYTHONPATH="${pkg_dir}:${PYTHONPATH:-}" python3 -m unittest discover -v -s "${test_dir}" -p "test_*.py"
  fi
}

echo "======================================================================"
echo " Usine 4.0 Collaborative — Offline Unit Test Suite"
echo " Workspace : ${WS_DIR}"
echo "======================================================================"

declare -a PASSED_PKGS=()
declare -a FAILED_PKGS=()
TOTAL_SUITES=0

for pkg_path in "${WS_DIR}"/src/usine40_*; do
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
