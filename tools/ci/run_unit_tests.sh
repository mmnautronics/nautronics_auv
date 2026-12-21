#!/usr/bin/env bash
# Run every package's ROS-free unit tests with plain pytest.
#
# Test folders are found automatically: any <package>/test that holds a
# test_*.py besides the ament linter tests. A package whose tests need rclpy
# or generated messages belongs in the ROS job instead; keep pure logic in
# ROS-free modules (see auv_control/rc_mapping.py) so it can be tested here.
#
# Usage: tools/ci/run_unit_tests.sh [extra pytest args]
# Writes reports/unit-tests.xml and reports/coverage.xml.
set -euo pipefail
cd "$(dirname "$0")/../.."

LINTERS=(test_copyright.py test_flake8.py test_pep257.py)
dirs=()
cov=()
for d in */test; do
  for f in "$d"/test_*.py; do
    [[ -e "$f" ]] || continue
    name=$(basename "$f")
    if [[ ! " ${LINTERS[*]} " =~ \ ${name}\  ]]; then
      dirs+=("$d")
      cov+=("--cov=$(dirname "$d")")
      break
    fi
  done
done

if [[ ${#dirs[@]} -eq 0 ]]; then
  echo "no unit tests found"
  exit 0
fi
echo "unit test folders: ${dirs[*]}"

ignores=()
for l in "${LINTERS[@]}"; do ignores+=("--ignore-glob=*/test/$l"); done

mkdir -p reports
export COVERAGE_FILE=reports/.coverage
python3 -m pytest "${dirs[@]}" "${ignores[@]}" \
  -ra --strict-markers -p no:cacheprovider \
  --junitxml=reports/unit-tests.xml \
  "${cov[@]}" --cov-config=tools/ci/coveragerc \
  --cov-report=term --cov-report=xml:reports/coverage.xml \
  "$@"
