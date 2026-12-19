# CI

Workflow: [`.github/workflows/ci.yml`](../../.github/workflows/ci.yml). It runs on every pull request, on pushes to `main`, and by hand (`workflow_dispatch`). A newer push to the same PR cancels the run that is still going.

## Jobs

| Job | What it checks | Time |
|---|---|---|
| Lint (pre-commit) | YAML/XML/TOML/JSON syntax, merge markers, case conflicts, private keys, leftover `breakpoint()`, large files, line endings, shellcheck, ruff, entry points, package.xml | < 1 min |
| Lint workflows (actionlint) | The workflow files themselves | < 1 min |
| Entry points & package.xml | `check_ros_entrypoints.py`, `check_package_xml.py` | < 1 min |
| Unit tests (no ROS) | Pure-logic tests with pytest, plus coverage | ~1 min |
| ROS humble build & test | rosdep, `colcon build`, importing every node module, loading every launch file, `colcon test` | 10–20 min |
| **CI passed** | Fails if any job above failed or was cancelled | seconds |

Each test job writes a results table (and the unit tests also write coverage) to the run's **Summary** page. It also uploads the JUnit XML files as an artifact.

**Branch protection:** mark only **CI passed** as a required status check on `main`. A new job then only has to be added to that job's `needs:` list.

## Running it locally

```bash
pip install pre-commit && pre-commit install   # hooks now run on every git commit
pre-commit run --all-files                     # same as the lint job

pip install -r tools/ci/requirements-unit-tests.txt
tools/ci/run_unit_tests.sh                     # unit tests -> reports/

python3 tools/ci/check_ros_entrypoints.py .
python3 tools/ci/check_package_xml.py .        # needs catkin_pkg

# Needs a sourced ROS workspace:
source /opt/ros/humble/setup.bash && source ../../install/setup.bash
python3 tools/ci/check_launch_files.py .
python3 tools/ci/import_entrypoints.py .
```

Note: `pre-commit run --all-files` runs the fixers (ruff `--fix`, end-of-file, line endings) on the whole tree, so check `git diff` afterwards.

## Scripts

| File | Purpose |
|---|---|
| `check_ros_entrypoints.py` | Each `console_scripts` entry point resolves to a function, and each `Node(package=, executable=)` in a launch file exists |
| `import_entrypoints.py` | Imports every node module inside the built workspace (catches missing dependencies) |
| `check_launch_files.py` | Builds every launch description without starting any process |
| `check_package_xml.py` | Checks that each manifest parses, its name matches its folder, its build type is supported, and it has no duplicate dependencies |
| `run_unit_tests.sh` | Finds every `<package>/test` folder that has non-linter tests and runs it with coverage |
| `test_summary.py` | Turns JUnit XML into a Markdown table for the job summary |
| `requirements-unit-tests.txt` | Pinned ranges for the unit-test job; Dependabot proposes updates |
| `coveragerc` | Coverage settings (branch coverage; tests, launch files and setup.py left out) |

## Known issues

Existing breakage that is tolerated, so that CI flags only **new** problems:

- `known_issues.txt`: problems from `check_ros_entrypoints.py`.
- `known_launch_issues.txt`: launch files allowed to fail in `check_launch_files.py`, as `file: text`. The file is tolerated only while its error contains that text (for example, realsense2_camera, which rosdep deliberately does not install).

Write one line per problem, using the exact text the check prints. When a problem is fixed, the check reports its line as **stale**: delete that line.

## Writing tests

- If the logic needs no ROS, keep it in a module that does not import `rclpy`. Test that module under `<package>/test/`, and the "Unit tests (no ROS)" job picks it up. For an example, see `auv_control/rc_mapping.py` and `auv_control/test/test_motion_control.py`.
- Tests that need `rclpy`, messages or a running graph go in the ROS job, which runs them through `colcon test`.
