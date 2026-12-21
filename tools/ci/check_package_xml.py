#!/usr/bin/env python3
"""Validate every package.xml in the repository with catkin_pkg.

A broken package.xml is otherwise only noticed minutes into the ROS job,
when rosdep or colcon trips over it. catkin_pkg is the parser colcon and
rosdep use, so a file it accepts here is accepted there too. On top of the
schema it checks that the package name matches its folder, that the build
type is one this repository uses, and that no dependency is listed twice
with the same type.

Usage: python tools/ci/check_package_xml.py [repo_root]
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

from catkin_pkg.package import InvalidPackage, parse_package

BUILD_TYPES = {'ament_python', 'ament_cmake'}
DEP_FIELDS = ('build_depends', 'buildtool_depends', 'build_export_depends',
              'buildtool_export_depends', 'exec_depends', 'test_depends', 'doc_depends')


def check(package_xml: Path, root: Path) -> list[str]:
    rel = package_xml.relative_to(root).as_posix()
    try:
        pkg = parse_package(package_xml.parent, warnings=(warnings := []))
    except InvalidPackage as exc:
        return [f'{rel}: {exc}'.replace('\n', ' ')]
    errors = [f'{rel}: {w}' for w in warnings]
    if pkg.name != package_xml.parent.name:
        errors.append(f'{rel}: package name "{pkg.name}" differs from folder '
                      f'"{package_xml.parent.name}"')
    build_type = pkg.get_build_type()
    if build_type not in BUILD_TYPES:
        errors.append(f'{rel}: build_type "{build_type}" is not one of {sorted(BUILD_TYPES)}')
    for field in DEP_FIELDS:
        names = [d.name for d in getattr(pkg, field)]
        for dup in sorted({n for n in names if names.count(n) > 1}):
            errors.append(f'{rel}: "{dup}" listed more than once in {field}')
    return errors


def main() -> int:
    root = Path(sys.argv[1] if len(sys.argv) > 1 else '.').resolve()
    files = sorted(root.glob('*/package.xml'))
    errors = [e for f in files for e in check(f, root)]
    prefix = '::error::' if 'GITHUB_ACTIONS' in os.environ else ''
    for e in errors:
        print(f'{prefix}{e}')
    print(f'checked {len(files)} package.xml files; {len(errors)} problem(s)')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
