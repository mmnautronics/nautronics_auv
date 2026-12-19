#!/usr/bin/env python3
"""Load every Python launch file of this repository without running it.

check_ros_entrypoints.py reads launch files as text. This script goes one
step further in a built and sourced workspace: it imports each launch file
and calls generate_launch_description(), the same as `ros2 launch` does
before it starts anything. That catches import errors, typos, and
get_package_share_directory() calls for packages or files that do not
exist. No node is started.

Known failures can be listed in tools/ci/known_launch_issues.txt, one
`launch/file.py: text` per line: the file is tolerated only while its error
contains that text, so a different error in it still fails. A listed file
that loads again is reported, so the list cannot go stale.

Usage: python3 tools/ci/check_launch_files.py [repo_root]   (ROS sourced)
"""

from __future__ import annotations

import os
import sys
import traceback
from pathlib import Path

from launch.launch_description_sources.python_launch_file_utilities import (
    get_launch_description_from_python_launch_file,
)

KNOWN_FILE = Path(__file__).with_name('known_launch_issues.txt')


def known() -> dict[str, str]:
    if not KNOWN_FILE.is_file():
        return {}
    entries = {}
    for line in KNOWN_FILE.read_text(encoding='utf-8').splitlines():
        line = line.strip()
        if line and not line.startswith('#'):
            path, _, text = line.partition(': ')
            entries[path.rstrip(':')] = text.strip()
    return entries


def load(path: Path) -> str | None:
    try:
        get_launch_description_from_python_launch_file(str(path))
    except Exception as exc:
        frame = traceback.extract_tb(exc.__traceback__)[-1]
        message = str(exc).split(', searching:')[0].strip('"\'')
        return f'{type(exc).__name__}: {message} ({Path(frame.filename).name}:{frame.lineno})'
    return None


def main() -> int:
    root = Path(sys.argv[1] if len(sys.argv) > 1 else '.').resolve()
    files = sorted(p for p in root.glob('*/launch/**/*.py') if p.name != '__init__.py')
    tolerated = known()
    prefix = '::error::' if 'GITHUB_ACTIONS' in os.environ else ''
    failed = stale = 0
    for path in files:
        rel = path.relative_to(root).as_posix()
        error = load(path)
        if error and rel in tolerated and tolerated[rel] in error:
            print(f'known issue (tolerated): {rel}: {error}')
        elif error:
            print(f'{prefix}{rel}: {error}')
            failed += 1
        elif rel in tolerated:
            print(f'{prefix}{rel} loads now; remove it from {KNOWN_FILE.name}')
            stale += 1
    print(f'loaded {len(files)} launch files; {failed} new failure(s), {stale} stale')
    return 1 if failed or stale else 0


if __name__ == '__main__':
    sys.exit(main())
