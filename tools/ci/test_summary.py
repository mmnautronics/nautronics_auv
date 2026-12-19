#!/usr/bin/env python3
"""Turn JUnit XML test reports into a Markdown summary.

pytest (--junitxml) and colcon test (build/<pkg>/pytest.xml,
build/<pkg>/test_results/**/*.xml) both write JUnit XML. This prints one
table row per report and lists every failed or errored test with the first
line of its message, so a red CI run can be read from the job summary page
instead of the raw log.

In GitHub Actions the Markdown is appended to $GITHUB_STEP_SUMMARY;
elsewhere it is printed. The exit code is always 0: the test step itself
decides whether the job fails.

Usage: python3 tools/ci/test_summary.py TITLE REPORT_GLOB [REPORT_GLOB ...]
"""

from __future__ import annotations

import glob
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def suites(root: ET.Element) -> list[ET.Element]:
    return [root] if root.tag == 'testsuite' else list(root.iter('testsuite'))


def read(path: str):
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        return None, [(path, f'unreadable report: {exc}')]
    total = {'tests': 0, 'failures': 0, 'errors': 0, 'skipped': 0, 'time': 0.0}
    broken = []
    for suite in suites(root):
        for key in ('tests', 'failures', 'errors', 'skipped'):
            total[key] += int(suite.get(key, 0) or 0)
        total['time'] += float(suite.get('time', 0) or 0)
        for case in suite.iter('testcase'):
            for kind in ('failure', 'error'):
                node = case.find(kind)
                if node is not None:
                    name = f"{case.get('classname', '')}::{case.get('name', '')}".strip(':')
                    text = (node.get('message') or node.text or '').strip().splitlines()
                    broken.append((name, text[0][:200] if text else kind))
    return total, broken


def report_name(path: str) -> str:
    parts = Path(path).parts
    if 'build' in parts:
        i = parts.index('build')
        if i + 1 < len(parts):
            return parts[i + 1]
    return Path(path).stem


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 0
    title, patterns = sys.argv[1], sys.argv[2:]
    paths = sorted({p for pat in patterns for p in glob.glob(pat, recursive=True)})
    lines = [f'### {title}', '']
    if not paths:
        lines.append('No test reports found.')
    else:
        lines += ['| Report | Tests | Passed | Failed | Errors | Skipped | Time |',
                  '|---|---:|---:|---:|---:|---:|---:|']
        broken_all = []
        grand = {'tests': 0, 'failures': 0, 'errors': 0, 'skipped': 0, 'time': 0.0}
        for path in paths:
            total, broken = read(path)
            broken_all += broken
            if total is None:
                continue
            for k in grand:
                grand[k] += total[k]
            passed = total['tests'] - total['failures'] - total['errors'] - total['skipped']
            mark = '❌' if total['failures'] or total['errors'] else '✅'
            lines.append(f"| {mark} {report_name(path)} | {total['tests']} | {passed} | "
                         f"{total['failures']} | {total['errors']} | {total['skipped']} | "
                         f"{total['time']:.1f} s |")
        passed = grand['tests'] - grand['failures'] - grand['errors'] - grand['skipped']
        lines.append(f"| **total** | **{grand['tests']}** | **{passed}** | "
                     f"**{grand['failures']}** | **{grand['errors']}** | **{grand['skipped']}** | "
                     f"**{grand['time']:.1f} s** |")
        if broken_all:
            lines += ['', '**Failed tests**', '']
            lines += [f'- `{name}`: {msg}' for name, msg in broken_all]
    text = '\n'.join(lines) + '\n'
    out = os.environ.get('GITHUB_STEP_SUMMARY')
    if out:
        with open(out, 'a', encoding='utf-8') as f:
            f.write(text)
    else:
        print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
