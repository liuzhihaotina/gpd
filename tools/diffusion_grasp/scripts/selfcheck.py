#!/usr/bin/env python3
"""Static self-check: every `args.X` used by run_v2 must exist in its argparse.

    python3 scripts/selfcheck.py

This catches the class of bug that bit us twice on 2026-11-14 (--id5-floor and
--place-lower-mm were read before being registered; both failed mid-episode, after the arm
had already moved).
"""
from __future__ import annotations

import ast
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def flags_of(tree) -> set[str]:
    """argparse option strings inside main(): '--foo-bar' -> 'foo_bar'."""
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) \
                and node.func.attr == 'add_argument':
            for arg in node.args:
                if not (isinstance(arg, ast.Constant) and isinstance(arg.value, str)):
                    continue
                v = arg.value
                if v.startswith('--'):
                    out.add(v[2:].replace('-', '_'))
                elif v and not v.startswith('-'):
                    out.add(v.replace('-', '_'))              # positional (e.g. 'cmd')
            for kw in node.keywords:
                if kw.arg == 'dest' and isinstance(kw.value, ast.Constant):
                    out.add(kw.value.value)
    return out


def used_of(tree) -> set[str]:
    """`args.X` reads, minus the ones the code assigns itself (flags like args.servo_done)."""
    assigned = set()
    for node in ast.walk(tree):
        targets = []
        if isinstance(node, ast.Assign):
            targets = node.targets
        elif isinstance(node, (ast.AnnAssign, ast.AugAssign)):
            targets = [node.target]
        for t in targets:
            if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) \
                    and t.value.id == 'args':
                assigned.add(t.attr)
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) \
                and node.value.id == 'args':
            out.add(node.attr)
    return out - assigned


def main() -> int:
    bad = 0
    for path in sorted(ROOT.glob('scripts/*.py')):
        try:
            tree = ast.parse(path.read_text())
        except SyntaxError as exc:
            print(f'FAIL {path.name}: 语法错误 {exc}')
            bad += 1
            continue
        # only files that both build a parser and read args.*
        declared = flags_of(tree)
        used = used_of(tree)
        if not declared or not used:
            continue
        missing = sorted(used - declared)
        if missing:
            print(f'FAIL {path.name}: 读了未注册的参数 -> '
                  + ', '.join('--' + m.replace('_', '-') for m in missing))
            bad += 1
        else:
            print(f'ok   {path.name}: {len(used)} 个参数全部已注册')
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
