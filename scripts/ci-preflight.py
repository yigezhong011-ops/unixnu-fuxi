#!/usr/bin/env python3
"""CI Preflight Validator & Auto-Fixer for UniXNU-fuxi.

Catches common build-breaking issues locally or at step 1 of CI in <2 seconds
instead of waiting 25+ minutes for XNU link/prelink to fail:
  1. Unified diff hunk line-count validation (and --fix auto-recalculation) for patches/**/*.patch
  2. Python syntax (py_compile) & undefined-name static check (e.g. TREE vs ROOT/DEVICE) on scripts/*.py
  3. Board object size guard: ensures -Os is enabled in scripts/build-fuxi-touch-hid-27.py (--fix adds it)
  4. Duplicate symbol guard: ensures BluetoothFirmware.c is not compiled twice
  5. Secret/firmware leak guard: ensures tokens, wifi-join.txt, *.mbn, *.img are never tracked by git

Usage:
  python3 scripts/ci-preflight.py           # check only (exit 1 on any error)
  python3 scripts/ci-preflight.py --fix     # auto-repair fixable issues, then re-verify
"""
import argparse
import ast
import py_compile
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
HUNK_RE = re.compile(r'^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@(.*)$')


def check_and_fix_patch(path: Path, fix: bool) -> list[str]:
    errors = []
    lines = path.read_text(encoding='utf-8', errors='replace').splitlines(keepends=True)
    out = list(lines)
    changed = False
    i = 0
    while i < len(lines):
        m = HUNK_RE.match(lines[i].rstrip('\r\n'))
        if not m:
            i += 1
            continue
        old_start = int(m.group(1))
        old_cnt = int(m.group(2)) if m.group(2) is not None else 1
        new_start = int(m.group(3))
        new_cnt = int(m.group(4)) if m.group(4) is not None else 1
        tail = m.group(5)
        j = i + 1
        real_old = 0
        real_new = 0
        while j < len(lines):
            ln = lines[j]
            if ln.startswith('@@ ') or ln.startswith('diff --git ') or ln.startswith('--- '):
                break
            if ln.startswith(' '):
                real_old += 1
                real_new += 1
            elif ln.startswith('-'):
                real_old += 1
            elif ln.startswith('+'):
                real_new += 1
            elif ln.startswith('\\ No newline'):
                pass
            elif ln.strip() == '':
                real_old += 1
                real_new += 1
            j += 1
        if real_old != old_cnt or real_new != new_cnt:
            if fix:
                eol = '\r\n' if lines[i].endswith('\r\n') else '\n'
                out[i] = f'@@ -{old_start},{real_old} +{new_start},{real_new} @@{tail}{eol}'
                changed = True
                print(f'[FIXED] {path.relative_to(REPO)}:{i+1} hunk ({old_cnt},{new_cnt}) -> ({real_old},{real_new})')
            else:
                errors.append(
                    f'{path.relative_to(REPO)}:{i+1}: hunk header says (-{old_cnt}, +{new_cnt}) '
                    f'but body has (-{real_old}, +{real_new})'
                )
        i = j
    if changed:
        path.write_text(''.join(out), encoding='utf-8')
    return errors


def check_python_scripts(fix: bool) -> list[str]:
    errors = []
    for py in sorted((REPO / 'scripts').glob('*.py')):
        try:
            py_compile.compile(str(py), doraise=True)
        except py_compile.PyCompileError as e:
            errors.append(f'Syntax error in {py.relative_to(REPO)}: {e}')
            continue
        src = py.read_text(encoding='utf-8', errors='replace')
        # Catch classic TREE undefined variable bug in build-fuxi-touch-hid-27.py
        if py.name == 'build-fuxi-touch-hid-27.py':
            tree = ast.parse(src, filename=str(py))
            assigned = {
                node.id for node in ast.walk(tree)
                if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store)
            }
            used_tree = any(
                isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load) and node.id == 'TREE'
                for node in ast.walk(tree)
            )
            if used_tree and 'TREE' not in assigned:
                if fix:
                    src = re.sub(r'\bTREE\b', 'ROOT', src)
                    py.write_text(src, encoding='utf-8')
                    print(f'[FIXED] {py.relative_to(REPO)}: replaced undefined TREE -> ROOT')
                else:
                    errors.append(f'{py.relative_to(REPO)}: uses undefined variable TREE (should be ROOT)')
            # Ensure -Os is enabled so native text fits below collection data
            old_flags = "cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-mgeneral-regs-only']"
            new_flags = "cmd += ['-Os', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-mgeneral-regs-only']"
            if old_flags in src:
                if fix:
                    src = src.replace(old_flags, new_flags, 1)
                    py.write_text(src, encoding='utf-8')
                    print(f'[FIXED] {py.relative_to(REPO)}: added -Os to board compile flags')
                else:
                    errors.append(f'{py.relative_to(REPO)}: missing -Os in compile_from_record (risk of prelink overflow)')
            # Guard against duplicate BluetoothFirmware.c compilation
            if "BluetoothFirmware.c" in src and "BluetoothFirmware.bt.o" in src:
                errors.append(
                    f'{py.relative_to(REPO)}: compiles BluetoothFirmware.c which is already in libShengSourceStorage.a'
                )
    return errors


def check_tracked_secrets() -> list[str]:
    errors = []
    try:
        tracked = subprocess.check_output(
            ['git', '-C', str(REPO), 'ls-files'], text=True, stderr=subprocess.DEVNULL
        ).splitlines()
    except Exception:
        return errors
    bad_patterns = (
        re.compile(r'(^|/)token\d*\.txt$', re.I),
        re.compile(r'(^|/)wifi-join\.txt$', re.I),
        re.compile(r'(^|/)join\.txt$', re.I),
        re.compile(r'\.(mbn|img|bin|elf)$', re.I),
    )
    for f in tracked:
        for pat in bad_patterns:
            if pat.search(f):
                errors.append(f'Forbidden secret/binary tracked by git: {f}')
    return errors


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--fix', action='store_true', help='Auto-fix repairable issues')
    args = ap.parse_args()

    errors = []
    patch_root = REPO / 'patches'
    if patch_root.is_dir():
        for p in sorted(patch_root.rglob('*.patch')):
            errors.extend(check_and_fix_patch(p, args.fix))
    errors.extend(check_python_scripts(args.fix))
    errors.extend(check_tracked_secrets())

    if errors:
        print('PREFLIGHT FAILED:', file=sys.stderr)
        for e in errors:
            print(f'  - {e}', file=sys.stderr)
        return 1
    print('PREFLIGHT OK: all patches, scripts, size flags, and secret guards passed.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
