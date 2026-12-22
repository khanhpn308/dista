#!/usr/bin/env python3
"""Check C/C++ formatting with clang-format on first-party source trees only."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

CPP_EXTS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}
SKIP_DIRS = {
    "build",
    "build-asan",
    "build-release",
    ".cxx",
    "third_party",
    "_deps",
    "out",
}


def resolve_clang_format() -> str:
    exe = shutil.which("clang-format")
    if exe:
        return exe
    local = Path.home() / ".local/bin/clang-format"
    if local.is_file() and os.access(local, os.X_OK):
        return str(local)
    raise RuntimeError("clang-format executable not found")


def find_first_party_files(roots: list[Path]) -> list[Path]:
    found: list[Path] = []
    for root in roots:
        if not root.exists():
            continue
        for dirpath, dirnames, filenames in os.walk(root):
            dirnames[:] = [
                d
                for d in dirnames
                if d not in SKIP_DIRS and not d.startswith("cmake-build-")
            ]
            for name in sorted(filenames):
                p = Path(dirpath) / name
                if p.suffix.lower() in CPP_EXTS:
                    found.append(p)
    return sorted(found)


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: check_cpp_format.py <dir> [dir ...]", file=sys.stderr)
        return 2
    files = find_first_party_files([Path(a) for a in sys.argv[1:]])
    if not files:
        print("BLOCKED: no first-party C/C++ files found to check", file=sys.stderr)
        return 2
    exe = resolve_clang_format()
    proc = subprocess.run(
        [exe, "--dry-run", "--Werror", *(str(f) for f in files)], check=False
    )
    if proc.returncode == 0:
        print(f"FORMAT OK: {len(files)} C/C++ file(s) clean")
    return proc.returncode


if __name__ == "__main__":
    raise SystemExit(main())
