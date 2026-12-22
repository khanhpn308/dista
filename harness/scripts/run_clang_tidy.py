#!/usr/bin/env python3
"""Run clang-tidy strictly on first-party translation units from a CMake compile_commands.json."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

FIRST_PARTY_PREFIXES = ("native-core/", "android/app/src/main/cpp/")
SKIP_SEGMENTS = ("/third_party/", "/_deps/", "/build", "/.cxx/")


def resolve_clang_tidy() -> str:
    exe = shutil.which("clang-tidy")
    if exe:
        return exe
    local = Path.home() / ".local/bin/clang-tidy"
    if local.is_file() and os.access(local, os.X_OK):
        return str(local)
    raise RuntimeError("clang-tidy executable not found")


def main() -> int:
    if len(sys.argv) != 2:
        print(
            "Usage: run_clang_tidy.py <path/to/compile_commands.json>", file=sys.stderr
        )
        return 2
    db_path = Path(sys.argv[1]).resolve()
    if not db_path.is_file():
        print(f"BLOCKED: compile database not found: {db_path}", file=sys.stderr)
        return 2

    repo_root = Path(__file__).resolve().parents[2]
    entries = json.loads(db_path.read_text(encoding="utf-8"))
    units: list[Path] = []
    seen: set[Path] = set()
    for entry in entries:
        src = Path(entry["file"])
        if not src.is_absolute():
            src = (Path(entry["directory"]) / src).resolve()
        else:
            src = src.resolve()
        try:
            rel = src.relative_to(repo_root).as_posix()
        except ValueError:
            continue
        if not rel.startswith(FIRST_PARTY_PREFIXES):
            continue
        if any(seg in f"/{rel}" for seg in SKIP_SEGMENTS):
            continue
        if src.is_file() and src not in seen:
            seen.add(src)
            units.append(src)

    if not units:
        print(
            "BLOCKED: zero first-party translation units found in compile_commands.json",
            file=sys.stderr,
        )
        return 2

    exe = resolve_clang_tidy()
    rc = 0
    for unit in sorted(units):
        print(f"CLANG-TIDY: {unit.relative_to(repo_root)}", flush=True)
        proc = subprocess.run(
            [exe, "-p", str(db_path.parent), str(unit)], cwd=repo_root, check=False
        )
        if proc.returncode != 0:
            rc = 1
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
