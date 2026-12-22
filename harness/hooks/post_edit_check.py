#!/usr/bin/env python3
"""Antigravity PostToolUse guard checking RT audio invariants, native-core boundary, and Python lint."""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

CPP_EXTS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}

RT_FORBIDDEN: list[tuple[re.Pattern[str], str]] = [
    (
        re.compile(r"\b(?:malloc|calloc|realloc|free)\s*\("),
        "heap alloc/free (malloc/free)",
    ),
    (
        re.compile(r"\b(?:new|delete)\b"),
        "C++ heap allocation/deallocation (new/delete)",
    ),
    (
        re.compile(
            r"\bstd::(?:mutex|recursive_mutex|shared_mutex|lock_guard|unique_lock|scoped_lock|condition_variable)\b"
        ),
        "blocking mutex/lock",
    ),
    (re.compile(r"\bpthread_mutex_"), "blocking pthread_mutex"),
    (
        re.compile(r"\b__android_log_(?:print|vprint|write)\b"),
        "Android logging on RT path",
    ),
    (
        re.compile(
            r"\b(?:std::cout|std::cerr|printf|fprintf|fopen|std::ifstream|std::ofstream)\b"
        ),
        "I/O or stdout/stderr call on RT path",
    ),
    (re.compile(r"\bJNIEnv\b"), "JNI call/pointer on RT path"),
    (
        re.compile(r"\b(?:usleep|nanosleep|sleep_for|sleep_until)\s*\("),
        "blocking sleep call on RT path",
    ),
]

ANDROID_INCLUDE_RE = re.compile(
    r'^\s*#\s*include\s*[<"](?:android/|jni\.h|oboe/)', re.MULTILINE
)
BLOCK_COMMENT_RE = re.compile(r"/\*.*?\*/", re.DOTALL)


def strip_block_comments_preserve_lines(text: str) -> str:
    return BLOCK_COMMENT_RE.sub(lambda m: "\n" * m.group(0).count("\n"), text)


def check_file(path: Path, repo_root: Path) -> list[str]:
    warnings: list[str] = []
    if not path.is_file():
        return warnings
    try:
        rel = path.resolve().relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        return warnings

    suffix = path.suffix.lower()
    if suffix in CPP_EXTS:
        text = path.read_text(encoding="utf-8", errors="replace")
        # 1. Strict native-core boundary check
        if rel.startswith("native-core/"):
            for match in ANDROID_INCLUDE_RE.finditer(text):
                line_no = text[: match.start()].count("\n") + 1
                warnings.append(
                    f"[BOUNDARY] {rel}:{line_no}: native-core/ must have ZERO Android/JNI/Oboe includes ({match.group(0).strip()})."
                )
        # 2. RT audio forbidden-operation scan
        is_rt_path = (
            "/audio/" in f"/{rel}"
            or "/sonar/" in f"/{rel}"
            or "oboe" in path.name.lower()
            or "@dista-rt-critical" in text
        )
        if is_rt_path and not rel.startswith("harness/tests/"):
            cleaned = strip_block_comments_preserve_lines(text)
            for idx, raw_line in enumerate(cleaned.splitlines(), 1):
                if "@dista-non-rt" in raw_line:
                    continue
                code_part = raw_line.split("//", 1)[0]
                if not code_part.strip():
                    continue
                for pattern, label in RT_FORBIDDEN:
                    if pattern.search(code_part):
                        warnings.append(
                            f"[RT-GUARD] {rel}:{idx}: potential forbidden {label} in RT-critical file. "
                            "Move off RT path or mark setup-only line with `// @dista-non-rt`."
                        )
                        break

    elif suffix == ".py" and rel.startswith(("research/", "harness/")):
        ruff = shutil.which("ruff")
        if ruff:
            proc = subprocess.run(
                [ruff, "check", "--output-format", "concise", str(path)],
                cwd=repo_root,
                capture_output=True,
                text=True,
                timeout=5,
                check=False,
            )
            if proc.returncode != 0:
                lines = [
                    ln for ln in (proc.stdout + proc.stderr).splitlines() if ln.strip()
                ][:8]
                warnings.append(f"[RUFF] {rel} has lint issues:\n" + "\n".join(lines))

    return warnings


def main() -> int:
    try:
        payload = json.load(sys.stdin)
    except (ValueError, OSError):
        print("{}")
        return 0
    if payload.get("error"):
        print("{}")
        return 0
    tool_call = payload.get("toolCall") or {}
    args = tool_call.get("args") or {}
    raw_path = args.get("Path") or args.get("path") or ""
    if not isinstance(raw_path, str) or not raw_path.strip():
        print("{}")
        return 0

    repo_root = Path(__file__).resolve().parents[2]
    warnings = check_file(Path(raw_path), repo_root)
    if not warnings:
        print("{}")
        return 0

    msg = (
        f"Edit applied to {raw_path}.\n\n"
        "[DISTA POST-EDIT GUARD — ACTION REQUIRED]\n"
        + "\n".join(f"- {w}" for w in warnings)
    )
    print(json.dumps({"overwriteResult": msg}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
