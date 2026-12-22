#!/usr/bin/env python3
"""Antigravity PreToolUse guard blocking destructive Git/shell commands."""

from __future__ import annotations

import json
import re
import sys

DENY_PATTERNS: list[tuple[re.Pattern[str], str]] = [
    (
        re.compile(
            r"\bgit\s+push\b[^\n;&|]*(?:\s--force\b|\s-f\b|\s--force-with-lease\b)"
        ),
        "Force-pushing is forbidden by Dista governance (00-core-governance).",
    ),
    (
        re.compile(r"\bgit\s+reset\s+--hard\b"),
        "Destructive `git reset --hard` is forbidden; preserve working changes or ask the owner.",
    ),
    (
        re.compile(r"\bgit\s+clean\b[^\n;&|]*-[a-zA-Z]*f[a-zA-Z]*d"),
        "Destructive `git clean -fd` is forbidden; remove specific unintended files explicitly.",
    ),
    (
        re.compile(
            r"\bgit\s+push\b[^\n;&|]*\s(?:origin|upstream)\s+(?:HEAD:)?(?:main|master)\b"
        ),
        "Direct push to remote main/master is forbidden; push a feature branch and open a PR.",
    ),
    (
        re.compile(
            r"\brm\s+-[a-zA-Z]*r[a-zA-Z]*f[a-zA-Z]*\s+(?:/|~|\$HOME|\.\.)(?:\s|$)"
        ),
        "Recursive deletion outside the workspace is forbidden.",
    ),
    (
        re.compile(r"\bgh\s+pr\s+(?:merge|review\s+--approve)\b"),
        "Agents must never auto-approve or auto-merge pull requests (solo owner authority).",
    ),
]

ASK_PATTERNS: list[tuple[re.Pattern[str], str]] = [
    (
        re.compile(r"\bgit\s+branch\s+-D\b"),
        "Force-deleting a Git branch requires explicit owner confirmation.",
    ),
    (
        re.compile(r"\bgit\s+push\b"),
        "Pushing commits to a remote repository requires owner confirmation.",
    ),
]


def evaluate_command(command: str) -> dict[str, str]:
    for pattern, reason in DENY_PATTERNS:
        if pattern.search(command):
            return {"decision": "deny", "reason": f"[Dista Guard] {reason}"}
    for pattern, reason in ASK_PATTERNS:
        if pattern.search(command):
            return {"decision": "ask", "reason": f"[Dista Guard] {reason}"}
    return {"decision": "allow"}


def main() -> int:
    try:
        payload = json.load(sys.stdin)
    except (ValueError, OSError):
        print("{}")
        return 0
    tool_call = payload.get("toolCall") or {}
    args = tool_call.get("args") or {}
    command = args.get("CommandLine") or ""
    if not isinstance(command, str) or not command.strip():
        print("{}")
        return 0
    print(json.dumps(evaluate_command(command)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
