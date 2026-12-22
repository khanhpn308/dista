#!/usr/bin/env python3
"""Stage-aware deterministic verification runner for the Dista monorepo (Harness v0.2)."""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent

STAGE_REQUIRED_GATES: dict[str, tuple[str, ...]] = {
    "python": ("format_lint", "typecheck", "unit_test"),
    "native_host": ("format", "static_analysis", "host_test_asan", "math_equivalence"),
    "android": (
        "build",
        "android_lint",
        "kotlin_static",
        "jvm_test",
        "elf_16kb",
        "security",
    ),
}

NOOP_EXECUTABLES = {"true", "echo", ":", "printf", "exit"}
VERSION_RE = re.compile(r"\d+(?:\.\d+)+(?:[-.][A-Za-z0-9]+)*")


class Blocked(RuntimeError):
    """Required configuration, environment, or evidence precondition is missing."""


def _validate_argv_list(commands: object, label: str) -> list[list[str]]:
    if not isinstance(commands, list) or not commands:
        raise Blocked(f"{label}: at least one command argv array is required")
    for argv in commands:
        if (
            not isinstance(argv, list)
            or not argv
            or not all(
                isinstance(x, str) and x.strip() and "\x00" not in x for x in argv
            )
        ):
            raise Blocked(f"{label}: commands must be nonempty argv string arrays")
        if Path(argv[0]).name in NOOP_EXECUTABLES:
            raise Blocked(f"{label}: no-op executable rejected ({argv[0]})")
    return commands


def _validate_test_report_spec(spec: object, label: str) -> dict | None:
    if spec is None:
        return None
    if not isinstance(spec, dict):
        raise Blocked(f"{label}.test_report: must be an object")
    fmt = spec.get("format")
    if fmt not in ("junit_xml", "gtest_json"):
        raise Blocked(
            f"{label}.test_report.format: must be 'junit_xml' or 'gtest_json'"
        )
    glob_pat = spec.get("glob")
    if not isinstance(glob_pat, str) or not glob_pat.strip():
        raise Blocked(f"{label}.test_report.glob: nonempty path glob required")
    min_tests = spec.get("min_tests", 1)
    allow_skipped = spec.get("allow_skipped", 0)
    if type(min_tests) is not int or min_tests < 1:
        raise Blocked(f"{label}.test_report.min_tests: integer >= 1 required")
    if type(allow_skipped) is not int or allow_skipped < 0:
        raise Blocked(f"{label}.test_report.allow_skipped: integer >= 0 required")
    return {
        "format": fmt,
        "glob": glob_pat,
        "min_tests": min_tests,
        "allow_skipped": allow_skipped,
    }


def _normalize_gate_spec(raw: object, label: str) -> dict:
    if isinstance(raw, list):
        return {"commands": _validate_argv_list(raw, label), "test_report": None}
    if isinstance(raw, dict):
        return {
            "commands": _validate_argv_list(raw.get("commands"), label),
            "test_report": _validate_test_report_spec(raw.get("test_report"), label),
        }
    raise Blocked(f"{label}: gate must be an argv list or gate object")


def validate_profile(profile: dict) -> None:
    if not isinstance(profile, dict) or profile.get("schema_version") != 2:
        raise Blocked("profile.json must declare schema_version == 2")
    timeout = profile.get("timeout_seconds")
    if type(timeout) is not int or timeout < 1:
        raise Blocked("timeout_seconds must be a positive integer")

    tc = profile.get("toolchain")
    if not isinstance(tc, dict):
        raise Blocked("missing toolchain section")

    py_tc = tc.get("python")
    if not isinstance(py_tc, dict) or not isinstance(py_tc.get("min_version"), str):
        raise Blocked("toolchain.python.min_version required")

    nat_tc = tc.get("native")
    if not isinstance(nat_tc, dict):
        raise Blocked("missing toolchain.native section")
    for key in ("cpp_standard", "clang_format", "clang_tidy", "eigen", "gtest"):
        val = nat_tc.get(key)
        if not isinstance(val, str) or not val.strip() or val.startswith("REPLACE"):
            raise Blocked(f"toolchain.native.{key}: pinned string required")

    and_tc = tc.get("android")
    if not isinstance(and_tc, dict):
        raise Blocked("missing toolchain.android section")
    for key in ("jdk_major", "compile_sdk", "target_sdk", "min_sdk"):
        if type(and_tc.get(key)) is not int or and_tc[key] <= 0:
            raise Blocked(f"toolchain.android.{key}: positive integer required")
    if not and_tc["min_sdk"] <= and_tc["target_sdk"] <= and_tc["compile_sdk"]:
        raise Blocked("android min_sdk <= target_sdk <= compile_sdk required")
    if and_tc["min_sdk"] < 28:
        raise Blocked(
            "ADR-001 requires android min_sdk >= 28 for AAudio InputPreset::Unprocessed"
        )
    for key in (
        "platform_package",
        "build_tools",
        "ndk",
        "cmake",
        "agp",
        "gradle",
        "kotlin_mode",
        "compose_bom",
        "oboe",
        "detekt",
    ):
        val = and_tc.get(key)
        if not isinstance(val, str) or not val.strip() or val.startswith("REPLACE"):
            raise Blocked(f"toolchain.android.{key}: real pinned version required")
    for key in ("build_tools", "ndk", "cmake", "agp", "gradle", "oboe"):
        if not VERSION_RE.fullmatch(and_tc[key]):
            raise Blocked(
                f"toolchain.android.{key}: invalid version syntax ({and_tc[key]})"
            )
    if and_tc["kotlin_mode"] != "built-in":
        raise Blocked("toolchain.android.kotlin_mode must be 'built-in' for AGP 9.x")
    abis = and_tc.get("abis")
    if (
        not isinstance(abis, list)
        or "arm64-v8a" not in abis
        or not all(abi in ("arm64-v8a", "x86_64") for abi in abis)
    ):
        raise Blocked(
            "toolchain.android.abis must include 'arm64-v8a' (optional 'x86_64' for emulator)"
        )

    stages = profile.get("stages")
    if not isinstance(stages, dict):
        raise Blocked("missing stages section")
    for stage_name, required_gates in STAGE_REQUIRED_GATES.items():
        stage = stages.get(stage_name)
        if not isinstance(stage, dict) or not isinstance(stage.get("enabled"), bool):
            raise Blocked(f"stages.{stage_name}.enabled boolean required")
        gates = stage.get("gates")
        if not isinstance(gates, dict):
            raise Blocked(f"stages.{stage_name}.gates object required")
        if stage["enabled"]:
            for gate_name in required_gates:
                if gate_name not in gates:
                    raise Blocked(
                        f"stages.{stage_name}.gates.{gate_name}: missing required gate"
                    )
                _normalize_gate_spec(gates[gate_name], f"{stage_name}.{gate_name}")


def load_profile(root: Path = ROOT) -> dict:
    p = root / "harness/profile.json"
    try:
        profile = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise Blocked(f"cannot read harness/profile.json: {exc}") from exc
    validate_profile(profile)
    return profile


def sdk_packages(profile: dict) -> list[str]:
    and_tc = profile["toolchain"]["android"]
    return [
        and_tc["platform_package"],
        f"build-tools;{and_tc['build_tools']}",
        f"ndk;{and_tc['ndk']}",
        f"cmake;{and_tc['cmake']}",
        "platform-tools",
    ]


def capture(argv: list[str], root: Path, timeout: int = 120) -> str:
    try:
        return subprocess.run(
            argv,
            cwd=root,
            check=True,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError) as exc:
        raise Blocked(f"command unavailable/failed: {argv[0]} ({exc})") from exc


def _resolve_executable(name: str) -> str:
    found = shutil.which(name)
    if found:
        return found
    local_bin = Path.home() / ".local/bin" / name
    if local_bin.is_file() and os.access(local_bin, os.X_OK):
        return str(local_bin)
    raise Blocked(f"required executable not found in PATH: {name}")


def _check_python_env(profile: dict, root: Path) -> None:
    min_ver = tuple(
        int(p) for p in profile["toolchain"]["python"]["min_version"].split(".")
    )
    py_ver = sys.version_info[: len(min_ver)]
    if py_ver < min_ver:
        raise Blocked(f"Python {py_ver} < required {min_ver}")
    print(f"PYTHON OK: {sys.version.split()[0]}")
    for tool in ("ruff", "mypy", "pytest"):
        exe = _resolve_executable(tool)
        ver = capture([exe, "--version"], root).splitlines()[0]
        print(f"FOUND {tool}: {ver}")


def _check_native_env(profile: dict, root: Path) -> None:
    nat_tc = profile["toolchain"]["native"]
    cxx = shutil.which("g++") or shutil.which("clang++")
    if not cxx:
        raise Blocked("missing Linux host C++ compiler (g++ or clang++)")
    print(f"FOUND C++ compiler: {capture([cxx, '--version'], root).splitlines()[0]}")
    for tool in ("cmake", "ninja"):
        exe = _resolve_executable(tool)
        print(f"FOUND {tool}: {capture([exe, '--version'], root).splitlines()[0]}")
    for tool, key in (("clang-format", "clang_format"), ("clang-tidy", "clang_tidy")):
        exe = _resolve_executable(tool)
        out = capture([exe, "--version"], root)
        if nat_tc[key] not in out:
            raise Blocked(
                f"{tool} version mismatch (expected {nat_tc[key]}, got: {out.splitlines()[0]})"
            )
        print(f"FOUND {tool}: {nat_tc[key]}")


def _check_android_sdk_env(
    profile: dict, root: Path, check_project_files: bool
) -> None:
    and_tc = profile["toolchain"]["android"]
    java_home = os.environ.get("JAVA_HOME")
    java = (
        str(Path(java_home) / "bin/java") if java_home else _resolve_executable("java")
    )
    java_out = capture([java, "-version"], root)
    match = re.search(r'version "(\d+)', java_out)
    if not match or int(match.group(1)) != and_tc["jdk_major"]:
        raise Blocked(f"JDK major mismatch (expected {and_tc['jdk_major']})")
    print(f"FOUND JDK: {java_out.splitlines()[0]}")

    sdk = (
        os.environ.get("ANDROID_HOME")
        or os.environ.get("ANDROID_SDK_ROOT")
        or str(Path.home() / "Android/Sdk")
    )
    if (
        os.environ.get("ANDROID_HOME")
        and os.environ.get("ANDROID_SDK_ROOT")
        and Path(os.environ["ANDROID_HOME"]).resolve()
        != Path(os.environ["ANDROID_SDK_ROOT"]).resolve()
    ):
        raise Blocked("ANDROID_HOME and ANDROID_SDK_ROOT disagree")
    sdk_path = Path(sdk)
    if str(sdk_path).startswith("/mnt/"):
        raise Blocked(
            f"Android SDK must reside on native Linux filesystem, not Windows mount ({sdk_path})"
        )
    if not sdk_path.is_dir():
        raise Blocked(f"Linux Android SDK directory not found: {sdk_path}")

    for pkg in sdk_packages(profile):
        pkg_path = sdk_path.joinpath(*pkg.split(";"))
        if not pkg_path.is_dir():
            raise Blocked(f"missing Android SDK package: {pkg} (at {pkg_path})")
        if pkg != "platform-tools" and not (pkg_path / "source.properties").is_file():
            raise Blocked(f"missing source.properties for SDK package: {pkg}")
        print(f"FOUND SDK {pkg}")

    cmake_bin = sdk_path / "cmake" / and_tc["cmake"] / "bin/cmake"
    ninja_bin = sdk_path / "cmake" / and_tc["cmake"] / "bin/ninja"
    adb_bin = sdk_path / "platform-tools/adb"
    zipalign_bin = sdk_path / "build-tools" / and_tc["build_tools"] / "zipalign"
    objdump_bin = (
        sdk_path
        / "ndk"
        / and_tc["ndk"]
        / "toolchains/llvm/prebuilt/linux-x86_64/bin/llvm-objdump"
    )
    for label, binary in (
        ("SDK cmake", cmake_bin),
        ("SDK ninja", ninja_bin),
        ("adb", adb_bin),
        ("zipalign", zipalign_bin),
        ("NDK llvm-objdump", objdump_bin),
    ):
        if not binary.is_file() or not os.access(binary, os.X_OK):
            raise Blocked(f"missing executable {label}: {binary}")
    print(
        f"FOUND SDK cmake: {capture([str(cmake_bin), '--version'], root).splitlines()[0]}"
    )
    print(
        f"FOUND SDK ninja: {capture([str(ninja_bin), '--version'], root).splitlines()[0]}"
    )
    print(f"FOUND adb: {capture([str(adb_bin), 'version'], root).splitlines()[0]}")

    if not check_project_files:
        return

    android_dir = root / "android"
    wrapper_props = android_dir / "gradle/wrapper/gradle-wrapper.properties"
    try:
        props = wrapper_props.read_text(encoding="utf-8")
    except OSError as exc:
        raise Blocked(f"missing Gradle wrapper properties: {exc}") from exc
    if not re.search(
        r"^distributionSha256Sum=[0-9a-fA-F]{64}\s*$", props, re.MULTILINE
    ):
        raise Blocked("Gradle wrapper distributionSha256Sum must be pinned")
    if not re.search(
        r"^distributionUrl=.*gradle-"
        + re.escape(and_tc["gradle"])
        + r"-(?:bin|all)\.zip\s*$",
        props,
        re.MULTILINE,
    ):
        raise Blocked(
            f"Gradle wrapper version differs from profile ({and_tc['gradle']})"
        )

    gradlew = android_dir / "gradlew"
    gradle_out = capture([str(gradlew), "--version"], android_dir, timeout=300)
    if not re.search(
        r"^Gradle " + re.escape(and_tc["gradle"]) + r"\s*$", gradle_out, re.MULTILINE
    ):
        raise Blocked(
            f"observed Gradle version differs from profile ({and_tc['gradle']})"
        )
    print(f"FOUND Gradle Wrapper: {and_tc['gradle']}")

    catalog = android_dir / "gradle/libs.versions.toml"
    if not catalog.is_file():
        raise Blocked(f"missing version catalog: {catalog}")
    toml_text = catalog.read_text(encoding="utf-8")
    for name, expected in (
        ("agp", and_tc["agp"]),
        ("oboe", and_tc["oboe"]),
        ("compose-bom", and_tc["compose_bom"]),
    ):
        if expected not in toml_text:
            raise Blocked(
                f"config drift: expected {name} version '{expected}' not found in android/gradle/libs.versions.toml"
            )
    print(
        "CATALOG CHECK OK: android/gradle/libs.versions.toml matches pinned profile versions"
    )


def doctor(profile: dict, root: Path = ROOT, check_all_env: bool = False) -> None:
    stages = profile["stages"]
    if check_all_env or stages["python"]["enabled"]:
        _check_python_env(profile, root)
    if check_all_env or stages["native_host"]["enabled"]:
        _check_native_env(profile, root)
    if check_all_env or stages["android"]["enabled"]:
        _check_android_sdk_env(
            profile, root, check_project_files=stages["android"]["enabled"]
        )
    if not check_all_env and not any(s["enabled"] for s in stages.values()):
        print(
            "NOTE: No stages are enabled yet in harness/profile.json. Use `doctor --env` to verify installed toolchains."
        )
        raise Blocked("no enabled stages in harness/profile.json")
    print("DOCTOR PASS")


def parse_junit_xml(path: Path) -> dict[str, int]:
    tree = ET.parse(path)
    elem = tree.getroot()
    suites = [elem] if elem.tag == "testsuite" else list(elem.findall(".//testsuite"))
    if not suites:
        raise Blocked(f"malformed JUnit XML (no <testsuite>): {path}")
    totals = {"tests": 0, "failures": 0, "errors": 0, "skipped": 0}
    for suite in suites:
        totals["tests"] += int(suite.attrib.get("tests", 0))
        totals["failures"] += int(suite.attrib.get("failures", 0))
        totals["errors"] += int(suite.attrib.get("errors", 0))
        totals["skipped"] += int(
            suite.attrib.get("skipped", suite.attrib.get("disabled", 0))
        )
    return totals


def parse_gtest_json(path: Path) -> dict[str, int]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "tests" not in data:
        raise Blocked(f"malformed GoogleTest JSON: {path}")
    return {
        "tests": int(data.get("tests", 0)),
        "failures": int(data.get("failures", 0)),
        "errors": int(data.get("errors", 0)),
        "skipped": int(data.get("disabled", 0)) + int(data.get("skipped", 0)),
    }


def evaluate_test_report(
    spec: dict, root: Path, started_wall: float
) -> tuple[str, dict[str, int | list[str] | str]]:
    matched = sorted(p for p in root.glob(spec["glob"]) if p.is_file())
    fresh = [p for p in matched if p.stat().st_mtime >= started_wall - 1.0]
    if not fresh:
        return (
            "BLOCKED",
            {
                "reason": f"no fresh test report matching '{spec['glob']}' produced during this run",
                "files": [],
            },
        )
    agg = {"tests": 0, "failures": 0, "errors": 0, "skipped": 0}
    parser = parse_junit_xml if spec["format"] == "junit_xml" else parse_gtest_json
    try:
        for report_file in fresh:
            counts = parser(report_file)
            for k in agg:
                agg[k] += counts[k]
    except (ET.ParseError, ValueError, OSError, Blocked) as exc:
        return (
            "BLOCKED",
            {
                "reason": f"failed to parse test report: {exc}",
                "files": [str(p) for p in fresh],
            },
        )

    executed = agg["tests"] - agg["skipped"]
    summary: dict[str, int | list[str] | str] = {
        **agg,
        "executed": executed,
        "files": [p.relative_to(root).as_posix() for p in fresh],
    }
    if agg["failures"] > 0 or agg["errors"] > 0:
        summary["reason"] = "test failures or errors recorded in report"
        return ("FAIL", summary)
    if executed < spec["min_tests"]:
        summary["reason"] = (
            f"executed test count ({executed}) < required min_tests ({spec['min_tests']})"
        )
        return ("BLOCKED", summary)
    if agg["skipped"] > spec["allow_skipped"]:
        summary["reason"] = (
            f"skipped tests ({agg['skipped']}) > allow_skipped ({spec['allow_skipped']})"
        )
        return ("BLOCKED", summary)
    return ("PASS", summary)


def git_state(root: Path) -> dict:
    sha = capture(["git", "rev-parse", "HEAD"], root)
    state = capture(["git", "status", "--porcelain"], root)
    return {"sha": sha, "dirty": bool(state), "porcelain": state}


def resolve_execution_plan(profile: dict, target: str) -> list[tuple[str, str, dict]]:
    stages = profile["stages"]
    plan: list[tuple[str, str, dict]] = []
    if target == "ci":
        enabled_stages = [
            name for name in STAGE_REQUIRED_GATES if stages[name]["enabled"]
        ]
        if not enabled_stages:
            raise Blocked("no stages are enabled in harness/profile.json")
        for stage_name in enabled_stages:
            for gate_name in STAGE_REQUIRED_GATES[stage_name]:
                spec = _normalize_gate_spec(
                    stages[stage_name]["gates"][gate_name], f"{stage_name}.{gate_name}"
                )
                plan.append((stage_name, gate_name, spec))
        return plan

    if target in STAGE_REQUIRED_GATES:
        stage = stages[target]
        if not stage["enabled"]:
            raise Blocked(
                f"stage '{target}' is currently disabled in harness/profile.json"
            )
        for gate_name in STAGE_REQUIRED_GATES[target]:
            spec = _normalize_gate_spec(
                stage["gates"][gate_name], f"{target}.{gate_name}"
            )
            plan.append((target, gate_name, spec))
        return plan

    if target == "instrumented":
        opt = (profile.get("optional_gates") or {}).get("instrumented")
        if not opt:
            raise Blocked("optional_gates.instrumented is not configured")
        spec = _normalize_gate_spec(opt, "optional_gates.instrumented")
        plan.append(("android", "instrumented", spec))
        return plan

    raise Blocked(f"unknown target: {target}")


def run_target(profile: dict, target: str, root: Path = ROOT) -> int:
    plan = resolve_execution_plan(profile, target)
    initial = git_state(root)
    run_id = (
        dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        + "-"
        + uuid.uuid4().hex[:8]
    )
    out = root / "harness/out" / run_id
    out.mkdir(parents=True)

    result: dict[str, Any] = {
        "schema_version": 2,
        "run_id": run_id,
        "target": target,
        "started_at": dt.datetime.now(dt.timezone.utc).isoformat(),
        "initial_git": initial,
        "profile_sha256": hashlib.sha256(
            (root / "harness/profile.json").read_bytes()
        ).hexdigest(),
        "gates": [],
        "status": "BLOCKED",
    }

    def save() -> None:
        (out / "result.json").write_text(
            json.dumps(result, indent=2) + "\n", encoding="utf-8"
        )

    save()
    failure = False
    blocked = False

    for stage_name, gate_name, spec in plan:
        gate_wall_start = time.time()
        gate_entry: dict = {
            "stage": stage_name,
            "gate": gate_name,
            "commands": [],
            "test_summary": None,
            "status": "PASS",
        }
        for index, argv in enumerate(spec["commands"], 1):
            log = out / f"{stage_name}-{gate_name}-{index}.log"
            cmd_entry: dict = {
                "argv": argv,
                "log": log.name,
                "status": "BLOCKED",
                "exit_code": None,
            }
            print(
                f"RUN {stage_name}.{gate_name} [{index}]; log: {log.relative_to(root)}",
                flush=True,
            )
            start_mono = time.monotonic()
            with log.open("wb") as stream:
                try:
                    completed = subprocess.run(
                        argv,
                        cwd=root,
                        stdout=stream,
                        stderr=subprocess.STDOUT,
                        timeout=profile["timeout_seconds"],
                        check=False,
                    )
                    cmd_entry["exit_code"] = completed.returncode
                    cmd_entry["status"] = (
                        "PASS" if completed.returncode == 0 else "FAIL"
                    )
                except (OSError, subprocess.TimeoutExpired) as exc:
                    stream.write(f"\nBLOCKED: {exc}\n".encode())
            cmd_entry["duration_seconds"] = round(time.monotonic() - start_mono, 3)
            gate_entry["commands"].append(cmd_entry)
            if cmd_entry["status"] == "FAIL":
                gate_entry["status"] = "FAIL"
                failure = True
            elif cmd_entry["status"] == "BLOCKED":
                if gate_entry["status"] != "FAIL":
                    gate_entry["status"] = "BLOCKED"
                blocked = True
            save()

        if spec["test_report"] and gate_entry["status"] == "PASS":
            rep_status, rep_summary = evaluate_test_report(
                spec["test_report"], root, gate_wall_start
            )
            gate_entry["test_summary"] = rep_summary
            if rep_status == "FAIL":
                gate_entry["status"] = "FAIL"
                failure = True
            elif rep_status == "BLOCKED":
                gate_entry["status"] = "BLOCKED"
                blocked = True

        result["gates"].append(gate_entry)
        save()

    try:
        final = git_state(root)
        result["final_git"] = final
        if initial["sha"] != final["sha"] or initial["dirty"] or final["dirty"]:
            blocked = True
            result["git_warning"] = (
                "Clean, unchanged git HEAD required for final PASS evidence."
            )
    except Blocked as exc:
        blocked = True
        result["git_warning"] = str(exc)

    result["status"] = "FAIL" if failure else "BLOCKED" if blocked else "PASS"
    result["finished_at"] = dt.datetime.now(dt.timezone.utc).isoformat()
    save()
    print(f"{result['status']}: {out.relative_to(root) / 'result.json'}")
    return 1 if failure else 2 if blocked else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    doc = sub.add_parser(
        "doctor", help="Verify active stage toolchains (or all with --env)"
    )
    doc.add_argument(
        "--env",
        action="store_true",
        help="Verify all installed Linux toolchains even before stages are enabled",
    )
    sub.add_parser("sdk-packages", help="Print required Android SDK package IDs")
    run = sub.add_parser(
        "run", help="Execute quality gates for a stage or full enabled CI"
    )
    run.add_argument(
        "target", choices=("ci", *STAGE_REQUIRED_GATES.keys(), "instrumented")
    )
    args = parser.parse_args()
    try:
        profile = load_profile()
        if args.action == "doctor":
            doctor(profile, check_all_env=args.env)
            return 0
        if args.action == "sdk-packages":
            print("\n".join(sdk_packages(profile)))
            return 0
        return run_target(profile, args.target)
    except Blocked as exc:
        print(f"BLOCKED: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
