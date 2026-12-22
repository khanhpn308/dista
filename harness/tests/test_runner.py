"""Unit tests for Dista stage-aware harness runner v0.2."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

SPEC = importlib.util.spec_from_file_location(
    "runner", Path(__file__).resolve().parents[1] / "runner.py"
)
assert SPEC is not None and SPEC.loader is not None
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


def make_profile(*, enable_python: bool = True, enable_native: bool = False) -> dict:
    ok_cmd = [sys.executable, "-c", "raise SystemExit(0)"]
    return {
        "schema_version": 2,
        "timeout_seconds": 5,
        "toolchain": {
            "python": {"min_version": "3.12"},
            "native": {
                "cpp_standard": "c++17",
                "clang_format": "23.1.8",
                "clang_tidy": "23.1.8",
                "eigen": "5.0.1",
                "gtest": "1.18.0",
            },
            "android": {
                "jdk_major": 21,
                "compile_sdk": 37,
                "target_sdk": 37,
                "min_sdk": 28,
                "platform_package": "platforms;android-37.0",
                "build_tools": "36.0.0",
                "ndk": "29.0.14206865",
                "cmake": "3.31.6",
                "agp": "9.5.0",
                "gradle": "9.6.0",
                "kotlin_mode": "built-in",
                "compose_bom": "2026.12.00",
                "oboe": "1.11.2",
                "detekt": "2.0.0",
                "abis": ["arm64-v8a"],
            },
        },
        "stages": {
            "python": {
                "enabled": enable_python,
                "gates": {
                    "format_lint": {"commands": [ok_cmd]},
                    "typecheck": {"commands": [ok_cmd]},
                    "unit_test": {"commands": [ok_cmd]},
                },
            },
            "native_host": {
                "enabled": enable_native,
                "gates": {
                    "format": {"commands": [ok_cmd]},
                    "static_analysis": {"commands": [ok_cmd]},
                    "host_test_asan": {"commands": [ok_cmd]},
                    "math_equivalence": {"commands": [ok_cmd]},
                },
            },
            "android": {
                "enabled": False,
                "gates": {
                    "build": {"commands": [ok_cmd]},
                    "android_lint": {"commands": [ok_cmd]},
                    "kotlin_static": {"commands": [ok_cmd]},
                    "jvm_test": {"commands": [ok_cmd]},
                    "elf_16kb": {"commands": [ok_cmd]},
                    "security": {"commands": [ok_cmd]},
                },
            },
        },
    }


class RunnerValidationTests(unittest.TestCase):
    def test_valid_profile(self) -> None:
        runner.validate_profile(make_profile())

    def test_rejects_old_schema(self) -> None:
        p = make_profile()
        p["schema_version"] = 1
        with self.assertRaises(runner.Blocked):
            runner.validate_profile(p)

    def test_rejects_min_sdk_below_28(self) -> None:
        p = make_profile()
        p["toolchain"]["android"]["min_sdk"] = 24
        with self.assertRaises(runner.Blocked):
            runner.validate_profile(p)

    def test_rejects_missing_arm64(self) -> None:
        p = make_profile()
        p["toolchain"]["android"]["abis"] = ["x86_64"]
        with self.assertRaises(runner.Blocked):
            runner.validate_profile(p)

    def test_rejects_noop_command(self) -> None:
        p = make_profile()
        p["stages"]["python"]["gates"]["format_lint"] = {
            "commands": [["echo", "green"]]
        }
        with self.assertRaises(runner.Blocked):
            runner.validate_profile(p)

    def test_rejects_shell_string(self) -> None:
        p = make_profile()
        p["stages"]["python"]["gates"]["format_lint"] = {
            "commands": ["ruff check research"]
        }
        with self.assertRaises(runner.Blocked):
            runner.validate_profile(p)

    def test_rejects_missing_required_gate_when_enabled(self) -> None:
        p = make_profile()
        del p["stages"]["python"]["gates"]["typecheck"]
        with self.assertRaises(runner.Blocked):
            runner.validate_profile(p)

    def test_sdk_packages_uses_platform_package(self) -> None:
        pkgs = runner.sdk_packages(make_profile())
        self.assertIn("platforms;android-37.0", pkgs)
        self.assertIn("ndk;29.0.14206865", pkgs)
        self.assertIn("cmake;3.31.6", pkgs)

    def test_disabled_stage_blocks(self) -> None:
        p = make_profile(enable_python=False)
        with self.assertRaises(runner.Blocked):
            runner.resolve_execution_plan(p, "python")
        with self.assertRaises(runner.Blocked):
            runner.resolve_execution_plan(p, "ci")


class RunnerExecutionAndReportTests(unittest.TestCase):
    def _run_fixture(
        self,
        profile: dict,
        target: str = "python",
        *,
        dirty: bool = False,
        pre_setup=None,
    ) -> tuple[int, dict]:
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "harness").mkdir()
            (root / "harness/profile.json").write_text(
                json.dumps(profile), encoding="utf-8"
            )
            (root / ".gitignore").write_text("harness/out/\n", encoding="utf-8")
            if pre_setup:
                pre_setup(root)

            def git(*args: str) -> None:
                subprocess.run(
                    ["git", *args],
                    cwd=root,
                    check=True,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )

            git("init")
            git("add", ".")
            git(
                "-c",
                "user.email=test@dista.invalid",
                "-c",
                "user.name=Dista Test",
                "commit",
                "-m",
                "fixture",
            )
            if dirty:
                (root / "dirty.txt").write_text("untracked", encoding="utf-8")
            code = runner.run_target(profile, target, root)
            res_path = next((root / "harness/out").glob("*/result.json"))
            return code, json.loads(res_path.read_text(encoding="utf-8"))

    def test_clean_pass(self) -> None:
        code, res = self._run_fixture(make_profile())
        self.assertEqual(code, 0)
        self.assertEqual(res["status"], "PASS")

    def test_dirty_tree_blocks(self) -> None:
        code, res = self._run_fixture(make_profile(), dirty=True)
        self.assertEqual(code, 2)
        self.assertEqual(res["status"], "BLOCKED")

    def test_command_failure_fails(self) -> None:
        p = make_profile()
        p["stages"]["python"]["gates"]["typecheck"] = {
            "commands": [[sys.executable, "-c", "raise SystemExit(3)"]]
        }
        code, res = self._run_fixture(p)
        self.assertEqual(code, 1)
        self.assertEqual(res["status"], "FAIL")

    def test_timeout_blocks(self) -> None:
        p = make_profile()
        p["timeout_seconds"] = 1
        p["stages"]["python"]["gates"]["format_lint"] = {
            "commands": [[sys.executable, "-c", "import time; time.sleep(3)"]]
        }
        code, res = self._run_fixture(p)
        self.assertEqual(code, 2)
        self.assertEqual(res["status"], "BLOCKED")

    def test_junit_xml_nonzero_passes(self) -> None:
        writer = (
            "from pathlib import Path; "
            "Path('harness/out/r.xml').write_text("
            '\'<testsuite tests="4" failures="0" errors="0" skipped="0"/>\')'
        )
        p = make_profile()
        p["stages"]["python"]["gates"]["unit_test"] = {
            "commands": [[sys.executable, "-c", writer]],
            "test_report": {
                "format": "junit_xml",
                "glob": "harness/out/r.xml",
                "min_tests": 1,
                "allow_skipped": 0,
            },
        }
        code, res = self._run_fixture(p)
        self.assertEqual(code, 0)
        unit_gate = next(g for g in res["gates"] if g["gate"] == "unit_test")
        self.assertEqual(unit_gate["test_summary"]["executed"], 4)

    def test_junit_xml_zero_tests_blocks(self) -> None:
        writer = (
            "from pathlib import Path; "
            "Path('harness/out/r.xml').write_text("
            '\'<testsuite tests="0" failures="0" errors="0" skipped="0"/>\')'
        )
        p = make_profile()
        p["stages"]["python"]["gates"]["unit_test"] = {
            "commands": [[sys.executable, "-c", writer]],
            "test_report": {
                "format": "junit_xml",
                "glob": "harness/out/r.xml",
                "min_tests": 1,
                "allow_skipped": 0,
            },
        }
        code, res = self._run_fixture(p)
        self.assertEqual(code, 2)
        self.assertEqual(res["status"], "BLOCKED")

    def test_junit_xml_unauthorized_skip_blocks(self) -> None:
        writer = (
            "from pathlib import Path; "
            "Path('harness/out/r.xml').write_text("
            '\'<testsuite tests="3" failures="0" errors="0" skipped="1"/>\')'
        )
        p = make_profile()
        p["stages"]["python"]["gates"]["unit_test"] = {
            "commands": [[sys.executable, "-c", writer]],
            "test_report": {
                "format": "junit_xml",
                "glob": "harness/out/r.xml",
                "min_tests": 1,
                "allow_skipped": 0,
            },
        }
        code, res = self._run_fixture(p)
        self.assertEqual(code, 2)
        self.assertEqual(res["status"], "BLOCKED")

    def test_stale_report_rejected(self) -> None:
        def create_stale(root: Path) -> None:
            (root / "harness/out").mkdir(parents=True)
            stale = root / "harness/out/r.xml"
            stale.write_text(
                '<testsuite tests="5" failures="0" errors="0" skipped="0"/>',
                encoding="utf-8",
            )
            old_ts = time.time() - 600
            os.utime(stale, (old_ts, old_ts))

        p = make_profile()
        p["stages"]["python"]["gates"]["unit_test"] = {
            "commands": [[sys.executable, "-c", "raise SystemExit(0)"]],
            "test_report": {
                "format": "junit_xml",
                "glob": "harness/out/r.xml",
                "min_tests": 1,
                "allow_skipped": 0,
            },
        }
        code, res = self._run_fixture(p, pre_setup=create_stale)
        self.assertEqual(code, 2)
        self.assertEqual(res["status"], "BLOCKED")

    def test_gtest_json_passes_and_zero_blocks(self) -> None:
        writer = (
            "import json; from pathlib import Path; "
            "Path('harness/out/g.json').write_text("
            "json.dumps({'tests': 6, 'failures': 0, 'disabled': 0, 'errors': 0}))"
        )
        p = make_profile(enable_python=False, enable_native=True)
        p["stages"]["native_host"]["gates"]["host_test_asan"] = {
            "commands": [[sys.executable, "-c", writer]],
            "test_report": {
                "format": "gtest_json",
                "glob": "harness/out/g.json",
                "min_tests": 1,
                "allow_skipped": 0,
            },
        }
        code, res = self._run_fixture(p, target="native_host")
        self.assertEqual(code, 0)
        self.assertEqual(res["status"], "PASS")

        zero_writer = (
            "import json; from pathlib import Path; "
            "Path('harness/out/g.json').write_text("
            "json.dumps({'tests': 0, 'failures': 0, 'disabled': 0, 'errors': 0}))"
        )
        p["stages"]["native_host"]["gates"]["host_test_asan"]["commands"] = [
            [sys.executable, "-c", zero_writer]
        ]
        code2, res2 = self._run_fixture(p, target="native_host")
        self.assertEqual(code2, 2)
        self.assertEqual(res2["status"], "BLOCKED")


if __name__ == "__main__":
    unittest.main()
