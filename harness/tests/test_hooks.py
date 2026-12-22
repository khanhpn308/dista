"""Unit tests for Antigravity lifecycle hooks and customization metadata integrity."""

from __future__ import annotations

import importlib.util
import json
import re
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def _load(name: str, rel_path: str):
    spec = importlib.util.spec_from_file_location(name, REPO_ROOT / rel_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


pre_guard = _load("pre_command_guard", "harness/hooks/pre_command_guard.py")
post_guard = _load("post_edit_check", "harness/hooks/post_edit_check.py")


class PreCommandGuardTests(unittest.TestCase):
    def test_denies_destructive_git_and_merge(self) -> None:
        blocked = [
            "git push --force origin feat/test",
            "git push -f origin feat/test",
            "git reset --hard HEAD~1",
            "git clean -fd",
            "git push origin main",
            "rm -rf /",
            "gh pr merge 12",
            "gh pr review --approve 12",
        ]
        for cmd in blocked:
            res = pre_guard.evaluate_command(cmd)
            self.assertEqual(res["decision"], "deny", f"Expected deny for: {cmd}")

    def test_asks_on_branch_push_or_force_delete(self) -> None:
        for cmd in ("git push -u origin feat/swf", "git branch -D old-branch"):
            res = pre_guard.evaluate_command(cmd)
            self.assertEqual(res["decision"], "ask", f"Expected ask for: {cmd}")

    def test_allows_safe_commands(self) -> None:
        for cmd in (
            "git status --short",
            "pytest research/tests",
            "cmake --build build-asan",
        ):
            res = pre_guard.evaluate_command(cmd)
            self.assertEqual(res["decision"], "allow", f"Expected allow for: {cmd}")


class PostEditGuardTests(unittest.TestCase):
    def test_flags_android_include_in_native_core(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            f = root / "native-core/src/dsp.cpp"
            f.parent.mkdir(parents=True)
            f.write_text("#include <jni.h>\n#include <oboe/Oboe.h>\n", encoding="utf-8")
            warnings = post_guard.check_file(f, root)
            self.assertEqual(len(warnings), 2)
            self.assertTrue(all("[BOUNDARY]" in w for w in warnings))

    def test_flags_rt_violations_and_respects_comments_and_opt_out(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            f = root / "android/app/src/main/cpp/audio/engine.cpp"
            f.parent.mkdir(parents=True)
            f.write_text(
                "// @dista-rt-critical\n"
                "// std::mutex in comment must not trigger\n"
                "/* malloc(10) in block comment must not trigger */\n"
                "void Init() { auto* p = new float[64]; } // @dista-non-rt\n"
                "void onAudioReady() {\n"
                "  std::lock_guard<std::mutex> lk(mu_);\n"
                '  __android_log_print(ANDROID_LOG_INFO, "tag", "bad");\n'
                "}\n",
                encoding="utf-8",
            )
            warnings = post_guard.check_file(f, root)
            self.assertEqual(len(warnings), 2)
            self.assertTrue(all("[RT-GUARD]" in w for w in warnings))

    def test_clean_rt_file_has_zero_warnings(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            f = root / "android/app/src/main/cpp/audio/ring.hpp"
            f.parent.mkdir(parents=True)
            f.write_text(
                "// @dista-rt-critical\n"
                "#include <atomic>\n"
                "#include <cstddef>\n"
                "inline void Copy(float* dst, const float* src, std::size_t n) noexcept {\n"
                "  for (std::size_t i = 0; i < n; ++i) dst[i] = src[i];\n"
                "}\n",
                encoding="utf-8",
            )
            self.assertEqual(post_guard.check_file(f, root), [])


class AntigravityCustomizationIntegrityTests(unittest.TestCase):
    def test_hooks_json_is_valid_and_scripts_exist(self) -> None:
        hooks_path = REPO_ROOT / ".agents/hooks.json"
        data = json.loads(hooks_path.read_text(encoding="utf-8"))
        self.assertIn("dista-command-safety-guard", data)
        self.assertIn("dista-post-edit-guard", data)
        for hook_cfg in data.values():
            for event in ("PreToolUse", "PostToolUse"):
                for group in hook_cfg.get(event, []):
                    for handler in group.get("hooks", []):
                        parts = handler["command"].split()
                        script_path = (hooks_path.parent / parts[1]).resolve()
                        self.assertTrue(
                            script_path.is_file(), f"Missing hook script: {script_path}"
                        )

    def test_rules_have_valid_antigravity_frontmatter(self) -> None:
        rules = sorted((REPO_ROOT / ".agents/rules").glob("*.md"))
        self.assertGreaterEqual(len(rules), 6)
        valid_triggers = {"always_on", "model_decision", "glob", "manual"}
        for rule in rules:
            text = rule.read_text(encoding="utf-8")
            m = re.match(r"^---\n(.*?)\n---\n", text, re.DOTALL)
            self.assertIsNotNone(m, f"Missing YAML frontmatter in {rule.name}")
            fm = m.group(1)
            trig = re.search(r"^trigger:\s*(\S+)", fm, re.MULTILINE)
            self.assertIsNotNone(trig, f"Missing trigger in {rule.name}")
            assert trig is not None
            self.assertIn(
                trig.group(1), valid_triggers, f"Invalid trigger in {rule.name}"
            )
            self.assertRegex(
                fm,
                re.compile(r"^description:\s*.+", re.MULTILINE),
                f"Missing description in {rule.name}",
            )
            if trig.group(1) == "glob":
                self.assertRegex(
                    fm,
                    re.compile(r"^globs:\s*.+", re.MULTILINE),
                    f"Missing globs in {rule.name}",
                )

    def test_skills_have_valid_frontmatter(self) -> None:
        skills = sorted((REPO_ROOT / ".agents/skills").glob("*/SKILL.md"))
        self.assertGreaterEqual(len(skills), 7)
        for skill in skills:
            text = skill.read_text(encoding="utf-8")
            m = re.match(r"^---\n(.*?)\n---\n", text, re.DOTALL)
            self.assertIsNotNone(m, f"Missing YAML frontmatter in {skill}")
            fm = m.group(1)
            self.assertRegex(
                fm,
                re.compile(r"^name:\s*\S+", re.MULTILINE),
                f"Missing name in {skill}",
            )
            self.assertRegex(
                fm,
                re.compile(r"^description:\s*.+", re.MULTILINE),
                f"Missing description in {skill}",
            )


if __name__ == "__main__":
    unittest.main()
