"""Export deterministic Module D golden vectors for C++17 native-core equivalence tests."""

from __future__ import annotations

import argparse
import json
import subprocess
from dataclasses import asdict
from pathlib import Path
from typing import Any

from dista_research.chirp import (
    generate_down_chirp,
    generate_profiling_sweep,
    generate_up_chirp,
)
from dista_research.config import ChirpConfig, ProfilingConfig


def _git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def build_golden_payload() -> dict[str, Any]:
    """Generate compact deterministic float32 vectors for Up, Down, and Profiling Sweep."""
    chirp_cfg = ChirpConfig(
        sample_rate_hz=48_000,
        f0_hz=16_000.0,
        bandwidth_hz=4_000.0,
        chirp_duration_s=0.005,
        inter_chirp_gap_s=0.025,
        amplitude=0.8,
        window_type="tukey",
        tukey_alpha=0.25,
    )
    # Use a compact 10 ms sweep in golden vector to keep Git JSON small while covering exact math.
    prof_cfg = ProfilingConfig(
        sample_rate_hz=48_000,
        f_start_hz=15_000.0,
        f_end_hz=22_000.0,
        sweep_duration_s=0.010,
        amplitude=0.8,
        tukey_alpha=0.10,
    )
    return {
        "schema_version": 1,
        "spec_ref": "docs/spec/dista_proposal.md §1.2",
        "git_sha": _git_sha(),
        "atol": 1e-6,
        "rtol": 1e-5,
        "chirp_config": asdict(chirp_cfg),
        "profiling_config": asdict(prof_cfg),
        "up_chirp": [float(x) for x in generate_up_chirp(chirp_cfg)],
        "down_chirp": [float(x) for x in generate_down_chirp(chirp_cfg)],
        "profiling_sweep": [float(x) for x in generate_profiling_sweep(prof_cfg)],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Export Module D golden vectors JSON.")
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("research/golden_vectors/module_d_chirp_48k.json"),
    )
    args = parser.parse_args()
    payload = build_golden_payload()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"Exported golden vectors to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
