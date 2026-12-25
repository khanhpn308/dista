#!/usr/bin/env python3
"""Persist or resume Module C Monte Carlo evidence without altering the estimator.

Run from an exact clean code checkout, with research/src on PYTHONPATH and
BLAS/OMP threads set to one. Each file is bound to that code SHA, versions,
configuration, SNR, seed, and ordered trial index. Aggregation is delegated
unchanged to the repository evaluator, even when trial records are replayed.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import pathlib
import platform
import subprocess

import numpy as np
import scipy
from dista_research import swf_eval as e


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--snr", type=int, choices=(-5, 0, 5, 10, 15, 20, 25), required=True
    )
    parser.add_argument("--out-dir", type=pathlib.Path, required=True)
    parser.add_argument("--sha", required=True, help="Exact clean candidate commit")
    args = parser.parse_args()
    sha = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    dirty = subprocess.check_output(["git", "status", "--porcelain"], text=True).strip()
    if sha != args.sha or dirty:
        raise RuntimeError("Require the specified clean candidate checkout")
    p = args.out_dir
    p.mkdir(parents=True, exist_ok=True)
    progress = p / f"{args.snr}.jsonl"
    manifest = p / f"{args.snr}.manifest.json"
    metadata = {
        "sha": sha,
        "snr_db": args.snr,
        "n_trials": 100,
        "seed": 20261225,
        "duration_s": 5.0,
        "keyframe_rate_hz": 10.0,
        "bootstrap_mode": "sensor",
        "clock_offset_s": 0.01,
        "temperature_known": True,
        "num_visual_points": 8,
        "lm_max_iters": 4,
        "python": platform.python_version(),
        "numpy": np.__version__,
        "scipy": scipy.__version__,
    }
    if manifest.exists():
        if json.loads(manifest.read_text()) != metadata:
            raise RuntimeError("Existing cache manifest does not match this experiment")
    elif progress.exists():
        raise RuntimeError("Cache without verified provenance manifest")
    else:
        manifest.write_text(json.dumps(metadata, sort_keys=True, indent=2) + "\n")
    rows = (
        [json.loads(line) for line in progress.read_text().splitlines()]
        if progress.exists()
        else []
    )
    if len(rows) > 100:
        raise RuntimeError("Too many cached trials")
    original = e._eval_single_trial
    trial = 0

    def observed(task):
        nonlocal trial
        trial += 1
        seed = task[0]
        if trial <= len(rows):
            row = rows[trial - 1]
            if (
                row["trial"] != trial
                or row["seed"] != seed
                or row["snr_db"] != args.snr
            ):
                raise RuntimeError("Cache identity mismatch")
            data = row["result"]
            # Replay only the persisted output, not another estimator or model.
            result = e._TrialResult(
                tuple(data["swf"]) if data["swf"] is not None else None,
                tuple(data["eskf"]) if data["eskf"] is not None else None,
                list(data["innov_stds"]),
                int(data["marginalizations"]),
                int(data["resets"]),
                tuple(data["failures"]),
            )
        else:
            result = original(task)
            row = {
                "trial": trial,
                "seed": seed,
                "snr_db": args.snr,
                "result": dataclasses.asdict(result),
            }
            with progress.open("a") as f:
                f.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
        if trial % 10 == 0:
            print(f"{args.snr} dB: {trial}/100 trials", flush=True)
        return result

    e._eval_single_trial = observed
    try:
        report = e.run_monte_carlo_snr_eval(
            snr_db_list=(float(args.snr),),
            n_trials=100,
            seed=20261225,
            duration_s=5.0,
            max_workers=1,
            bootstrap_mode="sensor",
            clock_offset_s=0.01,
        )
    finally:
        e._eval_single_trial = original
    (p / f"{args.snr}.json").write_text(
        json.dumps(
            e._report_to_jsonable(report), indent=2, sort_keys=True, allow_nan=False
        )
        + "\n"
    )
    print(e.format_markdown_table(report))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
