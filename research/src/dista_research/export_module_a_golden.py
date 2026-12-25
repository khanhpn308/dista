"""Export deterministic Module A DSP golden vectors for C++17 native-core equivalence."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dista_research.chirp import generate_down_chirp, generate_up_chirp, speed_of_sound_mps
from dista_research.config import SonarDspConfig
from dista_research.sonar_dsp import (
    FftMatchedFilter,
    SonarDspPipeline,
    complex_omp_resolve,
    interp_analytic_template,
    os_cfar_detect,
)


def _git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def _round_list(arr: NDArray[np.float32] | NDArray[np.float64], digits: int = 7) -> list[float]:
    return [round(float(x), digits) for x in arr]


def _fractional_shift_fft(sig: NDArray[np.float64], delay_samples: float) -> NDArray[np.float64]:
    n = sig.size
    freqs = np.fft.rfftfreq(n, d=1.0)
    phase = np.exp(-2j * math.pi * freqs * delay_samples)
    return np.asarray(np.fft.irfft(np.fft.rfft(sig) * phase, n=n), dtype=np.float64)


def _synthesize_static_clutter_frame(
    cfg: SonarDspConfig,
    seed: int,
) -> tuple[NDArray[np.float32], int, int]:
    """Synthesize 10000-sample period frame with DP, clutter at 0.85 m, and wall at 2.20 m."""
    sr = float(cfg.chirp.sample_rate_hz)
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    frame_len = 10_000
    dp_up_idx = 200
    dp_down_idx = dp_up_idx + cfg.inter_pair_samples

    up_ref = generate_up_chirp(cfg.chirp).astype(np.float64)
    down_ref = generate_down_chirp(cfg.chirp).astype(np.float64)
    tx = np.zeros(frame_len, dtype=np.float64)
    tx[dp_up_idx : dp_up_idx + up_ref.size] += up_ref
    tx[dp_down_idx : dp_down_idx + down_ref.size] += down_ref

    clutter_lag = (2.0 * 0.85 - cfg.speaker_mic_baseline_m) / c_mps * sr
    wall_lag = (2.0 * 2.20 - cfg.speaker_mic_baseline_m) / c_mps * sr
    rng = np.random.default_rng(seed)
    rx = (
        0.45 * tx
        + 0.07 * _fractional_shift_fft(tx, clutter_lag)
        + 0.025 * _fractional_shift_fft(tx, wall_lag)
        + rng.normal(0.0, 0.0012, size=frame_len)
    )
    return rx.astype(np.float32), dp_up_idx, dp_down_idx


def _synthesize_doppler_pair_frame(
    cfg: SonarDspConfig,
    distance_m: float,
    v_r_mps: float,
    seed: int,
) -> tuple[NDArray[np.float32], int, int]:
    """Synthesize single frame with true Doppler delay shift for v_r_mps (+0.40 m/s)."""
    sr = float(cfg.chirp.sample_rate_hz)
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    frame_len = 10_000
    dp_up_idx = 200
    dp_down_idx = dp_up_idx + cfg.inter_pair_samples

    up_ref = generate_up_chirp(cfg.chirp).astype(np.float64)
    down_ref = generate_down_chirp(cfg.chirp).astype(np.float64)
    tx = np.zeros(frame_len, dtype=np.float64)
    tx[dp_up_idx : dp_up_idx + up_ref.size] += up_ref
    tx[dp_down_idx : dp_down_idx + down_ref.size] += down_ref

    base_lag_s = (2.0 * distance_m - cfg.speaker_mic_baseline_m) / c_mps
    doppler_shift_s = (cfg.chirp.fc_hz / cfg.chirp.sweep_rate_hz_per_s) * (2.0 * v_r_mps / c_mps)
    lag_up_samples = (base_lag_s - doppler_shift_s) * sr
    lag_down_samples = (base_lag_s + doppler_shift_s) * sr

    tx_up = np.zeros(frame_len, dtype=np.float64)
    tx_up[dp_up_idx : dp_up_idx + up_ref.size] = up_ref
    tx_down = np.zeros(frame_len, dtype=np.float64)
    tx_down[dp_down_idx : dp_down_idx + down_ref.size] = down_ref

    rng = np.random.default_rng(seed)
    rx = (
        0.45 * tx
        + 0.06 * _fractional_shift_fft(tx_up, lag_up_samples)
        + 0.06 * _fractional_shift_fft(tx_down, lag_down_samples)
        + rng.normal(0.0, 0.001, size=frame_len)
    )
    return rx.astype(np.float32), dp_up_idx, dp_down_idx


def _build_omp_case(cfg: SonarDspConfig, mf: FftMatchedFilter) -> dict[str, Any]:
    """Build 2-path 97-sample complex gate (6.0 cm apart, 90-degree phase shift)."""
    half_gate = cfg.omp_gate_half_samples
    rel_n = np.arange(-half_gate, half_gate + 1, dtype=np.float64)
    fc_norm = cfg.chirp.fc_hz / float(cfg.chirp.sample_rate_hz)
    delta_samples = (2.0 * 0.06) / speed_of_sound_mps(cfg.temperature_c) * cfg.chirp.sample_rate_hz
    tau1 = -0.5 * delta_samples
    tau2 = 0.5 * delta_samples

    gate = interp_analytic_template(
        mf.auto_corr_up, mf.auto_corr_up_center, rel_n, tau1, fc_norm
    ) + 0.75 * 1j * interp_analytic_template(
        mf.auto_corr_up, mf.auto_corr_up_center, rel_n, tau2, fc_norm
    )
    # Pad gate into a minimal complex_mf array so peak_idx = half_gate.
    resolved = complex_omp_resolve(
        gate.astype(np.complex64), half_gate, mf.auto_corr_up, mf.auto_corr_up_center, cfg
    )
    return {
        "gate_re": _round_list(gate.real.astype(np.float64), 7),
        "gate_im": _round_list(gate.imag.astype(np.float64), 7),
        "peak_idx": half_gate,
        "true_tau_offsets": [round(tau1, 6), round(tau2, 6)],
        "expected_paths": [
            {"sub_sample_idx": round(p, 6), "amplitude": round(a, 6)} for p, a in resolved
        ],
    }


def build_module_a_golden_payload() -> dict[str, Any]:
    """Generate compact deterministic Module A DSP golden vectors."""
    cfg = SonarDspConfig()
    mf = FftMatchedFilter(cfg)

    rx_static, dp_up_idx, dp_down_idx = _synthesize_static_clutter_frame(cfg, seed=20261224)
    _, env_up = mf.correlate_analytic(rx_static, is_up=True)
    _, env_down = mf.correlate_analytic(rx_static, is_up=False)

    # Sample 64 representative indices covering DP, exclusion zone, clutter, wall, and tail.
    sample_indices = sorted(
        {
            *range(dp_up_idx - 10, dp_up_idx + 14, 2),
            *range(dp_up_idx + 80, dp_up_idx + 160, 10),
            *range(dp_up_idx + 190, dp_up_idx + 230, 4),
            *range(dp_up_idx + 540, dp_up_idx + 620, 8),
            *range(dp_up_idx + 800, dp_up_idx + 1000, 16),
        }
    )[:64]

    pipe = SonarDspPipeline(cfg)
    pre_up, _, _, _, min_lag_n, max_lag_n = pipe._compute_window_bounds()
    up_slice = env_up[dp_up_idx - pre_up : dp_up_idx + 1468]
    cands_up = os_cfar_detect(
        up_slice, pre_up, pre_up + min_lag_n, min(up_slice.size - 1, pre_up + max_lag_n), cfg
    )
    out_static = pipe.process_frame(
        rx_static,
        timestamp_boottime_ns=123_456_789_000,
        dp_up_hint=dp_up_idx,
        dp_down_hint=dp_down_idx,
        enable_omp=False,
    )

    rx_doppler, d_dp_up, d_dp_down = _synthesize_doppler_pair_frame(
        cfg, distance_m=1.50, v_r_mps=0.40, seed=20261225
    )
    pipe_dop = SonarDspPipeline(cfg)
    out_doppler = pipe_dop.process_frame(
        rx_doppler,
        timestamp_boottime_ns=234_567_890_000,
        dp_up_hint=d_dp_up,
        dp_down_hint=d_dp_down,
        enable_omp=False,
    )

    omp_case = _build_omp_case(cfg, mf)

    return {
        "schema_version": 1,
        "spec_ref": "docs/module_a_implementation_spec.md",
        "git_sha": _git_sha(),
        "seed": 20261224,
        "config": asdict(cfg),
        "reference_fwhm_samples": round(mf.reference_fwhm_samples, 6),
        "static_clutter_case": {
            "dp_up_hint": dp_up_idx,
            "dp_down_hint": dp_down_idx,
            "rx_samples": _round_list(rx_static, 6),
            "sample_indices": sample_indices,
            "env_up_at_indices": _round_list(env_up[sample_indices], 6),
            "env_down_at_indices": _round_list(env_down[sample_indices], 6),
            "os_cfar_up_peaks": [
                {
                    "sample_idx": c.sample_idx - pre_up,
                    "sub_sample_idx": round(c.sub_sample_idx - pre_up, 5),
                    "amplitude": round(c.amplitude, 6),
                    "psr": round(c.psr, 5),
                }
                for c in cands_up
            ],
            "paired_candidates": [
                {
                    "tau_echo_s": round(p.tau_echo_s, 8),
                    "distance_m": round(p.distance_m, 6),
                    "radial_vel_mps": round(p.radial_vel_mps, 6),
                    "psr": round(p.psr, 5),
                }
                for p in out_static.candidates
            ],
        },
        "doppler_case": {
            "dp_up_hint": d_dp_up,
            "dp_down_hint": d_dp_down,
            "true_distance_m": 1.50,
            "true_v_r_mps": 0.40,
            "rx_samples": _round_list(rx_doppler, 6),
            "paired_candidates": [
                {
                    "tau_echo_s": round(p.tau_echo_s, 8),
                    "distance_m": round(p.distance_m, 6),
                    "radial_vel_mps": round(p.radial_vel_mps, 6),
                    "psr": round(p.psr, 5),
                }
                for p in out_doppler.candidates
            ],
        },
        "omp_case": omp_case,
        "clipping_case": {
            "rx_samples": [0.1, -0.5, 0.96, 0.0],
            "expected_is_unclipped": False,
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Export Module A DSP golden vectors JSON.")
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("research/golden_vectors/module_a_dsp_48k.json"),
    )
    args = parser.parse_args()
    payload = build_module_a_golden_payload()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    # Compact formatting keeps 20k float samples well under 300 KB in Git.
    args.out.write_text(json.dumps(payload, separators=(",", ":")) + "\n", encoding="utf-8")
    size_kb = args.out.stat().st_size / 1024.0
    print(f"Exported Module A golden vectors to {args.out} ({size_kb:.1f} KB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
