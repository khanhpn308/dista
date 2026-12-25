"""Unit tests for 15-22 kHz speaker-mic hardware profiling analyzer."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt

from dista_research.chirp import generate_profiling_sweep
from dista_research.config import ProfilingConfig
from dista_research.profiling import analyze_profiling_response, write_profiling_outputs


def test_profiling_detects_18khz_hardware_lowpass_cutoff(tmp_path: Path) -> None:
    """Synthetic OEM phone cutting off sharply above 18.5 kHz should recommend <= ~19 kHz."""
    rng = np.random.default_rng(7)
    cfg = ProfilingConfig(max_attenuation_drop_db=6.0)
    sweep = generate_profiling_sweep(cfg).astype(np.float64)

    padded = np.pad(sweep, (1200, 1200))
    sos = butter(8, 18_500.0 / (0.5 * cfg.sample_rate_hz), btype="lowpass", output="sos")
    rx = sosfiltfilt(sos, padded) * 0.5 + rng.normal(0.0, 1e-4, size=padded.size)

    report = analyze_profiling_response(rx, cfg)
    assert report.recommended_f0_hz <= 15_500.0
    assert 17_500.0 <= report.recommended_f1_hz <= 19_250.0
    assert report.recommended_bandwidth_hz >= 2_500.0

    write_profiling_outputs(report, tmp_path)
    assert (tmp_path / "profiling_report.json").is_file()
    assert (tmp_path / "profiling_curve.csv").is_file()


def test_profiling_flat_response_preserves_full_band() -> None:
    rng = np.random.default_rng(99)
    cfg = ProfilingConfig()
    sweep = generate_profiling_sweep(cfg).astype(np.float64)
    rx = np.pad(sweep * 0.6, (800, 800)) + rng.normal(0.0, 1e-4, size=sweep.size + 1600)

    report = analyze_profiling_response(rx, cfg)
    assert report.recommended_f0_hz <= 15_250.0
    assert report.recommended_f1_hz >= 21_750.0
