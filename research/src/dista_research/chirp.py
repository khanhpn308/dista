"""Deterministic Up-Down LFM chirp and profiling sweep generators (Proposal §1.2)."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

from dista_research.config import ChirpConfig, ProfilingConfig, WindowType

Float32Array = NDArray[np.float32]
Float64Array = NDArray[np.float64]

SPEED_OF_SOUND_0C_MPS = 331.3
SPEED_OF_SOUND_TEMP_COEFF = 0.606


def speed_of_sound_mps(temperature_c: float) -> float:
    """Return speed of sound c(T) = 331.3 + 0.606 * T (m/s), Proposal §1.2."""
    return SPEED_OF_SOUND_0C_MPS + SPEED_OF_SOUND_TEMP_COEFF * temperature_c


def make_window(num_samples: int, window_type: WindowType, tukey_alpha: float) -> Float64Array:
    """Create Hann or symmetric Tukey window matching C++17 native-core formula exactly.

    Using explicit periodic=False (symmetric endpoint-zero) formulas guarantees
    bitwise-consistent matching across Python and C++17 without SciPy edge quirks.
    """
    if num_samples <= 0:
        raise ValueError("num_samples must be positive")
    if num_samples == 1:
        return np.ones(1, dtype=np.float64)

    n = np.arange(num_samples, dtype=np.float64)
    denom = float(num_samples - 1)

    if window_type == "hann":
        return np.asarray(0.5 * (1.0 - np.cos(2.0 * np.pi * n / denom)), dtype=np.float64)

    if tukey_alpha <= 0.0:
        return np.ones(num_samples, dtype=np.float64)
    if tukey_alpha >= 1.0:
        return np.asarray(0.5 * (1.0 - np.cos(2.0 * np.pi * n / denom)), dtype=np.float64)

    w = np.ones(num_samples, dtype=np.float64)
    edge = 0.5 * tukey_alpha * denom
    left_mask = n < edge
    right_mask = n > denom - edge
    w[left_mask] = 0.5 * (1.0 + np.cos(np.pi * (2.0 * n[left_mask] / (tukey_alpha * denom) - 1.0)))
    w[right_mask] = 0.5 * (
        1.0 + np.cos(np.pi * (2.0 * (denom - n[right_mask]) / (tukey_alpha * denom) - 1.0))
    )
    return w


def _lfm_chirp(
    sample_rate_hz: int,
    num_samples: int,
    f_start_hz: float,
    f_end_hz: float,
    amplitude: float,
    window_type: WindowType,
    tukey_alpha: float,
) -> Float32Array:
    """Compute windowed LFM chirp s(t) = A * w(t) * cos(2*pi*(f_start*t + 0.5*mu*t^2))."""
    duration_s = float(num_samples) / float(sample_rate_hz)
    mu_hz_per_s = (f_end_hz - f_start_hz) / duration_s
    t_s = np.arange(num_samples, dtype=np.float64) / float(sample_rate_hz)
    phase_rad = 2.0 * np.pi * (f_start_hz * t_s + 0.5 * mu_hz_per_s * t_s * t_s)
    window = make_window(num_samples, window_type, tukey_alpha)
    signal = amplitude * window * np.cos(phase_rad)
    return np.asarray(signal, dtype=np.float32)


def generate_up_chirp(cfg: ChirpConfig) -> Float32Array:
    """Generate Up-Chirp s_+(t) from f0 to f0 + B (Proposal §1.2)."""
    return _lfm_chirp(
        sample_rate_hz=cfg.sample_rate_hz,
        num_samples=cfg.num_samples,
        f_start_hz=cfg.f0_hz,
        f_end_hz=cfg.f1_hz,
        amplitude=cfg.amplitude,
        window_type=cfg.window_type,
        tukey_alpha=cfg.tukey_alpha,
    )


def generate_down_chirp(cfg: ChirpConfig) -> Float32Array:
    """Generate Down-Chirp s_-(t) from f0 + B to f0 (Proposal §1.2)."""
    return _lfm_chirp(
        sample_rate_hz=cfg.sample_rate_hz,
        num_samples=cfg.num_samples,
        f_start_hz=cfg.f1_hz,
        f_end_hz=cfg.f0_hz,
        amplitude=cfg.amplitude,
        window_type=cfg.window_type,
        tukey_alpha=cfg.tukey_alpha,
    )


def generate_up_down_pair(cfg: ChirpConfig) -> Float32Array:
    """Concatenate [s_+, zeros(gap), s_-] as emitted by the Logger APK."""
    up = generate_up_chirp(cfg)
    gap = np.zeros(cfg.gap_samples, dtype=np.float32)
    down = generate_down_chirp(cfg)
    return np.concatenate([up, gap, down])


def generate_profiling_sweep(cfg: ProfilingConfig) -> Float32Array:
    """Generate 15-22 kHz LFM profiling sweep for speaker-mic attenuation testing."""
    return _lfm_chirp(
        sample_rate_hz=cfg.sample_rate_hz,
        num_samples=cfg.num_samples,
        f_start_hz=cfg.f_start_hz,
        f_end_hz=cfg.f_end_hz,
        amplitude=cfg.amplitude,
        window_type="tukey",
        tukey_alpha=cfg.tukey_alpha,
    )
