"""Typed configuration dataclasses with explicit physical units (Proposal §1.2)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

import numpy as np

WindowType = Literal["hann", "tukey"]


@dataclass(frozen=True)
class ChirpConfig:
    """Parameters for the Up-Down LFM chirp pair (Proposal §1.2)."""

    sample_rate_hz: int = 48_000
    f0_hz: float = 16_000.0
    bandwidth_hz: float = 4_000.0
    chirp_duration_s: float = 0.005
    # 25 ms gap prevents Up-chirp wall echoes (up to ~4.3 m) from colliding with Down-chirp DP.
    inter_chirp_gap_s: float = 0.025
    amplitude: float = 0.8
    # Hann window suppresses matched-filter autocorrelation sidelobes below -31 dB (Proposal §1.2).
    window_type: WindowType = "hann"
    tukey_alpha: float = 0.25

    def __post_init__(self) -> None:
        nyquist_hz = self.sample_rate_hz * 0.5
        if self.sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if self.f0_hz <= 0.0 or self.bandwidth_hz <= 0.0:
            raise ValueError("f0_hz and bandwidth_hz must be positive")
        if self.f0_hz + self.bandwidth_hz >= nyquist_hz:
            raise ValueError("f0_hz + bandwidth_hz must stay below Nyquist frequency")
        if self.chirp_duration_s <= 0.0 or self.inter_chirp_gap_s < 0.0:
            raise ValueError("durations must be valid (chirp > 0, gap >= 0)")
        if not (0.0 < self.amplitude <= 1.0):
            raise ValueError("amplitude must be in (0, 1]")
        if not (0.0 <= self.tukey_alpha <= 1.0):
            raise ValueError("tukey_alpha must be in [0, 1]")

    @property
    def num_samples(self) -> int:
        return round(self.chirp_duration_s * self.sample_rate_hz)

    @property
    def gap_samples(self) -> int:
        return round(self.inter_chirp_gap_s * self.sample_rate_hz)

    @property
    def sweep_rate_hz_per_s(self) -> float:
        return self.bandwidth_hz / self.chirp_duration_s

    @property
    def f1_hz(self) -> float:
        return self.f0_hz + self.bandwidth_hz

    @property
    def fc_hz(self) -> float:
        return self.f0_hz + 0.5 * self.bandwidth_hz


@dataclass(frozen=True)
class ProfilingConfig:
    """Parameters for the 15-22 kHz speaker-mic hardware profiling sweep."""

    sample_rate_hz: int = 48_000
    f_start_hz: float = 15_000.0
    f_end_hz: float = 22_000.0
    sweep_duration_s: float = 0.100
    amplitude: float = 0.8
    tukey_alpha: float = 0.10
    bin_width_hz: float = 250.0
    max_attenuation_drop_db: float = 6.0
    min_usable_bandwidth_hz: float = 2_000.0

    def __post_init__(self) -> None:
        nyquist_hz = self.sample_rate_hz * 0.5
        if self.sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if self.f_start_hz <= 0.0 or self.f_end_hz <= self.f_start_hz:
            raise ValueError("require 0 < f_start_hz < f_end_hz")
        if self.f_end_hz >= nyquist_hz:
            raise ValueError("f_end_hz must stay below Nyquist frequency")
        if self.sweep_duration_s <= 0.0 or self.bin_width_hz <= 0.0:
            raise ValueError("sweep_duration_s and bin_width_hz must be positive")
        if not (0.0 < self.amplitude <= 1.0):
            raise ValueError("amplitude must be in (0, 1]")
        if self.max_attenuation_drop_db <= 0.0:
            raise ValueError("max_attenuation_drop_db must be positive")

    @property
    def num_samples(self) -> int:
        return round(self.sweep_duration_s * self.sample_rate_hz)

    @property
    def bandwidth_hz(self) -> float:
        return self.f_end_hz - self.f_start_hz


@dataclass(frozen=True)
class SonarVerifyConfig:
    """Parameters for Module D offline cross-correlation acceptance verification."""

    temperature_c: float = 25.0
    speaker_mic_baseline_m: float = 0.14
    clip_threshold_ratio: float = 0.95
    full_scale_amplitude: float = 1.0
    bandpass_order: int = 4
    min_wall_distance_m: float = 0.20
    max_wall_distance_m: float = 4.50
    direct_path_exclusion_s: float = 0.0009
    min_wall_psr: float = 5.0
    sidelobe_guard_samples: int = 40
    sidelobe_ref_samples: int = 200
    expected_period_s: float = 0.060

    def __post_init__(self) -> None:
        if not np.isfinite(self.temperature_c):
            raise ValueError("temperature_c must be finite")
        if not np.isfinite(self.speaker_mic_baseline_m) or self.speaker_mic_baseline_m < 0.0:
            raise ValueError("speaker_mic_baseline_m must be finite and non-negative")
        if not (0.0 < self.clip_threshold_ratio <= 1.0):
            raise ValueError("clip_threshold_ratio must be in (0, 1]")
        if self.full_scale_amplitude <= 0.0:
            raise ValueError("full_scale_amplitude must be positive")
        if self.min_wall_distance_m <= 0.0 or self.max_wall_distance_m <= self.min_wall_distance_m:
            raise ValueError("require 0 < min_wall_distance_m < max_wall_distance_m")
        if not np.isfinite(self.direct_path_exclusion_s) or self.direct_path_exclusion_s < 0.0:
            raise ValueError("direct_path_exclusion_s must be finite and non-negative")
        if not np.isfinite(self.expected_period_s) or self.expected_period_s <= 0.0:
            raise ValueError("expected_period_s must be finite and positive")
