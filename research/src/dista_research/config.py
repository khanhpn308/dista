"""Typed configuration dataclasses with explicit physical units (Proposal §1.2)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Literal

import numpy as np

WindowType = Literal["hann", "tukey"]


@dataclass(frozen=True)
class ChirpConfig:
    """Parameters for the Up-Down LFM chirp pair (Proposal §1.2)."""

    sample_rate_hz: int = 48_000
    f0_hz: float = 16_000.0
    bandwidth_hz: float = 4_000.0
    chirp_duration_s: float = 0.040
    # 40 ms gap prevents Up-chirp wall echoes (up to ~6.9 m) from colliding with Down-chirp DP.
    inter_chirp_gap_s: float = 0.040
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
    expected_period_s: float = 0.160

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


def _is_power_of_two(n: int) -> bool:
    return n > 0 and (n & (n - 1)) == 0


@dataclass(frozen=True)
class SonarDspConfig:
    """Typed parameters for Module A Active Sonar DSP (docs/module_a_implementation_spec.md)."""

    chirp: ChirpConfig = field(default_factory=ChirpConfig)
    period_s: float = 0.160
    fft_size: int = 16_384
    temperature_c: float = 25.0
    speaker_mic_baseline_m: float = 0.14
    clip_threshold_ratio: float = 0.95
    full_scale_amplitude: float = 1.0
    direct_path_exclusion_s: float = 0.0015
    min_wall_distance_m: float = 0.30
    max_wall_distance_m: float = 4.50
    use_gcc_phat: bool = False
    gcc_phat_eps: float = 1e-12
    static_stack_size: int = 5
    motion_stack_size: int = 1
    motion_vel_threshold_mps: float = 0.05
    max_phase_jitter_samples: int = 10
    cfar_guard_half: int = 32
    cfar_ref_half: int = 128
    cfar_rank_ratio: float = 0.75
    cfar_alpha: float = 1.30
    nms_radius_samples: int = 24
    max_candidates: int = 8
    psr_guard_samples: int = 40
    psr_ref_samples: int = 200
    min_wall_psr: float = 5.0
    max_pair_lag_diff_s: float = 0.0025
    max_pair_amp_ratio: float = 3.0
    omp_fwhm_trigger_ratio: float = 1.3
    omp_max_paths: int = 3
    omp_residual_tol: float = 0.05
    omp_gate_half_samples: int = 48
    omp_grid_half_samples: int = 24
    omp_grid_step_samples: float = 0.5

    def __post_init__(self) -> None:
        if not np.isfinite(self.period_s) or self.period_s <= 0.0:
            raise ValueError("period_s must be finite and positive")
        if not _is_power_of_two(self.fft_size):
            raise ValueError("fft_size must be a positive power of two")
        if self.fft_size < self.chirp.num_samples * 3:
            raise ValueError(
                "fft_size must be >= 3 * chirp.num_samples for autocorrelation template"
            )
        if not np.isfinite(self.temperature_c):
            raise ValueError("temperature_c must be finite")
        if not np.isfinite(self.speaker_mic_baseline_m) or self.speaker_mic_baseline_m < 0.0:
            raise ValueError("speaker_mic_baseline_m must be finite and non-negative")
        if not (0.0 < self.clip_threshold_ratio <= 1.0):
            raise ValueError("clip_threshold_ratio must be in (0, 1]")
        if not np.isfinite(self.full_scale_amplitude) or self.full_scale_amplitude <= 0.0:
            raise ValueError("full_scale_amplitude must be finite and positive")
        if not np.isfinite(self.direct_path_exclusion_s) or self.direct_path_exclusion_s < 0.0:
            raise ValueError("direct_path_exclusion_s must be finite and non-negative")
        if (
            not np.isfinite(self.min_wall_distance_m)
            or not np.isfinite(self.max_wall_distance_m)
            or self.min_wall_distance_m <= 0.0
            or self.max_wall_distance_m <= self.min_wall_distance_m
        ):
            raise ValueError("require 0 < min_wall_distance_m < max_wall_distance_m")
        if not np.isfinite(self.gcc_phat_eps) or self.gcc_phat_eps <= 0.0:
            raise ValueError("gcc_phat_eps must be finite and positive")
        if self.static_stack_size < 1 or self.motion_stack_size < 1:
            raise ValueError("stack sizes must be >= 1")
        if self.motion_stack_size > self.static_stack_size:
            raise ValueError("motion_stack_size must be <= static_stack_size")
        if not np.isfinite(self.motion_vel_threshold_mps) or self.motion_vel_threshold_mps < 0.0:
            raise ValueError("motion_vel_threshold_mps must be finite and non-negative")
        if self.max_phase_jitter_samples < 0:
            raise ValueError("max_phase_jitter_samples must be non-negative")
        if self.cfar_guard_half < 0 or self.cfar_ref_half < 8:
            raise ValueError("cfar_guard_half >= 0 and cfar_ref_half >= 8 required")
        if not (0.0 < self.cfar_rank_ratio < 1.0):
            raise ValueError("cfar_rank_ratio must be in (0, 1)")
        if not np.isfinite(self.cfar_alpha) or self.cfar_alpha <= 0.0:
            raise ValueError("cfar_alpha must be finite and positive")
        if self.nms_radius_samples < 1 or self.max_candidates < 1:
            raise ValueError("nms_radius_samples and max_candidates must be >= 1")
        if self.psr_guard_samples < 0 or self.psr_ref_samples < 8:
            raise ValueError("psr_guard_samples >= 0 and psr_ref_samples >= 8 required")
        if not np.isfinite(self.min_wall_psr) or self.min_wall_psr <= 0.0:
            raise ValueError("min_wall_psr must be finite and positive")
        if not np.isfinite(self.max_pair_lag_diff_s) or self.max_pair_lag_diff_s <= 0.0:
            raise ValueError("max_pair_lag_diff_s must be finite and positive")
        if not np.isfinite(self.max_pair_amp_ratio) or self.max_pair_amp_ratio < 1.0:
            raise ValueError("max_pair_amp_ratio must be finite and >= 1.0")
        if not np.isfinite(self.omp_fwhm_trigger_ratio) or self.omp_fwhm_trigger_ratio <= 1.0:
            raise ValueError("omp_fwhm_trigger_ratio must be finite and > 1.0")
        if self.omp_max_paths < 1:
            raise ValueError("omp_max_paths must be >= 1")
        if not (0.0 < self.omp_residual_tol < 1.0):
            raise ValueError("omp_residual_tol must be in (0, 1)")
        if self.omp_gate_half_samples < 4 or self.omp_grid_half_samples < 1:
            raise ValueError("OMP half sizes must be positive (>= 4 gate, >= 1 grid)")
        if not np.isfinite(self.omp_grid_step_samples) or self.omp_grid_step_samples <= 0.0:
            raise ValueError("omp_grid_step_samples must be finite and positive")

    @property
    def period_samples(self) -> int:
        return round(self.period_s * self.chirp.sample_rate_hz)

    @property
    def inter_pair_samples(self) -> int:
        return round(
            (self.chirp.chirp_duration_s + self.chirp.inter_chirp_gap_s) * self.chirp.sample_rate_hz
        )
