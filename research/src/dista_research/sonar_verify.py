"""Offline Up-Down LFM cross-correlation acceptance verifier (Proposal §1.2)."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from scipy.signal import butter, correlate, hilbert, sosfiltfilt

from dista_research.chirp import generate_down_chirp, generate_up_chirp, speed_of_sound_mps
from dista_research.config import ChirpConfig, SonarVerifyConfig
from dista_research.profiling import load_wav_mono_float


@dataclass(frozen=True)
class PeakEstimate:
    """Sub-sample correlation peak with Peak-to-Sidelobe Ratio (PSR)."""

    sample_idx: int
    sub_sample_idx: float
    tau_s: float
    amplitude: float
    psr: float


@dataclass(frozen=True)
class SonarVerificationResult:
    """Single-shot or median-aggregated Direct Path & Wall Reflection measurement."""

    sample_rate_hz: int
    speed_of_sound_mps: float
    is_unclipped: bool
    max_abs_amplitude: float
    direct_path_up: PeakEstimate
    direct_path_down: PeakEstimate
    wall_peak_up: PeakEstimate | None
    wall_peak_down: PeakEstimate | None
    tau_echo_s: float | None
    estimated_distance_m: float | None
    estimated_radial_vel_mps: float | None
    accepted: bool

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def bandpass_filter(
    signal: NDArray[np.float64],
    sample_rate_hz: int,
    low_hz: float,
    high_hz: float,
    order: int = 4,
) -> NDArray[np.float64]:
    """Zero-phase Butterworth band-pass filter isolating [f0, f0 + B]."""
    nyq = 0.5 * float(sample_rate_hz)
    sos = butter(order, [low_hz / nyq, high_hz / nyq], btype="bandpass", output="sos")
    return np.asarray(sosfiltfilt(sos, signal), dtype=np.float64)


def parabolic_peak_interp(envelope: NDArray[np.float64], peak_idx: int) -> float:
    """Sub-sample parabolic peak interpolation matching Proposal §1.2 exact formula."""
    if peak_idx <= 0 or peak_idx >= envelope.size - 1:
        return float(peak_idx)
    e_prev = float(envelope[peak_idx - 1])
    e_curr = float(envelope[peak_idx])
    e_next = float(envelope[peak_idx + 1])
    denom = 2.0 * (e_prev - 2.0 * e_curr + e_next)
    if abs(denom) < 1e-18:
        return float(peak_idx)
    delta = (e_prev - e_next) / denom
    delta = float(np.clip(delta, -0.5, 0.5))
    return float(peak_idx) + delta


def compute_psr(
    envelope: NDArray[np.float64],
    peak_idx: int,
    guard_samples: int,
    ref_samples: int,
    exclude_idx: int | None = None,
) -> float:
    """Compute PSR = (P(tau) - mu_side) / sigma_side (Proposal §1.2)."""
    n = envelope.size
    mask = np.zeros(n, dtype=bool)
    left_lo = max(0, peak_idx - guard_samples - ref_samples)
    left_hi = max(0, peak_idx - guard_samples)
    right_lo = min(n, peak_idx + guard_samples + 1)
    right_hi = min(n, peak_idx + guard_samples + 1 + ref_samples)
    mask[left_lo:left_hi] = True
    mask[right_lo:right_hi] = True
    if exclude_idx is not None:
        ex_lo = max(0, exclude_idx - guard_samples)
        ex_hi = min(n, exclude_idx + guard_samples + 1)
        mask[ex_lo:ex_hi] = False
    side = envelope[mask]
    if side.size < 8:
        return 0.0
    mu = float(np.median(side))
    # Robust sigma via MAD scaled for Gaussian noise; falls back to std if degenerate.
    mad = float(np.median(np.abs(side - mu)))
    sigma = max(1.4826 * mad, float(np.std(side)) * 0.25, 1e-12)
    return (float(envelope[peak_idx]) - mu) / sigma


def _detect_dp_and_wall(
    envelope: NDArray[np.float64],
    chirp_cfg: ChirpConfig,
    verify_cfg: SonarVerifyConfig,
    c_mps: float,
    dp_hint_idx: int | None = None,
) -> tuple[PeakEstimate, PeakEstimate | None]:
    sr = chirp_cfg.sample_rate_hz
    dp_idx = dp_hint_idx if dp_hint_idx is not None else int(np.argmax(envelope))
    dp_sub = parabolic_peak_interp(envelope, dp_idx)
    dp_psr = compute_psr(
        envelope, dp_idx, verify_cfg.sidelobe_guard_samples, verify_cfg.sidelobe_ref_samples
    )
    dp = PeakEstimate(
        sample_idx=dp_idx,
        sub_sample_idx=dp_sub,
        tau_s=dp_sub / float(sr),
        amplitude=float(envelope[dp_idx]),
        psr=dp_psr,
    )

    min_lag_s = max(
        verify_cfg.direct_path_exclusion_s,
        (2.0 * verify_cfg.min_wall_distance_m - verify_cfg.speaker_mic_baseline_m) / c_mps,
    )
    max_lag_s = (2.0 * verify_cfg.max_wall_distance_m - verify_cfg.speaker_mic_baseline_m) / c_mps
    search_lo = max(0, dp_idx + int(np.ceil(min_lag_s * sr)))
    search_hi = min(envelope.size, dp_idx + int(np.ceil(max_lag_s * sr)))
    if search_lo >= search_hi:
        return dp, None

    wall_idx = search_lo + int(np.argmax(envelope[search_lo:search_hi]))
    wall_psr = compute_psr(
        envelope,
        wall_idx,
        verify_cfg.sidelobe_guard_samples,
        verify_cfg.sidelobe_ref_samples,
        exclude_idx=dp_idx,
    )
    if wall_psr < verify_cfg.min_wall_psr:
        return dp, None

    wall_sub = parabolic_peak_interp(envelope, wall_idx)
    wall = PeakEstimate(
        sample_idx=wall_idx,
        sub_sample_idx=wall_sub,
        tau_s=wall_sub / float(sr),
        amplitude=float(envelope[wall_idx]),
        psr=wall_psr,
    )
    return dp, wall


def verify_up_down_recording(
    rx_signal: NDArray[np.float64],
    chirp_cfg: ChirpConfig,
    verify_cfg: SonarVerifyConfig,
) -> SonarVerificationResult:
    """Run band-pass, clipping check, matched filter, and DP/wall detection on a single capture."""
    max_amp = float(np.max(np.abs(rx_signal))) if rx_signal.size > 0 else 0.0
    is_unclipped = max_amp < verify_cfg.clip_threshold_ratio * verify_cfg.full_scale_amplitude
    c_mps = speed_of_sound_mps(verify_cfg.temperature_c)

    filtered = bandpass_filter(
        rx_signal,
        chirp_cfg.sample_rate_hz,
        chirp_cfg.f0_hz,
        chirp_cfg.f1_hz,
        order=verify_cfg.bandpass_order,
    )
    up_ref = generate_up_chirp(chirp_cfg).astype(np.float64)
    down_ref = generate_down_chirp(chirp_cfg).astype(np.float64)

    mf_up = correlate(filtered, up_ref, mode="valid", method="fft")
    mf_down = correlate(filtered, down_ref, mode="valid", method="fft")
    env_up = np.abs(hilbert(mf_up))
    env_down = np.abs(hilbert(mf_down))

    dp_up, wall_up = _detect_dp_and_wall(env_up, chirp_cfg, verify_cfg, c_mps)
    dp_down, wall_down = _detect_dp_and_wall(env_down, chirp_cfg, verify_cfg, c_mps)

    if wall_up is None or wall_down is None:
        return SonarVerificationResult(
            sample_rate_hz=chirp_cfg.sample_rate_hz,
            speed_of_sound_mps=c_mps,
            is_unclipped=is_unclipped,
            max_abs_amplitude=max_amp,
            direct_path_up=dp_up,
            direct_path_down=dp_down,
            wall_peak_up=wall_up,
            wall_peak_down=wall_down,
            tau_echo_s=None,
            estimated_distance_m=None,
            estimated_radial_vel_mps=None,
            accepted=False,
        )

    # Proposal §1.2 Doppler-cancelled effective TOA:
    # tau_echo = 0.5 * (tau_+ + tau_-) - tau_dp + d_sm / c
    lag_up_s = wall_up.tau_s - dp_up.tau_s
    lag_down_s = wall_down.tau_s - dp_down.tau_s
    tau_echo_s = 0.5 * (lag_up_s + lag_down_s) + verify_cfg.speaker_mic_baseline_m / c_mps
    dist_m = 0.5 * c_mps * tau_echo_s

    # First-order radial velocity estimate from Up/Down Doppler lag difference:
    # lag_- - lag_+ ~= 2 * (f_c / mu) * (2 * v_r / c)
    vr_mps = (
        (lag_down_s - lag_up_s) * chirp_cfg.sweep_rate_hz_per_s * c_mps / (4.0 * chirp_cfg.fc_hz)
    )
    accepted = bool(is_unclipped and (wall_up.psr >= verify_cfg.min_wall_psr))

    return SonarVerificationResult(
        sample_rate_hz=chirp_cfg.sample_rate_hz,
        speed_of_sound_mps=c_mps,
        is_unclipped=is_unclipped,
        max_abs_amplitude=max_amp,
        direct_path_up=dp_up,
        direct_path_down=dp_down,
        wall_peak_up=wall_up,
        wall_peak_down=wall_down,
        tau_echo_s=tau_echo_s,
        estimated_distance_m=dist_m,
        estimated_radial_vel_mps=vr_mps,
        accepted=accepted,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify Module D 48 kHz WAV via cross-correlation."
    )
    parser.add_argument("wav_path", type=Path, help="Recorded 48 kHz WAV file")
    parser.add_argument("--f0-hz", type=float, default=16_000.0)
    parser.add_argument("--bandwidth-hz", type=float, default=4_000.0)
    parser.add_argument("--duration-ms", type=float, default=5.0)
    parser.add_argument("--gap-ms", type=float, default=25.0)
    parser.add_argument("--temp-c", type=float, default=25.0)
    parser.add_argument("--baseline-m", type=float, default=0.14)
    parser.add_argument("--out-json", type=Path, default=None)
    args = parser.parse_args()

    sr, samples = load_wav_mono_float(args.wav_path)
    chirp_cfg = ChirpConfig(
        sample_rate_hz=sr,
        f0_hz=args.f0_hz,
        bandwidth_hz=args.bandwidth_hz,
        chirp_duration_s=args.duration_ms * 1e-3,
        inter_chirp_gap_s=args.gap_ms * 1e-3,
    )
    verify_cfg = SonarVerifyConfig(
        temperature_c=args.temp_c,
        speaker_mic_baseline_m=args.baseline_m,
    )
    result = verify_up_down_recording(samples, chirp_cfg, verify_cfg)
    payload = json.dumps(result.to_dict(), indent=2)
    print(payload)
    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(payload + "\n", encoding="utf-8")
    return 0 if result.accepted else 1


if __name__ == "__main__":
    raise SystemExit(main())
