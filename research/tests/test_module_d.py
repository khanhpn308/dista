"""Unit tests for Module D chirp generation, Doppler cancellation, and 0.5-3 m verification."""

from __future__ import annotations

import numpy as np
import pytest

from dista_research.chirp import (
    generate_down_chirp,
    generate_up_chirp,
    generate_up_down_pair,
    speed_of_sound_mps,
)
from dista_research.config import ChirpConfig, SonarVerifyConfig
from dista_research.sonar_verify import (
    parabolic_peak_interp,
    verify_multi_period_recording,
    verify_up_down_recording,
)


def _fractional_delay(signal: np.ndarray, delay_samples: float) -> np.ndarray:
    """Shift a real signal by fractional delay via exact FFT linear phase shift."""
    n_fft = int(2 ** np.ceil(np.log2(signal.size + int(np.ceil(delay_samples)) + 256)))
    freqs = np.fft.rfftfreq(n_fft)
    spec = np.fft.rfft(signal, n=n_fft)
    shifted = spec * np.exp(-2j * np.pi * freqs * delay_samples)
    return np.asarray(np.fft.irfft(shifted, n=n_fft), dtype=np.float64)


def test_speed_of_sound_matches_proposal() -> None:
    assert speed_of_sound_mps(0.0) == pytest.approx(331.3, abs=1e-6)
    assert speed_of_sound_mps(25.0) == pytest.approx(346.45, abs=1e-6)


def test_chirp_config_validation() -> None:
    with pytest.raises(ValueError, match="Nyquist"):
        ChirpConfig(sample_rate_hz=48_000, f0_hz=20_000.0, bandwidth_hz=5_000.0)
    with pytest.raises(ValueError, match="amplitude"):
        ChirpConfig(amplitude=0.0)


def test_up_down_pair_shape_and_bounds() -> None:
    cfg = ChirpConfig()
    pair = generate_up_down_pair(cfg)
    assert pair.shape == (2 * cfg.num_samples + cfg.gap_samples,)
    assert np.all(np.isfinite(pair))
    assert float(np.max(np.abs(pair))) <= cfg.amplitude + 1e-6


def test_parabolic_interpolation_sub_sample_accuracy() -> None:
    true_peak = 42.37
    x = np.arange(100, dtype=np.float64)
    env = 10.0 - 0.5 * (x - true_peak) ** 2
    est = parabolic_peak_interp(env, round(true_peak))
    assert abs(est - true_peak) < 1e-3


@pytest.mark.parametrize("true_distance_m", [0.5, 1.0, 2.0, 3.0])
def test_echo_recovery_across_acceptance_distances(true_distance_m: float) -> None:
    """Verify Direct Path + Wall Reflection recovery within < 1 cm at 0.5, 1, 2, 3 m."""
    rng = np.random.default_rng(12345)
    chirp_cfg = ChirpConfig(chirp_duration_s=0.005, inter_chirp_gap_s=0.025)
    verify_cfg = SonarVerifyConfig(
        temperature_c=25.0, speaker_mic_baseline_m=0.14, expected_period_s=0.060
    )
    c_mps = speed_of_sound_mps(verify_cfg.temperature_c)

    pair = generate_up_down_pair(chirp_cfg).astype(np.float64)
    dp_delay_s = 0.008  # Android software buffer latency + acoustic LOS
    dp_samples = dp_delay_s * chirp_cfg.sample_rate_hz
    wall_extra_s = (2.0 * true_distance_m - verify_cfg.speaker_mic_baseline_m) / c_mps
    wall_samples = (dp_delay_s + wall_extra_s) * chirp_cfg.sample_rate_hz

    rx_dp = _fractional_delay(pair, dp_samples) * 0.45
    rx_wall = _fractional_delay(pair, wall_samples) * 0.12
    n = max(rx_dp.size, rx_wall.size)
    rx = np.zeros(n, dtype=np.float64)
    rx[: rx_dp.size] += rx_dp
    rx[: rx_wall.size] += rx_wall
    rx += rng.normal(0.0, 0.002, size=n)

    result = verify_up_down_recording(rx, chirp_cfg, verify_cfg)
    assert result.accepted is True
    assert result.is_unclipped is True
    assert result.estimated_distance_m is not None
    assert abs(result.estimated_distance_m - true_distance_m) < 0.01


def test_clipping_is_flagged_and_rejected() -> None:
    chirp_cfg = ChirpConfig()
    verify_cfg = SonarVerifyConfig()
    pair = generate_up_down_pair(chirp_cfg).astype(np.float64)
    rx = np.clip(pair * 3.0, -1.0, 1.0)
    rx = np.pad(rx, (200, 1600))
    result = verify_up_down_recording(rx, chirp_cfg, verify_cfg)
    assert result.is_unclipped is False
    assert result.accepted is False


def test_doppler_first_order_cancellation() -> None:
    """Confirm Up-Down chirp pair cancels 1st-order Doppler shift and estimates radial velocity."""
    chirp_cfg = ChirpConfig(chirp_duration_s=0.005, inter_chirp_gap_s=0.025)
    verify_cfg = SonarVerifyConfig(
        temperature_c=25.0, speaker_mic_baseline_m=0.14, expected_period_s=0.060
    )
    c_mps = speed_of_sound_mps(verify_cfg.temperature_c)
    true_dist_m = 1.50
    vr_mps = 0.50

    # Opposite-sign Doppler lag shift per Proposal §1.2:
    # delta_tau_D^+- ~= -/+ (f_c / mu) * (2 * v_r / c)
    doppler_shift_s = (chirp_cfg.fc_hz / chirp_cfg.sweep_rate_hz_per_s) * (2.0 * vr_mps / c_mps)

    dp_s = 0.008
    extra_s = (2.0 * true_dist_m - verify_cfg.speaker_mic_baseline_m) / c_mps
    up = generate_up_chirp(chirp_cfg).astype(np.float64)
    down = generate_down_chirp(chirp_cfg).astype(np.float64)
    gap = np.zeros(chirp_cfg.gap_samples, dtype=np.float64)
    pair = np.concatenate([up, gap, down])

    rx_dp = _fractional_delay(pair, dp_s * chirp_cfg.sample_rate_hz) * 0.45
    up_wall = _fractional_delay(up, (dp_s + extra_s - doppler_shift_s) * chirp_cfg.sample_rate_hz)
    down_wall = _fractional_delay(
        down,
        (dp_s + extra_s + doppler_shift_s) * chirp_cfg.sample_rate_hz
        + chirp_cfg.num_samples
        + chirp_cfg.gap_samples,
    )
    n = max(rx_dp.size, up_wall.size, down_wall.size)
    rx = np.zeros(n, dtype=np.float64)
    rx[: rx_dp.size] += rx_dp
    rx[: up_wall.size] += up_wall * 0.12
    rx[: down_wall.size] += down_wall * 0.12

    result = verify_up_down_recording(rx, chirp_cfg, verify_cfg)
    assert result.accepted is True
    assert result.estimated_distance_m is not None
    assert result.estimated_radial_vel_mps is not None
    assert abs(result.estimated_distance_m - true_dist_m) < 0.015
    assert abs(result.estimated_radial_vel_mps - vr_mps) < 0.08


@pytest.mark.parametrize("true_distance_m", [0.5, 1.0, 2.0, 3.0])
def test_multi_period_median_stacking_rejects_outlier_and_recovers_wall(
    true_distance_m: float,
) -> None:
    """Verify multi-period median stacking (Proposal §1.2) recovers wall even with impulse burst."""
    rng = np.random.default_rng(2026)
    chirp_cfg = ChirpConfig(chirp_duration_s=0.005, inter_chirp_gap_s=0.025)
    verify_cfg = SonarVerifyConfig(
        temperature_c=25.0, speaker_mic_baseline_m=0.14, expected_period_s=0.060
    )
    c_mps = speed_of_sound_mps(verify_cfg.temperature_c)
    period_n = round(verify_cfg.expected_period_s * chirp_cfg.sample_rate_hz)

    pair = generate_up_down_pair(chirp_cfg).astype(np.float64)
    unit = np.zeros(period_n, dtype=np.float64)
    unit[: pair.size] = pair
    num_periods = 12
    tx_stream = np.tile(unit, num_periods)

    dp_samples = 0.004 * chirp_cfg.sample_rate_hz
    wall_extra_s = (2.0 * true_distance_m - verify_cfg.speaker_mic_baseline_m) / c_mps
    wall_samples = (0.004 + wall_extra_s) * chirp_cfg.sample_rate_hz

    rx_dp = _fractional_delay(tx_stream, dp_samples)[: tx_stream.size] * 0.40
    rx_wall = _fractional_delay(tx_stream, wall_samples)[: tx_stream.size] * 0.06
    rx = rx_dp + rx_wall + rng.normal(0.0, 0.004, size=tx_stream.size)
    # Inject a strong transient disturbance in one period; median stacking must ignore it.
    rx[5 * period_n : 6 * period_n] += rng.normal(0.0, 0.15, size=period_n)

    result = verify_multi_period_recording(rx, chirp_cfg, verify_cfg)
    assert result.accepted is True
    assert result.is_unclipped is True
    assert result.estimated_distance_m is not None
    assert abs(result.estimated_distance_m - true_distance_m) < 0.01


@pytest.mark.parametrize("num_periods", [12, 13])
def test_multi_period_stacking_handles_period_boundary_wrap(num_periods: int) -> None:
    """Regression test for P1-01: DP straddling 0 / period_samples - 1 must not drop periods."""
    rng = np.random.default_rng(77)
    chirp_cfg = ChirpConfig(chirp_duration_s=0.005, inter_chirp_gap_s=0.025)
    verify_cfg = SonarVerifyConfig(
        temperature_c=25.0, speaker_mic_baseline_m=0.14, expected_period_s=0.060
    )
    c_mps = speed_of_sound_mps(verify_cfg.temperature_c)
    period_n = round(verify_cfg.expected_period_s * chirp_cfg.sample_rate_hz)

    pair = generate_up_down_pair(chirp_cfg).astype(np.float64)
    unit = np.zeros(period_n, dtype=np.float64)
    unit[: pair.size] = pair
    tx_stream = np.tile(unit, num_periods)

    # Place DP at period_n - 0.3 so noise splits peaks across 2879 and 0.
    dp_samples = float(period_n) - 0.3
    true_distance_m = 1.50
    wall_extra_s = (2.0 * true_distance_m - verify_cfg.speaker_mic_baseline_m) / c_mps
    wall_samples = dp_samples + wall_extra_s * chirp_cfg.sample_rate_hz

    rx_dp = _fractional_delay(tx_stream, dp_samples)[: tx_stream.size] * 0.40
    rx_wall = _fractional_delay(tx_stream, wall_samples)[: tx_stream.size] * 0.05
    rx = rx_dp + rx_wall + rng.normal(0.0, 0.003, size=tx_stream.size)
    rx[5 * period_n : 6 * period_n] += rng.normal(0.0, 0.20, size=period_n)

    result = verify_multi_period_recording(rx, chirp_cfg, verify_cfg)
    assert result.accepted is True
    assert result.estimated_distance_m is not None
    assert abs(result.estimated_distance_m - true_distance_m) < 0.01


@pytest.mark.parametrize(
    ("true_distance_m", "gap_s", "period_s"),
    [
        (4.2, 0.025, 0.060),
        (2.0, 0.025, 0.050),
        (1.5, 0.015, 0.060),
    ],
)
def test_multi_period_stacking_prevents_inter_chirp_crosstalk(
    true_distance_m: float, gap_s: float, period_s: float
) -> None:
    """Regression test for P1-02: weak -28 dB wall echoes near chirp gaps remain clean."""
    chirp_cfg = ChirpConfig(chirp_duration_s=0.005, inter_chirp_gap_s=gap_s)
    verify_cfg = SonarVerifyConfig(
        temperature_c=25.0, speaker_mic_baseline_m=0.14, expected_period_s=period_s
    )
    c_mps = speed_of_sound_mps(verify_cfg.temperature_c)
    period_n = round(period_s * chirp_cfg.sample_rate_hz)

    pair = generate_up_down_pair(chirp_cfg).astype(np.float64)
    unit = np.zeros(period_n, dtype=np.float64)
    unit[: pair.size] = pair
    tx_stream = np.tile(unit, 10)

    dp_samples = 0.004 * chirp_cfg.sample_rate_hz
    wall_extra_s = (2.0 * true_distance_m - verify_cfg.speaker_mic_baseline_m) / c_mps
    wall_samples = dp_samples + wall_extra_s * chirp_cfg.sample_rate_hz

    rx_dp = _fractional_delay(tx_stream, dp_samples)[: tx_stream.size] * 0.45
    rx_wall = _fractional_delay(tx_stream, wall_samples)[: tx_stream.size] * 0.018  # -28 dB rel DP
    rx = rx_dp + rx_wall

    result = verify_multi_period_recording(rx, chirp_cfg, verify_cfg)
    assert result.accepted is True
    assert result.estimated_distance_m is not None
    assert abs(result.estimated_distance_m - true_distance_m) < 0.015
