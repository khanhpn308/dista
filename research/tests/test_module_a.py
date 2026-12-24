"""Unit tests for Module A Active Sonar DSP and CRLB/ZZB bounds."""

from __future__ import annotations

import math

import numpy as np
import pytest
from scipy.signal import correlate, hilbert

from dista_research.bounds import (
    chirp_rms_bandwidth_hz,
    crlb_delay_variance_s2,
    delay_std_to_distance_m,
    run_monte_carlo_snr_sweep,
    zzb_delay_variance_s2,
)
from dista_research.chirp import generate_down_chirp, generate_up_chirp, speed_of_sound_mps
from dista_research.config import SonarDspConfig
from dista_research.sonar_dsp import (
    FftMatchedFilter,
    SonarDspPipeline,
    check_raw_clipping,
    complex_omp_resolve,
    interp_analytic_template,
    os_cfar_detect,
)


def _fractional_shift_fft(sig: np.ndarray, delay_samples: float) -> np.ndarray:
    n = sig.size
    freqs = np.fft.rfftfreq(n, d=1.0)
    phase = np.exp(-2j * math.pi * freqs * delay_samples)
    return np.asarray(np.fft.irfft(np.fft.rfft(sig) * phase, n=n), dtype=np.float64)


def _make_pair_frame(
    cfg: SonarDspConfig,
    dp_up_idx: int = 200,
    frame_len: int = 10_000,
) -> tuple[np.ndarray, np.ndarray, int]:
    dp_down_idx = dp_up_idx + cfg.inter_pair_samples
    up_ref = generate_up_chirp(cfg.chirp).astype(np.float64)
    down_ref = generate_down_chirp(cfg.chirp).astype(np.float64)
    tx_up = np.zeros(frame_len, dtype=np.float64)
    tx_down = np.zeros(frame_len, dtype=np.float64)
    tx_up[dp_up_idx : dp_up_idx + up_ref.size] = up_ref
    tx_down[dp_down_idx : dp_down_idx + down_ref.size] = down_ref
    return tx_up, tx_down, dp_down_idx


def test_config_validation_and_reference_fwhm() -> None:
    cfg = SonarDspConfig()
    assert cfg.fft_size == 16_384
    assert cfg.period_samples == 7_680
    assert cfg.cfar_rank_ratio == pytest.approx(0.75)
    assert cfg.cfar_alpha == pytest.approx(1.30)

    mf = FftMatchedFilter(cfg)
    assert mf.reference_fwhm_samples == pytest.approx(31.09, abs=0.25)

    with pytest.raises(ValueError, match="power of two"):
        SonarDspConfig(fft_size=12_000)
    with pytest.raises(ValueError, match="cfar_rank_ratio"):
        SonarDspConfig(cfar_rank_ratio=1.0)
    with pytest.raises(ValueError, match="motion_stack_size"):
        SonarDspConfig(static_stack_size=3, motion_stack_size=4)


def test_fft_matched_filter_matches_scipy_and_gcc_phat_mode() -> None:
    cfg = SonarDspConfig()
    mf = FftMatchedFilter(cfg)
    tx_up, tx_down, _ = _make_pair_frame(cfg)
    rx = 0.5 * (tx_up + tx_down) + 0.08 * _fractional_shift_fft(tx_up, 400.0)

    _, env_fft = mf.correlate_analytic(rx, is_up=True, use_gcc_phat=False)
    up_ref = generate_up_chirp(cfg.chirp).astype(np.float64)
    env_scipy = np.abs(hilbert(correlate(rx, up_ref, mode="valid", method="fft")))
    # Interior region away from bandpass truncation edges should agree closely.
    corr = float(np.corrcoef(env_fft[:1500], env_scipy[:1500])[0, 1])
    assert corr > 0.9999

    # GCC-PHAT preserves exact peak locations (DP at 200 and echo at 600).
    _, env_gcc = mf.correlate_analytic(rx, is_up=True, use_gcc_phat=True)
    assert int(np.argmax(env_gcc[:300])) == 200
    assert abs(int(np.argmax(env_gcc[500:700])) + 500 - 600) <= 1


def test_clipping_gate_rejects_saturation_and_non_finite() -> None:
    cfg = SonarDspConfig()
    pipe = SonarDspPipeline(cfg)

    clipped = np.zeros(10_000, dtype=np.float32)
    clipped[500] = 0.95
    ok, max_abs = check_raw_clipping(clipped, cfg.clip_threshold_ratio, cfg.full_scale_amplitude)
    assert ok is False
    assert max_abs == pytest.approx(0.95)
    out = pipe.process_frame(clipped)
    assert out.is_unclipped is False
    assert out.candidates == ()

    bad_nan = np.zeros(10_000, dtype=np.float32)
    bad_nan[12] = np.nan
    out_nan = pipe.process_frame(bad_nan)
    assert out_nan.is_unclipped is False
    assert out_nan.candidates == ()


def test_os_cfar_immune_to_strong_clutter_masking() -> None:
    cfg = SonarDspConfig()
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    sr = float(cfg.chirp.sample_rate_hz)
    rng = np.random.default_rng(101)

    tx_up, tx_down, dp_down_idx = _make_pair_frame(cfg)
    tx = tx_up + tx_down
    clutter_lag = (2.0 * 0.85 - cfg.speaker_mic_baseline_m) / c_mps * sr
    wall_lag = (2.0 * 2.20 - cfg.speaker_mic_baseline_m) / c_mps * sr
    rx = (
        0.45 * tx
        + 0.08 * _fractional_shift_fft(tx, clutter_lag)  # ~-15 dB rel DP
        + 0.016 * _fractional_shift_fft(tx, wall_lag)  # ~-29 dB rel DP
        + rng.normal(0.0, 0.001, size=tx.size)
    )

    pipe = SonarDspPipeline(cfg)
    out = pipe.process_frame(rx, dp_up_hint=200, dp_down_hint=dp_down_idx, enable_omp=False)
    assert out.is_unclipped is True
    assert len(out.candidates) >= 2
    assert any(abs(c.distance_m - 2.20) < 0.01 for c in out.candidates)
    assert any(abs(c.distance_m - 0.85) < 0.01 for c in out.candidates)
    # Direct path exclusion (1.5 ms) must prevent any ~0.23 m ring-down candidate.
    assert all(c.distance_m >= cfg.min_wall_distance_m - 0.02 for c in out.candidates)


@pytest.mark.parametrize("v_r_mps", [-0.5, 0.0, 0.3, 0.5])
def test_doppler_cancellation_with_time_scaled_echoes(v_r_mps: float) -> None:
    cfg = SonarDspConfig()
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    fs = float(cfg.chirp.sample_rate_hz)
    true_distance_m = 1.50
    dp_up_idx = 200
    dp_down_idx = dp_up_idx + cfg.inter_pair_samples
    frame_len = 10_000

    # Continuous-time Doppler time-scaling: t_rx = alpha * (t - tau_0) with alpha = 1 + 2*v_r/c.
    alpha = 1.0 + 2.0 * v_r_mps / c_mps
    t = np.arange(frame_len, dtype=np.float64) / fs
    tau_dp_up = dp_up_idx / fs
    tau_dp_down = dp_down_idx / fs
    tau_wall_0 = (2.0 * true_distance_m - cfg.speaker_mic_baseline_m) / c_mps
    dur = cfg.chirp.chirp_duration_s
    mu = cfg.chirp.sweep_rate_hz_per_s
    f0 = cfg.chirp.f0_hz
    f1 = cfg.chirp.f1_hz
    amp = cfg.chirp.amplitude

    def eval_chirp(tau_local: np.ndarray, is_up: bool) -> np.ndarray:
        out = np.zeros_like(tau_local)
        mask = (tau_local >= 0.0) & (tau_local <= dur)
        tl = tau_local[mask]
        win = 0.5 * (1.0 - np.cos(2.0 * math.pi * tl / dur))
        if is_up:
            phase = 2.0 * math.pi * (f0 * tl + 0.5 * mu * tl * tl)
        else:
            phase = 2.0 * math.pi * (f1 * tl - 0.5 * mu * tl * tl)
        out[mask] = amp * win * np.cos(phase)
        return out

    rx_dp = 0.45 * (eval_chirp(t - tau_dp_up, True) + eval_chirp(t - tau_dp_down, False))
    # Reference true_distance_m at chirp midpoint (t_emit + 0.5*dur) so the moving wall
    # is at exactly 1.500 m when the pulse envelope peaks.
    mid_offset_s = ((alpha - 1.0) / alpha) * (0.5 * dur)
    t_echo_up = tau_dp_up + tau_wall_0 + mid_offset_s
    t_echo_down = tau_dp_down + tau_wall_0 + mid_offset_s
    rx_wall = 0.06 * (
        eval_chirp(alpha * (t - t_echo_up), True) + eval_chirp(alpha * (t - t_echo_down), False)
    )
    rx = rx_dp + rx_wall

    pipe = SonarDspPipeline(cfg)
    out = pipe.process_frame(
        rx,
        v_r_hint_mps=v_r_mps,
        dp_up_hint=dp_up_idx,
        dp_down_hint=dp_down_idx,
        enable_omp=False,
    )
    assert len(out.candidates) >= 1
    best = min(out.candidates, key=lambda c: abs(c.distance_m - true_distance_m))
    assert abs(best.distance_m - true_distance_m) < 0.01
    assert abs(best.radial_vel_mps - v_r_mps) < 0.05


def test_adaptive_median_stacking_static_vs_moving() -> None:
    cfg = SonarDspConfig()
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    sr = float(cfg.chirp.sample_rate_hz)
    rng = np.random.default_rng(7)
    tx_up, tx_down, dp_down_idx = _make_pair_frame(cfg)
    tx = tx_up + tx_down

    # Part A: Static with strong impulse burst on period 3 -> M=5 rejects outlier cleanly.
    wall_lag = (2.0 * 1.40 - cfg.speaker_mic_baseline_m) / c_mps * sr
    clean = (
        0.45 * tx
        + 0.05 * _fractional_shift_fft(tx, wall_lag)
        + rng.normal(0.0, 0.002, size=tx.size)
    )
    burst = clean.copy()
    burst[500:4500] += rng.normal(0.0, 0.12, size=4000)

    pipe_static = SonarDspPipeline(cfg)
    out_s = None
    for k in range(5):
        frame = burst if k == 2 else clean
        out_s = pipe_static.process_frame(
            frame, dp_up_hint=200, dp_down_hint=dp_down_idx, enable_omp=False
        )
    assert out_s is not None
    assert out_s.stack_depth_used == 5
    assert any(abs(c.distance_m - 1.40) < 0.01 for c in out_s.candidates)

    # Part B: Moving away (final_dist increases -> closing v_r = -0.30 m/s) -> adaptive M=1.
    pipe_mov = SonarDspPipeline(cfg)
    out_m = None
    final_dist = 1.0
    for k in range(5):
        final_dist = 1.0 + k * 0.30 * cfg.period_s
        lag_k = (2.0 * final_dist - cfg.speaker_mic_baseline_m) / c_mps * sr
        frame_k = (
            0.45 * tx
            + 0.06 * _fractional_shift_fft(tx, lag_k)
            + rng.normal(0.0, 0.001, size=tx.size)
        )
        out_m = pipe_mov.process_frame(
            frame_k,
            v_r_hint_mps=-0.30,
            dp_up_hint=200,
            dp_down_hint=dp_down_idx,
            enable_omp=False,
        )
    assert out_m is not None
    assert out_m.stack_depth_used == 1
    assert any(abs(c.distance_m - final_dist) < 0.015 for c in out_m.candidates)


@pytest.mark.parametrize("rel_phase_deg", [0.0, 90.0, 135.0])
def test_complex_omp_resolves_two_close_paths_any_phase(rel_phase_deg: float) -> None:
    cfg = SonarDspConfig()
    mf = FftMatchedFilter(cfg)
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    sr = float(cfg.chirp.sample_rate_hz)

    sep_m = 0.060  # 6.0 cm < Hann FWHM_0 (~11.2 cm)
    delta_samples = (2.0 * sep_m) / c_mps * sr
    tau1 = -0.5 * delta_samples
    tau2 = 0.5 * delta_samples
    half_gate = cfg.omp_gate_half_samples
    rel_n = np.arange(-half_gate, half_gate + 1, dtype=np.float64)
    fc_norm = cfg.chirp.fc_hz / sr

    phase_factor = np.exp(1j * math.radians(rel_phase_deg))
    gate = (
        interp_analytic_template(mf.auto_corr_up, mf.auto_corr_up_center, rel_n, tau1, fc_norm)
        + 0.80
        * phase_factor
        * interp_analytic_template(mf.auto_corr_up, mf.auto_corr_up_center, rel_n, tau2, fc_norm)
    ).astype(np.complex64)
    resolved = complex_omp_resolve(gate, half_gate, mf.auto_corr_up, mf.auto_corr_up_center, cfg)
    assert len(resolved) >= 2
    est_taus = sorted([p - half_gate for p, _ in resolved[:2]])
    assert abs(est_taus[0] - tau1) * 0.5 * c_mps / sr < 0.015
    assert abs(est_taus[1] - tau2) * 0.5 * c_mps / sr < 0.015


def test_crlb_zzb_invariants_and_monte_carlo() -> None:
    bw = 4_000.0
    c_mps = speed_of_sound_mps(25.0)
    assert chirp_rms_bandwidth_hz(bw) == pytest.approx(bw / math.sqrt(12.0))

    gate_s = 0.010
    for snr_db in [-5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 30.0]:
        snr_lin = 10.0 ** (snr_db / 10.0)
        v_crlb = crlb_delay_variance_s2(snr_lin, bw)
        v_zzb = zzb_delay_variance_s2(snr_lin, bw, gate_s)
        assert v_zzb >= v_crlb

    # High-SNR asymptotic convergence: ZZB / CRLB -> 1.0.
    snr_hi = 10.0 ** (30.0 / 10.0)
    assert zzb_delay_variance_s2(snr_hi, bw, gate_s) == pytest.approx(
        crlb_delay_variance_s2(snr_hi, bw), rel=1e-4
    )
    # At 20 dB SNR, theoretical CRLB range std ~ 2.39 mm.
    crlb_20db_m = delay_std_to_distance_m(math.sqrt(crlb_delay_variance_s2(100.0, bw)), c_mps)
    assert crlb_20db_m == pytest.approx(0.00239, abs=0.0001)

    report = run_monte_carlo_snr_sweep([16.0, 20.0], n_trials=100, seed=42)
    assert len(report.points) == 2
    assert report.seed == 42
    for pt in report.points:
        assert pt.outlier_rate == 0.0
        assert pt.rmse_m < 2.5 * pt.crlb_m


def test_os_cfar_detect_respects_dp_exclusion_and_nms() -> None:
    cfg = SonarDspConfig()
    env = np.full(1500, 0.01, dtype=np.float64)
    env[100] = 2.0  # Direct path
    env[130] = 0.5  # Inside DP guard -> must NOT appear
    env[500] = 0.2
    env[510] = 0.15  # Within NMS radius of 500 -> suppressed
    env[900] = 0.12

    cands = os_cfar_detect(env, dp_idx=100, search_lo=172, search_hi=1400, cfg=cfg)
    idxs = [c.sample_idx for c in cands]
    assert idxs == [500, 900]


def test_process_recording_multi_hop_zero_drift() -> None:
    """Regression test for P2 #6: exact valid-mode hop (fft_size - chirp_n + 1) has zero drift."""
    from dista_research.sonar_dsp import process_recording

    cfg = SonarDspConfig()
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    fs = float(cfg.chirp.sample_rate_hz)
    period_n = cfg.period_samples
    wall_lag = (2.0 * 1.50 - cfg.speaker_mic_baseline_m) / c_mps * fs

    tx_up, tx_down, _ = _make_pair_frame(cfg, dp_up_idx=200, frame_len=period_n)
    one_tx = tx_up + tx_down
    one_period = 0.45 * one_tx + 0.06 * _fractional_shift_fft(one_tx, wall_lag)
    # 10 periods = 76800 samples (> 5 FFT hops of 14465 samples).
    stream = np.tile(one_period, 10).astype(np.float32)

    outs = process_recording(stream, cfg, enable_omp=False)
    assert len(outs) >= 8
    last = outs[-1]
    assert last.dp_up is not None
    assert last.dp_down is not None
    assert any(abs(c.distance_m - 1.50) < 0.015 for c in last.candidates)
