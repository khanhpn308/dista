"""Theoretical delay/range bounds (CRLB & ZZB) and Monte-Carlo evaluator (Proposal §1.9)."""

from __future__ import annotations

import math
import subprocess
from dataclasses import asdict, dataclass
from typing import Any

import numpy as np
import scipy
from scipy.special import erfc, gammainc

from dista_research.chirp import generate_up_chirp, speed_of_sound_mps
from dista_research.config import ChirpConfig, SonarDspConfig
from dista_research.sonar_dsp import FftMatchedFilter
from dista_research.sonar_verify import parabolic_peak_interp


def chirp_rms_bandwidth_hz(bandwidth_hz: float) -> float:
    """Return RMS bandwidth beta_rms = B / sqrt(12) for flat-spectrum LFM chirp."""
    if not math.isfinite(bandwidth_hz) or bandwidth_hz <= 0.0:
        raise ValueError("bandwidth_hz must be finite and positive")
    return bandwidth_hz / math.sqrt(12.0)


def crlb_delay_variance_s2(snr_out_linear: float, bandwidth_hz: float) -> float:
    """Cramer-Rao Lower Bound on delay variance (Proposal §1.9).

    sigma_tau^2 >= 1 / (4 * pi^2 * chi_out * beta_rms^2), beta_rms = B / sqrt(12).
    """
    if not math.isfinite(snr_out_linear) or snr_out_linear <= 0.0:
        raise ValueError("snr_out_linear must be finite and positive")
    beta_rms = chirp_rms_bandwidth_hz(bandwidth_hz)
    return 1.0 / (4.0 * math.pi * math.pi * snr_out_linear * beta_rms * beta_rms)


def zzb_delay_variance_s2(
    snr_out_linear: float,
    bandwidth_hz: float,
    gate_duration_s: float,
) -> float:
    """Ziv-Zakai Bound on delay variance for real LFM chirp (Proposal §1.9).

    Uses the regularized lower incomplete gamma P(3/2, chi_out / (4*sqrt(2))) =
    scipy.special.gammainc(1.5, chi_out / (4*sqrt(2))) so that at high SNR
    the erfc prior-error term vanishes and P(3/2, x) -> 1, converging smoothly
    to the CRLB (matching Bell et al. 1997 / Chazan-Zakai-Ziv normalization).
    """
    if not math.isfinite(snr_out_linear) or snr_out_linear <= 0.0:
        raise ValueError("snr_out_linear must be finite and positive")
    if not math.isfinite(gate_duration_s) or gate_duration_s <= 0.0:
        raise ValueError("gate_duration_s must be finite and positive")

    crlb_var = crlb_delay_variance_s2(snr_out_linear, bandwidth_hz)
    prior_term = (gate_duration_s * gate_duration_s / 12.0) * float(
        erfc(math.sqrt(snr_out_linear / 4.0))
    )
    local_term = crlb_var * float(gammainc(1.5, snr_out_linear / (4.0 * math.sqrt(2.0))))
    return max(crlb_var, prior_term + local_term)


def delay_std_to_distance_m(sigma_tau_s: float, speed_of_sound: float) -> float:
    """Convert one-way/round-trip delay std (s) to wall distance std: sigma_d = 0.5 * c * sigma."""
    if not math.isfinite(sigma_tau_s) or sigma_tau_s < 0.0:
        raise ValueError("sigma_tau_s must be finite and non-negative")
    if not math.isfinite(speed_of_sound) or speed_of_sound <= 0.0:
        raise ValueError("speed_of_sound must be finite and positive")
    return 0.5 * speed_of_sound * sigma_tau_s


@dataclass(frozen=True)
class SnrSweepPoint:
    """Monte-Carlo delay/range accuracy summary at a single matched-filter output SNR."""

    snr_out_db: float
    n_trials: int
    rmse_m: float
    mae_m: float
    p95_m: float
    outlier_rate: float
    crlb_m: float
    zzb_m: float


@dataclass(frozen=True)
class MonteCarloSweepReport:
    """Reproducible Monte-Carlo sweep report with full provenance metadata."""

    git_sha: str
    seed: int
    python_numpy_version: str
    scipy_version: str
    config: dict[str, Any]
    points: tuple[SnrSweepPoint, ...]


def _git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def run_monte_carlo_snr_sweep(
    snr_out_db_list: list[float] | tuple[float, ...],
    *,
    n_trials: int = 100,
    seed: int = 42,
    true_delay_samples: float = 200.0,
    gate_half_samples: int = 240,
    chirp_cfg: ChirpConfig | None = None,
    temperature_c: float = 25.0,
    outlier_thresh_m: float = 0.10,
) -> MonteCarloSweepReport:
    """Evaluate empirical single-chirp matched-filter RMSE vs CRLB and ZZB."""
    if n_trials < 1:
        raise ValueError("n_trials must be >= 1")
    eff_chirp = ChirpConfig() if chirp_cfg is None else chirp_cfg
    dsp_cfg = SonarDspConfig(chirp=eff_chirp, fft_size=8_192, temperature_c=temperature_c)
    mf = FftMatchedFilter(dsp_cfg)
    c_mps = speed_of_sound_mps(temperature_c)
    fs = float(eff_chirp.sample_rate_hz)

    up_ref = generate_up_chirp(eff_chirp).astype(np.float64)
    signal_energy = float(np.sum(up_ref * up_ref))

    frame_len = eff_chirp.num_samples + math.ceil(true_delay_samples) + 2 * gate_half_samples
    if frame_len > dsp_cfg.fft_size:
        raise ValueError("frame_len exceeds fft_size=8192 for Monte-Carlo sweep")

    # Synthesize exact delayed echo via fractional Fourier shift so zero interpolation bias leaks.
    freqs = np.fft.rfftfreq(frame_len, d=1.0)
    base_sig = np.zeros(frame_len, dtype=np.float64)
    base_sig[: up_ref.size] = up_ref
    shift_phase = np.exp(-2j * math.pi * freqs * true_delay_samples)
    echo_clean = np.fft.irfft(np.fft.rfft(base_sig) * shift_phase, n=frame_len)

    gate_lo = max(0, round(true_delay_samples) - gate_half_samples)
    gate_hi = min(
        frame_len - eff_chirp.num_samples + 1,
        round(true_delay_samples) + gate_half_samples + 1,
    )
    gate_duration_s = float(gate_hi - gate_lo) / fs

    rng = np.random.default_rng(seed)
    points: list[SnrSweepPoint] = []

    for snr_db in snr_out_db_list:
        snr_lin = 10.0 ** (snr_db / 10.0)
        # For real signal s with energy E in AWGN variance sigma^2, the analytic
        # matched-filter output has peak E and Re/Im noise variance E * sigma^2 each,
        # so SNR_out = E / sigma^2 (Proposal §1.9).
        noise_std = math.sqrt(signal_energy / snr_lin)
        err_m = np.empty(n_trials, dtype=np.float64)
        for trial in range(n_trials):
            rx = echo_clean + rng.normal(0.0, noise_std, size=frame_len)
            _, env = mf.correlate_analytic(rx, is_up=True, use_gcc_phat=False)
            local_env = env[gate_lo:gate_hi]
            peak_idx = int(np.argmax(local_env))
            sub_idx = float(gate_lo) + parabolic_peak_interp(local_env, peak_idx)
            delay_err_s = (sub_idx - true_delay_samples) / fs
            err_m[trial] = 0.5 * c_mps * delay_err_s

        abs_err = np.abs(err_m)
        crlb_s = math.sqrt(crlb_delay_variance_s2(snr_lin, eff_chirp.bandwidth_hz))
        zzb_s = math.sqrt(zzb_delay_variance_s2(snr_lin, eff_chirp.bandwidth_hz, gate_duration_s))
        points.append(
            SnrSweepPoint(
                snr_out_db=float(snr_db),
                n_trials=n_trials,
                rmse_m=float(np.sqrt(np.mean(err_m * err_m))),
                mae_m=float(np.mean(abs_err)),
                p95_m=float(np.percentile(abs_err, 95)),
                outlier_rate=float(np.mean(abs_err > outlier_thresh_m)),
                crlb_m=delay_std_to_distance_m(crlb_s, c_mps),
                zzb_m=delay_std_to_distance_m(zzb_s, c_mps),
            )
        )

    return MonteCarloSweepReport(
        git_sha=_git_sha(),
        seed=seed,
        python_numpy_version=np.__version__,
        scipy_version=scipy.__version__,
        config={
            "chirp": asdict(eff_chirp),
            "temperature_c": temperature_c,
            "true_delay_samples": true_delay_samples,
            "gate_duration_s": gate_duration_s,
            "outlier_thresh_m": outlier_thresh_m,
        },
        points=tuple(points),
    )
