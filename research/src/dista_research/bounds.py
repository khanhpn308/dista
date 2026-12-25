"""Theoretical delay/range bounds (CRLB & ZZB) and Monte-Carlo evaluator (Proposal §1.9)."""

from __future__ import annotations

import math
import subprocess
from dataclasses import asdict, dataclass
from typing import Any

import numpy as np
import scipy
from numpy.typing import NDArray
from scipy.special import erfc, gammainc

from dista_research.chirp import generate_up_chirp, speed_of_sound_mps
from dista_research.config import ChirpConfig, SonarDspConfig
from dista_research.sonar_dsp import FftMatchedFilter
from dista_research.sonar_verify import parabolic_peak_interp

Float64Array = NDArray[np.float64]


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


def spectral_rms_bandwidth_hz(
    signal: NDArray[np.float64] | NDArray[np.float32],
    sample_rate_hz: float,
) -> float:
    """Compute RMS bandwidth beta_rms from the one-sided real FFT power spectrum (Spec §7.2)."""
    if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0.0:
        raise ValueError("sample_rate_hz must be finite and positive")
    sig = np.asarray(signal, dtype=np.float64)
    if sig.ndim != 1 or sig.size == 0:
        raise ValueError("signal must be a non-empty 1D array")
    if not np.all(np.isfinite(sig)):
        raise ValueError("signal must contain only finite values")

    spec = np.abs(np.fft.rfft(sig)) ** 2
    total_energy = float(np.sum(spec))
    if not math.isfinite(total_energy) or total_energy <= 0.0:
        raise ValueError("signal must have positive finite spectral energy")

    freqs = np.fft.rfftfreq(sig.size, d=1.0 / sample_rate_hz)
    f_mean = float(np.sum(freqs * spec) / total_energy)
    var_f = float(np.sum(((freqs - f_mean) ** 2) * spec) / total_energy)
    return math.sqrt(max(var_f, 0.0))


def crlb_delay_variance_from_beta_s2(snr_out_linear: float, beta_rms_hz: float) -> float:
    """Cramer-Rao Lower Bound on delay variance using spectral beta_rms (Spec §7.2 Eq. 238)."""
    if not math.isfinite(snr_out_linear) or snr_out_linear <= 0.0:
        raise ValueError("snr_out_linear must be finite and positive")
    if not math.isfinite(beta_rms_hz) or beta_rms_hz <= 0.0:
        raise ValueError("beta_rms_hz must be finite and positive")
    return 1.0 / (4.0 * math.pi * math.pi * snr_out_linear * beta_rms_hz * beta_rms_hz)


def zzb_delay_variance_from_beta_s2(
    snr_out_linear: float,
    beta_rms_hz: float,
    gate_duration_s: float,
) -> float:
    """Ziv-Zakai Bound on delay variance using spectral beta_rms (Spec §7.2 Eq. 238)."""
    if not math.isfinite(gate_duration_s) or gate_duration_s <= 0.0:
        raise ValueError("gate_duration_s must be finite and positive")
    crlb_var = crlb_delay_variance_from_beta_s2(snr_out_linear, beta_rms_hz)
    z = snr_out_linear / 4.0
    prior_term = (gate_duration_s * gate_duration_s / 12.0) * float(erfc(math.sqrt(z)))
    local_term = crlb_var * float(gammainc(1.5, z))
    return max(crlb_var, prior_term + local_term)


@dataclass(frozen=True)
class FusedCrlbResult:
    """Fused Fisher Information Matrix eigendecomposition and gauge-invariant d_perp CRLB."""

    fim_total: Float64Array
    cov_pinv: Float64Array
    eigenvalues: Float64Array
    crlb_d_m: float
    rank: int


def compute_fused_fim_crlb(
    fim_vis: Float64Array,
    fim_acou: Float64Array,
    fim_imu: Float64Array,
    fim_prior: Float64Array,
    j_d_perp_full: Float64Array,
    rcond: float = 1e-12,
) -> FusedCrlbResult:
    """Compute fused FIM pseudoinverse and gauge-invariant CRLB for d_perp (Spec §7.2)."""
    if not math.isfinite(rcond) or rcond <= 0.0:
        raise ValueError("rcond must be finite and positive")

    i_vis = np.asarray(fim_vis, dtype=np.float64)
    i_acou = np.asarray(fim_acou, dtype=np.float64)
    i_imu = np.asarray(fim_imu, dtype=np.float64)
    i_prior = np.asarray(fim_prior, dtype=np.float64)
    j_vec = np.asarray(j_d_perp_full, dtype=np.float64).reshape(-1)

    dim = j_vec.size
    if dim == 0:
        raise ValueError("j_d_perp_full must be non-empty")
    for name, mat in (
        ("fim_vis", i_vis),
        ("fim_acou", i_acou),
        ("fim_imu", i_imu),
        ("fim_prior", i_prior),
    ):
        if mat.shape != (dim, dim) or not np.all(np.isfinite(mat)):
            raise ValueError(f"{name} must be a finite ({dim}, {dim}) matrix")
    if not np.all(np.isfinite(j_vec)):
        raise ValueError("j_d_perp_full must be finite")

    fim_sum = i_vis + i_acou + i_imu + i_prior
    fim_total = 0.5 * (fim_sum + fim_sum.T)

    eigvals, eigvecs = np.linalg.eigh(fim_total)
    max_eig = float(np.max(eigvals)) if eigvals.size > 0 else 0.0
    if max_eig <= 0.0:
        cov_pinv = np.zeros((dim, dim), dtype=np.float64)
        return FusedCrlbResult(
            fim_total=fim_total,
            cov_pinv=cov_pinv,
            eigenvalues=eigvals,
            crlb_d_m=float("inf"),
            rank=0,
        )

    cutoff = rcond * max_eig
    keep = eigvals > cutoff
    rank = int(np.sum(keep))
    inv_eigs = np.zeros_like(eigvals)
    inv_eigs[keep] = 1.0 / eigvals[keep]
    cov_pinv = (eigvecs * inv_eigs) @ eigvecs.T
    cov_pinv = 0.5 * (cov_pinv + cov_pinv.T)

    var_d = float(j_vec @ cov_pinv @ j_vec)
    crlb_d_m = math.sqrt(max(var_d, 0.0))
    return FusedCrlbResult(
        fim_total=fim_total,
        cov_pinv=cov_pinv,
        eigenvalues=eigvals,
        crlb_d_m=crlb_d_m,
        rank=rank,
    )
