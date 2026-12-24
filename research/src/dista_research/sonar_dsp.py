"""Module A Active Sonar DSP pipeline (docs/module_a_implementation_spec.md).

Implements the exact FFT-domain contract mirrored in C++17 native-core (PFFFT):
1. Raw clipping gate (is_unclipped / NaN & Inf guard).
2. Unified FFT bandpass + matched filter + analytic (Hilbert) envelope (fixed N_fft).
3. Optional GCC-PHAT spectral whitening mode.
4. Motion-adaptive multi-period median stacking (M=5 static, M=1 moving).
5. Direct-path calibration and configurable exclusion window (default 1.5 ms).
6. OS-CFAR peak detection + greedy NMS + median/MAD PSR scoring.
7. Parabolic sub-sample interpolation, Complex OMP super-resolution for broadened
   peaks, and Doppler-cancelling Up-Down candidate pairing.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dista_research.chirp import generate_down_chirp, generate_up_chirp, speed_of_sound_mps
from dista_research.config import SonarDspConfig
from dista_research.sonar_verify import _circular_medoid, compute_psr, parabolic_peak_interp

Float32Array = NDArray[np.float32]
Float64Array = NDArray[np.float64]
Complex64Array = NDArray[np.complex64]
Complex128Array = NDArray[np.complex128]


@dataclass(frozen=True)
class PeakCandidate:
    """Single-branch (Up or Down) sub-sample correlation peak candidate."""

    sample_idx: int
    sub_sample_idx: float
    tau_s: float
    amplitude: float
    psr: float
    fwhm_samples: float
    omp_refined: bool = False


@dataclass(frozen=True)
class PairedCandidate:
    """Doppler-cancelled Up-Down echo candidate exported to Module C (SWF).

    Convention: radial_vel_mps > 0 indicates closing/approaching target (v_r = -d_perp_dot).
    """

    tau_echo_s: float
    distance_m: float
    radial_vel_mps: float
    psr_up: float
    psr_down: float
    psr: float
    amp_up: float
    amp_down: float
    lag_up_samples: float
    lag_down_samples: float
    fwhm_up_samples: float
    fwhm_down_samples: float
    omp_refined: bool = False


@dataclass(frozen=True)
class SonarFrameOutput:
    """Output packet emitted by Module A DSP worker per chirp period (6.25 Hz)."""

    timestamp_boottime_ns: int
    is_unclipped: bool
    max_abs_amplitude: float
    stack_depth_used: int
    dp_up: PeakCandidate | None
    dp_down: PeakCandidate | None
    candidates: tuple[PairedCandidate, ...]


def measure_peak_fwhm(envelope: Float64Array, peak_idx: int, max_search_radius: int = 128) -> float:
    """Measure Full-Width at Half-Maximum (FWHM) around peak_idx via linear interpolation."""
    n = envelope.size
    if n < 3 or peak_idx <= 0 or peak_idx >= n - 1:
        return 0.0
    peak_val = float(envelope[peak_idx])
    if not math.isfinite(peak_val) or peak_val <= 0.0:
        return 0.0
    half = 0.5 * peak_val

    left_limit = max(0, peak_idx - max_search_radius)
    left_pos = float(left_limit)
    idx = peak_idx
    while idx > left_limit and float(envelope[idx]) >= half:
        idx -= 1
    if float(envelope[idx]) < half:
        v0 = float(envelope[idx])
        v1 = float(envelope[idx + 1])
        denom = v1 - v0
        frac = (half - v0) / denom if abs(denom) > 1e-18 else 0.0
        left_pos = float(idx) + max(0.0, min(1.0, frac))

    right_limit = min(n - 1, peak_idx + max_search_radius)
    right_pos = float(right_limit)
    idx = peak_idx
    while idx < right_limit and float(envelope[idx]) >= half:
        idx += 1
    if float(envelope[idx]) < half:
        v0 = float(envelope[idx - 1])
        v1 = float(envelope[idx])
        denom = v0 - v1
        frac = (v0 - half) / denom if abs(denom) > 1e-18 else 0.0
        right_pos = float(idx - 1) + max(0.0, min(1.0, frac))

    return max(0.0, right_pos - left_pos)


def check_raw_clipping(
    rx_frame: Float32Array | Float64Array,
    clip_threshold_ratio: float,
    full_scale_amplitude: float,
) -> tuple[bool, float]:
    """Check raw PCM frame for clipping or non-finite samples BEFORE filtering."""
    if rx_frame.size == 0:
        return False, 0.0
    if not bool(np.all(np.isfinite(rx_frame))):
        return False, float("inf")
    max_abs = float(np.max(np.abs(rx_frame)))
    threshold = clip_threshold_ratio * full_scale_amplitude
    if rx_frame.dtype == np.float32:
        threshold = float(np.float32(threshold))
    return max_abs < threshold, max_abs


class FftMatchedFilter:
    """Unified FFT bandpass + matched filter + analytic envelope matching C++17 PFFFT."""

    def __init__(self, cfg: SonarDspConfig) -> None:
        self.cfg = cfg
        self.fft_size = cfg.fft_size
        self.chirp_len = cfg.chirp.num_samples
        fs = float(cfg.chirp.sample_rate_hz)

        self.k_lo = max(1, math.ceil(cfg.chirp.f0_hz * self.fft_size / fs))
        self.k_hi = min(self.fft_size // 2 - 1, math.floor(cfg.chirp.f1_hz * self.fft_size / fs))
        if self.k_lo > self.k_hi:
            raise ValueError("empty FFT passband for configured chirp and fft_size")

        self.up_ref = generate_up_chirp(cfg.chirp)
        self.down_ref = generate_down_chirp(cfg.chirp)
        self._spec_up_conj = np.conj(np.fft.rfft(self.up_ref, n=self.fft_size).astype(np.complex64))
        self._spec_down_conj = np.conj(
            np.fft.rfft(self.down_ref, n=self.fft_size).astype(np.complex64)
        )

        # Precompute normalized complex analytic autocorrelation template for Complex OMP.
        padded_up = np.zeros(3 * self.chirp_len, dtype=np.float32)
        padded_up[self.chirp_len : 2 * self.chirp_len] = self.up_ref
        ac_up = self.correlate_analytic(padded_up, is_up=True, use_gcc_phat=False)[0]
        ac_env = np.abs(ac_up).astype(np.float64)
        ac_peak_idx = int(np.argmax(ac_env))
        ac_peak_val = max(float(ac_env[ac_peak_idx]), 1e-12)
        self.auto_corr_up: Complex64Array = (ac_up / ac_peak_val).astype(np.complex64)
        self.auto_corr_up_center = ac_peak_idx
        self.reference_fwhm_samples = measure_peak_fwhm(ac_env, ac_peak_idx)

        padded_down = np.zeros(3 * self.chirp_len, dtype=np.float32)
        padded_down[self.chirp_len : 2 * self.chirp_len] = self.down_ref
        ac_down = self.correlate_analytic(padded_down, is_up=False, use_gcc_phat=False)[0]
        acd_env = np.abs(ac_down).astype(np.float64)
        acd_peak_idx = int(np.argmax(acd_env))
        acd_peak_val = max(float(acd_env[acd_peak_idx]), 1e-12)
        self.auto_corr_down: Complex64Array = (ac_down / acd_peak_val).astype(np.complex64)
        self.auto_corr_down_center = acd_peak_idx

    def correlate_analytic(
        self,
        rx_frame: Float32Array | Float64Array,
        *,
        is_up: bool,
        use_gcc_phat: bool | None = None,
    ) -> tuple[Complex64Array, Float64Array]:
        """Compute valid-mode bandpass analytic matched-filter output and envelope."""
        n_in = rx_frame.size
        if n_in < self.chirp_len:
            return np.zeros(0, dtype=np.complex64), np.zeros(0, dtype=np.float64)
        if n_in > self.fft_size:
            raise ValueError(f"rx_frame length {n_in} exceeds fft_size {self.fft_size}")

        gcc = self.cfg.use_gcc_phat if use_gcc_phat is None else use_gcc_phat
        rx_f32 = np.asarray(rx_frame, dtype=np.float32)
        spec_x = np.fft.rfft(rx_f32, n=self.fft_size).astype(np.complex64)
        spec_ref_conj = self._spec_up_conj if is_up else self._spec_down_conj

        spec_full = np.zeros(self.fft_size, dtype=np.complex64)
        band_prod = spec_x[self.k_lo : self.k_hi + 1] * spec_ref_conj[self.k_lo : self.k_hi + 1]
        if gcc:
            denom = np.maximum(np.abs(band_prod), np.float32(self.cfg.gcc_phat_eps))
            band_prod = np.asarray(band_prod / denom, dtype=np.complex64)
        # Factor 2.0 on positive frequencies implements the one-sided Hilbert analytic signal.
        scaled = (np.float32(2.0) * band_prod).astype(np.complex64)
        spec_full[self.k_lo : self.k_hi + 1] = scaled

        complex_full = np.fft.ifft(spec_full).astype(np.complex64)
        valid_len = n_in - self.chirp_len + 1
        complex_mf = complex_full[:valid_len].copy()
        envelope = np.abs(complex_mf).astype(np.float64)
        return complex_mf, envelope


def os_cfar_detect(
    envelope: Float64Array,
    dp_idx: int,
    search_lo: int,
    search_hi: int,
    cfg: SonarDspConfig,
    *,
    sample_rate_hz: int | None = None,
) -> list[PeakCandidate]:
    """Order-Statistic CFAR peak detector with DP guard exclusion, NMS, and MAD-PSR."""
    n = envelope.size
    sr = cfg.chirp.sample_rate_hz if sample_rate_hz is None else sample_rate_hz
    lo = max(1, search_lo)
    hi = min(n - 1, search_hi)
    if lo >= hi:
        return []

    g = cfg.cfar_guard_half
    r = cfg.cfar_ref_half
    dp_ex_lo = dp_idx - g
    dp_ex_hi = dp_idx + g

    raw_peaks: list[tuple[float, int]] = []
    for i in range(lo, hi):
        val = float(envelope[i])
        if val < float(envelope[i - 1]) or val < float(envelope[i + 1]):
            continue
        if val <= 0.0:
            continue

        # Collect valid left & right reference windows excluding ±g around dp_idx.
        left_lo = max(0, i - g - r)
        left_hi = max(0, i - g)
        right_lo = min(n, i + g + 1)
        right_hi = min(n, i + g + 1 + r)

        indices = np.concatenate([np.arange(left_lo, left_hi), np.arange(right_lo, right_hi)])
        valid_mask = (indices < dp_ex_lo) | (indices > dp_ex_hi)
        valid_idx = indices[valid_mask]
        if valid_idx.size < 16:
            continue

        ref_vals = envelope[valid_idx]
        rank = min(ref_vals.size - 1, math.floor(cfg.cfar_rank_ratio * ref_vals.size))
        noise_est = float(np.partition(ref_vals, rank)[rank])
        if val > cfg.cfar_alpha * max(noise_est, 1e-12):
            raw_peaks.append((val, i))

    # Greedy Non-Maximum Suppression sorted by amplitude descending.
    raw_peaks.sort(key=lambda item: item[0], reverse=True)
    kept: list[int] = []
    for _, idx in raw_peaks:
        if all(abs(idx - prev) > cfg.nms_radius_samples for prev in kept):
            kept.append(idx)
            if len(kept) >= cfg.max_candidates:
                break

    candidates: list[PeakCandidate] = []
    for idx in kept:
        sub = parabolic_peak_interp(envelope, idx)
        psr = compute_psr(
            envelope, idx, cfg.psr_guard_samples, cfg.psr_ref_samples, exclude_idx=dp_idx
        )
        fwhm = measure_peak_fwhm(envelope, idx)
        candidates.append(
            PeakCandidate(
                sample_idx=idx,
                sub_sample_idx=sub,
                tau_s=sub / float(sr),
                amplitude=float(envelope[idx]),
                psr=psr,
                fwhm_samples=fwhm,
                omp_refined=False,
            )
        )
    return candidates


def interp_analytic_template(
    template: Complex64Array,
    template_center_idx: int,
    rel_n: Float64Array,
    tau_shift: float,
    fc_norm: float,
) -> Complex128Array:
    """Baseband-demodulated linear interpolation of a bandpass analytic template.

    Avoids carrier attenuation at 18 kHz / 48 kHz (135 deg/sample) when evaluating
    fractional sample delays tau_shift.
    """
    n = template.size
    idx_all = np.arange(n, dtype=np.float64) - float(template_center_idx)
    baseband = template.astype(np.complex128) * np.exp(-2j * math.pi * fc_norm * idx_all)
    positions = float(template_center_idx) + rel_n - tau_shift
    out = np.zeros(positions.size, dtype=np.complex128)
    valid = (positions >= 0.0) & (positions <= float(n - 1))
    pos_v = positions[valid]
    i0 = np.floor(pos_v).astype(np.int64)
    i1 = np.minimum(i0 + 1, n - 1)
    frac = pos_v - i0.astype(np.float64)
    bb_interp = (1.0 - frac) * baseband[i0] + frac * baseband[i1]
    carrier = np.exp(2j * math.pi * fc_norm * (rel_n[valid] - tau_shift))
    out[valid] = np.asarray(bb_interp * carrier, dtype=np.complex128)
    return out


def complex_omp_resolve(
    complex_mf: Complex64Array,
    peak_idx: int,
    auto_corr_template: Complex64Array,
    template_center_idx: int,
    cfg: SonarDspConfig,
) -> list[tuple[float, float]]:
    """Resolve closely spaced multipath echoes via Complex OMP with orthogonalized LS back-fit.

    Returns list of (sub_sample_idx, amplitude) sorted by amplitude descending.
    """
    half_gate = cfg.omp_gate_half_samples
    if peak_idx - half_gate < 0 or peak_idx + half_gate >= complex_mf.size:
        return []

    y_gate = complex_mf[peak_idx - half_gate : peak_idx + half_gate + 1].astype(np.complex128)
    y_norm = float(np.linalg.norm(y_gate))
    if not math.isfinite(y_norm) or y_norm < 1e-12:
        return []

    fc_norm = cfg.chirp.fc_hz / float(cfg.chirp.sample_rate_hz)
    rel_n = np.arange(-half_gate, half_gate + 1, dtype=np.float64)
    grid_count = round(2.0 * cfg.omp_grid_half_samples / cfg.omp_grid_step_samples) + 1
    taus = np.linspace(-cfg.omp_grid_half_samples, cfg.omp_grid_half_samples, grid_count)

    # Pre-demodulate template to smooth baseband once across the dictionary build.
    n_tpl = auto_corr_template.size
    idx_all = np.arange(n_tpl, dtype=np.float64) - float(template_center_idx)
    baseband_tpl = auto_corr_template.astype(np.complex128) * np.exp(
        -2j * math.pi * fc_norm * idx_all
    )

    dict_cols = np.zeros((y_gate.size, grid_count), dtype=np.complex128)
    atom_norms = np.ones(grid_count, dtype=np.float64)
    for g_idx, tau_val in enumerate(taus):
        tau = float(tau_val)
        pos = float(template_center_idx) + rel_n - tau
        atom = np.zeros(y_gate.size, dtype=np.complex128)
        valid = (pos >= 0.0) & (pos <= float(n_tpl - 1))
        pos_v = pos[valid]
        i0 = np.floor(pos_v).astype(np.int64)
        i1 = np.minimum(i0 + 1, n_tpl - 1)
        frac = pos_v - i0.astype(np.float64)
        bb = (1.0 - frac) * baseband_tpl[i0] + frac * baseband_tpl[i1]
        carrier = np.exp(2j * math.pi * fc_norm * (rel_n[valid] - tau))
        atom[valid] = np.asarray(bb * carrier, dtype=np.complex128)
        norm = float(np.linalg.norm(atom))
        if norm > 1e-12:
            dict_cols[:, g_idx] = atom / norm
            atom_norms[g_idx] = norm

    # Minimum grid separation between distinct selected atoms (prevents collinear duplicates).
    min_grid_sep = max(2, round(3.0 / cfg.omp_grid_step_samples))
    residual = y_gate.copy()
    selected: list[int] = []
    alphas = np.zeros(0, dtype=np.complex128)

    for _ in range(cfg.omp_max_paths):
        corr = np.abs(dict_cols.conj().T @ residual)
        for sel in selected:
            lo = max(0, sel - min_grid_sep)
            hi = min(grid_count, sel + min_grid_sep + 1)
            corr[lo:hi] = -1.0

        best_g = int(np.argmax(corr))
        if float(corr[best_g]) <= 0.0:
            break
        selected.append(best_g)

        # Orthogonalized cyclic coordinate refinement (RELAX / back-fitting) resolves
        # closely spaced sub-FWHM atoms that greedy iteration 1 merges at the centroid.
        if len(selected) >= 2:
            for _sweep in range(4):
                changed = False
                for m_idx in range(len(selected)):
                    others = [selected[j] for j in range(len(selected)) if j != m_idx]
                    phi_o = dict_cols[:, others]
                    gram_o = phi_o.conj().T @ phi_o + 1e-10 * np.eye(
                        len(others), dtype=np.complex128
                    )
                    proj_o = phi_o @ (np.linalg.solve(gram_o, phi_o.conj().T))
                    rem = y_gate - proj_o @ y_gate
                    d_perp = dict_cols - proj_o @ dict_cols
                    num = np.abs(dict_cols.conj().T @ rem) ** 2
                    den = np.real(np.sum(d_perp.conj() * d_perp, axis=0))
                    score = np.where(den > 1e-4, num / np.maximum(den, 1e-4), -1.0)
                    for o_idx in others:
                        score[
                            max(0, o_idx - min_grid_sep) : min(grid_count, o_idx + min_grid_sep + 1)
                        ] = -1.0
                    best_m = int(np.argmax(score))
                    if best_m != selected[m_idx]:
                        selected[m_idx] = best_m
                        changed = True
                if not changed:
                    break

        phi_s = dict_cols[:, selected]
        gram = phi_s.conj().T @ phi_s + 1e-10 * np.eye(len(selected), dtype=np.complex128)
        rhs = phi_s.conj().T @ y_gate
        alphas = np.asarray(np.linalg.solve(gram, rhs), dtype=np.complex128)
        residual = y_gate - phi_s @ alphas
        if float(np.linalg.norm(residual)) / y_norm < cfg.omp_residual_tol:
            break

    if not selected:
        return []

    raw_paths: list[tuple[float, float]] = []
    for col_i, g_idx in enumerate(selected):
        amp_unit = float(np.abs(alphas[col_i])) / atom_norms[g_idx]
        raw_paths.append((float(peak_idx) + float(taus[g_idx]), amp_unit))

    raw_paths.sort(key=lambda item: item[1], reverse=True)
    max_amp = raw_paths[0][1]
    return [(pos, amp) for pos, amp in raw_paths if amp >= 0.15 * max_amp]


def _maybe_refine_with_omp(
    candidates: list[PeakCandidate],
    complex_mf: Complex64Array,
    envelope: Float64Array,
    dp_idx: int,
    auto_corr_template: Complex64Array,
    template_center_idx: int,
    ref_fwhm_samples: float,
    cfg: SonarDspConfig,
    search_lo: int,
    search_hi: int,
) -> list[PeakCandidate]:
    """Expand broadened OS-CFAR candidates (FWHM > trigger * FWHM_0) using Complex OMP."""
    sr = float(cfg.chirp.sample_rate_hz)
    trigger = cfg.omp_fwhm_trigger_ratio * ref_fwhm_samples
    if trigger <= 0.0:
        return candidates

    refined: list[PeakCandidate] = []
    for cand in candidates:
        if cand.fwhm_samples <= trigger:
            refined.append(cand)
            continue
        paths = complex_omp_resolve(
            complex_mf, cand.sample_idx, auto_corr_template, template_center_idx, cfg
        )
        if len(paths) < 2:
            refined.append(cand)
            continue
        added = 0
        for sub_pos, omp_amp in paths:
            idx_int = round(sub_pos)
            if idx_int < search_lo or idx_int >= search_hi:
                continue
            psr = compute_psr(
                envelope,
                idx_int,
                cfg.psr_guard_samples,
                cfg.psr_ref_samples,
                exclude_idx=dp_idx,
            )
            refined.append(
                PeakCandidate(
                    sample_idx=idx_int,
                    sub_sample_idx=sub_pos,
                    tau_s=sub_pos / sr,
                    amplitude=omp_amp,
                    psr=psr,
                    fwhm_samples=ref_fwhm_samples,
                    omp_refined=True,
                )
            )
            added += 1
        if added == 0:
            refined.append(cand)

    refined.sort(key=lambda c: c.amplitude, reverse=True)
    return refined[: cfg.max_candidates]


def pair_up_down_candidates(
    up_candidates: list[PeakCandidate],
    down_candidates: list[PeakCandidate],
    dp_up: PeakCandidate,
    dp_down: PeakCandidate,
    cfg: SonarDspConfig,
    *,
    v_r_hint_mps: float | None = None,
) -> list[PairedCandidate]:
    """Doppler-aware one-to-one greedy pairing between Up and Down echo candidates."""
    if not up_candidates or not down_candidates:
        return []

    fs = float(cfg.chirp.sample_rate_hz)
    c_mps = speed_of_sound_mps(cfg.temperature_c)
    mu = cfg.chirp.sweep_rate_hz_per_s
    fc = cfg.chirp.fc_hz
    expected_diff_s = 0.0 if v_r_hint_mps is None else (4.0 * fc * v_r_hint_mps) / (mu * c_mps)

    scored_pairs: list[tuple[float, int, int]] = []
    for i, cu in enumerate(up_candidates):
        lag_up_s = (cu.sub_sample_idx - dp_up.sub_sample_idx) / fs
        for j, cd in enumerate(down_candidates):
            lag_down_s = (cd.sub_sample_idx - dp_down.sub_sample_idx) / fs
            diff_err_s = abs((lag_down_s - lag_up_s) - expected_diff_s)
            if diff_err_s > cfg.max_pair_lag_diff_s:
                continue
            amp_hi = max(cu.amplitude, cd.amplitude)
            amp_lo = max(min(cu.amplitude, cd.amplitude), 1e-12)
            amp_ratio = amp_hi / amp_lo
            if amp_ratio > cfg.max_pair_amp_ratio:
                continue
            score = diff_err_s / cfg.max_pair_lag_diff_s + 0.25 * math.log(amp_ratio)
            scored_pairs.append((score, i, j))

    scored_pairs.sort(key=lambda item: item[0])
    used_up: set[int] = set()
    used_down: set[int] = set()
    paired: list[PairedCandidate] = []

    for _, i, j in scored_pairs:
        if i in used_up or j in used_down:
            continue
        used_up.add(i)
        used_down.add(j)

        cu = up_candidates[i]
        cd = down_candidates[j]
        lag_up_samples = cu.sub_sample_idx - dp_up.sub_sample_idx
        lag_down_samples = cd.sub_sample_idx - dp_down.sub_sample_idx
        lag_up_s = lag_up_samples / fs
        lag_down_s = lag_down_samples / fs

        tau_echo_s = 0.5 * (lag_up_s + lag_down_s) + cfg.speaker_mic_baseline_m / c_mps
        distance_m = 0.5 * c_mps * tau_echo_s
        radial_vel_mps = (lag_down_s - lag_up_s) * mu * c_mps / (4.0 * fc)
        paired.append(
            PairedCandidate(
                tau_echo_s=tau_echo_s,
                distance_m=distance_m,
                radial_vel_mps=radial_vel_mps,
                psr_up=cu.psr,
                psr_down=cd.psr,
                psr=min(cu.psr, cd.psr),
                amp_up=cu.amplitude,
                amp_down=cd.amplitude,
                lag_up_samples=lag_up_samples,
                lag_down_samples=lag_down_samples,
                fwhm_up_samples=cu.fwhm_samples,
                fwhm_down_samples=cd.fwhm_samples,
                omp_refined=cu.omp_refined or cd.omp_refined,
            )
        )

    paired.sort(key=lambda p: p.psr, reverse=True)
    return paired[: cfg.max_candidates]


class AdaptiveMedianStacker:
    """DP-aligned envelope ring history supporting motion-adaptive stack depth M."""

    def __init__(self, static_stack_size: int) -> None:
        self._static_stack_size = static_stack_size
        self._up_history: deque[Float64Array] = deque(maxlen=static_stack_size)
        self._down_history: deque[Float64Array] = deque(maxlen=static_stack_size)

    def reset(self) -> None:
        self._up_history.clear()
        self._down_history.clear()

    def push_and_stack(
        self,
        env_up_aligned: Float64Array,
        env_down_aligned: Float64Array,
        target_depth: int,
    ) -> tuple[Float64Array, Float64Array, int]:
        """Push aligned slices and return elementwise median over last min(target, len)."""
        if self._up_history and (
            self._up_history[-1].size != env_up_aligned.size
            or self._down_history[-1].size != env_down_aligned.size
        ):
            self.reset()
        self._up_history.append(env_up_aligned)
        self._down_history.append(env_down_aligned)

        depth = max(1, min(target_depth, len(self._up_history), self._static_stack_size))
        if depth == 1:
            return env_up_aligned, env_down_aligned, 1

        up_stack = np.vstack(list(self._up_history)[-depth:])
        down_stack = np.vstack(list(self._down_history)[-depth:])
        return (
            np.asarray(np.median(up_stack, axis=0), dtype=np.float64),
            np.asarray(np.median(down_stack, axis=0), dtype=np.float64),
            depth,
        )


class SonarDspPipeline:
    """Stateful per-period Module A Active Sonar DSP processor."""

    def __init__(self, cfg: SonarDspConfig | None = None) -> None:
        self.cfg = SonarDspConfig() if cfg is None else cfg
        self.mf = FftMatchedFilter(self.cfg)
        self._stacker = AdaptiveMedianStacker(self.cfg.static_stack_size)
        self._last_v_r_mps: float | None = None
        self._missed_motion_frames = 0

    def reset(self) -> None:
        self._stacker.reset()
        self._last_v_r_mps = None
        self._missed_motion_frames = 0

    def _select_stack_depth(self, v_r_hint_mps: float | None) -> int:
        if v_r_hint_mps is not None and abs(v_r_hint_mps) > self.cfg.motion_vel_threshold_mps:
            return self.cfg.motion_stack_size
        if (
            self._last_v_r_mps is not None
            and abs(self._last_v_r_mps) > self.cfg.motion_vel_threshold_mps
        ):
            return self.cfg.motion_stack_size
        return self.cfg.static_stack_size

    def _make_dp_estimate(self, envelope: Float64Array, dp_idx: int) -> PeakCandidate:
        sr = float(self.cfg.chirp.sample_rate_hz)
        sub = parabolic_peak_interp(envelope, dp_idx)
        psr = compute_psr(envelope, dp_idx, self.cfg.psr_guard_samples, self.cfg.psr_ref_samples)
        fwhm = measure_peak_fwhm(envelope, dp_idx)
        return PeakCandidate(
            sample_idx=dp_idx,
            sub_sample_idx=sub,
            tau_s=sub / sr,
            amplitude=float(envelope[dp_idx]),
            psr=psr,
            fwhm_samples=fwhm,
            omp_refined=False,
        )

    def _slice_aligned(
        self,
        env_up: Float64Array,
        env_down: Float64Array,
        cmf_up: Complex64Array,
        cmf_down: Complex64Array,
        pre_up: int,
        post_up: int,
        pre_down: int,
        post_down: int,
        dp_up_hint: int | None,
        dp_down_hint: int | None,
    ) -> (
        tuple[
            Float64Array,
            Float64Array,
            Complex64Array,
            Complex64Array,
            int,
            int,
        ]
        | None
    ):
        def pick_dp(env: Float64Array, hint: int | None, pre: int, post: int) -> int | None:
            if env.size <= pre + post:
                return None
            if hint is None:
                # Search up to the first chirp-free end for the strongest Direct Path peak.
                search_end = max(1, env.size - post)
                idx = int(np.argmax(env[:search_end]))
            else:
                lo = max(pre, hint - 40)
                hi = min(env.size - post, hint + 41)
                if lo >= hi:
                    return None
                idx = lo + int(np.argmax(env[lo:hi]))
            if idx - pre < 0 or idx + post > env.size:
                return None
            return idx

        dp_u = pick_dp(env_up, dp_up_hint, pre_up, post_up)
        dp_d = pick_dp(env_down, dp_down_hint, pre_down, post_down)
        if dp_u is None or dp_d is None:
            return None

        return (
            env_up[dp_u - pre_up : dp_u + post_up],
            env_down[dp_d - pre_down : dp_d + post_down],
            cmf_up[dp_u - pre_up : dp_u + post_up],
            cmf_down[dp_d - pre_down : dp_d + post_down],
            pre_up,
            pre_down,
        )

    def _compute_window_bounds(self) -> tuple[int, int, int, int, int, int]:
        sr = self.cfg.chirp.sample_rate_hz
        c_mps = speed_of_sound_mps(self.cfg.temperature_c)
        inter_pair = self.cfg.inter_pair_samples
        period_n = self.cfg.period_samples
        chirp_n = self.cfg.chirp.num_samples

        up_chirp_free = max(1, inter_pair - chirp_n)
        down_chirp_free = max(1, period_n - inter_pair - chirp_n)
        max_lag_samples = math.ceil(
            (2.0 * self.cfg.max_wall_distance_m - self.cfg.speaker_mic_baseline_m) / c_mps * sr
        )
        max_post = max_lag_samples + self.cfg.psr_guard_samples + self.cfg.psr_ref_samples
        post_up = min(max_post, up_chirp_free)
        post_down = min(max_post, down_chirp_free)
        pre_up = min(100, max(1, down_chirp_free // 4))
        pre_down = min(100, max(1, up_chirp_free // 4))

        min_lag_s = max(
            self.cfg.direct_path_exclusion_s,
            (2.0 * self.cfg.min_wall_distance_m - self.cfg.speaker_mic_baseline_m) / c_mps,
        )
        min_lag_samples = math.ceil(min_lag_s * sr)
        return pre_up, post_up, pre_down, post_down, min_lag_samples, max_lag_samples

    def process_frame(
        self,
        rx_frame: Float32Array | Float64Array,
        timestamp_boottime_ns: int = 0,
        *,
        v_r_hint_mps: float | None = None,
        dp_up_hint: int | None = None,
        dp_down_hint: int | None = None,
        enable_omp: bool = True,
        force_stack_depth: int | None = None,
    ) -> SonarFrameOutput:
        """Process one full period frame (or padded chirp window) and return candidates."""
        is_unclipped, max_abs = check_raw_clipping(
            rx_frame, self.cfg.clip_threshold_ratio, self.cfg.full_scale_amplitude
        )
        if not is_unclipped:
            return SonarFrameOutput(
                timestamp_boottime_ns=timestamp_boottime_ns,
                is_unclipped=False,
                max_abs_amplitude=max_abs,
                stack_depth_used=0,
                dp_up=None,
                dp_down=None,
                candidates=(),
            )

        cmf_up, env_up = self.mf.correlate_analytic(rx_frame, is_up=True)
        cmf_down, env_down = self.mf.correlate_analytic(rx_frame, is_up=False)
        pre_up, post_up, pre_down, post_down, min_lag_n, max_lag_n = self._compute_window_bounds()

        aligned = self._slice_aligned(
            env_up,
            env_down,
            cmf_up,
            cmf_down,
            pre_up,
            post_up,
            pre_down,
            post_down,
            dp_up_hint,
            dp_down_hint,
        )
        if aligned is None:
            return SonarFrameOutput(
                timestamp_boottime_ns=timestamp_boottime_ns,
                is_unclipped=True,
                max_abs_amplitude=max_abs,
                stack_depth_used=0,
                dp_up=None,
                dp_down=None,
                candidates=(),
            )

        au_env, ad_env, au_cmf, ad_cmf, dp_u_idx, dp_d_idx = aligned
        target_depth = (
            self._select_stack_depth(v_r_hint_mps)
            if force_stack_depth is None
            else max(1, min(force_stack_depth, self.cfg.static_stack_size))
        )
        stacked_up, stacked_down, used_depth = self._stacker.push_and_stack(
            au_env, ad_env, target_depth
        )

        dp_up = self._make_dp_estimate(stacked_up, dp_u_idx)
        dp_down = self._make_dp_estimate(stacked_down, dp_d_idx)

        up_lo = dp_u_idx + min_lag_n
        up_hi = min(stacked_up.size - 1, dp_u_idx + max_lag_n)
        down_lo = dp_d_idx + min_lag_n
        down_hi = min(stacked_down.size - 1, dp_d_idx + max_lag_n)

        cands_up = os_cfar_detect(stacked_up, dp_u_idx, up_lo, up_hi, self.cfg)
        cands_down = os_cfar_detect(stacked_down, dp_d_idx, down_lo, down_hi, self.cfg)

        # Complex OMP runs on broadened OS-CFAR peaks in both static and moving modes
        # using the current frame's DP-aligned complex matched-filter slice.
        if enable_omp:
            cands_up = _maybe_refine_with_omp(
                cands_up,
                au_cmf,
                stacked_up,
                dp_u_idx,
                self.mf.auto_corr_up,
                self.mf.auto_corr_up_center,
                self.mf.reference_fwhm_samples,
                self.cfg,
                up_lo,
                up_hi,
            )
            cands_down = _maybe_refine_with_omp(
                cands_down,
                ad_cmf,
                stacked_down,
                dp_d_idx,
                self.mf.auto_corr_down,
                self.mf.auto_corr_down_center,
                self.mf.reference_fwhm_samples,
                self.cfg,
                down_lo,
                down_hi,
            )

        paired = pair_up_down_candidates(
            cands_up, cands_down, dp_up, dp_down, self.cfg, v_r_hint_mps=v_r_hint_mps
        )
        if paired and paired[0].psr >= self.cfg.min_wall_psr:
            self._last_v_r_mps = paired[0].radial_vel_mps
            self._missed_motion_frames = 0
        elif v_r_hint_mps is not None:
            self._last_v_r_mps = v_r_hint_mps
            self._missed_motion_frames = 0
        elif self._last_v_r_mps is not None:
            self._missed_motion_frames += 1
            if self._missed_motion_frames >= 3:
                self._last_v_r_mps = None
                self._missed_motion_frames = 0

        return SonarFrameOutput(
            timestamp_boottime_ns=timestamp_boottime_ns,
            is_unclipped=True,
            max_abs_amplitude=max_abs,
            stack_depth_used=used_depth,
            dp_up=dp_up,
            dp_down=dp_down,
            candidates=tuple(paired),
        )


def process_recording(
    rx_signal: Float32Array | Float64Array,
    cfg: SonarDspConfig | None = None,
    *,
    timestamp_start_ns: int = 0,
    v_r_hint_mps: float | None = None,
    enable_omp: bool = True,
    force_stack_depth: int | None = None,
) -> list[SonarFrameOutput]:
    """Slice a continuous multi-period recording via circular-medoid DP anchoring and process."""
    eff_cfg = SonarDspConfig() if cfg is None else cfg
    sr = eff_cfg.chirp.sample_rate_hz
    period_n = eff_cfg.period_samples
    chirp_n = eff_cfg.chirp.num_samples
    pipeline = SonarDspPipeline(eff_cfg)

    if rx_signal.size < period_n + chirp_n:
        return []

    # Locate Up/Down DP modulo period_n using multi-period FFT probe (immune to startup silence).
    # valid-mode output has (end - pos) - chirp_n + 1 samples, so exact non-overlapping hop is +1.
    hop = eff_cfg.fft_size - chirp_n + 1
    max_probe_len = min(rx_signal.size, period_n * 10 + chirp_n)
    up_chunks: list[Float64Array] = []
    down_chunks: list[Float64Array] = []
    pos = 0
    while pos + chirp_n <= max_probe_len:
        end = min(max_probe_len, pos + eff_cfg.fft_size)
        _, cu = pipeline.mf.correlate_analytic(rx_signal[pos:end], is_up=True)
        _, cd = pipeline.mf.correlate_analytic(rx_signal[pos:end], is_up=False)
        up_chunks.append(cu)
        down_chunks.append(cd)
        if end >= max_probe_len:
            break
        pos += hop
    probe_up = np.concatenate(up_chunks)
    probe_down = np.concatenate(down_chunks)

    num_probe_periods = probe_up.size // period_n
    if num_probe_periods < 1:
        return []

    start_k = 1 if num_probe_periods >= 3 else 0
    up_offsets = np.array(
        [
            int(np.argmax(probe_up[k * period_n : (k + 1) * period_n]))
            for k in range(start_k, num_probe_periods)
        ],
        dtype=np.int64,
    )
    down_offsets = np.array(
        [
            int(np.argmax(probe_down[k * period_n : (k + 1) * period_n]))
            for k in range(start_k, num_probe_periods)
        ],
        dtype=np.int64,
    )
    up_mod = _circular_medoid(up_offsets, period_n)
    down_mod = _circular_medoid(down_offsets, period_n)

    # Place each period frame so Up DP sits comfortably near sample `pre_margin`.
    pre_margin = 200
    frame_len = min(eff_cfg.fft_size, period_n + chirp_n + 2 * pre_margin)
    outputs: list[SonarFrameOutput] = []

    k = 0
    while True:
        up_dp_global = k * period_n + up_mod
        frame_start = up_dp_global - pre_margin
        if frame_start < 0:
            k += 1
            continue
        frame_end = frame_start + frame_len
        if frame_end > rx_signal.size:
            break

        down_rel = (down_mod - up_mod) % period_n
        down_hint = pre_margin + down_rel
        ts_ns = timestamp_start_ns + round(frame_start * 1e9 / sr)
        out = pipeline.process_frame(
            rx_signal[frame_start:frame_end],
            timestamp_boottime_ns=ts_ns,
            v_r_hint_mps=v_r_hint_mps,
            dp_up_hint=pre_margin,
            dp_down_hint=down_hint,
            enable_omp=enable_omp,
            force_stack_depth=force_stack_depth,
        )
        outputs.append(out)
        k += 1

    return outputs
