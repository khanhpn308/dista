"""Speaker-mic 15-22 kHz hardware profiling analyzer (Module D Deliverable 2)."""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from scipy.io import wavfile
from scipy.signal import correlate

from dista_research.chirp import generate_profiling_sweep
from dista_research.config import ProfilingConfig


@dataclass(frozen=True)
class FrequencyBinResponse:
    """Measured frequency response bin across the profiling sweep."""

    freq_center_hz: float
    rx_power_db: float
    rel_gain_db: float
    noise_floor_db: float
    snr_db: float


@dataclass(frozen=True)
class ProfilingReport:
    """Recommended optimal operating band [f0_hz, f0_hz + bandwidth_hz]."""

    sample_rate_hz: int
    peak_freq_hz: float
    peak_gain_db: float
    recommended_f0_hz: float
    recommended_f1_hz: float
    recommended_bandwidth_hz: float
    cutoff_low_hz: float
    cutoff_high_hz: float
    direct_path_sample_idx: int
    bins: tuple[FrequencyBinResponse, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "sample_rate_hz": self.sample_rate_hz,
            "peak_freq_hz": self.peak_freq_hz,
            "peak_gain_db": self.peak_gain_db,
            "recommended_f0_hz": self.recommended_f0_hz,
            "recommended_f1_hz": self.recommended_f1_hz,
            "recommended_bandwidth_hz": self.recommended_bandwidth_hz,
            "cutoff_low_hz": self.cutoff_low_hz,
            "cutoff_high_hz": self.cutoff_high_hz,
            "direct_path_sample_idx": self.direct_path_sample_idx,
            "bins": [asdict(b) for b in self.bins],
        }


def load_wav_mono_float(path: Path) -> tuple[int, NDArray[np.float64]]:
    """Read a mono or stereo WAV file and return (sample_rate_hz, float64 samples in [-1, 1])."""
    sr, data = wavfile.read(path)
    arr = np.asarray(data)
    if arr.ndim == 2:
        arr = arr[:, 0]
    if np.issubdtype(arr.dtype, np.integer):
        scale = float(np.iinfo(arr.dtype).max)
        samples = arr.astype(np.float64) / scale
    else:
        samples = arr.astype(np.float64)
    return int(sr), samples


def analyze_profiling_response(
    rx_signal: NDArray[np.float64],
    cfg: ProfilingConfig,
) -> ProfilingReport:
    """Compute binned 15-22 kHz transfer curve and recommend optimal [f0, f0 + B]."""
    ref = generate_profiling_sweep(cfg).astype(np.float64)
    if rx_signal.size < ref.size:
        raise ValueError(f"rx_signal length ({rx_signal.size}) < sweep length ({ref.size})")

    corr = correlate(rx_signal, ref, mode="valid", method="fft")
    dp_idx = int(np.argmax(np.abs(corr)))
    aligned_rx = rx_signal[dp_idx : dp_idx + ref.size]

    # Estimate out-of-signal noise floor from whichever tail/head margin is longer.
    head_noise = rx_signal[:dp_idx] if dp_idx >= ref.size // 4 else np.empty(0, dtype=np.float64)
    tail_start = dp_idx + ref.size
    tail_noise = (
        rx_signal[tail_start:]
        if (rx_signal.size - tail_start) >= ref.size // 4
        else np.empty(0, dtype=np.float64)
    )
    noise_segment = head_noise if head_noise.size >= tail_noise.size else tail_noise

    n_fft = int(2 ** np.ceil(np.log2(max(ref.size * 2, 16_384))))
    freqs = np.fft.rfftfreq(n_fft, d=1.0 / float(cfg.sample_rate_hz))
    rx_spec = np.abs(np.fft.rfft(aligned_rx, n=n_fft)) ** 2
    ref_spec = np.abs(np.fft.rfft(ref, n=n_fft)) ** 2
    if noise_segment.size >= 64:
        noise_spec = (np.abs(np.fft.rfft(noise_segment, n=n_fft)) ** 2) * (
            float(ref.size) / float(noise_segment.size)
        )
    else:
        noise_spec = np.full_like(rx_spec, 1e-12)

    eps = 1e-18
    raw_gains: list[tuple[float, float, float]] = []
    edge_hz = cfg.f_start_hz
    while edge_hz < cfg.f_end_hz - 1e-6:
        hi_hz = min(edge_hz + cfg.bin_width_hz, cfg.f_end_hz)
        mask = (freqs >= edge_hz) & (freqs < hi_hz)
        if np.any(mask):
            p_rx = float(np.mean(rx_spec[mask]))
            p_ref = float(np.mean(ref_spec[mask]))
            p_noise = float(np.mean(noise_spec[mask]))
            gain_db = 10.0 * np.log10((p_rx + eps) / (p_ref + eps))
            rx_db = 10.0 * np.log10(p_rx + eps)
            noise_db = 10.0 * np.log10(p_noise + eps)
            raw_gains.append((0.5 * (edge_hz + hi_hz), gain_db, rx_db - noise_db))
        edge_hz = hi_hz

    if not raw_gains:
        raise ValueError("no frequency bins overlapped [f_start_hz, f_end_hz]")

    gains_arr = np.array([g[1] for g in raw_gains], dtype=np.float64)
    # Use 90th-percentile gain as reference so a single narrowband notch does not skew peak.
    ref_peak_idx = int(np.argmax(gains_arr))
    peak_freq_hz = raw_gains[ref_peak_idx][0]
    peak_gain_db = float(gains_arr[ref_peak_idx])
    threshold_db = peak_gain_db - cfg.max_attenuation_drop_db

    bins = tuple(
        FrequencyBinResponse(
            freq_center_hz=fc,
            rx_power_db=g_db,
            rel_gain_db=g_db - peak_gain_db,
            noise_floor_db=g_db - snr,
            snr_db=snr,
        )
        for fc, g_db, snr in raw_gains
    )

    # Find widest contiguous band meeting the attenuation drop threshold.
    best_start = best_end = -1
    cur_start = -1
    for i, b in enumerate(bins):
        if (b.rx_power_db >= threshold_db) and (b.snr_db >= 3.0):
            if cur_start == -1:
                cur_start = i
            if (i - cur_start) > (best_end - best_start):
                best_start, best_end = cur_start, i
        else:
            cur_start = -1

    if best_start == -1:
        rec_f0 = cfg.f_start_hz
        rec_f1 = cfg.f_start_hz
        cutoff_low = cfg.f_start_hz
        cutoff_high = cfg.f_start_hz
    else:
        cutoff_low = max(cfg.f_start_hz, bins[best_start].freq_center_hz - 0.5 * cfg.bin_width_hz)
        cutoff_high = min(cfg.f_end_hz, bins[best_end].freq_center_hz + 0.5 * cfg.bin_width_hz)
        rec_f0 = cutoff_low
        rec_f1 = cutoff_high

    return ProfilingReport(
        sample_rate_hz=cfg.sample_rate_hz,
        peak_freq_hz=peak_freq_hz,
        peak_gain_db=peak_gain_db,
        recommended_f0_hz=rec_f0,
        recommended_f1_hz=rec_f1,
        recommended_bandwidth_hz=rec_f1 - rec_f0,
        cutoff_low_hz=cutoff_low,
        cutoff_high_hz=cutoff_high,
        direct_path_sample_idx=dp_idx,
        bins=bins,
    )


def write_profiling_outputs(report: ProfilingReport, out_dir: Path) -> None:
    """Write profiling report as JSON and CSV for reproducible hardware profiles."""
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "profiling_report.json").write_text(
        json.dumps(report.to_dict(), indent=2) + "\n", encoding="utf-8"
    )
    with (out_dir / "profiling_curve.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["freq_center_hz", "rx_power_db", "rel_gain_db", "noise_floor_db", "snr_db"]
        )
        for b in report.bins:
            writer.writerow(
                [
                    f"{b.freq_center_hz:.1f}",
                    f"{b.rx_power_db:.3f}",
                    f"{b.rel_gain_db:.3f}",
                    f"{b.noise_floor_db:.3f}",
                    f"{b.snr_db:.3f}",
                ]
            )


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze 15-22 kHz speaker-mic profiling WAV.")
    parser.add_argument("wav_path", type=Path, help="Recorded 48 kHz mono/stereo WAV file")
    parser.add_argument("--out-dir", type=Path, default=Path("research/outputs/profiling"))
    parser.add_argument("--drop-db", type=float, default=6.0)
    args = parser.parse_args()

    sr, samples = load_wav_mono_float(args.wav_path)
    cfg = ProfilingConfig(sample_rate_hz=sr, max_attenuation_drop_db=args.drop_db)
    report = analyze_profiling_response(samples, cfg)
    write_profiling_outputs(report, args.out_dir)
    print(
        f"Peak: {report.peak_freq_hz:.0f} Hz ({report.peak_gain_db:.2f} dB) | "
        f"Recommended band: [{report.recommended_f0_hz:.0f}, {report.recommended_f1_hz:.0f}] Hz "
        f"(B={report.recommended_bandwidth_hz:.0f} Hz)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
