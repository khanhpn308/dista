#include "dista/dsp/sonar_dsp.hpp"

#include <pffft/pffft.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstring>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"

namespace dista::dsp {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSpeedOfSound0CMps = 331.3;
constexpr double kSpeedOfSoundTempCoeff = 0.606;
constexpr std::size_t kMaxOmpPaths = 4U;
constexpr std::size_t kMaxOmpGateLen = 257U;
constexpr std::size_t kMaxOmpGridCount = 257U;
constexpr std::size_t kMaxCfarRefWindow = 1024U;
constexpr std::size_t kMaxRawPeaks = 512U;
constexpr std::size_t kMaxPairList = 256U;
constexpr std::size_t kMaxStackDepth = 16U;

struct PffftFloatDeleter {
  void operator()(float* ptr) const noexcept {
    if (ptr != nullptr) {
      pffft_aligned_free(ptr);
    }
  }
};

struct PffftSetupDeleter {
  void operator()(PFFFT_Setup* ptr) const noexcept {
    if (ptr != nullptr) {
      pffft_destroy_setup(ptr);
    }
  }
};

using AlignedFloatPtr = std::unique_ptr<float, PffftFloatDeleter>;
using SetupPtr = std::unique_ptr<PFFFT_Setup, PffftSetupDeleter>;

AlignedFloatPtr AllocAlignedFloats(std::size_t count) noexcept {
  void* raw = pffft_aligned_malloc(count * sizeof(float));
  if (raw == nullptr) {
    return nullptr;
  }
  auto* typed = static_cast<float*>(raw);
  std::fill_n(typed, count, 0.0F);
  return AlignedFloatPtr(typed);
}

bool IsPowerOfTwo(std::size_t n) noexcept {
  return n > 0U && (n & (n - 1U)) == 0U;
}

double ComputePsrInto(const double* envelope, std::size_t count, std::size_t peak_idx,
                      std::size_t guard_samples, std::size_t ref_samples,
                      std::optional<std::size_t> exclude_idx, double* side_buf, double* abs_dev_buf,
                      std::size_t buf_cap) noexcept {
  if (envelope == nullptr || count == 0U || peak_idx >= count || buf_cap < 8U) {
    return 0.0;
  }
  const std::size_t left_lo =
      peak_idx > (guard_samples + ref_samples) ? peak_idx - guard_samples - ref_samples : 0U;
  const std::size_t left_hi = peak_idx > guard_samples ? peak_idx - guard_samples : 0U;
  const std::size_t right_lo = std::min(count, peak_idx + guard_samples + 1U);
  const std::size_t right_hi = std::min(count, peak_idx + guard_samples + 1U + ref_samples);

  std::size_t ex_lo = count;
  std::size_t ex_hi = 0U;
  if (exclude_idx.has_value()) {
    const std::size_t ex = *exclude_idx;
    ex_lo = ex > guard_samples ? ex - guard_samples : 0U;
    ex_hi = std::min(count, ex + guard_samples + 1U);
  }

  std::size_t side_len = 0U;
  auto push_range = [&](std::size_t lo, std::size_t hi) noexcept {
    for (std::size_t i = lo; i < hi && side_len < buf_cap; ++i) {
      if (exclude_idx.has_value() && i >= ex_lo && i < ex_hi) {
        continue;
      }
      side_buf[side_len++] = envelope[i];
    }
  };
  push_range(left_lo, left_hi);
  push_range(right_lo, right_hi);

  if (side_len < 8U) {
    return 0.0;
  }

  // Exact numpy.median semantics (average of two middle elements for even count).
  auto compute_median = [](double* arr, std::size_t n) noexcept -> double {
    const std::size_t mid = n / 2U;
    std::nth_element(arr, arr + static_cast<std::ptrdiff_t>(mid),
                     arr + static_cast<std::ptrdiff_t>(n));
    const double hi = arr[mid];
    if ((n % 2U) == 1U) {
      return hi;
    }
    const double lo = *std::max_element(arr, arr + static_cast<std::ptrdiff_t>(mid));
    return 0.5 * (lo + hi);
  };

  double mean = 0.0;
  for (std::size_t i = 0U; i < side_len; ++i) {
    mean += side_buf[i];
  }
  mean /= static_cast<double>(side_len);
  double var = 0.0;
  for (std::size_t i = 0U; i < side_len; ++i) {
    const double d = side_buf[i] - mean;
    var += d * d;
  }
  const double std_val = std::sqrt(var / static_cast<double>(side_len));

  const double mu = compute_median(side_buf, side_len);
  for (std::size_t i = 0U; i < side_len; ++i) {
    abs_dev_buf[i] = std::fabs(side_buf[i] - mu);
  }
  const double mad = compute_median(abs_dev_buf, side_len);
  const double sigma = std::max({1.4826 * mad, std_val * 0.25, 1e-12});
  return (envelope[peak_idx] - mu) / sigma;
}

// Solves A * x = b for small Hermitian positive-definite matrix (dim <= kMaxOmpPaths)
// via Gaussian elimination with partial pivoting (zero heap allocation).
bool SolveSmallComplexLinear(std::size_t dim,
                             const std::array<std::complex<double>, kMaxOmpPaths * kMaxOmpPaths>& a,
                             const std::array<std::complex<double>, kMaxOmpPaths>& b,
                             std::array<std::complex<double>, kMaxOmpPaths>& x) noexcept {
  std::array<std::complex<double>, kMaxOmpPaths * kMaxOmpPaths> m = a;
  std::array<std::complex<double>, kMaxOmpPaths> rhs = b;

  for (std::size_t col = 0U; col < dim; ++col) {
    std::size_t pivot_row = col;
    double max_abs = std::abs(m[col * dim + col]);
    for (std::size_t r = col + 1U; r < dim; ++r) {
      const double v = std::abs(m[r * dim + col]);
      if (v > max_abs) {
        max_abs = v;
        pivot_row = r;
      }
    }
    if (max_abs < 1e-18 || !std::isfinite(max_abs)) {
      return false;
    }
    if (pivot_row != col) {
      for (std::size_t k = col; k < dim; ++k) {
        std::swap(m[col * dim + k], m[pivot_row * dim + k]);
      }
      std::swap(rhs[col], rhs[pivot_row]);
    }
    const std::complex<double> piv = m[col * dim + col];
    for (std::size_t r = col + 1U; r < dim; ++r) {
      const std::complex<double> factor = m[r * dim + col] / piv;
      m[r * dim + col] = {0.0, 0.0};
      for (std::size_t k = col + 1U; k < dim; ++k) {
        m[r * dim + k] -= factor * m[col * dim + k];
      }
      rhs[r] -= factor * rhs[col];
    }
  }

  for (std::size_t i = dim; i > 0U; --i) {
    const std::size_t r = i - 1U;
    std::complex<double> sum = rhs[r];
    for (std::size_t k = r + 1U; k < dim; ++k) {
      sum -= m[r * dim + k] * x[k];
    }
    x[r] = sum / m[r * dim + r];
  }
  return true;
}

bool InvertSmallHermitian(
    std::size_t dim, const std::array<std::complex<double>, kMaxOmpPaths * kMaxOmpPaths>& g,
    std::array<std::complex<double>, kMaxOmpPaths * kMaxOmpPaths>& inv) noexcept {
  for (std::size_t col = 0U; col < dim; ++col) {
    std::array<std::complex<double>, kMaxOmpPaths> e{};
    std::array<std::complex<double>, kMaxOmpPaths> sol{};
    e[col] = {1.0, 0.0};
    if (!SolveSmallComplexLinear(dim, g, e, sol)) {
      return false;
    }
    for (std::size_t r = 0U; r < dim; ++r) {
      inv[r * dim + col] = sol[r];
    }
  }
  return true;
}

std::size_t OsCfarDetectInto(const double* envelope, std::size_t count, std::size_t dp_idx,
                             std::size_t search_lo, std::size_t search_hi,
                             const SonarDspConfig& cfg, double* ref_buf, double* side_buf,
                             double* abs_dev_buf, PeakCandidate* out_cands,
                             std::size_t out_cap) noexcept {
  if (envelope == nullptr || count < 3U || out_cands == nullptr || out_cap == 0U) {
    return 0U;
  }
  const std::size_t lo = std::max<std::size_t>(1U, search_lo);
  const std::size_t hi = std::min(count - 1U, search_hi);
  if (lo >= hi) {
    return 0U;
  }

  const std::size_t g = cfg.cfar_guard_half;
  const std::size_t r = cfg.cfar_ref_half;
  const std::size_t dp_ex_lo = dp_idx > g ? dp_idx - g : 0U;
  const std::size_t dp_ex_hi = dp_idx + g;
  const std::size_t ref_cap = std::min(kMaxCfarRefWindow, 2U * r + 4U);

  std::array<std::pair<double, std::size_t>, kMaxRawPeaks> raw_peaks{};
  std::size_t raw_count = 0U;

  for (std::size_t i = lo; i < hi; ++i) {
    const double val = envelope[i];
    if (val < envelope[i - 1U] || val < envelope[i + 1U] || val <= 0.0) {
      continue;
    }

    const std::size_t left_lo = i > (g + r) ? i - g - r : 0U;
    const std::size_t left_hi = i > g ? i - g : 0U;
    const std::size_t right_lo = std::min(count, i + g + 1U);
    const std::size_t right_hi = std::min(count, i + g + 1U + r);

    std::size_t ref_len = 0U;
    for (std::size_t j = left_lo; j < left_hi && ref_len < ref_cap; ++j) {
      if (j >= dp_ex_lo && j <= dp_ex_hi) {
        continue;
      }
      ref_buf[ref_len++] = envelope[j];
    }
    for (std::size_t j = right_lo; j < right_hi && ref_len < ref_cap; ++j) {
      if (j >= dp_ex_lo && j <= dp_ex_hi) {
        continue;
      }
      ref_buf[ref_len++] = envelope[j];
    }
    if (ref_len < 16U) {
      continue;
    }

    const auto rank = std::min(
        ref_len - 1U,
        static_cast<std::size_t>(std::floor(cfg.cfar_rank_ratio * static_cast<double>(ref_len))));
    std::nth_element(ref_buf, ref_buf + static_cast<std::ptrdiff_t>(rank),
                     ref_buf + static_cast<std::ptrdiff_t>(ref_len));
    const double noise_est = std::max(ref_buf[rank], 1e-12);
    if (val > cfg.cfar_alpha * noise_est) {
      if (raw_count < kMaxRawPeaks) {
        raw_peaks[raw_count++] = {val, i};
      } else {
        // Keep strongest raw peaks when saturated so strong echoes are never dropped.
        std::size_t min_pos = 0U;
        for (std::size_t m = 1U; m < raw_count; ++m) {
          if (raw_peaks[m].first < raw_peaks[min_pos].first) {
            min_pos = m;
          }
        }
        if (val > raw_peaks[min_pos].first) {
          raw_peaks[min_pos] = {val, i};
        }
      }
    }
  }

  std::sort(raw_peaks.begin(), raw_peaks.begin() + static_cast<std::ptrdiff_t>(raw_count),
            [](const auto& a, const auto& b) { return a.first > b.first; });

  const std::size_t max_keep = std::min(cfg.max_candidates, out_cap);
  std::size_t kept_count = 0U;
  const double sr = static_cast<double>(cfg.chirp.sample_rate_hz);
  const std::size_t psr_cap = 2U * cfg.psr_ref_samples + 4U;

  for (std::size_t p = 0U; p < raw_count && kept_count < max_keep; ++p) {
    const std::size_t idx = raw_peaks[p].second;
    bool suppressed = false;
    for (std::size_t k = 0U; k < kept_count; ++k) {
      const std::size_t prev = out_cands[k].sample_idx;
      const std::size_t diff = idx > prev ? idx - prev : prev - idx;
      if (diff <= cfg.nms_radius_samples) {
        suppressed = true;
        break;
      }
    }
    if (suppressed) {
      continue;
    }

    const double sub = ParabolicPeakInterp(envelope, count, idx);
    const double psr = ComputePsrInto(envelope, count, idx, cfg.psr_guard_samples,
                                      cfg.psr_ref_samples, dp_idx, side_buf, abs_dev_buf, psr_cap);
    const double fwhm = MeasurePeakFwhm(envelope, count, idx);
    out_cands[kept_count++] = PeakCandidate{
        idx, sub, sub / sr, envelope[idx], psr, fwhm, false,
    };
  }
  return kept_count;
}

struct OmpWorkspace {
  std::size_t gate_len = 0U;
  std::size_t grid_count = 0U;
  std::size_t max_template_len = 0U;
  std::vector<std::complex<double>> y_gate;
  std::vector<std::complex<double>> baseband;
  std::vector<double> taus;
  std::vector<double> atom_norms;
  std::vector<std::complex<double>> dict_cols;
  std::vector<std::complex<double>> residual;
  std::vector<std::complex<double>> rem;
  std::vector<std::complex<double>> d_perp;

  bool Init(const SonarDspConfig& cfg, std::size_t template_len) {
    gate_len = 2U * cfg.omp_gate_half_samples + 1U;
    grid_count =
        static_cast<std::size_t>(std::llround(2.0 * static_cast<double>(cfg.omp_grid_half_samples) /
                                              cfg.omp_grid_step_samples)) +
        1U;
    max_template_len = template_len;
    if (gate_len == 0U || gate_len > kMaxOmpGateLen || grid_count < 2U ||
        grid_count > kMaxOmpGridCount || max_template_len < 2U) {
      return false;
    }
    y_gate.assign(gate_len, {0.0, 0.0});
    baseband.assign(max_template_len, {0.0, 0.0});
    taus.assign(grid_count, 0.0);
    atom_norms.assign(grid_count, 1.0);
    dict_cols.assign(grid_count * gate_len, {0.0, 0.0});
    residual.assign(gate_len, {0.0, 0.0});
    rem.assign(gate_len, {0.0, 0.0});
    d_perp.assign(gate_len, {0.0, 0.0});
    return true;
  }
};

std::size_t ComplexOmpResolveInto(const std::complex<float>* complex_mf, std::size_t mf_count,
                                  std::size_t peak_idx,
                                  const std::complex<float>* auto_corr_template,
                                  std::size_t template_count, std::size_t template_center_idx,
                                  const SonarDspConfig& cfg, OmpWorkspace& ws, OmpPath* out_paths,
                                  std::size_t out_cap) noexcept {
  const std::size_t half_gate = cfg.omp_gate_half_samples;
  const std::size_t gate_len = 2U * half_gate + 1U;
  if (complex_mf == nullptr || auto_corr_template == nullptr || out_paths == nullptr ||
      out_cap == 0U || gate_len > ws.gate_len || template_count < 2U ||
      template_count > ws.max_template_len || peak_idx < half_gate ||
      peak_idx + half_gate >= mf_count) {
    return 0U;
  }

  const auto grid_count =
      static_cast<std::size_t>(std::llround(2.0 * static_cast<double>(cfg.omp_grid_half_samples) /
                                            cfg.omp_grid_step_samples)) +
      1U;
  if (grid_count < 2U || grid_count > ws.grid_count) {
    return 0U;
  }

  double y_norm_sq = 0.0;
  for (std::size_t n = 0U; n < gate_len; ++n) {
    const auto v = complex_mf[peak_idx - half_gate + n];
    const std::complex<double> cd(static_cast<double>(v.real()), static_cast<double>(v.imag()));
    ws.y_gate[n] = cd;
    y_norm_sq += std::norm(cd);
  }
  const double y_norm = std::sqrt(y_norm_sq);
  if (!std::isfinite(y_norm) || y_norm < 1e-12) {
    return 0U;
  }

  const double fc_hz = cfg.chirp.f0_hz + 0.5 * cfg.chirp.bandwidth_hz;
  const double fc_norm = fc_hz / static_cast<double>(cfg.chirp.sample_rate_hz);

  for (std::size_t i = 0U; i < template_count; ++i) {
    const double idx_rel = static_cast<double>(i) - static_cast<double>(template_center_idx);
    const double angle = -2.0 * kPi * fc_norm * idx_rel;
    const std::complex<double> demod(std::cos(angle), std::sin(angle));
    const std::complex<double> tv(static_cast<double>(auto_corr_template[i].real()),
                                  static_cast<double>(auto_corr_template[i].imag()));
    ws.baseband[i] = tv * demod;
  }

  const double tau_min = -static_cast<double>(cfg.omp_grid_half_samples);
  const double tau_max = static_cast<double>(cfg.omp_grid_half_samples);
  for (std::size_t g_idx = 0U; g_idx < grid_count; ++g_idx) {
    const double tau = tau_min + (tau_max - tau_min) * static_cast<double>(g_idx) /
                                     static_cast<double>(grid_count - 1U);
    ws.taus[g_idx] = tau;
    ws.atom_norms[g_idx] = 1.0;
    double norm_sq = 0.0;
    for (std::size_t n = 0U; n < gate_len; ++n) {
      const double rel_n = static_cast<double>(n) - static_cast<double>(half_gate);
      const double pos = static_cast<double>(template_center_idx) + rel_n - tau;
      std::complex<double> val{0.0, 0.0};
      if (pos >= 0.0 && pos <= static_cast<double>(template_count - 1U)) {
        const auto i0 = static_cast<std::size_t>(std::floor(pos));
        const std::size_t i1 = std::min(i0 + 1U, template_count - 1U);
        const double frac = pos - static_cast<double>(i0);
        const std::complex<double> bb = (1.0 - frac) * ws.baseband[i0] + frac * ws.baseband[i1];
        const double angle = 2.0 * kPi * fc_norm * (rel_n - tau);
        val = bb * std::complex<double>(std::cos(angle), std::sin(angle));
      }
      ws.dict_cols[g_idx * gate_len + n] = val;
      norm_sq += std::norm(val);
    }
    const double norm = std::sqrt(norm_sq);
    if (norm > 1e-12) {
      ws.atom_norms[g_idx] = norm;
      const double inv_norm = 1.0 / norm;
      for (std::size_t n = 0U; n < gate_len; ++n) {
        ws.dict_cols[g_idx * gate_len + n] *= inv_norm;
      }
    }
  }

  const std::size_t min_grid_sep = std::max<std::size_t>(
      2U, static_cast<std::size_t>(std::llround(3.0 / cfg.omp_grid_step_samples)));
  const std::size_t max_paths = std::min(cfg.omp_max_paths, kMaxOmpPaths);

  std::copy_n(ws.y_gate.data(), gate_len, ws.residual.data());
  std::array<std::size_t, kMaxOmpPaths> selected{};
  std::size_t sel_count = 0U;
  std::array<std::complex<double>, kMaxOmpPaths> alphas{};

  auto is_masked = [&](std::size_t cand, const std::size_t* list, std::size_t len) noexcept {
    for (std::size_t k = 0U; k < len; ++k) {
      const std::size_t diff = cand > list[k] ? cand - list[k] : list[k] - cand;
      if (diff <= min_grid_sep) {
        return true;
      }
    }
    return false;
  };

  auto dot_col = [&](std::size_t col, const std::complex<double>* vec) noexcept {
    std::complex<double> acc{0.0, 0.0};
    const std::complex<double>* d = &ws.dict_cols[col * gate_len];
    for (std::size_t n = 0U; n < gate_len; ++n) {
      acc += std::conj(d[n]) * vec[n];
    }
    return acc;
  };

  auto solve_support = [&](const std::size_t* sup, std::size_t dim,
                           std::array<std::complex<double>, kMaxOmpPaths>& out_a) noexcept {
    std::array<std::complex<double>, kMaxOmpPaths * kMaxOmpPaths> gram{};
    std::array<std::complex<double>, kMaxOmpPaths> rhs{};
    for (std::size_t r = 0U; r < dim; ++r) {
      rhs[r] = dot_col(sup[r], ws.y_gate.data());
      for (std::size_t c = 0U; c < dim; ++c) {
        std::complex<double> acc{0.0, 0.0};
        const std::complex<double>* dr = &ws.dict_cols[sup[r] * gate_len];
        const std::complex<double>* dc = &ws.dict_cols[sup[c] * gate_len];
        for (std::size_t n = 0U; n < gate_len; ++n) {
          acc += std::conj(dr[n]) * dc[n];
        }
        if (r == c) {
          acc += 1e-10;
        }
        gram[r * dim + c] = acc;
      }
    }
    return SolveSmallComplexLinear(dim, gram, rhs, out_a);
  };

  for (std::size_t iter = 0U; iter < max_paths; ++iter) {
    double best_score = -1.0;
    std::size_t best_g = 0U;
    for (std::size_t g_idx = 0U; g_idx < grid_count; ++g_idx) {
      if (is_masked(g_idx, selected.data(), sel_count)) {
        continue;
      }
      const double sc = std::abs(dot_col(g_idx, ws.residual.data()));
      if (sc > best_score) {
        best_score = sc;
        best_g = g_idx;
      }
    }
    if (best_score <= 0.0) {
      break;
    }
    std::array<std::size_t, kMaxOmpPaths> prev_selected = selected;
    const std::size_t prev_sel_count = sel_count;
    selected[sel_count++] = best_g;

    // Orthogonalized cyclic LS coordinate refinement (matches Python RELAX/back-fitting OMP).
    if (sel_count >= 2U) {
      std::array<std::size_t, kMaxOmpPaths> others{};
      std::array<std::complex<double>, kMaxOmpPaths * kMaxOmpPaths> gram_o{};
      std::array<std::complex<double>, kMaxOmpPaths * kMaxOmpPaths> inv_o{};
      std::array<std::complex<double>, kMaxOmpPaths> proj_coeffs{};

      for (int sweep = 0; sweep < 4; ++sweep) {
        bool changed = false;
        for (std::size_t m = 0U; m < sel_count; ++m) {
          std::size_t dim_o = 0U;
          for (std::size_t j = 0U; j < sel_count; ++j) {
            if (j != m) {
              others[dim_o++] = selected[j];
            }
          }
          for (std::size_t r = 0U; r < dim_o; ++r) {
            for (std::size_t c = 0U; c < dim_o; ++c) {
              std::complex<double> acc{0.0, 0.0};
              const std::complex<double>* dr = &ws.dict_cols[others[r] * gate_len];
              const std::complex<double>* dc = &ws.dict_cols[others[c] * gate_len];
              for (std::size_t n = 0U; n < gate_len; ++n) {
                acc += std::conj(dr[n]) * dc[n];
              }
              if (r == c) {
                acc += 1e-10;
              }
              gram_o[r * dim_o + c] = acc;
            }
          }
          if (!InvertSmallHermitian(dim_o, gram_o, inv_o)) {
            continue;
          }

          // Compute residual rem = (I - P_o) y_gate.
          std::array<std::complex<double>, kMaxOmpPaths> oy{};
          for (std::size_t r = 0U; r < dim_o; ++r) {
            oy[r] = dot_col(others[r], ws.y_gate.data());
          }
          for (std::size_t r = 0U; r < dim_o; ++r) {
            std::complex<double> s{0.0, 0.0};
            for (std::size_t c = 0U; c < dim_o; ++c) {
              s += inv_o[r * dim_o + c] * oy[c];
            }
            proj_coeffs[r] = s;
          }
          for (std::size_t n = 0U; n < gate_len; ++n) {
            std::complex<double> p{0.0, 0.0};
            for (std::size_t r = 0U; r < dim_o; ++r) {
              p += ws.dict_cols[others[r] * gate_len + n] * proj_coeffs[r];
            }
            ws.rem[n] = ws.y_gate[n] - p;
          }

          double best_m_score = -1.0;
          std::size_t best_m = selected[m];
          std::array<std::complex<double>, kMaxOmpPaths> og{};
          for (std::size_t g_idx = 0U; g_idx < grid_count; ++g_idx) {
            if (is_masked(g_idx, others.data(), dim_o)) {
              continue;
            }
            const std::complex<double> num_c = dot_col(g_idx, ws.rem.data());
            const double num = std::norm(num_c);

            for (std::size_t r = 0U; r < dim_o; ++r) {
              std::complex<double> acc{0.0, 0.0};
              const std::complex<double>* dr = &ws.dict_cols[others[r] * gate_len];
              const std::complex<double>* dg = &ws.dict_cols[g_idx * gate_len];
              for (std::size_t n = 0U; n < gate_len; ++n) {
                acc += std::conj(dr[n]) * dg[n];
              }
              og[r] = acc;
            }
            for (std::size_t r = 0U; r < dim_o; ++r) {
              std::complex<double> s{0.0, 0.0};
              for (std::size_t c = 0U; c < dim_o; ++c) {
                s += inv_o[r * dim_o + c] * og[c];
              }
              proj_coeffs[r] = s;
            }
            double den = 0.0;
            for (std::size_t n = 0U; n < gate_len; ++n) {
              std::complex<double> p{0.0, 0.0};
              for (std::size_t r = 0U; r < dim_o; ++r) {
                p += ws.dict_cols[others[r] * gate_len + n] * proj_coeffs[r];
              }
              ws.d_perp[n] = ws.dict_cols[g_idx * gate_len + n] - p;
              den += std::norm(ws.d_perp[n]);
            }
            const double sc = den > 1e-4 ? num / den : -1.0;
            if (sc > best_m_score) {
              best_m_score = sc;
              best_m = g_idx;
            }
          }
          if (best_m != selected[m]) {
            selected[m] = best_m;
            changed = true;
          }
        }
        if (!changed) {
          break;
        }
      }
    }

    if (!solve_support(selected.data(), sel_count, alphas)) {
      selected = prev_selected;
      sel_count = prev_sel_count;
      break;
    }
    double res_sq = 0.0;
    for (std::size_t n = 0U; n < gate_len; ++n) {
      std::complex<double> recon{0.0, 0.0};
      for (std::size_t k = 0U; k < sel_count; ++k) {
        recon += ws.dict_cols[selected[k] * gate_len + n] * alphas[k];
      }
      ws.residual[n] = ws.y_gate[n] - recon;
      res_sq += std::norm(ws.residual[n]);
    }
    if (std::sqrt(res_sq) / y_norm < cfg.omp_residual_tol) {
      break;
    }
  }

  if (sel_count == 0U) {
    return 0U;
  }

  std::array<OmpPath, kMaxOmpPaths> raw{};
  for (std::size_t k = 0U; k < sel_count; ++k) {
    const std::size_t g_idx = selected[k];
    raw[k] = OmpPath{
        static_cast<double>(peak_idx) + ws.taus[g_idx],
        std::abs(alphas[k]) / ws.atom_norms[g_idx],
    };
  }
  std::sort(raw.begin(), raw.begin() + static_cast<std::ptrdiff_t>(sel_count),
            [](const OmpPath& a, const OmpPath& b) { return a.amplitude > b.amplitude; });

  const double max_amp = raw[0].amplitude;
  std::size_t out_len = 0U;
  for (std::size_t k = 0U; k < sel_count && out_len < out_cap; ++k) {
    if (raw[k].amplitude >= 0.15 * max_amp) {
      out_paths[out_len++] = raw[k];
    }
  }
  return out_len;
}

std::size_t PairUpDownInto(const PeakCandidate* up_cands, std::size_t up_count,
                           const PeakCandidate* down_cands, std::size_t down_count,
                           const PeakCandidate& dp_up, const PeakCandidate& dp_down,
                           const SonarDspConfig& cfg, std::optional<double> v_r_hint_mps,
                           PairedCandidate* out_pairs, std::size_t out_cap) noexcept {
  if (up_count == 0U || down_count == 0U || out_pairs == nullptr || out_cap == 0U) {
    return 0U;
  }
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const double c_mps = SpeedOfSoundMps(cfg.temperature_c);
  const double mu = cfg.chirp.bandwidth_hz / cfg.chirp.chirp_duration_s;
  const double fc = cfg.chirp.f0_hz + 0.5 * cfg.chirp.bandwidth_hz;
  const double expected_diff_s =
      v_r_hint_mps.has_value() ? (4.0 * fc * (*v_r_hint_mps)) / (mu * c_mps) : 0.0;

  struct ScoredPair {
    double score = 0.0;
    std::size_t up_i = 0U;
    std::size_t down_j = 0U;
  };
  std::array<ScoredPair, kMaxPairList> scored{};
  std::size_t scored_count = 0U;

  for (std::size_t i = 0U; i < up_count; ++i) {
    const double lag_up_s = (up_cands[i].sub_sample_idx - dp_up.sub_sample_idx) / fs;
    for (std::size_t j = 0U; j < down_count; ++j) {
      const double lag_down_s = (down_cands[j].sub_sample_idx - dp_down.sub_sample_idx) / fs;
      const double diff_err_s = std::fabs((lag_down_s - lag_up_s) - expected_diff_s);
      if (diff_err_s > cfg.max_pair_lag_diff_s) {
        continue;
      }
      const double amp_hi = std::max(up_cands[i].amplitude, down_cands[j].amplitude);
      const double amp_lo =
          std::max(std::min(up_cands[i].amplitude, down_cands[j].amplitude), 1e-12);
      const double amp_ratio = amp_hi / amp_lo;
      if (amp_ratio > cfg.max_pair_amp_ratio) {
        continue;
      }
      if (scored_count < kMaxPairList) {
        const double sc = diff_err_s / cfg.max_pair_lag_diff_s + 0.25 * std::log(amp_ratio);
        scored[scored_count++] = ScoredPair{sc, i, j};
      }
    }
  }

  std::sort(scored.begin(), scored.begin() + static_cast<std::ptrdiff_t>(scored_count),
            [](const ScoredPair& a, const ScoredPair& b) { return a.score < b.score; });

  std::array<bool, kMaxSonarCandidates> used_up{};
  std::array<bool, kMaxSonarCandidates> used_down{};
  const std::size_t max_out = std::min(cfg.max_candidates, out_cap);
  std::size_t out_count = 0U;

  for (std::size_t p = 0U; p < scored_count && out_count < max_out; ++p) {
    const std::size_t i = scored[p].up_i;
    const std::size_t j = scored[p].down_j;
    if (i >= kMaxSonarCandidates || j >= kMaxSonarCandidates || used_up[i] || used_down[j]) {
      continue;
    }
    used_up[i] = true;
    used_down[j] = true;

    const PeakCandidate& cu = up_cands[i];
    const PeakCandidate& cd = down_cands[j];
    const double lag_up_samples = cu.sub_sample_idx - dp_up.sub_sample_idx;
    const double lag_down_samples = cd.sub_sample_idx - dp_down.sub_sample_idx;
    const double lag_up_s = lag_up_samples / fs;
    const double lag_down_s = lag_down_samples / fs;

    const double tau_echo_s = 0.5 * (lag_up_s + lag_down_s) + cfg.speaker_mic_baseline_m / c_mps;
    const double distance_m = 0.5 * c_mps * tau_echo_s;
    const double radial_vel_mps = (lag_down_s - lag_up_s) * mu * c_mps / (4.0 * fc);
    out_pairs[out_count++] = PairedCandidate{
        tau_echo_s,
        distance_m,
        radial_vel_mps,
        cu.psr,
        cd.psr,
        std::min(cu.psr, cd.psr),
        cu.amplitude,
        cd.amplitude,
        lag_up_samples,
        lag_down_samples,
        cu.fwhm_samples,
        cd.fwhm_samples,
        cu.omp_refined || cd.omp_refined,
    };
  }

  std::sort(out_pairs, out_pairs + static_cast<std::ptrdiff_t>(out_count),
            [](const PairedCandidate& a, const PairedCandidate& b) { return a.psr > b.psr; });
  return out_count;
}

}  // namespace

int SonarDspConfig::PeriodSamples() const {
  return static_cast<int>(std::llround(period_s * static_cast<double>(chirp.sample_rate_hz)));
}

int SonarDspConfig::InterPairSamples() const {
  return static_cast<int>(std::llround((chirp.chirp_duration_s + chirp.inter_chirp_gap_s) *
                                       static_cast<double>(chirp.sample_rate_hz)));
}

bool SonarDspConfig::IsValid() const {
  const double omp_grid_ratio =
      (std::isfinite(omp_grid_step_samples) && omp_grid_step_samples > 0.0)
          ? (2.0 * static_cast<double>(omp_grid_half_samples) / omp_grid_step_samples)
          : std::numeric_limits<double>::infinity();
  return chirp.IsValid() && std::isfinite(period_s) && period_s > 0.0 && IsPowerOfTwo(fft_size) &&
         fft_size >= static_cast<std::size_t>(chirp.NumSamples()) * 3U &&
         std::isfinite(temperature_c) && std::isfinite(speaker_mic_baseline_m) &&
         speaker_mic_baseline_m >= 0.0 && std::isfinite(clip_threshold_ratio) &&
         clip_threshold_ratio > 0.0 && clip_threshold_ratio <= 1.0 &&
         std::isfinite(full_scale_amplitude) && full_scale_amplitude > 0.0 &&
         std::isfinite(direct_path_exclusion_s) && direct_path_exclusion_s >= 0.0 &&
         std::isfinite(min_wall_distance_m) && std::isfinite(max_wall_distance_m) &&
         min_wall_distance_m > 0.0 && max_wall_distance_m > min_wall_distance_m &&
         std::isfinite(gcc_phat_eps) && gcc_phat_eps > 0.0 && static_stack_size >= 1U &&
         static_stack_size <= kMaxStackDepth && motion_stack_size >= 1U &&
         motion_stack_size <= static_stack_size && std::isfinite(motion_vel_threshold_mps) &&
         motion_vel_threshold_mps >= 0.0 && max_phase_jitter_samples >= 0 && cfar_ref_half >= 8U &&
         cfar_ref_half <= (kMaxCfarRefWindow - 4U) / 2U && cfar_rank_ratio > 0.0 &&
         cfar_rank_ratio < 1.0 && std::isfinite(cfar_alpha) && cfar_alpha > 0.0 &&
         nms_radius_samples >= 1U && max_candidates >= 1U &&
         max_candidates <= kMaxSonarCandidates && psr_ref_samples >= 8U &&
         std::isfinite(min_wall_psr) && min_wall_psr > 0.0 && std::isfinite(max_pair_lag_diff_s) &&
         max_pair_lag_diff_s > 0.0 && std::isfinite(max_pair_amp_ratio) &&
         max_pair_amp_ratio >= 1.0 && std::isfinite(omp_fwhm_trigger_ratio) &&
         omp_fwhm_trigger_ratio > 1.0 && omp_max_paths >= 1U && omp_max_paths <= kMaxOmpPaths &&
         omp_residual_tol > 0.0 && omp_residual_tol < 1.0 && omp_gate_half_samples >= 4U &&
         omp_gate_half_samples <= (kMaxOmpGateLen - 1U) / 2U && omp_grid_half_samples >= 1U &&
         std::isfinite(omp_grid_ratio) &&
         omp_grid_ratio + 1.0 <= static_cast<double>(kMaxOmpGridCount);
}

double SpeedOfSoundMps(double temperature_c) noexcept {
  return kSpeedOfSound0CMps + kSpeedOfSoundTempCoeff * temperature_c;
}

RawClipResult CheckRawClipping(const float* samples, std::size_t count, double clip_threshold_ratio,
                               double full_scale_amplitude) noexcept {
  if (samples == nullptr || count == 0U) {
    return RawClipResult{false, 0.0F};
  }
  float max_abs = 0.0F;
  for (std::size_t i = 0U; i < count; ++i) {
    const float s = samples[i];
    if (!std::isfinite(s)) {
      return RawClipResult{false, std::numeric_limits<float>::infinity()};
    }
    max_abs = std::max(max_abs, std::fabs(s));
  }
  const auto threshold = static_cast<float>(clip_threshold_ratio * full_scale_amplitude);
  return RawClipResult{max_abs < threshold, max_abs};
}

double ParabolicPeakInterp(const double* envelope, std::size_t count,
                           std::size_t peak_idx) noexcept {
  if (envelope == nullptr || peak_idx == 0U || peak_idx + 1U >= count) {
    return static_cast<double>(peak_idx);
  }
  const double e_prev = envelope[peak_idx - 1U];
  const double e_curr = envelope[peak_idx];
  const double e_next = envelope[peak_idx + 1U];
  const double denom = 2.0 * (e_prev - 2.0 * e_curr + e_next);
  if (std::fabs(denom) < 1e-18) {
    return static_cast<double>(peak_idx);
  }
  const double delta = std::clamp((e_prev - e_next) / denom, -0.5, 0.5);
  return static_cast<double>(peak_idx) + delta;
}

double MeasurePeakFwhm(const double* envelope, std::size_t count, std::size_t peak_idx,
                       std::size_t max_search_radius) noexcept {
  if (envelope == nullptr || count < 3U || peak_idx == 0U || peak_idx + 1U >= count) {
    return 0.0;
  }
  const double peak_val = envelope[peak_idx];
  if (!std::isfinite(peak_val) || peak_val <= 0.0) {
    return 0.0;
  }
  const double half = 0.5 * peak_val;

  const std::size_t left_limit = peak_idx > max_search_radius ? peak_idx - max_search_radius : 0U;
  double left_pos = static_cast<double>(left_limit);
  std::size_t idx = peak_idx;
  while (idx > left_limit && envelope[idx] >= half) {
    --idx;
  }
  if (envelope[idx] < half) {
    const double v0 = envelope[idx];
    const double v1 = envelope[idx + 1U];
    const double denom = v1 - v0;
    const double frac = std::fabs(denom) > 1e-18 ? (half - v0) / denom : 0.0;
    left_pos = static_cast<double>(idx) + std::clamp(frac, 0.0, 1.0);
  }

  const std::size_t right_limit = std::min(count - 1U, peak_idx + max_search_radius);
  double right_pos = static_cast<double>(right_limit);
  idx = peak_idx;
  while (idx < right_limit && envelope[idx] >= half) {
    ++idx;
  }
  if (envelope[idx] < half) {
    const double v0 = envelope[idx - 1U];
    const double v1 = envelope[idx];
    const double denom = v0 - v1;
    const double frac = std::fabs(denom) > 1e-18 ? (v0 - half) / denom : 0.0;
    right_pos = static_cast<double>(idx - 1U) + std::clamp(frac, 0.0, 1.0);
  }

  return std::max(0.0, right_pos - left_pos);
}

double ComputePsr(const double* envelope, std::size_t count, std::size_t peak_idx,
                  std::size_t guard_samples, std::size_t ref_samples,
                  std::optional<std::size_t> exclude_idx) {
  const std::size_t cap = 2U * ref_samples + 4U;
  std::vector<double> side_buf(cap);
  std::vector<double> abs_dev_buf(cap);
  return ComputePsrInto(envelope, count, peak_idx, guard_samples, ref_samples, exclude_idx,
                        side_buf.data(), abs_dev_buf.data(), cap);
}

std::vector<PeakCandidate> OsCfarDetect(const double* envelope, std::size_t count,
                                        std::size_t dp_idx, std::size_t search_lo,
                                        std::size_t search_hi, const SonarDspConfig& cfg) {
  const std::size_t ref_cap = std::min(kMaxCfarRefWindow, 2U * cfg.cfar_ref_half + 4U);
  const std::size_t psr_cap = 2U * cfg.psr_ref_samples + 4U;
  std::vector<double> ref_buf(ref_cap);
  std::vector<double> side_buf(psr_cap);
  std::vector<double> abs_dev_buf(psr_cap);
  std::vector<PeakCandidate> out(cfg.max_candidates);
  const std::size_t n =
      OsCfarDetectInto(envelope, count, dp_idx, search_lo, search_hi, cfg, ref_buf.data(),
                       side_buf.data(), abs_dev_buf.data(), out.data(), out.size());
  out.resize(n);
  return out;
}

std::vector<OmpPath> ComplexOmpResolve(const std::complex<float>* complex_mf, std::size_t mf_count,
                                       std::size_t peak_idx,
                                       const std::complex<float>* auto_corr_template,
                                       std::size_t template_count, std::size_t template_center_idx,
                                       const SonarDspConfig& cfg) {
  std::vector<OmpPath> out(cfg.omp_max_paths);
  OmpWorkspace ws;
  if (!ws.Init(cfg, template_count)) {
    return {};
  }
  const std::size_t n =
      ComplexOmpResolveInto(complex_mf, mf_count, peak_idx, auto_corr_template, template_count,
                            template_center_idx, cfg, ws, out.data(), out.size());
  out.resize(n);
  return out;
}

std::vector<PairedCandidate> PairUpDownCandidates(const std::vector<PeakCandidate>& up_candidates,
                                                  const std::vector<PeakCandidate>& down_candidates,
                                                  const PeakCandidate& dp_up,
                                                  const PeakCandidate& dp_down,
                                                  const SonarDspConfig& cfg,
                                                  std::optional<double> v_r_hint_mps) {
  std::vector<PairedCandidate> out(cfg.max_candidates);
  const std::size_t n = PairUpDownInto(up_candidates.data(), up_candidates.size(),
                                       down_candidates.data(), down_candidates.size(), dp_up,
                                       dp_down, cfg, v_r_hint_mps, out.data(), out.size());
  out.resize(n);
  return out;
}

struct FftMatchedFilter::Impl {
  SonarDspConfig cfg;
  std::size_t fft_size = 0U;
  std::size_t chirp_len = 0U;
  std::size_t k_lo = 0U;
  std::size_t k_hi = 0U;
  bool initialized = false;

  SetupPtr real_setup;
  SetupPtr cplx_setup;
  AlignedFloatPtr real_in;
  AlignedFloatPtr real_spec;
  AlignedFloatPtr real_work;
  AlignedFloatPtr cplx_spec;
  AlignedFloatPtr cplx_out;
  AlignedFloatPtr cplx_work;

  std::vector<std::complex<float>> spec_up_conj;
  std::vector<std::complex<float>> spec_down_conj;
  std::vector<std::complex<float>> auto_corr_up;
  std::size_t auto_corr_up_center = 0U;
  std::vector<std::complex<float>> auto_corr_down;
  std::size_t auto_corr_down_center = 0U;
  double ref_fwhm_samples = 0.0;

  explicit Impl(const SonarDspConfig& c) : cfg(c) {
    if (!cfg.IsValid()) {
      return;
    }
    fft_size = cfg.fft_size;
    chirp_len = static_cast<std::size_t>(cfg.chirp.NumSamples());
    const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
    k_lo = std::max<std::size_t>(
        1U,
        static_cast<std::size_t>(std::ceil(cfg.chirp.f0_hz * static_cast<double>(fft_size) / fs)));
    k_hi = std::min(fft_size / 2U - 1U,
                    static_cast<std::size_t>(std::floor((cfg.chirp.f0_hz + cfg.chirp.bandwidth_hz) *
                                                        static_cast<double>(fft_size) / fs)));
    if (k_lo > k_hi) {
      return;
    }

    real_setup.reset(pffft_new_setup(static_cast<int>(fft_size), PFFFT_REAL));
    cplx_setup.reset(pffft_new_setup(static_cast<int>(fft_size), PFFFT_COMPLEX));
    real_in = AllocAlignedFloats(fft_size);
    real_spec = AllocAlignedFloats(fft_size);
    real_work = AllocAlignedFloats(fft_size);
    cplx_spec = AllocAlignedFloats(2U * fft_size);
    cplx_out = AllocAlignedFloats(2U * fft_size);
    cplx_work = AllocAlignedFloats(2U * fft_size);
    if (!real_setup || !cplx_setup || !real_in || !real_spec || !real_work || !cplx_spec ||
        !cplx_out || !cplx_work) {
      return;
    }

    const auto up_ref = GenerateUpChirp(cfg.chirp);
    const auto down_ref = GenerateDownChirp(cfg.chirp);
    if (up_ref.size() != chirp_len || down_ref.size() != chirp_len) {
      return;
    }

    auto compute_conj_spec = [&](const std::vector<float>& ref,
                                 std::vector<std::complex<float>>& out_conj) {
      std::fill_n(real_in.get(), fft_size, 0.0F);
      std::copy_n(ref.data(), ref.size(), real_in.get());
      pffft_transform_ordered(real_setup.get(), real_in.get(), real_spec.get(), real_work.get(),
                              PFFFT_FORWARD);
      out_conj.assign(fft_size / 2U + 1U, std::complex<float>{0.0F, 0.0F});
      out_conj[0] = {real_spec.get()[0], 0.0F};
      out_conj[fft_size / 2U] = {real_spec.get()[1], 0.0F};
      for (std::size_t k = 1U; k < fft_size / 2U; ++k) {
        out_conj[k] = {real_spec.get()[2U * k], -real_spec.get()[2U * k + 1U]};
      }
    };

    compute_conj_spec(up_ref, spec_up_conj);
    compute_conj_spec(down_ref, spec_down_conj);
    initialized = true;

    // Precompute normalized complex analytic autocorrelation templates for OMP.
    auto build_autocorr = [&](const std::vector<float>& ref, bool is_up,
                              std::vector<std::complex<float>>& out_ac, std::size_t& out_center,
                              double* out_fwhm) {
      std::vector<float> padded(3U * chirp_len, 0.0F);
      std::copy_n(ref.data(), chirp_len, padded.data() + static_cast<std::ptrdiff_t>(chirp_len));
      const std::size_t valid_len = padded.size() - chirp_len + 1U;
      out_ac.resize(valid_len);
      std::vector<double> env(valid_len, 0.0);
      const std::size_t ac_len = CorrelateInto(padded.data(), padded.size(), is_up, out_ac.data(),
                                               env.data(), valid_len, false);
      if (ac_len != valid_len) {
        return false;
      }
      std::size_t peak_i = 0U;
      for (std::size_t i = 1U; i < valid_len; ++i) {
        if (env[i] > env[peak_i]) {
          peak_i = i;
        }
      }
      const auto norm = static_cast<float>(std::max(env[peak_i], 1e-12));
      for (auto& v : out_ac) {
        v /= norm;
      }
      out_center = peak_i;
      if (out_fwhm != nullptr) {
        *out_fwhm = MeasurePeakFwhm(env.data(), valid_len, peak_i);
      }
      return true;
    };

    if (!build_autocorr(up_ref, true, auto_corr_up, auto_corr_up_center, &ref_fwhm_samples) ||
        !build_autocorr(down_ref, false, auto_corr_down, auto_corr_down_center, nullptr)) {
      initialized = false;
    }
  }

  std::size_t CorrelateInto(const float* rx_samples, std::size_t count, bool is_up,
                            std::complex<float>* out_complex, double* out_envelope,
                            std::size_t out_capacity, std::optional<bool> use_gcc_phat) noexcept {
    if (!initialized || rx_samples == nullptr || count < chirp_len || count > fft_size) {
      return 0U;
    }
    const std::size_t valid_len = count - chirp_len + 1U;
    if (out_capacity < valid_len || out_complex == nullptr || out_envelope == nullptr) {
      return 0U;
    }

    std::copy_n(rx_samples, count, real_in.get());
    std::fill_n(real_in.get() + static_cast<std::ptrdiff_t>(count), fft_size - count, 0.0F);
    pffft_transform_ordered(real_setup.get(), real_in.get(), real_spec.get(), real_work.get(),
                            PFFFT_FORWARD);

    std::fill_n(cplx_spec.get(), 2U * fft_size, 0.0F);
    const auto& ref_conj = is_up ? spec_up_conj : spec_down_conj;
    const bool gcc = use_gcc_phat.value_or(cfg.use_gcc_phat);
    const auto eps = static_cast<float>(cfg.gcc_phat_eps);

    for (std::size_t k = k_lo; k <= k_hi; ++k) {
      const std::complex<float> xk(real_spec.get()[2U * k], real_spec.get()[2U * k + 1U]);
      std::complex<float> prod = xk * ref_conj[k];
      if (gcc) {
        const float denom = std::max(std::abs(prod), eps);
        prod /= denom;
      }
      // Factor 2.0 on positive frequencies implements one-sided Hilbert analytic signal.
      cplx_spec.get()[2U * k] = 2.0F * prod.real();
      cplx_spec.get()[2U * k + 1U] = 2.0F * prod.imag();
    }

    pffft_transform_ordered(cplx_setup.get(), cplx_spec.get(), cplx_out.get(), cplx_work.get(),
                            PFFFT_BACKWARD);
    const float inv_n = 1.0F / static_cast<float>(fft_size);
    for (std::size_t i = 0U; i < valid_len; ++i) {
      const float re = cplx_out.get()[2U * i] * inv_n;
      const float im = cplx_out.get()[2U * i + 1U] * inv_n;
      out_complex[i] = {re, im};
      out_envelope[i] = std::hypot(static_cast<double>(re), static_cast<double>(im));
    }
    return valid_len;
  }
};

FftMatchedFilter::FftMatchedFilter(const SonarDspConfig& cfg)
    : impl_(std::make_unique<Impl>(cfg)) {}
FftMatchedFilter::~FftMatchedFilter() = default;
FftMatchedFilter::FftMatchedFilter(FftMatchedFilter&&) noexcept = default;
FftMatchedFilter& FftMatchedFilter::operator=(FftMatchedFilter&&) noexcept = default;

bool FftMatchedFilter::IsInitialized() const noexcept {
  return impl_ && impl_->initialized;
}
std::size_t FftMatchedFilter::FftSize() const noexcept {
  return impl_ ? impl_->fft_size : 0U;
}
std::size_t FftMatchedFilter::ChirpLen() const noexcept {
  return impl_ ? impl_->chirp_len : 0U;
}
std::size_t FftMatchedFilter::BandBinLo() const noexcept {
  return impl_ ? impl_->k_lo : 0U;
}
std::size_t FftMatchedFilter::BandBinHi() const noexcept {
  return impl_ ? impl_->k_hi : 0U;
}
double FftMatchedFilter::ReferenceFwhmSamples() const noexcept {
  return impl_ ? impl_->ref_fwhm_samples : 0.0;
}
const std::vector<std::complex<float>>& FftMatchedFilter::AutoCorrUp() const noexcept {
  static const std::vector<std::complex<float>> kEmpty;
  return impl_ ? impl_->auto_corr_up : kEmpty;
}
std::size_t FftMatchedFilter::AutoCorrUpCenter() const noexcept {
  return impl_ ? impl_->auto_corr_up_center : 0U;
}
const std::vector<std::complex<float>>& FftMatchedFilter::AutoCorrDown() const noexcept {
  static const std::vector<std::complex<float>> kEmpty;
  return impl_ ? impl_->auto_corr_down : kEmpty;
}
std::size_t FftMatchedFilter::AutoCorrDownCenter() const noexcept {
  return impl_ ? impl_->auto_corr_down_center : 0U;
}

std::size_t FftMatchedFilter::CorrelateAnalyticInto(const float* rx_samples, std::size_t count,
                                                    bool is_up, std::complex<float>* out_complex,
                                                    double* out_envelope, std::size_t out_capacity,
                                                    std::optional<bool> use_gcc_phat) noexcept {
  if (!impl_) {
    return 0U;
  }
  return impl_->CorrelateInto(rx_samples, count, is_up, out_complex, out_envelope, out_capacity,
                              use_gcc_phat);
}

struct SonarDspPipeline::Impl {
  SonarDspConfig cfg;
  FftMatchedFilter mf;
  bool initialized = false;

  std::size_t pre_up = 0U;
  std::size_t post_up = 0U;
  std::size_t pre_down = 0U;
  std::size_t post_down = 0U;
  std::size_t min_lag_samples = 0U;
  std::size_t max_lag_samples = 0U;
  std::size_t slice_up_len = 0U;
  std::size_t slice_down_len = 0U;

  // Preallocated scratch buffers (zero heap allocations in ProcessFrame).
  std::vector<std::complex<float>> cmf_up;
  std::vector<std::complex<float>> cmf_down;
  std::vector<double> env_up;
  std::vector<double> env_down;
  std::vector<double> stacked_up;
  std::vector<double> stacked_down;
  std::vector<double> ref_buf;
  std::vector<double> side_buf;
  std::vector<double> abs_dev_buf;
  std::vector<double> median_buf;
  OmpWorkspace omp_ws;

  std::vector<std::vector<double>> up_history;
  std::vector<std::vector<double>> down_history;
  std::size_t hist_head = 0U;
  std::size_t hist_count = 0U;
  std::optional<double> last_v_r_mps;
  std::size_t missed_motion_frames = 0U;

  explicit Impl(const SonarDspConfig& c) : cfg(c), mf(c) {
    if (!mf.IsInitialized()) {
      return;
    }
    const double sr = static_cast<double>(cfg.chirp.sample_rate_hz);
    const double c_mps = SpeedOfSoundMps(cfg.temperature_c);
    const auto inter_pair = static_cast<std::size_t>(std::max(1, cfg.InterPairSamples()));
    const auto period_n = static_cast<std::size_t>(std::max(1, cfg.PeriodSamples()));
    const std::size_t chirp_n = mf.ChirpLen();

    const std::size_t up_free = inter_pair > chirp_n ? inter_pair - chirp_n : 1U;
    const std::size_t down_free =
        period_n > (inter_pair + chirp_n) ? period_n - inter_pair - chirp_n : 1U;

    max_lag_samples = static_cast<std::size_t>(
        std::ceil((2.0 * cfg.max_wall_distance_m - cfg.speaker_mic_baseline_m) / c_mps * sr));
    const std::size_t max_post = max_lag_samples + cfg.psr_guard_samples + cfg.psr_ref_samples;
    post_up = std::min(max_post, up_free);
    post_down = std::min(max_post, down_free);
    pre_up = std::min<std::size_t>(100U, std::max<std::size_t>(1U, down_free / 4U));
    pre_down = std::min<std::size_t>(100U, std::max<std::size_t>(1U, up_free / 4U));

    const double min_lag_s =
        std::max(cfg.direct_path_exclusion_s,
                 (2.0 * cfg.min_wall_distance_m - cfg.speaker_mic_baseline_m) / c_mps);
    min_lag_samples = static_cast<std::size_t>(std::ceil(min_lag_s * sr));

    slice_up_len = pre_up + post_up;
    slice_down_len = pre_down + post_down;

    cmf_up.resize(cfg.fft_size);
    cmf_down.resize(cfg.fft_size);
    env_up.resize(cfg.fft_size);
    env_down.resize(cfg.fft_size);
    stacked_up.resize(slice_up_len);
    stacked_down.resize(slice_down_len);
    ref_buf.resize(std::min(kMaxCfarRefWindow, 2U * cfg.cfar_ref_half + 4U));
    const std::size_t psr_cap = 2U * cfg.psr_ref_samples + 4U;
    side_buf.resize(psr_cap);
    abs_dev_buf.resize(psr_cap);
    median_buf.resize(cfg.static_stack_size);

    up_history.assign(cfg.static_stack_size, std::vector<double>(slice_up_len, 0.0));
    down_history.assign(cfg.static_stack_size, std::vector<double>(slice_down_len, 0.0));
    const std::size_t max_tpl_len = std::max(mf.AutoCorrUp().size(), mf.AutoCorrDown().size());
    if (!omp_ws.Init(cfg, max_tpl_len)) {
      return;
    }
    initialized = true;
  }

  void Reset() noexcept {
    hist_head = 0U;
    hist_count = 0U;
    last_v_r_mps.reset();
    missed_motion_frames = 0U;
  }

  std::size_t SelectStackDepth(std::optional<double> v_r_hint) const noexcept {
    if (v_r_hint.has_value() && std::fabs(*v_r_hint) > cfg.motion_vel_threshold_mps) {
      return cfg.motion_stack_size;
    }
    if (last_v_r_mps.has_value() && std::fabs(*last_v_r_mps) > cfg.motion_vel_threshold_mps) {
      return cfg.motion_stack_size;
    }
    return cfg.static_stack_size;
  }

  PeakCandidate MakeDpEstimate(const double* envelope, std::size_t len,
                               std::size_t dp_idx) noexcept {
    const double sr = static_cast<double>(cfg.chirp.sample_rate_hz);
    const double sub = ParabolicPeakInterp(envelope, len, dp_idx);
    const double psr =
        ComputePsrInto(envelope, len, dp_idx, cfg.psr_guard_samples, cfg.psr_ref_samples,
                       std::nullopt, side_buf.data(), abs_dev_buf.data(), side_buf.size());
    const double fwhm = MeasurePeakFwhm(envelope, len, dp_idx);
    return PeakCandidate{dp_idx, sub, sub / sr, envelope[dp_idx], psr, fwhm, false};
  }
};

SonarDspPipeline::SonarDspPipeline(const SonarDspConfig& cfg)
    : impl_(std::make_unique<Impl>(cfg)) {}
SonarDspPipeline::~SonarDspPipeline() = default;
SonarDspPipeline::SonarDspPipeline(SonarDspPipeline&&) noexcept = default;
SonarDspPipeline& SonarDspPipeline::operator=(SonarDspPipeline&&) noexcept = default;

bool SonarDspPipeline::IsInitialized() const noexcept {
  return impl_ && impl_->initialized;
}
const SonarDspConfig& SonarDspPipeline::Config() const noexcept {
  static const SonarDspConfig kDefaultCfg{};
  return impl_ ? impl_->cfg : kDefaultCfg;
}
const FftMatchedFilter& SonarDspPipeline::MatchedFilter() const noexcept {
  return impl_->mf;
}

void SonarDspPipeline::Reset() noexcept {
  if (impl_) {
    impl_->Reset();
  }
}

SonarFrameOutput SonarDspPipeline::ProcessFrame(
    const float* rx_samples, std::size_t count, std::int64_t timestamp_boottime_ns,
    std::optional<double> v_r_hint_mps, std::optional<int> dp_up_hint,
    std::optional<int> dp_down_hint, bool enable_omp,
    std::optional<std::size_t> force_stack_depth) noexcept {
  SonarFrameOutput out{};
  out.timestamp_boottime_ns = timestamp_boottime_ns;
  if (!impl_ || !impl_->initialized) {
    return out;
  }

  const auto clip = CheckRawClipping(rx_samples, count, impl_->cfg.clip_threshold_ratio,
                                     impl_->cfg.full_scale_amplitude);
  out.is_unclipped = clip.is_unclipped;
  out.max_abs_amplitude = clip.max_abs_amplitude;
  if (!clip.is_unclipped) {
    return out;
  }

  const std::size_t valid_up = impl_->mf.CorrelateAnalyticInto(
      rx_samples, count, true, impl_->cmf_up.data(), impl_->env_up.data(), impl_->env_up.size());
  const std::size_t valid_down =
      impl_->mf.CorrelateAnalyticInto(rx_samples, count, false, impl_->cmf_down.data(),
                                      impl_->env_down.data(), impl_->env_down.size());
  if (valid_up == 0U || valid_down == 0U) {
    return out;
  }

  auto pick_dp = [](const double* env, std::size_t len, std::optional<int> hint, std::size_t pre,
                    std::size_t post) noexcept -> std::optional<std::size_t> {
    if (len <= pre + post) {
      return std::nullopt;
    }
    std::size_t best_idx = 0U;
    if (!hint.has_value()) {
      const std::size_t search_end = std::max<std::size_t>(1U, len - post);
      for (std::size_t i = 1U; i < search_end; ++i) {
        if (env[i] > env[best_idx]) {
          best_idx = i;
        }
      }
    } else {
      const int h = *hint;
      const auto lo = static_cast<std::size_t>(std::max<int>(static_cast<int>(pre), h - 40));
      const auto hi =
          std::min<std::size_t>(len - post, static_cast<std::size_t>(std::max(0, h + 41)));
      if (lo >= hi) {
        return std::nullopt;
      }
      best_idx = lo;
      for (std::size_t i = lo + 1U; i < hi; ++i) {
        if (env[i] > env[best_idx]) {
          best_idx = i;
        }
      }
    }
    if (best_idx < pre || best_idx + post > len) {
      return std::nullopt;
    }
    return best_idx;
  };

  const auto dp_u_raw =
      pick_dp(impl_->env_up.data(), valid_up, dp_up_hint, impl_->pre_up, impl_->post_up);
  const auto dp_d_raw =
      pick_dp(impl_->env_down.data(), valid_down, dp_down_hint, impl_->pre_down, impl_->post_down);
  if (!dp_u_raw.has_value() || !dp_d_raw.has_value()) {
    return out;
  }

  const std::size_t u_start = *dp_u_raw - impl_->pre_up;
  const std::size_t d_start = *dp_d_raw - impl_->pre_down;

  // Store DP-aligned slices in preallocated circular history buffer.
  std::copy_n(impl_->env_up.data() + static_cast<std::ptrdiff_t>(u_start), impl_->slice_up_len,
              impl_->up_history[impl_->hist_head].data());
  std::copy_n(impl_->env_down.data() + static_cast<std::ptrdiff_t>(d_start), impl_->slice_down_len,
              impl_->down_history[impl_->hist_head].data());
  impl_->hist_head = (impl_->hist_head + 1U) % impl_->cfg.static_stack_size;
  if (impl_->hist_count < impl_->cfg.static_stack_size) {
    ++impl_->hist_count;
  }

  const std::size_t target_depth =
      force_stack_depth.has_value()
          ? std::clamp<std::size_t>(*force_stack_depth, 1U, impl_->cfg.static_stack_size)
          : impl_->SelectStackDepth(v_r_hint_mps);
  const std::size_t used_depth =
      std::max<std::size_t>(1U, std::min(target_depth, impl_->hist_count));
  out.stack_depth_used = used_depth;

  auto compute_stacked = [&](const std::vector<std::vector<double>>& hist, std::size_t len,
                             double* dst) noexcept {
    if (used_depth == 1U) {
      const std::size_t latest =
          (impl_->hist_head + impl_->cfg.static_stack_size - 1U) % impl_->cfg.static_stack_size;
      std::copy_n(hist[latest].data(), len, dst);
      return;
    }
    const std::size_t mid = used_depth / 2U;
    for (std::size_t i = 0U; i < len; ++i) {
      for (std::size_t m = 0U; m < used_depth; ++m) {
        const std::size_t slot = (impl_->hist_head + impl_->cfg.static_stack_size - 1U - m) %
                                 impl_->cfg.static_stack_size;
        impl_->median_buf[m] = hist[slot][i];
      }
      std::nth_element(impl_->median_buf.data(),
                       impl_->median_buf.data() + static_cast<std::ptrdiff_t>(mid),
                       impl_->median_buf.data() + static_cast<std::ptrdiff_t>(used_depth));
      const double hi = impl_->median_buf[mid];
      if ((used_depth % 2U) == 1U) {
        dst[i] = hi;
      } else {
        const double lo = *std::max_element(
            impl_->median_buf.data(), impl_->median_buf.data() + static_cast<std::ptrdiff_t>(mid));
        dst[i] = 0.5 * (lo + hi);
      }
    }
  };

  compute_stacked(impl_->up_history, impl_->slice_up_len, impl_->stacked_up.data());
  compute_stacked(impl_->down_history, impl_->slice_down_len, impl_->stacked_down.data());

  const std::size_t dp_u_idx = impl_->pre_up;
  const std::size_t dp_d_idx = impl_->pre_down;
  out.has_dp_up = true;
  out.dp_up = impl_->MakeDpEstimate(impl_->stacked_up.data(), impl_->slice_up_len, dp_u_idx);
  out.has_dp_down = true;
  out.dp_down = impl_->MakeDpEstimate(impl_->stacked_down.data(), impl_->slice_down_len, dp_d_idx);

  const std::size_t up_lo = dp_u_idx + impl_->min_lag_samples;
  const std::size_t up_hi = std::min(impl_->slice_up_len - 1U, dp_u_idx + impl_->max_lag_samples);
  const std::size_t down_lo = dp_d_idx + impl_->min_lag_samples;
  const std::size_t down_hi =
      std::min(impl_->slice_down_len - 1U, dp_d_idx + impl_->max_lag_samples);

  std::array<PeakCandidate, kMaxSonarCandidates> cands_up{};
  std::array<PeakCandidate, kMaxSonarCandidates> cands_down{};
  std::size_t n_up =
      OsCfarDetectInto(impl_->stacked_up.data(), impl_->slice_up_len, dp_u_idx, up_lo, up_hi,
                       impl_->cfg, impl_->ref_buf.data(), impl_->side_buf.data(),
                       impl_->abs_dev_buf.data(), cands_up.data(), cands_up.size());
  std::size_t n_down =
      OsCfarDetectInto(impl_->stacked_down.data(), impl_->slice_down_len, dp_d_idx, down_lo,
                       down_hi, impl_->cfg, impl_->ref_buf.data(), impl_->side_buf.data(),
                       impl_->abs_dev_buf.data(), cands_down.data(), cands_down.size());

  // Optional Complex OMP runs in both static and moving modes on broadened peaks using current
  // frame's complex matched-filter slice (matches planner decision #2).
  if (enable_omp) {
    const double trigger = impl_->cfg.omp_fwhm_trigger_ratio * impl_->mf.ReferenceFwhmSamples();
    const double sr = static_cast<double>(impl_->cfg.chirp.sample_rate_hz);
    auto refine_branch = [&](std::array<PeakCandidate, kMaxSonarCandidates>& cands,
                             std::size_t& n_cands, const std::complex<float>* cmf_slice,
                             const double* env_slice, std::size_t slice_len, std::size_t dp_idx,
                             const std::vector<std::complex<float>>& ac_tpl, std::size_t ac_center,
                             std::size_t s_lo, std::size_t s_hi) noexcept {
      if (trigger <= 0.0 || n_cands == 0U) {
        return;
      }
      std::array<PeakCandidate, kMaxSonarCandidates> refined{};
      std::size_t r_len = 0U;
      std::array<OmpPath, kMaxOmpPaths> paths{};
      for (std::size_t i = 0U; i < n_cands; ++i) {
        if (cands[i].fwhm_samples <= trigger) {
          if (r_len < refined.size()) {
            refined[r_len++] = cands[i];
          }
          continue;
        }
        const std::size_t np = ComplexOmpResolveInto(
            cmf_slice, slice_len, cands[i].sample_idx, ac_tpl.data(), ac_tpl.size(), ac_center,
            impl_->cfg, impl_->omp_ws, paths.data(), paths.size());
        if (np < 2U) {
          if (r_len < refined.size()) {
            refined[r_len++] = cands[i];
          }
          continue;
        }
        std::size_t added = 0U;
        for (std::size_t p = 0U; p < np && r_len < refined.size(); ++p) {
          const auto idx_int = static_cast<std::size_t>(
              std::max<long long>(0, std::llround(paths[p].sub_sample_idx)));
          if (idx_int < s_lo || idx_int >= s_hi) {
            continue;
          }
          const double psr =
              ComputePsrInto(env_slice, slice_len, idx_int, impl_->cfg.psr_guard_samples,
                             impl_->cfg.psr_ref_samples, dp_idx, impl_->side_buf.data(),
                             impl_->abs_dev_buf.data(), impl_->side_buf.size());
          refined[r_len++] = PeakCandidate{
              idx_int,
              paths[p].sub_sample_idx,
              paths[p].sub_sample_idx / sr,
              paths[p].amplitude,
              psr,
              impl_->mf.ReferenceFwhmSamples(),
              true,
          };
          ++added;
        }
        if (added == 0U && r_len < refined.size()) {
          refined[r_len++] = cands[i];
        }
      }
      std::sort(
          refined.begin(), refined.begin() + static_cast<std::ptrdiff_t>(r_len),
          [](const PeakCandidate& a, const PeakCandidate& b) { return a.amplitude > b.amplitude; });
      n_cands = std::min(r_len, impl_->cfg.max_candidates);
      for (std::size_t i = 0U; i < n_cands; ++i) {
        cands[i] = refined[i];
      }
    };

    refine_branch(cands_up, n_up, impl_->cmf_up.data() + static_cast<std::ptrdiff_t>(u_start),
                  impl_->stacked_up.data(), impl_->slice_up_len, dp_u_idx, impl_->mf.AutoCorrUp(),
                  impl_->mf.AutoCorrUpCenter(), up_lo, up_hi);
    refine_branch(cands_down, n_down, impl_->cmf_down.data() + static_cast<std::ptrdiff_t>(d_start),
                  impl_->stacked_down.data(), impl_->slice_down_len, dp_d_idx,
                  impl_->mf.AutoCorrDown(), impl_->mf.AutoCorrDownCenter(), down_lo, down_hi);
  }

  out.num_candidates =
      PairUpDownInto(cands_up.data(), n_up, cands_down.data(), n_down, out.dp_up, out.dp_down,
                     impl_->cfg, v_r_hint_mps, out.candidates.data(), out.candidates.size());

  if (out.num_candidates > 0U && out.candidates[0].psr >= impl_->cfg.min_wall_psr) {
    impl_->last_v_r_mps = out.candidates[0].radial_vel_mps;
    impl_->missed_motion_frames = 0U;
  } else if (v_r_hint_mps.has_value()) {
    impl_->last_v_r_mps = v_r_hint_mps;
    impl_->missed_motion_frames = 0U;
  } else if (impl_->last_v_r_mps.has_value()) {
    // Decay latched motion state after 3 consecutive low-PSR frames so stacking recovers.
    if (++impl_->missed_motion_frames >= 3U) {
      impl_->last_v_r_mps.reset();
      impl_->missed_motion_frames = 0U;
    }
  }
  return out;
}

namespace {

std::size_t CircularMedoid(const std::size_t* offsets, std::size_t count,
                           std::size_t period_samples) noexcept {
  const std::size_t half = period_samples / 2U;
  std::size_t best_val = offsets[0];
  std::uint64_t best_cost = std::numeric_limits<std::uint64_t>::max();
  for (std::size_t i = 0U; i < count; ++i) {
    const auto c = static_cast<long long>(offsets[i]);
    std::uint64_t cost = 0U;
    for (std::size_t j = 0U; j < count; ++j) {
      const auto o = static_cast<long long>(offsets[j]);
      const auto p = static_cast<long long>(period_samples);
      const auto h = static_cast<long long>(half);
      long long wrapped = ((o - c + h) % p);
      if (wrapped < 0) {
        wrapped += p;
      }
      wrapped -= h;
      cost += static_cast<std::uint64_t>(wrapped < 0 ? -wrapped : wrapped);
    }
    if (cost < best_cost) {
      best_cost = cost;
      best_val = offsets[i];
    }
  }
  return best_val;
}

}  // namespace

SonarStreamProcessor::SonarStreamProcessor(const SonarDspConfig& cfg) : pipeline_(cfg) {
  if (!pipeline_.IsInitialized()) {
    return;
  }
  const auto period_i = cfg.PeriodSamples();
  if (period_i <= 0) {
    return;
  }
  period_samples_ = static_cast<std::size_t>(period_i);
  const std::size_t chirp_len = pipeline_.MatchedFilter().ChirpLen();
  constexpr std::size_t kPreMarginSamples = 200U;
  constexpr std::size_t kAcqPeriods = 4U;
  if (period_samples_ <= kPreMarginSamples) {
    return;
  }
  frame_len_ = std::min(cfg.fft_size, period_samples_ + chirp_len + 2U * kPreMarginSamples);
  if (period_samples_ > frame_len_) {
    return;
  }
  acq_target_len_ = kAcqPeriods * period_samples_ + chirp_len;
  rolling_buf_.assign(frame_len_, 0.0F);
  acq_buf_.assign(acq_target_len_, 0.0F);
  acq_cmf_.assign(cfg.fft_size, {0.0F, 0.0F});
  acq_env_.assign(cfg.fft_size, 0.0);
  probe_up_.assign(acq_target_len_, 0.0);
  probe_down_.assign(acq_target_len_, 0.0);
  dp_up_hint_ = static_cast<int>(kPreMarginSamples);
  dp_down_hint_ = static_cast<int>(kPreMarginSamples);
  fill_ = 0U;
  acq_fill_ = 0U;
  phase_acquired_ = false;
  last_emitted_ts_ns_ = 0;
  initialized_ = true;
}

SonarStreamProcessor::~SonarStreamProcessor() = default;
SonarStreamProcessor::SonarStreamProcessor(SonarStreamProcessor&&) noexcept = default;
SonarStreamProcessor& SonarStreamProcessor::operator=(SonarStreamProcessor&&) noexcept = default;

bool SonarStreamProcessor::IsInitialized() const noexcept {
  return initialized_;
}
std::size_t SonarStreamProcessor::FrameLen() const noexcept {
  return frame_len_;
}
std::size_t SonarStreamProcessor::PeriodSamples() const noexcept {
  return period_samples_;
}

void SonarStreamProcessor::Reset() noexcept {
  fill_ = 0U;
  acq_fill_ = 0U;
  phase_acquired_ = false;
  last_emitted_ts_ns_ = 0;
  pipeline_.Reset();
}

bool SonarStreamProcessor::AcquirePhaseAndDrain() noexcept {
  const std::size_t fft_size = pipeline_.Config().fft_size;
  const std::size_t chirp_len = pipeline_.MatchedFilter().ChirpLen();
  if (acq_fill_ < period_samples_ + chirp_len || fft_size <= chirp_len) {
    return false;
  }
  // Exact non-overlapping valid-mode hop matching Python process_recording() (P2 #6).
  const std::size_t hop = fft_size - chirp_len + 1U;
  std::size_t probe_up_len = 0U;
  std::size_t probe_down_len = 0U;
  std::size_t pos = 0U;

  auto& mf = const_cast<FftMatchedFilter&>(pipeline_.MatchedFilter());
  while (pos + chirp_len <= acq_fill_) {
    const std::size_t end = std::min(acq_fill_, pos + fft_size);
    const std::size_t chunk_len = end - pos;
    const std::size_t n_u =
        mf.CorrelateAnalyticInto(acq_buf_.data() + static_cast<std::ptrdiff_t>(pos), chunk_len,
                                 true, acq_cmf_.data(), acq_env_.data(), acq_env_.size());
    const std::size_t copy_u = std::min(n_u, probe_up_.size() - probe_up_len);
    std::copy_n(acq_env_.data(), copy_u,
                probe_up_.data() + static_cast<std::ptrdiff_t>(probe_up_len));
    probe_up_len += copy_u;

    const std::size_t n_d =
        mf.CorrelateAnalyticInto(acq_buf_.data() + static_cast<std::ptrdiff_t>(pos), chunk_len,
                                 false, acq_cmf_.data(), acq_env_.data(), acq_env_.size());
    const std::size_t copy_d = std::min(n_d, probe_down_.size() - probe_down_len);
    std::copy_n(acq_env_.data(), copy_d,
                probe_down_.data() + static_cast<std::ptrdiff_t>(probe_down_len));
    probe_down_len += copy_d;

    if (end >= acq_fill_) {
      break;
    }
    pos += hop;
  }

  const std::size_t num_periods = std::min(probe_up_len, probe_down_len) / period_samples_;
  if (num_periods < 2U) {
    return false;
  }

  constexpr std::size_t kMaxAcqPeriods = 16U;
  std::array<std::size_t, kMaxAcqPeriods> up_offsets{};
  std::array<std::size_t, kMaxAcqPeriods> down_offsets{};
  const std::size_t start_k = num_periods >= 3U ? 1U : 0U;
  std::size_t count_k = 0U;
  for (std::size_t k = start_k; k < num_periods && count_k < kMaxAcqPeriods; ++k) {
    const std::size_t base = k * period_samples_;
    std::size_t best_u = 0U;
    std::size_t best_d = 0U;
    for (std::size_t i = 1U; i < period_samples_; ++i) {
      if (probe_up_[base + i] > probe_up_[base + best_u]) {
        best_u = i;
      }
      if (probe_down_[base + i] > probe_down_[base + best_d]) {
        best_d = i;
      }
    }
    // Reject silent or flat noise periods before committing to a DP phase lock (P1-A).
    const double peak_u = probe_up_[base + best_u];
    const double peak_d = probe_down_[base + best_d];
    if (peak_u < 1e-4 || peak_d < 1e-4) {
      continue;
    }
    // Subsample median estimate across 32 evenly spaced bins for fast zero-alloc noise floor.
    constexpr std::size_t kFloorSamples = 32U;
    std::array<double, kFloorSamples> su{};
    std::array<double, kFloorSamples> sd{};
    for (std::size_t b = 0U; b < kFloorSamples; ++b) {
      const std::size_t idx = base + (b * period_samples_) / kFloorSamples;
      su[b] = probe_up_[idx];
      sd[b] = probe_down_[idx];
    }
    std::nth_element(su.begin(), su.begin() + static_cast<std::ptrdiff_t>(kFloorSamples / 2U),
                     su.end());
    std::nth_element(sd.begin(), sd.begin() + static_cast<std::ptrdiff_t>(kFloorSamples / 2U),
                     sd.end());
    const double floor_u = std::max(su[kFloorSamples / 2U], 1e-9);
    const double floor_d = std::max(sd[kFloorSamples / 2U], 1e-9);
    if (peak_u < 5.0 * floor_u || peak_d < 5.0 * floor_d) {
      continue;
    }
    up_offsets[count_k] = best_u;
    down_offsets[count_k] = best_d;
    ++count_k;
  }
  if (count_k < 2U) {
    return false;
  }

  const std::size_t up_mod = CircularMedoid(up_offsets.data(), count_k, period_samples_);
  const std::size_t down_mod = CircularMedoid(down_offsets.data(), count_k, period_samples_);

  // Require circular inter-period agreement around both Up and Down DP medoids.
  const std::size_t jitter_tol =
      static_cast<std::size_t>(std::max(10, pipeline_.Config().max_phase_jitter_samples));
  auto circular_dist = [&](std::size_t a, std::size_t b) noexcept -> std::size_t {
    const std::size_t diff = a > b ? a - b : b - a;
    return std::min(diff, period_samples_ - diff);
  };
  std::size_t up_agree = 0U;
  std::size_t down_agree = 0U;
  for (std::size_t k = 0U; k < count_k; ++k) {
    if (circular_dist(up_offsets[k], up_mod) <= jitter_tol) {
      ++up_agree;
    }
    if (circular_dist(down_offsets[k], down_mod) <= jitter_tol) {
      ++down_agree;
    }
  }
  if (up_agree < 2U || down_agree < 2U || up_agree * 2U < count_k || down_agree * 2U < count_k) {
    return false;
  }

  // Require measured Up-to-Down spacing to match configured InterPairSamples().
  const std::size_t down_rel = (down_mod + period_samples_ - up_mod) % period_samples_;
  const auto expected_inter =
      static_cast<std::size_t>(std::max(0, pipeline_.Config().InterPairSamples()));
  const std::size_t inter_tol = std::max<std::size_t>(40U, jitter_tol * 2U);
  if (circular_dist(down_rel, expected_inter % period_samples_) > inter_tol) {
    return false;
  }

  constexpr std::size_t kPreMarginSamples = 200U;
  dp_up_hint_ = static_cast<int>(kPreMarginSamples);
  dp_down_hint_ = static_cast<int>(kPreMarginSamples + down_rel);

  // Align acq_buf_ so Up DP lands at kPreMarginSamples inside rolling_buf_ (guarantees Up(k)
  // and Down(k) stay in the same period frame for 100% of startup phases).
  std::size_t align_start = 0U;
  if (up_mod >= kPreMarginSamples) {
    align_start = up_mod - kPreMarginSamples;
  } else {
    align_start = up_mod + period_samples_ - kPreMarginSamples;
  }
  if (align_start >= acq_fill_) {
    return false;
  }

  phase_acquired_ = true;
  fill_ = 0U;
  const std::size_t rem = acq_fill_ - align_start;
  if (align_start > 0U && rem > 0U) {
    std::memmove(acq_buf_.data(), acq_buf_.data() + static_cast<std::ptrdiff_t>(align_start),
                 rem * sizeof(float));
  }
  acq_fill_ = rem;
  return true;
}

std::size_t SonarStreamProcessor::PushAlignedSamples(
    const float* samples, std::size_t count, std::int64_t latest_boottime_ns,
    dista::rt::SpscRingBuffer<SonarFrameOutput>& out_ring, std::optional<double> v_r_hint_mps,
    bool enable_omp) noexcept {
  const double sr = static_cast<double>(pipeline_.Config().chirp.sample_rate_hz);
  std::size_t emitted = 0U;
  std::size_t offset = 0U;

  while (offset < count) {
    const std::size_t space = frame_len_ - fill_;
    const std::size_t copy_n = std::min(space, count - offset);
    std::copy_n(samples + static_cast<std::ptrdiff_t>(offset), copy_n,
                rolling_buf_.data() + static_cast<std::ptrdiff_t>(fill_));
    fill_ += copy_n;
    offset += copy_n;

    if (fill_ == frame_len_) {
      const std::size_t remaining_after = count - offset;
      const auto delta_ns =
          static_cast<std::int64_t>(std::llround(static_cast<double>(remaining_after) * 1e9 / sr));
      std::int64_t frame_ts_ns = latest_boottime_ns > delta_ns ? latest_boottime_ns - delta_ns : 0;
      if (last_emitted_ts_ns_ > 0 && frame_ts_ns <= last_emitted_ts_ns_) {
        frame_ts_ns = last_emitted_ts_ns_ + 1;
      }
      last_emitted_ts_ns_ = frame_ts_ns;

      const SonarFrameOutput frame =
          pipeline_.ProcessFrame(rolling_buf_.data(), frame_len_, frame_ts_ns, v_r_hint_mps,
                                 dp_up_hint_, dp_down_hint_, enable_omp);
      static_cast<void>(out_ring.Push(&frame, 1U));
      ++emitted;

      const std::size_t keep = frame_len_ - period_samples_;
      if (keep > 0U) {
        std::memmove(rolling_buf_.data(),
                     rolling_buf_.data() + static_cast<std::ptrdiff_t>(period_samples_),
                     keep * sizeof(float));
      }
      fill_ = keep;
    }
  }
  return emitted;
}

std::size_t SonarStreamProcessor::PushPcmChunk(
    const float* samples, std::size_t count, std::int64_t latest_boottime_ns,
    dista::rt::SpscRingBuffer<SonarFrameOutput>& out_ring, std::optional<double> v_r_hint_mps,
    bool enable_omp) noexcept {
  if (!initialized_ || samples == nullptr || count == 0U) {
    return 0U;
  }
  if (phase_acquired_) {
    return PushAlignedSamples(samples, count, latest_boottime_ns, out_ring, v_r_hint_mps,
                              enable_omp);
  }

  std::size_t emitted = 0U;
  std::size_t offset = 0U;
  const double sr = static_cast<double>(pipeline_.Config().chirp.sample_rate_hz);
  while (offset < count && !phase_acquired_) {
    const std::size_t space = acq_target_len_ - acq_fill_;
    const std::size_t copy_n = std::min(space, count - offset);
    std::copy_n(samples + static_cast<std::ptrdiff_t>(offset), copy_n,
                acq_buf_.data() + static_cast<std::ptrdiff_t>(acq_fill_));
    acq_fill_ += copy_n;
    offset += copy_n;

    if (acq_fill_ == acq_target_len_) {
      if (AcquirePhaseAndDrain()) {
        const std::size_t remaining_after = count - offset;
        const auto delta_ns = static_cast<std::int64_t>(
            std::llround(static_cast<double>(remaining_after) * 1e9 / sr));
        const std::int64_t acq_end_ts_ns =
            latest_boottime_ns > delta_ns ? latest_boottime_ns - delta_ns : 0;
        if (acq_fill_ > 0U) {
          emitted += PushAlignedSamples(acq_buf_.data(), acq_fill_, acq_end_ts_ns, out_ring,
                                        v_r_hint_mps, enable_omp);
          acq_fill_ = 0U;
        }
      } else {
        // Shift half the acquisition window to re-probe if startup contained only silence.
        const std::size_t keep = acq_target_len_ / 2U;
        std::memmove(acq_buf_.data(),
                     acq_buf_.data() + static_cast<std::ptrdiff_t>(acq_fill_ - keep),
                     keep * sizeof(float));
        acq_fill_ = keep;
      }
    }
  }
  if (phase_acquired_ && offset < count) {
    emitted += PushAlignedSamples(samples + static_cast<std::ptrdiff_t>(offset), count - offset,
                                  latest_boottime_ns, out_ring, v_r_hint_mps, enable_omp);
  }
  return emitted;
}

}  // namespace dista::dsp
