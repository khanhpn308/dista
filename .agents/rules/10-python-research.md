---
trigger: glob
globs: "research/**, **/*.py, pyproject.toml"
description: "Python Stage 1 & 3 simulation, mathematical verification, reproducibility, golden vectors, and static quality rules."
---
# 10-python-research

## Reproducibility & Experiment Hygiene
- Every stochastic simulation (3D room acoustics, 6-DoF trajectories, IMU noise/bias, Monte-Carlo $\ge 100$ trials) MUST accept an explicit `seed: int` and use isolated `numpy.random.default_rng(seed)` instances—never global `np.random.seed()`.
- Every saved experiment artifact/summary MUST record: `git_sha`, `seed`, full serialized parameter config, and Python/NumPy/SciPy versions.
- Keep `research/` cleanly structured (`src/` package layout, `pyproject.toml`, locked dependencies) with full type annotations checked by `mypy` and lint/format checked by `ruff`.

## Mandatory Mathematical Verification Gates
- **Analytic vs Finite-Difference Jacobians:** Every analytic Jacobian block (Acoustic $J_a$, Homography/Visual $J_v$, IMU Preintegration $J_{\mathrm{IMU}}$ on $SO(3)$ from Proposal §1.7) MUST have a unit test comparing it against central finite differences on the manifold ($\boxplus$) with relative/absolute error $< 10^{-6}$.
- **Manifold & Invariant Preservation:** Assert $R^\top R \approx I$, $\det(R) \approx +1$, $\|n\|_2 \approx 1$, covariance symmetry & positive semi-definiteness (PSD), and FEJ nullspace preservation after Schur complement marginalization.
- **Statistical Consistency & Bounds:** Monte-Carlo evaluations MUST compute RMSE, MAE, P95, outlier rate, **NEES** consistency, and compare directly against theoretical **CRLB** and **Ziv-Zakai Bound (ZZB)** (Proposal §1.9, §2.1, §2.6).
- **Degeneracy Coverage:** Tests MUST cover both degenerate regimes proved in Proposal §3.4: textureless white wall ($\lambda_{\min} = 0$) and clipped/absorptive sonar ($c_{\mathrm{clip}} = 1$).

## Golden Vector Export (`research/golden_vectors/`)
- Export deterministic, schema-versioned test vectors (inputs + expected outputs + `rtol`/`atol` + equation reference) for every algorithm block ported to `native-core/` (Chirp/Matched Filter, Parabolic Peak, OS-CFAR, OMP, IC-KLT, Structure Tensor, $SO(3)$ Preintegration, SWF LM + Schur FEJ, Adaptive ESKF).
- Keep golden vectors compact (KB-scale deterministic slices, not raw multi-MB recordings) so they can be versioned in Git and verified in CI.
