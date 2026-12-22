---
name: dista-math-sim
description: >-
  Design, implement, and mathematically verify Dista Stage 1/3 Python simulations: 3D room
  image-source acoustics, 6-DoF trajectories, analytic vs finite-diff Jacobians, SWF/FEJ,
  Adaptive ESKF, Monte-Carlo CRLB/ZZB/NEES checks, and golden-vector exports for C++17.
---
# dista-math-sim

Use for all Stage 1 (synthetic simulation) and Stage 3 (offline real-log validation) mathematical work in `research/`. Read rule `10-python-research` and [proposal_math_map.md](./references/proposal_math_map.md) first.

## Procedure
1. **Map Every Symbol to the Spec:**
   - Cross-reference [proposal_math_map.md](./references/proposal_math_map.md) and [dista_proposal.md](../../../docs/spec/dista_proposal.md) before coding.
   - Put all physical/algorithmic parameters ($c(T)$, $f_s$, chirp $f_0/f_1/T_p$, OS-CFAR, Huber/Cauchy $\delta$, sliding window $N$, FEJ $\epsilon$) in typed frozen dataclasses with explicit units (`_hz`, `_s`, `_m`, `_rad`).
2. **Enforce Deterministic Reproducibility:**
   - Pass explicit `seed: int` into every simulator and Monte-Carlo runner using `numpy.random.default_rng(seed)`.
   - Save `{git_sha, seed, config, package_versions}` alongside every experiment result.
3. **Mandatory Mathematical Unit Tests (Before Declaring Done):**
   - **Jacobians:** Compare every analytic Jacobian ($J_a$, $J_v$, $J_{\mathrm{IMU}}$) against central finite differences on the manifold ($\boxplus$ right-perturbation) across random poses/orientations/velocities — require max error $< 10^{-6}$.
   - **Manifold invariants:** Assert $R^\top R = I$, $\det(R) = +1$, $\|n\|_2 = 1$, symmetric PSD covariances, and zeroed FEJ nullspace eigenvalues $\le \epsilon$.
   - **Degeneracy tests:** Explicitly test (a) textureless white wall ($\lambda_{\min} = 0$) and (b) clipped/absorptive sonar ($c_{\mathrm{clip}} = 1$) to verify positive-definite FIM behavior (Proposal §3.4).
   - **Partial Reset:** Verify plane-switch trigger conditions (§1.8) preserve converged kinematics $(R, v, p, b_g, b_a)$ while resetting only $(n, d)$ and prior.
4. **Statistical & Theoretical Bound Checks:**
   - Run Monte-Carlo ($\ge 100$ trials/config) for SWF and Adaptive ESKF baseline; compute RMSE, MAE, P95, wall-normal angle error, outlier rate, **NEES** consistency, and plot/compare against **CRLB** and **Ziv-Zakai Bound (ZZB)**.
5. **Export Golden Vectors for `native-core/`:**
   - Export compact, versioned JSON/NPZ slices into `research/golden_vectors/` containing inputs, expected outputs, `rtol`/`atol`, and proposal section ID so `native-core/` tests validate C++17 equivalence automatically.
6. **Verify:** Run `python3 harness/runner.py run python` and confirm nonzero test counts and clean `ruff` + `mypy`.
