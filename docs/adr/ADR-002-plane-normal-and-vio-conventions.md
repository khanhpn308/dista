# ADR-002: Plane-Normal Sign Convention, Visual Covariance Units, Optical-Flow Expansion Sign, and Android Camera–IMU Geometry

- **Status:** Accepted
- **Date:** 2026-12-24
- **Owner:** Solo Maintainer (Dista)
- **Spec Reference:** [dista_proposal.md](../spec/dista_proposal.md) (§1.1–§1.7), [ADR-001](./ADR-001-architecture-and-clock-sync.md), [module_a_implementation_spec.md](../module_a_implementation_spec.md), [module_b_implementation_spec.md](../module_b_implementation_spec.md)

## Context
During the technical review of Module B (Optical Flow & On-Manifold IMU Preintegration) prior to Stage 1/2 implementation, four cross-module mathematical and Android platform ambiguities were identified that would cause sign inversions, $10^5\times$ covariance mis-scaling, or $6.25\times$ focal-length errors across Modules A, B, C, and D:

1. **Internal plane-normal sign contradiction in `dista_proposal.md`:**
   - Proposal §1.1 ($d_{\perp, k} = d - \mathbf{n}^\top \mathbf{p}_{C_k}$), §1.2 (image source $\tilde{\mathbf{s}} = \mathbf{s} + 2(d - \mathbf{n}^\top \mathbf{s})\mathbf{n}$), §1.3 ($\mathbf{H}_{ji} = \mathbf{R}_{C_j C_i} + \mathbf{t}_{C_j C_i}\mathbf{n}_{C_i}^\top / d_{C_i}$ with $d_{C_i} = d - \mathbf{n}^\top \mathbf{p}_{C_i}$), §1.5 ($d_0 = c\hat{\tau}_{\text{echo},0}/2 + \mathbf{n}_0^\top \mathbf{p}_{C_0}$), §1.7 (ray depth $Z_i = (d - \mathbf{n}^\top \mathbf{p}_{C_i})/(\mathbf{n}^\top \mathbf{v}_i)$, acoustic and visual Jacobians), and Module A's closing velocity ($v_r = -\dot{d}_\perp = +\mathbf{n}^\top \mathbf{v}_k$) all mathematically require the Hesse plane $\mathbf{n}^\top \mathbf{P}_W = d$ with **$\mathbf{n}$ pointing from the room into the wall** ($\mathbf{n}_{C_0}^\top \mathbf{e}_3 > 0$).
   - However, Proposal §1.5 wrote $\mathbf{n}_{C_0}^\top \mathbf{e}_3 < 0$ and $\mathbf{n}_0 = -\mathbf{R}_{C_0}\mathbf{e}_3$ (borrowed from the alternative convention $\mathbf{n}^\top \mathbf{P}_W + d = 0$). Using $\mathbf{n}_0 = -\mathbf{R}_{C_0}\mathbf{e}_3$ with $d_{C_i} = d - \mathbf{n}^\top \mathbf{p}_{C_i}$ makes $d_{C_i}$ *increase* when the camera moves *toward* the wall, turns $Z_i$ negative, flips the image source behind the camera, and contradicts Module A's Doppler sign.
2. **Visual residual vs. covariance unit mismatch:** Proposal §1.3 defines $\mathbf{r}_{\text{vis}, ij}^l$ in dimensionless normalized camera coordinates while writing $\boldsymbol{\Sigma}_{\text{vis}, l} = \sigma_{\text{px}}^2(1 + \lambda_0/\lambda_{\min}(\mathbf{M}_l))\mathbf{I}_2$ in $\text{pixel}^2$ without dividing by focal length squared $f^2$ (a $\sim 2.2\times 10^5\times$ mismatch at $640\times 480$, $f \approx 471\text{ px}$).
3. **Optical-flow expansion sign ambiguity:** When approaching a wall ($v_{C,z} > 0$), $\dot{Z}/Z = -v_{C,z}/Z < 0$ while the image expands at rate $+v_{C,z}/Z > 0$ (matching Module A's positive closing velocity $v_r > 0$).
4. **Android Camera2 intrinsics resolution, distortion direction, and nominal $\mathbf{R}_{BC}$:** Real `realme RMX3461` logs record `LENS_INTRINSIC_CALIBRATION = [2943.75, 2943.75, 2000.0, 1500.0, 0.0]` in the $4000\times 3000$ pre-correction active array coordinate system, not the $640\times 480$ `YUV_420_888` output buffer; `LENS_DISTORTION` uses Android's forward map; and raw back-camera buffers have a non-identity rotation $\mathbf{R}_{BC}$ relative to Android's IMU frame.

Per `.agents/rules/00-core-governance.md`, resolving any contradiction in `dista_proposal.md` requires an explicit ADR before writing product code.

## Decisions

### 1. Canonical Hesse Wall Plane Convention (Room-to-Wall Normal)
Standardize the wall plane $\pi = (\mathbf{n}, d)$ across **all modules (A, B, C, D)** as:
$$\mathbf{n}^\top \mathbf{P}_W = d, \qquad \|\mathbf{n}\|_2 = 1$$
with:
- **Normal direction:** $\mathbf{n} \in \mathbb{S}^2$ points **outward from the room interior into the wall surface** (in the forward half-space of a camera facing the wall).
- **Signed camera-to-wall distance:** $d_{\perp, k} = d_{C_k} = d - \mathbf{n}^\top \mathbf{p}_{C_k} > 0$ whenever camera $k$ is on the room side of the wall ($d > 0$ when the world origin $\{W\}$ is on the room side).
- **Planar Homography (keeps Proposal §1.3 PLUS sign):**
  $$\mathbf{H}_{ji}(\mathcal{X}) = \mathbf{R}_{C_j C_i} + \frac{\mathbf{t}_{C_j C_i} \mathbf{n}_{C_i}^\top}{d_{C_i}}, \qquad \mathbf{R}_{C_j C_i} = \mathbf{R}_{C_j}^\top \mathbf{R}_{C_i}, \quad \mathbf{t}_{C_j C_i} = \mathbf{R}_{C_j}^\top (\mathbf{p}_{C_i} - \mathbf{p}_{C_j}), \quad \mathbf{n}_{C_i} = \mathbf{R}_{C_i}^\top \mathbf{n}$$
- **Supersedes Proposal §1.5 sign only:**
  - Homography SVD physicality check: **$\mathbf{n}_{C_0}^\top \mathbf{e}_3 > 0$** (replaces $\mathbf{n}_{C_0}^\top \mathbf{e}_3 < 0$).
  - Fronto-parallel / textureless / low-parallax normal prior: **$\mathbf{n}_0 = +\mathbf{R}_{C_0}\mathbf{e}_3$** (replaces $-\mathbf{R}_{C_0}\mathbf{e}_3$).
  - Initial plane offset from acoustic midpoint $\mathbf{p}_{a,0} = \mathbf{p}_0 + \mathbf{R}_0 \mathbf{p}_{Ba}$ (with $\mathbf{p}_{Ba} = \frac{1}{2}(\mathbf{p}_{Bs} + \mathbf{p}_{Bm})$): $d_0 = \frac{c\hat{\tau}_{\text{echo},0}}{2} + \mathbf{n}_0^\top \mathbf{p}_{a,0}$ (falling back to $\mathbf{p}_{C_0}$ only if $\mathbf{p}_{Ba}$ is unavailable).

**Cross-module consistency check (numerically verified to $< 10^{-7}$ against central finite differences):**
| Equation | Source | Sign / Value under ADR-002 (camera at $\mathbf{0}$, wall at $z = +2\text{ m}$, $\mathbf{n} = [0,0,+1]^\top, d = +2$) |
|---|---|---|
| Camera-to-wall distance $d_{\perp,k} = d - \mathbf{n}^\top \mathbf{p}_{C_k}$ | Proposal §1.1 | $+2.0\text{ m}$ at $z=0$; decreases to $+1.5\text{ m}$ at $z=+0.5\text{ m}$ |
| Image source $\tilde{\mathbf{s}} = \mathbf{s} + 2(d - \mathbf{n}^\top \mathbf{s})\mathbf{n}$ | Proposal §1.2 | $[0, 0, +4.0]^\top$ (mirrored behind the wall) |
| Closing radial velocity $v_r = -\dot{d}_\perp = +\mathbf{n}^\top \mathbf{v}_k$ | Module A spec | $+0.5\text{ m/s} > 0$ when moving toward wall at $\mathbf{v}_k = [0,0,+0.5]^\top$ |
| Planar Homography $\mathbf{H}_{ji} = \mathbf{R}_{C_j C_i} + \mathbf{t}_{C_j C_i}\mathbf{n}_{C_i}^\top / d_{C_i}$ | Proposal §1.3 | Exact projective match with $\mathbf{P}_{C_j} = \mathbf{R}_{C_j}^\top(\mathbf{P}_W - \mathbf{p}_{C_j})$ |
| Ray depth $Z_i = (d - \mathbf{n}^\top \mathbf{p}_{C_i}) / (\mathbf{n}^\top \mathbf{v}_i)$ | Proposal §1.7 | $+2.0\text{ m} > 0$ for $\mathbf{v}_i = [0,0,+1]^\top$; all 6 visual Jacobian blocks verified |
| Acoustic Jacobian $\partial r_{\text{acou}} / \partial d = -(2/c)(\mathbf{e}_q^\top \mathbf{n})$ | Proposal §1.7 | $-2/c$ with $\mathbf{e}_q = +\mathbf{n}$ |

### 2. Visual Covariance Scaling & Structure Tensor Intensity Convention
- Visual reprojection residuals $\mathbf{r}_{\text{vis}, ij}^l \in \mathbb{R}^2$ remain in **normalized camera coordinates** (dimensionless / rad) per Proposal §1.3 & §1.7.
- The corresponding visual measurement covariance MUST be scaled into normalized camera coordinates:
  $$\boldsymbol{\Sigma}_{\text{vis}, l} = \left(1 + \frac{\lambda_0}{\lambda_{\min}(\mathbf{M}_l)}\right)\operatorname{diag}\!\left(\frac{\sigma_{\text{px}}^2}{f_x^2},\; \frac{\sigma_{\text{px}}^2}{f_y^2}\right)$$
  where $(f_x, f_y)$ are the stream-scaled focal lengths in pixels (Decision 4) and $\sigma_{\text{px}}$ is the nominal KLT pixel noise standard deviation (default $1.0\text{ px}$).
- The Structure Tensor $\mathbf{M}_l = \sum_{\mathbf{x} \in \Omega_l} \nabla I(\mathbf{x})\nabla I(\mathbf{x})^\top$ (Proposal §1.3) is computed on `float32` luma intensities in **$[0, 255]$** over the $15\times 15$ window ($|\Omega_l| = 225$) using central differences $\nabla I = \frac{1}{2}[I(u+1,v)-I(u-1,v),\; I(u,v+1)-I(u,v-1)]^\top$. All thresholds ($\lambda_{\text{th}}$, $\lambda_0$) are defined exclusively in this $[0, 255]$, $|\Omega_l| = 225$ scale.

### 3. Optical-Flow Radial Expansion Sign Convention
Define the optical-flow radial expansion rate around the optical axis as:
$$\alpha_z \triangleq \frac{v_{C,z}}{Z} = -\frac{\dot{Z}}{Z} \quad [\text{s}^{-1}]$$
- **Approaching wall ($v_{C,z} > 0$, image expands):** $\alpha_z > 0$ and $\dot{Z}/Z < 0$.
- **Receding from wall ($v_{C,z} < 0$, image contracts):** $\alpha_z < 0$ and $\dot{Z}/Z > 0$.
- Consequently, $\operatorname{sign}(\alpha_z) = \operatorname{sign}(v_r)$ matches Module A's Doppler closing velocity $v_r > 0$ for fronto-parallel motion. Module B emits both `expansion_rate_s_inv` ($\alpha_z$) and `z_dot_over_z_s_inv` ($-\alpha_z$) explicitly in its typed output struct so downstream gating in Module C never confuses the sign.

### 4. Android Camera2 Intrinsics Scaling, `LENS_DISTORTION`, and Nominal $\mathbf{R}_{BC}$
1. **Stream-scaled intrinsics ($\mathbf{K}_{\text{sensor}} \to \mathbf{K}_{\text{stream}}$):**
   - Android `LENS_INTRINSIC_CALIBRATION = [f_x, f_y, c_x, c_y, s]` is expressed in `SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE` coordinates $(W_{\text{pre}}, H_{\text{pre}})$.
   - Given the effective crop rectangle $(x_{\text{crop}}, y_{\text{crop}}, W_{\text{crop}}, H_{\text{crop}})$ (derived from `SCALER_CROP_REGION` and aspect-ratio center-cropping to match output $(W_{\text{out}}, H_{\text{out}})$), the stream intrinsics are:
     $$s_x = \frac{W_{\text{out}}}{W_{\text{crop}}}, \quad s_y = \frac{H_{\text{out}}}{H_{\text{crop}}}, \quad f_x' = f_x s_x, \quad f_y' = f_y s_y, \quad c_x' = (c_x - x_{\text{crop}}) s_x, \quad c_y' = (c_y - y_{\text{crop}}) s_y, \quad s' = s \cdot s_x$$
   - Verification on `realme RMX3461`: $(W_{\text{pre}}, H_{\text{pre}}) = (4000, 3000)$, $(W_{\text{out}}, H_{\text{out}}) = (640, 480)$ ($4{:}3$, uncropped), $s_x = s_y = 0.16 \implies [2943.75, 2943.75, 2000.0, 1500.0, 0.0] \mapsto [471.0, 471.0, 320.0, 240.0, 0.0]$.
2. **Lens distortion (`LENS_DISTORTION`, API 28+):**
   - Android `LENS_DISTORTION = [\kappa_1, \kappa_2, \kappa_3, \kappa_4, \kappa_5]` defines the forward Brown–Conrady map from ideal undistorted normalized coordinates $(x_u, y_u)$ to distorted input normalized coordinates $(x_d, y_d)$ ($r^2 = x_u^2 + y_u^2$):
     $$x_d = x_u(1 + \kappa_1 r^2 + \kappa_2 r^4 + \kappa_3 r^6) + 2\kappa_4 x_u y_u + \kappa_5(r^2 + 2x_u^2)$$
     $$y_d = y_u(1 + \kappa_1 r^2 + \kappa_2 r^4 + \kappa_3 r^6) + \kappa_4(r^2 + 2y_u^2) + 2\kappa_5 x_u y_u$$
   - Undistortion inverts this map via Gauss–Newton iteration (max 10 iterations, tolerance $10^{-9}$), with an identity fast-path when $\|\boldsymbol{\kappa}\|_\infty = 0$ or when Camera2 HAL already applies distortion correction (`DISTORTION_CORRECTION_MODE != OFF`).
3. **Nominal Back-Camera Extrinsic Prior $\mathbf{R}_{BC}^{\text{nom}}$ (prior to Kalibr calibration):**
   - In Android's portrait-native IMU frame $\{B\}$ ($+X_B$ right, $+Y_B$ up, $+Z_B$ out of front screen) and raw unrotated back-camera buffer frame $\{C\}$ ($+X_C$ along $+u$, $+Y_C$ along $+v$, $+Z_C$ along optical axis out of the back lens), with `CameraCharacteristics.SENSOR_ORIENTATION` $= \theta_s \in \{0^\circ, 90^\circ, 180^\circ, 270^\circ\}$ (clockwise rotation to upright portrait):
     $$\mathbf{R}_{BC}^{\text{nom}}(\theta_s) = \operatorname{diag}(1, -1, -1)\,\mathbf{R}_z(+\theta_s)$$
   - For typical smartphones with $\theta_s = 90^\circ$ (including `realme RMX3461`):
     $$\mathbf{R}_{BC}^{\text{nom}}(90^\circ) = \begin{bmatrix} 0 & -1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & -1 \end{bmatrix} \in \mathrm{SO}(3)$$
   - Offline/online pipelines accept calibrated $(\mathbf{R}_{BC}, \mathbf{p}_{BC})$ from Kalibr (or `LENS_POSE_ROTATION`/`LENS_POSE_TRANSLATION` where calibrated) and fall back to $(\mathbf{R}_{BC}^{\text{nom}}(\theta_s), \mathbf{0})$ with explicit logging when uncalibrated.
4. **Module D Logger metadata evolution (`schema_version: 2`, backward-compatible):**
   - Extend `CameraMetadataSnapshot` in `Camera2Logger.kt` / `SessionModels.kt` to record `pre_correction_active_array_size`, `active_array_size`, `physical_size_mm`, `focal_lengths_mm`, `scaler_crop_region`, `sensor_orientation_deg`, and `distortion_correction_mode`.
   - Offline loaders for existing `schema_version: 1` recordings fall back to explicit per-device calibration config (e.g., `4000×3000`, `sensor_orientation_deg = 90` for `realme RMX3461`).

## Consequences
- Eliminates all cross-module sign conflicts between Module A (Doppler $v_r$), Module B (Homography, initialization, $\alpha_z$), and Module C (SWF Jacobians, image-source residuals, Partial Reset).
- Ensures visual and IMU information matrices have physically commensurate units in Module C's MAP objective.
- Guarantees that `LENS_INTRINSIC_CALIBRATION` and `LENS_DISTORTION` from real Android devices map accurately to `640×480` normalized rays in both Python (`research/`) and pure C++17 (`native-core/`).
