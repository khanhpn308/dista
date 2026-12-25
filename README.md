# Dista — Wall-Distance Estimation via Active Sonar, Optical Flow & Inertial Fusion

Monorepo for the 4-stage research and Android real-time implementation of Dista:

- `docs/spec/` — Canonical technical specification ([dista_proposal.docx](docs/spec/dista_proposal.docx) & Markdown reference mirror [dista_proposal.md](docs/spec/dista_proposal.md)).
- `docs/adr/` — Architecture Decision Records ([ADR-001](docs/adr/ADR-001-architecture-and-clock-sync.md)).
- `research/` — Stage 1 & 3 Python simulation, hardware profiling, sonar verification, and `golden_vectors/`.
- `native-core/` — Pure C++17 DSP, IC-KLT, $SO(3)$ IMU preintegration, and Eigen SWF/Schur FEJ core with zero Android dependencies.
- `android/` — Stage 2 Multi-Sensor Logger APK and Stage 4 Real-Time APK (Oboe Prefab AAR, `minSdk = 28`, `arm64-v8a`, `CLOCK_BOOTTIME`, Camera2 + `SensorManager` + Jetpack Compose).
- `scripts/` — One-shot workstation setup scripts ([setup_linux.sh](scripts/setup_linux.sh)).
- `harness/` & `.agents/` — Dista Engineering Harness v0.2 (rules, lifecycle hooks, skills, stage-aware verification runner).

## New Linux Workstation Setup & Resume
```bash
bash scripts/setup_linux.sh
source ~/.bashrc && source .venv/bin/activate
python3 harness/runner.py doctor
python3 harness/runner.py run ci
```
See [docs/CHECKPOINT.md](docs/CHECKPOINT.md) for current work-in-progress status and exact resume instructions.

## Quick Verification
```bash
python3 -m unittest discover -s harness/tests -v
python3 harness/runner.py doctor --env
```
See [AGENTS.md](AGENTS.md) and [harness/README.md](harness/README.md) for operating rules and stage activation.
