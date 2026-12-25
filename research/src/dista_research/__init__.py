"""Dista research package for Stage 1/3 acoustics, profiling, and sonar verification."""

from dista_research.chirp import (
    generate_down_chirp,
    generate_profiling_sweep,
    generate_up_chirp,
    generate_up_down_pair,
    speed_of_sound_mps,
)
from dista_research.config import ChirpConfig, ProfilingConfig, SonarVerifyConfig

__all__ = [
    "ChirpConfig",
    "ProfilingConfig",
    "SonarVerifyConfig",
    "generate_down_chirp",
    "generate_profiling_sweep",
    "generate_up_chirp",
    "generate_up_down_pair",
    "speed_of_sound_mps",
]
