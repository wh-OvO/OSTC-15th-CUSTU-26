"""Offline wheel-speed tuning helpers for the 2027 chess robot.

This package is an original, standard-library-only analysis prototype.  It
never opens a serial/CAN port, flashes firmware, or writes control gains.
"""

from .telemetry import (
    TelemetryError,
    JustFloatDecode,
    decode_justfloat,
    decode_candump,
    load_telemetry,
)
from .metrics import analyze_wheel_set, analyze_step, StepAnalysisError
from .modeling import (
    Gains,
    Plant,
    fit_closed_loop_fopdt,
    simulate_response,
    recommend_offline,
    simc_imc_pi,
)

__all__ = [
    "TelemetryError",
    "JustFloatDecode",
    "decode_justfloat",
    "decode_candump",
    "load_telemetry",
    "analyze_wheel_set",
    "analyze_step",
    "StepAnalysisError",
    "Gains",
    "Plant",
    "fit_closed_loop_fopdt",
    "simulate_response",
    "recommend_offline",
    "simc_imc_pi",
]

__version__ = "1.0.0"
