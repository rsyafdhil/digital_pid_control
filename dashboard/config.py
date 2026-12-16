"""Shared configuration constants, validation helpers, and Auto AW/D-filter formulas."""

import os

BAUD = 115200
TS = 0.02                    # 50 Hz firmware control loop period (s)
WINDOW = 500                 # Legacy 10 s sample count (kept for compatibility)
WINDOW_SECONDS_MIN = 10
WINDOW_SECONDS_MAX = 30
WINDOW_SECONDS_DEFAULT = 20
BUFFER_MAX_SAMPLES = int(WINDOW_SECONDS_MAX / TS)   # 1500 samples = 30 s @ 50 Hz
POLL_INTERVAL_MS = 20
RENDER_INTERVAL_MS = 33      # ~30 FPS fixed render cadence (decoupled from serial poll)
MAX_PLOT_POINTS = 600        # Display-only downsampling threshold
GAP_THRESHOLD_SEC = 0.25     # Insert NaN break when sample gap exceeds 250 ms

# Safe motor RPM bounds (single source of truth for slider, numeric box, plot, and auto-tuning)
RPM_MIN = 0
RPM_MAX = 1000               # Raised by +800 RPM from previous 200 RPM limit
SP_THROTTLE_MS = 75          # Live slider update interval (50-100 ms)
SP_SYNC_GRACE_SEC = 0.25     # Ignore stale echoed SP packets right after sending SP

# PID parameter limits
PID_GAIN_MIN = 0.0
PID_GAIN_MAX = 100.0
KP_DEFAULT = 0.5
KI_DEFAULT = 1.0
KD_DEFAULT = 0.0

# Anti-windup (Back Calculation: Kb = 1 / Tt)
KB_MIN = 0.0
KB_MAX = 25.0
KB_DEFAULT = 1.0
TT_MIN = 0.04                # Corresponds to KB_MAX = 25.0 (Kb * Ts <= 0.5)
TT_MAX = 25.0                # Corresponds to Kb = 0.04 1/s
TT_DEFAULT = 1.0

# Derivative first-order low-pass filter (Tf = Td / N)
N_MIN = 5.0
N_MAX = 20.0
N_DEFAULT = 10.0
TF_SAFE_MIN = 2.0 * TS       # At least 2x sampling period (0.04 s) for noise rejection
TF_MIN = 0.0
TF_MAX = 2.0
TF_DEFAULT = 0.05

# Relay auto-tuning limits
TUNE_MAX_SECONDS = 90
TUNE_BUFFER_MAX = int(TUNE_MAX_SECONDS / TS) + 50
TUNE_MIN_RPM = 30
TUNE_MAX_RPM = RPM_MAX
TUNE_MIN_PWM = 10
TUNE_MAX_PWM = 120
TUNE_DEFAULT_PWM = 80

# 8-bit PWM limit (100% duty cycle)
PWM_MAX = 255

# Local persistence file for Anti-Windup / Filter D modes and manual values
SETTINGS_PATH = os.path.join(os.path.dirname(__file__), ".dashboard_settings.json")


def clamp(value, min_value, max_value):
    """Clamp numeric value to [min_value, max_value]."""
    return max(min_value, min(max_value, value))


def tt_to_kb(tt):
    """Convert Back-Calculation tracking time Tt [s] to gain Kb = 1/Tt [1/s]."""
    clamped_tt = clamp(float(tt), TT_MIN, TT_MAX)
    return clamp(1.0 / clamped_tt, KB_MIN, KB_MAX)


def kb_to_tt(kb):
    """Convert Back-Calculation gain Kb [1/s] to tracking time Tt = 1/Kb [s]."""
    if kb <= 0.0:
        return TT_MAX
    return clamp(1.0 / float(kb), TT_MIN, TT_MAX)


def compute_pid_time_constants(kp, ki, kd):
    """
    Compute parallel-form time constants Ti = Kp/Ki and Td = Kd/Kp.
    Returns (ti_or_none, td) with safe handling for Kp == 0 or Ki == 0.
    """
    ti = (kp / ki) if (kp > 0.0 and ki > 0.0) else None
    td = (kd / kp) if (kp > 0.0 and kd > 0.0) else 0.0
    return ti, td


def compute_auto_anti_windup(kp, ki, kd):
    """
    Compute Back-Calculation tracking time Tt and gain Kb = 1/Tt from active parallel PID gains.

    Formula:
      Ti = Kp / Ki, Td = Kd / Kp
      Tt = sqrt(Ti * Td) when Td > 0, else Tt = Ti.
      Fallback when Ti is undefined (Kp == 0 or Ki == 0): Tt = TT_DEFAULT.
    """
    ti, td = compute_pid_time_constants(kp, ki, kd)
    if ti is None or ti <= 0.0:
        tt = TT_DEFAULT
    elif td > 0.0:
        tt = (ti * td) ** 0.5
    else:
        tt = ti
    tt = clamp(tt, TT_MIN, TT_MAX)
    return tt, tt_to_kb(tt)


def compute_filter_tf_from_n(kp, kd, n_value=N_DEFAULT):
    """
    Compute derivative LPF time constant Tf = Td / N from parallel PID gains.

    Formula:
      Td = Kd / Kp (0 if Kp == 0 or Kd == 0).
      Tf = clamp(Td / clamp(N, N_MIN, N_MAX), TF_SAFE_MIN, TF_MAX).
      Fallback when Td <= 0: Tf = max(TF_SAFE_MIN, TF_DEFAULT).
    Returns (td, tf).
    """
    n_clamped = clamp(float(n_value), N_MIN, N_MAX)
    _, td = compute_pid_time_constants(kp, 1.0, kd)
    if td <= 0.0:
        return 0.0, max(TF_SAFE_MIN, TF_DEFAULT)
    tf = clamp(td / n_clamped, TF_SAFE_MIN, TF_MAX)
    return td, tf
