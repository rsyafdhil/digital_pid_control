"""Shared configuration constants and validation helpers for the PID dashboard."""

BAUD = 115200
WINDOW = 500                 # 500 samples x 20 ms = last 10 seconds
POLL_INTERVAL_MS = 20

# Safe motor RPM bounds (single source of truth for slider, numeric box, and validation)
RPM_MIN = 0
RPM_MAX = 200
SP_THROTTLE_MS = 75          # live slider update interval (50-100 ms)
SP_SYNC_GRACE_SEC = 0.25     # ignore stale echoed SP packets right after sending SP

# PID parameter limits
PID_GAIN_MIN = 0.0
PID_GAIN_MAX = 100.0
KP_DEFAULT = 0.5
KI_DEFAULT = 1.0
KD_DEFAULT = 0.0

# Anti-windup (Back Calculation) gain Kb [1/s]
KB_MIN = 0.0
KB_MAX = 25.0
KB_DEFAULT = 1.0

# Derivative first-order low-pass filter time constant Tf [s]
TF_MIN = 0.0
TF_MAX = 2.0
TF_DEFAULT = 0.05

# Relay auto-tuning limits
TUNE_MAX_SECONDS = 90
TUNE_MIN_RPM = 30
TUNE_MAX_RPM = RPM_MAX
TUNE_MIN_PWM = 10
TUNE_MAX_PWM = 120
TUNE_DEFAULT_PWM = 80

# 8-bit PWM limit (100% duty cycle)
PWM_MAX = 255


def clamp(value, min_value, max_value):
    """Clamp numeric value to [min_value, max_value]."""
    return max(min_value, min(max_value, value))
