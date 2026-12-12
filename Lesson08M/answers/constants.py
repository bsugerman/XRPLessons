"""Settings for the virtual bumper."""

# Distances are in meters.
VIRTUAL_BUMPER_MAX = 0.40
VIRTUAL_BUMPER_MIN = 0.20
VIRTUAL_BUMPER_TOL = 0.04

# This exercise uses only P. Its gain comes from the width of the warning zone.
VIRTUAL_BUMPER_I = 0.0
VIRTUAL_BUMPER_D = 0.0

DRIVE_kS = 0.5  # Minimum normalized motor effort, not volts.
