"""
Physical constants for the XRP drivetrain.

Units are SI:
  - distance: meters
  - speed: meters per second
  - angle: radians
  - voltage: volts

The XRP documentation gives:
  - wheel diameter: 60 mm
  - track width: 155 mm (distance between the wheel centers)
  - encoder: 585 counts per wheel revolution
  - drive battery: 4 AA cells, about 6 V nominal

The feedforward and PID gains you add in this lesson belong at the bottom of
this file. Compare with ``stage1/constants.py`` when you are done.
"""

# ---------------------------------------------------------------------------
# Physical constants
# ---------------------------------------------------------------------------

COUNTS_PER_REVOLUTION = 585.0
WHEEL_DIAMETER_M = 0.060  # 60 mm
WHEEL_CIRCUMFERENCE_M = 3.141592653589793 * WHEEL_DIAMETER_M
TRACK_WIDTH_M = 0.155  # 155 mm

# Meters traveled per encoder count. With this, getDistance() is in meters
# and getRate() is in meters per second.
DISTANCE_PER_PULSE_M = WHEEL_CIRCUMFERENCE_M / COUNTS_PER_REVOLUTION

# ---------------------------------------------------------------------------
# Limits
# ---------------------------------------------------------------------------

# Measure this on your own robot. The motors are rated at 90 RPM at 4.5 V,
# which is about 0.28 m/s. At 6 V that is about 0.38 m/s before load.
# Start a little low and increase it after measuring.
MAX_SPEED_MPS = 0.30

# The fastest turn happens when one wheel goes forward at MAX_SPEED and the
# other goes backward at MAX_SPEED.
MAX_ANGULAR_SPEED_RADPS = 2.0 * MAX_SPEED_MPS / TRACK_WIDTH_M

# Nominal 6 V XRP pack. The XRP HAL reports 12 V instead of measuring the
# pack, so divide by this constant and clamp before calling motor.set().
MAX_VOLTAGE = 6.0

# ---------------------------------------------------------------------------
# Driver input
# ---------------------------------------------------------------------------

DEADBAND = 0.1

# ---------------------------------------------------------------------------
# TODO: add the controller gains here.
#
#   Feedforward: volts = kS * sign(v) + kV * v + kA * a
#       DRIVE_kS, DRIVE_kV, DRIVE_kA (keep kA at 0 in this lesson)
#
#   Velocity PID: corrects whatever the feedforward model got wrong
#       DRIVE_kP, DRIVE_kI, DRIVE_kD
#
#   How close is "close enough", in meters per second:
#       DRIVE_TOLERANCE_MPS
#
# Look at stage1/constants.py for the values the reference robot uses.
# ---------------------------------------------------------------------------
