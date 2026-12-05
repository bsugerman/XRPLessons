"""
Physical constants and controller gains for the XRP drivetrain.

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
"""

# ---------------------------------------------------------------------------
# Physical constants
# ---------------------------------------------------------------------------

COUNTS_PER_REVOLUTION = 585.0
WHEEL_DIAMETER_M = 0.060  # 60 mm
WHEEL_CIRCUMFERENCE_M = 3.141592653589793 * WHEEL_DIAMETER_M
TRACK_WIDTH_M = 0.155  # 155 mm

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

# Nominal 6 V XRP pack. The XRP HAL reports a 12 V fallback, so divide by
# this constant and clamp before calling motor.set().
MAX_VOLTAGE = 6.0

# ---------------------------------------------------------------------------
# Driver input
# ---------------------------------------------------------------------------

DEADBAND = 0.1

# ---------------------------------------------------------------------------
# Feedforward: volts = kS * sign(v) + kV * v + kA * a
# ---------------------------------------------------------------------------

# kS is the voltage that just barely starts the robot moving.
# I tested self.leftMotor.set(x) and self.rightMotor.set(x) and found
# x=0.4 just makes wheels turn, so multiply this by 6V to find kS:
DRIVE_kS = 2.4

# kV is volts per (meter/second). Estimate it from the slope of measured
# voltage versus steady speed, then check that the motor has voltage headroom.
DRIVE_kV = 15.0

# Leave kA at zero here. Acceleration feedforward is for a later lesson.
DRIVE_kA = 0.0

# ---------------------------------------------------------------------------
# Velocity PID: corrects whatever the feedforward model got wrong
# ---------------------------------------------------------------------------

DRIVE_kP = 3.0
DRIVE_kI = 0.0
DRIVE_kD = 0.0

# "Close enough" for a wheel speed, in meters per second.
DRIVE_TOLERANCE_MPS = 0.02

# ---------------------------------------------------------------------------
# Virtual bumper
# ---------------------------------------------------------------------------

# Start slowing down below this distance (meters).
VIRTUAL_BUMPER_MAX = 0.4

# Goal / stop distance (meters).
VIRTUAL_BUMPER_MIN = 0.2

# Tolerance around the goal (meters). Inside the band, the bumper's speed
# limit is zero. Closer than the near edge, it can ask the robot to back up.
VIRTUAL_BUMPER_TOL = 0.04

# Maximum speed the bumper can request on its own when backing away (m/s).
VIRTUAL_BUMPER_MAX_REVERSE_MPS = 0.10

# The P gain is computed from MAX and MIN. The negated output is 1.0 at MAX
# and 0.0 at MIN, before converting to m/s. I and D stay at zero.
VIRTUAL_BUMPER_I = 0.0
VIRTUAL_BUMPER_D = 0.0
