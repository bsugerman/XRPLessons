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

import math

import numpy as np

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
# other goes backward at MAX_SPEED. But I want to clamp down
# on that a little.
MAX_OMEGA_RADPS = min(
    np.radians(30), # enter your deg/sec here
    2.0 * MAX_SPEED_MPS / TRACK_WIDTH_M # theoretical max
)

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

# ------------------------------------------------------------------
# Camera constants
# ------------------------------------------------------------------
HORIZONTAL_FOV = 59.34
VERTICAL_FOV = 46.02 
CAMERA_FPS = 18
# from OpenCV Camera Calibration
CAMERA_MATRIX = np.array(
 [[573.1065168,    0.,         313.40979591],
  [  0.,         572.61186342, 236.69930493],
  [  0.,           0.,           1.        ]]
)
DISTORTION_COEFFS = np.array([-0.15654,0.67781,-0.0015238,0.00088922,-1.1866])


# ------------------------------------------------------------------
# Motion command constants
# ------------------------------------------------------------------
YAW_kP =  0.0039 * MAX_OMEGA_RADPS / math.radians(1.0)
YAW_TOLERANCE_RAD = math.radians(2.0)
OMEGA_TOLERANCE_RADPS = math.radians(45.0)
SEARCH_OMEGA_RADPS = 0.60  # RotateAngle caps this at MAX_OMEGA_RADPS.
SEARCH_TURN_DUTY_CYCLE = 8  # Pause on every eighth in-place aiming update.
FOLLOW_APPROACH_SPEED_MPS = 0.15
FOLLOW_YAW_TOLERANCE_RAD = math.radians(HORIZONTAL_FOV / 3)

# gotopoint.py constants
POINT_TRANSLATE_kP = 0.067 * MAX_SPEED_MPS / 0.0254
POINT_APPROACH_RADIUS_M = 0.0508
POINT_TOLERANCE_M = 0.02
# Initial yaw error allowed before driving, and the extra correction while driving.
POINT_ALIGN_YAW_RAD = math.radians(45)
POINT_YAW_CAP_RAD = math.radians(20)
POINT_YAW_GAIN = 0.5  # Unitless fraction of the change in target yaw.
TRAJECTORY_MAX_ACCEL_MPS2 = 0.5

# constants for ApproachBBox
APPROACH_PHI_RAD = math.radians(15)
APPROACH_PHI_TOLERANCE_RAD = math.radians(2)
APPROACH_PHI_kP = 1
APPROACH_DRIVE_MAX_MPS = 0.2
APPROACH_DUTY_CYCLE = 8

# constants for tailway
WAG_CENTER_DEGREES = 90
WAG_SWING_DEGREES = 20

# constants for SayHiLoop:
FINDOBJECT_STEP_DEG = 10
FINDOBJECT_PAUSE_SEC = 0.2

STALE_CAMERA_TIME = 0.25 # sec
MAX_GESTURE_TIME = 8 # sec
