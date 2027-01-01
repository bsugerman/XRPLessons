#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

import wpilib
import xrp

from magicbot import will_reset_to
from wpilib import SmartDashboard, Timer
from wpilib.drive import DifferentialDrive
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import DifferentialDriveOdometry
from wpimath.units import inchesToMeters, metersToInches

MIN_DIST = 0.15
MIN_MOTOR_EFFORT = 0.4
MOTOR_PULSE_PERIOD_SECONDS = 0.5


class Drivetrain:
    """Owns the drive motors, encoders, gyro, and odometry.

    This is a MagicBot component, not a ``commands2.Subsystem``. It does
    not create its own hardware. Instead, it asks MagicBot to inject the
    hardware that ``robot.py`` created in ``createObjects()``.

    The type hints below are the "injection request". The variable names
    must match the names in ``MyRobot.createObjects()``.
    """

    leftMotor: xrp.XRPMotor
    rightMotor: xrp.XRPMotor
    leftEncoder: wpilib.Encoder
    rightEncoder: wpilib.Encoder
    gyro: xrp.XRPGyro
    accelerometer: wpilib.BuiltInAccelerometer
    reflectanceSensor: xrp.XRPReflectanceSensor
    distanceSensor: xrp.XRPRangefinder

    # These two values are cleared to 0.0 at the end of every control loop.
    # This is MagicBot's version of a "default command": if nothing calls
    # arcadeDrive() this loop, the robot stops.
    forward = will_reset_to(0.0)
    rotation = will_reset_to(0.0)

    kCountsPerRevolution = 585.0
    kWheelDiameterMeters = 0.060

    def setup(self) -> None:
        """Runs once, after injection, when the robot starts."""

        self.rightMotor.setInverted(True)

        # Set up both encoders to report meters, positive when moving forward.
        metersPerCount = math.pi * self.kWheelDiameterMeters / self.kCountsPerRevolution
        self.leftEncoder.setDistancePerPulse(metersPerCount)
        self.rightEncoder.setDistancePerPulse(metersPerCount)

        self.resetEncoders()
        self.resetGyro()

        # Keep WPILib's arcade mixing and motor safety, but apply the XRP's
        # low-effort pulses when each wheel's output reaches its motor.
        self.drive = DifferentialDrive(
            lambda effort: self.leftMotor.set(_pulseEffort(effort)),
            lambda effort: self.rightMotor.set(_pulseEffort(effort)),
        )
        self.drive.setDeadband(0.0)  # The joystick already has its own deadband.
        self.odometry = DifferentialDriveOdometry(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )

    def arcadeDrive(self, fwd: float, rot: float) -> None:
        """Request normalized effort: positive forward and positive right turn.

        Nothing moves yet. The values are stored, and ``execute()`` uses
        them later in the same loop.

        This method does NOT apply a deadband. A deadband is a property
        of the joystick, not the drivetrain, so it belongs in
        ``teleopPeriodic()`` in ``robot.py``. Autonomous actions may
        legitimately ask for small speeds and should not be zeroed.
        """

        self.forward = fwd
        self.rotation = rot

    def stop(self) -> None:
        """Request zero forward and rotation speed."""

        self.forward = 0.0
        self.rotation = 0.0

    def execute(self) -> None:
        """Run after teleop or autonomous has had a chance to request motion."""

        fwd = self.forward

        # Simple virtual bumper: never drive forward into an obstacle.
        if self.getDistanceToObstacle() < MIN_DIST and fwd > 0:
            fwd = 0.0

        self.drive.arcadeDrive(fwd, -self.rotation, False)

        pose = self.odometry.update(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )
        SmartDashboard.putNumber("x", metersToInches(pose.x))
        SmartDashboard.putNumber("y", metersToInches(pose.y))
        SmartDashboard.putNumber("z-heading", pose.rotation().degrees())
        SmartDashboard.putNumber("distance", self.getDistanceToObstacle())
        SmartDashboard.putNumber(
            "left-reflect", self.reflectanceSensor.getLeftReflectanceValue()
        )
        SmartDashboard.putNumber(
            "right-reflect", self.reflectanceSensor.getRightReflectanceValue()
        )

    def on_disable(self) -> None:
        """Runs when the robot is disabled.

        ``execute()`` is not called while disabled, so we have to write
        zero to the motors directly here. Otherwise the motors would keep
        the last speed they were given.
        """

        self.drive.arcadeDrive(0, 0)

    # ------------------------------------------------------------------
    # Sensor and encoder helpers
    # ------------------------------------------------------------------

    def resetEncoders(self) -> None:
        """Resets the drive encoders to a position of 0."""
        self.leftEncoder.reset()
        self.rightEncoder.reset()

    def getLeftEncoderCount(self) -> int:
        return self.leftEncoder.get()

    def getRightEncoderCount(self) -> int:
        return self.rightEncoder.get()

    def getLeftDistanceMeters(self) -> float:
        return self.leftEncoder.getDistance()

    def getRightDistanceMeters(self) -> float:
        return self.rightEncoder.getDistance()

    def getAverageDistanceMeters(self) -> float:
        """Gets the average distance of the TWO encoders."""
        return (self.getLeftDistanceMeters() + self.getRightDistanceMeters()) / 2.0

    def getLeftDistanceInch(self) -> float:
        return metersToInches(self.getLeftDistanceMeters())

    def getRightDistanceInch(self) -> float:
        return metersToInches(self.getRightDistanceMeters())

    def getAverageDistanceInch(self) -> float:
        """Average encoder travel in inches, positive forward."""
        return metersToInches(self.getAverageDistanceMeters())

    def getAccelX(self) -> float:
        """The acceleration in the X-axis in Gs."""
        return self.accelerometer.getX()

    def getAccelY(self) -> float:
        """The acceleration in the Y-axis in Gs."""
        return self.accelerometer.getY()

    def getAccelZ(self) -> float:
        """The acceleration in the Z-axis in Gs."""
        return self.accelerometer.getZ()

    def getGyroAngleX(self) -> float:
        """Current angle of the XRP around the X-axis in degrees."""
        return math.degrees(self.gyro.getAngleX())

    def getGyroAngleY(self) -> float:
        """Current angle of the XRP around the Y-axis in degrees."""
        return math.degrees(self.gyro.getAngleY())

    def getGyroAngleZ(self) -> float:
        """Current angle of the XRP around the Z-axis in degrees."""
        return math.degrees(self.getHeadingRadians())

    def getHeadingRadians(self) -> float:
        """Continuous gyro angle for measuring a turn from its starting point."""
        return self.gyro.getAngleZ()

    def getHeading(self) -> Rotation2d:
        """The heading on the same field grid as the position estimate."""
        return self.odometry.getPose().rotation()

    def getTurnRate(self) -> float:
        """Gyro rotation rate in radians per second."""
        return self.gyro.getRateZ()

    def getPose(self) -> Pose2d:
        """Field pose with x forward and y left, both in inches."""
        pose = self.odometry.getPose()
        return Pose2d(metersToInches(pose.x), metersToInches(pose.y), pose.rotation())

    def getLocation(self) -> Translation2d:
        """Field position in inches."""
        return self.getPose().translation()

    def getDistanceToObstacle(self) -> float:
        """Distance to the obstacle in front, in meters.

        Values above 0.5 m are not very reliable, so they are returned
        as ``nan`` ("not a number").
        """
        distance = self.distanceSensor.getDistance()
        return distance if distance < 0.5 else math.nan

    def resetGyro(self) -> None:
        """Reset the gyro."""
        self.gyro.reset()

    def resetOdometry(self, pose: Pose2d = Pose2d()) -> None:
        """Reset to a field pose whose x and y are in inches."""
        self.resetGyro()
        self.resetEncoders()
        self.odometry.resetPosition(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
            Pose2d(inchesToMeters(pose.x), inchesToMeters(pose.y), pose.rotation()),
        )


def _pulseEffort(effort: float) -> float:
    """Use short bursts when a steady low effort might not turn a wheel."""
    if effort == 0.0 or abs(effort) >= MIN_MOTOR_EFFORT:
        return effort

    elapsed = Timer.getFPGATimestamp() % MOTOR_PULSE_PERIOD_SECONDS
    fractionOn = abs(effort) / MIN_MOTOR_EFFORT
    if elapsed < fractionOn * MOTOR_PULSE_PERIOD_SECONDS:
        return math.copysign(MIN_MOTOR_EFFORT, effort)
    return 0.0
