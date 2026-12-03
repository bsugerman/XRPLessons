#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

import wpilib
import xrp

from magicbot import will_reset_to
from wpilib import SmartDashboard
from wpilib.drive import DifferentialDrive
from wpimath.geometry import Pose2d, Rotation2d
from wpimath.kinematics import DifferentialDriveOdometry

DEADBAND = 0.1
MIN_DIST = 0.15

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
    kWheelDiameterInch = 2.3622

    def setup(self) -> None:
        """Runs once, after injection, when the robot starts."""

        self.rightMotor.setInverted(True)

        # Use inches as the unit for encoder distances.
        self.leftEncoder.setDistancePerPulse(
            (math.pi * self.kWheelDiameterInch) / self.kCountsPerRevolution
        )
        self.rightEncoder.setDistancePerPulse(
            (math.pi * self.kWheelDiameterInch) / self.kCountsPerRevolution
        )

        self.resetEncoders()
        self.resetGyro()

        self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)
        self.odometry = DifferentialDriveOdometry(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.getLeftDistanceInch(),
            self.getRightDistanceInch(),
        )

    def arcadeDrive(self, fwd: float, rot: float) -> None:
        """Request a drive speed for this control loop.

        Nothing moves yet. The values are stored, and ``execute()`` uses
        them later in the same loop.

        This method does NOT apply a deadband. A deadband is a property
        of the joystick, not the drivetrain, so it belongs in
        ``teleopPeriodic()`` in ``robot.py``. Autonomous commands may
        legitimately ask for small speeds and should not be zeroed.
        """

        self.forward = fwd
        self.rotation = rot        

    def stop(self) -> None:
        """Request zero forward and rotation speed."""

        self.forward = 0.0
        self.rotation = 0.0

    def execute(self) -> None:
        """Runs every enabled control loop, after ``teleopPeriodic()``."""

        fwd = self.forward

        # Simple virtual bumper: never drive forward into an obstacle.
        if self.getDistanceToObstacle() < MIN_DIST and fwd > 0:
            fwd = 0.0

        self.drive.arcadeDrive(fwd, -self.rotation, False)

        pose = self.odometry.update(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.getLeftDistanceInch(),
            self.getRightDistanceInch(),
        )
        SmartDashboard.putNumber("x", pose.x)
        SmartDashboard.putNumber("y", pose.y)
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

    def getLeftDistanceInch(self) -> float:
        return -self.leftEncoder.getDistance()

    def getRightDistanceInch(self) -> float:
        return -self.rightEncoder.getDistance()

    def getAverageDistanceInch(self) -> float:
        """Gets the average distance of the TWO encoders."""
        return (self.getLeftDistanceInch() + self.getRightDistanceInch()) / 2.0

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
        return self.gyro.getAngleX()

    def getGyroAngleY(self) -> float:
        """Current angle of the XRP around the Y-axis in degrees."""
        return self.gyro.getAngleY()

    def getGyroAngleZ(self) -> float:
        """Current angle of the XRP around the Z-axis in degrees."""
        return self.gyro.getAngleZ()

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
        self.resetGyro()
        self.resetEncoders()
        heading = Rotation2d.fromDegrees(self.getGyroAngleZ())
        self.odometry.resetPosition(
            heading, self.getLeftDistanceInch(), self.getRightDistanceInch(), pose
        )
