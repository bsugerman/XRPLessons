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
from wpimath.controller import SimpleMotorFeedforwardMeters
from wpimath.geometry import Pose2d
from wpimath.kinematics import DifferentialDriveOdometry
from wpimath.units import metersToInches

MIN_DIST = 0.15
MAX_SPEED_MPS = 0.20  # Wheel target at full stick; measure on your robot.
MAX_VOLTAGE = 6.0  # Nominal XRP pack voltage.

DRIVE_kS = 2.4  # V; example breakaway effort of 0.40 times 6 V.
DRIVE_kV = 15.0  # V per (m/s); tune for your robot.
DRIVE_kA = 0.0  # Acceleration feedforward is for a later lesson.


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

        self.feedforward = SimpleMotorFeedforwardMeters(DRIVE_kS, DRIVE_kV, DRIVE_kA)
        # Keep DifferentialDrive's watchdog and stopMotor() for the two motors.
        self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)
        self.odometry = DifferentialDriveOdometry(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )

    def arcadeDrive(self, fwd: float, rot: float) -> None:
        """Store normalized inputs: positive forward and positive right turn.

        ``execute()`` converts the inputs into wheel targets in m/s before
        running the motor model. Joystick deadband is handled in ``robot.py``.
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

        # The simple bumper blocks forward motion near an obstacle.
        if fwd > 0.0 and self.getDistanceToObstacle() < MIN_DIST:
            fwd = 0.0

        wheelFractions = DifferentialDrive.arcadeDriveIK(fwd, -self.rotation, False)
        leftTarget = wheelFractions.left * MAX_SPEED_MPS
        rightTarget = wheelFractions.right * MAX_SPEED_MPS
        self.leftMotor.set(self._wheelEffort(leftTarget))
        self.rightMotor.set(self._wheelEffort(rightTarget))
        self.drive.feedWatchdog()

        pose = self.odometry.update(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )
        # Stage 2 reports field position in meters and wheel speed in m/s.
        SmartDashboard.putNumber("x", pose.x)
        SmartDashboard.putNumber("y", pose.y)
        SmartDashboard.putNumber("z-heading", pose.rotation().degrees())
        SmartDashboard.putNumber("distance", self.getDistanceToObstacle())
        SmartDashboard.putNumber("drive/left-setpoint", leftTarget)
        SmartDashboard.putNumber("drive/right-setpoint", rightTarget)
        SmartDashboard.putNumber("drive/left-measured", self.leftEncoder.getRate())
        SmartDashboard.putNumber("drive/right-measured", self.rightEncoder.getRate())
        SmartDashboard.putNumber(
            "left-reflect", self.reflectanceSensor.getLeftReflectanceValue()
        )
        SmartDashboard.putNumber(
            "right-reflect", self.reflectanceSensor.getRightReflectanceValue()
        )

    def _wheelEffort(self, targetVelocity: float) -> float:
        voltage = self.feedforward.calculate(targetVelocity)
        # The XRP HAL can't read the pack voltage and reports 12 V instead.
        # Generic setVoltage() would divide by 12, so divide by the nominal
        # 6 V pack voltage ourselves and send the clamped duty cycle.
        effort = voltage / MAX_VOLTAGE
        return max(-1.0, min(1.0, effort))

    def on_disable(self) -> None:
        """Runs when the robot is disabled.

        ``execute()`` is not called while disabled, so we have to write
        zero to the motors directly here. Otherwise the motors would keep
        the last speed they were given.
        """

        self.stop()
        self.drive.stopMotor()
        SmartDashboard.putNumber("drive/left-setpoint", 0.0)
        SmartDashboard.putNumber("drive/right-setpoint", 0.0)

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
        """Reset to a field pose whose x and y are in meters."""
        self.resetGyro()
        self.resetEncoders()
        self.odometry.resetPosition(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
            pose,
        )
