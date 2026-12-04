#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

"""
A differential drivetrain for the XRP -- the starting point for this lesson.

It runs, but it is **open loop**. A requested wheel speed is turned straight
into a motor duty cycle with no feedback:

    joystick / command / path
              |
              v
       left and right wheel speeds (m/s)
              |
              v
        left and right duty cycles        <-- no feedback here yet

Two motors with the same duty cycle do not spin at the same speed, so the
robot curves even when you ask for "straight."

Your job is to replace that last step with a **feedforward + PID controller on
each wheel's encoder rate**. The finished version is in ``answers/``.

The public API stays the same. Only the internals change:

    arcadeDrive() / tankDrive()  ->  drive()  ->  setWheelSpeeds()
                                                       |
                                                 periodic() runs the
                                                 wheel controllers
"""

import math

import commands2
import wpilib
import wpimath
import xrp

from wpilib import SmartDashboard
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import (
    ChassisSpeeds,
    DifferentialDriveOdometry,
    DifferentialDriveWheelSpeeds,
)

import constants as k


def _clip(value: float, minimum: float, maximum: float) -> float:
    if value > maximum:
        return maximum
    if value < minimum:
        return minimum
    return value


class Drivetrain(commands2.Subsystem):
    def __init__(self) -> None:
        super().__init__()

        # ------------------------------------------------------------------
        # Hardware
        # ------------------------------------------------------------------

        # XRPMotor 0 is the left wheel; XRPMotor 1 is the right wheel.
        self.leftMotor = xrp.XRPMotor(0)
        self.rightMotor = xrp.XRPMotor(1)

        # The right motor spins backward when it receives a positive value.
        # Invert it so positive always means "forward" in our code.
        self.rightMotor.setInverted(True)

        # The XRP encoders are hard-wired to DIO 4/5 (left) and 6/7 (right).
        self.leftEncoder = wpilib.Encoder(4, 5)
        self.rightEncoder = wpilib.Encoder(6, 7)

        # The encoders count up when the robot moves forward, so no extra
        # sign flips are needed. With this distance-per-pulse, getDistance()
        # is in meters and getRate() is in meters per second.
        self.leftEncoder.setDistancePerPulse(k.DISTANCE_PER_PULSE_M)
        self.rightEncoder.setDistancePerPulse(k.DISTANCE_PER_PULSE_M)

        self.gyro = xrp.XRPGyro()
        self.accelerometer = wpilib.BuiltInAccelerometer()
        self.reflectanceSensor = xrp.XRPReflectanceSensor()
        self.distanceSensor = xrp.XRPRangefinder()

        # ------------------------------------------------------------------
        # State
        # ------------------------------------------------------------------

        # These are wheel linear speeds in meters per second. They are the
        # only thing teleop and autonomous have to set.
        self.leftSetpoint = 0.0
        self.rightSetpoint = 0.0

        # TODO: create the controllers here.
        #
        #   1. One PIDController per wheel, with the gains from constants.
        #   2. Give each PID the tolerance from constants.
        #   3. One SimpleMotorFeedforwardMeters shared by both wheels.
        #   4. One DifferentialDriveKinematics for the chassis.
        #
        # See answers/subsystems/drivetrain.py for the shape of it.

        # Odometry uses encoder distance (meters) and gyro heading (degrees).
        self.resetEncoders()
        self.resetGyro()
        self.odometry = DifferentialDriveOdometry(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )

    # ----------------------------------------------------------------------
    # The control loop
    # ----------------------------------------------------------------------

    def periodic(self) -> None:
        """Update odometry and publish the numbers you will tune with."""

        leftMeasured = self.leftEncoder.getRate()
        rightMeasured = self.rightEncoder.getRate()

        # TODO: this is where the wheel speed controllers belong.
        #
        #   1. Read each encoder rate.
        #   2. Run feedforward + PID for each wheel.
        #   3. Convert the resulting voltage to a duty cycle and write it
        #      with motor.set(...).
        #   4. Only write the motors when DriverStation.isEnabled(). The
        #      scheduler still calls periodic() while disabled.
        #
        # Until you do that, setWheelSpeeds() writes the motors directly, so
        # the robot still drives -- it just does not hold a speed.

        pose = self.odometry.update(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )

        # These numbers are very useful while tuning.
        SmartDashboard.putNumber("drive/left-setpoint", self.leftSetpoint)
        SmartDashboard.putNumber("drive/right-setpoint", self.rightSetpoint)
        SmartDashboard.putNumber("drive/left-measured", leftMeasured)
        SmartDashboard.putNumber("drive/right-measured", rightMeasured)
        SmartDashboard.putNumber("x", pose.x)
        SmartDashboard.putNumber("y", pose.y)
        SmartDashboard.putNumber("z-heading", pose.rotation().degrees())
        SmartDashboard.putNumber("distance", self.getDistanceToObstacle())

    # ----------------------------------------------------------------------
    # Ways to request motion
    # ----------------------------------------------------------------------

    def setWheelSpeeds(
        self, leftMetersPerSecond: float, rightMetersPerSecond: float
    ) -> None:
        """Request wheel linear speeds in m/s."""

        self.leftSetpoint = _clip(
            leftMetersPerSecond, -k.MAX_SPEED_MPS, k.MAX_SPEED_MPS
        )
        self.rightSetpoint = _clip(
            rightMetersPerSecond, -k.MAX_SPEED_MPS, k.MAX_SPEED_MPS
        )

        # Open loop: pretend a wheel reaches MAX_SPEED_MPS at full duty.
        # This is the step the lesson replaces.
        #
        # TODO: delete these two motor writes once periodic() runs the
        # feedforward + PID controllers.
        self.leftMotor.set(self.leftSetpoint / k.MAX_SPEED_MPS)
        self.rightMotor.set(self.rightSetpoint / k.MAX_SPEED_MPS)

    def drive(self, forwardMetersPerSecond: float, turnRadiansPerSecond: float) -> None:
        """Request a chassis velocity: forward speed and turn rate."""

        # TODO: replace this manual mix with the real kinematics:
        #
        #   wheelSpeeds = self.kinematics.toWheelSpeeds(
        #       ChassisSpeeds(forwardMetersPerSecond, 0.0, turnRadiansPerSecond)
        #   )
        #   wheelSpeeds.desaturate(k.MAX_SPEED_MPS)
        #   self.setWheelSpeeds(wheelSpeeds.left, wheelSpeeds.right)
        #
        # desaturate() keeps the turn correct when forward and turn together
        # ask for more than MAX_SPEED_MPS.
        halfTrack = k.TRACK_WIDTH_M / 2.0
        left = forwardMetersPerSecond - turnRadiansPerSecond * halfTrack
        right = forwardMetersPerSecond + turnRadiansPerSecond * halfTrack
        self.setWheelSpeeds(left, right)

    def arcadeDrive(self, forward: float, rotation: float, square: bool = False) -> None:
        """Teleop entry point: joystick values in [-1, 1].

        Positive ``forward`` drives away from the driver. Positive
        ``rotation`` turns right, which matches the joystick's positive X
        axis and the old DifferentialDrive.arcadeDrive(fwd, -rot) call.
        """

        forward = wpimath.applyDeadband(forward, k.DEADBAND)
        rotation = wpimath.applyDeadband(rotation, k.DEADBAND)

        if square:
            forward = forward * abs(forward)
            rotation = rotation * abs(rotation)

        # Negate rotation because positive chassis angular velocity is
        # counterclockwise, while positive joystick X means "turn right."
        self.drive(
            forward * k.MAX_SPEED_MPS,
            -rotation * k.MAX_ANGULAR_SPEED_RADPS,
        )

    def tankDrive(self, left: float, right: float, square: bool = False) -> None:
        """Teleop alternative: one joystick value per side, in [-1, 1]."""

        left = wpimath.applyDeadband(left, k.DEADBAND)
        right = wpimath.applyDeadband(right, k.DEADBAND)

        if square:
            left = left * abs(left)
            right = right * abs(right)

        self.setWheelSpeeds(left * k.MAX_SPEED_MPS, right * k.MAX_SPEED_MPS)

    def stop(self) -> None:
        """Stop now, without waiting for the PID to brake."""

        self.leftSetpoint = 0.0
        self.rightSetpoint = 0.0
        # TODO: reset both PID controllers here once they exist.
        self.leftMotor.set(0.0)
        self.rightMotor.set(0.0)

    # ----------------------------------------------------------------------
    # State accessors
    # ----------------------------------------------------------------------

    def getWheelSpeeds(self) -> DifferentialDriveWheelSpeeds:
        """The measured wheel speeds in meters per second."""
        return DifferentialDriveWheelSpeeds(
            self.leftEncoder.getRate(), self.rightEncoder.getRate()
        )

    def getChassisSpeeds(self) -> ChassisSpeeds:
        """The measured chassis velocity from the encoders."""

        # TODO: replace this manual math with:
        #   return self.kinematics.toChassisSpeeds(self.getWheelSpeeds())
        left = self.leftEncoder.getRate()
        right = self.rightEncoder.getRate()
        return ChassisSpeeds(
            (left + right) / 2.0,
            0.0,
            (right - left) / k.TRACK_WIDTH_M,
        )

    def getPose(self) -> Pose2d:
        return self.odometry.getPose()

    def getLocation(self) -> Translation2d:
        return self.getPose().translation()

    def getHeading(self) -> Rotation2d:
        return self.getPose().rotation()

    def getAverageDistanceMeters(self) -> float:
        return (
            self.getLeftDistanceMeters() + self.getRightDistanceMeters()
        ) / 2.0

    def getLeftDistanceMeters(self) -> float:
        return self.leftEncoder.getDistance()

    def getRightDistanceMeters(self) -> float:
        return self.rightEncoder.getDistance()

    # Compatibility helpers for lessons that still use inches.
    def getLeftDistanceInch(self) -> float:
        return self.getLeftDistanceMeters() / 0.0254

    def getRightDistanceInch(self) -> float:
        return self.getRightDistanceMeters() / 0.0254

    def getAverageDistanceInch(self) -> float:
        return self.getAverageDistanceMeters() / 0.0254

    # ----------------------------------------------------------------------
    # Sensors and resets
    # ----------------------------------------------------------------------

    def getGyroAngleZ(self) -> float:
        """Current heading in degrees."""
        return self.gyro.getAngleZ()

    def getGyroVelocityZ(self) -> float:
        """Current turn rate in degrees per second."""
        return self.gyro.getRateZ()

    def getAccelX(self) -> float:
        return self.accelerometer.getX()

    def getAccelY(self) -> float:
        return self.accelerometer.getY()

    def getAccelZ(self) -> float:
        return self.accelerometer.getZ()

    def getDistanceToObstacle(self) -> float:
        """Distance to the obstacle in front, in meters.

        Values above 0.5 m are not very reliable, so return ``nan``.
        """
        distance = self.distanceSensor.getDistance()
        return distance if distance < 0.5 else math.nan

    def resetEncoders(self) -> None:
        self.leftEncoder.reset()
        self.rightEncoder.reset()

    def resetGyro(self) -> None:
        self.gyro.reset()

    def resetOdometry(self, pose: Pose2d = Pose2d()) -> None:
        self.resetEncoders()
        self.resetGyro()
        self.odometry.resetPosition(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
            pose,
        )
