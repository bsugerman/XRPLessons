#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

"""MagicBot drivetrain with wheel velocity control and a virtual bumper."""

import math

import wpilib
import wpimath
import xrp

from magicbot import will_reset_to
from wpilib import SmartDashboard
from wpimath.controller import PIDController, SimpleMotorFeedforwardMeters
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import (
    ChassisSpeeds,
    DifferentialDriveKinematics,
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


class Drivetrain:
    """MagicBot injects the hardware from robot.py before calling setup()."""

    leftMotor: xrp.XRPMotor
    rightMotor: xrp.XRPMotor
    leftEncoder: wpilib.Encoder
    rightEncoder: wpilib.Encoder
    gyro: xrp.XRPGyro
    accelerometer: wpilib.BuiltInAccelerometer
    distanceSensor: xrp.XRPRangefinder

    # These are requests in m/s, refreshed by teleop or autonomous each loop.
    leftSetpoint = will_reset_to(0.0)
    rightSetpoint = will_reset_to(0.0)
    forwardLimit = will_reset_to(k.MAX_SPEED_MPS)
    bumperSettled = will_reset_to(False)

    def setup(self) -> None:
        # The right motor spins backward when it receives a positive value.
        # Invert it so positive always means "forward" in our code.
        self.rightMotor.setInverted(True)

        # The encoders count up when the robot moves forward, so no extra
        # sign flips are needed. With this distance-per-pulse, getDistance()
        # is in meters and getRate() is in meters per second.
        self.leftEncoder.setDistancePerPulse(k.DISTANCE_PER_PULSE_M)
        self.rightEncoder.setDistancePerPulse(k.DISTANCE_PER_PULSE_M)

        self.feedforward = SimpleMotorFeedforwardMeters(
            k.DRIVE_kS, k.DRIVE_kV, k.DRIVE_kA
        )
        self.left_wheel_pid = PIDController(k.DRIVE_kP, k.DRIVE_kI, k.DRIVE_kD)
        self.right_wheel_pid = PIDController(k.DRIVE_kP, k.DRIVE_kI, k.DRIVE_kD)
        self.left_wheel_pid.setTolerance(k.DRIVE_TOLERANCE_MPS)
        self.right_wheel_pid.setTolerance(k.DRIVE_TOLERANCE_MPS)
        self.kinematics = DifferentialDriveKinematics(k.TRACK_WIDTH_M)

        # Distance feedback changes the chassis request; it never writes motors.
        self.bumper_pid = PIDController(
            1.0 / (k.VIRTUAL_BUMPER_MAX - k.VIRTUAL_BUMPER_MIN),
            k.VIRTUAL_BUMPER_I,
            k.VIRTUAL_BUMPER_D,
        )
        self.bumper_pid.setSetpoint(k.VIRTUAL_BUMPER_MIN)
        self.bumper_pid.setTolerance(k.VIRTUAL_BUMPER_TOL)

        # Odometry uses encoder distance in meters and the gyro's Rotation2d.
        self.resetEncoders()
        self.resetGyro()
        self.odometry = DifferentialDriveOdometry(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )

    # ----------------------------------------------------------------------
    # The control loop
    # ----------------------------------------------------------------------

    def execute(self) -> None:
        """Run both velocity controllers and publish their targets and results."""

        leftMeasured = self.leftEncoder.getRate()
        rightMeasured = self.rightEncoder.getRate()

        leftOutput = (
            self.feedforward.calculate(self.leftSetpoint)
            + self.left_wheel_pid.calculate(leftMeasured, self.leftSetpoint)
        )
        rightOutput = (
            self.feedforward.calculate(self.rightSetpoint)
            + self.right_wheel_pid.calculate(rightMeasured, self.rightSetpoint)
        )

        # The XRP HAL reports a 12 V fallback. Use the nominal 6 V pack
        # for the volts-to-effort conversion rather than setVoltage().
        self.leftMotor.set(_clip(leftOutput / k.MAX_VOLTAGE, -1.0, 1.0))
        self.rightMotor.set(_clip(rightOutput / k.MAX_VOLTAGE, -1.0, 1.0))

        pose = self.odometry.update(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )

        # These numbers are very useful while tuning.
        SmartDashboard.putNumber("drive/left-setpoint", self.leftSetpoint)
        SmartDashboard.putNumber("drive/right-setpoint", self.rightSetpoint)
        SmartDashboard.putNumber("drive/forward-limit", self.forwardLimit)
        SmartDashboard.putNumber("drive/left-measured", leftMeasured)
        SmartDashboard.putNumber("drive/right-measured", rightMeasured)
        SmartDashboard.putNumber("drive/left-voltage", leftOutput)
        SmartDashboard.putNumber("drive/right-voltage", rightOutput)
        SmartDashboard.putNumber("x", pose.x)
        SmartDashboard.putNumber("y", pose.y)
        SmartDashboard.putNumber("z-heading", pose.rotation().degrees())
        SmartDashboard.putNumber("distance", self.getDistanceToObstacle())

    # ----------------------------------------------------------------------
    # Ways to request motion
    # ----------------------------------------------------------------------

    def _limitForwardSpeed(self, forwardMetersPerSecond: float) -> float:
        """Slow down near an obstacle or back away if it gets too close."""
        self.bumperSettled = False
        distance = self.getDistanceToObstacle()
        if not 0.0 <= distance < k.VIRTUAL_BUMPER_MAX:
            self.forwardLimit = k.MAX_SPEED_MPS
            return forwardMetersPerSecond

        if distance == 0.0:
            # A sensor that hasn't started sending data also reads zero.
            # Block forward motion until we have a reading; don't back up yet.
            limit = 0.0
        else:
            # Negate the PID fraction, then turn it into meters per second.
            limit = -self.bumper_pid.calculate(distance) * k.MAX_SPEED_MPS
            self.bumperSettled = self.bumper_pid.atSetpoint()
            if self.bumperSettled:
                limit = 0.0

        self.forwardLimit = _clip(
            limit, -k.VIRTUAL_BUMPER_MAX_REVERSE_MPS, k.MAX_SPEED_MPS
        )
        # A negative limit wins even when the stick is centered.
        return min(forwardMetersPerSecond, self.forwardLimit)

    def isBumperSettled(self) -> bool:
        """Did a valid reading put the bumper inside its tolerance this loop?"""
        return self.bumperSettled

    def setWheelSpeeds(
        self, leftMetersPerSecond: float, rightMetersPerSecond: float
    ) -> None:
        """Store raw wheel speed requests in m/s, bypassing the bumper."""

        self.leftSetpoint = _clip(
            leftMetersPerSecond, -k.MAX_SPEED_MPS, k.MAX_SPEED_MPS
        )
        self.rightSetpoint = _clip(
            rightMetersPerSecond, -k.MAX_SPEED_MPS, k.MAX_SPEED_MPS
        )

    def drive(self, forwardMetersPerSecond: float, turnRadiansPerSecond: float) -> None:
        """Request a chassis velocity: forward speed and turn rate."""

        # Limit forward speed before turning it into two wheel targets.
        forwardMetersPerSecond = self._limitForwardSpeed(forwardMetersPerSecond)
        wheelSpeeds = self.kinematics.toWheelSpeeds(
            ChassisSpeeds(forwardMetersPerSecond, 0.0, turnRadiansPerSecond)
        )
        # Scale both wheels down together if one exceeds the speed limit.
        wheelSpeeds.desaturate(k.MAX_SPEED_MPS)
        self.setWheelSpeeds(wheelSpeeds.left, wheelSpeeds.right)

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

        # Convert the two stick requests back into a chassis request so
        # the bumper can adjust forward speed without changing the turn.
        chassis = self.kinematics.toChassisSpeeds(
            DifferentialDriveWheelSpeeds(left * k.MAX_SPEED_MPS, right * k.MAX_SPEED_MPS)
        )
        self.drive(chassis.vx, chassis.omega)

    def stop(self) -> None:
        """Clear the current wheel speed requests."""

        self.leftSetpoint = 0.0
        self.rightSetpoint = 0.0
        self.left_wheel_pid.reset()
        self.right_wheel_pid.reset()

    def on_disable(self) -> None:
        # execute() only runs when enabled, so stop the motors directly here.
        self.stop()
        self.bumper_pid.reset()
        self.leftMotor.set(0.0)
        self.rightMotor.set(0.0)
        SmartDashboard.putNumber("drive/left-setpoint", 0.0)
        SmartDashboard.putNumber("drive/right-setpoint", 0.0)
        SmartDashboard.putNumber("drive/left-voltage", 0.0)
        SmartDashboard.putNumber("drive/right-voltage", 0.0)
        SmartDashboard.putNumber("drive/forward-limit", k.MAX_SPEED_MPS)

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

        return self.kinematics.toChassisSpeeds(self.getWheelSpeeds())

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
        return math.degrees(self.gyro.getAngleZ())

    def getGyroVelocityZ(self) -> float:
        """Current turn rate in degrees per second."""
        return math.degrees(self.gyro.getRateZ())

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
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
            pose,
        )
