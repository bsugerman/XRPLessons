#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

"""
A differential drivetrain for the XRP that controls wheel *speed*, not motor
power.

Both teleop and autonomous end up here:

    joystick / command / path
              |
              v
       left and right wheel speeds (m/s)
              |
              v
    feedforward + velocity PID, one per wheel
              |
              v
        left and right motor voltages

Because each wheel has its own closed loop, a wheel that is dragging, has more
friction, or sees a different battery voltage gets more voltage until its
encoder says it is keeping up with the other wheel.

This class is a ``commands2.Subsystem``, so ``periodic()`` runs every loop and
the velocity loop is always active. It can be used from a MagicBot component
too: replace ``commands2.Subsystem`` with a plain class, rename ``periodic``
to ``execute``, and write zero volts in ``on_disable``.
"""

import math
import numpy as np

import commands2
import wpilib
import wpimath
import xrp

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
        # sign flips are needed.
        self.leftEncoder.setDistancePerPulse(k.DISTANCE_PER_PULSE_M)
        self.rightEncoder.setDistancePerPulse(k.DISTANCE_PER_PULSE_M)

        self.gyro = xrp.XRPGyro()
        self.accelerometer = wpilib.BuiltInAccelerometer()
        self.reflectanceSensor = xrp.XRPReflectanceSensor()
        self.distanceSensor = xrp.XRPRangefinder()

        # ------------------------------------------------------------------
        # Controllers
        # ------------------------------------------------------------------

        # One PID per wheel. They start with the same gains, but they are
        # separate objects so each wheel corrects its own error.
        self.left_wheel_pid = PIDController(k.DRIVE_kP, k.DRIVE_kI, k.DRIVE_kD)
        self.right_wheel_pid = PIDController(k.DRIVE_kP, k.DRIVE_kI, k.DRIVE_kD)
        self.left_wheel_pid.setTolerance(k.DRIVE_TOLERANCE_MPS)
        self.right_wheel_pid.setTolerance(k.DRIVE_TOLERANCE_MPS)

        # Feedforward predicts the voltage needed for a requested speed.
        # PID then fixes the prediction.
        self.feedforward = SimpleMotorFeedforwardMeters(
            k.DRIVE_kS, k.DRIVE_kV, k.DRIVE_kA
        )

        # Kinematics converts between chassis motion and wheel motion.
        self.kinematics = DifferentialDriveKinematics(k.TRACK_WIDTH_M)

        # The virtual bumper uses distance to change the forward speed request
        # in drive(). The wheel controllers still decide how to reach that speed.
        #
        # kP gives a raw output of -1.0 at VIRTUAL_BUMPER_MAX and 0.0 at
        # VIRTUAL_BUMPER_MIN. Negating it makes a negative speed mean back up
        # when the robot is too close.
        self.bumper_pid = PIDController(
            1.0 / (k.VIRTUAL_BUMPER_MAX - k.VIRTUAL_BUMPER_MIN), # P
            k.VIRTUAL_BUMPER_I,
            k.VIRTUAL_BUMPER_D,
        )
        self.bumper_pid.setSetpoint(k.VIRTUAL_BUMPER_MIN)
        self.bumper_pid.setTolerance(k.VIRTUAL_BUMPER_TOL)
        self.bumperSettled = False

        # ------------------------------------------------------------------
        # State
        # ------------------------------------------------------------------

        # These are wheel linear speeds in meters per second. They are the
        # only thing teleop and autonomous have to set.
        self.leftSetpoint = 0.0
        self.rightSetpoint = 0.0

        # The bumper's speed limit: positive to allow forward, negative to retreat.
        self.forwardLimit = k.MAX_SPEED_MPS

        # Odometry uses encoder distance (meters) and gyro heading (degrees).
        self.resetEncoders()
        self.resetGyro()
        self.odometry = DifferentialDriveOdometry(
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
        )

    # ----------------------------------------------------------------------
    # The one control loop
    # ----------------------------------------------------------------------

    def periodic(self) -> None:
        """Run the wheel velocity controllers and update odometry."""

        leftMeasured = self.leftEncoder.getRate()
        rightMeasured = self.rightEncoder.getRate()

        if wpilib.DriverStation.isEnabled():
            leftOutput = (
                self.feedforward.calculate(self.leftSetpoint) +
                self.left_wheel_pid.calculate(leftMeasured, self.leftSetpoint)
                )
            rightOutput = (
                self.feedforward.calculate(self.rightSetpoint) + 
                self.right_wheel_pid.calculate(rightMeasured, self.rightSetpoint)
                )

            # The XRP HAL does not report battery voltage, so
            # RobotController.getBatteryVoltage() returns the 12-V default.
            # setVoltage() would divide by 12 and give half the requested
            # power, so we convert volts to duty against the real 6-V pack.
            # Clamp anyway so a bad gain cannot ask for a huge output.
            self.leftMotor.set(_clip(leftOutput / k.MAX_VOLTAGE, -1.0, 1.0))
            self.rightMotor.set(_clip(rightOutput / k.MAX_VOLTAGE, -1.0, 1.0))
            
        else:
            # The scheduler still calls periodic() while disabled. Do not let
            # the velocity loop hold voltage on the motors in disabled mode.
            leftOutput = 0.0
            rightOutput = 0.0
            self.leftMotor.set(0.0)
            self.rightMotor.set(0.0)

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

        # Assume no limit until the sensor says otherwise.
        self.forwardLimit = k.MAX_SPEED_MPS

        # Check even with the stick centered: the obstacle might be moving.
        self.bumperSettled = False
        distance = self.getDistanceToObstacle()

        # Above 0.5 m the rangefinder returns NaN, which fails the range check.
        if not 0.0 <= distance < k.VIRTUAL_BUMPER_MAX:
            return forwardMetersPerSecond

        if distance == 0.0:
            # An uninitialized rangefinder input also reads zero. Block
            # forward motion, but require a positive reading to back up.
            limit = 0.0
        else:
            # Flip the PID sign and convert the fraction to m/s. Closer than
            # the goal gives a negative limit, which asks for reverse.
            limit = -self.bumper_pid.calculate(distance) * k.MAX_SPEED_MPS

            self.bumperSettled = self.bumper_pid.atSetpoint()
            if self.bumperSettled:
                limit = 0.0

        self.forwardLimit = _clip(
            limit, -k.VIRTUAL_BUMPER_MAX_REVERSE_MPS, k.MAX_SPEED_MPS
        )

        # At a centered stick, min(0, a negative limit) still backs away.
        # The driver can request faster reverse to move away on their own.
        return min(forwardMetersPerSecond, self.forwardLimit)

    def isBumperSettled(self) -> bool:
        """Was the latest valid bumper measurement within tolerance?"""
        return self.bumperSettled

    def setWheelSpeeds(self, leftMetersPerSecond: float, rightMetersPerSecond: float) -> None:
        """Autonomous entry point: request wheel linear speeds in m/s."""

        self.leftSetpoint = _clip(
            leftMetersPerSecond, -k.MAX_SPEED_MPS, k.MAX_SPEED_MPS
        )
        self.rightSetpoint = _clip(
            rightMetersPerSecond, -k.MAX_SPEED_MPS, k.MAX_SPEED_MPS
        )

    def drive(self,
              forwardMetersPerSecond: float,
              turnRadiansPerSecond: float,
              omega_max: float = k.MAX_ANGULAR_SPEED_RADPS,
              ) -> None:
        """Request a chassis velocity: forward speed and turn rate."""

        # Apply the virtual bumper before splitting the request into left
        # and right wheel speeds so we can change forward speed on its own.
        forwardMetersPerSecond = self._limitForwardSpeed(forwardMetersPerSecond)

        wheelSpeeds = self.kinematics.toWheelSpeeds(
            ChassisSpeeds(forwardMetersPerSecond,
                          0.0,
                          np.clip(turnRadiansPerSecond,
                                  -omega_max, 
                                  omega_max)
                          )
        )

        # If a forward speed and a turn are added together, one wheel may ask
        # for more than MAX_SPEED. desaturate() slows both wheels by the same
        # ratio so the requested turn is preserved.
        wheelSpeeds.desaturate(k.MAX_SPEED_MPS)
        self.setWheelSpeeds(wheelSpeeds.left, wheelSpeeds.right)

    def arcadeDrive(self, forward: float,
                    rotation: float,
                    square: bool = False) -> None:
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

        # Turn the two wheel requests into a chassis request so the virtual
        # bumper sees a forward speed. With zero turn this reproduces the two
        # wheel speeds exactly.
        leftMps = left * k.MAX_SPEED_MPS
        rightMps = right * k.MAX_SPEED_MPS
        self.drive(
            (leftMps + rightMps) / 2.0,
            (rightMps - leftMps) / k.TRACK_WIDTH_M,
        )

    def stop(self) -> None:
        """Stop now, without waiting for the PID to brake."""

        self.bumperSettled = False
        self.forwardLimit = k.MAX_SPEED_MPS
        self.leftSetpoint = 0.0
        self.rightSetpoint = 0.0
        self.left_wheel_pid.reset()
        self.right_wheel_pid.reset()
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
        """Raw Z-axis angle in radians."""
        return self.gyro.getAngleZ()

    def getGyroVelocityZ(self) -> float:
        """Current Z-axis turn rate in radians per second."""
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
            self.gyro.getRotation2d(),
            self.getLeftDistanceMeters(),
            self.getRightDistanceMeters(),
            pose,
        )
