#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

import commands2
import wpilib
import xrp
from wpilib import SmartDashboard
from wpilib.drive import DifferentialDrive
from wpimath.controller import SimpleMotorFeedforwardMeters
from wpimath.geometry import Pose2d, Rotation2d
from wpimath.kinematics import DifferentialDriveOdometry

MIN_DIST = 0.15
MAX_SPEED_MPS = 0.20  # Wheel target at full stick; measure on your robot.
MAX_VOLTAGE = 6.0  # Nominal XRP pack voltage, not the HAL's 12 V fallback.

# Reference gains. For Part 1, try kS = 1.0 and kV = 0.0 instead.
DRIVE_kS = 2.4  # V; example breakaway effort of 0.40 times 6 V
DRIVE_kV = 15.0  # V per (m/s); tune for your robot
DRIVE_kA = 0.0  # Acceleration feedforward is for a later lesson.


class Drivetrain(commands2.Subsystem):
    kCountsPerRevolution = 585.0
    kWheelDiameterMeters = 0.060

    def __init__(self) -> None:
        super().__init__()

        # The XRP has the left and right motors set to
        # PWM channels 0 and 1 respectively
        self.leftMotor = xrp.XRPMotor(0)
        self.rightMotor = xrp.XRPMotor(1)
        self.rightMotor.setInverted(True)

        # The XRP has onboard encoders that are hardcoded
        # to use DIO pins 4/5 and 6/7 for the left and right
        self.leftEncoder = wpilib.Encoder(4, 5)
        self.rightEncoder = wpilib.Encoder(6, 7)

        # And an onboard gyro (and you have to power on your XRP when it is on flat surface)
        self.gyro = xrp.XRPGyro()
        self.accelerometer = wpilib.BuiltInAccelerometer()
        self.reflectanceSensor = xrp.XRPReflectanceSensor()
        self.distanceSensor = xrp.XRPRangefinder()

        # Encoder distance is meters and rate is m/s, positive forward.
        distancePerPulse = math.pi * self.kWheelDiameterMeters / self.kCountsPerRevolution
        self.leftEncoder.setDistancePerPulse(distancePerPulse)
        self.rightEncoder.setDistancePerPulse(distancePerPulse)
        self.resetEncoders()
        self.resetGyro()

        self.feedforward = SimpleMotorFeedforwardMeters(DRIVE_kS, DRIVE_kV, DRIVE_kA)
        # Keep DifferentialDrive's motor watchdog when writing our own outputs.
        self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)
        self.odometry = DifferentialDriveOdometry(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.leftEncoder.getDistance(),
            self.rightEncoder.getDistance(),
        )

    def periodic(self) -> None:
        pose = self.odometry.update(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.leftEncoder.getDistance(),
            self.rightEncoder.getDistance(),
        )
        SmartDashboard.putNumber("x", pose.x)
        SmartDashboard.putNumber("y", pose.y)
        SmartDashboard.putNumber("z-heading", pose.rotation().degrees())
        SmartDashboard.putNumber("distance", self.getDistanceToObstacle())
        SmartDashboard.putNumber("drive/left-measured", self.leftEncoder.getRate())
        SmartDashboard.putNumber("drive/right-measured", self.rightEncoder.getRate())
        SmartDashboard.putNumber(
            "left-reflect", self.reflectanceSensor.getLeftReflectanceValue()
        )
        SmartDashboard.putNumber(
            "right-reflect", self.reflectanceSensor.getRightReflectanceValue()
        )

    def arcadeDrive(self, fwd: float, rot: float) -> None:
        """
        Drives the robot using arcade controls.

        :param fwd: the commanded forward movement
        :param rot: the commanded rotation
        """
        if fwd > 0.0 and self.getDistanceToObstacle() < MIN_DIST:
            fwd = 0.0

        # Keep the same turn direction as the earlier arcade-drive stages.
        wheelFractions = DifferentialDrive.arcadeDriveIK(fwd, -rot, False)
        leftTarget = wheelFractions.left * MAX_SPEED_MPS
        rightTarget = wheelFractions.right * MAX_SPEED_MPS
        self.leftMotor.set(self._wheelEffort(leftTarget))
        self.rightMotor.set(self._wheelEffort(rightTarget))
        self.drive.feedWatchdog()
        SmartDashboard.putNumber("drive/left-setpoint", leftTarget)
        SmartDashboard.putNumber("drive/right-setpoint", rightTarget)

    def _wheelEffort(self, targetVelocity: float) -> float:
        voltage = self.feedforward.calculate(targetVelocity)
        # The XRP HAL cannot read the pack voltage; it reports 12 V.
        # Generic setVoltage() would divide by 12. Divide by the nominal
        # 6 V pack voltage ourselves and send the resulting duty cycle.
        effort = voltage / MAX_VOLTAGE
        return max(-1.0, min(1.0, effort))

    def stop(self) -> None:
        """
        Stop the drivetrain motors
        """
        self.drive.stopMotor()
        SmartDashboard.putNumber("drive/left-setpoint", 0.0)
        SmartDashboard.putNumber("drive/right-setpoint", 0.0)

    def resetEncoders(self) -> None:
        """Resets the drive encoders to currently read a position of 0."""
        self.leftEncoder.reset()
        self.rightEncoder.reset()

    def getLeftEncoderCount(self) -> int:
        return self.leftEncoder.get()

    def getRightEncoderCount(self) -> int:
        return self.rightEncoder.get()

    def getLeftDistanceInch(self) -> float:
        return self.leftEncoder.getDistance() / 0.0254

    def getRightDistanceInch(self) -> float:
        return self.rightEncoder.getDistance() / 0.0254

    def getAverageDistanceInch(self) -> float:
        """Gets the average distance of the TWO encoders."""
        return (self.getLeftDistanceInch() + self.getRightDistanceInch()) / 2.0

    def getAccelX(self) -> float:
        """The acceleration in the X-axis.

        :returns: The acceleration of the XRP along the X-axis in Gs
        """
        return self.accelerometer.getX()

    def getAccelY(self) -> float:
        """The acceleration in the Y-axis.

        :returns: The acceleration of the XRP along the Y-axis in Gs
        """
        return self.accelerometer.getY()

    def getAccelZ(self) -> float:
        """The acceleration in the Z-axis.

        :returns: The acceleration of the XRP along the Z-axis in Gs
        """
        return self.accelerometer.getZ()

    def getGyroAngleX(self) -> float:
        """Current angle of the XRP around the X-axis.

        :returns: The current angle of the XRP in degrees
        """
        return self.gyro.getAngleX()

    def getGyroAngleY(self) -> float:
        """Current angle of the XRP around the Y-axis.

        :returns: The current angle of the XRP in degrees
        """
        return self.gyro.getAngleY()

    def getGyroAngleZ(self) -> float:
        """Current angle of the XRP around the Z-axis.

        :returns: The current angle of the XRP in degrees
        """
        return self.gyro.getAngleZ()

    def getDistanceToObstacle(self) -> float:
        """Distance to obstacle in the front, as given by the distance sensor

        :returns: Distance in meters, values >0.5 are not very reliable and are replaced with nan.
        """
        distance = self.distanceSensor.getDistance()
        return distance if distance < 0.5 else math.nan  # change to 999?

    def resetGyro(self) -> None:
        """Reset the gyro"""
        self.gyro.reset()

    def resetOdometry(self, pose: Pose2d = Pose2d()) -> None:
        self.resetGyro()
        self.resetEncoders()
        heading = Rotation2d.fromDegrees(self.getGyroAngleZ())
        self.odometry.resetPosition(
            heading, self.leftEncoder.getDistance(), self.rightEncoder.getDistance(), pose
        )
