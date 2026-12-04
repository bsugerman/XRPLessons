#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

import commands2
import wpilib
import xrp
import wpimath
from wpilib import SmartDashboard
from wpilib.drive import DifferentialDrive
from wpimath.geometry import Pose2d, Rotation2d
from wpimath.kinematics import DifferentialDriveOdometry
from wpimath.controller import PIDController
import constants as k

# in the future let's just use numpy ok?
def _clip(x, minimum, maximum):
    if x > maximum:
        x = maximum
    if x < minimum:
        x = minimum
    return x

def apply_ks(speed: float, ks: float = k.DRIVE_kS) -> float:
    if speed == 0.0:
        return 0.0
    return math.copysign(ks + (1.0 - ks) * abs(speed), speed)

class Drivetrain(commands2.Subsystem):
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

        # Use inches as unit for encoder distances
        self.leftEncoder.setDistancePerPulse(
            (math.pi * k.WheelDiameterInch) / k.CountsPerRevolution
        )
        self.rightEncoder.setDistancePerPulse(
            (math.pi * k.WheelDiameterInch) / k.CountsPerRevolution
        )
        self.resetEncoders()
        self.resetGyro()

        # Set up the virtual bumper
        # we want kP to be 1 at the VIRTUAL_BUMPER_MAX and 0 at
        # VIRTUAL_BUMPER_MIN. So try setting kP to cause that,
        # rather than tuning it by hand.
        # WARNING! PIDController measures error = setpoint - measurement
        # so it returns -1 when distance = VIRTUAL_BUMPER_MAX. Therefore
        # we have to negate it, otherwise it drives the robot back
        # at max velocity.
        self.virtualBumper = PIDController(
            1/(k.VIRTUAL_BUMPER_MAX-k.VIRTUAL_BUMPER_MIN),
            k.VIRTUAL_BUMPER_I,
            k.VIRTUAL_BUMPER_D,
        )
        self.virtualBumper.setSetpoint(k.VIRTUAL_BUMPER_MIN)
        self.virtualBumper.setTolerance(k.VIRTUAL_BUMPER_TOL)
        self.fwd_speed = 0
        self.pidOutput = 0
        
        # Set up the differential drive controller and differential drive odometry
        self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)
        self.odometry = DifferentialDriveOdometry(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.getLeftDistanceInch(),
            self.getRightDistanceInch(),
        )

    def periodic(self) -> None:
        pose = self.odometry.update(
            Rotation2d.fromDegrees(self.getGyroAngleZ()),
            self.getLeftDistanceInch(),
            self.getRightDistanceInch(),
        )
        SmartDashboard.putNumber('fwd_speed',self.fwd_speed)
        SmartDashboard.putNumber('pidOutput',self.pidOutput)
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

    def arcadeDrive(self, fwd: float, rot: float) -> None:
        """
        Drives the robot using arcade controls.

        :param fwd: the commanded forward movement
        :param rot: the commanded rotation
        """
        # apply deadband
        fwd_speed = wpimath.applyDeadband(fwd,k.DEADBAND)
        turn_speed = wpimath.applyDeadband(rot,k.DEADBAND)

        # Virtual bumper: if we are inside the warning zone, let PID decide
        # the forward speed instead of the joystick.
        distance = self.getDistanceToObstacle()

        if (not math.isnan(distance)
                and distance < k.VIRTUAL_BUMPER_MAX
                #and fwd_speed > 0
        ):
            # need -PID value to slow down
            pidOutput = -self.virtualBumper.calculate(distance)

            # Check if the robot is close enough, i.e within the
            # tolerance band. We use the boolean atSetpoint() to
            # ask if we're inside the tolerance band. If so,
            # we should stop moving forward. 
            if self.virtualBumper.atSetpoint(): 
                pidOutput = 0.

            # safety check: make sure pidOutput is between -1 and 1
            pidOutput = _clip(pidOutput, -1.0, 1.0)
            # now select the slower of the two speeds
            fwd_speed = min(pidOutput,fwd_speed)
        else:
            pidOutput = 0
        self.pidOutput = pidOutput
        self.fwd_speed = fwd_speed

        self.drive.arcadeDrive(
            apply_ks(fwd_speed),
            -turn_speed,
            False)

    def stop(self) -> None:
        """
        Stop the drivetrain motors
        """
        self.drive.arcadeDrive(0, 0)

    def resetEncoders(self) -> None:
        """Resets the drive encoders to currently read a position of 0."""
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
            heading, self.getLeftDistanceInch(), self.getRightDistanceInch(), pose
        )
