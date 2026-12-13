#!/usr/bin/env python3
#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

# Run the program
# ---------------
#
# To run the program you will need to explicitly use the ws-client option:
#
#    # Windows
#    py -3 -m robotpy sim --xrp
#
#    # Linux/macOS/Chromebook
#    python -m robotpy sim --xrp
#
# By default, the WPILib simulation GUI will be displayed. To disable the display
# you can add the --nogui option
#

import os

import magicbot
import wpilib
import wpimath
import xrp

from components.arm import Arm
from components.drive_actions import DriveActions
from components.drivetrain import Drivetrain
from components.stopwatch import Stopwatch

DEADBAND = 0.1
TEN_INCHES_M = 0.254

NO_ROBOT = os.getenv("XRP3_NO_ROBOT", "0") != "0"


def find_xrp_ip_address(attempts=3):
    if NO_ROBOT:
        return ""

    import requests

    for attempt in range(attempts):
        for ip in [
            "192.168.42.1",
            "192.168.42.22",
            "192.168.42.23",
            "192.168.42.24",
            "192.168.42.25",
            "192.168.42.25",
        ]:
            try:
                r = requests.get(f'http://{ip}:5000', timeout=3)
                r.raise_for_status()  # Raises a HTTPError if the status is 4xx, 5xxx
                print(f'Robot connected at {ip}')
                return ip
            except (requests.exceptions.ConnectionError, requests.exceptions.Timeout) as e:
                print(f"Robot not available to connect at {ip}: {e}")

    raise Exception("Cannot find an XRP robot at any IP addresses tried. Are we connected to the right WiFi network?")


# If your XRP isn't at the default port, set that here
os.environ["HALSIMXRP_PORT"] = "3540"
os.environ["HALSIMXRP_HOST"] = find_xrp_ip_address()


class MyRobot(magicbot.MagicRobot):
    """MagicBot creates these components and gives them their hardware."""

    # DriveActions writes its request before Drivetrain.execute() reads it.
    driveActions: DriveActions
    drivetrain: Drivetrain
    arm: Arm
    stopwatch: Stopwatch

    def createObjects(self) -> None:
        """Create every piece of hardware in one place.

        MagicBot calls this before it creates the components. Do not use
        ``self.drivetrain`` or ``self.arm`` here; they do not exist yet.
        """

        # Status light.
        self.status = xrp.XRPOnBoardIO()

        # The XRP has the left and right motors set to
        # PWM channels 0 and 1 respectively.
        self.leftMotor = xrp.XRPMotor(0)
        self.rightMotor = xrp.XRPMotor(1)

        # The XRP has onboard encoders that are hardcoded
        # to use DIO pins 4/5 and 6/7 for the left and right.
        self.leftEncoder = wpilib.Encoder(4, 5)
        self.rightEncoder = wpilib.Encoder(6, 7)

        # Onboard sensors.
        self.gyro = xrp.XRPGyro()
        self.accelerometer = wpilib.BuiltInAccelerometer()
        self.reflectanceSensor = xrp.XRPReflectanceSensor()
        self.distanceSensor = xrp.XRPRangefinder()

        # Device number 4 maps to the physical Servo 1 port on the XRP.
        self.armServo = xrp.XRPServo(4)

        # Assumes a gamepad plugged into channel 0.
        self.controller = wpilib.XboxController(0)

    def robotPeriodic(self) -> None:
        """Light the status LED when teleop is enabled."""
        super().robotPeriodic()
        self.status.setLed(wpilib.DriverStation.isTeleopEnabled())

    def teleopInit(self) -> None:
        self.driveActions.done()
        self.drivetrain.resetOdometry()
        self.drivetrain.stop()
        self.previousPOV = self.controller.getPOV()

    def teleopPeriodic(self) -> None:
        if self.controller.getXButtonPressed():
            self.arm.setAngle(90)
        if self.controller.getXButtonReleased():
            self.arm.setAngle(0)
        if self.controller.getBButtonPressed():
            self.arm.setAngle(45)

        pov = self.controller.getPOV()
        povPressed = pov != self.previousPOV
        self.previousPOV = pov

        if povPressed and pov == 0:  # D-pad up
            # Don't reset a sensor an active action is measuring from.
            self.driveActions.done()
            self.drivetrain.resetOdometry()
        elif self.controller.getYButtonPressed():
            self.driveActions.driveDistance(TEN_INCHES_M, 0.9)
        elif self.controller.getAButtonPressed():
            self.driveActions.driveDistance(-TEN_INCHES_M, 0.7)
        elif self.controller.getRightBumperButtonPressed():
            self.driveActions.rotateAngle(45, 0.6, timeout=5.0)
        elif self.controller.getLeftBumperButtonPressed():
            self.driveActions.rotateAngle(-45, 0.6, timeout=3.0)
        elif povPressed and pov == 180:  # D-pad down
            self.driveActions.driveSquare(4)
        elif povPressed and pov == 90:  # D-pad right
            self.driveActions.driveSquare(2)
        elif not self.driveActions.is_executing:
            forward = wpimath.applyDeadband(-self.controller.getLeftY(), DEADBAND)
            rotation = wpimath.applyDeadband(self.controller.getLeftX(), DEADBAND)
            # Preserve the sign while giving small stick movements finer control.
            self.drivetrain.arcadeDrive(
                forward * abs(forward), rotation * abs(rotation)
            )
