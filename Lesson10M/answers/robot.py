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
import xrp

from components.arm import Arm
from components.drivetrain import Drivetrain
from components.tail_wag import TailWag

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

    drivetrain: Drivetrain
    tailWag: TailWag
    arm: Arm

    def createObjects(self) -> None:
        """Create every piece of hardware in one place.

        MagicBot calls this before it creates the drivetrain component.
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
        self.distanceSensor = xrp.XRPRangefinder()

        # Assumes a gamepad plugged into channel 0.
        self.controller = wpilib.XboxController(0)
        self.armServo = xrp.XRPServo(4)  # Physical connector Servo 1.

    def robotPeriodic(self) -> None:
        """Light the status LED when teleop is enabled."""
        super().robotPeriodic()
        self.status.setLed(wpilib.DriverStation.isTeleopEnabled())

    def teleopPeriodic(self) -> None:
        """Give the drivetrain fresh joystick inputs for this loop."""
        self.drivetrain.arcadeDrive(
            -self.controller.getRawAxis(1), self.controller.getRawAxis(0), square=True
        )
        buttonPressed = self.controller.getAButtonPressed()
        retreatFinished = self.checkBumper()
        if buttonPressed or retreatFinished:
            self.tailWag.startWag()

    def checkBumper(self) -> bool:
        if self.drivetrain.forwardLimit < 0.0:
            self.sawRetreat = True
        elif self.sawRetreat and self.drivetrain.isBumperSettled():
            self.sawRetreat = False
            return True
        return False

    def teleopInit(self) -> None:
        self.sawRetreat = False
        self.drivetrain.stop()
        self.drivetrain.resetOdometry()
