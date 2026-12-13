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
from components.drivetrain import Drivetrain

DEADBAND = 0.1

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
    """A MagicBot robot.

    The two lines below are the whole "wiring diagram". MagicBot sees the
    type hints, creates a ``Drivetrain`` and an ``Arm``, and injects the
    matching hardware from ``createObjects()`` into them.

    This means you don't define self.drivetrain=Drivetrain() or
    self.arm = Arm(). Magicbot will do it for you. 
    """

    drivetrain: Drivetrain # MagicBot's way of self.drivetrain=Drivetrain()
    arm: Arm # MagicBot's way of self.arm=Arm()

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
        self.controller = wpilib.Joystick(0)

    def robotPeriodic(self) -> None:
        """Light the status LED when teleop is enabled."""
        super().robotPeriodic()
        self.status.setLed(wpilib.DriverStation.isTeleopEnabled())

    def teleopInit(self) -> None:
        self.drivetrain.stop()
        
    def teleopPeriodic(self) -> None:
        """Read the controller and ask the drivetrain to drive.

        This replaces ``commands/arcadedrive.py``, the ``MoveArm``
        command, and the button bindings in ``RobotContainer``. There is
        no command object and no scheduler: we hand the values to the
        components, and their ``execute()`` methods run later this loop.
        """

        # The deadband belongs here, not in Drivetrain.arcadeDrive(),
        # because it is a property of the joystick. Autonomous commands
        # should not inherit it.
        forward = wpimath.applyDeadband(-self.controller.getRawAxis(1), DEADBAND)
        rotation = wpimath.applyDeadband(self.controller.getRawAxis(0), DEADBAND)

        # Request a drive speed. Drivetrain.execute() applies the
        # virtual bumper before writing the motors.
        self.drivetrain.arcadeDrive(forward, rotation)

        # Arm behavior. In commands2 this needed a MoveArm command and
        # a JoystickButton binding; here a method call is enough.
        if self.controller.getRawButton(1):      # "A" held
            self.arm.setAngle(90)
        else:                                   # "A" released
            self.arm.setAngle(0)

