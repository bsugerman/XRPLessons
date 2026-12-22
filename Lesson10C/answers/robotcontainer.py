#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import wpilib
import xrp
from commands2.button import CommandXboxController, Trigger

from commands.arcadedrive import ArcadeDrive
from commands.drivedistance import DriveDistance
from commands.tailwag import WAG_CENTER_DEGREES, threeWags, watchBumper
from subsystems.arm import Arm
from subsystems.drivetrain import Drivetrain


class RobotContainer:
    def __init__(self) -> None:
        self.status = xrp.XRPOnBoardIO()
        self.drivetrain = Drivetrain()
        self.arm = Arm()
        self.arm.setAngle(WAG_CENTER_DEGREES)

        # Assumes a gamepad plugged into channel 0.
        self.controller = CommandXboxController(0)

        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.controller.getRawAxis(1),
            lambda: self.controller.getRawAxis(0),
            square=True,
        )
        self.drivetrain.setDefaultCommand(drive)
        wag = threeWags(self.arm)
        teleop = Trigger(wpilib.DriverStation.isTeleopEnabled)
        teleop.whileTrue(watchBumper(self.drivetrain, wag))
        (teleop & self.controller.a()).onTrue(wag)

    def updateStatusLed(self) -> None:
        self.status.setLed(wpilib.DriverStation.isTeleopEnabled())

    def teleopInit(self) -> None:
        # Start each teleop run with a fresh heading and encoder position.
        self.drivetrain.resetOdometry()

    def getAutonomousCommand(self):
        # A simple example: drive straight forward one meter.
        # Replace this with a path follower or a command group later.
        return DriveDistance(self.drivetrain, 1.0, maxSpeed=0.3)
