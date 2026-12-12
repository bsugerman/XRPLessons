#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#
# Based on https://github.com/epanov1602/xrp2cmd

import wpilib
import xrp

from commands2.button import JoystickButton
from commands.arcadedrive import ArcadeDrive
from commands.movearm import MoveArm

from subsystems.arm import Arm
from subsystems.drivetrain import Drivetrain


class RobotContainer:
    """
    This class is where the bulk of the robot should be declared. Since Command-based is a
    "declarative" paradigm, very little robot logic should actually be handled in the :class:`.Robot`
    periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
    subsystems, commands, and button mappings) should be declared here.
    """

    def __init__(self):
        self.status = xrp.XRPOnBoardIO()
        # The robot's subsystems are defined here
        self.drivetrain = Drivetrain()
        self.arm = Arm()

        # Assumes a gamepad plugged into channel 0
        self.controller = wpilib.Joystick(0)

        self.configureButtonBindings()

    def updateStatusLed(self) -> None:
        self.status.setLed(wpilib.DriverStation.isTeleopEnabled())

    def configureButtonBindings(self):
        """Use this method to define your button->command mappings"""

        # A command to take input from joystick *later* ("lambda" = later)
        # and drive using that input as control speed signal
        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.controller.getRawAxis(1),
            lambda: self.controller.getRawAxis(0),
        )

        # This command will be running *by default* on drivetrain ("by
        # default" means it will stop running when some other command
        # is asked to use drivetrain, and will restart running after
        # that other command is done)
        self.drivetrain.setDefaultCommand(drive)
        
        arm_button = JoystickButton(self.controller, 1)   # button 1 = "A"
        arm_button.onTrue(MoveArm(self.arm, 90))        # pressed  -> up
        arm_button.onFalse(MoveArm(self.arm, 0))        # released -> down

    def getAutonomousCommand(self):
        """Return the autonomous command selected by the user."""
        return None
