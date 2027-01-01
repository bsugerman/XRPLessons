#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#
# Based on https://github.com/epanov1602/xrp2cmd

import wpilib
import xrp
import commands2
from commands2.button import CommandXboxController
from commands2 import InstantCommand

from commands.arcadedrive import ArcadeDrive
from commands.drivedistance import DriveDistance
from commands.rotateangle import RotateAngle

from subsystems.drivetrain import Drivetrain
from subsystems.arm import Arm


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

        # Controller on port 0 (Dr. Panov calls it j0 in the video).
        self.gamepad = CommandXboxController(0)
        # (you can also use CommandPS4Controller or CommandJoystick, if you prefer those)

        self.configureButtonBindings()

        # Each option builds a fresh command when autonomous starts.
        self.autoChooser = wpilib.SendableChooser()
        self.autoChooser.setDefaultOption("Full Square", lambda: self._makeSquare(4))
        self.autoChooser.addOption("Half Square", lambda: self._makeSquare(2))
        self.autoChooser.addOption(
            "Drive Forward",
            lambda: DriveDistance(speed=0.7, inches=10, drivetrain=self.drivetrain),
        )
        self.autoChooser.addOption("None", None)
        wpilib.SmartDashboard.putData("Autonomous Mode", self.autoChooser)

    def updateStatusLed(self) -> None:
        self.status.setLed(wpilib.DriverStation.isTeleopEnabled())

    def configureButtonBindings(self):
        """Use this method to define your button->command mappings"""

        # 1. Here is a command to drive forward 10 inches with speed 0.9
        forward10inches = DriveDistance(
            speed=0.9,
            inches=10,
            drivetrain=self.drivetrain)
        # let's bind this command to button "y" on the joystick
        self.gamepad.y().onTrue(forward10inches)

        # and here is a command to drive back 10 inches
        back10inches = DriveDistance(
            speed=-0.7,
            inches=10,
            drivetrain=self.drivetrain)
        #  - exercise 1: can you hook this command to button "a" on the joystick?
        self.gamepad.a().onTrue(back10inches)

        # 3. Instant commands (commands that just do one thing instantly)
        # normally, simple one-shot commands that don't need to be written
        # as separate modules in commands/ directory

        # "lambda" really means "do this later when that command needs to run"
        arm_up = InstantCommand(lambda: self.arm.setAngle(90))
        self.gamepad.x().onTrue(arm_up)  # - bind it to button "x" pressed

        # a command for "arm down" can bind to button x "unpressed" ???
        arm_down = InstantCommand(lambda: self.arm.setAngle(0))
        # yes! we can bind it to "button unpressed" event, if we use "onFalse()"
        self.gamepad.x().onFalse(arm_down)

        #  - exercise 3: can you make an "arm half up" (45 degrees) command
        # and bind it to "B button pressed"?
        arm_half_up = InstantCommand(lambda: self.arm.setAngle(45))
        self.gamepad.b().onTrue(arm_half_up)
        # you can leave this as it is and it will leave the arm at
        # 45 deg, or you can put it back to 9 by calling
        # self.gamepad.b().onFalse(arm_down)
        
        # 4. A command to turn right 45 degrees *but* we can add a 5 second
        # timeout to it
        right45degrees = RotateAngle(
            speed=0.6,
            degrees=+45,
            drivetrain=self.drivetrain
        )
        right45degrees_timeout5s = right45degrees.withTimeout(5)
        self.gamepad.rightBumper().onTrue(right45degrees_timeout5s)

        # exercise 4: can you make a command to turn the robot left by
        # 45 degrees and with 3 second timeout, and bind it to the
        # left bumper?
        left45degrees = RotateAngle(
            speed=-0.6,
            degrees=+45,
            drivetrain=self.drivetrain
        )
        left45degrees_timeout3s = left45degrees.withTimeout(3)
        self.gamepad.leftBumper().onTrue(left45degrees_timeout3s)

        # 5. Exercise answer: drive all four sides of the square.
        self.gamepad.povDown().onTrue(self._makeSquare(4))


        # 6. A little helper instant command to reset the robot coordinates in SmartDashboard
        reset_coordinates = InstantCommand(lambda: self.drivetrain.resetOdometry())
        self.gamepad.povUp().onTrue(reset_coordinates)

        # 7. Finally, a command to take input from joystick *later* ("lambda" = later)
        # and drive using that input as control speed signal
        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.gamepad.getRawAxis(1),  # minus sign, because Xbox stick pushed forward is negative axis value
            lambda: -self.gamepad.getRawAxis(0),
        )
        # This command will be running *by default* on drivetrain
        # ("by default" means it will stop running when some other command is asked
        # to use drivetrain, and will restart running after that other command is done)
        self.drivetrain.setDefaultCommand(drive)

    def _makeSquare(self, sides: int) -> commands2.SequentialCommandGroup:
        """Build a fresh sequence with an eight-inch drive and a turn per side."""
        square = commands2.SequentialCommandGroup()
        for _ in range(sides):
            square.addCommands(
                DriveDistance(speed=0.7, inches=8, drivetrain=self.drivetrain),
                RotateAngle(speed=0.7, degrees=90, drivetrain=self.drivetrain),
            )
        return square

    def getAutonomousCommand(self) -> commands2.Command | None:
        makeRoute = self.autoChooser.getSelected()
        if makeRoute is None:
            return None
        resetOdometry = InstantCommand(self.drivetrain.resetOdometry, self.drivetrain)
        return resetOdometry.andThen(makeRoute())

    def teleopInit(self):
        self.drivetrain.resetOdometry()
