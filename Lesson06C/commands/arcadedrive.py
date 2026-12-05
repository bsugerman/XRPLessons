#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import typing
import wpimath
import commands2

from subsystems.drivetrain import Drivetrain

DEADBAND = 0.1

class ArcadeDrive(commands2.Command):
    def __init__(
        self,
        drive: Drivetrain,
        forward: typing.Callable[[], float],
        rotation: typing.Callable[[], float],
    ) -> None:
        """Creates a new ArcadeDrive. This command will drive your robot according to the speed supplier
        lambdas. This command does not terminate.

        :param drivetrain:  The drivetrain subsystem on which this command will run
        :param forward:     Callable supplier of forward/backward speed
        :param rotation:    Callable supplier of rotational speed
        """
        super().__init__()

        self.drive = drive
        self.forward = forward
        self.rotation = rotation

        self.addRequirements(self.drive)

    def execute(self) -> None:
        # TODO: Lesson 06 -- replace these two deadband calls with the
        # feedforward helper you add in this file. The finished version is in
        # stage1/commands/arcadedrive.py.
        fwd = wpimath.applyDeadband(self.forward(), DEADBAND)
        rot = wpimath.applyDeadband(self.rotation(), DEADBAND)
        self.drive.arcadeDrive(fwd, rot)
