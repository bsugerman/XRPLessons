#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import typing

import commands2

from subsystems.drivetrain import Drivetrain


class ArcadeDrive(commands2.Command):
    def __init__(
        self,
        drive: Drivetrain,
        forward: typing.Callable[[], float],
        rotation: typing.Callable[[], float],
        square: bool = False,
    ) -> None:
        """Drive the robot from two joystick-axis suppliers.

        The suppliers are called later, once per loop, so the command always
        sees the current joystick position.

        :param drive:    the drivetrain subsystem
        :param forward:  supplier of forward/backward input in [-1, 1]
        :param rotation: supplier of rotation input in [-1, 1]
        :param square:   square the inputs for finer control near zero
        """
        super().__init__()

        self.drive = drive
        self.forward = forward
        self.rotation = rotation
        self.square = square

        self.addRequirements(self.drive)

    def execute(self) -> None:
        self.drive.arcadeDrive(self.forward(), self.rotation(), self.square)
