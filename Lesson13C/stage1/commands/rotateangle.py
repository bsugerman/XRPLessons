#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

import commands2

import constants as k
from subsystems.drivetrain import Drivetrain


class RotateAngle(commands2.Command):
    def __init__(
        self, drivetrain: Drivetrain, angle_rad: float, turn_rate_radps: float
    ) -> None:
        """Turn by a signed angle. Positive is counterclockwise (left)."""
        super().__init__()
        if not 0.0 < abs(angle_rad) < math.pi:
            raise ValueError("The relative angle must be nonzero and smaller than pi radians")
        if turn_rate_radps <= 0.0:
            raise ValueError("Pass a positive turn rate; the angle sets the direction")
        self.angle_rad = angle_rad
        self.turn_rate_radps = math.copysign(
            min(turn_rate_radps, k.MAX_ANGULAR_SPEED_RADPS), angle_rad
        )
        self.drivetrain = drivetrain
        self.addRequirements(drivetrain)

    def initialize(self) -> None:
        self.drivetrain.stop()
        self.start_heading = self.drivetrain.getHeading()

    def execute(self) -> None:
        self.drivetrain.drive(0.0, self.turn_rate_radps)

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()

    def isFinished(self) -> bool:
        turned = (self.drivetrain.getHeading() - self.start_heading).radians()
        if self.angle_rad > 0.0:
            return turned >= self.angle_rad
        return turned <= self.angle_rad
