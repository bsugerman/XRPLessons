#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#
# Based on https://github.com/epanov1602/xrp2cmd

import commands2

from subsystems.arm import Arm


class MoveArm(commands2.Command):
    def __init__(self, arm: Arm, angle: float) -> None:
        super().__init__()
        self.arm = arm
        self.angle = angle
        self.addRequirements(arm)

    def initialize(self) -> None:
        self.arm.setAngle(self.angle)

    def isFinished(self) -> bool:
        return True
