#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from __future__ import annotations
import math
import commands2
import typing

from subsystems.drivetrain import Drivetrain
from wpimath.geometry import Rotation2d


class AimToDirectionConstants:
    kP = 0.0039  # 0.002 is the default
    kMinTurnSpeed = 0.15  # turning slower than this is unproductive for the motor (might not even spin)
    kAngleToleranceDegrees = 2.0  # plus minus 2 degrees is "close enough" (for a cheap XRP robot)
    kAngleVelocityToleranceDegreesPerSec = 50


class AimToDirection(commands2.Command):
    def __init__(self, degrees: float | typing.Callable[[], float], drivetrain: Drivetrain, speed=1.0, fwd_speed=0.0):
        super().__init__()
        self.targetDegrees = degrees
        self.speed = min((1.0, abs(speed)))
        self.fwdSpeed = min((1.0, abs(fwd_speed)))
        self.targetDirection = None
        self.drivetrain = drivetrain
        self.addRequirements(drivetrain)

    def initialize(self):
        if callable(self.targetDegrees):
            self.targetDirection = Rotation2d.fromDegrees(self.targetDegrees())
        else:
            self.targetDirection = Rotation2d.fromDegrees(self.targetDegrees)

    def execute(self):
        # 1. how many degrees are left to turn?
        currentDirection = self.drivetrain.getHeading()
        rotationRemaining = self.targetDirection - currentDirection
        degreesRemaining = rotationRemaining.degrees()

        if abs(degreesRemaining) <= AimToDirectionConstants.kAngleToleranceDegrees:
            self.drivetrain.arcadeDrive(self.fwdSpeed, 0.0)
            return

        # 2. proportional control: if we are almost finished turning, use slower turn speed (to avoid overshooting)
        turnSpeed = self.speed
        proportionalSpeed = AimToDirectionConstants.kP * abs(degreesRemaining)
        if turnSpeed > proportionalSpeed:
            turnSpeed = proportionalSpeed
        if turnSpeed < AimToDirectionConstants.kMinTurnSpeed:
            turnSpeed = AimToDirectionConstants.kMinTurnSpeed  # but not too small

        # 3. Use the sign of the heading error to choose the turn direction.
        self.drivetrain.arcadeDrive(self.fwdSpeed, math.copysign(turnSpeed, degreesRemaining))

    def end(self, interrupted: bool):
        self.drivetrain.arcadeDrive(0, 0)

    def isFinished(self) -> bool:
        if self.fwdSpeed != 0:
            return False   # if someone wants us to drive forward while aiming, then we are never finished

        currentDirection = self.drivetrain.getHeading()
        rotationRemaining = self.targetDirection - currentDirection
        degreesRemaining = rotationRemaining.degrees()
        # if we are pretty close to the direction we wanted, consider the command finished
        if abs(degreesRemaining) <= AimToDirectionConstants.kAngleToleranceDegrees:
            turnVelocity = math.degrees(self.drivetrain.getGyroVelocityZ())
            return abs(turnVelocity) < AimToDirectionConstants.kAngleVelocityToleranceDegreesPerSec
        return False
