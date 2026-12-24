#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from collections.abc import Callable
import math

import commands2
from wpimath.controller import PIDController
from wpimath.geometry import Rotation2d

import constants as k
from subsystems.drivetrain import Drivetrain


class AimToDirection(commands2.Command):
    """Aim at a field heading; positive turn rate is counterclockwise."""

    def __init__(
        self,
        heading: Rotation2d | Callable[[], Rotation2d],
        drivetrain: Drivetrain,
        max_turn_rate_radps: float = k.MAX_ANGULAR_SPEED_RADPS,
        forward_speed_mps: float = 0.0,
    ) -> None:
        super().__init__()

        self.heading = heading
        self.max_turn_rate_radps = min(abs(max_turn_rate_radps), k.MAX_ANGULAR_SPEED_RADPS)
        self.forward_speed_mps = max(-k.MAX_SPEED_MPS, min(k.MAX_SPEED_MPS, forward_speed_mps))
        self.drivetrain = drivetrain
        self.addRequirements(drivetrain)

        self.heading_pid = PIDController(k.HEADING_KP, 0.0, 0.0)
        self.heading_pid.enableContinuousInput(-math.pi, math.pi)
        self.heading_pid.setTolerance(k.HEADING_TOLERANCE_RAD)

    def initialize(self) -> None:
        target = self.heading() if callable(self.heading) else self.heading
        self.heading_pid.reset()
        self.heading_pid.setSetpoint(target.radians())
        self.n_updates = 0

    def execute(self) -> None:
        turn_rate = self.heading_pid.calculate(self.drivetrain.getHeading().radians())
        if self.heading_pid.atSetpoint():
            turn_rate = 0.0
        elif self.forward_speed_mps == 0.0:
            # pause 1 update (20 ms) every SEARCH_TURN_DUTY_CYCLE:
            self.n_updates += 1
            if self.n_updates % k.SEARCH_TURN_DUTY_CYCLE == 0: 
                self.drivetrain.stop()
                return

        self.drivetrain.drive(self.forward_speed_mps,
                              turn_rate,
                              omega_max = self.max_turn_rate_radps)

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()

    def isFinished(self) -> bool:
        return (
            self.forward_speed_mps == 0.0
            and self.heading_pid.atSetpoint()
            and abs(self.drivetrain.getGyroVelocityZ()) <= k.HEADING_RATE_TOLERANCE_RADPS
        )
