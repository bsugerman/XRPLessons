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
    """Aim at a field yaw; positive turn rate is counterclockwise."""

    def __init__(
        self,
        yaw: Rotation2d | Callable[[], Rotation2d],
        drivetrain: Drivetrain,
        max_omega_radps: float = k.MAX_OMEGA_RADPS,
        forward_speed_mps: float = 0.0,
    ) -> None:
        super().__init__()

        self.yaw = yaw
        self.max_omega_radps = min(abs(max_omega_radps), k.MAX_OMEGA_RADPS)
        self.forward_speed_mps = max(-k.MAX_SPEED_MPS, min(k.MAX_SPEED_MPS, forward_speed_mps))
        self.drivetrain = drivetrain
        self.addRequirements(drivetrain)

        self.yaw_pid = PIDController(k.YAW_kP, 0.0, 0.0)
        self.yaw_pid.enableContinuousInput(-math.pi, math.pi)
        self.yaw_pid.setTolerance(k.YAW_TOLERANCE_RAD)

    def initialize(self) -> None:
        target = self.yaw() if callable(self.yaw) else self.yaw
        self.yaw_pid.reset()
        self.yaw_pid.setSetpoint(target.radians())
        self.n_updates = 0

    def execute(self) -> None:
        omega = self.yaw_pid.calculate(self.drivetrain.getHeading().radians())
        if self.yaw_pid.atSetpoint():
            omega = 0.0
        elif self.forward_speed_mps == 0.0:
            # pause 1 update (20 ms) every SEARCH_TURN_DUTY_CYCLE:
            self.n_updates += 1
            if self.n_updates % k.SEARCH_TURN_DUTY_CYCLE == 0: 
                self.drivetrain.stop()
                return

        self.drivetrain.drive(self.forward_speed_mps,
                              omega,
                              omega_max = self.max_omega_radps)

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()

    def isFinished(self) -> bool:
        return (
            self.forward_speed_mps == 0.0
            and self.yaw_pid.atSetpoint()
            and abs(self.drivetrain.getGyroVelocityZ()) <= k.OMEGA_TOLERANCE_RADPS
        )
