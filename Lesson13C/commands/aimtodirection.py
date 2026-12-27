#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from collections.abc import Callable

import commands2
from wpimath.geometry import Rotation2d

import constants as k
from subsystems.drivetrain import Drivetrain


class AimToDirection(commands2.Command):
    """Aim at a field heading; positive turn rate is counterclockwise."""

    def __init__(
        self,
        heading: Rotation2d | Callable[[], Rotation2d],
        drivetrain: Drivetrain,
        max_omega_radps: float = k.MAX_OMEGA_RADPS,
        forward_speed_mps: float = 0.0,
    ) -> None:
        super().__init__()

        self.heading = heading
        self.max_omega_radps = min(abs(max_omega_radps), k.MAX_OMEGA_RADPS)
        self.forward_speed_mps = max(-k.MAX_SPEED_MPS, min(k.MAX_SPEED_MPS, forward_speed_mps))
        self.drivetrain = drivetrain
        self.addRequirements(drivetrain)

    def initialize(self) -> None:
        self.target_yaw = self.heading() if callable(self.heading) else self.heading

    def execute(self) -> None:
        # Subtract the rotations first to take the shorter way around,
        # even when the target and current yaw are on opposite sides of ±180°.
        yaw_error_rad = (self.target_yaw - self.drivetrain.getHeading()).radians()
        omega_radps = k.YAW_KP * yaw_error_rad
        if abs(yaw_error_rad) < k.YAW_TOLERANCE_RAD:
            if self.forward_speed_mps == 0.0:
                self.drivetrain.stop()
                return
            omega_radps = 0.0

        self.drivetrain.drive(
            self.forward_speed_mps, omega_radps, omega_max=self.max_omega_radps
        )

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()

    def isFinished(self) -> bool:
        yaw_error_rad = (self.target_yaw - self.drivetrain.getHeading()).radians()
        return (
            self.forward_speed_mps == 0.0
            and abs(yaw_error_rad) < k.YAW_TOLERANCE_RAD
            and abs(self.drivetrain.getGyroVelocityZ()) <= k.OMEGA_TOLERANCE_RADPS
        )
