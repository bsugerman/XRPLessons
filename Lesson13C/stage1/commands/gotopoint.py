#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

import commands2
from wpimath.geometry import Rotation2d, Translation2d

import constants as k
from subsystems.drivetrain import Drivetrain


class GoToPoint(commands2.Command):
    def __init__(
        self,
        x_m: float,
        y_m: float,
        drivetrain: Drivetrain,
        speed_mps: float = k.MAX_SPEED_MPS,
        slowDownAtFinish: bool = True,
    ) -> None:
        """Drive to a field point in meters; negative speed means reverse."""
        super().__init__()
        self.target_position = Translation2d(x_m, y_m)
        self.speed_mps = max(-k.MAX_SPEED_MPS, min(k.MAX_SPEED_MPS, speed_mps))
        self.slow_down = slowDownAtFinish
        self.drivetrain = drivetrain
        self.addRequirements(drivetrain)

    def initialize(self) -> None:
        pose = self.drivetrain.getPose()
        self.initial_position = pose.translation()
        to_target = self.target_position - self.initial_position
        self.initial_distance = to_target.norm()
        self.initial_heading = (
            self._target_heading(to_target) if self.initial_distance else pose.rotation()
        )
        self.lined_up = False

    def _target_heading(self, to_target: Translation2d) -> Rotation2d:
        heading = to_target.angle()
        if self.speed_mps < 0:
            heading += Rotation2d(math.pi)
        return heading

    def execute(self) -> None:
        pose = self.drivetrain.getPose()
        to_target = self.target_position - pose.translation()
        distance = to_target.norm()
        if distance == 0.0 or (self.slow_down and distance <= k.POINT_TOLERANCE_M):
            self.drivetrain.stop()
            return

        heading = self._target_heading(to_target)
        error = (heading - pose.rotation()).radians()
        forward = 0.0
        if self.lined_up or abs(error) <= k.POINT_ALIGN_YAW_RAD:
            self.lined_up = True
            if distance < k.POINT_APPROACH_RADIUS_M:
                heading = self.initial_heading
            else:
                drift = (heading - self.initial_heading).radians()
                limit = k.POINT_YAW_CAP_RAD
                correction = max(-limit, min(limit, k.POINT_YAW_GAIN * drift))
                heading += Rotation2d(correction)
            error = (heading - pose.rotation()).radians()
            forward = self.speed_mps
            if self.slow_down:
                forward = math.copysign(
                    min(abs(forward), k.POINT_TRANSLATE_KP * distance), forward
                )

        limit = k.MAX_ANGULAR_SPEED_RADPS
        turn_rate = max(-limit, min(limit, k.HEADING_KP * error))
        self.drivetrain.drive(forward, turn_rate)

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()

    def isFinished(self) -> bool:
        position = self.drivetrain.getPose().translation()
        return (
            (self.slow_down and self.target_position.distance(position) <= k.POINT_TOLERANCE_M)
            or self.initial_position.distance(position) >= self.initial_distance
        )
