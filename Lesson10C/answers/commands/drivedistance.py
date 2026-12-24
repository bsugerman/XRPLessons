#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import typing

import commands2
import wpilib
from wpimath.controller import PIDController

from subsystems.drivetrain import Drivetrain


class DriveDistance(commands2.Command):
    """Drive straight for a distance, in meters.

    This is a cascade:

        distance PID -> forward speed setpoint -> wheel velocity PID -> voltage

    The distance PID never touches a motor. It only produces a speed request,
    and the drivetrain's velocity controller does the rest.

    The request goes through ``drive()`` rather than ``setWheelSpeeds()`` so
    the virtual bumper can slow, stop, or back the robot away. If a wall
    blocks the path, the command times out instead of running forever.
    """

    kP = 2.0
    kTolerance = 0.02  # meters

    def __init__(
        self,
        drivetrain: Drivetrain,
        meters: float,
        maxSpeed: float = 0.3,
        timeout: typing.Optional[float] = None,
    ) -> None:
        super().__init__()

        self.drivetrain = drivetrain
        self.distance = meters
        self.maxSpeed = maxSpeed

        self.distance_pid = PIDController(self.kP, 0.0, 0.0)
        self.distance_pid.setTolerance(self.kTolerance)

        # If a wall stops the robot, isFinished() would never fire. Give the
        # command a generous deadline based on the expected travel time.
        if timeout is None:
            timeout = abs(meters) / max(maxSpeed, 0.05) * 2.0 + 1.0
        self.timeout = timeout
        self.timer = wpilib.Timer()

        self.startDistance = 0.0

        self.addRequirements(drivetrain)

    def initialize(self) -> None:
        self.startDistance = self.drivetrain.getAverageDistanceMeters()
        self.distance_pid.reset()
        self.timer.restart()

    def execute(self) -> None:
        traveled = self.drivetrain.getAverageDistanceMeters() - self.startDistance
        speed = self.distance_pid.calculate(traveled, self.distance)

        # The distance PID can ask for a very large speed when the error is
        # large. Clamp it to something the robot can actually track.
        speed = max(-self.maxSpeed, min(self.maxSpeed, speed))

        # Go through drive() so the virtual bumper can change the speed
        # request. With zero turn, both wheels get the same speed.
        self.drivetrain.drive(speed, 0.0)

    def isFinished(self) -> bool:
        return self.distance_pid.atSetpoint() or self.timer.hasElapsed(self.timeout)

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()
