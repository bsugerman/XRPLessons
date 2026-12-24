#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import commands2
from wpimath.controller import PIDController

from subsystems.drivetrain import Drivetrain


class DriveDistance(commands2.Command):
    """Drive straight for a distance, in meters.

    This is a cascade:

        distance PID -> forward speed setpoint -> wheel velocity PID -> voltage

    The distance PID never touches a motor. It only produces a speed request,
    and the drivetrain's velocity controller does the rest.
    """

    kP = 2.0
    kTolerance = 0.02  # meters

    def __init__(self, drivetrain: Drivetrain, meters: float, maxSpeed: float = 0.3) -> None:
        super().__init__()

        self.drivetrain = drivetrain
        self.distance = meters
        self.maxSpeed = maxSpeed

        self.distance_pid = PIDController(self.kP, 0.0, 0.0)
        self.distance_pid.setTolerance(self.kTolerance)

        self.startDistance = 0.0

        self.addRequirements(drivetrain)

    def initialize(self) -> None:
        self.startDistance = self.drivetrain.getAverageDistanceMeters()
        self.distance_pid.reset()

    def execute(self) -> None:
        traveled = self.drivetrain.getAverageDistanceMeters() - self.startDistance
        speed = self.distance_pid.calculate(traveled, self.distance)

        # The distance PID can ask for a very large speed when the error is
        # large. Clamp it to something the robot can actually track.
        speed = max(-self.maxSpeed, min(self.maxSpeed, speed))

        self.drivetrain.setWheelSpeeds(speed, speed)

    def isFinished(self) -> bool:
        return self.distance_pid.atSetpoint()

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()
