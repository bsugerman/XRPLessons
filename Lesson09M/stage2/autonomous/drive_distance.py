#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from magicbot import AutonomousStateMachine, state
from wpimath.controller import PIDController

from components.drivetrain import Drivetrain
import constants as k


class DriveDistance(AutonomousStateMachine):
    """Use distance feedback to ask the drivetrain for a speed."""

    MODE_NAME = "Drive One Meter"
    DEFAULT = True

    drivetrain: Drivetrain

    distanceMeters = 1.0
    kP = 2.0  # Forward m/s per meter of distance error.
    kTolerance = 0.02  # meters

    def setup(self) -> None:
        self.distance_pid = PIDController(self.kP, 0.0, 0.0)
        self.distance_pid.setTolerance(self.kTolerance)
        # Allow about twice the expected travel time, plus one second.
        self.timeout = 2.0 * abs(self.distanceMeters) / k.MAX_SPEED_MPS + 1.0

    @state(first=True)
    def drive_forward(self, initial_call: bool, state_tm: float) -> None:
        if initial_call:
            self.startDistance = self.drivetrain.getAverageDistanceMeters()
            self.distance_pid.reset()

        traveled = self.drivetrain.getAverageDistanceMeters() - self.startDistance
        speed = self.distance_pid.calculate(traveled, self.distanceMeters)

        if self.distance_pid.atSetpoint() or state_tm >= self.timeout:
            self.drivetrain.stop()
            self.done()
        else:
            speed = max(-k.MAX_SPEED_MPS, min(k.MAX_SPEED_MPS, speed))
            # Use the same virtual bumper as the joystick.
            self.drivetrain.drive(speed, 0.0)
