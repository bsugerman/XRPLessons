#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

from magicbot import StateMachine, state

from components.drivetrain import Drivetrain

SQUARE_SIDE_METERS = 0.2032  # 8 inches
DRIVE_TIMEOUT_SECONDS = 3.0


class DriveActions(StateMachine):
    """Drive a measured distance, turn a measured angle, or repeat both."""

    drivetrain: Drivetrain

    def driveDistance(self, meters: float, effort: float) -> None:
        """Start one straight segment. A negative distance means reverse."""
        self.distanceMeters = meters
        self.driveEffort = effort
        self.turnsRemaining = 0
        self.engage("drive_leg", force=True)

    def rotateAngle(self, degrees: float, effort: float, timeout: float) -> None:
        """Start one turn. Positive degrees turn right; negative turn left."""
        self.turnRadians = math.radians(degrees)
        self.turnEffort = effort
        self.turnTimeout = timeout
        self.turnsRemaining = 0
        self.engage("turn_corner", force=True)

    def driveSquare(self, sides: int) -> None:
        """Start a square route with the given number of sides and turns."""
        self.distanceMeters = SQUARE_SIDE_METERS
        self.driveEffort = 0.7
        self.turnRadians = math.pi / 2.0
        self.turnEffort = 0.5
        self.turnTimeout = 5.0
        self.turnsRemaining = sides
        self.engage("drive_leg", force=True)

    @state(first=True, must_finish=True)
    def drive_leg(self, initial_call: bool, state_tm: float) -> None:
        if initial_call:
            self.startDistance = self.drivetrain.getAverageDistanceMeters()

        traveled = self.drivetrain.getAverageDistanceMeters() - self.startDistance
        if abs(traveled) >= abs(self.distanceMeters):
            if self.turnsRemaining > 0:
                self.next_state("turn_corner")
            else:
                self.done()
        elif state_tm >= DRIVE_TIMEOUT_SECONDS:
            # An obstacle can stop the robot before it reaches the target.
            self.done()
        else:
            self.drivetrain.arcadeDrive(
                math.copysign(self.driveEffort, self.distanceMeters), 0.0
            )

    @state(must_finish=True)
    def turn_corner(self, initial_call: bool, state_tm: float) -> None:
        if initial_call:
            self.startHeading = self.drivetrain.getHeadingRadians()

        turned = self.drivetrain.getHeadingRadians() - self.startHeading
        if abs(turned) >= abs(self.turnRadians):
            if self.turnsRemaining > 1:
                self.turnsRemaining -= 1
                self.next_state("drive_leg")
            else:
                self.done()
        elif state_tm >= self.turnTimeout:
            self.done()
        else:
            self.drivetrain.arcadeDrive(
                0.0, math.copysign(self.turnEffort, self.turnRadians)
            )
