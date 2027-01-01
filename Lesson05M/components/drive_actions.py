#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

from magicbot import StateMachine, state
from wpilib import SmartDashboard
from wpimath.geometry import Rotation2d, Translation2d
from wpimath.units import metersToInches

from components.drivetrain import Drivetrain

SQUARE_SIDE_INCHES = 8.0
DRIVE_TIMEOUT_SECONDS = 3.0

TURN_KP = 0.002 / math.radians(1.0)  # Normalized turn effort per radian.
TRANSLATE_KP = 0.04  # Normalized forward effort per inch.
MIN_TURN_EFFORT = 0.15
MIN_TRANSLATE_EFFORT = 0.30
HEADING_TOLERANCE = math.radians(3.0)
TURN_RATE_TOLERANCE = math.radians(50.0)
TURN_IN_PLACE_ERROR = math.radians(45.0)
POINT_TOLERANCE_INCHES = metersToInches(0.025)  # About 0.98 inches.
POINT_TIMEOUT_SECONDS = 5.0
OVERSTEER_GAIN = 0.5
MAX_BEARING_CORRECTION = math.radians(20.0)


class DriveActions(StateMachine):
    """Run the measured moves from Lesson 04 or aim at a field target."""

    drivetrain: Drivetrain

    def driveDistance(self, speed: float, inches: float) -> None:
        """Drive a nonnegative distance in inches at signed motor effort."""
        self.distanceInches = inches
        self.driveSpeed = speed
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
        self.distanceInches = SQUARE_SIDE_INCHES
        self.driveSpeed = 0.7
        self.turnRadians = math.pi / 2.0
        self.turnEffort = 0.5
        self.turnTimeout = 5.0
        self.turnsRemaining = sides
        self.engage("drive_leg", force=True)

    def aimToDirection(self, degrees: float, effort: float = 1.0) -> None:
        """Aim at an absolute heading; positive degrees point left."""
        self.targetHeading = Rotation2d.fromDegrees(degrees)
        self.maxEffort = min(abs(effort), 1.0)
        self.engage("aim_to_direction", force=True)

    def goToPoint(
        self, x: float, y: float, effort: float = 1.0, slowDownAtFinish: bool = True
    ) -> None:
        """Drive to an absolute field position in inches."""
        self.targetPosition = Translation2d(x, y)
        self.maxEffort = min(abs(effort), 1.0)
        self.slowDownAtFinish = slowDownAtFinish
        self.arrivedAtPoint = False
        self.engage("drive_to_point", force=True)

    @state(first=True, must_finish=True)
    def drive_leg(self, initial_call: bool, state_tm: float) -> None:
        currentPoint = self.drivetrain.getLocation()
        if initial_call:
            self.startPoint = currentPoint

        if currentPoint.distance(self.startPoint) >= self.distanceInches:
            if self.turnsRemaining > 0:
                self.next_state("turn_corner")
            else:
                self.done()
        elif state_tm >= DRIVE_TIMEOUT_SECONDS:
            # An obstacle can stop the robot before it reaches the target.
            self.done()
        else:
            self.drivetrain.arcadeDrive(self.driveSpeed, 0.0)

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

    @state(must_finish=True)
    def aim_to_direction(self, state_tm: float) -> None:
        error = (self.targetHeading - self.drivetrain.getHeading()).radians()
        SmartDashboard.putNumber("z-heading-target", self.targetHeading.degrees())

        if state_tm >= POINT_TIMEOUT_SECONDS:
            self.done()
        elif abs(error) <= HEADING_TOLERANCE:
            # Stop asking for a turn, and wait for the chassis to settle.
            if abs(self.drivetrain.getTurnRate()) <= TURN_RATE_TOLERANCE:
                self.done()
        else:
            self.drivetrain.arcadeDrive(0.0, self._turnEffort(error, MIN_TURN_EFFORT))

    @state(must_finish=True)
    def drive_to_point(self, initial_call: bool, state_tm: float) -> None:
        pose = self.drivetrain.getPose()
        toTarget = self.targetPosition - pose.translation()
        distance = toTarget.norm()
        SmartDashboard.putNumber("distance-to-target", distance)

        if distance <= POINT_TOLERANCE_INCHES:
            self.arrivedAtPoint = True
            self.done()
            return
        if state_tm >= POINT_TIMEOUT_SECONDS:
            self.done()
            return

        bearing = toTarget.angle()
        if initial_call:
            self.startBearing = bearing
        targetHeading = bearing
        error = (targetHeading - pose.rotation()).radians()
        forward = 0.0
        minTurnEffort = MIN_TURN_EFFORT

        # Aim toward the point before driving. Once nearly lined up, steer
        # a little extra toward the original route if the robot drifts.
        if abs(error) <= TURN_IN_PLACE_ERROR:
            drift = (bearing - self.startBearing).radians()
            correction = max(
                -MAX_BEARING_CORRECTION,
                min(MAX_BEARING_CORRECTION, OVERSTEER_GAIN * drift),
            )
            targetHeading = bearing.rotateBy(Rotation2d(correction))
            error = (targetHeading - pose.rotation()).radians()
            minTurnEffort = 0.0
            forward = self.maxEffort
            if self.slowDownAtFinish:
                forward = min(
                    self.maxEffort, max(MIN_TRANSLATE_EFFORT, TRANSLATE_KP * distance)
                )

        SmartDashboard.putNumber("z-heading-target", targetHeading.degrees())
        self.drivetrain.arcadeDrive(forward, self._turnEffort(error, minTurnEffort))

    def _turnEffort(self, error: float, minimum: float) -> float:
        magnitude = min(self.maxEffort, max(minimum, TURN_KP * abs(error)))
        # A positive heading error means left, but arcadeDrive takes right as positive.
        return -math.copysign(magnitude, error)
