#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from magicbot import AutonomousStateMachine, state
from wpilib import SmartDashboard

from components.drive_actions import DriveActions
from components.drivetrain import Drivetrain
from components.stopwatch import Stopwatch

SIDE_METERS = 0.635  # 25 inches
WAYPOINTS = (
    (SIDE_METERS, 0.0),
    (SIDE_METERS, SIDE_METERS),
    (0.0, SIDE_METERS),
    (0.0, 0.0),
)


class WaypointRace(AutonomousStateMachine):
    """Drive to four field points and record the total time."""

    MODE_NAME = "Waypoint Race"
    DEFAULT = True

    driveActions: DriveActions
    drivetrain: Drivetrain
    stopwatch: Stopwatch

    @state(first=True)
    def start_race(self) -> None:
        self.drivetrain.resetOdometry()
        self.stopwatch.start()
        self.waypointIndex = 0
        SmartDashboard.putBoolean("race-finished", False)
        self.next_state("drive_waypoint")

    @state
    def drive_waypoint(self, initial_call: bool) -> None:
        lastPoint = self.waypointIndex == len(WAYPOINTS) - 1
        if initial_call:
            x, y = WAYPOINTS[self.waypointIndex]
            self.driveActions.goToPoint(x, y, slowDownAtFinish=lastPoint)
        elif not self.driveActions.is_executing:
            if not self.driveActions.arrivedAtPoint or lastPoint:
                SmartDashboard.putBoolean("race-finished", self.driveActions.arrivedAtPoint)
                self.stopwatch.stop()
                self.done()
            else:
                self.waypointIndex += 1
                self.next_state("drive_waypoint")
