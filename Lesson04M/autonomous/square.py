#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from magicbot import AutonomousStateMachine, state

from components.drive_actions import DriveActions
from components.drivetrain import Drivetrain


class Square(AutonomousStateMachine):
    """Run the same square route the driver can start from a button."""

    MODE_NAME = "Half Square"
    DEFAULT = False

    driveActions: DriveActions
    drivetrain: Drivetrain

    @state(first=True)
    def run_square(self, initial_call: bool) -> None:
        if initial_call:
            self.drivetrain.resetOdometry()
            self.driveActions.driveSquare(2)
        elif not self.driveActions.is_executing:
            self.done()
