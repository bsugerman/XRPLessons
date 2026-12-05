#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import magicbot

from components.drivetrain import Drivetrain


class DriveForward(magicbot.AutonomousStateMachine):
    """Drive forward for a couple of seconds, then stop.

    This is the MagicBot replacement for a command group such as
    ``forward.andThen(stop)``. Each method decorated with ``@state`` or
    ``@timed_state`` is one step. ``next_state`` names the step to run
    when the timer expires.
    """

    MODE_NAME = "Drive Forward"
    DEFAULT = False

    drivetrain: Drivetrain

    @magicbot.timed_state(duration=2.0, first=True, next_state="stop")
    def drive(self) -> None:
        self.drivetrain.arcadeDrive(0.5, 0.0)

    @magicbot.state
    def stop(self) -> None:
        self.drivetrain.stop()
        self.done()
