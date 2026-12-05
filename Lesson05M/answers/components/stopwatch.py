#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from wpilib import SmartDashboard, Timer


class Stopwatch:
    """Show elapsed race time and leave the result on the dashboard."""

    def setup(self) -> None:
        self.timer = Timer()
        SmartDashboard.putNumber("race-time", -1.0)

    def start(self) -> None:
        self.timer.restart()

    def execute(self) -> None:
        if self.timer.isRunning():
            SmartDashboard.putNumber("race-time", self.timer.get())

    def stop(self) -> None:
        if self.timer.isRunning():
            self.timer.stop()
            SmartDashboard.putNumber("race-time", self.timer.get())

    def on_disable(self) -> None:
        self.stop()
